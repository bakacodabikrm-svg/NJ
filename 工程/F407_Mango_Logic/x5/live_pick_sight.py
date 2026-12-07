"""Share current, independently paired RGB-D observations from the picking preview.

Times are exposure epochs in seconds (time.time's clock). A generation belongs
to one connection. Start a new one on reconnect, including to the same serial.
"""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import json
import math
from threading import Condition
import time


class LiveSightUnavailable(RuntimeError):
    """No usable live RGB-D source for this request."""


class LiveNoTarget(ValueError):
    """Fresh depth was available but the supplied target check did not pass."""


@dataclass
class _PullObservation:
    token: int
    reference: object
    box: tuple
    captured: float
    last_seen: float
    tracker: object = None
    close_epoch: float | None = None
    tracked_box: tuple | None = None
    transferred: bool = False
    surface_frames: int = 0
    pull_epoch: float | None = None
    started: bool = False
    first_pull_frame: float | None = None
    last_pull_frame: float | None = None
    pull_frames: int = 0
    max_gap: float = 0.
    disabled: bool = False
    reason: str = '等待下降'
    last_frame: float = 0.
    event: dict | None = None


def _nearby_fruit(box, candidates):
    """Associate exactly one similarly sized green detection at the previous location."""
    x,y,r,b=box
    u,v=(x+r)/2,(y+b)/2
    nearby=[c for c in candidates if abs((c[0]+c[2])/2-u)<(r-x)*.45
            and abs((c[1]+c[3])/2-v)<(b-y)*.45]
    if len(nearby)==1:
        l,t,a,d=nearby[0]
        if l<=u<=a and t<=v<=d and .5*(r-x)<=a-l<=1.65*(r-x) and .5*(b-y)<=d-t<=1.65*(b-y):
            return tuple(nearby[0])
    return None


def _in_jaw(fruit, jaws):
    if len(jaws)!=1:
        return False
    x,y,r,b=fruit
    l,t,a,d=jaws[0]
    common=max(0,min(r,a)-max(x,l))*max(0,min(b,d)-max(y,t))
    return common >= .25*(r-x)*(b-y)


def _surface_near(surface,box,reference):
    if surface is None:
        return False
    x,y,r,b=surface
    l,t,a,d=box
    w,h=reference[2]-reference[0],reference[3]-reference[1]
    centres=abs(x+r-l-a)*.5<.45*w and abs(y+b-t-d)*.5<.45*h
    overlaps=min(r,a)-max(x,l)>.08*w and min(b,d)-max(y,t)>.08*h
    return centres or overlaps


def _anchored_surface(reference,current,box):
    """Locate still-visible original skin at its original image coordinates during occlusion."""
    import cv2
    import numpy as np
    x,y,r,b=map(int,box)
    ref=reference[y:b,x:r]
    view=current[y:b,x:r]
    h,w=ref.shape[:2]
    if h<18 or w<18 or ref.shape!=view.shape:
        return None
    ref_hsv,view_hsv=[cv2.cvtColor(im,cv2.COLOR_BGR2HSV) for im in (ref,view)]
    v,u=np.ogrid[:h,:w]
    radius=((u-(w-1)/2)/(.49*w))**2+((v-(h-1)/2)/(.49*h))**2
    valid=(radius<=1)&(ref_hsv[:,:,0]>=32)&(ref_hsv[:,:,0]<=100)&(ref_hsv[:,:,1]>42)
    same=valid & (view_hsv[:,:,0]>=32)&(view_hsv[:,:,0]<=100)&(view_hsv[:,:,1]>42)
    same &= np.max(np.abs(view.astype('int16')-ref),axis=2)<=26
    # A small, flat, similarly coloured stalk is insufficient. Require fruit texture,
    # substantial two-dimensional support and some of the original outer arc.
    if same.sum()<.14*w*h or (same&(radius>.60)).sum()<.018*w*h:
        return None
    if ref[same].std(axis=0).max()<7:
        return None
    yy,xx=np.nonzero(same)
    if np.ptp(xx)<.22*w or np.ptp(yy)<.30*h:
        return None
    return (x+int(xx.min()),y+int(yy.min()),x+int(xx.max())+1,y+int(yy.max())+1)


def detachment_profile_validated(serial):
    """Eligibility of the installed model, independent of any in-progress pull."""
    from pick_sight import FRONT_CAMERA_SERIAL
    if serial!=FRONT_CAMERA_SERIAL:
        return False
    try:
        from detachment import MODEL
        profile=json.loads(MODEL.read_text(encoding='utf8'))
        return (profile.get('enabled_for_control') is True and profile.get('camera_serial')==serial
                and profile.get('fruit_mark')==2)
    except (OSError, ValueError, AttributeError, ImportError):
        return False


class LivePickSight:
    MAX_AGE = .45
    MAX_PAIR_DELTA_MS = 35

    def __init__(self):
        self._changed = Condition()
        self._generation = 0
        self._serial = None
        self._started = 0.
        self._frames = deque(maxlen=32)
        self._images = deque(maxlen=32)
        self._pull = None
        self._token = 0
        self._revision = 0

    def start(self, serial):
        if not serial:
            raise ValueError('缺少实时相机序列号')
        with self._changed:
            self._generation += 1
            self._serial = serial
            self._started = time.time()
            self._frames.clear()
            self._images.clear()
            self._pull = None
            self._changed.notify_all()
            return self._generation

    def invalidate(self, generation=None):
        """A stopped writer may only invalidate its own connection."""
        with self._changed:
            if generation is not None and generation != self._generation:
                return
            self._generation += 1
            self._serial = None
            self._frames.clear()
            self._images.clear()
            self._pull = None
            self._changed.notify_all()

    def push(self, serial, entry, generation, *, bgr=None):
        """Publish one observe_pc frame. Ignore revoked writers and late duplicates."""
        stamp = entry.get('rgb_epoch')
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            return False
        with self._changed:
            if self._serial != serial or self._generation != generation:
                return False
            if not self._started <= stamp <= time.time():
                return False
            if self._frames and stamp <= self._frames[-1]['rgb_epoch']:
                return False
            self._frames.append(deepcopy(entry))
            if bgr is not None and entry.get('status')=='observed':
                # latest_colour supplies a new array per exposure; no overlays are drawn on it.
                while self._images and self._images[0][0]<stamp-self.MAX_AGE:
                    self._images.popleft()
                self._images.append((stamp,bgr))
            self._revision += 1
            self._changed.notify_all()
            return True

    def arm_detachment(self, serial, target):
        from pick_sight import FRONT_CAMERA_SERIAL
        box=getattr(target,'box_xyxy',None)
        with self._changed:
            self._pull=None
            if (serial!=FRONT_CAMERA_SERIAL or self._serial!=serial or target.mark!=2 or box is None
                    or not 0<=time.time()-target.captured<=self.MAX_AGE):
                return None
            ref=next((im for ts,im in reversed(self._images) if ts==target.captured),None)
            row=next((f for f in reversed(self._frames) if f['rgb_epoch']==target.captured),None)
            if ref is None or row is None:
                return None
            boxes=[tuple(b['xyxy']) for b in row.get('yolo_boxes',())]
            if tuple(box) not in boxes or _nearby_fruit(box,boxes)!=tuple(box):
                return None
            self._token+=1
            self._pull=_PullObservation(self._token,ref,tuple(box),target.captured,target.captured)
            return self._token

    def begin_close(self,token,epoch):
        """Allow a visibly retained fruit to leave its original joint during closing."""
        with self._changed:
            p=self._pull
            if not p or p.token!=token or p.disabled or p.close_epoch is not None:
                return
            if not (0<=time.time()-epoch<=self.MAX_AGE and p.captured<epoch
                    and 0<=epoch-p.last_seen<=self.MAX_AGE and p.tracked_box is not None):
                p.disabled=True
                p.reason='合爪前原挂点目标未再次确认'
                return
            p.close_epoch=epoch

    def begin_pull(self, token, epoch):
        """Use the ACK epoch of the actual downward movement, on the exposure clock."""
        with self._changed:
            attempt=self._pull
            if not attempt or attempt.token!=token or attempt.pull_epoch is not None or attempt.disabled:
                return
            if not (0<=time.time()-epoch<=self.MAX_AGE and 0<epoch-attempt.captured
                    and 0<=epoch-attempt.last_seen<=self.MAX_AGE):
                attempt.disabled=True
                attempt.reason='下降前未能以新鲜画面唯一匹配原果，或下降时间戳无效'
                return
            attempt.pull_epoch=epoch
            attempt.reason='等候下降后的曝光'

    def end_detachment(self, token):
        with self._changed:
            if self._pull and self._pull.token==token:
                p=self._pull
                self._pull=None
                return dict(pull_frames=p.pull_frames,first_exposure=p.first_pull_frame,
                            last_exposure=p.last_pull_frame,
                            last_tracking_exposure=p.last_frame,last_linked_fruit=p.last_seen,
                            max_gap_s=round(p.max_gap,3),last_reason=p.reason,
                            tracked_off_anchor_during_close=p.transferred,partial_surface_frames=p.surface_frames)

    @property
    def detachment_motion_validated(self):
        with self._changed:
            return bool(self._pull and not self._pull.disabled and
                        getattr(self._pull.tracker,'enabled_for_control',False) is True and
                        self._pull.tracker.profile.get('camera_serial')==self._serial and
                        self._pull.tracker.profile.get('fruit_mark')==2)

    def detach_event(self, token):
        """Nonblocking snapshot, revoked on a newer exposure or a target/connection change."""
        with self._changed:
            p=self._pull
            if (not p or p.token!=token or not p.event or
                    not 0<=time.time()-p.event['captured']<=.30):
                return None
            return dict(p.event)

    def observe_detachment(self, serial, generation, bgr, epoch, greens, jaws):
        """Only the preview worker runs the temporal model; CAN never waits for inference."""
        with self._changed:
            p=self._pull
            if (not p or p.disabled or serial!=self._serial or generation!=self._generation
                    or epoch<=max(p.captured,p.last_frame)):
                return
            p.last_frame=epoch
            p.event=None
            if not 0<=time.time()-epoch<=self.MAX_AGE:
                p.reason='曝光过期'
                return
        # During occlusion we can observe exposed fruit skin inside the one visible
        # jaw. It must be linked to the locked fruit across adjacent exposures.
        # This patch is never published as a YOLO detection or sent to the model as one.
        surface=None
        try:
            if (len(jaws)==1 and (p.pull_epoch is None or p.transferred)
                    and _nearby_fruit(p.tracked_box or p.box,greens) is None and len(greens)<=1):
                if p.tracker is None:
                    from detachment import DetachmentTracker
                    p.tracker=DetachmentTracker(p.reference,p.box)
                raw=p.tracker.retained_surface(bgr,jaws[0])
                if raw is None and not p.transferred and p.pull_epoch is None:
                    raw=_anchored_surface(p.reference,bgr,p.box)
                if raw is not None:
                    candidate=tuple(raw)
                    if (_in_jaw(candidate,jaws) and _surface_near(candidate,p.tracked_box or p.box,p.box)
                            and (not greens or _surface_near(candidate,greens[0],p.box))):
                        surface=candidate
        except Exception as exc:
            p.reason=f'未能观测遮挡果面：{exc}'
        with self._changed:
            if self._pull is not p or p.disabled:
                return
            if surface is not None:
                p.surface_frames+=1
            if p.pull_epoch is None:
                at_anchor=_nearby_fruit(p.box,greens)
                if at_anchor is None and _surface_near(surface,p.box,p.box):
                    at_anchor=surface
                if p.close_epoch is None or epoch<=p.close_epoch:
                    if epoch-p.last_seen>self.MAX_AGE:
                        p.disabled=True
                        p.reason='合爪前原挂点跟踪中断'
                    elif at_anchor is not None:
                        p.last_seen,p.tracked_box=epoch,at_anchor
                    return
                # Follow the same fruit exposure by exposure during closure.
                # Once it moves away, only an uninterrupted jaw-supported track is allowed.
                match=_nearby_fruit(p.tracked_box,greens) or surface
                if (epoch-p.last_seen>.30 or match is None or
                        ((p.transferred or match!=at_anchor) and not _in_jaw(match,jaws))):
                    p.disabled=True
                    p.reason='合爪期间原果轨迹中断或无法确认果实随唯一夹爪'
                    return
                if match!=at_anchor:
                    p.transferred=True
                p.last_seen,p.tracked_box=epoch,match
                return
            if epoch<=p.pull_epoch:
                return
            if p.transferred:
                match=_nearby_fruit(p.tracked_box,greens) or surface
                if epoch-p.last_seen>.30 or match is None or not _in_jaw(match,jaws):
                    p.disabled=True
                    p.reason='已离开挂点的原果在下拉中失去连续爪内跟踪'
                    return
                p.tracked_box,p.last_seen=match,epoch
            if p.first_pull_frame is None:
                p.first_pull_frame=epoch
            else:
                p.max_gap=max(p.max_gap,epoch-p.last_pull_frame)
            p.last_pull_frame=epoch
            p.pull_frames+=1
        try:
            if not p.started:
                if p.tracker is None:
                    from detachment import DetachmentTracker
                    p.tracker=DetachmentTracker(p.reference,p.box)
                p.tracker.start_pull(p.pull_epoch)
                p.started=True
            evidence=p.tracker.observe(bgr,epoch,greens,jaws)
            p.reason=evidence.reason or evidence.status
            if evidence.status!='DETACHED' or evidence.epoch!=epoch or len(jaws)!=1:
                return
            event=dict(status='DETACHED',token=p.token,captured=epoch,
                       features=evidence.features,reason=evidence.reason)
        except Exception as exc:
            # An unavailable model cannot interrupt depth analysis or a normal pick.
            with self._changed:
                p.disabled=True
                p.reason=f'离枝视觉不可用：{exc}'
            return
        with self._changed:
            if self._pull is p and p.last_frame==epoch:
                p.event=event

    def _current_report(self, after):
        """Condition held. Check both exposure times, including across a base move."""
        now = time.time()
        valid = []
        for row in self._frames:
            stamp = row['rgb_epoch']
            delta = row.get('pair_delta_ms')
            if (row.get('status') != 'observed' or not isinstance(row.get('depth_frame'), int)
                    or not isinstance(delta, (float, int)) or not math.isfinite(delta)
                    or abs(delta) > self.MAX_PAIR_DELTA_MS):
                continue
            depth_stamp = stamp + delta / 1000
            earliest, latest = min(stamp, depth_stamp), max(stamp, depth_stamp)
            if (earliest >= self._started and earliest > after
                    and now - self.MAX_AGE <= earliest <= latest <= now):
                valid.append(row)
        # A newly interrupted or uncalibrated feed cannot serve its last good frame.
        if not valid or valid[-1] is not self._frames[-1] or len({r['depth_frame'] for r in valid}) < 2:
            return None
        return {'serial': self._serial, 'coordinate_frame': 'camera_right_down_forward_mm',
                'frames': deepcopy(valid)}

    def wait(self, serial, evaluate, *, after=None, cancel=None, timeout=1.0):
        """Evaluate a report, retrying target validation (ValueError) on new frames.

        Set after to the button/base-settled epoch to require exposures strictly
        after that point. With no boundary a still-fresh warm window can be used.
        The evaluator runs outside the producer lock. A changed connection
        cancels the wait even if its replacement uses the same serial.
        """
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError('实时识别等待时间无效')
        if after is not None and not math.isfinite(after):
            raise ValueError('实时识别曝光时间边界无效')
        boundary = float('-inf') if after is None else after
        deadline = time.monotonic() + timeout
        tried = None
        error = None
        with self._changed:
            generation = self._generation
        while True:
            with self._changed:
                if cancel is not None and cancel.is_set():
                    raise InterruptedError('已取消实时识别')
                if self._serial != serial or self._generation != generation or self._serial is None:
                    raise LiveSightUnavailable('实时 RGB-D 相机已暂停、断开或切换')
                report = self._current_report(boundary)
                revision = self._revision
                remaining = deadline - time.monotonic()
                if tried is not None and remaining <= 0 and report is not None and error is not None:
                    raise LiveNoTarget(str(error)) from error
                if report is None or revision == tried:
                    if remaining <= 0:
                        raise LiveSightUnavailable('没有收到足够的新鲜独立 RGB-D 帧')
                    self._changed.wait(min(remaining, .05) if cancel is not None else remaining)
                    continue

            tried = revision
            try:
                result = evaluate(report)
            except ValueError as exc:
                error = exc
                continue
            with self._changed:
                if cancel is not None and cancel.is_set():
                    raise InterruptedError('已取消实时识别')
                if generation != self._generation:
                    raise LiveSightUnavailable('实时 RGB-D 相机连接已改变')
                if revision == self._revision and self._current_report(boundary) is not None:
                    return result
                if time.monotonic() >= deadline:
                    raise LiveSightUnavailable('实时 RGB-D 测量已更新或过期')
