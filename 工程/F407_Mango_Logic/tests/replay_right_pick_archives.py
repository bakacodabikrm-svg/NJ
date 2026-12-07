"""Offline right-camera row replay. All protocol datagrams stay in a memory queue."""
import argparse
from collections import Counter, deque
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import tempfile

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT.parents[1]
sys.path.insert(0, str(PROJECT / 'x5'))

from mango_detector import MODEL, MangoDetector
from observe_pc import RegisteredColor, read_image
from pick_sight import FRONT_CAMERA_SERIAL
from right_arm_scout import RightScout
from right_background import RightBackground
import vision
import wire
from x5_pick_link import ROW_PHASES, RowLink


ARCHIVE = ROOT / '工程/整车调试交接/实测记录'
JAW_EVIDENCE = ARCHIVE / '2026-11-28/R31_4_按键起步/缺深度高度平面回放.json'
OPEN_RUN = ARCHIVE / '2026-11-28/R31_2_空场右移'
RUN = 1396127780
NAMES = {getattr(wire, k): k for k in (
    'ROW_READY_RIGHT', 'ROW_OBSERVE_RIGHT', 'ROW_PLAN', 'ROW_PICK', 'ROW_SKIP', 'ROW_QUERY')}
ZERO = (0, 0, 0)


def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def lines(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8-sig').splitlines() if line]


class MemorySocket:
    def __init__(self):
        self.received = deque()
        self.sent = []

    def send(self, data):
        packet, = wire.Decoder().feed(data)
        assert packet.side == 0, 'Right camera must address the ID1/3/5 arm'
        if packet.op != wire.QUERY:
            self.sent.append((packet, data))
        return len(data)

    def recv(self, size):
        if not self.received:
            raise BlockingIOError
        return self.received.popleft()

    def settimeout(self, seconds):
        pass


class FixedScene:
    """Render independent textured background panels through the actual distorted RGB rays."""
    def __init__(self, cal):
        rays = cal.image_rays((360,640))
        self.u = np.ascontiguousarray(800. + cal.K[0,0]*rays[:,:,0], np.float32)
        self.v = np.ascontiguousarray(350. + cal.K[1,1]*rays[:,:,1], np.float32)
        self.depth = np.where(rays[:,:,1]<-.13,576,np.where(rays[:,:,1]<.14,720,960)).astype(np.uint16)
        self.scale = (cal.K[0,0]/self.depth).astype(np.float32)
        noise = np.random.default_rng(290031).integers(0,256,(700,1600),np.uint8)
        self.texture = cv2.GaussianBlur(noise, (3,3), .65)

    def image(self, station, boxes):
        # As route mileage increases a static fruit (+X in camera) moves right;
        # the physical camera centre therefore moves towards world -X.
        gray = cv2.remap(self.texture,self.u-(station-1000.)*self.scale,self.v,cv2.INTER_LINEAR)
        color = cv2.merge((gray,gray,np.zeros_like(gray)))
        depth = self.depth.copy()
        cv2.rectangle(color,(288,274),(365,350),(30,110,218),-1)
        cv2.rectangle(depth,(288,274),(365,350),225,-1)
        for x,y,r,b in boxes:
            cv2.rectangle(color,(int(x),int(y)),(int(r),int(b)),(0,0,0),-1)
            cv2.rectangle(depth,(int(x),int(y)),(int(r),int(b)),0,-1)
        return color,depth


class Replay:
    def __init__(self, folder, run, cal, *, scene=None):
        self.time = 0.
        self.raw = MemorySocket()
        self.link = RowLink(self.raw, clock=lambda: self.time, right_k1=True)
        self.scout = RightScout(self.link, folder, clock=lambda: self.time, calibration=cal)
        self.run = run
        self.trace = []
        self.scene = scene
        self.background = RightBackground(cal) if scene else None
        self.background_anchors = {}

    def receive(self, pkt, at):
        self.time = at
        self.raw.received.append(wire.encode(pkt))
        for evt in self.link.poll(0):
            self.scout.event(evt)

    def state(self, at, phase, s, speed=0, token=0, yaw=0):
        self.receive(wire.Packet(wire.ROW_STATE_RIGHT_TRIGGER, 0, ROW_PHASES.index(phase),
                                 self.run, round(at*1000), (round(s), round(speed), round(10*yaw)),
                                 (token, 0, -1), 0), at)

    def process(self, at, box_rows, phase, position, speed=0, token=0, yaw=0, source=''):
        # Two bracketing MCU states, exactly as consumed by RowLink.frame_state_at().
        self.state(at-.02, phase, position-speed*.02, speed, token, yaw)
        self.state(at+.02, phase, position+speed*.02, speed, token, yaw)
        report = {'rgb_epoch': at, 'status': 'observed', 'yolo_boxes': [], 'targets': []}
        for box, score, center, depth in box_rows:
            report['yolo_boxes'].append({'xyxy': tuple(map(int, box)), 'score': float(score),
                                         'range_status': 'measured' if depth is not None else 'insufficient_support'})
            if center is not None and depth is not None:
                x,y,r,b = box
                report['targets'].append({'uv':[(x+r)/2, (y+b)/2],
                                          'estimated_center_camera_mm':center, 'surface_optical_z_mm':depth})
        background_audit = None
        if self.background is not None and phase!='wait':
            # The *unwarped* parked fruit photos physically belong to 1000 mm.
            # Preserve that mismatch against the simulated F407 stop rather than
            # giving the estimator ideal pose at either source.
            rendered_s = 1000. if phase=='station' else position
            rectangles = [b['xyxy'] for b in report['yolo_boxes']]
            rgb,depth = self.scene.image(rendered_s, rectangles)
            bg = self.background.update(at,rgb,depth,rectangles)
            report['background_pose'] = bg
            background_audit = {'rendered_route_mm':round(rendered_s,2), 'valid':bg['valid'],
                                'reason':bg.get('reason')}
            if bg['valid']:
                anchor_s=self.background_anchors.setdefault(bg['segment'],rendered_s)
                true_shift=np.array([anchor_s-rendered_s,0.,0.])
                shift=np.array(bg['anchor_from_camera'])[:3,3]
                background_audit.update(segment=bg['segment'], inliers=bg['inliers'],
                                        measured_shift_mm=np.around(shift,2).tolist(),
                                        true_shift_mm=np.around(true_shift,2).tolist(),
                                        pose_error_mm=round(float(np.linalg.norm(shift-true_shift)),2))
        consumed = self.scout.frame(True, report, None)
        if not consumed:
            raise AssertionError('Replayed exposure lacks a bracketing motion state')
        self.scout.tick()
        self.trace.append({'phase':phase, 'capture_s':round(at,3), 'position_mm':round(position,2),
                           'source':source, 'boxes':[list(map(int,b[0])) for b in box_rows],
                           'stereo_mm':[b[3] for b in box_rows],
                           'depth_decision':report.get('depth_decision'),
                           'background':background_audit,
                           'reasons':[t.reason for t in self.scout.journal.inventory.targets]})

    def receipt(self, op, token, status):
        self.receive(wire.Packet(wire.ROW_RECEIPT, 0, status, self.run, token,
                                 ZERO, (op, 0, 0), 0), self.time+.002)

    def packets(self, op):
        return [p for p,_ in self.raw.sent if p.op==op]

    def results(self):
        return {'frames':len(self.trace), 'packet_counts':dict(Counter(NAMES[p.op] for p,_ in self.raw.sent)),
                'plan_pick_packets':[dict(command=NAMES[p.op], side=p.side, target=p.seq, run=p.job,
                                          xyz=p.xyz, claw=p.claw, age_ms=p.age_ms, hex=data.hex(' '))
                                     for p,data in self.raw.sent if p.op in (wire.ROW_PLAN, wire.ROW_PICK)],
                'trace':self.trace}


def continuous(folder, cal, *, mask_all_depth=False):
    meta = load(OPEN_RUN / f'run-{RUN}.json')
    rows = lines(OPEN_RUN / f'right-{RUN}.jsonl')
    uart = (OPEN_RUN/'空场单趟串口_215402.txt').read_text(encoding='utf-8-sig').splitlines()
    poses, headings = [], []
    for line in uart:
        t = datetime.fromisoformat(line.split()[0]).timestamp()
        m = re.search(rf'ROW220 (?:RUN|STOPPED) run={RUN} phase=(\d+) dir=-1 s=(\d+)',line)
        if m and (not poses or t>poses[-1][0]): poses.append((t,int(m[2]),int(m[1])))
        m = re.search(r'IMU yaw_cdeg=(-?\d+)',line)
        if m: headings.append((t,int(m[1])/100.))
    times, positions, phases = np.array(poses).T
    anchors = sorted((t['last_at'],t['last_s']) for t in meta['targets'])
    clock_offsets = [np.interp(s,positions,times)-at for at,s in anchors]
    offset = float(np.median(clock_offsets))
    demo = Replay(folder, RUN, cal)
    begin = rows[0]['capture_monotonic_s']
    demo.process(begin-.12, [], 'wait', 0., source='simulated_initial_handshake')
    for f in rows:
        at = f['capture_monotonic_s']
        t = at+offset
        if t>times[-1]:
            continue
        idx = int(np.clip(np.searchsorted(times,t),1,len(times)-1))
        speed = (positions[idx]-positions[idx-1])/(times[idx]-times[idx-1]) if times[0]<=t else 0.
        s = float(np.interp(t,times,positions))
        phase = 'scout' if t>=times[0] else 'wait'
        boxes = [(b['bbox'], b['score'], None if mask_all_depth else b['camera_center_mm'],
                  None if mask_all_depth else b['optical_surface_mm']) for b in f['targets']]
        yaw = float(np.interp(t,*np.array(headings).T))
        demo.process(at,boxes,phase,s,speed,yaw=yaw,source='original_x5_frame_with_interpolated_chassis_state')
    demo.state(demo.time+.08,'fault',positions[-1])
    result = demo.results()
    result.update(original_run=RUN, mask_all_depth=mask_all_depth,
                  raw_frames=len(rows), raw_box_count=sum(len(r['targets']) for r in rows),
                  raw_measured=sum(b['optical_surface_mm'] is not None for r in rows for b in r['targets']),
                  original_last_token=meta['last_token'], original_terminal=meta['phase'],
                  uart_terminal_s_mm=poses[-1][1], uart_terminal_reason='KEY STOP',
                  sources=[str(p.relative_to(ARCHIVE)) for p in [OPEN_RUN/f'run-{RUN}.json',
                           OPEN_RUN/f'right-{RUN}.jsonl',OPEN_RUN/'空场单趟串口_215402.txt']],
                  pose_reconstruction={'matched_native_anchor_count':len(anchors),
                                       'clock_offset_range_ms':round(np.ptp(clock_offsets)*1000.,2),
                                       'note':'Interpolated archived UART mm and IMU yaw, aligned by native X5 last_at/last_s track anchors. Per-frame state and MCU timing were not recorded.'})
    return result


def fixture(folder, cal, detector, mark, trial, *, scene=None):
    record = next(row for row in load(JAW_EVIDENCE)['trials']
                  if row['label_mark']==mark and row['trial']==trial and row['verified_outcome']=='gripped_and_detached')
    base = ARCHIVE/'2026-11-27'/record['series']
    rows = lines(base/'画面时标.jsonl')
    stamp = record['fruit_rgb_epoch']
    # Only actual, different source images. No repeated still frame is used as a parked observation.
    frames = [r for r in rows if stamp-.08<=r['t']<=stamp+1.8]
    parked = []
    for r in frames:
        if parked and r['t']-parked[-1][0]['t']<.089:
            continue
        boxes = detector.detect(read_image(base/'原始画面'/r['file'],cv2.IMREAD_COLOR))
        parked.append((r,[(b.xyxy,b.score,None,None) for b in boxes]))
    if len(parked)<6 or len(parked[0][1])!=1:
        return {'original_trial':trial, 'original_fruit_level':mark, 'frames':0,
                'packet_counts':{}, 'plan_pick_packets':[], 'trace':[],
                'excluded':'insufficient_single_target_or_distinct_parked_frames'}
    box,score,_,_ = parked[0][1][0]
    x,y,r,b = box
    # Only the simulated scene generator uses measured depth. Never include it in a frame report.
    # A 3D lateral translation of the observed fruit projects the four box corners in each view.
    center_z = record['camera_surface_mm']*(1+.42*min(r-x,b-y)/cal.K[0,0])
    corners=np.array([cal.point(uv,center_z) for uv in ((x,y),(r,y),(x,b),(r,b))])
    dock = 1000.
    demo = Replay(folder, 2900+mark, cal, scene=scene)
    demo.process(1.,[],'wait',700.,source='simulated_initial_handshake')
    plan = []
    for k in range(31):
        s = dock-180+8*k
        at = 1.2+.1*k
        xy = np.array([cal.pixel(pt+np.array([s-dock,0,0]))[0] for pt in corners])
        ext = np.rint(np.r_[xy.min(axis=0),xy.max(axis=0)]).astype(int)
        demo.process(at,[(tuple(ext),score,None,None)],'scout',s,80,
                     source='synthetic_translated_original_box')
        plan = demo.packets(wire.ROW_PLAN)
        if plan: break
    station = None
    if plan:
        token,station = plan[0].seq,plan[0].xyz[0]
        demo.receipt(wire.ROW_PLAN,token,1)
        # Approach the requested stop in the simulated encoder frame.
        start_s=s
        approach_steps=max(1,math.ceil(abs(station-start_s)/8))
        for i in range(1,approach_steps+1):
            s = start_s+(station-start_s)*i/approach_steps
            at+=.10
            xy=np.array([cal.pixel(pt+np.array([s-dock,0,0]))[0] for pt in corners])
            ext=tuple(np.rint(np.r_[xy.min(axis=0),xy.max(axis=0)]).astype(int))
            demo.process(at,[(ext,score,None,None)],'approach',s,60,token,
                         source='synthetic_translated_original_box')
        at+=.15
        demo.state(at,'station',station,token=token)
        start=at+.1
        for frame, boxes in parked:
            demo.process(start+frame['t']-parked[0][0]['t'],boxes,'station',station,token=token,
                         source=str((base/'原始画面'/frame['file']).relative_to(ARCHIVE)))
            if demo.packets(wire.ROW_PICK): break
    result=demo.results()
    picks=demo.packets(wire.ROW_PICK)
    assert len(plan)<=1 and len(picks)<=1
    if picks:
        assert plan and picks[0].seq==plan[0].seq and picks[0].job==plan[0].job
        assert result['trace'][-1]['phase']=='station' and 0<=picks[0].claw[1]<=2000
        assert all(z is None for f in result['trace'] for z in f['stereo_mm'])
    result.update(original_trial=trial, original_fruit_level=mark, original_pose_file=record['original_rgb'],
                  held_out_stereo_mm=record['camera_surface_mm'], synthetic_zero_station_mm=dock,
                  simulated_requested_station_mm=station, stationary_depth_input='none',
                  station_minus_original_pose_mm=station-dock if station is not None else None,
                  within_10mm_splice_tolerance=station is not None and abs(station-dock)<=10,
                  verified_protocol_mark=picks[0].claw[0] if picks else None,
                  verified_protocol_extension_mm=picks[0].claw[1]/10 if picks else None,
                  note='Synthetic translation of first real box and simulated waiting/moving/parked F407 packets; stationary inputs are distinct unwarped original images with YOLO rerun. No physical travel or grasp took place.')
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    cal=RegisteredColor(vision.read_factory(FRONT_CAMERA_SERIAL,ROOT/'rdk_x5_dev/yolo26')).cal
    scene=FixedScene(cal)
    detector=MangoDetector()
    trials=[(r['label_mark'],r['trial']) for r in load(JAW_EVIDENCE)['trials']
            if r['use_for_replay'] and r['verified_outcome']=='gripped_and_detached']
    with tempfile.TemporaryDirectory() as temp:
        results={'protocol_bytes':wire.SIZE, 'serial':FRONT_CAMERA_SERIAL, 'continuous':continuous(Path(temp)/'native',cal),
                 'continuous_depth_masked':continuous(Path(temp)/'masked',cal,mask_all_depth=True),
                 'controlled_composites':[fixture(Path(temp)/f'controlled-{m}-{trial}',cal,detector,m,trial)
                                          for m,trial in trials],
                 'controlled_with_background':[fixture(Path(temp)/f'background-{m}-{trial}',cal,detector,m,trial,scene=scene)
                                               for m,trial in trials]}
    assets=[Path(__file__), MODEL, JAW_EVIDENCE, OPEN_RUN/f'right-{RUN}.jsonl',
            *(PROJECT/'x5'/name for name in ('right_arm_scout.py','right_background.py','depthless_scout.py','row_scout.py','x5_pick_link.py','wire.py'))]
    hashes={path.relative_to(ROOT).as_posix():hashlib.sha256(path.read_bytes()).hexdigest() for path in assets}
    results={'sha256':hashes,'method':{'archive_only':True, 'network_and_actuators':'unused; in-memory v2 packet encoding, CRC decoding and simulated F407 replies only',
                       'sample_selection':'All historical gripped-and-detached trials with a single raw RGB box time-matched within 100 ms in the paired 11/27 height-plane replay.',
                       'controlled_motion':'Every source pose is assigned the same 1000 mm route marker. Starting 180 mm upstream, simulate 8 mm per 0.1 s of horizontal motion as positive camera X. Reproject real box corners using original trial stereo distance only to render the simulated scene. The scouting/parked estimator receives no fruit depth; yaw is zero, no background motion fit is injected.',
                       'controlled_background':'Second arm of this paired replay adds three static textured panels at 576/720/960 mm, rendered from calibrated distorted camera rays. Fruit rectangle has zero depth and moving near-field claw geometry is excluded. Production RightBackground.update estimates every transform from these images and background depth. During parked replay the synthetic background is rendered at exactly 1000 mm to match the unwarped original images, even when the board reports a different stop. Known synthetic camera shift is used only for auditing independently of estimation.',
                       'splice_rule':'A reported PICK is a strict protocol positive only when the requested stop is within 10 mm of the fixed 1000 mm marker where the unwarped stationary source images belong. A larger splice mismatch is reported separately, even if the program emitted a packet. Distance threshold uses the existing station alignment window; it is not a physical gripper error measurement.',
                       'what_was_verified':'RightScout.event/frame/tick and RowLink encoding; distinct eyes-open original parked frames run through current YOLO. No passing fixture establishes a physical harvest success. Historical success examples overlap the source of the grasp windows.',
                       'reproduction':'py -3.13 工程/F407_Mango_Logic/tests/replay_right_pick_archives.py OUTPUT.json'},
             **results}
    for key,label in [('controlled_composites','summary'),('controlled_with_background','background_summary')]:
        rows=results[key]
        emitted=[r for r in rows if r.get('verified_protocol_mark') is not None]
        matches=[r for r in emitted if r['within_10mm_splice_tolerance']]
        results[label]={'controlled_trials':len(rows),'plans':sum(bool(r['packet_counts'].get('ROW_PLAN')) for r in rows),
                        'picks':len(emitted),'picks_within_10mm_splice':len(matches),
                        'strict_high':sum(r['verified_protocol_mark']==1 for r in matches),
                        'strict_low':sum(r['verified_protocol_mark']==2 for r in matches),
                        'strict_triangulated':sum(r['trace'][-1]['depth_decision'].get('range_basis')=='background_triangulation' for r in matches),
                        'level_mismatches':sum(r['original_fruit_level']!=r['verified_protocol_mark'] for r in emitted)}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(results,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf8')
    print('Original / all-depth-masked replay:',results['continuous']['packet_counts'],results['continuous_depth_masked']['packet_counts'])
    print('Controlled fixtures:',results['summary'],results['background_summary'])


if __name__=='__main__':
    main()

