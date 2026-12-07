"""Publish the right scout's exact inference image and status for an SSH/SFTP client."""
import hashlib
import json
import logging
import os
from pathlib import Path
import time

import cv2
import numpy as np

from pick_sight import FRONT_CAMERA_SERIAL, FRONT_LEVELS_MM, vertical
from row_scout import LIMIT_MM, continuous_sighting, middle_lift_deg, sightings, stroke_overtravel


def atomic_file(path, data):
    temp = path.with_name('.'+path.name+'.tmp')
    temp.write_bytes(data)
    os.replace(temp, path)


def target_details(report):
    result = []
    for box, fruit in zip(report.get('yolo_boxes', ()), sightings(report, active=True)):
        fruit=continuous_sighting(fruit)
        height = vertical(fruit.point) if fruit.point is not None else None
        high, low = FRONT_LEVELS_MM
        result.append(dict(bbox=list(map(int,fruit.box)), confidence=fruit.score, class_name='green_mango',
            depth_mm=fruit.surface, height_mm=height, mark=fruit.mark, stroke_mm=fruit.stroke,
            required_stroke_mm=fruit.stroke, excess_mm=stroke_overtravel(fruit.stroke), stroke_limit_mm=LIMIT_MM,
            range_status=box.get('range_status'), reason=fruit.reason,
            details=dict(high_height_mm=high, low_height_mm=low, tolerance_mm=25,
                high_error_mm=None if height is None else round(height-high,1),
                low_error_mm=None if height is None else round(height-low,1),
                lift_deg=middle_lift_deg(height) if fruit.mark==3 else None,
                basis='height_interpolation' if fruit.mark==3 else 'fixed_height',
                surface_support=box.get('support_pixels'), clearance='not_measured',
                camera_center_mm=list(fruit.point) if fruit.point is not None else None)))
    return result


class FieldPreview:
    def __init__(self, folder, journals, link):
        self.folder = Path(folder)
        if not self.folder.exists() and os.name=='posix' and Path('/dev/shm').is_dir():
            memory = Path('/dev/shm')/f'mango-field-preview-{os.getuid()}'
            memory.mkdir(mode=0o700,exist_ok=True)
            self.folder.parent.mkdir(parents=True,exist_ok=True)
            self.folder.symlink_to(memory,target_is_directory=True)
        self.folder.mkdir(parents=True,exist_ok=True)
        self.journals, self.link = Path(journals), link
        self.counter = 0
        self.last_frame = 0.
        self.last_unavailable = 0.
        self.last_run, self.last_pick = None, None
        self.run_id, self.phase = None, 'idle'
        self.last_error_log = 0.
        self.future = None
        self.next_idle = 0.
        for path in sorted(self.journals.glob('run-*.json'),key=lambda p:p.stat().st_mtime,reverse=True):
            self.load_result(path)
            if self.last_run and self.last_pick: break

    def load_result(self,path):
        try:
            d=json.loads(path.read_text(encoding='utf8'))
            timestamp=path.stat().st_mtime
            record=dict(run_id=d['run_id'],phase=d['phase'],s_mm=d.get('last_route_mm'),timestamp=timestamp)
            if d['phase'] in ('done','fault','interrupted') and (self.last_run is None or timestamp>=self.last_run['timestamp']):
                self.last_run=record
            for t in d.get('targets',[]):
                status=t.get('status')
                returned=t.get('pick_result_unix_s')
                if status in ('success','empty') or (status=='unknown_result' and returned is not None):
                    at=returned if returned is not None else timestamp
                    if self.last_pick is None or at>=self.last_pick['timestamp']:
                        self.last_pick={**record,'target_id':t['id'],'status':status,'reason':t.get('reason'),
                                        'timestamp':at,'timestamp_basis':'pick_result' if returned is not None else 'run_journal'}
        except (OSError,ValueError,KeyError):
            pass

    def idle(self,pool,camera):
        now=time.monotonic()
        if self.future is not None:
            if not self.future.done(): return
            try:
                self.future.result()
            except Exception:
                logging.exception('Right camera preview inference failed')
            self.future=None
        if now>=self.next_idle:
            self.next_idle=now+.10
            self.future=pool.submit(camera.read_report,preview_only=True)

    def unavailable(self):
        now=time.monotonic()
        if now-self.last_frame>1.5 and now-self.last_unavailable>1.:
            self.last_unavailable=now
            self.publish(np.zeros((360,640,3),np.uint8),None,None,'camera_unavailable',[])

    def frame(self,bgr,depth,stamp,report=None,*,read_run_id):
        if self.run_id!=read_run_id: return
        if read_run_id is not None: return
        if report is None and self.last_frame and time.monotonic()-self.last_frame<1.5: return
        try:
            targets=target_details(report) if report is not None else []
        except (KeyError,TypeError,ValueError,IndexError):
            logging.exception('Unable to format right camera measurements')
            return
        state=('detected' if targets else 'no_target') if report is not None else 'awaiting_inference'
        self.publish(bgr,depth,stamp,state,targets)
        self.last_frame=time.monotonic()

    def publish(self,bgr,depth,stamp,state,targets):
        # Dashboard I/O failure must not stop acquisition, CAN or route handling.
        try:
            self._publish(bgr,depth,stamp,state,targets)
        except (OSError,cv2.error,ValueError,TypeError):
            now=time.monotonic()
            if now-self.last_error_log>15:
                self.last_error_log=now
                logging.exception('Unable to publish field preview')

    def _publish(self,bgr,depth,stamp,state,targets):
        now=time.time()
        mono=time.monotonic()
        self.counter+=1
        slot=self.counter%3
        image_file=f'frame-{slot}.jpg'
        ok, image=cv2.imencode('.jpg',bgr,[cv2.IMWRITE_JPEG_QUALITY,84])
        if not ok: raise ValueError('JPEG encoding failed')
        image=image.tobytes()
        atomic_file(self.folder/image_file,image)
        m=getattr(self.link,'last_chassis',None)
        row=dict(version=1,frame_id=f'{int((stamp if stamp is not None else mono)*1e9)}-{self.counter}',
                 width=bgr.shape[1],height=bgr.shape[0],timestamp=now,
                 captured_at=now-(mono-stamp) if stamp is not None else None,camera_serial=FRONT_CAMERA_SERIAL,
                 image_file=image_file,image_sha256=hashlib.sha256(image).hexdigest(),
                 state=state,mode='standby' if self.run_id is None else 'patrol',targets=targets,
                 run_id=self.run_id,phase=self.phase,last_run=self.last_run,last_pick=self.last_pick,
                 devices=dict(x5=True,camera=stamp is not None,depth=bool(depth is not None and np.any(depth)),
                              f407=bool(m and 0<=mono-m.received_at<.5)),
                 depth_file=None,depth_sha256=None)
        if depth is not None:
            ok,encoded=cv2.imencode('.png',depth.astype(np.uint16,copy=False),
                [cv2.IMWRITE_PNG_COMPRESSION,1])
            if ok:
                data=encoded.tobytes()
                row['depth_file']=f'depth-{slot}.png'
                row['depth_sha256']=hashlib.sha256(data).hexdigest()
                atomic_file(self.folder/row['depth_file'],data)
        atomic_file(self.folder/'latest.json',json.dumps(row,ensure_ascii=False,allow_nan=False).encode())
