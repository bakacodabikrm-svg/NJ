"""RDK X5: two registered depth streams, one framed UART to F407."""
import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

try:
    from . import vision, wire
except ImportError:  # run as python3 service.py on the X5
    import vision
    import wire


OPERATIONS = {1:'SCOUT',2:'RECHECK',3:'GRIP',4:'DETACH',5:'RELEASE',6:'APPROACH',7:'AT_FRUIT'}
STATUS = {'UNKNOWN':1,'TARGET':2,'GRIPPED':3,'DETACHED':4,'ATTACHED':5,'RELEASED':6,
          'TARGET_AT_BOTTOM':7,'IN_JAW':8}


@dataclass
class SideView:
    camera: object
    observer: object
    arm_plane_x_mm: float
    y_range_mm: tuple
    z_range_mm: tuple
    scout_shift_mm: float = 0           # same as F407 allowable approach toward this ridge

    def rank(self, target):
        x,y,z = target.xyz_mm
        if not (self.y_range_mm[0] <= y <= self.y_range_mm[1]
                and self.z_range_mm[0] <= z <= self.z_range_mm[1]):
            return math.inf
        return abs(x-self.arm_plane_x_mm)

    def upcoming(self, target, request_xyz):
        direction, plane, lookahead = request_xyz
        x,y,z=target.xyz_mm
        low,high=self.y_range_mm
        if low>0:
            high+=self.scout_shift_mm
        else:
            low-=self.scout_shift_mm
        if (direction not in (-1,1) or lookahead<=0 or not low<=y<=high
                or not self.z_range_mm[0]<=z<=self.z_range_mm[1]):
            return math.inf
        along = direction*(target.xyz_mm[0]-plane)
        return abs(along) if -12 <= along <= lookahead else math.inf


class Service:
    """One pending capture per arm; both cameras progress without blocking."""
    def __init__(self, sides, *, clock=time.monotonic, timeout_s=.15):
        self.sides, self.clock, self.timeout_s = sides, clock, timeout_s
        self.pending = [None,None]
        self.decoder = wire.Decoder()

    def _reply(self, req, result, target, captured, arrival):
        now = self.clock()
        age_ms = 0 if captured is None else max(0,math.ceil((now-captured)*1000))
        if age_ms > 160 or now-arrival >= self.timeout_s:
            result,target,age_ms = 'UNKNOWN',None,0
        xyz = (0,0,0) if target is None else tuple(int(round(v)) for v in target.xyz_mm)
        aim = (0,0,0)
        if req.op==6 and result in ('TARGET','TARGET_AT_BOTTOM'):
            aim = (target.fruit_mark, 0, int(round(target.grasp_z_mm)))
        return wire.encode(wire.Packet(req.op,req.side,STATUS[result],req.job,req.seq,
                                       xyz,aim,age_ms))

    def _observations(self, incoming):
        for req in self.decoder.feed(incoming):
            if req.status != 0 or req.op not in OPERATIONS or req.side not in (0,1):
                continue
            prior = self.pending[req.side]
            if prior is None or prior[0] != req:
                # A newer poll supersedes the outstanding transaction on this side.
                self.pending[req.side] = (req,self.clock())
        for side,pending in enumerate(self.pending):
            if pending is None:
                continue
            req, arrival = pending
            t = self.clock()
            if t-arrival >= self.timeout_s:
                self.pending[side] = None
                yield req,'UNKNOWN',None,None,arrival
                continue
            view = self.sides[side]
            frame = view.camera.read()
            if frame is None or frame.captured_s < arrival:
                continue
            now = self.clock()
            rank = (lambda target: view.upcoming(target,req.xyz)) if req.op==1 else view.rank
            status,target = view.observer.inspect(OPERATIONS[req.op],req.job,req.xyz,frame,now,
                                                   req.claw,rank=rank)
            if req.op in (1,2,6,7) and target is not None and not math.isfinite(rank(target)):
                status,target = 'UNKNOWN',None
            self.pending[side] = None
            yield req,status,target,frame.captured_s,arrival

    def pump(self, incoming=b'', *, send=None):
        observations = self._observations(incoming)
        if send is None:
            # Batch callers take possession only after both cameras finish.
            ready = list(observations)
            return b''.join(self._reply(*item) for item in ready)
        for item in observations:
            send(self._reply(*item))


def load_views(config, factory, mounts, shm, stream_map=None, detector=None):
    cfg = json.loads(Path(config).read_text())
    views = []
    seen_indices,seen_serials = set(),set()
    stream_map=stream_map or Path(factory)/'rgbd_status.json'
    for label in ('left','right'):
        s = cfg[label]
        serial = s['serial']
        index = s['stream_index']
        if index in seen_indices or serial in seen_serials:
            raise ValueError('Each side needs a distinct stream_index and a distinct camera serial')
        seen_indices.add(index)
        seen_serials.add(serial)
        cal = vision.load_shared_calibration(serial,factory,mounts)
        tuning = vision.Tuning(**s.get('vision',{}))
        if not (all(v>0 and math.isfinite(v) for v in (tuning.tool_half_width_mm,
                tuning.tool_half_height_mm,tuning.tool_half_depth_mm,tuning.finger_half_mm,
                tuning.pull_mm,tuning.inspect_approach_mm)) and tuning.body_clear_y_mm>=0):
            raise ValueError('Invalid measured jaw envelope, pull stroke or interior boundary')
        y,z = tuple(s['y_range_mm']),tuple(s['z_range_mm'])
        if (len(y)!=2 or len(z)!=2 or not y[0]<y[1] or not z[0]<z[1]
                or (label=='left' and y[0]<=0) or (label=='right' and y[1]>=0)):
            raise ValueError('Reach limits must use body coordinates (left +Y)')
        pads = s.get('finger_hsv')
        shift=float(s.get('scout_shift_mm',0))
        if not math.isfinite(shift) or not 0<=shift<=30:
            raise ValueError('Configure scout_shift_mm in 0..30 mm to match F407')
        cam=vision.SharedCamera(index,shm,serial=serial,size=cal.image_size,map_path=stream_map)
        views.append(SideView(cam,vision.JobVision(cal,pads,tuning,detector),
                              float(s['arm_plane_x_mm']),y,z,shift))
    return views


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',required=True)
    parser.add_argument('--baud',type=int,default=115200)
    parser.add_argument('--views',required=True,help='per-side physical configuration JSON')
    parser.add_argument('--mounts',required=True,help='camera-to-body measured transform JSON')
    parser.add_argument('--factory',default='/home/sunrise/projects/mango_robot/dual_camera')
    parser.add_argument('--shm',default='/dev/shm')
    parser.add_argument('--stream-map',help='capture process live stream identity JSON; defaults to factory_dir/rgbd_status.json')
    parser.add_argument('--mango-model',type=Path,help='optional trained green_mango ONNX detector')
    args = parser.parse_args()
    import serial
    detector = None
    if args.mango_model is not None:
        try:
            from .mango_detector import MangoDetector
        except ImportError:
            from mango_detector import MangoDetector
        detector = MangoDetector(args.mango_model)
    service = Service(load_views(args.views,args.factory,args.mounts,args.shm,args.stream_map,detector))
    with serial.Serial(args.port,args.baud,timeout=0,write_timeout=.25) as port:
        try:
            while True:
                service.pump(port.read(min(4096,port.in_waiting)),send=port.write)
                time.sleep(.002)
        except KeyboardInterrupt:
            return


if __name__=='__main__':
    main()
