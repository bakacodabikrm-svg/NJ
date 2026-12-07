"""PC RGB-D analysis and operator-triggered pick submissions on the F407 console UART."""
from dataclasses import dataclass
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import wire
from arm_geometry import MAX_PICK_STROKE_MM, jaw_reach_mm, require_pc_pick_axis

MAX_AGE = 5.0
REPLIES = {9:'已收件，当前固件仅记录目标', 10:'采摘状态机已接单，等待视觉复核',
           11:'底盘或机械臂忙', 12:'拒绝：目标参数或几何不符', 13:'机械臂或底盘尚未就绪',
           14:'拒绝：目标过期或任务号较旧'}


@dataclass(frozen=True)
class Target:
    extend_id: int
    mark: int
    extension_dmm: int
    xyz: tuple | None
    taught_z: int
    captured: float | None
    track_id: str = ''

    def label(self):
        stroke=self.extension_dmm/10
        return f'ID{self.extend_id} · 果{self.mark} · 滑台 {stroke:.1f} mm · 含爪总长 {jaw_reach_mm(stroke):.1f} mm'

def mark_length(arm, mark, length, captured=None, track_id=''):
    if type(arm) is not int or arm not in (3,4) or type(mark) is not int or mark not in (1,2):
        raise ValueError('请选择伸缩臂 ID3 / ID4 和上果 / 下果')
    limit=MAX_PICK_STROKE_MM[arm]
    if type(length) not in (int,float) or not 0<=length<=limit:
        raise ValueError(f'ID{arm} 从内端前进的长度应在 0～{limit} mm 之间')
    return Target(arm,mark,round(length*10),None,0,captured,track_id)


def check_target_camera(data, arm):
    sources={data[k].strip() for k in ('serial','camera_serial','source_serial','source_camera_serial')
             if isinstance(data.get(k),str) and data[k].strip()}
    if len(sources)>1:
        raise ValueError('目标的来源相机序列号互相冲突')
    if arm==3 and 'AY44C3300NN' in sources:
        raise ValueError('AY44C3300NN 属于另一相机，ID3 使用 AY4J53100HG 的目标')


def read_result(path, default_arm=3):
    """Read the latest atomic output of another PC vision program."""
    r=json.loads(Path(path).read_text(encoding='utf-8-sig'))
    if not isinstance(r,dict) or not {'fruit_mark','extension_mm'}<=r.keys():
        raise ValueError('目标文件需要 fruit_mark（1 上果、2 下果）和 extension_mm（毫米）')
    captured,track=r.get('captured_at'),r.get('track_id','')
    if ('captured_at' in r and (type(captured) not in (int,float) or not math.isfinite(captured))
            or 'track_id' in r and (not isinstance(track,str) or not track.strip() or captured is None)):
        raise ValueError('视觉输出中的跟踪编号或曝光时间无效')
    arm=r.get('extend_id',default_arm)
    check_target_camera(r,arm)
    return mark_length(arm,r['fruit_mark'],r['extension_mm'],captured,track)


def analyze(report, cfg):
    import numpy as np
    import vision
    if not cfg['serial'] or report['serial'] != cfg['serial'] or report['coordinate_frame'] != 'camera_right_down_forward_mm':
        raise ValueError('相机序列号或坐标系与标定不符')
    arm=cfg['extend_id']
    check_target_camera(cfg,arm)
    check_target_camera(report,arm)
    sign=cfg['outward_body_y_sign']
    if arm not in (3,4) or sign not in (-1,1):
        raise ValueError('标定必须指定 ID3 / ID4 及车体 Y 轴上的外伸方向')
    # Use the same rigid-transform and height-band validation as the live observer.
    mount=vision.Calibration(np.eye(3),cfg['body_from_camera']).body_from_camera
    tuning=vision.Tuning(fruit_mark_z_mm=cfg['fruit_mark_z_mm'],
                         capture_center_tolerance_mm=cfg['capture_center_tolerance_mm'])
    origin_y,plane_x=float(cfg['retracted_jaw_y_mm']),float(cfg['arm_plane_x_mm'])
    if not tuning.fruit_mark_z_mm or not all(map(math.isfinite,(origin_y,plane_x))):
        raise ValueError('缺少内端爪心或果位标定')

    def candidates(frame):
        result=[]
        for item in frame['targets']:
            if not 0 < item.get('yolo_score',0) <= 1 or not item.get('surface_optical_z_mm',0)>0:
                continue
            c=np.asarray(item['estimated_center_camera_mm'],dtype=float)
            if c.shape!=(3,) or not np.isfinite(c).all() or c[2]<=0:
                continue
            xyz=mount[:3,:3]@c+mount[:3,3]
            mark=tuning.fruit_mark(xyz[2])
            length=sign*(xyz[1]-origin_y)
            if (mark and abs(xyz[0]-plane_x)<=tuning.capture_center_tolerance_mm[0]
                    and 0<=length<=MAX_PICK_STROKE_MM[arm]):
                result.append(Target(arm,mark,round(length*10),tuple(round(float(v)) for v in xyz),
                                     round(tuning.fruit_mark_z_mm[mark-1]),frame['rgb_epoch']))
        return result

    observed=[f for f in report['frames'] if f['status']=='observed']
    if len(observed)<2:
        return []
    newest=observed[-1]
    if report['frames'][-1]['rgb_epoch']-newest['rgb_epoch']>.16:
        return []
    previous=next((f for f in reversed(observed[:-1]) if f['depth_frame']!=newest['depth_frame']
                   and 0<newest['rgb_epoch']-f['rgb_epoch']<=.4),None)
    if previous is None:
        return []
    old,new=candidates(previous),candidates(newest)
    tolerance=min(15.,min(tuning.capture_center_tolerance_mm))
    def matches(a,b):
        return a.mark==b.mark and math.dist(a.xyz,b.xyz)<=tolerance
    result=[]
    for target in new:
        peers=[a for a in old if matches(a,target)]
        if len(peers)==1 and sum(matches(peers[0],b) for b in new)==1:
            result.append(target)
    return result


def capture_targets(profile):
    cfg=json.loads(Path(profile).read_text(encoding='utf-8-sig'))
    if cfg.get('mounts_file'):
        mounts=Path(profile).resolve().parent/cfg['mounts_file']
        cfg['body_from_camera']=json.loads(mounts.read_text(encoding='utf-8-sig'))[cfg['serial']]['body_from_camera']
    required=('serial','extend_id','body_from_camera','outward_body_y_sign','arm_plane_x_mm',
              'retracted_jaw_y_mm','fruit_mark_z_mm','capture_center_tolerance_mm','sdk_dir')
    missing=[k for k in required if cfg.get(k) is None]
    if missing:
        raise ValueError('标定尚未填写：'+', '.join(missing))
    return analyze(camera_report(cfg['serial'],cfg['sdk_dir'],cfg.get('winrt_dir')),cfg)


@lru_cache(maxsize=1)
def _mango_detector():
    from mango_detector import MangoDetector
    return MangoDetector()


def camera_report(serial,sdk_dir=None,winrt_dir=None,*,grasp_marker=False,capture_seconds=1.5):
    import observe_pc
    from capture_pc import discover_sdk
    from pick_sight import FRONT_CAMERA_SERIAL
    root=Path(__file__).resolve().parent
    sdk_dir=discover_sdk(sdk_dir)
    detector=None if grasp_marker else _mango_detector()
    env=os.environ.copy()
    if winrt_dir:
        env['PYTHONPATH']=os.pathsep.join(filter(None,(winrt_dir,env.get('PYTHONPATH'))))
    with tempfile.TemporaryDirectory(prefix='mango_pc_pick_') as directory:
        burst=Path(directory)/'rgbd'
        args=[sys.executable,str(root/'capture_pc.py'),'--out',str(burst),'--serial',serial,
              '--sdk-dir',str(sdk_dir),'--select-calibrated-profile','--seconds',str(capture_seconds)]
        if serial==FRONT_CAMERA_SERIAL and not grasp_marker:
            args.append('--preserve-depth-detail')
        run=subprocess.run(args,env=env,capture_output=True,timeout=25,
                           creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        if run.returncode:
            raise RuntimeError(run.stderr.decode(errors='replace').strip()[-600:] or 'RGB-D 采集失败')
        # Leave time for the result to be used. Suggestions only compare a recent
        # 0.4 s window, with up to another 0.16 s for the last synchronized frame.
        return observe_pc.observe(burst,root.parents[2]/'rdk_x5_dev'/'yolo26',stride=2,
                                  detector=detector,grasp_marker=grasp_marker,
                                  recent_seconds=None if grasp_marker else .65)


def reacquire(selected, candidates):
    matches=[t for t in candidates if t.extend_id==selected.extend_id and t.mark==selected.mark
             and math.dist(t.xyz,selected.xyz)<=15]
    if len(matches)!=1:
        raise ValueError('目标已移动、被遮挡或存在多个匹配，请重新分析选果')
    return matches[0]


def submit(port,target,job,now=time.time,*,cancel=None):
    require_pc_pick_axis(target.extend_id)
    if (target.extend_id not in (3,4) or target.mark not in (1,2)
            or not isinstance(target.extension_dmm,int)
            or not 0<=target.extension_dmm<=round(10*MAX_PICK_STROKE_MM[target.extend_id])
            or not isinstance(job,int) or not 0<job<=0xffffffff):
        raise ValueError('机械臂、果位、绝对伸长量或任务号无效')
    age=0 if target.captured is None and target.xyz is None else now()-target.captured
    if not 0<=age<=MAX_AGE:
        raise ValueError('视觉结果已过期，请重新分析')
    pkt=wire.Packet(8,target.extend_id-3,15 if target.xyz is None or target.track_id else 2,job,job,target.xyz or (0,0,0),
                    (target.mark,target.extension_dmm,target.taught_z),math.ceil(age*1000))
    line=b'pick '+wire.encode(pkt).hex().encode('ascii')+b'\n'
    if cancel is not None and cancel.is_set():
        raise InterruptedError('已取消发送')
    if port.write(line)!=len(line):
        raise OSError('串口写入不完整，执行状态未知')
    deadline=time.monotonic()+1.5
    while time.monotonic()<deadline:
        line=port.readline().strip()
        if not line.startswith(b'pick! ') or len(line)!=6+2*wire.SIZE:
            continue
        try:
            replies=wire.Decoder().feed(bytes.fromhex(line[6:].decode('ascii')))
        except (ValueError,UnicodeError):
            continue
        for ack in replies:
            if (ack.op==9 and ack.job==job and ack.seq==job and ack.side==pkt.side
                    and ack.xyz==pkt.xyz and ack.claw==pkt.claw and ack.status in REPLIES):
                return REPLIES[ack.status]
    raise TimeoutError('未收到匹配回执，执行状态未知。已停止重发')
