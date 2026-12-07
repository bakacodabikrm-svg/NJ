"""Camera suggestions for the fixed bench camera. All distances are millimetres."""
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
from pathlib import Path
from statistics import median

import mango_detector
from arm_geometry import MAX_PICK_STROKE_MM
from mango_detector import height_from_camera


# The installed camera looks along the outward rail from above the body centre.
FRONT_CAMERA_SERIAL = 'AY4J53100HG'
# Both fruit levels were independently observed in the mounted camera's RGB-D burst.
FRONT_LEVELS_MM = (462., 369.)
FRONT_PITCH = math.radians(35)
FRONT_CAMERA_HEIGHT_MM = 630.
FRONT_FOCAL_PX = 359.6047058
# Measured optical fruit-surface depth -> successful ID3 stroke from its inner end.
FRONT_DEPTH_STROKES = {1: ((189,105.),(256,180.),(276,200.)), 2: ((273,160.),)}


@dataclass(frozen=True)
class FrontCameraMount:
    """Mounted front camera pose, lateral slip envelope, and motor-to-jaw reference."""
    pitch_deg: float = 35.0
    camera_height_mm: float = 630.0
    levels_mm: tuple = FRONT_LEVELS_MM
    speed_range: tuple = (0.70, 1.30)
    view_rate_range: tuple = (0.55, 1.35)
    motor_default_x_mm: float = -79.4
    motor_to_jaw_offset_mm: float = 200.0
    outward_offsets_mm: dict | None = None
    description: str = 'legacy_35deg_630mm'

    @property
    def pitch_rad(self):
        return math.radians(self.pitch_deg)


_ACTIVE_MOUNT = FrontCameraMount()


def get_front_mount():
    return _ACTIVE_MOUNT


def set_front_mount(mount):
    global _ACTIVE_MOUNT
    if not isinstance(mount, FrontCameraMount):
        raise TypeError('Expected FrontCameraMount')
    previous = _ACTIVE_MOUNT
    _ACTIVE_MOUNT = mount
    mango_detector.DEFAULT_CAMERA_HEIGHT_MM = float(mount.camera_height_mm)
    mango_detector.DEFAULT_CAMERA_PITCH_RAD = float(mount.pitch_rad)
    return previous


@contextmanager
def use_front_mount(mount):
    previous = set_front_mount(mount)
    try:
        yield mount
    finally:
        set_front_mount(previous)


def load_front_mount(path):
    """Load and validate a front camera mount specification from JSON."""
    data = json.loads(Path(path).read_text(encoding='utf8'))
    pitch_deg = float(data['pitch_deg'])
    camera_height_mm = float(data['camera_height_mm'])
    levels_raw = data.get('levels_mm', FRONT_LEVELS_MM)
    levels_mm = (float(levels_raw[0]), float(levels_raw[1]))
    sr_raw = data.get('speed_range', (0.70, 1.30))
    speed_range = (float(sr_raw[0]), float(sr_raw[1]))
    vr_raw = data.get('view_rate_range', (0.55, 1.35))
    view_rate_range = (float(vr_raw[0]), float(vr_raw[1]))
    motor_default_x_mm = float(data.get('motor_default_x_mm', -79.4))
    motor_to_jaw_offset_mm = float(data.get('motor_to_jaw_offset_mm', 200.0))
    if not (-85. < pitch_deg < 85.) or not (math.isfinite(camera_height_mm) and camera_height_mm > 0.):
        raise ValueError('Invalid front mount pitch_deg or camera_height_mm')
    if not (all(math.isfinite(v) for v in levels_mm) and levels_mm[0] > levels_mm[1]):
        raise ValueError('Invalid front mount levels_mm')
    for name, pair in (('speed_range', speed_range), ('view_rate_range', view_rate_range)):
        if not (all(math.isfinite(v) for v in pair) and 0. < pair[0] < pair[1]):
            raise ValueError(f'Invalid front mount {name}')
    if not (math.isfinite(motor_default_x_mm) and math.isfinite(motor_to_jaw_offset_mm)):
        raise ValueError('Invalid motor reference constants')
    offsets_raw = data.get('outward_offsets_mm')
    offsets = None
    if offsets_raw is not None:
        offsets = {}
        for k, v in offsets_raw.items():
            mark = int(k)
            val = float(v)
            if not math.isfinite(val):
                raise ValueError(f'Invalid outward offset for mark {k}')
            offsets[mark] = val
    return FrontCameraMount(
        pitch_deg=pitch_deg,
        camera_height_mm=camera_height_mm,
        levels_mm=levels_mm,
        speed_range=speed_range,
        view_rate_range=view_rate_range,
        motor_default_x_mm=motor_default_x_mm,
        motor_to_jaw_offset_mm=motor_to_jaw_offset_mm,
        outward_offsets_mm=offsets,
        description=str(data.get('description', Path(path).name)),
    )


def front_pitch():
    return _ACTIVE_MOUNT.pitch_rad


def front_camera_height():
    return _ACTIVE_MOUNT.camera_height_mm


def front_levels():
    return _ACTIVE_MOUNT.levels_mm


def front_speed_range():
    return _ACTIVE_MOUNT.speed_range


def front_view_rate_range():
    return _ACTIVE_MOUNT.view_rate_range


def front_outward_offset(mark):
    if _ACTIVE_MOUNT.outward_offsets_mm is None:
        return None
    return _ACTIVE_MOUNT.outward_offsets_mm.get(mark)


def calibrated_stroke(mark, surface_mm):
    """Convert the displayed optical depth, without extrapolating past samples."""
    if not math.isfinite(surface_mm):
        return None
    depth = round(surface_mm)
    samples = FRONT_DEPTH_STROKES.get(mark, ())
    for observed, stroke in samples:
        if depth == observed:
            return stroke
    for (a, x), (b, y) in zip(samples, samples[1:]):
        if a < depth < b:
            return round(x+(depth-a)*(y-x)/(b-a), 1)
    return None


def stroke_suggestion(mark,surface_mm,arm=3):
    if mark not in FRONT_DEPTH_STROKES:
        return None,'果位未确认',False
    if not math.isfinite(surface_mm) or surface_mm<=0:
        return None,'没有有效果面深度',False
    length=calibrated_stroke(mark,surface_mm)
    limit=MAX_PICK_STROKE_MM[arm]
    estimate=length is None and mark==2
    if estimate:
        ref_depth,ref_stroke=FRONT_DEPTH_STROKES[2][0]
        length=round(ref_stroke+(surface_mm-ref_depth)/math.cos(front_pitch()),1)
    if length is None:
        if mark==1 and surface_mm>FRONT_DEPTH_STROKES[1][-1][0]:
            return limit,f'果面超出上果标定深度，按 {limit:g} mm 行程封顶',True
        return None,'上果已验证深度 189～276 mm',False
    if length>limit:
        return limit,f'预估需 {length:.1f} mm，按 {limit:g} mm 行程封顶',estimate
    if length<0:
        return None,'果实比夹爪内端还近',False
    return length,'按下果固定高度估算，待实车核对' if estimate else '',estimate


def vertical(point):
    return height_from_camera(
        point,
        camera_height_mm=front_camera_height(),
        pitch_rad=front_pitch(),
    )['estimated_height_mm']


def outward_mm(point, *, pitch_rad=None):
    _,down,forward=point
    pitch = front_pitch() if pitch_rad is None else pitch_rad
    return forward*math.cos(pitch)-down*math.sin(pitch)


def geometric_stroke(mark, point):
    """Outward stroke from horizontal camera-to-jaw offset when configured on the mount."""
    offset = front_outward_offset(mark)
    if offset is None or point is None:
        return None
    return round(outward_mm(point) - offset, 1)


def fruit_level(point,bands):
    matches=[i for i,h in enumerate(bands or (),1) if abs(h-vertical(point))<=25]
    return matches[0] if len(matches)==1 else None


def surface_centre(box, focal_px=FRONT_FOCAL_PX):
    if box.get('range_status')!='measured':
        return None
    x,y,r,b=box['xyxy']
    depth=box['surface_optical_z_mm']
    diameter=min(r-x,b-y)*depth/focal_px
    if not 14<=diameter<=92:
        return None
    scale=1+.42*diameter/depth
    return tuple(v*scale for v in box['surface_camera_mm'])


def range_preview(report,arm,bands):
    """Show a provisional stroke from a fresh measured surface, without a sendable target."""
    if (report['serial'],arm)!=(FRONT_CAMERA_SERIAL,3):
        return []
    frames=report['frames']
    for frame in reversed(frames):
        if frames[-1]['rgb_epoch']-frame['rgb_epoch']>.16:
            break
        values=[]
        for box in frame.get('yolo_boxes',()):
            centre=surface_centre(box)
            if centre is not None:
                depth=box['surface_optical_z_mm']
                mark=fruit_level(centre,bands or FRONT_LEVELS_MM)
                stroke,note,_=stroke_suggestion(mark,depth)
                values.append((mark,depth,stroke,note))
        if values:
            return values
    return []


@dataclass
class Suggestion:
    point: tuple
    surface: float
    mark: int | None
    length: float | None
    captured: float
    calibration_note: str = ''
    surface_only: bool = False
    estimated_stroke: bool = False
    box_xyxy: tuple | None = None

    def label(self):
        fruit={1:'上果',2:'下果',None:'果位待选'}[self.mark]
        return f'{fruit} · 果面深度 {self.surface:.0f} mm · 离地 {vertical(self.point):.0f} mm'


def stable_surfaces(last,recent,stable):
    """Keep independently measured YOLO surfaces when contour fitting fails."""
    result=[]
    for box in last.get('yolo_boxes',()):
        centre=surface_centre(box)
        if centre is None:
            continue
        x,y,r,b=box['xyxy']
        if any(x<t['uv'][0]<r and y<t['uv'][1]<b for t,_,_ in stable if 'uv' in t):
            continue
        surface=tuple(box['surface_camera_mm'])
        depth=box['surface_optical_z_mm']
        samples={last['depth_frame']:depth}
        for frame in recent:
            matches=[old for old in frame.get('yolo_boxes',()) if old.get('range_status')=='measured'
                     and max(abs(a-c) for a,c in zip(box['xyxy'],old['xyxy']))<=6
                     and math.dist(surface,old['surface_camera_mm'])<=8]
            if len(matches)==1:
                samples[frame['depth_frame']]=matches[0]['surface_optical_z_mm']
        if len(samples)>=3 and max(samples.values())-min(samples.values())<=5:
            # Approximate centre height is sufficient to choose a taught level.
            # This point is not used for continuous three-axis alignment.
            target=dict(estimated_center_camera_mm=centre,source_box=tuple(box['xyxy']),
                        surface_optical_z_mm=depth)
            result.append((target,list(samples.values()),True))
    return result


def suggestions(report,arm,bands=None):
    mapped=(report['serial'],arm)==(FRONT_CAMERA_SERIAL,3)
    if bands is None and mapped:
        bands=FRONT_LEVELS_MM
    frames=report['frames']
    usable=[f for f in frames if f['status']=='observed']
    if not usable or frames[-1]['rgb_epoch']-usable[-1]['rgb_epoch']>.16:
        return [],bands
    last=usable[-1]
    recent=[f for f in usable[:-1] if f['depth_frame']!=last['depth_frame']
            and 0<last['rgb_epoch']-f['rgb_epoch']<=.4]
    def fruits(frame):
        return [t for t in frame['targets'] if t.get('yolo_score',0)>0]
    current=fruits(last)
    # A branch can interrupt contour fitting while the same fruit still has
    # a complete YOLO box and a stable, measured green surface.
    for box in last.get('yolo_boxes',()):
        if box.get('range_status')!='measured':
            continue
        x,y,r,b=box['xyxy']
        def inside(t):
            u,v=t['uv']
            return x<u<r and y<v<b
        if any(inside(t) for t in current):
            continue
        for f in reversed(recent):
            peers=[t for t in fruits(f) if inside(t) and abs(t['surface_optical_z_mm']-box['surface_optical_z_mm'])<=5]
            if len(peers)!=1:
                continue
            previous=peers[0]
            prior_boxes=[a for a in f.get('yolo_boxes',()) if a.get('range_status')=='measured'
                         and max(abs(a0-b0) for a0,b0 in zip(a['xyxy'],box['xyxy']))<=6]
            if len(prior_boxes)!=1:
                continue
            delta=[a-b for a,b in zip(box['surface_camera_mm'],prior_boxes[0]['surface_camera_mm'])]
            if math.hypot(*delta)<=8:
                p=[a+b for a,b in zip(previous['estimated_center_camera_mm'],delta)]
                current.append(dict(previous,estimated_center_camera_mm=p,surface_optical_z_mm=box['surface_optical_z_mm']))
                break
    stable=[]
    for t in current:
        p=t['estimated_center_camera_mm']
        depths={}
        for f in reversed(recent):
            near=[a for a in fruits(f) if math.dist(a['estimated_center_camera_mm'],p)<=12]
            if len(near)==1 and sum(math.dist(a['estimated_center_camera_mm'],near[0]['estimated_center_camera_mm'])<=12 for a in current)==1:
                depths[f['depth_frame']]=near[0]['surface_optical_z_mm']
        if depths:
            stable.append((t,[t['surface_optical_z_mm'],*depths.values()],False))
    if mapped:
        stable.extend(stable_surfaces(last,recent,stable))
    heights=sorted(vertical(t['estimated_center_camera_mm']) for t,_,_ in stable)
    if len(heights)>=2:
        cut=max(range(1,len(heights)),key=lambda i:heights[i]-heights[i-1])
        if heights[cut]-heights[cut-1]>=50 and max(heights[-1]-heights[cut],heights[cut-1]-heights[0])<=18:
            pair=(median(heights[cut:]),median(heights[:cut]))
            if bands is None or all(abs(a-b)<=30 for a,b in zip(pair,bands)):
                bands=pair
    result=[]
    for t,depths,surface_only in stable:
        p=tuple(t['estimated_center_camera_mm'])
        mark=fruit_level(p,bands)
        surface=t['surface_optical_z_mm']
        length,note,estimate=None,'',False
        if mapped:
            if mark is None:
                note='果位未确认'
            elif not all(math.isfinite(d) and d>0 for d in depths) or max(depths)-min(depths)>5:
                note='果面深度波动，请重新测量'
            else:
                surface=median(depths)
                length,note,estimate=stroke_suggestion(mark,surface,arm)
        box=t.get('source_box')
        if box is None and 'uv' in t:
            u,v=t['uv']
            matches=[b['xyxy'] for b in last.get('yolo_boxes',())
                     if b['xyxy'][0]<u<b['xyxy'][2] and b['xyxy'][1]<v<b['xyxy'][3]]
            if len(matches)==1:
                box=tuple(matches[0])
        result.append(Suggestion(p,surface,mark,length,last['rgb_epoch'],note,surface_only,estimate,box))
    return sorted(result,key=lambda s:-vertical(s.point)),bands
