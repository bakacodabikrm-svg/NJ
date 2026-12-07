"""Dual RGB-D scouting for one centred 2200 mm pass, with arm 1/3/5 enabled."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from functools import lru_cache
import json
import math
import os
from pathlib import Path
from statistics import median
import sys
import time

from mango_detector import MODEL, MangoDetector
from pick_sight import (FRONT_CAMERA_SERIAL, FRONT_DEPTH_STROKES, FRONT_LEVELS_MM, FRONT_PITCH, FRONT_FOCAL_PX,
                        calibrated_stroke, front_levels, front_pitch, front_view_rate_range,
                        fruit_level, geometric_stroke, outward_mm, stroke_suggestion, surface_centre, vertical)
from rdk_pick import GOOD, MISSED, RegisteredSight
from x5_pick_link import PickError, RowLink, RowMotion

OTHER_CAMERA = 'AY44C3300NN'
LIMIT_MM = 200
TRIAL_STROKE_LIMIT_MM = 600.0
ROUTE_LENGTH_MM = 2200
# 28 Nov, stationary upper fruit. Same measured 157.6 mm stroke; the jaw closed below it.
MISSES = {1: (*MISSED[1], (236., 160.6)), 2: MISSED[2]}
TERMINAL = {'success', 'empty', 'skipped', 'fault', 'unknown_result'}
_ADAPTIVE_CONTROLLER = None


def set_adaptive_controller(controller):
    """Attach (or clear) the adaptive chassis+upper controller for active scouting."""
    global _ADAPTIVE_CONTROLLER
    _ADAPTIVE_CONTROLLER = controller


def get_adaptive_controller():
    return _ADAPTIVE_CONTROLLER


def jaw_x_for_depth(mark, z):
    ctrl = _ADAPTIVE_CONTROLLER
    bias = ctrl.jaw_x_bias(mark) if ctrl is not None else 0.0
    if mark == 1:
        return max(110.0, min(155.0, 118.0 + (z - 245.0) * 0.43 + bias))
    if mark == 2:
        return max(118.0, min(165.0, 118.0 + (z - 260.0) * 0.40 + bias))
    return 118.0


def grasp_error(mark, z, x):
    if mark not in (1, 2) or not 120.0 <= z <= 800.0:
        return math.inf
    err = abs(x - jaw_x_for_depth(mark, z)) / 22.0
    return err if err <= 1.0 else math.inf


def middle_fraction(height):
    high,low=front_levels()
    return (high-height)/(high-low) if low+25 < height < high-25 else None


def middle_lift_deg(height):
    weight=middle_fraction(height)
    return None if weight is None else round(1000+10000*weight)


def stroke_overtravel(stroke):
    return None if stroke is None else round(max(0.,stroke-LIMIT_MM),2)


def middle_stroke(depth,weight):
    """Interpolate optical surface Z at equal rail extensions for both taught heights."""
    low_z,low_stroke=FRONT_DEPTH_STROKES[2][0]
    cos_p=math.cos(front_pitch())
    knots=[((1-weight)*high_z+weight*(low_z+(rail-low_stroke)*cos_p),rail)
           for high_z,rail in FRONT_DEPTH_STROKES[1]]
    if depth<knots[0][0]:
        return None
    # Report unclamped overtravel past the last knot as a diagnostic.
    lo,hi=(knots[0],knots[1]) if depth<=knots[1][0] else (knots[1],knots[2])
    return round(lo[1]+(depth-lo[0])*(hi[1]-lo[1])/(hi[0]-lo[0]),2)


@lru_cache(maxsize=4)
def _middle_pairs(pitch):
    cos_p=math.cos(pitch)
    pairs=[]
    for high_z,high_x in GOOD[1]:
        for low_z,low_x in GOOD[2]:
            # +/-15 optical mm is the existing longitudinal jaw-window tolerance.
            if abs(required_stroke(1,high_z)-required_stroke(2,low_z))<=15/cos_p:
                pairs.append((high_z,high_x,low_z,low_x))
    return tuple(pairs)


def middle_pairs():
    return _middle_pairs(front_pitch())


def middle_window(weight,depth,x):
    """Blend only observed successes at comparable strokes; retain both miss exclusions."""
    best=(math.inf,None)
    for high_z,high_x,low_z,low_x in middle_pairs():
        ref_z=high_z+weight*(low_z-high_z)
        ref_x=high_x+weight*(low_x-high_x)
        dz,dx=depth-ref_z,x-ref_x
        radius=math.hypot(dz/15.,dx/10.)
        if radius>=best[0] or radius>1.:
            continue
        # Reconstruct the same displacement relative to both source successes.
        # A nearby recorded miss at either height invalidates this pair.
        if (grasp_error(1,high_z+dz,high_x+dx)<math.inf and
                grasp_error(2,low_z+dz,low_x+dx)<math.inf):
            best=radius,ref_x
    return best


@dataclass(frozen=True)
class Sighting:
    box: tuple
    score: float
    point: tuple | None
    surface: float | None
    mark: int | None
    stroke: float | None       # Unclamped requirement, including when outside travel.
    plane: float | None       # Camera-right component of the selected jaw window.
    reason: str
    pitch_rad: float | None = None
    depth_source: str = 'measured'
    depth_track_id: int | None = None
    motion_rate: tuple | None = None
    motion_span_mm: float = 0.
    station_confirmed: bool = False
    surface_min_mm: float | None = None
    surface_max_mm: float | None = None
    lift_height_mm: float | None = None  # Only for measured, continuous-height fruit.


def required_stroke(mark, depth, point=None):
    geo = geometric_stroke(mark, point)
    if geo is not None:
        return geo
    if mark == 1 and depth > FRONT_DEPTH_STROKES[1][-1][0]:
        # Extrapolation is only used to flag demand beyond the rail.
        (z0,q0),(z1,q1) = FRONT_DEPTH_STROKES[1][-2:]
        return round(q1+(depth-z1)*(q1-q0)/(z1-z0),2)
    if mark == 2:
        z, q = FRONT_DEPTH_STROKES[2][0]
        return round(q+(depth-z)/math.cos(front_pitch()),1)
    return calibrated_stroke(mark, depth)


def estimated_reach(f, surface):
    """Check the unresolved range at a station before committing the slide travel."""
    if f.depth_source=='measured':
        return True
    if f.surface_min_mm is None or f.surface_max_mm is None:
        return False
    drift=surface-f.surface
    low=f.surface_min_mm+drift
    high=f.surface_max_mm+drift
    if f.mark==1 and geometric_stroke(1, f.point) is None and (low<120.0 or high>800.0):
        return False
    far=required_stroke(f.mark,high)
    near=required_stroke(f.mark,low)
    return near is not None and far is not None and 0<=near<=far<=TRIAL_STROKE_LIMIT_MM


def front_geometry(point, depth):
    levels = front_levels()
    mark = fruit_level(point, levels)
    if mark is None:
        mark = 1 if vertical(point) >= 0.5 * (levels[0] + levels[1]) else 2
    # Continuous jaw-plane x target interpolated across valid depths.
    x_ref = round(jaw_x_for_depth(mark, point[2]), 1)
    geo = geometric_stroke(mark, point)
    value = required_stroke(mark, depth, point=point)
    trial_limit = TRIAL_STROKE_LIMIT_MM
    if value is None:
        reason = 'outside_depth_calibration'
        # Independent hard bound for very distant fruit. The camera is above
        # chassis centre, and 140+240 mm is its stowed grasp centre's outward offset.
        geometric = round(outward_mm(point)-380., 1)
        if geometric > trial_limit:
            return mark, geometric, x_ref, 'out_of_reach'
        return mark, None, x_ref, reason
    if value > trial_limit or value < 0 or (mark == 1 and geo is None and depth > FRONT_DEPTH_STROKES[1][-1][0] and value > trial_limit):
        return mark, value, x_ref, 'out_of_reach'
    if not math.isfinite(grasp_error(mark,point[2],point[0])):
        return mark, value, x_ref, 'unverified_grasp_window'
    return mark, value, x_ref, 'reachable'


def load_secondary(path):
    """Optional survey of the observation-only rig in its own camera coordinate system."""
    if path is None:
        return None
    data=json.loads(Path(path).read_text(encoding='utf8'))
    if data.get('serial')!=OTHER_CAMERA:
        raise ValueError('Secondary geometry must name '+OTHER_CAMERA)
    keys=('pitch_deg','camera_height_mm','stowed_outward_mm','jaw_camera_x_mm','high_mm','low_mm')
    values={key:float(data[key]) for key in keys}
    if (not all(math.isfinite(x) for x in values.values()) or not -85 < values['pitch_deg'] < 85
            or not values['camera_height_mm']>0 or not values['high_mm']>values['low_mm']):
        raise ValueError('Invalid secondary camera geometry')
    return values


def continuous_sighting(fruit):
    if fruit.reason!='unknown_height' or fruit.depth_source!='measured' or fruit.point is None:
        return fruit
    height=vertical(fruit.point)
    weight=middle_fraction(height)
    if weight is None or fruit.surface is None or not 0<fruit.surface<=fruit.point[2]:
        return fruit
    stroke=middle_stroke(fruit.surface,weight)
    error,plane=middle_window(weight,fruit.surface,fruit.point[0])
    why=('outside_depth_calibration' if stroke is None else 'out_of_reach' if stroke>TRIAL_STROKE_LIMIT_MM else
         'unverified_grasp_window' if not math.isfinite(error) else 'reachable')
    return replace(fruit,mark=3,stroke=stroke,plane=plane,reason=why,lift_height_mm=height)


def sightings(report, active, secondary=None):
    result=[]
    pitch = front_pitch() if active else math.radians(secondary['pitch_deg']) if secondary else None
    for b in report['yolo_boxes']:
        box=tuple(b['xyxy'])
        x,y,r,bot=box
        targets=[t for t in report['targets'] if x<t['uv'][0]<r and y<t['uv'][1]<bot]
        point=surface_centre(b,report.get('focal_px',FRONT_FOCAL_PX)) if not targets else None
        depth=b.get('surface_optical_z_mm') if point is not None else None
        if len(targets)==1:
            point=tuple(targets[0]['estimated_center_camera_mm'])
            depth=targets[0]['surface_optical_z_mm']
        overlaps=any(o is not b and max(x,o['xyxy'][0])<min(r,o['xyxy'][2])
                     and max(y,o['xyxy'][1])<min(bot,o['xyxy'][3]) for o in report['yolo_boxes'])
        if point is None or depth is None or not all(math.isfinite(v) for v in (*point,depth)):
            point=depth=None
            geom=(None,None,None,'depth_pending')
        elif active:
            geom=front_geometry(point,depth)
        elif secondary:
            pitch=math.radians(secondary['pitch_deg'])
            height=secondary['camera_height_mm']-point[1]*math.cos(pitch)-point[2]*math.sin(pitch)
            marks=[n for n,h in enumerate((secondary['high_mm'],secondary['low_mm']),1) if abs(height-h)<=25]
            q=round(point[2]*math.cos(pitch)-point[1]*math.sin(pitch)-secondary['stowed_outward_mm'],1)
            geom=(marks[0] if len(marks)==1 else None,q,secondary['jaw_camera_x_mm'],
                  'out_of_reach' if q < 0 or q>LIMIT_MM else 'observation_only')
        else:
            geom=(None,None,None,'secondary_geometry_unknown')
        if overlaps:
            geom=(*geom[:3],'overlapping_targets')
        result.append(Sighting(box,float(b['score']),point,depth,*geom,pitch))
    return result


def iou(a,b):
    intersection=max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    union=(a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union>0 else 0.


@dataclass
class Target:
    id: int
    side: str
    serial: str
    first_s: float
    status: str = 'pending'
    reason: str = 'new_detection'
    last_at: float = -1.
    last_s: float = 0.
    # Relative to the fixed mount at departure: along-route, body-forward, up (mm).
    location: list | None = None
    stop: float | None = None
    stroke: float | None = None
    surface: float | None = None
    mark: int | None = None
    box: tuple = ()
    streak: int = 0
    aligned: bool = False
    camera_x: float | None = None
    score: float = 0.
    side_number: int = 0
    camera_point_mm: tuple | None = None
    observed_reach_reason: str | None = None
    largest_overtravel_mm: float = 0.
    pick_result_unix_s: float | None = None
    # Changes in camera centre (x,y,z) and surface optical depth per mm of row odometry.
    view_rate: tuple | None = None
    view_fit_span_mm: float = 0.
    rejected_stop_mm: int | None = None
    depth_source: str | None = None
    depth_track_id: int | None = None
    lift_height_mm: float | None = None
    required_stroke_mm: float | None = None
    excess_mm: float | None = None


def route_location(point, pitch, active, direction, s):
    """Pitch-corrected coordinates of a stationary landmark under body-Y translation."""
    if point is None or pitch is None:
        return None
    right, down, optical = point
    side_sign = 1 if active else -1
    outward = optical*math.cos(pitch) - down*math.sin(pitch)
    up = -down*math.cos(pitch) - optical*math.sin(pitch)
    return [s + direction*side_sign*outward, side_sign*right, up]


def capture_station(f, s, direction, earliest, *, goal_mm=ROUTE_LENGTH_MM):
    """Search integer firmware stations inside measured grasp windows for the left arm."""
    if f.mark not in GOOD or f.point is None or f.surface is None or f.reason=='overlapping_targets':
        return None
    x = f.point[0]  # lateral drive does not change a fruit's body-forward offset
    rate = direction*math.cos(front_pitch())
    # During travel ds, the measured optical Z changes by -rate*ds. Only
    # search the +/-15 mm optical-depth neighbourhoods actually seen in trials.
    stations = set()
    for z_ref, x_ref in GOOD[f.mark]:
        cross = abs(x-x_ref)/10.
        if cross > 1:
            continue
        half_depth = 15.*math.sqrt(1.-cross*cross)
        center = s + (f.surface-z_ref)/rate
        radius = half_depth/abs(rate)
        begin = math.ceil(max(0, earliest, center-radius))
        end = math.floor(min(goal_mm, center+radius))
        stations.update(range(begin,end+1))
    best = None
    for station in stations:
        z = f.surface-rate*(station-s)
        if f.mark==1 and not FRONT_DEPTH_STROKES[1][0][0] <= z <= FRONT_DEPTH_STROKES[1][-1][0]:
            continue
        stroke = required_stroke(f.mark,z)
        if stroke is None or not 0 <= stroke <= TRIAL_STROKE_LIMIT_MM:
            continue
        error = grasp_error(f.mark,z,x)
        if math.isfinite(error):
            candidate = (error,station)
            if best is None or candidate < best:
                best = candidate
    return best[1] if best else None


class Inventory:
    def __init__(self,active_side='left'):
        if active_side != 'left':
            raise ValueError('ID1/3/5 are mounted on body left')
        self.active_side='left'
        self.targets=[]
        self.goal_mm=ROUTE_LENGTH_MM
        self.current_yaw_deg=None
        self.ref_yaw_deg=None
    def side(self,active):
        return 'left' if active else 'right'
    def source_serial(self,active):
        return FRONT_CAMERA_SERIAL if active else OTHER_CAMERA
    def location(self,f,active,direction,s):
        return route_location(f.point, front_pitch() if active else f.pitch_rad, active,direction,s)
    def matches(self,t,f,pos,at,s):
        if pos is not None and t.location is not None:
            return math.dist(pos,t.location)<32
        return (0<=at-t.last_at<1.6 and abs(t.last_s-s)<90 and iou(t.box,f.box)>.18 and
                (f.point is None or t.camera_point_mm is None or abs(f.point[0]-t.camera_point_mm[0])<24))
    def ambiguous(self,t):
        pass
    def plan(self,t,f,at,s,active,direction,earliest,pos,*,single_box):
        stop=capture_station(f,s,direction,earliest,goal_mm=self.goal_mm) if active else None
        reason='reachable_on_route' if stop is not None else f.reason
        if active and stop is None and f.reason=='reachable':
            reason='grasp_window_passed'
        elif (active and stop is None and f.mark in GOOD and f.point is not None
              and f.reason in ('unverified_grasp_window','out_of_reach','outside_depth_calibration')
              and all(abs(f.point[0]-x)>10. for _,x in GOOD[f.mark])):
            reason='outside_measured_grasp_plane'
        stable=(0<at-t.last_at<1.6 and t.mark==f.mark and t.reason==reason
                and pos is not None and t.location is not None and math.dist(pos,t.location)<15)
        return stop,reason,stable
    def observe(self,active,at,s,fruits,*,direction,earliest_s=None,yaw_deg=None):
        if direction not in (-1,1):
            raise ValueError('Board travel direction must be body-left (+1) or body-right (-1)')
        if yaw_deg is not None and math.isfinite(yaw_deg):
            yaw_f=float(yaw_deg)
            self.current_yaw_deg=yaw_f
            self.ref_yaw_deg=yaw_f if self.ref_yaw_deg is None else (0.97*self.ref_yaw_deg+0.03*yaw_f)
        side=self.side(active)
        seen=[t for t in self.targets if t.side==side]
        locations=[self.location(f,active,direction,s) for f in fruits]
        distances=[[t for t in seen if self.matches(t,f,pos,at,s)] for f,pos in zip(fruits,locations)]
        updates=[]
        for f,pos,options in zip(fruits,locations,distances):
            if len(options)>1 or (options and sum(options[0] in opts for opts in distances)>1):
                # No pick or identity transfer through an ambiguous crossing.
                for t in options:
                    self.ambiguous(t)
                    t.streak=0
                    if t.status not in TERMINAL:
                        t.reason='ambiguous_identity'
                        t.status,t.stop,t.aligned='pending',None,False
                continue
            if options:
                t=options[0]
            else:
                side_number=1+sum(t.side==side for t in self.targets)
                t=Target(len(self.targets)+1,side,self.source_serial(active),s,
                         side_number=side_number)
                self.targets.append(t)
            if at<=t.last_at or t.status in TERMINAL:
                continue
            if f.point is None and t.status=='unreachable':
                # A camera hole does not erase three earlier measurements of the
                # same fruit. Keep the last measured location and raw stroke.
                t.last_at,t.last_s,t.box,t.streak=at,s,f.box,0
                updates.append(t)
                continue
            earliest=max(s,earliest_s) if earliest_s is not None else s
            stop,reason,stable=self.plan(t,f,at,s,active,direction,earliest,pos,single_box=len(fruits)==1)
            t.streak=t.streak+1 if stable else 1
            t.last_at,t.last_s,t.box,t.mark,t.stroke,t.surface,t.reason=at,s,f.box,f.mark,f.stroke,f.surface,reason
            t.depth_source=f.depth_source if f.surface is not None else None
            t.required_stroke_mm,t.excess_mm=f.stroke,stroke_overtravel(f.stroke)
            t.depth_track_id=f.depth_track_id
            t.lift_height_mm=f.lift_height_mm
            t.score=f.score
            if pos is not None: t.location=pos
            if f.point is not None:
                t.camera_point_mm=tuple(f.point)
            t.camera_x=f.point[0] if f.point is not None else None
            t.observed_reach_reason=f.reason
            if f.stroke is not None:
                t.largest_overtravel_mm=max(t.largest_overtravel_mm, f.stroke-LIMIT_MM)
            t.stop=stop
            t.aligned=bool(active and f.mark and f.reason=='reachable'
                           and (f.depth_source=='measured' or f.station_confirmed)
                           and estimated_reach(f,f.surface)
                           and (f.mark==3 or math.isfinite(grasp_error(f.mark,f.point[2],f.point[0]))))
            if stop is not None and (t.streak>=2 or f.motion_rate is not None or reason=='reachable_on_route_prior'):
                t.status='candidate'
            elif stop is None and reason in ('out_of_reach','outside_measured_grasp_plane') and (
                    t.streak>=3 or t.status=='unreachable'):
                t.status='unreachable'
            else:
                t.status='pending'
            updates.append(t)
        return updates


def observed_view_rate(samples, *, speed_bounds=None):
    """Signed change of a fixed fruit in the camera frame per increasing route mm."""
    if len(samples)<2 or samples[-1][0]-samples[0][0]<14:
        return None
    slopes=[tuple((v-u)/(b[0]-a[0]) for u,v in zip(a[1:],b[1:]))
            for i,a in enumerate(samples) for b in samples[i+1:] if b[0]-a[0]>=8.]
    if not slopes:
        return None
    rate=tuple(median(axis) for axis in zip(*slopes))
    lo_rate, hi_rate = speed_bounds if speed_bounds is not None else front_view_rate_range()
    if (len(rate)!=4 or not lo_rate<=math.hypot(*rate[:3])<=hi_rate
            or abs(rate[3]-rate[2])>.45):
        return None
    # A moving bounding box or a switch from fruit to background must not supply a route.
    anchor=samples[-1]
    for a in samples:
        residual=[(v-u)-r*(a[0]-anchor[0]) for v,u,r in zip(a[1:],anchor[1:],rate)]
        if math.hypot(*residual[:3])>10. or abs(residual[3])>8.:
            return None
    return rate


def robust_view_fit(samples, *, speed_bounds=None):
    """Fit position and slope per stereo axis with Huber-weighted RLS."""
    if len(samples) < 2 or samples[-1][0]-samples[0][0] < 14.:
        return None
    origin = samples[0][0]
    slopes = [tuple((y-x)/(b[0]-a[0]) for x,y in zip(a[1:],b[1:]))
              for i,a in enumerate(samples) for b in samples[i+1:] if b[0]-a[0] >= 8.]
    if not slopes:
        return None
    gradient = [40.*median(axis) for axis in zip(*slopes)]
    position = [median(row[i+1]-g*(row[0]-origin)/40. for row in samples)
                for i,g in enumerate(gradient)]
    p00,p01,p11 = 4.,0.,2.
    inliers = []
    for s,*values in samples:
        offset = (s-origin)/40.
        errors = [value-p-g*offset for value,p,g in zip(values,position,gradient)]
        error = max(math.hypot(*errors[:3]),abs(errors[3]))
        weight = min(1.,4./max(error,1e-6))
        a,b = p00+p01*offset,p01+p11*offset
        scale = .85/weight+a+b*offset
        for i,residual in enumerate(errors):
            position[i] += a*residual/scale
            gradient[i] += b*residual/scale
        p00,p01,p11 = (p00-a*a/scale)/.85,(p01-a*b/scale)/.85,(p11-b*b/scale)/.85
        if error <= 10.:
            inliers.append(s)
    rate = tuple(g/40. for g in gradient)
    lo,hi = speed_bounds if speed_bounds is not None else front_view_rate_range()
    if (len(inliers) < max(2,math.ceil(.7*len(samples))) or inliers[-1]-inliers[0] < 14.
            or not lo <= math.hypot(*rate[:3]) <= hi or abs(rate[3]-rate[2]) > .45):
        return None
    last_s = samples[-1][0]
    fitted = tuple(p+g*(last_s-origin) for p,g in zip(position,rate))
    return rate,fitted,inliers[-1]-inliers[0]


@dataclass
class MeasuredFruit:
    at: float
    station: float
    point: tuple
    mark: int
    depth_gaps: int = 0

    def short_gap(self, at, station):
        return 0 < at-self.at <= 1.2 and -3 <= station-self.station <= 110


class ObservedMotionInventory(Inventory):
    """Plan in native grasp-camera coordinates using fruit tracks paired with F407 odometry."""
    def __init__(self,active_side='left',allow_prior=False):
        super().__init__(active_side)
        self.allow_prior=allow_prior
        self.samples={}
        self.measured={}
        self.fine_target_id=None

    def location(self,f,active,direction,s):
        # An installation side does not determine the camera's optical direction.
        return None

    def ambiguous(self,t):
        self.samples.pop(t.id,None)
        self.measured.pop(t.id,None)
        t.view_rate=None
        t.view_fit_span_mm=0.

    def matches(self,t,f,pos,at,s):
        ds=s-t.last_s
        if not t.box or not 0<=at-t.last_at<1.6 or (t.mark and f.mark and t.mark!=f.mark):
            return False
        anchor=self.measured.get(t.id)
        if t.id==self.fine_target_id and -36.<=ds<0. and iou(t.box,f.box)>.35:
            return (anchor is None or f.point is None or
                    (abs(anchor.point[2]-f.point[2])<=20. and math.dist(anchor.point,f.point)<=45.))
        if anchor and f.point is not None:
            measured_ds=s-anchor.station
            if anchor.depth_gaps and (not anchor.short_gap(at,s) or anchor.mark!=f.mark):
                return False
            if t.view_rate is not None and abs(measured_ds)<=min(240.,max(40.,3*t.view_fit_span_mm)):
                projected=tuple(v+measured_ds*r for v,r in zip(anchor.point,t.view_rate[:3]))
                return math.dist(projected,f.point)<=14.+.04*abs(measured_ds)
            if anchor.depth_gaps and iou(t.box,f.box)<=.2:
                return False
            return -3.<=ds<=100. and math.dist(anchor.point,f.point)<=max(12.,1.35*abs(measured_ds)+8.)
        return -3.<=ds<=100. and iou(t.box,f.box)>.2

    def plan(self,t,f,at,s,active,direction,earliest,pos,*,single_box):
        anchor=self.measured.get(t.id)
        if (active and single_box and f.reason=='depth_pending' and anchor
                and anchor.depth_gaps<4 and anchor.short_gap(at,s)):
            # Preserve real samples only. This frame supplies neither a sample
            # nor a station, and cannot maintain an existing candidate.
            anchor.depth_gaps+=1
            return None,f.reason,False
        same=0<at-t.last_at<1.6 and t.mark==f.mark
        if not active or f.point is None or f.surface is None or f.mark not in (1,2,3) or f.reason=='overlapping_targets':
            self.ambiguous(t)
            return None,f.reason,False
        if anchor and anchor.depth_gaps:
            same=single_box and anchor.mark==f.mark and anchor.short_gap(at,s)
        if not same:
            self.ambiguous(t)
        ctrl=get_adaptive_controller()
        if ctrl is not None and self.current_yaw_deg is not None and self.ref_yaw_deg is not None:
            comp_x=ctrl.compensate_yaw_x(f.point[0],f.point[2],self.current_yaw_deg,self.ref_yaw_deg)
            f_plan=replace(f,point=(comp_x,f.point[1],f.point[2]))
        else:
            f_plan=f
        samples=self.samples.setdefault(t.id,[])
        if samples and s<samples[-1][0]-3.:
            self.ambiguous(t)
            samples=self.samples.setdefault(t.id,[])
        new_sample=not samples or s-samples[-1][0]>=4.
        sb=ctrl.speed_bounds(direction,s) if ctrl is not None else None
        if new_sample:
            samples.append((s,*f_plan.point,f_plan.surface))
            del samples[:-12]
        fit=robust_view_fit(samples,speed_bounds=sb)
        if fit:
            t.view_rate, fitted, t.view_fit_span_mm=fit
            expected=tuple(v+r*(s-samples[-1][0]) for v,r in zip(fitted,t.view_rate))
            if math.dist(f_plan.point,expected[:3])>10. or abs(f_plan.surface-expected[3])>8.:
                return None,'motion_sample_outlier',False
        else:
            t.view_rate,t.view_fit_span_mm=None,0.
        self.measured[t.id]=MeasuredFruit(at,s,tuple(f_plan.point),f_plan.mark)
        stop=None
        if t.view_rate:
            stop=observed_stop(f_plan,s,earliest,t.view_rate,t.view_fit_span_mm,goal_mm=self.goal_mm)
            if stop is not None and ctrl is not None:
                stop=max(earliest,min(float(self.goal_mm),float(stop)+ctrl.stop_offset_mm(direction)))
        elif (self.allow_prior and f_plan.mark in (1,2) and f_plan.reason in ('reachable','unverified_grasp_window')
              and (f_plan.depth_source=='measured' or (direction==1 and f_plan.depth_source in ('height_plane','track_history') and f_plan.score>=0.55))):
            vr0=ctrl.prior_view_rate(direction,s) if ctrl is not None else -0.80*direction
            prior_rate=(vr0,0.,0.,0.)
            stop=observed_stop(f_plan,s,earliest,prior_rate,40.,goal_mm=self.goal_mm)
            if stop is not None:
                if ctrl is not None:
                    stop=max(earliest,min(float(self.goal_mm),float(stop)+ctrl.stop_offset_mm(direction)))
                if stop-s<=170.:
                    return stop,'reachable_on_route_prior',True
            stop=None
        if stop is not None:
            reason='reachable_on_route'
        elif f.reason=='out_of_reach':
            reason=f.reason
        else:
            reason='no_measured_station_ahead' if t.view_rate else 'awaiting_observed_motion'
        # Two consecutive fits must agree on the stop to within the 15 mm grasp window.
        stable=(same and reason==t.reason and (stop is None or
                ((new_sample or t.status=='candidate') and t.stop is not None and abs(stop-t.stop)<=15.)))
        return stop,reason,stable


def observed_stop(f, s, earliest, rate, span, *, require_interval=True, goal_mm=ROUTE_LENGTH_MM):
    """Choose the best stoppable grasp pose within the observed motion's local horizon."""
    horizon=min(340.,max(220.,5.*span))
    best=(math.inf,0)
    fallback=(math.inf,0)
    if f.mark==3:
        if f.depth_source!='measured' or f.lift_height_mm is None:
            return None
        weight=middle_fraction(f.lift_height_mm)
        if weight is None:
            return None
    start_station=math.ceil(max(0.,earliest))
    for station in range(start_station,math.floor(min(goal_mm,s+horizon))+1):
        offset=station-s
        x=f.point[0]+offset*rate[0]
        z=f.surface+offset*rate[3]
        if f.mark==3:
            # A stationary fruit retains its physical height while the vehicle strafes.
            # Use the measured height; reject fits predicting an inconsistent Z axis.
            projected=tuple(p+v*offset for p,v in zip(f.point,rate))
            if abs(vertical(projected)-f.lift_height_mm)>6:
                continue
            stroke=middle_stroke(z,weight)
            if stroke is not None and 0<=stroke<=TRIAL_STROKE_LIMIT_MM:
                error,_=middle_window(weight,z,x)
                if error<best[0]:
                    best=error,station
            continue
        if f.mark==1 and geometric_stroke(1, f.point) is None and not 120.0<=z<=800.0:
            continue
        projected_pt = tuple(p + offset * r for p, r in zip(f.point, rate[:3]))
        error=grasp_error(f.mark,projected_pt[2],x)
        if math.isfinite(error):
            if error>=best[0]:
                continue
            stroke=required_stroke(f.mark,z,point=projected_pt)
            if stroke is not None and 0<=stroke<=TRIAL_STROKE_LIMIT_MM and (not require_interval or estimated_reach(f,z)):
                best=error,station
        elif station==start_station and f.mark in (1,2) and f.depth_source=='measured':
            fb_err=abs(x-jaw_x_for_depth(f.mark,projected_pt[2]))
            if fb_err<=38.0 and fb_err<fallback[0]:
                stroke=required_stroke(f.mark,z,point=projected_pt)
                if stroke is not None and 0<=stroke<=TRIAL_STROKE_LIMIT_MM and (not require_interval or estimated_reach(f,z)):
                    fallback=fb_err,station
    if math.isfinite(best[0]):
        return best[1]
    return fallback[1] if math.isfinite(fallback[0]) else None


ROW_GEOMETRY = 'body_y_depth_v1'


class LegacyRowGeometry(ValueError):
    """The recorded station coordinates were planned on a different axis."""


class Journal:
    """Atomic snapshots include the exact pending command for recovery after X5 restarts."""
    inventory_type = Inventory
    geometry_id = ROW_GEOMETRY
    camera_serials_by_body_side = {'left':FRONT_CAMERA_SERIAL,'right':OTHER_CAMERA}

    def __init__(self,folder,run,active_side='left'):
        self.inventory=self.inventory_type(active_side)
        self.run_metadata={}
        self.run=run
        self.file=Path(folder)/f'run-{run}.json'
        self.file.parent.mkdir(parents=True,exist_ok=True)
        self.seq=0
        self.pending=None
        self.attempts=[]
        self.phase='wait'
        self.last_write=0.
        self.dirty=True
        self.coverage={}
        self.last_route_mm=None
        self.direction=None
        if self.file.exists():
            data=json.loads(self.file.read_text(encoding='utf8'))
            if data.get('row_geometry') != self.geometry_id:
                raise LegacyRowGeometry(str(self.file))
            if data['active_side']!=active_side:
                raise ValueError('Cannot change camera sides within one run')
            self.inventory.targets=[Target(**row) for row in data['targets']]
            # Monotonic capture times and dwell history do not survive an OS restart.
            side_numbers={}
            for t in self.inventory.targets:
                t.last_at,t.streak=-1.,0
                t.depth_track_id=None
                side_numbers[t.side]=side_numbers.get(t.side,0)+1
                t.side_number=side_numbers[t.side]
            self.seq,self.pending=data['last_token'],data['pending_command']
            self.attempts=data.get('attempts',[])
            if self.pending and self.pending.get('estimate_track_id') is not None:
                self.pending['estimate_track_lost_on_restart']=True
            self.phase=data['phase']
            self.coverage=data.get('camera_coverage',{})
            self.last_route_mm=data.get('last_route_mm')
            self.direction=data.get('direction')
            if self.pending and self.pending.get('mark') is None:
                self.pending['mark']=self.inventory.targets[self.pending['id']-1].mark

    def record_frame(self,side,s):
        if not self.coverage.get(side,{}).get('valid_frames'):
            self.coverage[side]={'valid_frames':0,'first_s_mm':round(s,1),'last_s_mm':0.,'max_gap_mm':0.}
        row=self.coverage[side]
        row['max_gap_mm']=round(max(row['max_gap_mm'],s-row['last_s_mm']),1)
        row['last_s_mm']=round(s,1)
        row['valid_frames']+=1
        bins=row.setdefault('sampled_50mm_bins',[])
        station=min(43,max(0,int(s//50)))
        if station not in bins:
            bins.append(station)
            bins.sort()
        self.dirty=True

    def save(self,force=False):
        now=time.monotonic()
        if not force and (not self.dirty or now-self.last_write<1.):return
        counts={}
        for t in self.inventory.targets:
            counts[t.status]=counts.get(t.status,0)+1
        coverage={}
        for side in ('left','right'):
            entry=self.coverage.get(side,{'valid_frames':0})
            sampled=entry.get('sampled_50mm_bins',[])
            visited=min(44,max(0,math.ceil((self.last_route_mm or 0)/50)))
            coverage[side]={**entry,'sampled_50mm_bins':sampled,
                            'unsampled_50mm_bins':[i for i in range(visited) if i not in sampled]}
        data={**self.run_metadata,'run_id':self.run,'row_geometry':self.geometry_id,
              'camera_serials_by_body_side':self.camera_serials_by_body_side,
              'phase':self.phase,'active_side':self.inventory.active_side,
              'last_route_mm':self.last_route_mm,'direction':self.direction,
              'last_token':self.seq,'pending_command':self.pending,'attempts':self.attempts,'counts':counts,
              'camera_coverage':coverage,
              'targets':[asdict(t) for t in self.inventory.targets]}
        tmp=self.file.with_suffix('.tmp')
        with tmp.open('w',encoding='utf8') as out:
            json.dump(data,out,ensure_ascii=False,indent=2,allow_nan=False)
            out.flush(); os.fsync(out.fileno())
        tmp.replace(self.file)
        self.last_write,self.dirty=now,False
    def begin(self,t):
        self.seq+=1
        self.pending={'token':self.seq,'wire_token':self.seq,'id':t.id,'mark':t.mark,'action':'plan',
                      'stop':round(t.stop),'source_mm':round(t.last_s),'plan_depth_source':t.depth_source,
                      'plan_observation':{'captured_monotonic_s':t.last_at,'station_mm':t.last_s,
                          'camera_point_mm':t.camera_point_mm,'surface_mm':t.surface,
                          'stroke_mm':t.stroke,
                          'height_mm':vertical(t.camera_point_mm) if t.camera_point_mm is not None else None,
                          'lift_deg':middle_lift_deg(t.lift_height_mm) if t.mark==3 else None,
                          'depth_source':t.depth_source,'track_id':t.depth_track_id}}
        if t.depth_source in ('height_plane','track_history') or t.mark==3:
            self.pending['estimate_track_id']=t.depth_track_id
        if t.box:
            self.pending['reference_box']=list(t.box)
        self.save(True)
    def finish(self,status,reason=None):
        if self.pending:
            t=self.inventory.targets[self.pending['id']-1]
            result_reason=reason or status
            replan_early=(
                status=='skipped'
                and result_reason=='stopped_early_replan'
                and sum(1 for a in self.attempts if a.get('id')==t.id and a.get('result_reason')=='stopped_early_replan')<2
            )
            self.attempts.append({**self.pending,'result':status,'result_reason':result_reason})
            if replan_early:
                t.status='pending'
                t.stop=None
                t.aligned=False
                t.streak=0
                t.reason='replan_after_early_stop'
            else:
                t.status=status
                t.reason=result_reason
                if status in ('success','empty') or (status=='unknown_result' and self.pending.get('action')=='pick'):
                    t.pick_result_unix_s=time.time()
            self.pending=None
        self.save(True)


class Scout:
    """Only the event loop owns the socket. Camera inference runs outside this loop."""
    required_streams=(False,True)
    source_serial=FRONT_CAMERA_SERIAL
    journal_type=Journal

    def usable_camera_frame(self,report):
        return report.get('status')=='observed'

    def frame_sightings(self,report,active,secondary):
        return sightings(report,active,secondary)

    def minimum_stop_mm(self, motion, now):
        return motion.s_mm - 2.

    def __init__(self,link,folder,active_side='left',clock=time.monotonic,*,allow_prior=False,rolling_pick=False):
        if active_side != 'left':
            raise ValueError('ID1/3/5 are mounted on the vehicle left')
        self.link,self.folder,self.active_side,self.clock=link,folder,active_side,clock
        self.allow_prior=allow_prior
        self.rolling_pick=rolling_pick
        self.rolling_rejected=False
        self.journal=None
        self.motion=None
        self.seen={}
        self.station_since=None
        self.parked=[]
        self.parked_fallback=[]
        self.parked_misses=0
        self.parked_early=0
        self.ekf_depth={}
        self.depth_measured_at={}
        self.servo_sent_at=-math.inf
        self.retarget_samples=deque(maxlen=3)
        self.retarget_token=None
        self.last_retarget_lean=0
        self.lean_rejected=False
        self.sent_at=-math.inf
        self.done=False
        self.ignored=set()
        self.recovering_previous=False
        self.run_since=-math.inf
        self.last_notice=-math.inf

    def event(self,event):
        if isinstance(event, RowMotion):
            if not event.run_id or event.phase=='idle' or event.run_id in self.ignored:
                return
            if self.journal is None or self.journal.run!=event.run_id:
                terminal=event.phase in ('done','fault')
                if terminal:
                    if event.run_id in self.ignored or self.journal is not None:return
                    path=Path(self.folder)/f'run-{event.run_id}.json'
                    if not path.exists() or not json.loads(path.read_text(encoding='utf8')).get('pending_command'):
                        self.ignored.add(event.run_id)
                        return
                if self.journal:
                    if self.journal.pending:self.journal.finish('unknown_result','run_changed')
                    self.journal.save(True)
                try:
                    self.journal=self.journal_type(self.folder,event.run_id,self.active_side)
                except LegacyRowGeometry as exc:
                    # Do not restore old image-X stations onto a body-Y route.
                    self.ignored.add(event.run_id)
                    self.journal=self.motion=None
                    print(f'保留旧版巡采记录 {exc}，等待 F407 的新趟次',flush=True)
                    return
                if hasattr(self.journal.inventory,'allow_prior'):
                    self.journal.inventory.allow_prior=self.allow_prior
                self.rolling_rejected=False
                self.recovering_previous=terminal
                self.run_since=event.received_at
                self.seen.clear()
                self.station_since=None
                self.parked.clear()
                self.parked_fallback.clear()
                self.parked_early=0
                self.ekf_depth.clear()
                self.depth_measured_at.clear()
                self.servo_sent_at=-math.inf
                self.retarget_samples.clear()
                self.retarget_token=None
                self.last_retarget_lean=0
                self.lean_rejected=False
                self.sent_at=-math.inf
            if event.phase=='station' and (self.station_since is None or
                    self.motion is None or self.motion.target_id!=event.target_id):
                self.station_since=event.received_at
                self.parked.clear()
                self.parked_fallback.clear()
                self.parked_misses=0
                self.parked_early=0
            elif event.phase!='station':
                self.station_since=None
                self.parked.clear()
                self.parked_fallback.clear()
                self.parked_misses=0
                self.parked_early=0
            self.motion=event
            j=self.journal
            if event.goal_mm:
                j.inventory.goal_mm=event.goal_mm
            if event.pose_valid:
                j.last_route_mm=event.s_mm
                j.dirty=True
            if event.direction in (-1,1):
                j.direction=event.direction
            if event.phase=='picking' and j.pending and event.target_id==j.pending['token']:
                p=j.pending
                if p.get('queued_observation') and 'pick_observation' not in p:
                    self._record_queued_pick(p,event)
                if p.get('pick_depth_source') and p.get('pick_observation',{}).get('mode')=='prepared_station':
                    obs=p['pick_observation']
                    if 'confirmed_station_mm' not in obs:
                        obs['confirmed_station_mm']=event.s_mm
                        j.dirty=True
            if j.phase!=event.phase:
                j.phase=event.phase
                j.save(True)
            if event.phase in ('done','fault') and not j.pending:
                self.finished()
            return
        j=self.journal
        if not j or not j.pending or event.run_id!=j.run or event.target_id!=j.pending['token']:
            return
        p=j.pending
        if event.command=='queue_pick':
            p['queue_pick_status']=event.status
            j.dirty=True
            return
        if event.command=='pick' and event.status=='accepted':
            if p.get('queued_observation') and 'pick_observation' not in p:
                self._record_queued_pick(p,self.motion)
            if event.board_station_ms is not None and event.board_pick_ms is not None:
                p['board_pick_timing']={
                    'station_ms':event.board_station_ms,'pick_started_ms':event.board_pick_ms,
                    'station_to_pick_ms':(event.board_pick_ms-event.board_station_ms)&0xffffffff,
                    'accepted_stroke_mm':event.board_stroke_mm,
                }
            j.dirty=True
            return
        if event.command in ('retarget','fine'):
            if event.command=='retarget' and event.status=='not_ready' and self.last_retarget_lean>0:
                self.lean_rejected=True
            if event.status not in ('accepted', 'stale'):
                p['last_servo_rejection']={'command':event.command,'status':event.status}
                j.dirty=True
            return
        if event.status in ('success','empty','skipped','fault'):
            if event.status in ('success','empty') and p.get('queued_observation') and 'pick_observation' not in p:
                self._record_queued_pick(p,self.motion)
            reason={'success':'driver_cycle_and_arm_returned','empty':'empty_grip_and_arm_returned',
                    'skipped':p.get('reason','skipped'),'fault':'equipment_fault'}[event.status]
            j.finish(event.status,reason)
        elif event.command=='plan' and event.status in ('invalid','not_ready','stale','busy') and p['action']=='plan':
            j.finish('skipped','plan_'+event.status)
        elif event.command=='pick' and event.status=='not_ready' and p['action']=='pick' and self.motion.phase=='approach':
            p['action']='plan'
            self.rolling_rejected=True
            j.save(True)
        elif (event.command=='pick' and event.status in ('not_ready','stale') and p['action']=='pick'
              and p.get('station_fast') and self.motion.phase=='station'
              and p.get('pick_sends',0)<3):
            p['action']='plan'
            p['pick_retry_after']=event.received_at
            p['last_pick_rejection']=event.status
            j.save(True)
        elif event.command=='pick' and event.status in ('invalid','not_ready','stale') and p['action']=='pick':
            # Explicit non-acceptance. Release this station; never issue an alternative PICK.
            self.skip('pick_'+event.status)
        elif event.command=='query' and event.status in ('unknown','stale'):
            if p['action']=='plan' and not self.motion.target_id:
                j.finish('skipped','plan_not_accepted')
            elif self.motion.phase in ('done','fault','scout') and not self.motion.target_id:
                j.finish('unknown_result','board_has_no_retained_result')
        if self.motion.phase in ('done','fault') and not j.pending:
            self.finished()

    def finished(self):
        j=self.journal
        if self.done:return
        for t in j.inventory.targets:
            if t.status=='candidate':
                t.status,t.reason='pending','no_station_before_route_end'
        j.save(True)
        print(json.dumps({'run':j.run,'phase':j.phase,'report':str(j.file)},ensure_ascii=False),flush=True)
        ctrl=get_adaptive_controller()
        if ctrl is not None and not self.recovering_previous:
            try:
                run_data=json.loads(j.file.read_text(encoding='utf8'))
                if run_data.get('direction') not in (-1,1) and self.motion and self.motion.direction in (-1,1):
                    run_data['direction']=self.motion.direction
                summary=ctrl.update_from_run(run_data)
                if summary is not None:
                    print(f"[ADAPT] run={summary['run_id']} reward={summary['reward']} params={summary['params']}",flush=True)
            except Exception as exc:
                print(f'[ADAPT:warn] {exc}',flush=True)
        if self.recovering_previous:
            self.ignored.add(j.run)
            self.journal=self.motion=None
            self.recovering_previous=False
        else:self.done=True

    def skip(self,reason):
        p=self.journal.pending
        p.update(action='skip',reason=reason)
        self.journal.save(True)
        self.link.skip(self.journal.run,p['token'])
        self.sent_at=self.clock()

    @staticmethod
    def _jaw_slope(target, direction):
        rate = target.view_rate if target is not None else None
        if rate is None or target.camera_point_mm is None or target.mark not in (1,2):
            return -.8*direction
        z = target.camera_point_mm[2]
        return rate[0]-(jaw_x_for_depth(target.mark,z+rate[2])-jaw_x_for_depth(target.mark,z))

    def _servo_stop(self,m,s,at,now,servo,dx,track,*,fine=False,lean_mm=0):
        if now-self.servo_sent_at < (.30 if fine else .10):
            return False
        slope=self._jaw_slope(track,m.direction)
        if fine:
            if servo.fine_count>=2:
                return False
            if not -1.45 <= slope*m.direction < -.25:
                slope=-.8*m.direction
            change=max(-30.,min(30.,dx/slope))
            if abs(change)<5.:
                change=math.copysign(5.,change)
            stop=round(s+change)
        elif lean_mm:
            stop=servo.stop_mm
        else:
            if not -1.45 <= slope*m.direction < -.25:
                return False
            desired=s+dx/slope
            token=(m.run_id,m.target_id)
            if token!=self.retarget_token or (self.retarget_samples and at-self.retarget_samples[-1][0]>.6):
                self.retarget_samples.clear()
                self.retarget_token=token
            self.retarget_samples.append((at,desired))
            if len(self.retarget_samples)<2:
                return False
            desired=median(item[1] for item in self.retarget_samples)
            stop=round(servo.stop_mm+max(-12.,min(12.,desired-servo.stop_mm)))
            if abs(stop-servo.stop_mm)<3:
                return False
        try:
            if self.link.servo_stop(m,stop,at,fine=fine,lean_mm=lean_mm):
                self.servo_sent_at=now
                if not fine:
                    self.last_retarget_lean=lean_mm
                return True
        except PickError:
            pass
        return False

    def _station_sighting(self,p,fruits,s,servo):
        plan=p.get('plan_observation') or {}
        anchor=p.get('range_anchor')
        point=anchor['point_mm'] if anchor else plan.get('camera_point_mm')
        surface=anchor['surface_mm'] if anchor else plan.get('surface_mm')
        if point is None or surface is None:
            return None
        lean=servo.lean_mm if servo is not None else p.get('lean_mm')
        shift=(lean or 0)-(anchor['lean_mm'] if anchor else 0)
        x,y,z=point
        y+=shift*math.sin(front_pitch())
        z-=shift*math.cos(front_pitch())
        surface-=shift*math.cos(front_pitch())
        if z<=0:
            return None
        mark=p['mark']
        jaw_u=321.13+jaw_x_for_depth(mark,z)*FRONT_FOCAL_PX/z
        ref=p.get('station_reference_box') or p.get('reference_box')
        ref_v=(ref[1]+ref[3])*.5 if ref else None
        near=p.get('station_reference_box') is not None and abs(s-p.get('reference_s_mm',s))<=75.
        ref_u=(ref[0]+ref[2])*.5 if near else jaw_u
        candidates=[]
        for f in fruits:
            if f.mark not in (None,mark):
                continue
            left,top,right,bottom=f.box
            u,v=(left+right)*.5,(top+bottom)*.5
            distance=math.hypot((u-ref_u)/max(right-left,20.),(v-ref_v)/max(bottom-top,25.) if ref_v is not None else 0.)
            tracked=p.get('estimate_track_id') is not None and f.depth_track_id==p['estimate_track_id']
            if tracked or distance<=1.35:
                candidates.append((not tracked,distance,-f.score,f))
        if not candidates:
            return None
        f=min(candidates,key=lambda item:item[:3])[3]
        if f.point is not None and f.surface is not None:
            return f,f.point,f.surface,f.depth_source
        u=(f.box[0]+f.box[2])*.5
        return f,((u-321.13)*z/FRONT_FOCAL_PX,y,z),surface,'plan_fallback'

    @staticmethod
    def _record_queued_pick(p,m):
        obs=dict(p['queued_observation'])
        p.update(action='pick',station_fast=True,pick_observation=obs,pick_depth_source=obs['depth_source'],
                 required_stroke_mm=obs['required_stroke_mm'],stroke=obs['sent_stroke_mm'],
                 excess_mm=round(max(0.,obs['required_stroke_mm']-LIMIT_MM),1))
        if m.phase=='picking':
            obs['confirmed_station_mm']=m.s_mm

    def _queue_station_pick(self,m,j,p,s,at,now,fruits,track,servo):
        selected=self._station_sighting(p,fruits,s,servo)
        if selected is None:
            return
        f,point,surface,depth_source=selected
        mark=p['mark']
        dx=jaw_x_for_depth(mark,point[2])-point[0]
        predicted_dx=dx-self._jaw_slope(track,m.direction)*(servo.stop_mm-s)
        if depth_source!='measured' or not 0.<=servo.stop_mm-s<=45. or abs(predicted_dx)>10.:
            return
        stroke=required_stroke(mark,surface,point=point)
        if stroke is None:
            return
        ctrl=get_adaptive_controller()
        stroke+=ctrl.stroke_bias() if ctrl else 0.
        sent=min(float(LIMIT_MM),max(0.,stroke))
        observation=dict(mode='prepared_station',captured_monotonic_s=at,source_mm=round(s,1),
                         stop_mm=servo.stop_mm,predicted_dx_jaw_mm=round(predicted_dx,1),
                         camera_point_mm=point,surface_mm=surface,depth_source=depth_source,track_id=f.depth_track_id,
                         required_stroke_mm=round(stroke,1),sent_stroke_mm=round(sent,1),clamped=stroke>LIMIT_MM,
                         lean_mm=servo.lean_mm)
        try:
            if self.link.queue_pick(m,mark,sent,at):
                p['queued_observation']=observation
                p['queue_pick_sent_at']=now
                j.dirty=True
        except PickError:
            pass

    def _measure_pick_alignment(self,j,p,s,at,fruits,servo):
        if 'post_stop_alignment' in p or not p.get('board_pick_timing'):
            return
        motion=self.link.frame_state_at(at,j.run)
        station=p['board_pick_timing']['station_ms']
        if (motion is None or not motion.get('pose_valid') or motion.get('phase') not in ('station','picking')
                or ((motion['board_ms']-station)&0xffffffff)>=0x80000000):
            return
        selected=self._station_sighting(p,fruits,s,servo)
        if selected is None:
            return
        _,point,surface,depth_source=selected
        p['post_stop_alignment']={
            'board_frame_ms':motion['board_ms'],'station_mm':round(s,1),'source':depth_source,
            'dx_jaw_mm':round(jaw_x_for_depth(p['mark'],point[2])-point[0],1),
            'required_stroke_mm':required_stroke(p['mark'],surface,point=point),
        }
        j.dirty=True

    def _pick_at_station(self,m,j,p,s,at,now,fruits,track,servo):
        if at<=max(self.station_since,p.get('pick_retry_after',-math.inf)):
            return
        if (p.get('queue_pick_status')=='accepted' or
                (p.get('queued_observation') and p.get('queue_pick_status') is None
                 and now-p['queue_pick_sent_at']<.35)):
            return
        selected=self._station_sighting(p,fruits,s,servo)
        if selected is None:
            return
        f,point,surface,depth_source=selected
        mark=p['mark']
        x,_,z=point
        jaw=jaw_x_for_depth(mark,z)
        dx=jaw-x
        fine_thresh=10.0 if depth_source=='measured' else 18.0
        fine_rejected=(p.get('last_servo_rejection') or {}).get('command')=='fine'
        if servo is not None and servo.fine_count<2 and not fine_rejected and abs(dx)>fine_thresh:
            if self._servo_stop(m,s,at,now,servo,dx,track,fine=True):
                return
            if now-self.servo_sent_at<.30 and now-(self.station_since or now)<.80:
                return
        if (servo is None or servo.fine_count>=2 or fine_rejected) and abs(dx)>26.0:
            self.skip('station_misaligned')
            return
        stroke=required_stroke(mark,surface,point=point)
        if stroke is None:
            stroke=(p.get('plan_observation') or {}).get('stroke_mm')
        if stroke is None:
            return
        ctrl=get_adaptive_controller()
        stroke=float(stroke)+(ctrl.stroke_bias() if ctrl else 0.)
        sent=min(float(LIMIT_MM),max(0.,stroke))
        mode='station_plan_fallback' if depth_source=='plan_fallback' else 'station'
        p.update(action='pick',station_fast=True,pick_depth_source=depth_source,stroke=sent,
                 required_stroke_mm=round(stroke,1),excess_mm=round(max(0.,stroke-LIMIT_MM),1))
        p['pick_observation']={
            'mode':mode,'captured_monotonic_s':at,'station_mm':round(s,1),'stop_mm':p['stop'],
            'lead_mm':round(p['stop']-s,1),'yaw_deg':m.yaw_deg,'v_mm_s':m.v_mm_s,
            'camera_point_mm':point,'camera_x_mm':round(x,1),'jaw_x_mm':round(jaw,1),'dx_jaw_mm':round(dx,1),
            'surface_mm':surface,'depth_source':depth_source,'track_id':f.depth_track_id,
            'required_stroke_mm':round(stroke,1),'sent_stroke_mm':round(sent,1),'clamped':stroke>LIMIT_MM,
            'lean_mm':servo.lean_mm if servo else p.get('lean_mm'),
        }
        j.save(True)
        self.sent_at=now
        try:
            self.link.pick(j.run,p['token'],mark,sent,at)
        except PickError:
            p['action']='plan'
            p['last_pick_rejection']='stale_local_frame'
            j.dirty=True
            return
        p['pick_sends']=p.get('pick_sends',0)+1
        j.dirty=True
        print(f'[PICK:{mode}] mark={mark} s={s:.1f}mm dx_jaw={dx:.1f}mm stroke={stroke:.1f}->{sent:.1f}mm',flush=True)

    def frame(self,active,report,secondary):
        m,j=self.motion,self.journal
        if not m or self.done:return True
        now=self.clock()
        at=report['rgb_epoch']
        if (at<self.run_since or not 0<=now-at<=.5 or m.phase in ('done','fault')
                or not 0<=now-m.received_at<=.25):
            return True
        valid=self.usable_camera_frame(report)
        if valid:self.seen[active]=at
        s=self.link.pose_at(at,j.run)
        if s is None:return False  # try after the next pose brackets capture time
        if m.direction not in (-1,1):return True
        if valid:j.record_frame(j.inventory.side(active),s)
        p=j.pending
        servo_at=getattr(self.link,'servo_at',None)
        servo=servo_at(m,now) if servo_at else None
        if isinstance(j.inventory,ObservedMotionInventory):
            j.inventory.fine_target_id=(p['id'] if p and servo is not None and servo.fine_count else None)
        fruits=self.frame_sightings(report,active,secondary)
        updates=j.inventory.observe(active,at,s,fruits,direction=m.direction,
                                    earliest_s=max(s,m.s_mm,self.minimum_stop_mm(m,now)),
                                    yaw_deg=m.yaw_deg)
        if active:
            for u in updates:
                if u.depth_source=='measured' and u.camera_point_mm is not None and u.surface is not None:
                    z_meas=float(u.camera_point_mm[2])
                    surf_meas=float(u.surface)
                    prev_ekf=self.ekf_depth.get(u.id)
                    self.depth_measured_at[u.id]=at
                    if prev_ekf is None:
                        self.ekf_depth[u.id]=(z_meas,surf_meas,25.0)
                    else:
                        z_est,surf_est,var_z=prev_ekf
                        p_pred=var_z+4.0
                        k_gain=p_pred/(p_pred+25.0)
                        self.ekf_depth[u.id]=(
                            z_est+k_gain*(z_meas-z_est),
                            surf_est+k_gain*(surf_meas-surf_est),
                            (1.0-k_gain)*p_pred,
                        )
        j.dirty|=bool(updates)
        if active and p and p['mark'] in (1,2) and p['token']==m.target_id and m.phase=='picking':
            self._measure_pick_alignment(j,p,s,at,fruits,servo)
        if not active or not p or p['action']!='plan' or p['token']!=m.target_id:
            return True
        track=next((t for t in updates if t.id==p['id'] and t.mark in (None,p['mark'])),None)
        if servo is not None:
            if not p.get('servo_enabled'):
                j.dirty=True
            p['servo_enabled']=True
            if p['stop']!=servo.stop_mm:
                p.setdefault('initial_stop_mm',p['stop'])
                changes=p.setdefault('servo_updates',[])
                changes.append({'stop_mm':servo.stop_mm,'board_ms':servo.board_ms,'fine_count':servo.fine_count})
                p['stop']=servo.stop_mm
                j.dirty=True
            if servo.moving:
                return True
            if servo.lean_mm is not None:
                p['lean_mm']=servo.lean_mm
                if servo.lean_target_mm:
                    p['lean_target_mm']=servo.lean_target_mm
            if m.phase=='approach' and p['mark'] in (1,2) and servo.fine_count==0:
                measured=(track is not None and track.depth_source=='measured'
                          and track.camera_point_mm is not None and track.surface is not None
                          and track.reason!='motion_sample_outlier')
                if track is not None and track.box:
                    p['station_reference_box']=list(track.box)
                    p['reference_s_mm']=s
                if measured:
                    p['range_anchor']={'point_mm':track.camera_point_mm,'surface_mm':track.surface,
                                       'lean_mm':servo.lean_mm or 0}
                if servo.queue_pick:
                    self._queue_station_pick(m,j,p,s,at,now,fruits,track,servo)
                if servo.lean_mm is not None and not self.lean_rejected:
                    demand=track.stroke if measured else (p.get('plan_observation') or {}).get('stroke_mm')
                    if demand is not None:
                        origin=servo.lean_mm if measured else 0
                        goal=round(min(80.,origin+max(0.,demand-(LIMIT_MM-2.))))
                        if goal>servo.lean_target_mm+3 and self._servo_stop(m,s,at,now,servo,None,track,lean_mm=goal):
                            j.dirty=True
                            return True
                if (measured
                        and track.view_rate is not None and track.reason!='motion_sample_outlier'):
                    x,_,z=track.camera_point_mm
                    self._servo_stop(m,s,at,now,servo,jaw_x_for_depth(p['mark'],z)-x,track)
                elif (track is not None and track.depth_source is None and track.id in self.ekf_depth
                      and 0<=at-self.depth_measured_at.get(track.id,-math.inf)<=.40):
                    same_box=[fruit for fruit in fruits if fruit.score>=.55 and iou(track.box,fruit.box)>.5]
                    if len(same_box)==1:
                        z=self.ekf_depth[track.id][0]
                        u=(same_box[0].box[0]+same_box[0].box[2])*.5
                        x=(u-321.13)*z/FRONT_FOCAL_PX
                        self._servo_stop(m,s,at,now,servo,jaw_x_for_depth(p['mark'],z)-x,track)
        elif p.get('servo_enabled') and m.phase!='station':
            return True
        if m.phase=='station' and p['mark'] in (1,2) and p.get('servo_enabled'):
            self._pick_at_station(m,j,p,s,at,now,fruits,track,servo)
            return True
        rolling=self.rolling_pick and not self.rolling_rejected and m.phase=='approach'
        if not rolling and (m.phase!='station' or at<=self.station_since):
            return True
        def _station_aligned(t):
            if t.aligned:
                return True
            return (
                t.camera_x is not None
                and t.camera_point_mm is not None
                and abs(t.camera_x-jaw_x_for_depth(t.mark,t.camera_point_mm[2]))<=25.0
            )
        matches=[t for t in updates if t.id==p['id'] and t.mark==p['mark'] and (rolling or _station_aligned(t))
                 and not p.get('estimate_track_lost_on_restart')
                 and (p.get('estimate_track_id') is None or t.depth_track_id==p['estimate_track_id']
                      or (not rolling and t.depth_source=='measured'))
                 and (t.mark!=3 or (t.depth_source=='measured' and t.lift_height_mm is not None
                                     and p.get('estimate_track_id') is not None))
                 and t.stroke is not None and 0 <= t.stroke <= TRIAL_STROKE_LIMIT_MM
                 and ((-10. <= p['stop']-s <= 55.) if rolling else abs(p['stop']-s)<=15.)]
        if not matches and servo is None and not p.get('estimate_track_lost_on_restart'):
            plan_surf=(p.get('plan_observation') or {}).get('surface_mm')
            rebound=[t for t in updates if t.depth_source=='measured' and t.mark==p['mark'] and (rolling or _station_aligned(t))
                     and t.stroke is not None and 0 <= t.stroke <= TRIAL_STROKE_LIMIT_MM
                     and ((-10. <= p['stop']-s <= 55.) if rolling else abs(p['stop']-s)<=15.)
                     and (t.mark!=3 or t.lift_height_mm is not None)
                     and (plan_surf is None or (t.surface is not None and abs(t.surface-plan_surf)<=60.))]
            if len(rebound)==1:
                matches=rebound
            elif len(rebound)>1 and not rolling:
                matches=[min(rebound,key=lambda t:abs(t.camera_x-jaw_x_for_depth(t.mark,t.camera_point_mm[2]))
                             if (t.camera_x is not None and t.camera_point_mm is not None) else 999.0)]
        if len(matches)!=1:
            if rolling:
                return True
            if abs(p['stop']-s)<=15.:
                early_cands=[
                    (u.camera_x-jaw_x_for_depth(u.mark,u.camera_point_mm[2]))*m.direction
                    for u in updates
                    if u.mark==p['mark'] and u.camera_x is not None and u.camera_point_mm is not None
                ]
                if servo is None and any(25.0<ax<120.0 for ax in early_cands):
                    self.parked_early+=1
                    if self.parked_early>=2:
                        self.parked_early=0
                        self.parked.clear()
                        self.parked_fallback.clear()
                        print(f'[SKIP:stopped_early_replan] mark={p["mark"]} s={s:.1f}mm ahead_x={[round(ax,1) for ax in early_cands]}',flush=True)
                        self.skip('stopped_early_replan')
                        return True
                elif early_cands:
                    self.parked_early=0
            if abs(p['stop']-s)<=15. and p['mark'] in (1,2) and not p.get('estimate_track_lost_on_restart'):
                plan_obs=p.get('plan_observation') or {}
                plan_pt=plan_obs.get('camera_point_mm')
                plan_surf=plan_obs.get('surface_mm')
                plan_stroke=plan_obs.get('stroke_mm')
                ekf_entry=self.ekf_depth.get(p['id'])
                if ekf_entry is not None:
                    z_est,surf_est,_=ekf_entry
                elif plan_pt is not None and plan_surf is not None:
                    z_est,surf_est=float(plan_pt[2]),float(plan_surf)
                else:
                    z_est,surf_est=None,None
                if plan_stroke is None and surf_est is not None:
                    plan_stroke=required_stroke(p['mark'],surf_est,point=plan_pt)
                if z_est is not None and plan_stroke is not None and 0<=float(plan_stroke)<=TRIAL_STROKE_LIMIT_MM:
                    jaw_x=jaw_x_for_depth(p['mark'],z_est)
                    jaw_u=321.13+jaw_x*FRONT_FOCAL_PX/max(150.0,z_est)
                    fused_boxes=[]
                    for fb in fruits:
                        if fb.score<0.45:
                            continue
                        u_mid=0.5*(fb.box[0]+fb.box[2])
                        x_fused=(u_mid-321.13)*z_est/FRONT_FOCAL_PX
                        dx_fused=jaw_x-x_fused
                        ahead_fused=(x_fused-jaw_x)*m.direction
                        fused_boxes.append((abs(dx_fused),u_mid,fb.score,x_fused,dx_fused,ahead_fused))
                    fb_cands=[item for item in fused_boxes if item[0]<=24.0]
                    if servo is None and not fb_cands and any(25.0<item[5]<110.0 for item in fused_boxes):
                        self.parked_early+=1
                        if self.parked_early>=2:
                            self.parked_early=0
                            self.parked.clear()
                            self.parked_fallback.clear()
                            ahead_vals=[round(item[5],1) for item in fused_boxes if 25.0<item[5]<110.0]
                            print(f'[SKIP:stopped_early_replan_fused] mark={p["mark"]} s={s:.1f}mm ahead_x={ahead_vals}',flush=True)
                            self.skip('stopped_early_replan')
                            return True
                        return True
                    if fb_cands:
                        self.parked.clear()
                        self.parked_misses=0
                        self.parked_early=0
                        _,u_mid,fb_score,x_fused,dx_fused,_=min(fb_cands,key=lambda item:item[0])
                        if self.parked_fallback and (at<=self.parked_fallback[-1][0] or at-self.parked_fallback[-1][0]>1.2):
                            self.parked_fallback.clear()
                        self.parked_fallback=(self.parked_fallback+[(at,u_mid,fb_score)])[-4:]
                        if len(self.parked_fallback)>=2:
                            ctrl=get_adaptive_controller()
                            req_stroke=float(plan_stroke)+(ctrl.stroke_bias() if ctrl is not None else 0.0)
                            pick_stroke=min(float(LIMIT_MM),max(0.0,req_stroke))
                            p.update(action='pick',stroke=pick_stroke,required_stroke_mm=round(req_stroke,1),
                                     excess_mm=round(max(0.,req_stroke-LIMIT_MM),1),mark=p['mark'],
                                     pick_depth_source='plan_fallback')
                            lead_mm=round(float(p['stop']-s),1)
                            du_px=round(float(jaw_u-u_mid),1)
                            fused_pt=[round(float(x_fused),1),plan_pt[1] if plan_pt else 0.0,round(float(z_est),1)]
                            p['pick_observation']={
                                'captured_monotonic_s':at,
                                'mode':'station_plan_fallback',
                                'station_mm':round(float(s),1),
                                'stop_mm':round(float(p['stop']),1),
                                'lead_mm':lead_mm,
                                'v_mm_s':round(float(m.v_mm_s),1) if m.v_mm_s is not None else None,
                                'yaw_deg':round(float(m.yaw_deg),2) if m.yaw_deg is not None else None,
                                'u_mid_px':round(float(u_mid),1),
                                'jaw_u_px':round(float(jaw_u),1),
                                'du_jaw_px':du_px,
                                'score':round(float(fb_score),3),
                                'camera_point_mm':fused_pt,
                                'camera_x_mm':round(float(x_fused),1),
                                'jaw_x_mm':round(float(jaw_x),1),
                                'dx_jaw_mm':round(float(dx_fused),1),
                                'ekf_z_mm':round(float(z_est),1),
                                'surface_mm':round(float(surf_est),1) if surf_est is not None else plan_surf,
                                'required_stroke_mm':round(req_stroke,1),
                                'sent_stroke_mm':round(pick_stroke,1),
                                'clamped':bool(req_stroke>LIMIT_MM),
                                'depth_source':'plan_fallback',
                                'height_mm':vertical(fused_pt),
                                'track_id':plan_obs.get('track_id'),
                            }
                            j.save(True)
                            self.sent_at=now
                            self.parked_fallback.clear()
                            try:
                                print(f'[PICK:station_plan_fallback] mark={p["mark"]} s={s:.1f}mm stop={p["stop"]:.1f}mm u={u_mid:.1f}->{jaw_u:.1f}px dx_jaw={dx_fused:.1f}mm stroke={req_stroke:.1f}->{pick_stroke:.1f}mm',flush=True)
                                self.link.pick(j.run,p['token'],p['mark'],pick_stroke,at)
                            except PickError:
                                self.skip('stale_post_stop_frame')
                        return True
            self.parked_fallback.clear()
            if not updates and self.parked and self.parked_misses<1:
                self.parked_misses+=1
                return True
            self.parked.clear()
            self.parked_misses=0
            return True
        self.parked_fallback.clear()
        self.parked_early=0
        t=matches[0]
        if rolling:
            if t.mark==3:
                p['lift_height_mm']=t.lift_height_mm
                p['lift_deg']=middle_lift_deg(p['lift_height_mm'])
        else:
            self.parked_misses=0
            if self.parked and (at<=self.parked[-1][0] or at-self.parked[-1][0]>1.2):
                self.parked.clear()
            self.parked=(self.parked+[(at,t.stroke,t.surface,t.camera_x,t.lift_height_mm)])[-5:]
            # Require two consecutive stable exposures after the station event.
            frames_needed=2
            if len(self.parked)<frames_needed:return True
            recent=self.parked[-2:]
            if any(max(row[i] for row in recent)-min(row[i] for row in recent)>limit
                   for i,limit in ((1,5),(2,5),(3,8))):
                return True
            if t.mark==3:
                heights=[sample[4] for sample in recent]
                if any(v is None for v in heights) or max(heights)-min(heights)>6.:
                    return True
                p['lift_height_mm']=median(heights)
                p['lift_deg']=middle_lift_deg(p['lift_height_mm'])
        effective_stroke=float(t.stroke)
        if not rolling and t.depth_source!='measured' and p.get('plan_depth_source')=='measured':
            plan_st=(p.get('plan_observation') or {}).get('stroke_mm')
            if plan_st is not None and 0<=float(plan_st)-effective_stroke<=25.0:
                effective_stroke=float(plan_st)
        ctrl=get_adaptive_controller()
        if ctrl is not None:
            effective_stroke+=ctrl.stroke_bias()
        pick_stroke=min(float(LIMIT_MM), max(0.0, effective_stroke))
        p.update(action='pick',stroke=pick_stroke,required_stroke_mm=round(effective_stroke,1),excess_mm=round(max(0.,effective_stroke-LIMIT_MM),1),mark=t.mark,pick_depth_source=t.depth_source)
        jaw_x = jaw_x_for_depth(t.mark, t.camera_point_mm[2]) if t.camera_point_mm else None
        dx_jaw = round(float(jaw_x - t.camera_x), 1) if (jaw_x is not None and t.camera_x is not None) else None
        lead_mm = round(float(p['stop'] - s), 1)
        p['pick_observation'] = {
            'captured_monotonic_s': at,
            'mode': 'rolling' if rolling else 'station',
            'station_mm': round(float(s), 1),
            'stop_mm': round(float(p['stop']), 1),
            'lead_mm': lead_mm,
            'v_mm_s': round(float(m.v_mm_s), 1) if m.v_mm_s is not None else None,
            'yaw_deg': round(float(m.yaw_deg), 2) if m.yaw_deg is not None else None,
            'camera_point_mm': t.camera_point_mm,
            'camera_x_mm': round(float(t.camera_x), 1) if t.camera_x is not None else None,
            'jaw_x_mm': round(float(jaw_x), 1) if jaw_x is not None else None,
            'dx_jaw_mm': dx_jaw,
            'surface_mm': t.surface,
            'required_stroke_mm': round(effective_stroke, 1),
            'sent_stroke_mm': round(float(pick_stroke), 1),
            'clamped': bool(effective_stroke > LIMIT_MM),
            'depth_source': t.depth_source,
            'height_mm': vertical(t.camera_point_mm),
            'track_id': t.depth_track_id,
        }
        j.save(True)
        self.sent_at=now
        try:
            mode_tag = 'rolling' if rolling else 'station'
            print(f'[PICK:{mode_tag}] mark={t.mark} s={s:.1f}mm stop={p["stop"]:.1f}mm lead={lead_mm:+.1f}mm dx_jaw={dx_jaw}mm stroke={t.stroke:.1f}->{pick_stroke:.1f}mm', flush=True)
            if t.mark==3:
                self.link.pick(j.run,p['token'],3,pick_stroke,at,lift_deg=p['lift_deg'])
            else:
                self.link.pick(j.run,p['token'],t.mark,pick_stroke,at)
        except PickError:
            # The local link rejects stale frames before writing a datagram.
            self.skip('stale_post_stop_frame')
        return True

    def tick(self):
        j,m=self.journal,self.motion
        now=self.clock()
        if self.done:return
        if now-self.last_notice>=5:
            if not m or now-m.received_at>.3:
                print('等待 F407 的本趟运行状态',flush=True)
            elif m.phase not in ('done','fault'):
                missing=[j.inventory.side(side) for side in self.required_streams if now-self.seen.get(side,-math.inf)>1.2]
                if missing:print('等待有效且新鲜的 RGB-D 帧：'+', '.join(missing),flush=True)
            self.last_notice=now
        if not j or now-m.received_at>.3:return
        if m.phase=='wait':
            if (all(now-self.seen.get(side,-math.inf)<1.2 for side in self.required_streams)
                    and now-self.sent_at>=.2):
                self.link.ready(j.run)
                self.sent_at=now
        elif j.pending:
            p=j.pending
            fast_station=p.get('servo_enabled') and p['mark'] in (1,2)
            if (p['action']=='plan' and m.phase=='station' and m.target_id==p['token']
                    and now-self.station_since>(1.2 if fast_station else 4.5)):
                reason='no_current_target_for_pick' if fast_station else 'new_frames_not_in_grasp_window'
                if p.get('last_pick_rejection'):
                    reason='pick_retry_no_fresh_frame'
                self.skip(reason)
            elif now-self.sent_at>.35:
                if p['action']=='skip' and m.phase=='station': self.link.skip(j.run,p['token'])
                elif p['action']=='pick' and m.phase=='station' and m.target_id==p['token']:
                    # A lost PICK datagram leaves the board parked. Its original visual data
                    # have expired; subsequently query, then skip if still at the station.
                    if now-self.station_since>6.:self.skip('pick_unconfirmed_at_station')
                    else:self.link.query(j.run,p['token'])
                else:self.link.query(j.run,p['token'])
                self.sent_at=now
        elif m.phase=='scout' and m.pose_valid and m.target_id==0:
            floor_mm=max(0,self.minimum_stop_mm(m,now))
            done_stops=[(x.mark, x.stop if x.stop is not None else x.last_s)
                        for x in j.inventory.targets if x.status in ('success','empty')]
            candidates=[t for t in j.inventory.targets if t.serial==self.source_serial
                        and t.status=='candidate' and 0<=now-t.last_at<.48 and
                        t.stop is not None and floor_mm<=t.stop<=j.inventory.goal_mm
                        and not any(m_done==t.mark and abs(t.stop-s_done)<140.0 for m_done,s_done in done_stops)]
            if candidates:
                t=min(candidates,key=lambda f:(f.stop,f.id))
                j.begin(t)
                try:
                    print(f'[PLAN] id={t.id} mark={t.mark} s={t.last_s:.1f}mm stop={j.pending["stop"]:.1f}mm stroke={t.stroke}', flush=True)
                    self.link.plan(j.run,j.seq,j.pending['stop'],t.last_at,source_mm=t.last_s)
                except PickError:
                    t.stop,t.streak=None,0
                    j.finish('pending','stale_plan_frame')
                self.sent_at=now
        j.save()


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm-side',choices=('left',),default='left',
                        help='AY4J53100HG and ID1/3/5 are fixed on the left when facing the vehicle nose')
    parser.add_argument('--factory',type=Path,default=Path(__file__).resolve().parent/'factory')
    parser.add_argument('--model',type=Path,default=MODEL)
    parser.add_argument('--output',type=Path,default=Path.home()/'projects/mango_robot/row2200_runs')
    parser.add_argument('--stream-map',type=Path,default=Path.home()/'projects/mango_robot/dual_camera/rgbd_status.json')
    parser.add_argument('--shm',default='/dev/shm')
    parser.add_argument('--other-geometry',type=Path,help='Optional measured geometry of the observation-only camera')
    args=parser.parse_args(argv)
    other=load_secondary(args.other_geometry)
    sights=[RegisteredSight(args.factory,args.shm,args.stream_map,MangoDetector(args.model),
                            index=i,serial=serial) for i,serial in enumerate((OTHER_CAMERA,FRONT_CAMERA_SERIAL))]
    with RowLink.open() as link, ThreadPoolExecutor(max_workers=2) as workers:
        scout=Scout(link,args.output,args.arm_side)
        futures={}
        waiting=[deque(maxlen=12),deque(maxlen=12)]
        try:
            while not scout.done:
                for event in link.poll(.015):scout.event(event)
                for i,sight in enumerate(sights):
                    future=futures.get(i)
                    if future is not None:
                        if future.done():
                            result=future.result()
                            if result is not None:waiting[i].append(result[0])
                            del futures[i]
                    while waiting[i] and scout.frame(bool(i),waiting[i][0],other):
                        waiting[i].popleft()
                    # Check both live cameras during the start handshake. All packet
                    # handling and route-pose interpolation stay on the polling thread.
                    if scout.motion and not scout.done and i not in futures:
                        futures[i]=workers.submit(sight.read_report)
                scout.tick()
        finally:
            if scout.journal:scout.journal.save(True)
        return int(scout.motion.phase=='fault')


if __name__=='__main__':
    sys.exit(main())


