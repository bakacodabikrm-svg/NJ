"""Fixed-camera fruit geometry for the AY4J53100HG / ID1,3,5 installation."""
from collections import deque
from dataclasses import dataclass, replace
import math

import numpy as np

from pick_sight import (FRONT_LEVELS_MM, FRONT_PITCH,
                        front_camera_height, front_levels, front_pitch, front_speed_range)
from row_scout import Sighting, front_geometry


@dataclass(frozen=True)
class DepthEstimate:
    sighting: Sighting
    source: str
    track_id: int
    motion_rate: tuple | None
    motion_span_mm: float
    station_confirmed: bool
    measured_at: float | None
    measured_surface_mm: float | None
    surface_min_mm: float
    surface_max_mm: float
    range_basis: str


@dataclass
class View:
    at: float
    s: float
    yaw: float
    phase: str
    fruit: Sighting
    ray: np.ndarray
    half_size_factor: float
    background: tuple | None


@dataclass
class MotionFit:
    mark: int
    height: float
    radius: float | None
    rate: np.ndarray
    point: np.ndarray
    view: View
    span: float
    residual_mm: float
    ray_bias: np.ndarray | None
    landmark: tuple | None = None


UP = np.array([0., -math.cos(FRONT_PITCH), -math.sin(FRONT_PITCH)])
CAMERA_HEIGHT = 630.


def _up():
    pitch = front_pitch()
    return np.array([0., -math.cos(pitch), -math.sin(pitch)])


def yaw_rotation(degrees):
    x,y,z=_up()
    skew=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    a=math.radians((degrees+180.)%360.-180.)
    return np.eye(3) + math.sin(a)*skew + (1.-math.cos(a))*(skew@skew)


def background_pose(data, at):
    if not data or not data.get('valid') or data.get('frame_s')!=at:
        return None
    try:
        matrix=np.asarray(data['anchor_from_camera'],dtype=float)
        segment=(data['segment'],data['anchor_s'])
    except (KeyError,TypeError,ValueError):
        return None
    if (matrix.shape!=(4,4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3],(0,0,0,1),atol=.001)
            or not np.allclose(matrix[:3,:3].T@matrix[:3,:3],np.eye(3),atol=.01)
            or np.linalg.det(matrix[:3,:3])<.99):
        return None
    return segment,matrix


def plane_point(view,height,radius,ray_bias=None):
    ray=view.ray if ray_bias is None else view.ray+ray_bias
    downward=-float(ray@_up())
    if downward<=.15:
        return None
    z=(front_camera_height()-height)/downward
    surface=z/(1.+view.half_size_factor) if radius is None else z-radius
    if surface<=0 or not 14<=view.half_size_factor*surface/.42<=92:
        return None
    return ray*z,float(surface)


def triangulate(views):
    """Metric intersection of image rays using the measured background camera poses."""
    cur=views[-1]
    if cur.background is None:
        return None
    group=[v for v in views if v.background and v.background[0]==cur.background[0]]
    if len(group)<3:
        return None
    poses=np.array([v.background[1] for v in group])
    centres=poses[:,:3,3]
    rays=np.array([p[:3,:3]@v.ray for p,v in zip(poses,group)])
    rays/=np.linalg.norm(rays,axis=1)[:,None]
    parallax=float(np.linalg.norm(np.cross(rays[0],rays[-1])))
    if np.linalg.norm(centres[-1]-centres[0])<40. or parallax<.10:
        return None
    projections=np.eye(3)-rays[:,:,None]*rays[:,None,:]
    a=projections.sum(axis=0)
    if np.linalg.cond(a)>2000.:
        return None
    world=np.linalg.solve(a,np.einsum('ijk,ik->j',projections,centres))
    relative=world-centres
    ranges=np.einsum('ij,ij->i',relative,rays)
    if (ranges<=0).any():
        return None
    line_errors=np.linalg.norm(relative-ranges[:,None]*rays,axis=1)
    if max(line_errors)>3.5:
        return None
    # Detector-centre localization and relative-pose error both expand along shallow rays.
    bound=max(2.,float(max(line_errors))+1.)/parallax+4.
    return cur.background[0],world,bound


class DepthlessScout:
    """One unique fruit at a time. All coordinates returned are native optical mm."""
    def __init__(self,calibration):
        if (calibration is None or tuple(calibration.image_size)!=(640,360)
                or not np.allclose(calibration.body_from_camera,np.eye(4))):
            raise ValueError('expected the native 640x360 grasp-camera calibration')
        self.cal=calibration
        self.next_track=1
        self.last_frame=-math.inf
        self.reason='no_frame'
        self.evidence={}
        self._reset()

    def _reset(self):
        self.track_id=None
        self.views=deque(maxlen=9)
        self.fit=None
        self.real=None
        self.gaps=0
        self.measured_between_levels=False

    def _view(self,at,pose,f,background):
        l,t,r,b=f.box
        if (not all(math.isfinite(v) for v in (*f.box,f.score)) or f.score<.60
                or not 0<l<r<640 or not 0<t<b<360 or min(r-l,b-t)<8):
            return None
        ray=np.asarray(self.cal.point(((l+r)*.5,(t+b)*.5),1.),dtype=float)
        values=(pose.get('s_mm'),pose.get('yaw_deg'))
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):
            return None
        return View(at,*values,pose['phase'],f,ray,.42*min(r-l,b-t)/self.cal.K[0,0],
                    background_pose(background,at))

    def _same(self,v):
        p=self.views[-1]
        dt,ds=v.at-p.at,v.s-p.s
        angle=abs((v.yaw-p.yaw+180.)%360.-180.)
        if not 0<dt<=1.25 or not -6<=ds<=175 or angle>9.:
            return False
        if self.real and v.fruit.mark and self.real.fruit.mark!=v.fruit.mark:
            return False
        a=np.array(p.fruit.box); b=np.array(v.fruit.box)
        sizes=a[2:]-a[:2]; new_sizes=b[2:]-b[:2]
        if np.max(np.abs(np.log(new_sizes/sizes)))>.38:
            return False
        delta=np.linalg.norm((b[:2]+b[2:]-a[:2]-a[2:])*.5)
        floor=plane_point(p,front_levels()[0],None)
        near=160. if floor is None else max(140.,floor[0][2])
        pixel_limit=.38*min(sizes)+self.cal.K[0,0]*(1.8*abs(ds)/near+1.6*math.radians(angle))
        if delta>min(2.3*max(sizes),pixel_limit+6.):
            return False
        if self.fit:
            predicted=self._predict(v)
            if predicted is None:
                return False
            xyz,_=predicted
            uv=self.cal.pixel(xyz)
            if uv is None or np.linalg.norm(uv[0]-(b[:2]+b[2:])*.5)>max(12.,.33*min(new_sizes)):
                return False
        return True

    def _predict(self,v):
        fit=self.fit
        ds=v.s-fit.view.s
        if ds < -6 or ds>min(200.,3.*fit.span):
            return None
        old_bg=fit.view.background; new_bg=v.background
        if old_bg and new_bg and old_bg[0]==new_bg[0]:
            old=old_bg[1]; new=new_bg[1]
            point=new[:3,:3].T@(old[:3,:3]@fit.point+old[:3,3]-new[:3,3])
        else:
            angle=(v.yaw-fit.view.yaw+180.)%360.-180.
            if abs(angle)>9.:
                return None
            point=yaw_rotation(-angle)@(fit.point+ds*fit.rate[:3])
        return point,ds

    def _check(self,views,mark,height,radius,ray_bias):
        """Measure the displacement of a stationary landmark using both candidate scales."""
        values=[plane_point(v,height,radius,ray_bias) for v in views]
        if any(q is None for q in values):
            return None,{'reason':'fruit_size_or_ray'}
        # Work in the last camera's heading. The camera centre is over the vehicle centre.
        cur=views[-1]
        s=np.asarray([v.s-cur.s for v in views])
        angles=np.asarray([(v.yaw-cur.yaw+180.)%360.-180. for v in views])
        if np.max(np.abs(angles))>9.:
            return None,{'reason':'large_heading_change'}
        xyz=np.array([q[0] for q in values])
        aligned=np.array([yaw_rotation(angle)@p for angle,p in zip(angles,xyz)])
        z_surface=aligned[:,2]-(xyz[:,2]-np.array([q[1] for q in values]))
        data=np.column_stack([aligned,z_surface])
        ds=s-s.mean()
        rate=ds@(data-data.mean(axis=0))/float(ds@ds)
        residual=data-(data.mean(axis=0)+ds[:,None]*rate)
        error=float(np.max(np.linalg.norm(residual[:,:3],axis=1)))
        speed=float(np.linalg.norm(rate[:3]))
        span=float(s.max()-s.min())
        diag={'ratio':round(speed,3),'fit_error_mm':round(error,2),'span_mm':round(span,2)}
        lo_spd,hi_spd=front_speed_range()
        ok=lo_spd<=speed<=hi_spd and error<=min(10.,max(7.,.10*span))
        # A reliable static background also tests the translation direction and magnitude.
        group=[(i,v.background[1]) for i,v in enumerate(views)
               if cur.background and v.background and v.background[0]==cur.background[0]]
        if len(group)>=3 and s[group[-1][0]]-s[group[0][0]]>=32.:
            world=np.array([m[:3,:3]@xyz[i]+m[:3,3] for i,m in group])
            drift=float(np.linalg.norm(world[-1]-world[0]))
            scatter=float(np.max(np.linalg.norm(world-np.median(world,axis=0),axis=1)))
            baseline=float(np.linalg.norm(group[-1][1][:3,3]-group[0][1][:3,3]))
            diag.update(background_baseline_mm=round(baseline,2),background_drift_mm=round(drift,2))
            ok=ok and baseline>=25. and drift<=max(7.,.16*baseline) and scatter<=8.
        diag['accepted']=bool(ok)
        fit=MotionFit(mark,height,radius,rate,xyz[-1],cur,span,error,ray_bias) if ok else None
        return fit,diag

    def update(self,captured_at,frame_motion,sightings,*,background=None):
        self.evidence={}
        if not math.isfinite(captured_at) or captured_at<=self.last_frame:
            self.reason='old_frame'
            return None
        self.last_frame=captured_at
        if (not frame_motion or not frame_motion.get('pose_valid') or
                frame_motion.get('phase') not in ('scout','approach','station') or len(sightings)!=1):
            self._reset()
            self.reason='no_single_box_or_pose'
            return None
        fruit=sightings[0]
        view=self._view(captured_at,frame_motion,fruit,background)
        if view is None or fruit.reason=='overlapping_targets':
            self._reset()
            self.reason='unusable_box'
            return None
        has_range=fruit.point is not None or fruit.surface is not None
        measured=(fruit.point is not None and fruit.surface is not None and fruit.mark in (1,2)
                  and all(math.isfinite(x) for x in (*fruit.point,fruit.surface))
                  and fruit.surface>0 and fruit.point[2]>=fruit.surface)
        between=(fruit.reason=='unknown_height' and fruit.mark is None and fruit.point is not None
                 and fruit.surface is not None and all(math.isfinite(x) for x in (*fruit.point,fruit.surface))
                 and fruit.point[2]>=fruit.surface>0 and front_geometry(fruit.point,fruit.surface)[0] is None)
        same=self.track_id is not None and self._same(view)
        if ((view.phase!='station' or (same and self.measured_between_levels)) and
                (between or (self.measured_between_levels and same and not has_range))):
            # Keep a moving fruit's identity when it is outside both taught heights.
            # Withdraw inferred grasp geometry until a fresh measured height supports a mark.
            if not same or self.fit is not None or self.real is not None:
                self._reset()
            if self.track_id is None:
                self.track_id=self.next_track
                self.next_track+=1
            self.measured_between_levels=True
            self.views.append(view)
            self.reason='measured_height_outside_marks' if between else 'waiting_for_new_measured_height'
            self.evidence={'track_id':self.track_id}
            if between:
                self.evidence['height_mm']=round(front_camera_height()+float(_up()@fruit.point),1)
            return None
        if self.measured_between_levels:
            previous_id=self.track_id if same and measured else None
            self._reset()
            self.track_id=previous_id
        if has_range and (not measured or front_geometry(fruit.point,fruit.surface)[0]!=fruit.mark):
            self._reset()
            self.reason='measured_geometry_conflict'
            return None
        inconsistent=False
        if measured and self.fit:
            expected=self._predict(view)
            inconsistent=(self.fit.mark!=fruit.mark or expected is None
                          or np.linalg.norm(expected[0]-fruit.point)>20.)
        if self.views and (inconsistent or not self._same(view)):
            self._reset()
        if self.track_id is None:
            self.track_id=self.next_track
            self.next_track+=1
        self.views.append(view)
        if measured:
            self.real=view
            self.gaps=0
        else:
            self.gaps+=1
        history=(self.real is not None and captured_at-self.real.at<=1.2
                 and abs(view.s-self.real.s)<=110 and self.gaps<=2)
        if history:
            reference=self.real.fruit
            # The physical grasp centre can be offset from the YOLO box centre.
            # Carry only the same fruit's last measured angular offset.
            ray_bias=np.asarray(reference.point)/reference.point[2]-self.real.ray
            choices=[(reference.mark,front_camera_height()+float(_up()@reference.point),
                      reference.point[2]-reference.surface,ray_bias)]
        else:
            choices=[(i,h,None,None) for i,h in enumerate(front_levels(),1)]
        # Sample distinct moving stations. Repeated frames at a stop cannot establish scale.
        moving=[]
        for v in self.views:
            if v.phase!='station' and (not moving or v.s-moving[-1].s>=4.):
                moving.append(v)
        span=moving[-1].s-moving[0].s if moving else 0.
        self.evidence={'track_id':self.track_id,'moving_frames':len(moving),'span_mm':round(span,2),
                       'background_valid':view.background is not None,'hypotheses':{}}
        if view.phase!='station' and len(moving)>=3 and span>=40. and moving[-1] is view:
            fits=[]
            for mark,h,radius,bias in choices:
                fit,info=self._check(moving,mark,h,radius,bias)
                self.evidence['hypotheses'][str(mark)]=info
                if fit is not None:
                    fits.append(fit)
            # Losing the distinction between fruit levels withdraws the previous lock.
            self.fit=fits[0] if len(fits)==1 else None
            if self.fit:
                self.fit.landmark=triangulate(moving)
            elif not fits and not measured and not history:
                # An inconsistent block cannot identify a fruit. Acquire the
                # next coherent sequence under a fresh ID.
                self.track_id=self.next_track
                self.next_track+=1
                self.evidence['track_id']=self.track_id
                while len(self.views)>2:
                    self.views.popleft()
        if measured:
            source='measured'
            basis='measured'
            lo=hi=fruit.surface
        else:
            source='track_history' if history else 'height_plane'
            if self.fit and not history:
                choices=[(self.fit.mark,self.fit.height,self.fit.radius,self.fit.ray_bias)]
            if len(choices)!=1:
                self.reason='height_ambiguous_or_insufficient_motion'
                return None
            mark,h,radius,bias=choices[0]
            result=plane_point(view,h,radius,bias)
            if result is None:
                self.reason='fruit_size_or_ray'
                return None
            point,surface=result
            if history:
                basis='recent_measured_anchor'
                # A measured height/radius ties the new ray to a physical fruit.
                error=6.+.07*abs(view.s-self.real.s)
            else:
                basis='height_tolerance'
                # Both height bands use +/-25 mm in the measured fruit-level classifier.
                # Convert the vertical tolerance to optical surface Z, then allow
                # for the measured centre approximation and a two-pixel shift.
                denominator=-float(view.ray@_up())
                error=25./denominator/(1.+view.half_size_factor)+4.+2.*surface/self.cal.K[1,1]/denominator
            lo,hi=max(0.,surface-error),surface+error
            if basis=='height_tolerance' and self.fit:
                # Predicted displacement scales with the distance from the lens to
                # the fruit-height plane. Keep the wheel/slip allowance used for
                # hypothesis testing and widen it by the measured fit residual.
                ratio=float(np.linalg.norm(self.fit.rate[:3]))
                allowance=(self.fit.residual_mm+3.)/self.fit.span
                lo_spd,hi_spd=front_speed_range()
                scale_lo=max(.01,(lo_spd-allowance)/ratio)
                scale_hi=(hi_spd+allowance)/ratio
                cam_h=front_camera_height()
                fixed_height=cam_h-h
                min_height=max(h-25.,cam_h-fixed_height*scale_hi)
                max_height=min(h+25.,cam_h-fixed_height*scale_lo)
                box_error=4.+2.*surface/self.cal.K[1,1]/denominator
                if min_height<=h<=max_height:
                    lo=max(lo,surface*(cam_h-max_height)/fixed_height-box_error)
                    hi=min(hi,surface*(cam_h-min_height)/fixed_height+box_error)
                self.evidence['wheel_height_estimate_mm']=round(cam_h-fixed_height/ratio,1)
                self.evidence['compatible_height_mm']=[round(min_height,1),round(max_height,1)]
            if self.fit and self.fit.landmark and view.background and self.fit.landmark[0]==view.background[0]:
                _,world,bound=self.fit.landmark
                matrix=view.background[1]
                independent=matrix[:3,:3].T@(world-matrix[:3,3])
                independent_surface=independent[2]/(1.+view.half_size_factor) if radius is None else independent[2]-radius
                uv=self.cal.pixel(independent)
                b=np.array(view.fruit.box)
                if (uv is None or np.linalg.norm(uv[0]-(b[:2]+b[2:])*.5)>7.
                        or abs(independent_surface-surface)>error+bound
                        or front_geometry(independent,independent_surface)[0]!=mark):
                    self.fit=None
                    self.reason='independent_depth_conflict'
                    return None
                if bound<error:
                    point,surface,error,basis=independent,float(independent_surface),bound,'background_triangulation'
                    lo,hi=max(0.,surface-error),surface+error
            actual_mark,stroke,plane,why=front_geometry(point,surface)
            if actual_mark!=mark:
                self.reason='height_outside_marks'
                return None
            fruit=replace(fruit,point=tuple(map(float,point)),surface=surface,mark=mark,
                          stroke=stroke,plane=plane,reason=why,pitch_rad=front_pitch())
        rate=None
        station_confirmed=False
        if self.fit and self.fit.mark==fruit.mark:
            predicted=self._predict(view)
            if predicted and np.linalg.norm(predicted[0]-fruit.point)<=12.:
                angle=self.fit.view.yaw-view.yaw
                xyz=yaw_rotation(angle)@self.fit.rate[:3]
                rate=tuple(map(float,xyz))+(float(xyz[2]+self.fit.rate[3]-self.fit.rate[2]),)
                station_confirmed=view.phase=='station'
        if view.phase=='station' and not measured and not station_confirmed:
            self.reason='station_without_verified_track'
            return None
        self.reason=source
        return DepthEstimate(fruit,source,self.track_id,rate,self.fit.span if rate else 0.,
                             station_confirmed,self.real.at if self.real else None,
                             self.real.fruit.surface if self.real else None,lo,hi,basis)


def _overlap_margins(a,b):
    return (a[2]-b[0],b[2]-a[0],a[3]-b[1],b[3]-a[1])


def _paths_overlap(a0,a1,b0,b1):
    """Find simultaneous rectangle overlap between exposures by linear interpolation."""
    start,end=0.,1.
    for x,y in zip(_overlap_margins(a0,b0),_overlap_margins(a1,b1)):
        if x<=0. and y<=0.:
            return False
        if x<=0.:
            start=max(start,-x/(y-x))
        elif y<=0.:
            end=min(end,x/(x-y))
    return start<end


class DepthlessTracks:
    """Associate each unambiguous detection with its own per-fruit geometry and station history."""
    def __init__(self,calibration):
        self.cal=calibration
        self.tracks={}
        self.next_id=1
        self.last_frame=-math.inf
        self.empty_streak=0

    def update_many(self,captured_at,frame_motion,sightings,*,background=None):
        fruits=list(sightings)
        if not math.isfinite(captured_at) or captured_at<=self.last_frame:
            return [(None,None,'old_frame',{}) for f in fruits]
        self.last_frame=captured_at
        if not frame_motion or not frame_motion.get('pose_valid') or frame_motion.get('phase') not in ('scout','approach','station'):
            self.tracks.clear()
            self.empty_streak=0
            return [(None,None,'no_box_or_pose',{}) for f in fruits]
        if not fruits:
            if frame_motion.get('phase') in ('approach','station') and self.tracks and self.empty_streak<1:
                self.empty_streak+=1
                return []
            self.tracks.clear()
            self.empty_streak=0
            return []
        self.empty_streak=0

        # The view uses only factory intrinsics. The same view feeds every old
        # track's own odometry / yaw / predicted grasp-centre consistency test.
        builder=next(iter(self.tracks.values()),None) or DepthlessScout(self.cal)
        views=[builder._view(captured_at,frame_motion,f,background) for f in fruits]
        options=[{k for k,track in self.tracks.items() if v is not None and track._same(v)} for v in views]
        blocked={i for i,f in enumerate(fruits) if f.reason=='overlapping_targets'}
        for i,a in enumerate(fruits):
            for j in range(i):
                if min(_overlap_margins(a.box,fruits[j].box))>0:
                    blocked.update((i,j))

        # Refuse every non-unique assignment, including a merged observation
        # that would otherwise give one previous fruit's motion lock to another.
        uses={}
        for choices in options:
            for k in choices:
                uses[k]=uses.get(k,0)+1
        for i,choices in enumerate(options):
            if len(choices)>1 or any(uses[k]>1 for k in choices):
                blocked.add(i)
        pairs=[(i,self.tracks[next(iter(c))].views[-1].fruit.box)
               for i,c in enumerate(options) if i not in blocked and len(c)==1]
        for n,(i,a) in enumerate(pairs):
            for j,b in pairs[:n]:
                if _paths_overlap(a,fruits[i].box,b,fruits[j].box):
                    blocked.update((i,j))

        current={}
        results=[]
        for i,f in enumerate(fruits):
            if i in blocked:
                results.append((None,None,'ambiguous_identity',{'candidate_ids':sorted(options[i])}))
                continue
            if views[i] is None:
                results.append((None,None,'unusable_box',{}))
                continue
            gid=next(iter(options[i]),None)
            track=self.tracks[gid] if gid is not None else DepthlessScout(self.cal)
            local_id=track.track_id
            est=track.update(captured_at,frame_motion,[f],background=background)
            if track.track_id is None:
                results.append((None,None,track.reason,dict(track.evidence)))
                continue
            if local_id!=track.track_id:
                gid=self.next_id
                self.next_id+=1
            current[gid]=track
            if est is not None:
                est=replace(est,track_id=gid)
            results.append((est,gid,track.reason,{**track.evidence,'track_id':gid}))
        self.tracks=current
        return results
