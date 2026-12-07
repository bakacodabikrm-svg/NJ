"""Fixed cameras; registered BGR + optical Z in mm. Body X forward, Y left, Z up.

All times are from the X5 monotonic clock. A Target.xyz_mm is the estimated
grasp centre, not the front-surface range. Calibration and jaw appearance must
be measured with the actual robot. No motor or pin operations occur here.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
import struct

import cv2
import numpy as np


# DETACHED requires this much measured descent from the grip pose.
DETACH_MIN_DROP_MM = 10.


@dataclass
class Frame:
    bgr: np.ndarray
    depth_mm: np.ndarray
    captured_s: float
    mango_boxes: tuple | None = None
    rgb_captured_s: float | None = None

    def usable(self, now):
        return (self.bgr.dtype == np.uint8 and self.bgr.ndim == 3
                and self.bgr.shape[2] == 3 and self.bgr.shape[:2] == self.depth_mm.shape
                and 0 <= now - self.captured_s <= 0.16)


@dataclass
class Calibration:
    K: np.ndarray
    body_from_camera: np.ndarray
    distortion: np.ndarray = field(default_factory=lambda: np.zeros(5))
    image_size: tuple = ()  # width,height for factory-calibrated streaming

    def __post_init__(self):
        self.K = np.asarray(self.K, dtype=np.float64)
        self.body_from_camera = np.asarray(self.body_from_camera, dtype=np.float64)
        self.distortion = np.asarray(self.distortion, dtype=np.float64).reshape(-1)
        t = self.body_from_camera
        if (self.K.shape != (3, 3) or t.shape != (4, 4)
                or not np.isfinite(self.K).all() or min(self.K[0, 0], self.K[1, 1]) <= 0
                or self.distortion.size not in (4, 5, 8, 12, 14)
                or not np.isfinite(self.distortion).all() or not np.isfinite(t).all()
                or not np.allclose(t[3], [0, 0, 0, 1])
                or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-4)
                or abs(np.linalg.det(t[:3, :3]) - 1) > 1e-4):
            raise ValueError("Invalid camera calibration; translation must be in millimetres")

    def point(self, uv, z):
        ray = cv2.undistortPoints(np.float64(uv).reshape(1, 1, 2), self.K, self.distortion)
        camera = np.r_[ray.ravel(), 1.0] * z
        return self.body_from_camera[:3, :3] @ camera + self.body_from_camera[:3, 3]

    def pixel(self, xyz):
        camera = self.body_from_camera[:3, :3].T @ (np.array(xyz) - self.body_from_camera[:3, 3])
        if camera[2] <= 0:
            return None
        uv, _ = cv2.projectPoints(camera.reshape(1, 3), np.zeros(3), np.zeros(3),
                                  self.K, self.distortion)
        return uv.ravel(), camera[2]

    def image_rays(self, shape):
        if getattr(self,'_ray_shape',None) != shape:
            vv,uu = np.indices(shape, dtype=np.float32)
            xy = cv2.undistortPoints(np.stack((uu,vv),axis=-1).reshape(-1,1,2),
                                     self.K,self.distortion).reshape(*shape,2)
            optical = np.dstack((xy,np.ones(shape,np.float32)))
            self._rays = optical @ self.body_from_camera[:3,:3].astype(np.float32).T
            self._ray_shape = shape
        return self._rays


@dataclass(frozen=True)
class Tuning:
    green_low: tuple = (34, 52, 38)     # OpenCV hue 0..179; calibrate under field lighting
    green_high: tuple = (93, 255, 255)
    short_mm: tuple = (14, 92)
    long_mm: tuple = (18, 125)
    center_radius_fraction: float = 0.42  # front-to-centre / short silhouette diameter
    tool_half_width_mm: float = 23      # body X half-span of open fingers
    tool_half_height_mm: float = 12     # body Z half-span during horizontal entry
    inspect_approach_mm: float = 80     # final approach visible from fixed camera
    tool_half_depth_mm: float = 14      # open jaw extent along the extension axis
    finger_half_mm: float = 3           # measured swept-radius of one distal finger
    pull_mm: float = 18                 # MUST match F407's configured pull stroke
    body_clear_y_mm: float = 0          # absolute Y boundary of measured obstacle-free interior
    yellow_low: tuple = (12, 42, 48)    # cream-yellow sample under field lighting
    yellow_high: tuple = (33, 255, 255)
    scout_speed_bound_mm_s: float = 450.  # upper bound of forward/reverse scouting speed
    scout_gap_s: float = .32
    close_range: bool = False
    close_range_max_depth_mm: float = 350.  # optical surface depth in the approach view
    fruit_mark_z_mm: tuple = ()  # body Z of the open jaw centre at CW 1000°, 11000°
    capture_center_tolerance_mm: tuple = ()  # demonstrated allowable centre offset X/Y/Z
    continuous_height: bool = False

    def __post_init__(self):
        if self.continuous_height:
            tol = self.capture_center_tolerance_mm
            if self.fruit_mark_z_mm or len(tol)!=3 or not np.isfinite(tol).all() or min(tol)<=0:
                raise ValueError('Continuous height requires measured XYZ capture tolerances')
            return
        if len(self.fruit_mark_z_mm)==0 and len(self.capture_center_tolerance_mm)==0:
            return
        marks, tol = self.fruit_mark_z_mm, self.capture_center_tolerance_mm
        if (len(marks)!=2 or len(tol)!=3 or not np.isfinite([*marks,*tol]).all()
                or min(tol)<=0 or marks[0]-marks[1]<=2*tol[2]):
            raise ValueError('Expected two distinct taught heights and measured XYZ capture tolerances')

    def fruit_mark(self, z):
        for i, height in enumerate(self.fruit_mark_z_mm, 1):
            if abs(z-height) <= self.capture_center_tolerance_mm[2]:
                return i
        return None


@dataclass
class Target:
    xyz_mm: np.ndarray
    uv: tuple
    bbox: tuple                         # x, y, w, h
    confidence: float                  # image-quality score, not a probability
    clear: bool
    surface_z_mm: float
    short_mm: float
    contour: np.ndarray = field(repr=False)
    detector_score: float | None = None
    fruit_mark: int | None = None
    grasp_z_mm: float | None = None


def _clear(frame, cal, target, cfg, yellow):
    """Probe free-space on the final tool approach; require seen background.

    Probe the centre and corners of the measured tool cross-section from the
    inboard side; points inside the selected silhouette may legitimately hit
    fruit only near its grasp pose. Unknown depth/occlusion fails closed.
    This is a sampled, visible-volume test; hidden geometry is not observable.
    """
    xyz = np.array(target.xyz_mm)
    if abs(xyz[1]) < 1:
        return False
    inward = -math.copysign(1, xyz[1])
    # A second fruit may be beside the target between sparse section probes.
    # Unproject yellow surface points and veto the open jaw sweep (+padding).
    vy, ux = np.nonzero(yellow)
    if len(vy):
        vv, uu = vy[::3], ux[::3]
        depths = frame.depth_mm[vv,uu]
        valid = np.isfinite(depths) & (depths > 0)
        if valid.any():
            rays = cv2.undistortPoints(np.column_stack((uu[valid],vv[valid])).astype(float)
                                       .reshape(-1,1,2),cal.K,cal.distortion).reshape(-1,2)
            p = np.column_stack((rays, np.ones(len(rays)))) * depths[valid,None]
            body = p @ cal.body_from_camera[:3,:3].T + cal.body_from_camera[:3,3] - xyz
            if np.count_nonzero((np.abs(body[:,0]) < cfg.tool_half_width_mm+5) &
                    (np.abs(body[:,2]) < cfg.tool_half_height_mm+5) &
                    (body[:,1]*inward >= -target.short_mm*.6) &
                    (body[:,1]*inward <= cfg.inspect_approach_mm)) >= 3:
                return False
    # Project seven cross-sections together. Only their 63 small depth patches
    # are needed, including lens distortion and the same rounded pixel centres.
    offset, dx, dz = np.meshgrid(np.linspace(cfg.inspect_approach_mm, 0, 7),
                                 [-cfg.tool_half_width_mm, 0., cfg.tool_half_width_mm],
                                 [-cfg.tool_half_height_mm, 0., cfg.tool_half_height_mm],
                                 indexing='ij')
    offset = offset.ravel()
    probes = xyz + np.column_stack((dx.ravel(), inward * offset, dz.ravel()))
    mount = cal.body_from_camera
    camera = (probes - mount[:3, 3]) @ mount[:3, :3]
    expected = camera[:, 2]
    if np.any(expected <= 0):
        return False
    uv, _ = cv2.projectPoints(camera, np.zeros(3), np.zeros(3), cal.K, cal.distortion)
    u, v = np.rint(uv.reshape(-1, 2)).astype(int).T
    h, w = frame.depth_mm.shape
    if np.any((u < 1) | (u >= w-1) | (v < 1) | (v >= h-1)):
        return False
    step = np.arange(-1, 2)
    patches = frame.depth_mm[v[:, None, None] + step[None, :, None],
                             u[:, None, None] + step[None, None, :]].reshape(-1, 9)
    valid = (patches > 0) & np.isfinite(patches)
    counts = valid.sum(axis=1)
    if np.any(counts < 3):
        return False
    # Exact linear 25th percentile of the valid samples from each 3x3 patch.
    ordered = np.sort(np.where(valid, patches, np.inf), axis=1)
    rank = (counts - 1) * .25
    lo, hi = np.floor(rank).astype(int), np.ceil(rank).astype(int)
    rows = np.arange(len(rank))
    seen = ordered[rows, lo] + (rank - lo) * (ordered[rows, hi] - ordered[rows, lo])
    blocked = seen < expected - 5
    allow_fruit = ((np.abs(seen - target.surface_z_mm) <= target.short_mm * .35) &
                   (offset <= target.short_mm * .75))
    if np.any(blocked & ~allow_fruit):
        return False
    return all(cv2.pointPolygonTest(target.contour, (float(x), float(y)), False) >= 0
               for x, y in zip(u[blocked], v[blocked]))


def _fruit_in_concave_region(contour, mask, depth, focal_px, min_fruit_width_mm):
    """Recover one compact fruit touching a thinner, distinctly farther green branch.

    Keep the full depth map for all clearance tests. Where the two surfaces
    cannot be distinguished, the concave shape has no reliable grasp centre.
    """
    x, y, w, h = cv2.boundingRect(contour)
    origin = np.array([x, y], dtype=np.int32)
    support = np.zeros((h, w), np.uint8)
    cv2.drawContours(support, [contour-origin], -1, 255, -1)
    green = (support & mask[y:y+h, x:x+w]) != 0
    local_z = depth[y:y+h, x:x+w]
    valid = green & np.isfinite(local_z) & (local_z > 0)
    values = local_z[valid]
    if values.size < max(36, .80*np.count_nonzero(green)):
        return None
    # Limit sorting cost even for a large connected tree silhouette. Ignore
    # incidental edge pixels when finding the gap between the two surfaces.
    ordered = np.sort(values[::max(1, math.ceil(values.size/4096))])
    trim = max(4, math.ceil(.05*ordered.size))
    central = ordered[trim:-trim].astype(np.float32)
    gaps = np.diff(central)
    splits = np.flatnonzero(gaps >= np.maximum(18., .025*central[:-1]))
    if not splits.size:
        # A differently coloured fingertip can cut a notch into one green
        # fruit. Its missing silhouette is filled by a measured near object.
        # A branch sticking out into distant/unknown background has no such
        # evidence. Retaining the observed contour keeps the notch excluded.
        hull = np.zeros_like(support)
        cv2.drawContours(hull, [cv2.convexHull(contour-origin)], -1, 255, -1)
        notch = (hull != 0) & (support == 0) & (mask[y:y+h,x:x+w] == 0)
        z = float(np.median(central))
        width_mm = min(cv2.minAreaRect(contour)[1])*z/focal_px
        if (central[-1]-central[0] <= max(18., .7*width_mm)
                and np.count_nonzero(notch) >= 8
                and np.mean((local_z[notch] > 0) & (local_z[notch] <= z+5.)) >= .7):
            return contour
        return None
    if splits.size > 1:
        return None
    i = splits[0]
    split_z = (central[i] + central[i+1])*.5
    near = (valid & (local_z < split_z)).astype(np.uint8)
    far = (valid & (local_z >= split_z)).astype(np.uint8)
    if np.count_nonzero(cv2.dilate(near, np.ones((3, 3), np.uint8)) & far) < 3:
        return None
    regions = []
    for layer in (near, far):
        blobs, _ = cv2.findContours(layer, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        substantial = [b for b in blobs if cv2.contourArea(b) >= 8.]
        if len(substantial) != 1:
            return None
        regions.append(substantial[0])
    fruit, branch = regions
    fruit_width = min(cv2.minAreaRect(fruit)[1])
    branch_width, branch_length = sorted(cv2.minAreaRect(branch)[1])
    # A short segment can still be a hanging pin if it is physically too
    # narrow to qualify as a second fruit at the measured rear surface.
    rear_width_mm = branch_width*float(ordered[-trim])/focal_px
    if (branch_width <= 0 or branch_width > .48*fruit_width
            or branch_length < 2.*branch_width
            or (branch_length <= 2.7*branch_width and rear_width_mm >= min_fruit_width_mm)
            or cv2.contourArea(fruit) < .90*cv2.contourArea(cv2.convexHull(fruit))):
        return None
    return fruit + origin


def find_targets(frame, cal, now_s, cfg=Tuning(), *, check_clearance=True):
    """Detect fruit in registered RGB-D; close_range separates narrow green stems."""
    if not frame.usable(now_s):
        return []
    if frame.mango_boxes is not None and not frame.mango_boxes:
        return []
    hsv = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, tuple(cfg.green_low), tuple(cfg.green_high))
    yellow = cv2.inRange(hsv, tuple(cfg.yellow_low), tuple(cfg.yellow_high)) if check_clearance else None
    kernel_width, edge_margin = 5, 1
    top, bottom = 0, mask.shape[0]
    if cfg.close_range:
        # Recover shaded sides of a green fruit. Its core must still contain a
        # substantial area meeting the configured, fully lit colour range.
        lit_green = mask
        hue, saturation, value = cfg.green_low
        mask = cv2.inRange(hsv, (hue, saturation, round(value * 2 / 3)), tuple(cfg.green_high))
        # Fill isolated colour dropouts before eroding the narrow stem.
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
        # A 13 px opening at fx=360 separates the test stand's stem from its fruit.
        edge_margin = max(1, round(6 * cal.K[0, 0] / 360))
        kernel_width = 2 * edge_margin + 1
        # The Gemini acquisition can add black bars above and below native RGB.
        image_rows = np.flatnonzero(frame.bgr.any(axis=(1, 2)))
        if not image_rows.size:
            return []
        top, bottom = int(image_rows[0]), int(image_rows[-1]) + 1
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (kernel_width, kernel_width)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    targets = []
    for contour in contours:
        area = cv2.contourArea(contour)
        x, y, w, h = cv2.boundingRect(contour)
        if area < 65 or min(w, h) < 6:
            continue
        if area < .93*cv2.contourArea(cv2.convexHull(contour)):
            focal_px = math.sqrt(cal.K[0,0]*cal.K[1,1])
            contour = _fruit_in_concave_region(contour, mask, frame.depth_mm, focal_px, cfg.short_mm[0])
            if contour is None:
                continue
            area = cv2.contourArea(contour)
            x, y, w, h = cv2.boundingRect(contour)
            if area < 65:
                continue
        if min(x, y-top, mask.shape[1]-x-w, bottom-y-h) < edge_margin:
            continue
        _, diam, _ = cv2.minAreaRect(contour)
        small, large = sorted(diam)
        fill = area / max(1, small * large)
        if small < 5 or large > 2.7 * small or not .53 <= fill <= .96:
            continue
        # Eroding the silhouette suppresses samples on the background edge.
        core = np.zeros((h, w), np.uint8)
        cv2.drawContours(core, [contour - np.array([x,y],dtype=np.int32)], -1, 255, -1)
        k = 2 * max(1, int(small*.11)) + 1
        core = cv2.erode(core, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)),
                         borderType=cv2.BORDER_CONSTANT, borderValue=0)
        inside = core != 0
        if cfg.close_range and np.count_nonzero(lit_green[y:y+h, x:x+w][inside]) < .3 * inside.sum():
            continue
        values = frame.depth_mm[y:y+h, x:x+w][inside]
        good = values[(values > 0) & np.isfinite(values)]
        if good.size < 18 or good.size < .38 * values.size:
            continue
        surface = float(np.median(good))
        if cfg.close_range and surface > cfg.close_range_max_depth_mm:
            continue
        # Reject a green optical silhouette whose registered depth is bimodal.
        metric = surface / math.sqrt(cal.K[0, 0] * cal.K[1, 1])
        d, length = small * metric, large * metric
        support = np.mean(np.abs(good - surface) <= max(5, .30*d))
        if support < .72 or not cfg.short_mm[0] <= d <= cfg.short_mm[1] or not cfg.long_mm[0] <= length <= cfg.long_mm[1]:
            continue
        m = cv2.moments(contour)
        uv = (m['m10']/m['m00'], m['m01']/m['m00'])
        target = Target(cal.point(uv, surface + d * cfg.center_radius_fraction),
                        uv, (x, y, w, h), float(support * min(1, good.size/max(1, .75*values.size))),
                        False, surface, d, contour)
        if check_clearance:
            target.clear = _clear(frame, cal, target, cfg, yellow)
        targets.append(target)
    if frame.mango_boxes is not None:
        matched = []
        for box in frame.mango_boxes:
            candidates = [t for t in targets if box.matches(t.bbox)]
            if len(candidates) == 1:
                t = candidates[0]
                if sum(other.matches(t.bbox) for other in frame.mango_boxes) == 1:
                    t.detector_score = box.score
                    matched.append(t)
        targets = matched
    return sorted(targets, key=lambda obj: -obj.confidence)


def _at(depth, uv, radius=2):
    u, v = np.rint(uv).astype(int)
    if not radius <= u < depth.shape[1]-radius or not radius <= v < depth.shape[0]-radius:
        return np.empty(0)
    patch = depth[v-radius:v+radius+1, u-radius:u+radius+1]
    return patch[np.isfinite(patch) & (patch > 0)]


def _box_visibility(cal, depth, fruit, support, box_min, box_max, fruit_back):
    """Ray-box slab intersection in optical Z units over the projected sweep.

    Depth before the far face can be a direct obstruction or a blind region.
    Both veto the move. The selected fruit/attachment exceptions apply only to
    the observed mask and bounded optical thickness of that specific fruit.
    """
    corners = [cal.pixel([x,y,z]) for x in (box_min[0],box_max[0])
               for y in (box_min[1],box_max[1]) for z in (box_min[2],box_max[2])]
    if any(p is None for p in corners):
        return False
    coords = np.array([p[0] for p in corners])
    h,w = depth.shape
    if (coords.min(axis=0)<[1,1]).any() or (coords.max(axis=0)>[w-2,h-2]).any():
        return False
    x0,y0 = (np.floor(coords.min(axis=0)).astype(int)-2).clip([0,0],[w,h])
    x1,y1 = (np.ceil(coords.max(axis=0)).astype(int)+3).clip([0,0],[w,h])
    roi = np.s_[y0:y1,x0:x1]
    rays = cal.image_rays(depth.shape)[roi]
    near,far = np.zeros(rays.shape[:2],np.float32),np.full(rays.shape[:2],np.inf,np.float32)
    origin = cal.body_from_camera[:3,3]
    for i in range(3):
        d = rays[:,:,i]
        parallel = np.abs(d)<1.e-8
        div = np.where(parallel,1.,d)
        t1,t2 = (box_min[i]-origin[i])/div,(box_max[i]-origin[i])/div
        near = np.maximum(near,np.where(parallel,-np.inf,np.minimum(t1,t2)))
        outside = origin[i]<box_min[i] or origin[i]>box_max[i]
        far = np.minimum(far,np.where(parallel, -np.inf if outside else np.inf,np.maximum(t1,t2)))
    inside = far >= near
    if not np.any(inside):
        return False
    z = depth[roi]
    allowed = (fruit[roi]|support[roi]) & (far <= fruit_back)
    return not np.any(inside & ((z<=0) | ((z<far-2) & ~allowed)))


def _pick_path_status(frame, cal, target, claw_xyz, cfg, *, open_pads=None, approach_z=None):
    """Classify the visible outbound, vertical pull and loaded return paths.

    The inset between the stowed claw and body_clear_y_mm must be surveyed
    as a permanently clear interior. All other swept volumes need live depth.
    """
    if (claw_xyz is None or not np.isfinite(claw_xyz).all()
            or min(cfg.pull_mm,cfg.tool_half_depth_mm,cfg.tool_half_width_mm,cfg.tool_half_height_mm)<=0
            or cfg.body_clear_y_mm<0):
        return 'UNKNOWN'
    x,y,z = target.xyz_mm
    cx,cy,cz = claw_xyz
    side = math.copysign(1.,y)
    if not (0 <= side*cy <= side*y and cfg.body_clear_y_mm < side*y):
        return 'UNKNOWN'
    tool = np.array([cfg.tool_half_width_mm,cfg.tool_half_depth_mm,cfg.tool_half_height_mm])
    # Silhouette distance in body coordinates plus the unseen radius along the
    # optical ray provides a conservative carried-fruit envelope.
    camz = cal.pixel(target.xyz_mm)[1]
    boundary = target.contour.reshape(-1,2)
    rays = cv2.undistortPoints(boundary.astype(float).reshape(-1,1,2),
                               cal.K,cal.distortion).reshape(-1,2)
    c3 = np.column_stack((rays,np.ones(len(rays))))
    body = c3 @ cal.body_from_camera[:3,:3].T
    front = body*target.surface_z_mm + cal.body_from_camera[:3,3]
    far_z = camz + target.short_mm*.52
    back = body*far_z + cal.body_from_camera[:3,3]
    solid = np.maximum(np.abs(front-target.xyz_mm).max(axis=0),
                       np.abs(back-target.xyz_mm).max(axis=0))
    loaded = np.maximum(tool,solid+2)
    # Fruit centre may be off the calibrated claw plane by its accepted grasp tolerance.
    loaded[0] = max(loaded[0],solid[0]+abs(x-cx)+2)
    if approach_z is not None:
        loaded[2] = max(loaded[2],solid[2]+abs(z-approach_z)+2)
        z = approach_z
    # Only fill isolated pinholes between mutually consistent measured neighbours.
    depth = frame.depth_mm.astype(np.float32,copy=True)
    valid = np.isfinite(depth)&(depth>0)
    depth[~valid] = 0
    K = np.ones((3,3),np.uint8)
    local_min = cv2.erode(np.where(valid,depth,np.float32(1e7)),K)
    local_max = cv2.dilate(depth,K)
    count = cv2.filter2D(valid.astype(np.uint8),cv2.CV_16U,K,
                         borderType=cv2.BORDER_CONSTANT)
    hole = ~valid & (count>=4) & (local_max-local_min<=6)
    depth[hole] = local_min[hole]
    fruit = np.zeros(depth.shape,np.uint8)
    cv2.drawContours(fruit,[target.contour],-1,1,-1)
    fruit = fruit.astype(bool) & (np.abs(depth-target.surface_z_mm)<=max(7.,target.short_mm*.4))
    support = np.zeros(depth.shape,np.uint8)
    ref = _reference(frame,cal,target)
    if ref is not None:
        _,neck = ref
        # Only the few millimetres at the observed tip may touch the target.
        rad = max(1,round(4.*cal.K[0,0]/camz))
        cv2.circle(support,tuple(np.rint(neck).astype(int)),rad,1,-1)
    support = support.astype(bool) & (np.abs(depth-target.surface_z_mm)<=max(10.,target.short_mm*.6))
    release_z = z-cfg.pull_mm

    def visible(a,b,extent,accepted=fruit,tip=support):
        low,high = np.minimum(a,b)-extent,np.maximum(a,b)+extent
        if side>0:
            low[1]=max(low[1],cfg.body_clear_y_mm)
        else:
            high[1]=min(high[1],-cfg.body_clear_y_mm)
        return _box_visibility(cal,depth,accepted,tip,low,high,far_z+5)

    if open_pads is not None:
        # The fruit stays on the tree. Only the three open fingers return.
        mask, tips, current_y = open_pads
        if not visible([cx,cy,cz],[cx,y,cz],tool,fruit|mask):
            return 'UNKNOWN'
        extent = np.full(3,cfg.finger_half_mm)
        shift = np.array([0.,cy-current_y,0.])
        no_tip = np.zeros_like(mask)
        return 'TARGET' if all(visible(p,p+shift,extent,mask,no_tip) for p in tips) else 'UNKNOWN'

    # Independent axes may arrive in either order. Check the full Y/Z rectangle.
    start_z = z if approach_z is None else cz
    if (not visible([cx,cy,start_z],[cx,y,z],tool)
            or not visible([cx,y,z],[cx,y,release_z],loaded)):
        return 'UNKNOWN'
    # Opposite corners bound EVERY Y/Z combination, including diagonal
    # retraction as Z brakes between the first possible detach and the endpoint.
    first_return_z = max(release_z,z-DETACH_MIN_DROP_MM)
    if visible([cx,y,first_return_z],[cx,cy,release_z],loaded):
        return 'TARGET'
    if visible([cx,y,release_z],[cx,cy,release_z],loaded):
        return 'TARGET_AT_BOTTOM'
    return 'UNKNOWN'


def pick_path_clear(frame, cal, target, claw_xyz, cfg, *, open_pads=None):
    """Whether at least one checked path is usable (including the bottom-only path)."""
    return _pick_path_status(frame,cal,target,claw_xyz,cfg,open_pads=open_pads) != 'UNKNOWN'


def grip_visible(frame, cal, target, claw_xyz_mm, finger_hsv):
    """Two coloured pad edges at opposing sides of the same fruit, in depth.

    finger_hsv=(low,high), measured on the actual fingers or two passive
    coloured marks. Caller must also have a completed close command. Returns
    False if either finger is hidden. This is visual evidence, not force data.
    """
    if finger_hsv is None or not np.isfinite(claw_xyz_mm).all() or np.linalg.norm(
            np.asarray(claw_xyz_mm)-target.xyz_mm) > max(12., target.short_mm*.4):
        return False
    x, y, w, h = target.bbox
    h_img, w_img = frame.depth_mm.shape
    # Boundary band can tolerate partial overlap with a visible green fruit.
    box = (max(0,x-w//2), max(0,y-h//2), min(w_img,x+w+w//2+1), min(h_img,y+h+h//2+1))
    l,t,r,b = box
    hsv = cv2.cvtColor(frame.bgr[t:b,l:r], cv2.COLOR_BGR2HSV)
    pad = cv2.inRange(hsv, tuple(finger_hsv[0]), tuple(finger_hsv[1]))
    depth = frame.depth_mm[t:b,l:r]
    pad[np.abs(depth.astype(float)-target.surface_z_mm) > max(13., target.short_mm*.8)] = 0
    n, _, stats, centres = cv2.connectedComponentsWithStats(pad)
    vectors = []
    for i in range(1,n):
        if not 4 <= stats[i,cv2.CC_STAT_AREA] <= .65*w*h:
            continue
        p = centres[i] + [l,t]
        v = (p-np.array(target.uv)) / np.array([w*.5,h*.5])
        if .60 <= np.linalg.norm(v) <= 1.48:
            vectors.append(v / np.linalg.norm(v))
    return any(a @ b < -.42 for i, a in enumerate(vectors) for b in vectors[i+1:])


def _reference(frame, cal, target):
    # Locate the narrow visible support at the highest edge along body +Z.
    c = np.array(target.uv)
    projected = cal.pixel(target.xyz_mm + [0., 0., 15.])
    if projected is None:
        return None
    axis = projected[0] - c
    norm = np.linalg.norm(axis)
    if norm < 2:
        return None
    axis /= norm
    transverse = np.array([-axis[1],axis[0]])
    radius = np.max((target.contour.reshape(-1,2) - c) @ axis)
    neck = c + axis * radius
    depth = frame.depth_mm
    # Require a fixed, separately observable thin feature above the fruit,
    # surrounded by farther background. A blank wall is not an anchor.
    for slide in (0, -.13, .13, -.25, .25):
        seed = neck + transverse * slide * min(target.bbox[2:])
        stations = [seed + axis*d for d in (3,7)]
        refs = []
        for uv in stations:
            z = _at(depth, uv, 1)
            near = z[np.abs(z-target.surface_z_mm) < max(18.,target.short_mm*.8)]
            if near.size < 4:
                break
            ref = float(np.median(near))
            for sign in (-1, 1):
                flank = _at(depth, uv + sign*transverse*max(4., min(target.bbox[2:])*.32), 1)
                if flank.size < 3 or np.median(flank) <= ref+15:
                    break
            else:
                refs.append((uv,ref))
        if len(refs) == 2:
            return refs, seed
    return None


class DetachCheck:
    """One stationary-base job. Missing plant, gap, or jaws yields UNKNOWN."""
    @classmethod
    def start(cls, frame, cal, target, claw_xyz_mm, now_s, finger_hsv=None, cfg=Tuning()):
        obj = cls()
        obj.cal, obj.initial, obj.cfg = cal, target, cfg
        obj.origin = np.array(claw_xyz_mm, dtype=float)
        obj.pads = finger_hsv
        obj.ref = _reference(frame, cal, target) if frame.usable(now_s) else None
        obj.last_time, obj.first_good, obj.grip_offset = frame.captured_s, None, None
        obj.attach_since = obj.release_since = None
        return obj

    def update(self, frame, claw_xyz_mm, now_s):
        if not frame.usable(now_s) or self.ref is None or frame.captured_s <= self.last_time:
            return 'UNKNOWN'
        if frame.captured_s-self.last_time > .18:
            self.first_good = self.grip_offset = self.attach_since = None
        self.last_time = frame.captured_s
        delta = np.asarray(claw_xyz_mm) - self.origin
        refs, neck = self.ref
        targets = find_targets(frame,self.cal,now_s,self.cfg,check_clearance=False)
        status, candidate = self._evidence(frame, targets, delta, claw_xyz_mm, refs, neck)
        if status == 'ATTACHED':
            if self.attach_since is None:
                self.attach_since = frame.captured_s
            status = 'ATTACHED' if frame.captured_s-self.attach_since>=.06 else 'UNKNOWN'
        else:
            self.attach_since = None
        if status != 'CANDIDATE':
            self.first_good = self.grip_offset = None
            return status
        # The captured fruit should remain fixed in the moving claw frame.
        # Anchor the offset to the start of the window so gradual slip accumulates.
        offset = candidate.xyz_mm - claw_xyz_mm
        if self.grip_offset is None or np.linalg.norm(offset-self.grip_offset) > 5:
            self.first_good = frame.captured_s
            self.grip_offset = offset
        return 'DETACHED' if frame.captured_s-self.first_good >= .10 else 'UNKNOWN'

    def _evidence(self, frame, targets, delta, claw_xyz, refs, neck):
        for uv,z in refs:
            patch = _at(frame.depth_mm, uv, 1)
            if np.count_nonzero(np.abs(patch-z) <= 7) < 4:
                return 'UNKNOWN',None
        if not np.isfinite(delta).all() or delta[2] > -DETACH_MIN_DROP_MM or np.linalg.norm(delta[:2]) > 7:
            return 'UNKNOWN',None
        expected = self.initial.xyz_mm + delta
        near = [o for o in targets if np.linalg.norm(o.xyz_mm-expected) <= 8
                and .70 <= o.short_mm/self.initial.short_mm <= 1.30]
        at_origin = [o for o in targets if np.linalg.norm(o.xyz_mm-self.initial.xyz_mm) < 6]
        if len(at_origin)==1 and self._connected(frame,at_origin[0]):
            return 'ATTACHED',None
        if len(near) != 1 or not grip_visible(frame,self.cal,near[0],claw_xyz,self.pads):
            return 'UNKNOWN',None
        # Newly open space between the old neck and the new fruit. A zero depth
        # pixel or an occluding finger cannot establish that the surfaces split.
        displacement = np.array(near[0].uv) - self.initial.uv
        if np.linalg.norm(displacement) < 6:
            return 'UNKNOWN',None
        for frac in (.35, .65):
            patch = _at(frame.depth_mm,neck+frac*displacement,1)
            if patch.size < 5 or np.percentile(patch,20) < max(refs[0][1],self.initial.surface_z_mm)+15:
                return 'UNKNOWN',None
        return 'CANDIDATE',near[0]

    def _connected(self,frame,fruit):
        # Actual continuous foreground from fruit surface to original support.
        # If a finger covers this join, its colour is excluded from the proof.
        if self.ref is None or self.pads is None:
            return False
        refs,neck = self.ref
        finger = cv2.inRange(cv2.cvtColor(frame.bgr,cv2.COLOR_BGR2HSV),
                             tuple(self.pads[0]),tuple(self.pads[1]))
        h,w=frame.depth_mm.shape
        for p in np.linspace(neck+.1*(np.array(fruit.uv)-neck),refs[-1][0],11):
            u,v=np.rint(p).astype(int)
            if not 1<=u<w-1 or not 1<=v<h-1:
                return False
            sl=np.s_[v-1:v+2,u-1:u+2]
            good = np.abs(frame.depth_mm[sl].astype(float)-refs[0][1])<=8
            if np.count_nonzero(good & (finger[sl]==0))<4:
                return False
        return True

    def release(self,frame,claw_xyz,stow_y,now_s):
        """Open feedback is required by MCU; here verify fruit, all 3 gaps & exit."""
        if (not frame.usable(now_s) or frame.captured_s<=self.last_time
                or self.ref is None or stow_y is None or self.pads is None):
            return 'UNKNOWN'
        if frame.captured_s-self.last_time>.18:
            self.release_since=None
        self.last_time=frame.captured_s
        fruits=[o for o in find_targets(frame,self.cal,now_s,self.cfg,check_clearance=False)
                if np.linalg.norm(o.xyz_mm-self.initial.xyz_mm)<6]
        valid=False
        if len(fruits)==1 and self._connected(frame,fruits[0]) and np.linalg.norm(
                np.asarray(claw_xyz)-self.origin)<8:
            target=fruits[0]
            hsv=cv2.cvtColor(frame.bgr,cv2.COLOR_BGR2HSV)
            pixels=cv2.inRange(hsv,tuple(self.pads[0]),tuple(self.pads[1]))
            pixels[np.abs(frame.depth_mm.astype(float)-target.surface_z_mm)>max(18.,target.short_mm)] = 0
            n,labels,stats,centres=cv2.connectedComponentsWithStats(pixels)
            tips, directions = [], []
            used=np.zeros_like(pixels,dtype=bool)
            for i in range(1,n):
                cx,cy=centres[i]
                if stats[i,cv2.CC_STAT_AREA]<4 or np.linalg.norm(
                        (centres[i]-target.uv)/np.array(target.bbox[2:]))>1.6:
                    continue
                selected=labels==i
                vv,uu=np.where(selected)
                # Pixels at the nearest edge of the pad must still clear fruit.
                distances=[cv2.pointPolygonTest(target.contour,(float(x),float(y)),True)
                           for x,y in zip(uu,vv)]
                if max(distances)>-max(2.,self.cal.K[0,0]*self.cfg.finger_half_mm/target.surface_z_mm):
                    continue
                radial=centres[i]-target.uv
                directions.append(radial/np.linalg.norm(radial))
                tips.append(self.cal.point((cx,cy),float(np.median(frame.depth_mm[selected]))))
                used|=selected
            stow=[claw_xyz[0],stow_y,claw_xyz[2]]
            if len(tips)==3 and min(a@b for i,a in enumerate(directions) for b in directions[i+1:])<-.65:
                a,b=np.array(directions[1:])-directions[0]
                spread=abs(a[0]*b[1]-a[1]*b[0])
                valid=spread>.60 and pick_path_clear(frame,self.cal,target,stow,self.cfg,
                                                     open_pads=(used,tips,claw_xyz[1]))
        if not valid:
            self.release_since=None
            return 'UNKNOWN'
        if self.release_since is None:
            self.release_since=frame.captured_s
        return 'RELEASED' if frame.captured_s-self.release_since>=.06 else 'UNKNOWN'


class JobVision:
    """One camera/arm. Call for each new pair; all poses in current body frame.

    rank translates fresh scout candidates into a cost (e.g. time to the arm
    plane in the current travel direction), or infinity for a rejected one.
    RECHECK uses the F407's odometry-compensated prediction. GRIP/DETACH require
    the gripper centre reconstructed from measured axis positions after stop.
    """
    def __init__(self, cal, finger_hsv=None, cfg=Tuning(), detector=None):
        self.cal, self.pads, self.cfg = cal, finger_hsv, cfg
        self.detector = detector
        self.job = self.check = self.last = self.track = None
        self.streak, self.track_width, self.direction = 0, None, None
        self.op = None
        self.stow_y = None
        self.approach_mark = None

    def inspect(self,op,job,prior_xyz_mm,frame,now_s,claw_xyz_mm=None,rank=None):
        if frame is None or not frame.usable(now_s):
            return 'UNKNOWN', None
        if self.job != job:
            self.job, self.check, self.track, self.op, self.stow_y = job, None, None, None, None
            self.approach_mark = None
        if self.last is not None and frame.captured_s <= self.last:
            return 'UNKNOWN', None
        if self.detector is not None:
            frame = replace(frame, mango_boxes=tuple(self.detector.detect(frame.bgr)))
        dt = 0 if self.last is None else frame.captured_s-self.last
        gap = self.cfg.scout_gap_s if op=='SCOUT' else .18
        if op != self.op or self.last is None or dt > gap:
            self.streak, self.track = 0, None
        self.op, self.last = op, frame.captured_s
        if op == 'DETACH':
            if self.check is None or claw_xyz_mm is None:
                return 'UNKNOWN',None
            return self.check.update(frame,claw_xyz_mm,now_s), None
        if op == 'RELEASE':
            if self.check is None or claw_xyz_mm is None:
                return 'UNKNOWN',None
            return self.check.release(frame,claw_xyz_mm,self.stow_y,now_s),None
        if op not in ('SCOUT','RECHECK','APPROACH','AT_FRUIT','GRIP'):
            raise ValueError('Unknown observation phase')
        travelling = op in ('SCOUT','RECHECK','APPROACH')
        candidates = find_targets(frame,self.cal,now_s,self.cfg,check_clearance=travelling)
        if travelling:
            candidates = [o for o in candidates if o.clear]
        if op=='SCOUT' and self.cfg.fruit_mark_z_mm:
            candidates = [o for o in candidates if self.cfg.fruit_mark(o.xyz_mm[2]) is not None]
        if op == 'SCOUT':
            if rank is not None:
                candidates = sorted((o for o in candidates if math.isfinite(rank(o))), key=rank)
            else:
                candidates.sort(key=lambda o: abs(o.xyz_mm[0]))
            direction = prior_xyz_mm[0] if prior_xyz_mm is not None else 0
            if direction != self.direction:
                self.streak, self.track = 0, None
            self.direction = direction
            if self.track is not None:
                matches = []
                for candidate in candidates:
                    dx,dy,dz = candidate.xyz_mm-self.track
                    advance = -direction*dx if direction in (-1,1) else abs(dx)
                    if (-8 <= advance <= self.cfg.scout_speed_bound_mm_s*dt+8
                            and abs(dy)<=12 and abs(dz)<=12
                            and .75 <= candidate.short_mm/self.track_width <= 1.33):
                        matches.append(candidate)
                if len(matches)==1:
                    candidates = matches
                else:
                    self.streak, self.track = 0, None
                    if len(matches)>1:
                        return 'UNKNOWN',None
        else:
            if prior_xyz_mm is None:
                return 'UNKNOWN',None
            candidates = sorted((o for o in candidates
                                 if np.linalg.norm(o.xyz_mm-prior_xyz_mm) < 32),
                                key=lambda o: np.linalg.norm(o.xyz_mm-prior_xyz_mm))
            if len(candidates)>1 and (np.linalg.norm(candidates[1].xyz_mm-prior_xyz_mm)
                                      - np.linalg.norm(candidates[0].xyz_mm-prior_xyz_mm) < 10):
                candidates = []
        if not candidates:
            self.streak, self.track = 0, None
            return 'UNKNOWN',None
        obj = candidates[0]
        if op in ('APPROACH','AT_FRUIT'):
            mark = 0 if self.cfg.continuous_height else self.cfg.fruit_mark(obj.xyz_mm[2])
            if (mark is None or claw_xyz_mm is None or not np.isfinite(claw_xyz_mm).all()
                    or (op=='AT_FRUIT' and (mark!=self.approach_mark or
                        np.any(np.abs(np.asarray(claw_xyz_mm)-obj.xyz_mm) > self.cfg.capture_center_tolerance_mm)))):
                self.streak, self.track = 0,None
                return 'UNKNOWN',None
            obj.fruit_mark = mark
            obj.grasp_z_mm = obj.xyz_mm[2] if mark==0 else self.cfg.fruit_mark_z_mm[mark-1]
            if mark!=0 and self.track is not None and self.cfg.fruit_mark(self.track[2]) != mark:
                self.streak = 0
        if op == 'GRIP' and (claw_xyz_mm is None or not grip_visible(
                frame,self.cal,obj,claw_xyz_mm,self.pads)):
            self.streak, self.track = 0,None
            return 'UNKNOWN',None
        if self.track is None or (op!='SCOUT' and np.linalg.norm(obj.xyz_mm-self.track)>8):
            self.streak = 0
        self.streak += 1
        self.track = obj.xyz_mm.copy()
        self.track_width = obj.short_mm
        if self.streak < 2:
            return 'UNKNOWN',None
        if op == 'AT_FRUIT':
            return 'IN_JAW',obj
        if op in ('RECHECK','APPROACH'):
            status = _pick_path_status(frame,self.cal,obj,claw_xyz_mm,self.cfg,approach_z=obj.grasp_z_mm)
            if status == 'UNKNOWN':
                return status,None
            self.stow_y = claw_xyz_mm[1]
            self.approach_mark = obj.fruit_mark
            return status,obj
        if op == 'GRIP':
            check = DetachCheck.start(frame,self.cal,obj,claw_xyz_mm,now_s,self.pads,self.cfg)
            if check.ref is None:
                return 'UNKNOWN',None
            self.check = check
            return 'GRIPPED',obj
        return 'TARGET',obj


def read_factory(serial, factory_dir):
    if not isinstance(serial,str) or not serial or '/' in serial or '\\' in serial:
        raise ValueError('Invalid camera serial')
    factory = json.loads((Path(factory_dir)/('calibration_'+serial+'.json')).read_text())
    k=factory['rgb_intrinsic']
    if (factory['serial']!=serial or factory.get('is_mirrored',False)
            or any(type(k[v]) is not int or k[v]<=0 for v in ('width','height'))):
        raise ValueError('Camera identity or effective image mode mismatch')
    return factory


def load_shared_calibration(serial, factory_dir, mounts_json):
    """mounts_json: {<serial>: {"body_from_camera": 4x4}}; mm, rigid, measured."""
    factory = read_factory(serial, factory_dir)
    mount = json.loads(Path(mounts_json).read_text())[serial]
    k = factory['rgb_intrinsic']
    return Calibration([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1]],
                       mount['body_from_camera'],factory['rgb_distortion'],(k['width'],k['height']))


def stream_identity(path,index,serial,size):
    """The capture process publishes its current RGB/depth device identities.

    Existing rgbd_status.json uses per-type array order; another producer can
    label streams explicitly with stream_index (and use arbitrary indices).
    """
    import time
    manifest=json.loads(Path(path).read_text())
    if not -1.<=time.time()-manifest['timestamp']<=8.:
        return False
    for kind in ('rgb','depth'):
        rows=[s for s in manifest['streams'] if s['type']==kind]
        indexed=[(s.get('stream_index',i),s) for i,s in enumerate(rows)]
        matches=[s for i,s in indexed if i==index]
        if len(matches)!=1 or sum(s['serial']==serial for _,s in indexed)!=1:
            return False
        s=matches[0]
        if s['serial']!=serial or s['live'] is not True or (s['width'],s['height'])!=size:
            return False
    return True


class SharedCamera:
    """Consumer of the project's rgbd_preview.cpp in calibrated D2C mode.

    Producer atomically renames each file and stamps host receipt. Independent
    streams are accepted only within skew and freshness bounds, once per pair.
    """
    def __init__(self, index, directory='/dev/shm', max_skew_s=.035, *, serial, size, map_path):
        if type(index) is not int or index<0:
            raise ValueError('stream_index must be a nonnegative integer')
        self.index, self.directory, self.max_skew_s = index, Path(directory), max_skew_s
        self.serial,self.size,self.map_path=serial,tuple(size),map_path
        self.last_pair = None

    def read(self, now_s=None):
        import time
        rgb_file = self.directory/f'mango_yolo26_rgb{self.index}.bin'
        depth_file = self.directory/f'mango_yolo26_depth{self.index}.bin'
        try:
            # Atomic renames preserve the snapshot behind each open descriptor.
            # Poll headers before copying any pixels on the X5.
            with rgb_file.open('rb') as src, depth_file.open('rb') as dep:
                _,rt,w,h = struct.unpack('<QdII',src.read(24))
                _,dt,dw,dh,scale = struct.unpack('<QdIIf',dep.read(28))
                now = time.monotonic() if now_s is None else now_s
                if ((w,h)!=self.size or (dw,dh)!=self.size or scale!=1.0
                        or not (0 <= now-max(rt,dt) and now-min(rt,dt) <= .16
                                and abs(rt-dt)<=self.max_skew_s)
                        or self.last_pair is not None and (rt<=self.last_pair[0] or dt<=self.last_pair[1])):
                    return None
                if not stream_identity(self.map_path,self.index,self.serial,self.size):
                    return None
                rgb,depth = src.read(w*h*3+1),dep.read(w*h*2+1)
                if len(rgb)!=w*h*3 or len(depth)!=w*h*2:
                    return None
            self.last_pair = (rt,dt)
            return Frame(np.frombuffer(rgb,np.uint8).reshape(h,w,3),
                         np.frombuffer(depth,'<u2').reshape(h,w),min(rt,dt),rgb_captured_s=rt)
        except (OSError,struct.error,ValueError,KeyError,TypeError):
            return None
