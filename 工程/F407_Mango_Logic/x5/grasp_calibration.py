"""Teach the open gripper's centre from registered RGB-D and the two rails."""
from dataclasses import dataclass
import math

import cv2
import numpy as np

from arm_geometry import MAX_PICK_STROKE_MM
from servo_identify import identify, inside_observed_hull


CHECK_MM = 5.
MARKER_ID = 23
FIT_COUNT = 4
CHECK_COUNT = 3


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_image():
    tag = cv2.aruco.generateImageMarker(dictionary(), MARKER_ID, 400)
    return cv2.copyMakeBorder(tag, 65, 65, 65, 65, cv2.BORDER_CONSTANT, value=255)


def marker_point(colour, depth, cal, detector):
    corners, ids, _ = detector.detectMarkers(colour)
    if ids is None or np.count_nonzero(ids == MARKER_ID) != 1:
        return None
    quad = corners[np.flatnonzero(ids == MARKER_ID)[0]].reshape(4, 2)
    if min(np.linalg.norm(quad-np.roll(quad, 1, axis=0), axis=1)) < 18:
        return None
    square = np.float32([[0,0],[1,0],[1,1],[0,1]])
    transform = cv2.getPerspectiveTransform(square, quad)
    core = np.float32([[[.25,.25],[.75,.25],[.75,.75],[.25,.75],[.5,.5]]])
    *polygon, centre = cv2.perspectiveTransform(core, transform)[0]
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(polygon).astype(np.int32), 1)
    samples = depth[mask > 0]
    valid = samples[samples > 0]
    if len(valid) < max(25, .65*len(samples)):
        return None
    z = float(np.median(valid))
    if np.count_nonzero(abs(valid.astype(float)-z) <= 6) < .9*len(valid):
        return None
    return cal.point(centre, z).tolist()


def settled_marker(report):
    unique = {f['depth_frame']: f['grasp_marker_camera_mm'] for f in report['frames']
              if f.get('grasp_marker_camera_mm') is not None}
    if len(unique) < 3:
        raise ValueError('爪心标记缺少三帧独立的有效深度，请让正面完整入镜后再采')
    points = np.asarray(list(unique.values()))
    centre = np.median(points, axis=0)
    if max(np.linalg.norm(points-centre, axis=1)) > CHECK_MM:
        raise ValueError('采样时爪心深度不稳定，请停稳后重采')
    return tuple(map(float, centre))


def settled_pose(bus):
    import arm_usbcan as motor

    angles = []
    for node in (3, 1):
        bus.node = node
        state = motor.ready(bus)
        if abs(state.rpm) > 1 or abs(state.q-state.target) > 2 or state.flags & 12:
            raise ValueError(f'ID{node} 未停稳、存在旧目标或驱动报警')
        angle = state.q-motor.rail_reference(bus, state)
        maximum = MAX_PICK_STROKE_MM[3]*motor.extension_deg_per_mm(3) if node == 3 else 20200
        if not -1 <= angle <= maximum:
            raise ValueError(f'ID{node} 当前角度超出工作范围')
        angles.append(max(0., angle))
    return tuple(angles)


def capture(serial):
    import arm_usbcan as motor
    from pc_pick import camera_report

    with motor.connection(3) as bus:
        before = settled_pose(bus)
        point = settled_marker(camera_report(serial, grasp_marker=True))
        after = settled_pose(bus)
    if math.dist(before, after) > 1:
        raise ValueError('取景前后编码器位置不同，本次样本已丢弃')
    return after, point


@dataclass
class Aim:
    camera_right_mm: float
    extension_deg: float
    lift_deg: float
    within_calibration: bool


class GraspCalibration:
    def __init__(self, samples):
        if len(samples) != FIT_COUNT+CHECK_COUNT:
            raise ValueError('需要四个示教姿态和三个独立核验姿态')
        fit, check = samples[:FIT_COUNT], samples[FIT_COUNT:]
        self.fit_angles, fit_points = map(np.asarray, zip(*fit))
        check_angles, check_points = map(np.asarray, zip(*check))
        self.j, self.angles, self.point, metrics = identify(
            self.fit_angles, fit_points, check_angles, check_points, CHECK_MM)
        self.error_mm = metrics['check_max_mm']
        if max(metrics['fit_max_mm'], self.error_mm) > CHECK_MM:
            raise ValueError(f'爪心核验误差 {self.error_mm:.1f} mm 超过 {CHECK_MM:g} mm')
        pitch = math.radians(35)
        expect = np.array([[0.,0.],[-math.sin(pitch),math.cos(pitch)],[math.cos(pitch),math.sin(pitch)]])
        if np.any(np.sum(expect*self.j, axis=0) < .9*np.linalg.norm(self.j, axis=0)):
            raise ValueError('实测伸缩或升降方向与安装方向不符，请检查标记和相机')
        # Camera is mounted to look straight outboard. A base X move is
        # horizontal in the image; its vehicle-forward sign depends on the side.
        self.axes = np.column_stack((self.j, (1., 0., 0.)))
        if np.linalg.cond(self.axes/np.linalg.norm(self.axes, axis=0)) > 3:
            raise ValueError('实测的伸缩、升降方向与相机安装约定不符')

    def aim(self, fruit):
        ext, lift, shift = np.linalg.solve(self.axes, np.asarray(fruit)-self.point)
        angles = self.angles + (ext, lift)
        return Aim(float(shift), float(angles[0]), float(angles[1]),
                   inside_observed_hull(self.fit_angles, angles))
