"""Fixed-input YOLOv8 detectors for picking green mangoes and observing the scene."""
import ast
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


MODEL = Path(__file__).with_name("mango_yolo") / "green_mango_low_edge_20261127.onnx"
BPU_MODEL = Path(__file__).with_name("mango_yolo") / "green_mango_v2_bayese_384x288_nv12.bin"
LEGACY_BPU_MODEL = Path("/home/sunrise/projects/mango_robot/scene_yolo26_bpu_20261201/yolo26n_scene_bayese_288x160_nv12.bin")
SCENE_MODEL = MODEL.with_name("yellow_mango_gripper.onnx")
DEFAULT_CAMERA_HEIGHT_MM = 630.0
DEFAULT_CAMERA_PITCH_RAD = math.radians(35)


@dataclass(frozen=True)
class Detection:
    xyxy: tuple
    score: float
    label = 'green_mango'

    def matches(self, xywh):
        x, y, w, h = xywh
        left, top, right, bottom = self.xyxy
        overlap = max(0, min(x+w, right)-max(x, left)) * max(0, min(y+h, bottom)-max(y, top))
        union = w*h + (right-left)*(bottom-top) - overlap
        return union > 0 and overlap / union >= .45

    def surface_range(self, bgr, depth, cal, cfg, *, glare_score_threshold=.20):
        """Measure the visible fruit surface; a stable range alone cannot validate a grasp."""
        x, y, r, b = self.xyxy
        w, h = r-x, b-y
        if not (0 < x < r < bgr.shape[1] and 0 < y < b < bgr.shape[0]) or min(w,h) < 8:
            return dict(range_status='partial_box')
        vv, uu = np.ogrid[:h,:w]
        core = ((uu-(w-1)/2)/(.28*w))**2 + ((vv-(h-1)/2)/(.28*h))**2 <= 1
        hsv = cv2.cvtColor(bgr[y:b,x:r], cv2.COLOR_BGR2HSV)
        hue, sat, val = cfg.green_low
        high_h, high_s, high_v = cfg.green_high
        green = cv2.inRange(hsv, (max(0, hue-6), max(42, sat-8), round(val*0.55)), (min(179, high_h+6), high_s, high_v)) != 0
        z = depth[y:b,x:r]
        finite_pos = core & np.isfinite(z) & (z > 0)
        valid = finite_pos & green
        foreground_band = None
        min_support = max(10, .35*core.sum())
        if valid.sum() < min_support:
            # Specular glare on a confident fruit core lowers saturation without changing depth.
            core_green = int((core & green).sum())
            if (self.score >= glare_score_threshold and finite_pos.sum() >= min_support
                    and core_green >= max(5, .15*core.sum())):
                relaxed_green = cv2.inRange(
                    hsv,
                    (max(0, hue-10), max(12, sat//3), round(val*0.50)),
                    (min(179, high_h+10), high_s, high_v),
                ) != 0
                specular = cv2.inRange(hsv, (0, 0, 140), (179, 65, 255)) != 0
                valid = finite_pos & (green | relaxed_green | specular)
            if valid.sum() < min_support:
                # Shadow/blur-tolerant foreground depth clustering when confident YOLO
                # box has weak green support and coherent foreground depth.
                inner = ((uu-(w-1)/2)/(.42*w))**2 + ((vv-(h-1)/2)/(.42*h))**2 <= 1
                wide_green = cv2.inRange(
                    hsv,
                    (max(0, hue-12), 24, 28),
                    (min(179, high_h+12), high_s, high_v),
                ) != 0
                fg_core = finite_pos & (z >= 150.0) & (z <= 500.0)
                if (self.score >= max(0.55, glare_score_threshold)
                        and int((inner & wide_green).sum()) >= max(8, int(0.08 * core.sum()))
                        and fg_core.sum() >= min_support):
                    lo, z_fg, hi = np.percentile(z[fg_core], (15, 30, 45))
                    cluster = fg_core & (np.abs(z.astype(float) - z_fg) <= max(12.0, 0.045 * z_fg))
                    if cluster.sum() < 0.65 * finite_pos.sum():
                        return dict(range_status='mixed_depth')
                    valid = cluster
                    foreground_band = (lo, hi)
            if valid.sum() < min_support:
                return dict(range_status='insufficient_support')
        surface_points = z[valid]
        if foreground_band is not None:
            lo, hi = foreground_band
            middle = surface_points[(surface_points >= lo) & (surface_points <= hi)]
            if not middle.size:
                return dict(range_status='mixed_depth')
            surface_points = middle
        surface = float(np.median(surface_points))
        consistent = valid & (np.abs(z.astype(float)-surface) <= max(10., .04*surface))
        if consistent.sum() < .68*valid.sum():
            return dict(range_status='mixed_depth')
        iy, ix = np.nonzero(consistent)
        uv = (x+float(np.median(ix)), y+float(np.median(iy)))
        xyz = cal.point(uv, surface)
        return dict(range_status='measured', surface_optical_z_mm=surface,
                    surface_camera_mm=[round(float(v),1) for v in xyz],
                    support_pixels=int(consistent.sum()),
                    range_method='foreground_cluster' if foreground_band is not None else 'color_support')


@dataclass(frozen=True)
class SceneDetection:
    xyxy: tuple
    score: float
    label: str


class _YoloDetector:
    def __init__(self, model, names, threshold):
        import onnxruntime as ort
        if not 0 < threshold < 1:
            raise ValueError("YOLO confidence threshold must be in (0, 1)")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 4
        self.session = ort.InferenceSession(str(model), opts, providers=['CPUExecutionProvider'])
        [input_tensor] = self.session.get_inputs()
        self.input = input_tensor.name
        n, c, h, w = input_tensor.shape
        model_names = ast.literal_eval(self.session.get_modelmeta().custom_metadata_map.get('names', '{}'))
        if n != 1 or c != 3 or h != w or type(w) is not int or model_names != dict(enumerate(names)):
            raise ValueError(f"Expected a fixed-size YOLOv8 model with classes {names}")
        self.size, self.threshold, self.names = w, threshold, names

    def _boxes(self, bgr):
        h, w = bgr.shape[:2]
        scale = self.size / max(h, w)
        nw, nh = round(w*scale), round(h*scale)
        left, top = (self.size-nw)//2, (self.size-nh)//2
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[top:top+nh, left:left+nw] = cv2.resize(bgr, (nw, nh))
        tensor = cv2.dnn.blobFromImage(canvas, 1./255, swapRB=True)
        [raw] = self.session.run(None, {self.input: tensor})
        if raw.ndim != 3 or raw.shape[:2] != (1, 4+len(self.names)):
            raise ValueError("Unexpected YOLO box/score tensor")
        classes = raw[0,4:].argmax(axis=0)
        for idx, name in enumerate(self.names):
            xywh, scores = [], []
            selected = (classes==idx) & (raw[0,4+idx]>=self.threshold)
            for row in raw[0,:,selected]:
                cx, cy, bw, bh = row[:4]
                if not np.isfinite(row).all():
                    continue
                x, y = max(0., (cx-bw/2-left)*w/nw), max(0., (cy-bh/2-top)*h/nh)
                r, b = min(w, (cx+bw/2-left)*w/nw), min(h, (cy+bh/2-top)*h/nh)
                if r-x >= 2 and b-y >= 2:
                    xywh.append([float(x), float(y), float(r-x), float(b-y)])
                    scores.append(float(row[4+idx]))
            keep = cv2.dnn.NMSBoxes(xywh, scores, self.threshold, .45)
            for i in np.asarray(keep, dtype=int).ravel():
                x, y, bw, bh = xywh[i]
                yield (round(x), round(y), round(x+bw), round(y+bh)), scores[i], name


class MangoDetector(_YoloDetector):
    def __init__(self, model=MODEL, threshold=.45):
        model_path = Path(model)
        resolved_bpu = model_path if model_path.suffix == '.bin' else (
            BPU_MODEL if BPU_MODEL.exists() else (LEGACY_BPU_MODEL if LEGACY_BPU_MODEL.exists() else None)
        )
        if model_path.suffix == '.bin' or (model_path == MODEL and resolved_bpu is not None):
            try:
                from hobot_dnn import pyeasy_dnn
            except ImportError:
                pyeasy_dnn = None
            if pyeasy_dnn is not None and resolved_bpu is not None:
                [self._bpu_model] = pyeasy_dnn.load(str(resolved_bpu))
                shape = self._bpu_model.inputs[0].properties.shape
                if shape[1] == 3:
                    self.bpu_h, self.bpu_w = shape[2:]
                else:
                    self.bpu_h, self.bpu_w = shape[1:3]
                out_shape = self._bpu_model.outputs[0].properties.shape
                self._bpu_channels = int(out_shape[1]) if len(out_shape) >= 2 else 7
                self._bpu = True
                self.precise_fallback = False
                self._onnx_fallback = None
                self.threshold = min(threshold, 0.35 if self._bpu_channels == 5 else 0.16)
                self._canvas = np.empty((self.bpu_h, self.bpu_w, 3), dtype=np.uint8)
                self._nv12 = np.empty(self.bpu_h * self.bpu_w * 3 // 2, dtype=np.uint8)
                return
        self._bpu = False
        super().__init__(model, ('green_mango',), threshold)

    def detect(self, bgr):
        if not getattr(self, '_bpu', False):
            return [Detection(xyxy,score) for xyxy,score,_ in self._boxes(bgr)]
        if self.bpu_w == 288 and self.bpu_h == 160 and bgr.shape[:2] == (480, 640):
            y_off, roi = 60, bgr[60:420]
        else:
            y_off, roi = 0, bgr
        rh, rw = roi.shape[:2]
        scale = min(self.bpu_w / rw, self.bpu_h / rh)
        nw, nh = round(rw * scale), round(rh * scale)
        lx, ty = (self.bpu_w - nw) // 2, (self.bpu_h - nh) // 2
        self._canvas.fill(114)
        self._canvas[ty:ty+nh, lx:lx+nw] = cv2.resize(roi, (nw, nh), interpolation=cv2.INTER_LINEAR)
        i420 = cv2.cvtColor(self._canvas, cv2.COLOR_BGR2YUV_I420).ravel()
        luma = self.bpu_h * self.bpu_w
        chroma = luma // 4
        self._nv12[:luma] = i420[:luma]
        self._nv12[luma::2] = i420[luma:luma+chroma]
        self._nv12[luma+1::2] = i420[luma+chroma:]
        [out] = self._bpu_model.forward(self._nv12)
        channels = getattr(self, '_bpu_channels', 7)
        pred = out.buffer.reshape(channels, -1)
        boxes, scores = pred[:4].T, pred[4:].T
        conf = scores[:, 0]
        if channels == 5:
            mask = (conf >= self.threshold) & np.isfinite(boxes).all(axis=1)
        else:
            labels = np.argmax(scores, axis=1)
            mask = (labels == 0) & (conf >= self.threshold) & np.isfinite(boxes).all(axis=1)
        dets = []
        if np.any(mask):
            xywh = boxes[mask].copy()
            xywh[:, :2] -= xywh[:, 2:] / 2
            strength = conf[mask]
            keep = cv2.dnn.NMSBoxes(xywh.tolist(), strength.tolist(), self.threshold, 0.45)
            for idx in np.asarray(keep, dtype=int).ravel():
                x, y, bw, bh = xywh[idx]
                left = max(0, min(rw, round((x - lx) * rw / nw)))
                top = max(0, min(rh, round((y - ty) * rh / nh))) + y_off
                right = max(0, min(rw, round((x + bw - lx) * rw / nw)))
                bottom = max(0, min(rh, round((y + bh - ty) * rh / nh))) + y_off
                if right > left and bottom > top:
                    dets.append(Detection((left, top, right, bottom), float(strength[idx])))
        if not dets and getattr(self, 'precise_fallback', False) and MODEL.is_file():
            if self._onnx_fallback is None:
                self._onnx_fallback = _YoloDetector(MODEL, ('green_mango',), 0.45)
            return [Detection(xyxy, score) for xyxy, score, _ in self._onnx_fallback._boxes(bgr)]
        return dets


class SceneDetector(_YoloDetector):
    def __init__(self, model=SCENE_MODEL, threshold=.60):
        super().__init__(model, ('yellow_mango','gripper'), threshold)

    def detect(self, bgr):
        return [SceneDetection(xyxy,score,name) for xyxy,score,name in self._boxes(bgr)]


def _visible_palm_and_fingers(bgr, box):
    x,y,r,b = box.xyxy
    region = bgr[max(0,y):min(b,bgr.shape[0]),max(0,x):min(r,bgr.shape[1])]
    if region.size==0:
        return False
    hsv = cv2.cvtColor(region,cv2.COLOR_BGR2HSV)
    palm = cv2.inRange(hsv,(4,145,100),(22,255,255))
    fingers = cv2.inRange(hsv,(0,0,180),(179,65,255))
    area = palm.size
    if cv2.countNonZero(palm)<.02*area or cv2.countNonZero(fingers)<.03*area:
        return False
    # Check proximity at the scale of this candidate, including partially visible jaws.
    radius = max(3,min(14,round(.09*min(region.shape[:2]))))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*radius+1,2*radius+1))
    near_palm = cv2.bitwise_and(fingers,cv2.dilate(palm,kernel))
    return cv2.countNonZero(near_palm)>=max(3,.005*area)


def front_scene_observations(bgr, detections):
    """Return visible observations and an ambiguity flag for the single front gripper."""
    boxes = list(detections)
    jaws = [box for box in boxes if box.label=='gripper']
    if len(jaws)<2:
        return boxes,False
    others = [box for box in boxes if box.label!='gripper']
    supported = [box for box in jaws if _visible_palm_and_fingers(bgr,box)]
    if len(supported)==1 and all(supported[0].score>box.score for box in jaws if box is not supported[0]):
        return [*others,supported[0]],False
    return others,True


def height_from_camera(xyz, marks=None, tolerance=0, *, camera_height_mm=None, pitch_rad=None):
    """Height from ground for a level-roll camera using the active or supplied mount pose."""
    _, down, forward = xyz
    h_cam = DEFAULT_CAMERA_HEIGHT_MM if camera_height_mm is None else float(camera_height_mm)
    pitch = DEFAULT_CAMERA_PITCH_RAD if pitch_rad is None else float(pitch_rad)
    height = h_cam - down*math.cos(pitch) - forward*math.sin(pitch)
    result = dict(estimated_height_mm=round(float(height), 1), fruit_mark=None)
    if marks is None:
        result['mark_status'] = 'uncalibrated'
    else:
        high, low = marks
        if not all(math.isfinite(v) for v in (high, low, tolerance)) or high <= low or tolerance <= 0:
            raise ValueError("Expected measured high and low heights in mm, and a positive tolerance")
        matches = [i for i, h in enumerate(marks, 1) if abs(h-height) <= tolerance]
        result['mark_status'] = 'matched' if len(matches)==1 else 'ambiguous' if matches else 'outside_marks'
        if len(matches)==1:
            result['fruit_mark'] = matches[0]
    return result
