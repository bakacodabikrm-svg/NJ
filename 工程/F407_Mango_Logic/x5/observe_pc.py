"""Observe green-fruit candidates in a recorded PC RGB-D burst, in camera coordinates."""
import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path

import cv2
import numpy as np

try:
    from . import vision
    from .mango_detector import MODEL, MangoDetector, height_from_camera
except ImportError:
    import vision
    from mango_detector import MODEL, MangoDetector, height_from_camera


MAX_PAIR_SECONDS = .035


def read_image(path, flags):
    image = cv2.imdecode(np.fromfile(path, dtype=np.uint8), flags)
    if image is None:
        raise ValueError(f"Cannot decode {path.name}")
    return image


def synchronized(rgb_epoch, depth_epoch):
    return rgb_epoch - MAX_PAIR_SECONDS <= depth_epoch <= rgb_epoch + MAX_PAIR_SECONDS


def intrinsic(params):
    return np.array([[params["fx"], 0, params["cx"]], [0, params["fy"], params["cy"]],
                     [0, 0, 1]], dtype=float)


def reference_heights(paths, serial, tolerance):
    """Read each demonstrated fruit at its working height, with the same fixed camera."""
    heights = []
    for path in paths:
        report = json.loads(path.read_text(encoding='utf8'))
        if report.get('serial') != serial or report.get('coordinate_frame') != 'camera_right_down_forward_mm':
            raise ValueError(f'Height reference camera mismatch in {path}')
        samples = {}
        for row in report['frames']:
            targets = row.get('targets', [])
            if (row.get('status') == 'observed' and len(row.get('yolo_boxes', [])) == 1
                    and len(targets) == 1 and 'yolo_score' in targets[0]):
                samples[row['depth_frame']] = targets[0]['estimated_height_mm']
        values = np.array(list(samples.values()), dtype=float)
        if (len(values) < 3 or not np.isfinite(values).all()
                or np.ptp(values) > 2*tolerance):
            raise ValueError(f'Height reference requires a stationary, depth-confirmed fruit in {path}')
        heights.append(float(np.median(values)))
    if heights[0] - heights[1] <= 2*tolerance:
        raise ValueError('High and low reference bands overlap or are reversed')
    return heights


class RegisteredColor:
    def __init__(self, factory):
        self.depth_shape = (480, 640)
        di, rgb = factory["depth_intrinsic"], factory["rgb_intrinsic"]
        if (di["width"], di["height"]) != (640, 480) or (rgb["width"], rgb["height"]) != (640, 480):
            raise ValueError("Expected the Gemini E 640x480 depth and padded 640x360 RGB calibration")
        if not factory.get("color_mode", "").startswith("native 640x360 padded top/bottom 60"):
            raise ValueError("Unknown RGB crop convention")
        k = intrinsic(rgb)
        k[1, 2] -= 60
        self.cal = vision.Calibration(k, np.eye(4), factory["rgb_distortion"], (640, 360))
        v, u = np.indices(self.depth_shape, dtype=np.float32)
        pixels = np.stack((u, v), axis=-1).reshape(-1, 1, 2)
        xy = cv2.undistortPoints(pixels, intrinsic(di), np.array(factory["depth_distortion"], dtype=float))
        rays = np.column_stack((xy.reshape(-1, 2), np.ones(xy.size // 2)))
        self.rays = rays @ np.array(factory["d2c_rotation"]).reshape(3, 3).T
        self.translation = np.array(factory["d2c_translation_mm"])
        distortion = self.cal.distortion
        self.brown = None
        if distortion.size <= 8 and not np.any(distortion[5:]):
            self.brown = tuple(np.pad(distortion[:5], (0, max(0, 5-distortion.size))))

    def _pixels(self, points):
        def opencv_pixels(selected):
            pixels, _ = cv2.projectPoints(selected, np.zeros(3), np.zeros(3),
                                          self.cal.K, self.cal.distortion)
            return pixels.reshape(-1, 2).T

        if self.brown is None:
            # Rational denominators, thin-prism and tilted sensor models use OpenCV.
            return opencv_pixels(points)
        k1, k2, p1, p2, k3 = self.brown
        inv_z = 1. / points[:, 2]
        x, y = points[:, 0] * inv_z, points[:, 1] * inv_z
        xx, yy = x*x, y*y
        r2, xy2 = xx+yy, 2*x*y
        r4 = r2*r2
        radial = 1 + k1*r2 + k2*r4
        if k3:
            radial += k3*(r4*r2)
        k = self.cal.K
        u = k[0, 0]*(x*radial + p1*xy2 + p2*(r2+2*xx)) + k[0, 2]
        v = k[1, 1]*(y*radial + p1*(r2+2*yy) + p2*xy2) + k[1, 2]
        # At half-pixels a final-bit difference can change the chosen depth bin.
        # Resolve those sparse ties with the same OpenCV projection used by the archive.
        ties = (np.abs(np.abs(u-np.rint(u))-.5) < 1e-9) | (np.abs(np.abs(v-np.rint(v))-.5) < 1e-9)
        if ties.any():
            u[ties], v[ties] = opencv_pixels(points[ties])
        return u, v

    def project(self, depth):
        if depth.dtype != np.uint16 or depth.shape != self.depth_shape:
            raise ValueError("Expected a native 640x480 uint16 depth image in millimetres")
        z = depth.ravel()
        valid = z > 0
        points = self.rays[valid] * z[valid, None] + self.translation
        points = points[(points[:, 2] > 0) & (points[:, 2] < 65535)]
        result = np.full(360 * 640, 65535, dtype=np.uint16)
        if len(points):
            u, v = (np.rint(axis).astype(int) for axis in self._pixels(points))
            inside = (u >= 0) & (u < 640) & (v >= 0) & (v < 360)
            np.minimum.at(result, 640*v[inside] + u[inside], np.rint(points[inside, 2]).astype(np.uint16))
        result[result == 65535] = 0
        return result.reshape(360, 640)


class FrameObserver:
    """Analyze native RGB/depth frames from one calibrated camera, in camera coordinates."""

    def __init__(self, serial, factory_dir, *, detector=None, height_marks=None,
                 tolerance=0, grasp_marker=False):
        self.serial = serial
        self.registered = RegisteredColor(vision.read_factory(serial, factory_dir))
        self.detector = detector
        self.tuning = vision.Tuning(close_range=True)
        self.height_marks = height_marks
        self.tolerance = tolerance
        if height_marks is not None:
            height_from_camera((0, 0, 0), height_marks, tolerance)
        self.marker_detector = None
        if grasp_marker:
            from grasp_calibration import dictionary
            self.marker_detector = cv2.aruco.ArucoDetector(dictionary())

    def analyze(self, bgr, depth_mm, *, rgb_epoch, depth_epoch=None, depth_frame=None,
                rgb_index=0, boxes=None):
        """Use Unix seconds for both exposures and Detection objects for optional cached boxes."""
        stamp = float(rgb_epoch)
        if not math.isfinite(stamp):
            raise ValueError("Invalid color timestamp")
        entry = {"rgb_index": rgb_index, "rgb_epoch": stamp, "targets": []}
        if bgr is None or bgr.shape != (360, 640, 3) or bgr.dtype != np.uint8:
            entry["status"] = "uncalibrated_color_profile"
            return entry
        if boxes is None and self.detector is not None:
            boxes = self.detector.detect(bgr)
        if boxes is not None:
            boxes = tuple(boxes)
            entry["yolo_boxes"] = [dict(xyxy=b.xyxy, score=round(b.score, 4)) for b in boxes]
        if depth_epoch is None or depth_frame is None:
            entry["status"] = "missing_depth"
            return entry
        depth_epoch = float(depth_epoch)
        delta = depth_epoch - stamp
        if not math.isfinite(delta):
            raise ValueError("Invalid depth timestamp")
        entry.update(depth_frame=depth_frame, pair_delta_ms=round(delta * 1000, 2))
        if not synchronized(stamp, depth_epoch):
            entry["status"] = "unsynchronized"
            return entry
        if depth_mm is None:
            entry["status"] = "missing_depth"
            return entry
        depth = self.registered.project(depth_mm)
        cal = self.registered.cal
        if self.marker_detector is not None:
            entry["status"] = "observed" if np.any(depth) else "empty_depth"
            from grasp_calibration import marker_point
            entry["grasp_marker_camera_mm"] = marker_point(bgr, depth, cal, self.marker_detector)
            return entry
        return measure_registered(entry, bgr, depth, boxes, cal, self.tuning,
                                  self.height_marks, self.tolerance)


def measure_registered(entry, bgr, depth, boxes, cal, tuning, height_marks=None, tolerance=0):
    """Common PC and X5 measurement on native 640x360 RGB and its registered optical Z."""
    entry["status"] = "observed" if np.any(depth) else "empty_depth"
    if boxes is not None:
        entry["yolo_boxes"] = [dict(xyxy=b.xyxy, score=round(b.score, 4),
                                    **b.surface_range(bgr, depth, cal, tuning)) for b in boxes]
    stamp = entry["rgb_epoch"]
    frame = vision.Frame(bgr, depth, stamp, boxes)
    objects = vision.find_targets(frame, cal, stamp, tuning, check_clearance=False)
    entry["targets"] = [{"uv": [round(float(x), 2) for x in item.uv], "bbox_xywh": list(map(int, item.bbox)),
                         "surface_optical_z_mm": round(item.surface_z_mm, 1),
                         "estimated_center_camera_mm": [round(float(x), 1) for x in item.xyz_mm],
                         **height_from_camera(item.xyz_mm, height_marks, tolerance),
                         **({"yolo_score": round(item.detector_score, 4)} if boxes is not None else {})}
                        for item in objects]
    return entry


def observe(burst, factory_dir, legacy_serial=None, stride=1, *, detector=None, height_marks=None,
            reference_reports=None, tolerance=0, grasp_marker=False, recent_seconds=None):
    if stride < 1:
        raise ValueError("stride must be positive")
    meta_file = burst / "capture_meta.json"
    meta = json.loads(meta_file.read_text(encoding="utf-8-sig")) if meta_file.exists() else {}
    serial = meta.get("serial") or legacy_serial
    if not serial or (legacy_serial and legacy_serial != serial):
        raise ValueError("A matching camera serial is required for calibration")
    if reference_reports is not None:
        height_marks = reference_heights(reference_reports, serial, tolerance)
    observer = FrameObserver(serial, factory_dir, detector=detector, height_marks=height_marks,
                             tolerance=tolerance, grasp_marker=grasp_marker)
    color_rows = json.loads((burst / "rgb.json").read_text(encoding="utf-8-sig"))
    depth_manifest = burst / "depth.json"
    if not depth_manifest.exists():
        [depth_manifest] = list(burst.glob("gemini_depth*.json"))
    depth_rows = json.loads(depth_manifest.read_text(encoding="utf-8-sig"))
    depths = sorted((row for row in depth_rows if row.get("file")), key=lambda r: r["system_us"])
    times = [row["system_us"] / 1e6 for row in depths]
    results = []
    cutoff = (float(color_rows[-1]['epoch'])-recent_seconds
              if recent_seconds is not None and color_rows else -math.inf)
    for idx in range(0, len(color_rows), stride):
        row = color_rows[idx]
        stamp = float(row["epoch"])
        if not math.isfinite(stamp):
            raise ValueError("Invalid color timestamp")
        if stamp < cutoff:
            continue
        color = read_image(burst / row["file"], cv2.IMREAD_COLOR)
        if (row["width"], row["height"]) != (640, 360):
            color = None
        nearest = bisect_left(times, stamp)
        nearby = [i for i in (nearest-1, nearest) if 0 <= i < len(times)]
        depth = depth_frame = depth_epoch = None
        if nearby:
            best = min(nearby, key=lambda i: abs(stamp-times[i]))
            depth_frame, depth_epoch = depths[best]["frame"], times[best]
            if color is not None and color.shape == (360, 640, 3) and synchronized(stamp, depth_epoch):
                depth = read_image(burst / depths[best]["file"], cv2.IMREAD_UNCHANGED)
        results.append(observer.analyze(color, depth, rgb_epoch=stamp, depth_epoch=depth_epoch,
                                        depth_frame=depth_frame, rgb_index=idx))
    return {"serial": serial, "coordinate_frame": "camera_right_down_forward_mm",
            "height_marks_mm": height_marks,
            "color_frames": len(color_rows), "evaluated": len(results),
            "frames_with_candidates": sum(bool(r["targets"]) for r in results), "frames": results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("burst", type=Path)
    parser.add_argument("--factory-dir", type=Path,
                        default=Path(__file__).resolve().parents[3] / "rdk_x5_dev" / "yolo26")
    parser.add_argument("--legacy-serial", help="Identity verified by the collector for archives without capture_meta.json")
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--output", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--mango-model", type=Path, default=MODEL, help="trained green mango ONNX")
    mode.add_argument("--geometry-only", action="store_true", help="use the original RGB-D detector alone")
    refs = parser.add_mutually_exclusive_group()
    refs.add_argument("--height-marks-mm", type=float, nargs=2, metavar=("HIGH", "LOW"),
                        help="measured fruit-centre heights above ground at marks 1 and 2")
    refs.add_argument("--height-reference-reports", type=Path, nargs=2, metavar=("HIGH_JSON", "LOW_JSON"),
                      help="same fixed camera, one stationary green fruit at each demonstrated mark")
    parser.add_argument("--height-tolerance-mm", type=float,
                        help="measured vertical capture tolerance for these marks")
    args = parser.parse_args()
    try:
        if (args.height_marks_mm is None and args.height_reference_reports is None) != (args.height_tolerance_mm is None):
            parser.error("supply both measured height marks and their tolerance")
        detector = None if args.geometry_only else MangoDetector(args.mango_model)
        report = observe(args.burst, args.factory_dir, args.legacy_serial, args.stride,
                         detector=detector, height_marks=args.height_marks_mm, reference_reports=args.height_reference_reports,
                         tolerance=args.height_tolerance_mm)
        data = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
        if args.output:
            with args.output.open("x", encoding="utf-8") as out:
                out.write(data + "\n")
            print(json.dumps({k:v for k,v in report.items() if k != "frames"}))
        else:
            print(data)
    except (OSError, ValueError, KeyError, cv2.error) as exc:
        parser.exit(1, f"Observation failed: {exc}\n")


if __name__ == "__main__":
    main()

