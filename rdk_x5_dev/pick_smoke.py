"""Release self-check. Runs the shipped model on labelled high and low fruit without hardware."""
from pathlib import Path
import cv2

from mango_detector import MangoDetector
from observe_pc import FrameObserver
from pick_sight import FRONT_CAMERA_SERIAL
from rdk_pick import FrontSight
from right_arm_scout import RightScout
from right_background import RightBackground
from depthless_scout import DepthlessScout
from row_scout import sightings
from x5_pick_link import RowLink
import wire


def iou(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    overlap = max(0, right-left) * max(0, bottom-top)
    return overlap / ((a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - overlap)


def main():
    detector = MangoDetector()
    release = Path(__file__).resolve().parent
    root = release / 'samples'
    camera = FrontSight(release/'factory', '/dev/shm', 'rgbd_status.json', detector)
    link = RowLink(None, right_k1=True)
    if (RightScout.source_serial != 'AY4J53100HG' or camera.camera.serial != RightScout.source_serial
            or link.state_op != wire.ROW_STATE_RIGHT_TRIGGER or link.ready_op != wire.ROW_READY_RIGHT
            or wire.ROW_OBSERVE_RIGHT != 25):
        raise RuntimeError('R31.5 right-camera protocol mismatch')
    DepthlessScout(camera.cal)
    print(f'K1 right-camera source={RightScout.source_serial}, trigger={link.state_op}, ready={link.ready_op}')
    for name, box in [('high.jpg', (462, 122, 505, 183)), ('low.png', (378, 257, 428, 315))]:
        image = cv2.imread(str(root / name))
        if image is None:
            raise RuntimeError(f'missing {name}')
        detections = [d for d in detector.detect(image) if iou(d.xyxy, box) > .65]
        if not detections:
            raise RuntimeError(f'expected labelled mango missing in {name}')
        print(f'{name} confidence={max(d.score for d in detections):.3f}')
        if name == 'low.png':
            native = cv2.imread(str(root/'low-native-depth.png'), cv2.IMREAD_UNCHANGED)
            observer = FrameObserver(FRONT_CAMERA_SERIAL, release/'factory')
            report = observer.analyze(image, native, rgb_epoch=0., depth_epoch=.00545,
                                      depth_frame=1, boxes=detections)
            fruits = sightings(report, active=True)
            if not any(f.mark == 2 and f.reason == 'out_of_reach' and f.stroke > 200
                       and abs(f.surface-316.) <= 3 for f in fruits):
                raise RuntimeError('field replay failed to mark the out-of-range low fruit')
            fruit = next(f for f in fruits if f.reason == 'out_of_reach')
            print(f'low RGB-D surface={fruit.surface:.1f} mm, required={fruit.stroke:.1f} mm, marked out of reach')
            background = RightBackground(camera.cal,budget_s=10.)
            registered = observer.registered.project(native)
            boxes = [d.xyxy for d in detections]
            background.update(.1,image,registered,boxes)
            pose = background.update(.5,image,registered,boxes)
            if (not pose['valid'] or pose['inliers']<14 or
                    any(abs(row[3])>.01 for row in pose['anchor_from_camera'][:3])):
                raise RuntimeError('stored low-fruit scene failed the zero-translation background check')
            print(f"low background: {pose['inliers']} fixed-scene matches, zero translation")


if __name__ == '__main__':
    main()
