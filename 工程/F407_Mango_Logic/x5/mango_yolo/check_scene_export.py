"""Check an exported scene detector against one reviewed, held-out RGB-D recording."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np


try:
    from scene_yolo26_x5 import CLASSES, SceneDetector
except ModuleNotFoundError as exc:
    if exc.name != 'scene_yolo26_x5':
        raise
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from scene_yolo26_x5 import CLASSES, SceneDetector


def iou(a, b):
    intersection = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    return intersection/((a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('video', type=Path)
    parser.add_argument('annotations', type=Path, help='full training annotation manifest')
    parser.add_argument('--confidence', type=float, default=.10)
    args = parser.parse_args()

    manifest = json.loads(args.annotations.read_text(encoding='utf-8'))
    [test] = [row for row in manifest['clips'] if row['split'] == 'test']
    cv2.setNumThreads(1)
    detector = SceneDetector(args.model, 3, args.confidence)
    score = {name: dict(tp=0, fp=0, gt=0) for name in CLASSES}
    durations = []
    video = cv2.VideoCapture(str(args.video))
    try:
        for index, boxes in test['frames'].items():
            marked = [(cls, [value*2 for value in box]) for cls, *box in boxes]
            video.set(cv2.CAP_PROP_POS_FRAMES, int(index))
            ok, image = video.read()
            if not ok or image.shape[:2] != (480, 640):
                raise ValueError(f'Unavailable test frame {index}')
            start = time.monotonic()
            detections = detector.detect(image[60:420])
            durations.append((time.monotonic()-start)*1000)
            pending = set(range(len(marked)))
            for cls, _ in marked:
                score[CLASSES[cls]]['gt'] += 1
            for detection in sorted(detections, key=lambda item: -item['score']):
                best = max(((iou(detection['box'], marked[i][1]), i) for i in pending
                            if marked[i][0] == detection['class_id']), default=(0., -1))
                metrics = score[detection['name']]
                if best[0] >= .5:
                    pending.remove(best[1])
                    metrics['tp'] += 1
                else:
                    metrics['fp'] += 1
    finally:
        video.release()
    print(json.dumps(dict(model=args.model.name, backend=detector.backend, confidence=args.confidence,
                          frames=len(durations), matches_at_iou_0_5=score,
                          median_ms=float(np.median(durations)))))


if __name__ == '__main__':
    main()
