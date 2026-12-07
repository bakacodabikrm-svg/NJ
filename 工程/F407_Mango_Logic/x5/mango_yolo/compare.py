"""Compare two ONNX weights on the same manually boxed evaluation frames."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mango_detector import MangoDetector


def overlap(a, b):
    x, y, r, d = a
    u, v, s, t = b
    area = max(0,min(r,s)-max(x,u))*max(0,min(d,t)-max(y,v))
    return area/((r-x)*(d-y)+(s-u)*(t-v)-area)


def match(boxes, detected):
    available = set(range(len(boxes)))
    scores = {}
    for item in sorted(detected,key=lambda d:-d.score):
        if not available:
            break
        i = max(available,key=lambda j:overlap(boxes[j],item.xyxy))
        if overlap(boxes[i],item.xyxy) >= .5:
            scores[i] = item.score
            available.remove(i)
    return scores


def evaluate(model, root, rows):
    detector = MangoDetector(model,threshold=.45)
    per_group = defaultdict(list)
    for row in rows:
        if row['split'] != 'test':
            continue
        path = root/row['source']
        image = cv2.imdecode(np.fromfile(path,np.uint8),cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f'Could not read {path}')
        boxes = row['boxes'] if 'boxes' in row else ([row['box']] if row['box'] else [])
        detected = detector.detect(image)
        scores = match(boxes,detected)
        lower = row.get('lower_index')
        per_group[row.get('group','original_holdout')].append(
            (len(boxes),len(scores),len(detected)-len(scores),scores.get(lower,0.) if lower is not None else None,
             [scores.get(i,0.) for i in range(len(boxes))]))

    report = {}
    for group, entries in per_group.items():
        lower_scores = [e[3] for e in entries if e[3] is not None]
        target_scores = [score for e in entries for score in e[4]]
        summary = dict(frames=len(entries), targets=sum(e[0] for e in entries),
                       matched=sum(e[1] for e in entries), false_boxes=sum(e[2] for e in entries),
                       all_targets_matched_frames=sum(e[0]==e[1] for e in entries))
        if target_scores:
            summary.update(target_score_median=round(float(np.median(target_scores)),4),
                           target_score_p10=round(float(np.percentile(target_scores,10)),4),
                           target_score_min=round(min(target_scores),4))
        if lower_scores:
            summary.update(lower_targets=len(lower_scores),lower_matched=sum(s>0 for s in lower_scores),
                           lower_median=round(float(np.median(lower_scores)),4),
                           lower_p10=round(float(np.percentile(lower_scores,10)),4),
                           lower_min=round(min(lower_scores),4))
        report[group] = summary
    return report


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--supplemental', type=Path, required=True)
    parser.add_argument('--baseline', type=Path, default=here/'green_mango.onnx')
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    original = json.loads((here/'annotations.json').read_text(encoding='utf8'))
    supplemental = json.loads(args.supplemental.read_text(encoding='utf-8-sig'))
    rows = original + supplemental
    output = dict(score_threshold=.45,iou_threshold=.5,
                  baseline=evaluate(args.baseline,here.parents[3],rows),
                  candidate=evaluate(args.candidate,here.parents[3],rows))
    body = json.dumps(output,ensure_ascii=False,indent=2)
    args.output.write_text(body+'\n',encoding='utf8')
    print(body)


if __name__ == '__main__':
    main()
