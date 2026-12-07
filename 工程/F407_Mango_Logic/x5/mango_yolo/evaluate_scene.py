"""Select a confidence cutoff on validation recordings and evaluate the deployed ONNX decoder."""
import argparse
from collections import defaultdict
from glob import glob
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mango_detector import SceneDetector
from compare import overlap


NAMES = ('yellow_mango', 'gripper')
THRESHOLDS = [c / 100 for c in range(20, 61, 5)]


def read_manifests(patterns):
    files = []
    for pattern in patterns:
        paths = sorted(glob(pattern))
        if not paths:
            raise ValueError(f'No manifest matched {pattern}')
        files.extend(paths)
    rows, seen_paths, split_by_group, split_by_image = [], set(), {}, {}
    for file in files:
        for row in json.loads(Path(file).read_text(encoding='utf-8-sig')):
            image, group, split = Path(row['image']).resolve(), row['group'], row['split']
            if split not in ('train','val','test') or not group or image in seen_paths:
                raise ValueError(f'Duplicate or invalid entry {image}, {group}, {split}')
            seen_paths.add(image)
            digest = hashlib.sha256(image.read_bytes()).digest()
            if split_by_group.setdefault(group,split)!=split or split_by_image.setdefault(digest,split)!=split:
                raise ValueError(f'Recording or identical image crosses splits: {group}, {image}')
            if any(len(b)!=5 or b[0] not in (0,1) or not np.isfinite(b).all()
                   or not (0<=b[1]<b[3] and 0<=b[2]<b[4]) for b in row['boxes']):
                raise ValueError(f'Invalid class or box at {image}')
            rows.append(dict(image=str(image), group=group, split=split, boxes=row['boxes']))
    return rows


def image_at(row):
    path = row['image']
    image = cv2.imdecode(np.fromfile(path,dtype=np.uint8),cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f'Cannot decode {path}')
    return image


def infer(rows, detector):
    results = []
    for row in rows:
        image = image_at(row)
        h,w = image.shape[:2]
        if any(b[3]>w or b[4]>h for b in row['boxes']):
            raise ValueError(f'Ground truth outside image: {row["image"]}')
        detections = detector.detect(image)
        results.append(dict(**row, predictions=[[NAMES.index(d.label),*d.xyxy,d.score] for d in detections]))
    return results


def counts(row, label, threshold):
    truth = [b[1:] for b in row['boxes'] if b[0]==label]
    predictions = sorted((b for b in row['predictions'] if b[0]==label and b[-1]>threshold),
                         key=lambda p:-p[-1])
    tp = 0
    for pred in predictions:
        if not truth:
            break
        i = max(range(len(truth)), key=lambda j:overlap(truth[j],pred[1:5]))
        if overlap(truth[i],pred[1:5])>=.5:
            truth.pop(i)
            tp += 1
    return tp,len(predictions)-tp,len(truth)


def summarize(rows, threshold):
    stats = {}
    for cls,name in enumerate(NAMES):
        tp,fp,fn = [sum(col) for col in zip(*(counts(row,cls,threshold) for row in rows))]
        stats[name] = dict(tp=tp, fp=fp, fn=fn, gt=tp+fn,
                           precision=tp/(tp+fp) if tp+fp else None,
                           recall=tp/(tp+fn) if tp+fn else None,
                           f1=2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None)
    return dict(frames=len(rows), classes=stats)


def by_group(rows, threshold):
    groups = defaultdict(list)
    for row in rows:
        groups[row['group']].append(row)
    return dict(overall=summarize(rows,threshold),
                by_recording={g:summarize(r,threshold) for g,r in groups.items()})


def select_threshold(rows):
    sweep = []
    for threshold in THRESHOLDS:
        summary = summarize(rows, threshold)
        classes = list(summary['classes'].values())
        if any(not c['gt'] for c in classes):
            raise ValueError('Validation must contain both classes')
        sweep.append(dict(threshold=threshold, macro_f1=sum(c['f1'] for c in classes)/2,
                          worst_class_f1=min(c['f1'] for c in classes), **summary))
    best = max(sweep,key=lambda e:(e['macro_f1'],e['worst_class_f1'],e['threshold']))
    return best['threshold'],sweep


def draw_panel(row, predictions, title):
    image = image_at(row)
    for box in (row['predictions'] if predictions else row['boxes']):
        cls,x,y,r,b = map(int,box[:5])
        color = (30,225,255) if cls==0 else (255,200,65)
        cv2.rectangle(image,(x,y),(r-1,b-1),color,2)
        name = NAMES[cls]+(f' {box[-1]:.2f}' if predictions else '')
        size,_ = cv2.getTextSize(name,cv2.FONT_HERSHEY_SIMPLEX,.46,1)
        lx = min(x,max(0,image.shape[1]-size[0]-4))
        ly = max(size[1]+5,y)
        cv2.rectangle(image,(lx,ly-size[1]-5),(lx+size[0]+4,ly),color,-1)
        cv2.putText(image,name,(lx+2,ly-3),cv2.FONT_HERSHEY_SIMPLEX,.46,(20,20,20),1,cv2.LINE_AA)
    panel = cv2.copyMakeBorder(image,26,0,0,0,cv2.BORDER_CONSTANT,value=(35,35,35))
    cv2.putText(panel,title,(8,18),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1,cv2.LINE_AA)
    return panel


def render_current(rows, destination):
    # Pick representative images using the annotations, independently of prediction quality.
    def boxes(row,cls):
        return [b[1:] for b in row['boxes'] if b[0]==cls]
    initial = next((r for r in rows if boxes(r,0) and not boxes(r,1)),None)
    both = [r for r in rows if boxes(r,0) and boxes(r,1)]
    shared = max(both,key=lambda r:max(overlap(y,g) for y in boxes(r,0) for g in boxes(r,1)),default=None)
    alone = [r for r in rows if boxes(r,1) and not boxes(r,0)]
    extended = max(alone,key=lambda r:max((x2-x1)*(y2-y1) for x1,y1,x2,y2 in boxes(r,1)),default=None)
    panels, names = [], {}
    for label,row in [('Initial yellow fruit',initial),('Fruit and jaw in same view',shared),('Extended jaw',extended)]:
        if row is not None:
            pair = [draw_panel(row,pred,label+' | '+('ONNX' if pred else 'ground truth'))
                    for pred in (False,True)]
            panels.append(np.hstack(pair))
            names[label] = row['image']
    if panels:
        ok,data=cv2.imencode('.jpg',np.vstack(panels),[cv2.IMWRITE_JPEG_QUALITY,94])
        if not ok:
            raise OSError(f'Could not encode {destination}')
        data.tofile(destination)
    return names


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--model', type=Path, required=True)
    ap.add_argument('--manifests', nargs='+', required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--current-group', required=True, help='Exact training group for same-scene diagnostics')
    args = ap.parse_args()
    rows = read_manifests(args.manifests)
    val = [r for r in rows if r['split']=='val']
    test = [r for r in rows if r['split']=='test']
    current = [r for r in rows if r['group']==args.current_group]
    if not val or not test or not current or any(r['split']!='train' for r in current):
        ap.error('Requires validation, held-out test, and a training-only current group')
    val = infer(val,SceneDetector(args.model,threshold=min(THRESHOLDS)))
    chosen,sweep = select_threshold(val)
    detector = SceneDetector(args.model,threshold=chosen)
    test = infer(test,detector)
    current = infer(current,detector)
    args.out.mkdir(parents=True,exist_ok=True)
    report = dict(model=str(args.model.resolve()),model_sha256=hashlib.sha256(args.model.read_bytes()).hexdigest(),
                  match_iou=.5, selection='Highest validation macro F1, then worst-class F1, then higher threshold',
                  threshold=chosen, val_sweep=sweep, val=by_group(val,chosen), test=by_group(test,chosen),
                  training_scene_diagnostic=by_group(current,chosen),
                  training_scene_examples=render_current(current,args.out/'current_examples.jpg'))
    (args.out/'evaluation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),
                                          encoding='utf8')
    print(json.dumps(dict(threshold=chosen,test=report['test']['overall'],
                          same_scene=report['training_scene_diagnostic']['overall']),ensure_ascii=False))


if __name__=='__main__':
    main()
