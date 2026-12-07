"""Rebuild the reviewed dataset from the vehicle recordings and fine-tune YOLOv8n."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


def save_example(dataset, split, name, image, boxes):
    images = dataset / 'images' / split
    labels = dataset / 'labels' / split
    for path in (images, labels):
        path.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 96])
    if not ok:
        raise ValueError(f'Could not encode {name}')
    encoded.tofile(images / (name+'.jpg'))
    lines = []
    h,w = image.shape[:2]
    for box in boxes:
        x,y,r,b = box
        if not (0 <= x < r <= w and 0 <= y < b <= h):
            raise ValueError(f'Invalid box in {name}')
        values = [(x+r)/(2*w), (y+b)/(2*h), (r-x)/w, (b-y)/h]
        lines.append('0 ' + ' '.join(f'{v:.7f}' for v in values))
    (labels / (name+'.txt')).write_text('\n'.join(lines), encoding='ascii')


def crop_boxes(boxes, crop):
    x,y,r,b = crop
    clipped = []
    for left,top,right,bottom in boxes:
        a,c,d,e = max(x,left),max(y,top),min(r,right),min(b,bottom)
        if a < d and c < e:
            clipped.append((a-x,c-y,d-x,e-y))
    return clipped


def build_dataset(destination, supplemental=None):
    here = Path(__file__).resolve().parent
    root = here.parents[3]
    destination.mkdir(parents=True, exist_ok=False)
    records = json.loads((here/'annotations.json').read_text(encoding='utf8'))
    if supplemental:
        records.extend(json.loads(supplemental.read_text(encoding='utf-8-sig')))
    if len({(r['split'],r['key']) for r in records}) != len(records):
        raise ValueError('Duplicate split and image key')
    for row in records:
        image = cv2.imdecode(np.fromfile(root/row['source'], np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"Cannot read {row['source']}")
        split, name = row['split'], row['key']
        boxes = row['boxes'] if 'boxes' in row else ([row['box']] if row['box'] else [])
        save_example(destination, split, name, image, boxes)
        if 'background_crop_xyxy' in row:
            x,y,r,b = row['background_crop_xyxy']
            save_example(destination, split, name+'_background', image[y:b,x:r], crop_boxes(boxes,(x,y,r,b)))
        if 'positive_crop_xyxy' in row:
            x,y,r,b = row['positive_crop_xyxy']
            save_example(destination, split, name+'_crop', image[y:b,x:r],
                         crop_boxes(boxes,(x,y,r,b)))
    config = destination/'data.yaml'
    config.write_text(yaml.safe_dump(dict(path=destination.resolve().as_posix(),
                                          train='images/train', val='images/val', test='images/test',
                                          names={0:'green_mango'})), encoding='utf8')
    return config


def main():
    from ultralytics import YOLO, settings
    import torch
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path, help='new training output directory')
    parser.add_argument('--weights', type=Path, required=True, help='initial YOLOv8n weights')
    parser.add_argument('--device', default='cpu')
    parser.add_argument('--supplemental', type=Path, help='additional reviewed annotations by recording')
    parser.add_argument('--epochs', type=int, default=32)
    args = parser.parse_args()
    config = build_dataset(args.out/'dataset',args.supplemental)
    torch.set_num_threads(6)
    settings.update(dict(sync=False, wandb=False, comet=False, clearml=False, mlflow=False))
    model = YOLO(str(args.weights))
    model.train(data=str(config.resolve()), epochs=args.epochs, imgsz=384, batch=8, workers=0,
                device=args.device, project=str(args.out.resolve()), name='green_mango',
                optimizer='AdamW', lr0=.0015, freeze=8, patience=10, mosaic=.65,
                close_mosaic=5, degrees=12, translate=.22, scale=.4, fliplr=.5, hsv_h=.018,
                hsv_v=.35, seed=42, plots=False, amp=False, cache='ram', verbose=False)
    best = YOLO(str(model.trainer.best))
    best.val(data=str(config.resolve()), split='test', imgsz=384, device=args.device, workers=0)
    best.export(format='onnx', imgsz=384, opset=13, simplify=False, dynamic=False)


if __name__ == '__main__':
    main()
