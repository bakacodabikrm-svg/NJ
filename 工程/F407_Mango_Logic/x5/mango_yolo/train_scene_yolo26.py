"""Build the three-class scene dataset and export fixed-size YOLO26n models."""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import yaml


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
NAMES = {0: 'green_mango', 1: 'yellow_mango', 2: 'green_tree'}
EXPORT_SHAPES = ((224, 384), (192, 320), (160, 288))


def write_sample(dest, split, key, image, boxes):
    images, labels = (dest/part/split for part in ('images', 'labels'))
    height, width = image.shape[:2]
    lines = []
    for cls, x1, y1, x2, y2 in boxes:
        if cls not in NAMES or not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError(f'Invalid box {key}: {(cls, x1, y1, x2, y2)}')
        xywh = ((x1+x2)/(2*width), (y1+y2)/(2*height), (x2-x1)/width, (y2-y1)/height)
        lines.append(f'{cls} '+' '.join(f'{value:.7f}' for value in xywh))
    success, jpg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
    if not success:
        raise ValueError(f'Cannot encode {key}')
    jpg.tofile(images/f'{key}.jpg')
    (labels/f'{key}.txt').write_text('\n'.join(lines), encoding='ascii')


def build_dataset(manifest_path, dest):
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    dest.mkdir(parents=True, exist_ok=False)
    for split in ('train', 'val', 'test'):
        for kind in ('images', 'labels'):
            (dest/kind/split).mkdir(parents=True)
    provenance = []
    seen = set()
    for clip in manifest['clips']:
        source = ROOT/clip['video']
        if source in seen:
            raise ValueError(f'Recording appears in multiple groups: {source}')
        seen.add(source)
        video = cv2.VideoCapture(str(source))
        try:
            for index, annotations in sorted(clip['frames'].items(), key=lambda item: int(item[0])):
                video.set(cv2.CAP_PROP_POS_FRAMES, int(index))
                ok, image = video.read()
                if not ok or image.shape[:2] != (480, 640):
                    raise ValueError(f'Unavailable 640×480 source frame {source}#{index}')
                key = f"{clip['id']}_{int(index):03d}"
                boxes = [(cls, *(v*2 for v in box)) for cls, *box in annotations]
                write_sample(dest, clip['split'], key, image[60:420], boxes)
                provenance.append((clip['split'], key, clip['video'], index, 'full_frame', len(boxes)))
        finally:
            video.release()

    if manifest.get('archived_green_crops'):
        archived = json.loads((HERE/'annotations.json').read_text(encoding='utf-8'))
        # Older images label green fruit only. A tight crop keeps other scene objects out of its supervision.
        for row in archived:
            if row['split'] != 'train':
                continue
            boxes = row.get('boxes', [row['box']] if row.get('box') else [])
            if not boxes:
                continue
            image = cv2.imdecode(np.fromfile(ROOT/row['source'], dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError(f"Cannot read historical image {row['source']}")
            for i, (x1, y1, x2, y2) in enumerate(boxes):
                key = f"{row['key']}_tight_{i}"
                margin = max(1, round(min(x2-x1, y2-y1)*.06))
                left, top = max(0, x1-margin), max(0, y1-margin)
                right, bottom = min(image.shape[1], x2+margin), min(image.shape[0], y2+margin)
                crop = image[top:bottom, left:right]
                write_sample(dest, 'train', key, crop, [(0, x1-left, y1-top, x2-left, y2-top)])
                provenance.append(('train', key, row['source'], '', 'green_fruit_crop', 1))

    with (dest/'sources.csv').open('w', encoding='utf-8-sig', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('split', 'image_key', 'source', 'video_frame', 'kind', 'boxes'))
        writer.writerows(provenance)
    config = dest/'data.yaml'
    config.write_text(yaml.safe_dump(dict(path=dest.resolve().as_posix(), names=NAMES,
                                          train='images/train', val='images/val', test='images/test')),
                      encoding='utf-8')
    return config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--weights', type=Path)
    parser.add_argument('--device', default='0')
    parser.add_argument('--epochs', type=int, default=45)
    parser.add_argument('--prepare-only', action='store_true')
    args = parser.parse_args()
    config = args.out/'dataset'/'data.yaml'
    if not config.is_file():
        config = build_dataset(args.manifest, config.parent)
    if args.prepare_only:
        print(config)
        return
    if args.weights is None:
        parser.error('--weights is required for training')

    import torch
    from ultralytics import YOLO, settings

    settings.update(dict(sync=False, wandb=False, comet=False, clearml=False, mlflow=False))
    torch.set_num_threads(4)
    model = YOLO(str(args.weights.resolve()))
    model.train(data=str(config.resolve()), imgsz=384, epochs=args.epochs, batch=12,
                device=args.device, workers=0, project=str(args.out.resolve()), name='yolo26n_scene',
                optimizer='AdamW', lr0=.002, patience=12, mosaic=.65, close_mosaic=8,
                degrees=8, translate=.12, scale=.35, fliplr=.5, hsv_h=.008,
                seed=42, plots=False, amp=False, cache='ram', verbose=False)
    best = YOLO(str(model.trainer.best))
    test = best.val(data=str(config.resolve()), split='test', imgsz=384,
                    device=args.device, workers=0, plots=False, verbose=False)
    evaluation = {
        name: dict(map50=float(test.box.class_result(i)[2]), map50_95=float(test.box.class_result(i)[3]))
        for i, name in NAMES.items()
    }
    (args.out/'test_metrics.json').write_text(json.dumps(evaluation, indent=2)+'\n', encoding='utf-8')
    for height, width in EXPORT_SHAPES:
        artifact = best.export(format='onnx', imgsz=(height, width), opset=13, simplify=False,
                               dynamic=False, end2end=False)
        Path(artifact).replace(args.out/f'yolo26n_scene_raw_{width}x{height}.onnx')


if __name__ == '__main__':
    main()
