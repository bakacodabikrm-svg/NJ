"""Train the preview-only yellow mango and gripper detector on reviewed vehicle images."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

from PIL import Image
import yaml


NAMES = {0: 'yellow_mango', 1: 'gripper'}


def prepare(manifests, destination):
    destination.mkdir(parents=True, exist_ok=False)
    seen, groups, counts = set(), {}, {}
    for manifest in manifests:
        for row in json.loads(manifest.read_text(encoding='utf-8-sig')):
            path, group, split = Path(row['image']), row['group'], row['split']
            if split not in ('train', 'val', 'test') or groups.setdefault(group, split) != split:
                raise ValueError(f'Invalid split for recording {group}')
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest in seen:
                raise ValueError(f'Duplicate source image {path}')
            seen.add(digest)
            images, labels = (destination / part / split for part in ('images', 'labels'))
            images.mkdir(parents=True, exist_ok=True)
            labels.mkdir(parents=True, exist_ok=True)
            with Image.open(path) as image:
                w, h = image.size
            lines = []
            totals = counts.setdefault(split, {'frames': 0, **{name: 0 for name in NAMES.values()}})
            totals['frames'] += 1
            for cls, left, top, right, bottom in row['boxes']:
                if cls not in NAMES or not (0 <= left < right <= w and 0 <= top < bottom <= h):
                    raise ValueError(f'Invalid annotation in {path}')
                coords = ((left+right)/(2*w), (top+bottom)/(2*h), (right-left)/w, (bottom-top)/h)
                lines.append(f'{cls} ' + ' '.join(f'{v:.7f}' for v in coords))
                totals[NAMES[cls]] += 1
            shutil.copyfile(path, images / (digest[:20] + path.suffix.lower()))
            (labels / (digest[:20] + '.txt')).write_text('\n'.join(lines), encoding='ascii')
    for split in ('train', 'val', 'test'):
        if not all(counts.get(split, {}).get(name) for name in NAMES.values()):
            raise ValueError(f'Both classes need reviewed examples in {split}')
    config = destination / 'data.yaml'
    config.write_text(yaml.safe_dump(dict(path=destination.resolve().as_posix(), names=NAMES,
        train='images/train', val='images/val', test='images/test')), encoding='utf8')
    (destination / 'counts.json').write_text(json.dumps(counts, indent=2), encoding='utf8')
    return config


def main():
    from ultralytics import YOLO, settings
    import torch
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--annotations', type=Path, nargs='+', required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--init', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=65)
    args = parser.parse_args()
    config = prepare(args.annotations, args.out / 'dataset')
    torch.set_num_threads(6)
    settings.update(dict(sync=False, wandb=False, comet=False, clearml=False, mlflow=False))
    model = YOLO(str(args.init))
    model.train(data=str(config.resolve()), imgsz=384, epochs=args.epochs, batch=8, device='cpu',
                workers=0, project=str(args.out.resolve()), name='yellow_mango_gripper',
                optimizer='AdamW', lr0=.002, freeze=6, patience=20, mosaic=.65, close_mosaic=8,
                degrees=9, translate=.18, scale=.38, fliplr=.5, hsv_h=.012, hsv_v=.3,
                seed=42, plots=False, amp=False, cache='ram', verbose=False)
    best = YOLO(str(model.trainer.best))
    print(best.export(format='onnx', imgsz=384, opset=13, simplify=False, dynamic=False, nms=False))


if __name__ == '__main__':
    main()
