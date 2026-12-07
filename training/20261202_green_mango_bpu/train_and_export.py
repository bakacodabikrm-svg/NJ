"""Build combined full-frame green_mango dataset, train on RTX 3060 GPU, and export 384x288 ONNX + BPU calibration."""
import json
import shutil
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import torch
import yaml
from ultralytics import YOLO, settings


ROOT = Path(r"D:\NJ")
ANN_PATH = ROOT / r"工程\F407_Mango_Logic\x5\mango_yolo\annotations.json"
SCENE_DS = ROOT / r"training\20261201_yolo26_scene\dataset"
BASE_WEIGHTS = ROOT / r"工程\F407_Mango_Logic\x5\mango_yolo\green_mango_low_edge_20261127.pt"
OUT_DIR = ROOT / r"training\20261202_green_mango_bpu"
DS_DIR = OUT_DIR / "dataset"
BPU_DIR = OUT_DIR / "bpu"
CAL_DIR = BPU_DIR / "calibration_rgb_f32"
W_IN, H_IN = 384, 288


def save_example(dataset: Path, split: str, name: str, image: np.ndarray, boxes):
    images = dataset / "images" / split
    labels = dataset / "labels" / split
    images.mkdir(parents=True, exist_ok=True)
    labels.mkdir(parents=True, exist_ok=True)
    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 96])
    if not ok:
        raise ValueError(f"Could not encode {name}")
    encoded.tofile(images / f"{name}.jpg")
    h, w = image.shape[:2]
    lines = []
    for x, y, r, b in boxes:
        if not (0 <= x < r <= w and 0 <= y < b <= h):
            raise ValueError(f"Invalid box in {name}: {(x, y, r, b)}")
        vals = [(x + r) / (2 * w), (y + b) / (2 * h), (r - x) / w, (b - y) / h]
        lines.append("0 " + " ".join(f"{v:.7f}" for v in vals))
    (labels / f"{name}.txt").write_text("\n".join(lines), encoding="ascii")


def crop_boxes(boxes, crop):
    x, y, r, b = crop
    clipped = []
    for left, top, right, bottom in boxes:
        a, c, d, e = max(x, left), max(y, top), min(r, right), min(b, bottom)
        if a < d and c < e:
            clipped.append((a - x, c - y, d - x, e - y))
    return clipped


def build_combined_dataset():
    if DS_DIR.exists():
        shutil.rmtree(DS_DIR)
    for split in ("train", "val", "test"):
        (DS_DIR / "images" / split).mkdir(parents=True, exist_ok=True)
        (DS_DIR / "labels" / split).mkdir(parents=True, exist_ok=True)

    counts = {"train": 0, "val": 0, "test": 0}
    scene_full = []

    records = json.loads(ANN_PATH.read_text(encoding="utf-8"))
    for row in records:
        image = cv2.imdecode(np.fromfile(ROOT / row["source"], np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"Cannot read {row['source']}")
        split, name = row["split"], row["key"]
        boxes = row["boxes"] if "boxes" in row else ([row["box"]] if row.get("box") else [])
        save_example(DS_DIR, split, name, image, boxes)
        counts[split] += 1
        if "background_crop_xyxy" in row:
            x, y, r, b = row["background_crop_xyxy"]
            save_example(DS_DIR, split, name + "_background", image[y:b, x:r], crop_boxes(boxes, (x, y, r, b)))
            counts[split] += 1
        if "positive_crop_xyxy" in row:
            x, y, r, b = row["positive_crop_xyxy"]
            save_example(DS_DIR, split, name + "_crop", image[y:b, x:r], crop_boxes(boxes, (x, y, r, b)))
            counts[split] += 1

    for split in ("train", "val", "test"):
        for img_path in sorted((SCENE_DS / "images" / split).glob("*.jpg")):
            if "_tight_" in img_path.stem:
                continue
            key = f"scene_{img_path.stem}"
            lbl_path = SCENE_DS / "labels" / split / f"{img_path.stem}.txt"
            kept_lines = []
            if lbl_path.is_file():
                for line in lbl_path.read_text(encoding="ascii").splitlines():
                    parts = line.strip().split()
                    if parts and parts[0] == "0":
                        kept_lines.append(line.strip())
            shutil.copy2(img_path, DS_DIR / "images" / split / f"{key}.jpg")
            (DS_DIR / "labels" / split / f"{key}.txt").write_text("\n".join(kept_lines), encoding="ascii")
            counts[split] += 1
            if split in ("train", "val"):
                scene_full.append(DS_DIR / "images" / split / f"{key}.jpg")

    data_yaml = DS_DIR / "data.yaml"
    data_yaml.write_text(
        yaml.safe_dump(
            dict(
                path=DS_DIR.resolve().as_posix(),
                train="images/train",
                val="images/val",
                test="images/test",
                names={0: "green_mango"},
            )
        ),
        encoding="utf-8",
    )
    print("Combined dataset counts:", counts, "scene full frames:", len(scene_full))
    return data_yaml, scene_full


def make_letterbox_rgb_f32(bgr: np.ndarray, scale_bright: float = 1.0) -> np.ndarray:
    if scale_bright != 1.0:
        bgr = np.clip(bgr.astype(np.float32) * scale_bright, 0, 255).astype(np.uint8)
    rh, rw = bgr.shape[:2]
    scale = min(W_IN / rw, H_IN / rh)
    nw, nh = round(rw * scale), round(rh * scale)
    lx, ty = (W_IN - nw) // 2, (H_IN - nh) // 2
    canvas = np.full((H_IN, W_IN, 3), 114, dtype=np.uint8)
    canvas[ty : ty + nh, lx : lx + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    rgb_chw = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32)
    return np.ascontiguousarray(rgb_chw)


def generate_calibration(scene_full):
    if CAL_DIR.exists():
        shutil.rmtree(CAL_DIR)
    CAL_DIR.mkdir(parents=True, exist_ok=True)
    # Collect full frames from both datasets (skip _background / _crop for calibration so aspect matches live 4:3/16:9)
    ann_full = [
        p
        for sp in ("train", "val")
        for p in sorted((DS_DIR / "images" / sp).glob("*.jpg"))
        if not p.stem.startswith("scene_") and not p.stem.endswith("_background") and not p.stem.endswith("_crop")
    ]
    selected = []
    # Prioritize all scene full frames + diverse frames from annotations.json up to 54 base + 10 dim = 64
    selected.extend(scene_full)
    step = max(1, len(ann_full) // max(1, 54 - len(selected)))
    selected.extend(ann_full[::step][: max(0, 54 - len(selected))])
    selected = selected[:54]

    count = 0
    for idx, p in enumerate(selected):
        bgr = cv2.imdecode(np.fromfile(p, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        arr = make_letterbox_rgb_f32(bgr, 1.0)
        arr.tofile(CAL_DIR / f"cal_{idx:03d}_{p.stem}.rgbchw")
        count += 1
    # Add 10 darkened 0.6x samples for dim/night robustness
    for idx, p in enumerate(selected[:10]):
        bgr = cv2.imdecode(np.fromfile(p, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            continue
        arr = make_letterbox_rgb_f32(bgr, 0.6)
        arr.tofile(CAL_DIR / f"cal_dim_{idx:03d}_{p.stem}.rgbchw")
        count += 1
    print(f"Generated {count} float32 RGB calibration files in {CAL_DIR}")


def write_bpu_config(onnx_name: str):
    cfg = {
        "model_parameters": {
            "onnx_model": onnx_name,
            "march": "bayes-e",
            "layer_out_dump": False,
            "working_dir": "compiled",
            "output_model_file_prefix": "green_mango_v2_bayese_384x288_nv12",
        },
        "input_parameters": {
            "input_name": "images",
            "input_type_rt": "nv12",
            "input_type_train": "rgb",
            "input_layout_train": "NCHW",
            "norm_type": "data_scale",
            "scale_value": 0.00392156862745098,
        },
        "calibration_parameters": {
            "cal_data_dir": "calibration_rgb_f32",
            "cal_data_type": "float32",
            "calibration_type": "default",
        },
        "compiler_parameters": {
            "jobs": 4,
            "compile_mode": "latency",
            "debug": False,
            "optimize_level": "O2",
        },
    }
    (BPU_DIR / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    BPU_DIR.mkdir(parents=True, exist_ok=True)
    data_yaml, scene_full = build_combined_dataset()

    settings.update(dict(sync=False, wandb=False, comet=False, clearml=False, mlflow=False))
    torch.set_num_threads(4)
    model = YOLO(str(BASE_WEIGHTS))
    model.train(
        data=str(data_yaml.resolve()),
        imgsz=384,
        epochs=50,
        batch=16,
        device=0,
        workers=0,
        project=str(OUT_DIR.resolve()),
        name="green_mango_v2",
        exist_ok=True,
        optimizer="AdamW",
        lr0=0.001,
        patience=15,
        mosaic=0.65,
        close_mosaic=8,
        degrees=10,
        translate=0.18,
        scale=0.40,
        fliplr=0.5,
        hsv_h=0.015,
        hsv_s=0.55,
        hsv_v=0.55,
        seed=42,
        plots=False,
        amp=False,
        cache="ram",
        verbose=False,
    )

    best_pt = Path(model.trainer.best)
    best = YOLO(str(best_pt))
    test = best.val(data=str(data_yaml.resolve()), split="test", imgsz=384, device=0, workers=0, plots=False, verbose=False)
    res = test.box.class_result(0)
    metrics = dict(precision=float(res[0]), recall=float(res[1]), map50=float(res[2]), map50_95=float(res[3]))
    (OUT_DIR / "test_metrics.json").write_text(json.dumps(metrics, indent=2) + "\n", encoding="utf-8")
    print("TEST METRICS:", json.dumps(metrics))

    onnx_out = best.export(format="onnx", imgsz=(H_IN, W_IN), opset=11, simplify=False, dynamic=False)
    target_onnx = BPU_DIR / "green_mango_v2_384x288_opset11.onnx"
    shutil.copy2(onnx_out, target_onnx)

    sess = ort.InferenceSession(str(target_onnx), providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]
    out = sess.get_outputs()[0]
    print(f"ONNX verified: input={inp.name} {inp.shape}, output={out.name} {out.shape}")
    assert tuple(inp.shape) == (1, 3, H_IN, W_IN), inp.shape
    assert len(out.shape) == 3 and tuple(out.shape[:2]) == (1, 5), out.shape

    generate_calibration(scene_full)
    write_bpu_config(target_onnx.name)
    print("STEP 1 COMPLETE")


if __name__ == "__main__":
    main()
