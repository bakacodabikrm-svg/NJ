"""Run three-class YOLO26n on the X5's existing right RGB stream."""
import argparse
from collections import Counter, deque
import json
from pathlib import Path
import struct
import time

import cv2
import numpy as np


CLASSES = ('green_mango', 'yellow_mango', 'green_tree')
COLORS = ((50, 190, 60), (0, 205, 255), (230, 190, 35))
RGB_HEADER = struct.Struct('<QdII')


class SceneDetector:
    def __init__(self, model, threads, confidence=.3):
        self.confidence = confidence
        self.backend = 'bpu' if model.suffix == '.bin' else 'cpu'
        if self.backend == 'bpu':
            self.open_bpu(model)
        else:
            self.open_cpu(model, threads)
        self.canvas = np.empty((self.height, self.width, 3), dtype=np.uint8)

    def open_cpu(self, model, threads):
        import onnxruntime as ort

        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')
        self.session = ort.InferenceSession(str(model), sess_options=options,
                                            providers=['CPUExecutionProvider'])
        [source] = self.session.get_inputs()
        [target] = self.session.get_outputs()
        self.raw_head = len(target.shape) == 3 and target.shape[1] == 4+len(CLASSES)
        if (len(source.shape) != 4 or source.shape[:2] != [1, 3] or len(target.shape) != 3
                or not (self.raw_head or target.shape[-1] == 6)):
            raise ValueError('Expected a fixed-size three-class YOLO26n model')
        self.height, self.width = source.shape[2:]
        self.source = source.name
        self.target = target.name
        self.tensor = np.empty((1, 3, self.height, self.width), dtype=np.float32)

    def open_bpu(self, model):
        from hobot_dnn import pyeasy_dnn

        [self.model] = pyeasy_dnn.load(str(model))
        [source] = self.model.inputs
        [target] = self.model.outputs
        shape = source.properties.shape
        if len(shape) != 4 or shape[0] != 1:
            raise ValueError(f'Unexpected BPU input shape {shape}')
        if shape[1] == 3:
            self.height, self.width = shape[2:]
        else:
            self.height, self.width = shape[1:3]
        shape = target.properties.shape
        if (len(shape) not in (3, 4) or shape[0] != 1 or shape[1] != 4+len(CLASSES)
                or (len(shape) == 4 and shape[3] != 1)):
            raise ValueError('Expected a raw three-class YOLO26n BPU output')
        self.raw_head = True
        self.tensor = np.empty(self.height*self.width*3//2, dtype=np.uint8)

    def forward(self):
        if self.backend == 'bpu':
            i420 = cv2.cvtColor(self.canvas, cv2.COLOR_BGR2YUV_I420).ravel()
            luma = self.height*self.width
            chroma = luma//4
            self.tensor[:luma] = i420[:luma]
            self.tensor[luma::2] = i420[luma:luma+chroma]
            self.tensor[luma+1::2] = i420[luma+chroma:]
            [output] = self.model.forward(self.tensor)
            if output.buffer.dtype != np.float32:
                raise ValueError('The BPU detector output must be dequantized float32')
            return output.buffer.reshape(1, 4+len(CLASSES), -1)
        np.multiply(self.canvas[:, :, ::-1].transpose(2, 0, 1), np.float32(1/255.), out=self.tensor[0])
        [output] = self.session.run([self.target], {self.source: self.tensor})
        return output

    def detect(self, bgr):
        height, width = bgr.shape[:2]
        scale = min(self.width/width, self.height/height)
        w, h = round(width*scale), round(height*scale)
        x, y = (self.width-w)//2, (self.height-h)//2
        self.canvas.fill(114)
        self.canvas[y:y+h, x:x+w] = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_LINEAR)
        prediction = self.forward()
        detections = []
        rows = self.suppress(prediction[0]) if self.raw_head else prediction[0]
        rows = rows[(rows[:, 4] >= self.confidence) & np.isfinite(rows).all(axis=1)]
        for x1, y1, x2, y2, score, cls in rows:
            label = int(cls)
            if not 0 <= label < len(CLASSES):
                raise ValueError('Unexpected class ID for the scene model')
            left = max(0, min(width, round((x1-x)*width/w)))
            right = max(0, min(width, round((x2-x)*width/w)))
            top = max(0, min(height, round((y1-y)*height/h)))
            bottom = max(0, min(height, round((y2-y)*height/h)))
            if left < right and top < bottom:
                detections.append(dict(class_id=label, name=CLASSES[label], score=round(float(score), 4),
                                       box=[left, top, right, bottom]))
        return detections

    def suppress(self, output):
        boxes, scores = output[:4].T, output[4:].T
        labels = np.argmax(scores, axis=1)
        confidence = scores[np.arange(len(boxes)), labels]
        rows = []
        for cls in range(len(CLASSES)):
            mask = (labels == cls) & (confidence >= self.confidence) & np.isfinite(boxes).all(axis=1)
            xywh = boxes[mask].copy()
            xywh[:, :2] -= xywh[:, 2:]/2
            strength = confidence[mask]
            keep = cv2.dnn.NMSBoxes(xywh.tolist(), strength.tolist(), self.confidence, .5)
            for index in np.asarray(keep).ravel():
                x, y, w, h = xywh[index]
                rows.append((x, y, x+w, y+h, strength[index], cls))
        return np.asarray(rows, dtype=np.float32).reshape(-1, 6)


def read_rgb(path, previous):
    try:
        with path.open('rb') as source:
            seq, timestamp, width, height = RGB_HEADER.unpack(source.read(RGB_HEADER.size))
            if ((seq, timestamp) == previous or (width, height) != (640, 480)
                    or not 0 <= time.monotonic()-timestamp <= .25):
                return None
            data = source.read(width*height*3+1)
    except (OSError, struct.error):
        return None
    if len(data) != width*height*3:
        return None
    image = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3)
    return (seq, timestamp), image[60:420]


def draw(image, detections):
    preview = image.copy()
    for d in detections:
        x1, y1, x2, y2 = d['box']
        color = COLORS[d['class_id']]
        cv2.rectangle(preview, (x1, y1), (x2-1, y2-1), color, 2)
        cv2.putText(preview, f"{d['name']} {d['score']:.2f}", (x1+3, max(17, y1-4)),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, color, 2, cv2.LINE_AA)
    return preview


def atomic_write(path, payload):
    tmp = path.with_suffix(path.suffix+'.tmp')
    tmp.write_bytes(payload)
    tmp.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    parser.add_argument('--rgb', type=Path, default=Path('/dev/shm/mango_yolo26_rgb1.bin'))
    parser.add_argument('--output', type=Path, default=Path('/dev/shm/mango_scene_yolo26'))
    parser.add_argument('--threads', type=int, default=2, choices=(1, 2, 3, 4))
    parser.add_argument('--confidence', type=float, default=.3)
    parser.add_argument('--seconds', type=float, help='stop after this many seconds; default runs continuously')
    args = parser.parse_args()
    if not 0 < args.confidence < 1 or (args.seconds is not None and args.seconds <= 0):
        parser.error('expected confidence in (0, 1) and a positive run time')

    cv2.setNumThreads(1)
    detector = SceneDetector(args.model, args.threads, args.confidence)
    args.output.mkdir(parents=True, exist_ok=True)
    identity = None
    next_preview = 0.
    first = last = None
    count = 0
    latency = deque(maxlen=512)
    frame_age = deque(maxlen=512)
    recent_frames = deque(maxlen=120)
    classes = Counter()
    begin = time.monotonic()
    while args.seconds is None or time.monotonic()-begin < args.seconds:
        sample = read_rgb(args.rgb, identity)
        if sample is None:
            time.sleep(.004)
            continue
        identity, image = sample
        started = time.monotonic()
        detections = detector.detect(image)
        finished = time.monotonic()
        count += 1
        recent_frames.append(finished)
        if count > 5:
            if first is None:
                first = finished
            last = finished
            latency.append((finished-started)*1000)
            frame_age.append((finished-identity[1])*1000)
            classes.update(d['name'] for d in detections)
        if finished >= next_preview:
            ok, jpg = cv2.imencode('.jpg', draw(image, detections), [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                atomic_write(args.output/'latest.jpg', jpg.tobytes())
            next_preview = finished+.25
        observed_fps = ((len(recent_frames)-1)/(recent_frames[-1]-recent_frames[0])
                        if len(recent_frames) >= 2 else 0.)
        status = dict(model=args.model.name, backend=detector.backend, sequence=identity[0],
                      captured_monotonic_s=identity[1], detection_fps=round(observed_fps, 2),
                      detections=detections, latency_ms=round((finished-started)*1000, 2),
                      frame_age_ms=round((finished-identity[1])*1000, 2))
        atomic_write(args.output/'latest.json', json.dumps(status).encode('ascii'))
    if first is None or first == last:
        raise RuntimeError('No fresh camera frames for a throughput measurement')
    result = dict(model=args.model.name, backend=detector.backend, threads=args.threads, frames=count-5,
                  detection_fps=round((count-6)/(last-first), 2),
                  detect_ms_p50=round(float(np.median(latency)), 2),
                  detect_ms_p95=round(float(np.percentile(latency, 95)), 2),
                  frame_age_ms_p95=round(float(np.percentile(frame_age, 95)), 2),
                  boxes_by_class=classes)
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
