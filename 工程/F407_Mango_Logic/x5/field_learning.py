"""Reviewed YOLO training and outcome-based evaluation for the wireless field console."""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from datetime import datetime

HERE = Path(__file__).resolve().parent
MODELS = HERE / 'mango_yolo'
ARCHIVE = HERE.parents[1] / '整车调试交接/实测记录/2026-11-27'
DATA = Path(os.getenv('LOCALAPPDATA', Path.home())) / 'MangoRobot/无线采摘工作台'
QUIET = getattr(subprocess, 'CREATE_NO_WINDOW', 0)


def load(path, default=None):
    try:
        return json.loads(path.read_text(encoding='utf-8-sig'))
    except (OSError, ValueError):
        return default


def save(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf8')
    os.replace(tmp, path)


def train_worker(folder, epochs):
    """Runs independently of browser or console restarts."""
    folder = Path(folder)
    args = [sys.executable, '-u', str(MODELS/'train.py'), '--weights',
            str(MODELS/'green_mango_low_edge_20261127.pt'), '--out', str(folder/'fit'),
            '--supplemental', str(folder/'labels.json'), '--epochs', str(epochs)]
    started = time.time()
    env = dict(os.environ, PYTHONUTF8='1', PYTHONUNBUFFERED='1')
    with (folder/'train.log').open('wb') as log:
        child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, env=env, creationflags=QUIET)
        save(folder/'job.json', dict(state='running', started=started, epochs=epochs, pid=child.pid))
        rc = child.wait()
    success = rc == 0 and bool(list((folder/'fit').rglob('best.onnx')))
    state = 'complete' if success else 'cancelled' if (folder/'cancel').exists() else 'failed'
    save(folder/'job.json', dict(state=state, started=started, finished=time.time(), epochs=epochs, code=rc))


class Learning:
    def __init__(self, data=DATA):
        self.root = data
        self.lock = threading.RLock()
        self.outcome_model = self.fit_grasps()

    def fit_grasps(self):
        # Train a smoothed tabular action-value estimate on real, adjudicated picks.
        # Leave other placements and untried actions unknown, and score each attempt once.
        trials = []
        table = load(ARCHIVE/'夹爪区域试验_182211/试验结果.json', {})
        for r in table.get('samples', []):
            xyz = r.get('fruit_center_camera_mm')
            if xyz and isinstance(r.get('detached_confirmed'), bool):
                trials.append((r['source_log'], r['fruit_mark'], xyz[0], r['detached_confirmed']))
        table = load(ARCHIVE/'绿芒果换边随机试验_190002/随机摆位结果.json', {})
        for r in table.get('records', []):
            p = r.get('pose') or {}
            if p.get('fruit_center_camera_mm') and r['outcome'] in ('missed','gripped_and_detached'):
                trials.append((r['source_log'], 1 if p['type']=='high' else 2,
                               p['fruit_center_camera_mm'][0], r['outcome']=='gripped_and_detached'))
        for key,r in load(self.root/'outcomes.json', {}).items():
            if r.get('mark') in (1,2) and isinstance(r.get('camera_x_mm'), (int,float)):
                trials.append((key, r['mark'], r['camera_x_mm'], r['success']))
        groups = {}
        for mark,x,success in {key:(m,x,ok) for key,m,x,ok in trials}.values():
            band = math.floor(x/25)*25
            row = groups.setdefault((mark,band), dict(mark=mark, x_min=band, x_max=band+25, n=0, wins=0))
            row['n'] += 1
            row['wins'] += int(success)
        for r in groups.values():
            r['value'] = round((r['wins']+1)/(r['n']+2), 3)
        return sorted(groups.values(), key=lambda r:(r['mark'],r['x_min']))

    def label_outcome(self, run, target, success):
        if not isinstance(success, bool) or not isinstance(target,dict) or not target.get('id'):
            raise ValueError('请选择实际目标和抓取结果')
        key = f"{int(run)}/{int(target['id'])}"
        with self.lock:
            rows = load(self.root/'outcomes.json', {})
            rows[key] = dict(success=success, mark=target.get('mark'), camera_x_mm=target.get('camera_x'),
                             revised=time.time())
            save(self.root/'outcomes.json', rows)
            self.outcome_model = self.fit_grasps()

    def annotate(self, raw, width, height, boxes):
        if not isinstance(boxes,list) or len(boxes)>30:
            raise ValueError('绿果框数据无效')
        for b in boxes:
            if (not isinstance(b,list) or len(b)!=4 or not all(type(n) is int for n in b) or
                    not (0<=b[0]<b[2]<=width and 0<=b[1]<b[3]<=height)):
                raise ValueError('标注框超出原图')
        key = 'field_' + hashlib.sha256(raw).hexdigest()[:24]
        with self.lock:
            path = self.root/'reviewed'/f'{key}.jpg'
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(raw)
            save(path.with_suffix('.json'), dict(key=key, split='train', source=str(path), boxes=boxes))
        return key

    def latest(self):
        root = self.root/'training'
        return max((p for p in root.glob('*') if p.is_dir()), default=None)

    def start(self, epochs=12):
        if type(epochs) is not int or not 1<=epochs<=80:
            raise ValueError('训练轮次范围为 1 至 80')
        with self.lock:
            latest = self.latest()
            if latest and load(latest/'job.json', {}).get('state') in ('starting','running'):
                raise ValueError('已有训练任务正在运行')
            python = Path(os.environ.get('MANGO_YOLO_PYTHON',
                          str(DATA.parent/'vision-yolo-env/Scripts/python.exe')))
            if not python.is_file():
                raise ValueError('未找到项目已有的 YOLO 训练环境')
            folder = self.root/'training'/datetime.now().strftime('%Y%m%d-%H%M%S-%f')
            folder.mkdir(parents=True)
            base = load(ARCHIVE/'现低果补训_192257/合并补训标注.json', [])
            keys = {(r['split'],r['key']) for r in base}
            for r in load(ARCHIVE/'绿芒果换边随机试验_190002/合并补训标注.json', []):
                key = (r['split'],r['key'])
                if key not in keys:
                    base.append(r)
                    keys.add(key)
            reviewed = [load(p) for p in sorted((self.root/'reviewed').glob('*.json'))]
            save(folder/'labels.json', base + reviewed)
            save(folder/'job.json', dict(state='starting',epochs=epochs,started=time.time()))
            try:
                subprocess.Popen([str(python),str(Path(__file__).resolve()),str(folder),str(epochs)],
                                 creationflags=QUIET)
            except OSError:
                save(folder/'job.json', dict(state='failed',epochs=epochs))
                raise
            return folder.name

    def cancel(self):
        with self.lock:
            folder = self.latest()
            job = load(folder/'job.json', {}) if folder else {}
            if job.get('state')!='running':
                raise ValueError('当前没有可停止的训练')
            import psutil
            proc = psutil.Process(job['pid'])
            if str(folder/'fit') not in proc.cmdline():
                raise ValueError('训练进程已结束')
            (folder/'cancel').touch()
            proc.terminate()

    def snapshot(self):
        folder = self.latest()
        job = load(folder/'job.json', {}) if folder else {}
        path = folder/'fit/green_mango/results.csv' if folder else None
        curve = []
        if path and path.is_file():
            try:
                with path.open(encoding='utf8') as f:
                    for r in csv.DictReader(f):
                        r = {k.strip():v for k,v in r.items()}
                        curve.append(dict(epoch=int(r['epoch']),map50=float(r['metrics/mAP50(B)']),
                                          recall=float(r['metrics/recall(B)']),loss=float(r['train/box_loss'])))
            except (ValueError,KeyError,TypeError,OSError):
                pass  # an epoch may be being appended
        tail = ''
        if folder and (folder/'train.log').is_file():
            with (folder/'train.log').open('rb') as f:
                f.seek(max(0,f.seek(0,2)-1800))
                tail = f.read().decode('utf8','replace').strip()
        return dict(job=job, curve=curve, log=tail, folder=str(folder) if folder else None,
                    reviewed=len(list((self.root/'reviewed').glob('*.json'))), grasps=self.outcome_model)


if __name__=='__main__':
    train_worker(sys.argv[1], int(sys.argv[2]))
