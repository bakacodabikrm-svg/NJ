"""Assemble a deployable RDK OS 3.4.1 release without modifying the live dual-camera project."""
import argparse
import hashlib
import io
from pathlib import Path
import tarfile


HERE = Path(__file__).resolve().parent
ENGINEERING = HERE.parent / '工程'
X5 = ENGINEERING / 'F407_Mango_Logic/x5'
RECORDS = ENGINEERING / '整车调试交接/实测记录/2026-11-27'
MODEL = 'mango_yolo/green_mango_low_edge_20261127.onnx'


def package(output, wheels):
    files = {name: X5 / name for name in (
        'rdk_pick.py', 'row_scout.py', 'x5_pick_link.py', 'wire.py', 'mango_detector.py',
        'observe_pc.py', 'vision.py', 'arm_geometry.py', 'pick_sight.py',
        'right_arm_scout.py', 'depthless_scout.py', 'right_background.py', 'field_preview.py', MODEL)}
    files.update({
        'install.sh': HERE / 'pick_install.sh', 'run.sh': HERE / 'pick_run.sh',
        'eth0.sh': HERE / 'pick_eth0.sh', 'pick_services.sh': HERE / 'pick_services.sh',
        'smoke.py': HERE / 'pick_smoke.py', 'rgbd_preview.cpp': HERE / 'rgbd_preview.cpp',
        'README.md': HERE / 'X5采摘部署.md',
        'factory/calibration_AY4J53100HG.json': HERE / 'yolo26/calibration_AY4J53100HG.json',
        'factory/calibration_AY44C3300NN.json': HERE / 'yolo26/calibration_AY44C3300NN.json',
        'samples/high.jpg': RECORDS / '绿芒果换边随机试验_190002/原始画面/1795777202645.jpg',
        'samples/low.png': RECORDS / '低位果夹取对位_20261127-170148/现场彩色.png',
        'samples/low-native-depth.png': RECORDS / '低位果夹取对位_20261127-170148/现场原始深度.png',
    })
    libs = list(wheels.glob('*.whl'))
    needed = {'onnxruntime', 'numpy', 'coloredlogs', 'flatbuffers', 'protobuf',
              'humanfriendly', 'packaging', 'sympy', 'mpmath'}
    selected = [p for p in libs if p.name.split('-', 1)[0] in needed]
    if {p.name.split('-', 1)[0] for p in selected} != needed:
        raise SystemExit('Missing CPython 3.10 Linux aarch64 wheels; see X5采摘部署.md')
    files.update({'wheels/' + p.name: p for p in selected})
    output.parent.mkdir(parents=True, exist_ok=True)
    partial = output.with_suffix('.partial')
    checksums = []
    with tarfile.open(partial, 'w:gz', compresslevel=3) as archive:
        def add(name, data):
            entry = tarfile.TarInfo('mango_pick/' + name)
            entry.size = len(data)
            entry.mode = 0o755 if name.endswith('.sh') else 0o644
            archive.addfile(entry, io.BytesIO(data))
        for name, path in sorted(files.items()):
            data = path.read_bytes()
            if name.endswith('.sh'):
                data = data.replace(b'\r\n', b'\n')
            add(name, data)
            checksums.append(f'{hashlib.sha256(data).hexdigest()}  {name}\n')
        add('SHA256SUMS', ''.join(checksums).encode('ascii'))
    partial.replace(output)
    print(output, output.stat().st_size, hashlib.sha256(output.read_bytes()).hexdigest())


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--wheels', type=Path, required=True)
    p.add_argument('--output', type=Path, default=HERE / 'releases/mango-pick-r31.5-id5.tar.gz')
    args = p.parse_args()
    package(args.output, args.wheels)
