"""Execute one stationary ID1/3/5 pick on RDK X5 via Ethernet PickLink and return JSON."""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import sys
import time

PICK_DIR = Path.home() / 'projects' / 'mango_robot' / 'pick_r31'
if PICK_DIR.is_dir():
    sys.path.insert(0, str(PICK_DIR))

RGB_HEADER = struct.Struct('<QdII')
RGB_SHM = Path('/dev/shm/mango_yolo26_rgb1.bin')


def _wait_post_stop_frame_ts(stopped_at, *, timeout=0.35, shm_path=RGB_SHM, clock=time.monotonic, sleep=time.sleep):
    """Wait briefly for a real RGB-D frame timestamp strictly after stopped_at and <= now."""
    deadline = clock() + timeout
    while clock() < deadline:
        try:
            with Path(shm_path).open('rb') as src:
                raw = src.read(RGB_HEADER.size)
            if len(raw) == RGB_HEADER.size:
                _seq, ts, w, h = RGB_HEADER.unpack(raw)
                now = clock()
                if (w, h) == (640, 480) and stopped_at < ts <= now:
                    return float(ts)
        except (OSError, struct.error):
            pass
        sleep(0.01)
    sleep(0.03)
    now = clock()
    if now > stopped_at:
        return 0.5 * (float(stopped_at) + float(now))
    return float(stopped_at) + 0.005


def eth0_up():
    try:
        out = subprocess.check_output(['ip', '-4', 'addr', 'show', 'eth0'],
                                      text=True, stderr=subprocess.DEVNULL, timeout=2)
        return '192.168.127.10' in out
    except (OSError, subprocess.SubprocessError):
        return False


def scout_active():
    try:
        out = subprocess.check_output(['systemctl', '--user', 'is-active', 'mango-right-k1.service'],
                                      text=True, stderr=subprocess.DEVNULL, timeout=2)
        return out.strip() == 'active'
    except (OSError, subprocess.SubprocessError):
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mark', type=int, required=True, choices=(1, 2))
    parser.add_argument('--stroke', type=float, required=True)
    parser.add_argument('--captured-at', type=float)
    args = parser.parse_args()

    if not 0.0 <= args.stroke <= 200.0:
        print(json.dumps({'ok': False, 'status': 'invalid', 'message': f'伸出量 {args.stroke:.1f} mm 超出 0~200 范围'}))
        return 1
    if not eth0_up():
        print(json.dumps({'ok': False, 'status': 'eth0_offline', 'message': 'X5 与 F407 网口 eth0 未连通，无法下发机械臂抓取'}))
        return 0

    from x5_pick_link import PickError, PickLink

    was_active = scout_active()
    if was_active:
        subprocess.run(['systemctl', '--user', 'stop', 'mango-right-k1.service'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)
        stop_deadline = time.monotonic() + 2.0
        while scout_active() and time.monotonic() < stop_deadline:
            time.sleep(0.05)
        time.sleep(0.05)

    try:
        with PickLink.open() as link:
            motion = link.status(timeout=2.5)
            job = link.request_stop()
            stopped = link.wait_stopped(job, timeout=4.0)
            now_m = time.monotonic()
            if args.captured_at is not None and stopped.received_at < args.captured_at <= now_m:
                captured = float(args.captured_at)
            else:
                captured = _wait_post_stop_frame_ts(stopped.received_at, timeout=0.35)
            link.submit(job, 3, args.mark, round(args.stroke, 1), captured_at=captured)
            result = link.wait_result(job, timeout=28.0)
            ok = result == 'done'
            msg = f'果{args.mark} 伸出 {args.stroke:.1f} mm -> {result}'
            print(json.dumps({'ok': ok, 'status': result, 'message': msg,
                              'board_ms': stopped.board_ms, 'bench_fixed': stopped.bench_fixed}))
            return 0
    except (OSError, TimeoutError, PickError) as exc:
        print(json.dumps({'ok': False, 'status': 'error', 'message': f'X5 抓取下发失败: {exc}'}))
        return 0
    finally:
        if was_active:
            subprocess.run(['systemctl', '--user', 'start', 'mango-right-k1.service'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5)


if __name__ == '__main__':
    sys.exit(main())
