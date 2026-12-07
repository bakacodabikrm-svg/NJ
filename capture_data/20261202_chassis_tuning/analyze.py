"""Rebuild the December 2 chassis baseline table and figure from saved logs."""
import csv
import itertools
import json
import statistics
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parent


def read_log(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def quantile(values, fraction):
    return round(float(np.quantile(values, fraction)), 2) if values else None


def yaw_from_start(values):
    start = values[0]['yaw_deg']
    return [(row['yaw_deg'] - start + 180) % 360 - 180 for row in values]


def unique_motion(path):
    if not path.exists():
        return []
    by_ms = {}
    for row in read_log(path):
        motion = row.get('latest_motion') or {}
        if motion.get('pose_valid'):
            by_ms[motion['board_ms']] = motion
    return [by_ms[ms] for ms in sorted(by_ms)]


def summarize(path):
    run_id = path.stem
    records = read_log(path)
    first, last = records[0]['at'], records[-1]['at']
    route = records[-1]['chassis']['route']
    goal = route['goal_mm']
    motion = unique_motion(ROOT / 'x5' / f'right-{run_id}.jsonl')
    middle = [row for row in motion if row['phase'] == 'scout' and .1 * goal <= row['s_mm'] <= .9 * goal]
    speeds = [row['v_mm_s'] for row in middle]
    yaw = dict(zip((row['board_ms'] for row in motion), yaw_from_start(motion))) if motion else {}
    load_path = ROOT / 'telemetry' / f'jog-{run_id}.load.jsonl'
    loads = read_log(load_path) if load_path.exists() else []
    no_ridge = []
    for reason, group in itertools.groupby(records, lambda row: row['chassis']['route']['reason']):
        if reason == 'ROW220 WAIT RIDGES':
            wait = list(group)
            no_ridge.append(wait[-1]['at'] - wait[0]['at'])
    steps_ms = [b['board_ms'] - a['board_ms'] for a, b in zip(middle, middle[1:])]
    return dict(
        run_id=run_id, direction='right' if route['direction'] == -1 else 'left',
        state=route['state'], reason=route['reason'], goal_mm=goal, stop_mm=route['s_mm'],
        wheel_error_mm=route['s_mm'] - goal, log_span_s=round(last - first, 2),
        max_contiguous_ridge_wait_s=round(max(no_ridge, default=0), 2),
        motion_samples=len(motion), mid_scout_samples=len(middle),
        median_sample_ms=statistics.median(steps_ms) if steps_ms else None,
        speed_p05_mm_s=quantile(speeds, .05), speed_median_mm_s=quantile(speeds, .5),
        speed_p95_mm_s=quantile(speeds, .95),
        mid_yaw_p95_deg=quantile([abs(yaw[row['board_ms']]) for row in middle], .95),
        run_yaw_peak_deg=round(max(map(abs, yaw.values())), 2) if yaw else None,
        can1_min_mV=min((row['bus_mV'] for row in loads if 'bus_mV' in row), default=None),
        can1_peak_mA=max((row['phase_mA'] for row in loads if 'phase_mA' in row), default=None),
    )


def render():
    windows_font = Path('C:/Windows/Fonts/msyh.ttc')
    if windows_font.is_file():
        font_manager.fontManager.addfont(windows_font)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=windows_font).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    fig, axes = plt.subplots(2, 2, figsize=(12, 7), layout='constrained')
    for ax, run_id, title in zip(axes.flat, ('696679692', '2543074966', '3078496173'),
                                 ('正常完趟', '纠偏与复核', '终点测距等待')):
        samples = unique_motion(ROOT / 'x5' / f'right-{run_id}.jsonl')
        time_s = [(row['board_ms'] - samples[0]['board_ms']) / 1000 for row in samples]
        speed = [row['v_mm_s'] for row in samples]
        ax.plot(time_s, speed, color='#175c75', lw=1.5)
        ax.set(title=f'{title} · {run_id}', xlabel='历时（s）', ylabel='横移速度（mm/s）', ylim=(-20, 455))
        ax.grid(alpha=.22)
        yaw_ax = ax.twinx()
        yaw_ax.plot(time_s, yaw_from_start(samples), color='#ad4c20', lw=1, alpha=.8)
        yaw_ax.set(ylabel='相对航向（°）', ylim=(-8, 8))
        yaw_ax.tick_params(axis='y', colors='#ad4c20')
    t = np.linspace(-.25, 1.5, 176)
    ax = axes.flat[-1]
    ax.step(t, np.where(t < 0, 150, 360), color='#6b7280', where='post', label='R31.33')
    ax.plot(t, np.minimum(320., 150. + 180. * np.maximum(0., t)), color='#175c75', lw=2, label='R31.34')
    ax.set(title='确认净空后的速度上限 · 参数回放', xlabel='相对净空确认时间（s）',
           ylabel='限速（mm/s）', ylim=(120, 390))
    ax.grid(alpha=.22)
    ax.legend(loc='lower right', frameon=False)
    fig.suptitle('12 月 2 日底盘横移基线｜蓝色为里程计速度，橙色为相对航向', fontsize=14)
    fig.savefig(ROOT / 'chassis_baseline.png', dpi=175)
    plt.close(fig)


if __name__ == '__main__':
    rows = [summarize(path) for path in sorted((ROOT / 'telemetry').glob('[0-9]*.jsonl'))]
    with (ROOT / 'metrics.csv').open('w', encoding='utf-8-sig', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    render()
