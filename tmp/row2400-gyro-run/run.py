import json
import queue
from pathlib import Path
import re
import subprocess
import threading
import time

import serial

root = Path(__file__).parent
ssh = [r'C:\Windows\System32\OpenSSH\ssh.exe', '-T', '-o', 'BatchMode=yes',
       '-o', 'ConnectTimeout=6', 'rdk-x5', 'bash -s']
ready = re.compile(r'(?:ARC110 READY IDLE|ROW220 DONE|ROW220 STOPPED)')
zero = re.compile(r'BASEWHEELS .*?rpm=0/0/0/0(?:\s|$)')
run_status = re.compile(r'ROW220 (\w+) run=(\d+) phase=(\d+) dir=(-?\d+) s=(-?\d+) goal=(\d+) target=(\d+) why=(.*?) mode=RIDGES .*?raw_mm=(-?\d+) scale_milli=(\d+)')


def receive(conn, seconds, log):
    end = time.monotonic() + seconds
    raw = bytearray()
    while time.monotonic() < end:
        raw += conn.read(conn.in_waiting or 1)
    value = raw.decode('ascii', 'replace').replace('\r', '')
    if value:
        log.write(value)
        log.flush()
    return value


def send(conn, text):
    conn.write(b'\r\n' + text.encode('ascii') + b'\r\n')
    conn.flush()


def preflight(conn, log):
    data = ''
    for _ in range(5):
        send(conn, 'status')
        data += receive(conn, .22, log)
        send(conn, 'row220 can')
        data += receive(conn, .28, log)
        if ready.search(data) and zero.search(data) and 'BASEFAULT none' in data and 'R31.39' in data:
            break
    else:
        raise RuntimeError('Unable to confirm R31.39 idle and all four wheels at zero speed')
    send(conn, 'row220 lasers')
    data += receive(conn, .3, log)
    return data


def read_ssh(process, events, log):
    for line in process.stdout:
        log.write(line)
        log.flush()
        events.put(line.strip())


def anchor_yaw(yaws):
    reference = yaws[0]
    return max(abs((yaw-reference+180.)%360.-180.) for yaw in yaws)


with ((root/'serial.log').open('w', encoding='utf-8') as log,
      (root/'x5.log').open('w', encoding='utf-8') as xlog,
      serial.Serial('COM20', 115200, timeout=.04, write_timeout=1) as conn):
    print(preflight(conn, log).strip(), flush=True)
    with (root/'x5_capture.sh').open('rb') as script:
        process = subprocess.Popen(ssh, stdin=script, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, encoding='utf-8', errors='replace')
    events = queue.Queue()
    reader = threading.Thread(target=read_ssh, args=(process, events, xlog), daemon=True)
    reader.start()
    results = []
    active = False
    seen = set()
    try:
        until = time.monotonic()+12
        while time.monotonic()<until:
            try:
                item=events.get(timeout=.25)
            except queue.Empty:
                if process.poll() is not None:
                    raise RuntimeError('X5 capture could not start')
                continue
            if item=='TEST_LINK_READY':
                break
        else:
            raise RuntimeError('X5 did not confirm test receiver startup')
        for index, direction in enumerate(('right','left','right','left'), 1):
            preflight(conn, log)
            cmd = f'row220 jog pick ridge {direction} 2400 rearover 10'
            log.write('COMMAND '+cmd+'\n')
            log.flush()
            print(f'LEG {index} COMMAND {cmd}', flush=True)
            send(conn, cmd)
            active = True
            start = time.monotonic()
            packets = []
            drives = []
            periods = []
            run = None
            final = None
            terminal = None
            extra_lasers = None
            serial_history = ''
            while time.monotonic()-start < 33:
                send(conn, 'status')
                serial_history += receive(conn, .13, log)
                send(conn, 'row220 drive')
                serial_history += receive(conn, .15, log)
                if len(packets) % 3 < 2:
                    send(conn, 'row220 can')
                    serial_history += receive(conn, .13, log)
                if 'ROWJOG REFUSED' in serial_history or 'ROW220 REFUSED' in serial_history:
                    raise RuntimeError('Controller refused the commanded leg')
                if 'BASEFAULT cause=' in serial_history or 'ROW220 FAULT' in serial_history:
                    raise RuntimeError('Controller reported a fault during the leg')
                while not events.empty():
                    event = events.get_nowait()
                    if not event.startswith('MOTION '):
                        continue
                    data = json.loads(event[7:])
                    identifier = data['run_id']
                    if identifier in seen:
                        continue
                    if data['direction'] != (-1 if direction=='right' else 1):
                        raise RuntimeError('Unexpected motion direction')
                    if run is None:
                        run=identifier
                    if identifier != run:
                        raise RuntimeError('Unexpected second running route')
                    if data['target_id'] or data['phase']=='picking':
                        raise RuntimeError('Unexpected active fruit target')
                    packets.append(data)
                    if data['phase']=='fault':
                        raise RuntimeError('X5 reports a F407 route fault')
                    if data['phase']=='done':
                        final = data
                for line in serial_history.splitlines():
                    match = run_status.search(line)
                    if match and run is not None and int(match[2])==run and match[1]=='DONE':
                        terminal = match
                if run is None and time.monotonic()-start > 5:
                    raise RuntimeError('No new route appeared after the single serial command')
                if final is not None and terminal is not None:
                    break
                if process.poll() is not None and index < 4:
                    raise RuntimeError('X5 test receiver disconnected')
            else:
                raise RuntimeError(f'Leg {index} did not finish within its deadline')
            seen.add(run)
            check = preflight(conn, log)
            active = False
            measurements = [m for m in packets if m['pose_valid']]
            for line in serial_history.splitlines():
                if line.startswith('ROWDRV ') and f'run={run} ' in line:
                    drives.append(line)
                if line.startswith('BASELOOP '):
                    interval = re.search(r'position_interval_ms=(\d+)',line)
                    if interval and int(interval[1]) > 0:
                        periods.append(int(interval[1]))
            ranges = re.findall(r'ROWLASER F/B/L/R=(-?\d+)/(-?\d+)/(-?\d+)/(-?\d+)', check)
            if ranges:
                extra_lasers=[int(v) for v in ranges[-1]]
            sample_times = sorted(set(periods))
            result = {'leg':index,'direction':direction,'run':run,'goal_mm':2400,
                      'encoder_mm':int(terminal[5]),'raw_encoder_mm':int(terminal[9]),
                      'scale_milli':int(terminal[10]),
                      'peak_mm_s':max((abs(m['v_mm_s']) for m in measurements), default=None),
                      'peak_yaw_deg':round(anchor_yaw([m['yaw_deg'] for m in measurements]),2) if measurements else None,
                      'run_duration_s':round((final['board_ms']-packets[0]['board_ms'])/1000.,2),
                      'can_intervals_ms':sample_times,'end_lasers_mm':extra_lasers,
                      'drive_samples':len(drives)}
            results.append(result)
            (root/'results.json').write_text(json.dumps(results,indent=2)+'\n',encoding='utf-8')
            print('LEG_RESULT '+json.dumps(result),flush=True)
            if abs(result['encoder_mm']-2400)>80:
                raise RuntimeError('End position differs from requested distance by more than firmware route tolerance')
    finally:
        if active:
            log.write('SAFETY STOP\n')
            send(conn, 'stop')
            receive(conn, .6, log)
            send(conn, 'row220 can')
            receive(conn, .6, log)
        if len(results)==4:
            process.wait(timeout=12)
        elif process.poll() is None:
            process.terminate()
        reader.join(timeout=2)
