"""Send UART events to the X5 recorder without waiting in the control path."""
import base64
import json
from queue import Empty, Full, Queue
import subprocess
import threading
import time

from field_learning import HERE, QUIET


class CaptureLink:
    def __init__(self):
        self.outgoing = None
        self.status = {}
        self.last_status = 0

    def publish(self, event, **fields):
        queue = self.outgoing
        if queue is None or time.monotonic() - self.last_status > 4:
            return
        try:
            queue.put_nowait(dict(event=event, pc_epoch_s=time.time(),
                                  pc_monotonic_s=time.monotonic(), **fields))
        except Full:
            # The SSH session is stalled. Do not wait in the UART thread.
            self.outgoing = None

    def snapshot(self):
        if self.outgoing is None or time.monotonic() - self.last_status > 4:
            return dict(self.status, link=False, camera=False)
        return dict(self.status, link=True)

    def _read_status(self, stdout):
        try:
            for line in stdout:
                status = json.loads(line)
                if isinstance(status, dict):
                    self.status = status
                    self.last_status = time.monotonic()
        except (OSError, ValueError):
            pass

    def run(self, closed):
        source = (HERE/'field_capture_x5.py').read_bytes()
        encoded = base64.b64encode(source).decode('ascii')
        command = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4',
                   '-o', 'ServerAliveInterval=4', '-o', 'ServerAliveCountMax=2', 'rdk-x5',
                   'python3 -u -c "import base64;exec(base64.b64decode(\''+encoded+'\'))"']
        while not closed.is_set():
            try:
                with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.DEVNULL, creationflags=QUIET) as process:
                    self.last_status = 0
                    queue = self.outgoing = Queue(maxsize=96)
                    reader = threading.Thread(target=self._read_status, args=(process.stdout,), daemon=True)
                    reader.start()
                    try:
                        while (not closed.is_set() and self.outgoing is queue and
                               reader.is_alive() and process.poll() is None):
                            try:
                                event = queue.get(timeout=.2)
                            except Empty:
                                continue
                            process.stdin.write((json.dumps(event)+'\n').encode('ascii'))
                            process.stdin.flush()
                    finally:
                        self.outgoing = None
                        try:
                            process.stdin.close()
                        except OSError:
                            pass
                        try:
                            process.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            process.kill()
                        reader.join(timeout=1)
            except OSError:
                pass
            closed.wait(2)
