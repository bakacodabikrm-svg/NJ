"""Persistent native Gemini E depth for the Windows RGB preview."""
import base64
from collections import deque
from dataclasses import dataclass
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading

import numpy as np
from capture_pc import discover_sdk as _sdk_directory


_HEADER = struct.Struct('!4sQQ')
_SHAPE = (480, 640)
_SIZE = 480 * 640 * 2
_MAX_ERROR = 4096


@dataclass(frozen=True)
class DepthFrame:
    frame: int
    system_us: int
    mm: np.ndarray


def _read_exact(reader, size):
    data = reader.read(size)
    if len(data) != size:
        raise EOFError('深度采集子进程意外断开')
    return data


class DepthStream:
    """One SDK worker, one reader and a bounded history. Entering does not wait for frames."""
    def __init__(self, serial, sdk_dir=None, *, preserve_detail=False, history=32):
        if history < 1:
            raise ValueError('Depth history must be positive')
        self.serial = serial
        self.sdk_dir = sdk_dir
        self.preserve_detail = preserve_detail
        self._frames = deque(maxlen=history)
        self._lock = threading.Lock()
        self._error = None
        self._process = None
        self._socket = None
        self._thread = None

    def __enter__(self):
        if self._process is not None:
            raise RuntimeError('Depth stream is already open')
        root = _sdk_directory(self.sdk_dir)
        cmd = [sys.executable, str(Path(__file__).resolve()), '--worker', self.serial, str(root)]
        if self.preserve_detail:
            cmd.append('--preserve-detail')
        self._frames.clear()
        self._error = None
        parent, child = socket.socketpair()
        self._socket = parent
        try:
            with child:
                options = dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
                if os.name == 'nt':
                    self._process = subprocess.Popen(cmd, stdin=subprocess.PIPE, **options)
                    with self._process.stdin as bootstrap:
                        bootstrap.write(base64.b64encode(child.share(self._process.pid)))
                else:
                    cmd.extend(['--socket-fd', str(child.fileno())])
                    self._process = subprocess.Popen(cmd, stdin=subprocess.DEVNULL,
                                                     pass_fds=(child.fileno(),), **options)
            self._thread = threading.Thread(target=self._receive, name='mango-depth-reader', daemon=True)
            self._thread.start()
        except BaseException:
            self._close(raise_error=False)
            raise
        return self

    def _receive(self):
        try:
            with self._socket.makefile('rb') as reader:
                while True:
                    kind, index, stamp = _HEADER.unpack(_read_exact(reader, _HEADER.size))
                    if kind == b'DONE':
                        return
                    if kind == b'FAIL' and index <= _MAX_ERROR:
                        raise RuntimeError(_read_exact(reader, index).decode('utf-8', 'replace'))
                    if kind != b'DEP1' or not stamp:
                        raise ValueError('无效的深度帧标头')
                    data = _read_exact(reader, _SIZE)
                    frame = DepthFrame(index, stamp, np.frombuffer(data, dtype='<u2').reshape(_SHAPE))
                    with self._lock:
                        self._frames.append(frame)
        except (OSError, EOFError, RuntimeError, ValueError) as exc:
            with self._lock:
                self._error = str(exc)
            try:
                self._socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def snapshot(self):
        with self._lock:
            if self._error is not None:
                raise RuntimeError(self._error)
            return tuple(self._frames)

    def nearest(self, epoch_seconds, max_delta=.035):
        stamp = epoch_seconds * 1e6
        frame = min(self.snapshot(), key=lambda f: abs(f.system_us - stamp), default=None)
        if frame is not None and abs(frame.system_us - stamp) <= max_delta * 1e6:
            return frame
        return None

    def _close(self, *, raise_error):
        sock, proc = self._socket, self._process
        if sock is None:
            return
        timeout = False
        try:
            try:
                sock.shutdown(socket.SHUT_WR)
            except OSError:
                pass
            if proc is not None:
                try:
                    proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    timeout = True
                    proc.kill()
                    proc.wait(timeout=3)
            if self._thread is not None and self._thread.ident is not None:
                self._thread.join(timeout=1)
        finally:
            sock.close()
            self._socket = self._process = self._thread = None
            with self._lock:
                self._frames.clear()
        if raise_error:
            if timeout:
                raise RuntimeError('深度采集子进程退出超时，未能确认相机参数已恢复')
            if self._error is not None:
                raise RuntimeError(self._error)

    def close(self):
        self._close(raise_error=True)

    def __exit__(self, exc_type, exc_value, traceback):
        self._close(raise_error=exc_type is None)


def _worker(sock, root, serial, preserve_detail):
    from capture_pc import acquire_depth
    stopped = threading.Event()

    def watch_parent():
        try:
            sock.recv(1)
        except OSError:
            pass
        finally:
            stopped.set()

    def publish(index, system_us, mm, _scale):
        sock.sendall(_HEADER.pack(b'DEP1', index, system_us))
        sock.sendall(memoryview(mm).cast('B'))

    threading.Thread(target=watch_parent, name='mango-depth-owner', daemon=True).start()
    try:
        acquire_depth(root, serial, publish, stopped.is_set, preserve_detail=preserve_detail)
    except Exception as exc:
        message = str(exc).encode('utf-8', 'replace')[:_MAX_ERROR]
        sock.sendall(_HEADER.pack(b'FAIL', len(message), 0) + message)
        return 1
    sock.sendall(_HEADER.pack(b'DONE', 0, 0))
    return 0


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--worker', action='store_true', required=True)
    parser.add_argument('serial')
    parser.add_argument('sdk_dir', type=Path)
    parser.add_argument('--preserve-detail', action='store_true')
    parser.add_argument('--socket-fd', type=int)
    args = parser.parse_args()
    if args.socket_fd is None:
        channel = socket.fromshare(base64.b64decode(sys.stdin.buffer.read(), validate=True))
    else:
        channel = socket.socket(fileno=args.socket_fd)
    with channel:
        sys.exit(_worker(channel, args.sdk_dir, args.serial, args.preserve_detail))
