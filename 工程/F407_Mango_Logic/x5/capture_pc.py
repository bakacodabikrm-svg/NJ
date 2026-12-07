"""Capture a native WinRT colour stream and Orbbec SDK v1 depth into a new batch."""
import argparse
import asyncio
import ctypes as ct
import json
import math
import os
from contextlib import ExitStack, asynccontextmanager
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np


def write_json(path, value):
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
    tmp.replace(path)


def save_png(path, pixels):
    ok, data = cv2.imencode('.png', pixels)
    if not ok:
        raise RuntimeError(f'Could not encode {path.name}')
    data.tofile(path)


def usb_chain(link):
    """Map a USB device interface to its PnP parent IDs (composite children lack the serial)."""
    match = re.search(r'(usb#[^#]+#[^#]+)#\{', link, re.I)
    if not match:
        return []
    instance = match[1].replace('#', chr(92))
    chain = [instance]
    cm = ct.WinDLL('cfgmgr32')
    node = ct.c_uint32()
    if cm.CM_Locate_DevNodeW(ct.byref(node), ct.c_wchar_p(instance), 0) != 0:
        return chain
    for _ in range(12):
        parent = ct.c_uint32()
        if cm.CM_Get_Parent(ct.byref(parent), node, 0) != 0:
            break
        buf = ct.create_unicode_buffer(512)
        if cm.CM_Get_Device_IDW(parent, buf, len(buf), 0) != 0:
            break
        chain.append(buf.value)
        node = parent
    return chain


async def find_colour(serial):
    from winrt.windows.media.capture.frames import MediaFrameSourceGroup, MediaFrameSourceKind
    found, candidates = [], []
    for group in await MediaFrameSourceGroup.find_all_async():
        for info in group.source_infos:
            if info.source_kind != MediaFrameSourceKind.COLOR:
                continue
            device = info.device_information
            if device is None:
                continue
            link = device.id
            chain = usb_chain(link)
            candidates.append({'name': group.display_name, 'id': link, 'parents': chain})
            if any(x.rsplit(chr(92), 1)[-1].casefold() == serial.casefold() for x in chain):
                found.append((group, info, link, chain))
    if len(found) > 1:
        record = [x for x in found if x[1].media_stream_type.name == 'VIDEO_RECORD']
        if len(record) == 1:
            return record[0]
    if len(found) != 1:
        raise RuntimeError(f'Expected one WinRT colour source for {serial}, found {len(found)}. '
                           f'Candidates: {candidates}')
    return found[0]


def format_profile(fmt):
    rate = fmt.frame_rate
    return {'width': fmt.video_format.width, 'height': fmt.video_format.height,
            'subtype': fmt.subtype, 'fps_num': rate.numerator, 'fps_den': rate.denominator}


def rgb_profile(source):
    return format_profile(source.current_format)


def calibrated(profile):
    return ((profile['width'], profile['height']) == (640, 360)
            and profile['subtype'].upper() == 'NV12'
            and profile['fps_den'] > 0 and profile['fps_num'] == 30 * profile['fps_den'])


def validate_rgb(profile):
    if not calibrated(profile):
        raise RuntimeError(f'Expected a native shared 640x360 NV12 30 fps colour stream; got {profile}')


def sdk_root(path):
    path = Path(path).resolve()
    for root in (path, *list(path.parents)[:2]):
        if ((root / 'SDK/lib/OrbbecSDK.dll').is_file()
                and (root / 'Example/bin').is_dir()):
            return root
    raise ValueError('Expected the extracted SDK v1 root containing SDK/lib and Example/bin')


def discover_sdk(path=None):
    if path is not None:
        return sdk_root(path)
    installed = Path(os.environ.get('LOCALAPPDATA', Path.home())) / 'MangoRobot' / 'OrbbecSDK_v1.10.37'
    candidates = [os.environ.get('ORBBEC_SDK_DIR'), installed,
                  *Path(tempfile.gettempdir()).glob('mango_gemini*/sdk/OrbbecSDK_v1*')]
    for candidate in filter(None, candidates):
        try:
            return sdk_root(candidate)
        except ValueError:
            continue
    raise RuntimeError('未找到 Orbbec 深度相机运行库')


class SDK:
    """Bind the v1 C API with its per-call error ownership."""
    def __init__(self, root):
        self.dll = ct.CDLL(str(root / 'SDK/lib/OrbbecSDK.dll'))
        self.dll.ob_error_message.argtypes = [ct.c_void_p]
        self.dll.ob_error_message.restype = ct.c_char_p
        self.dll.ob_delete_error.argtypes = [ct.c_void_p]
        self.dll.ob_delete_error.restype = None
        self.cache = {}

    def call(self, name, result, types, *values):
        func = self.cache.get(name)
        if func is None:
            func = getattr(self.dll, 'ob_' + name)
            func.argtypes = [*types, ct.POINTER(ct.c_void_p)]
            func.restype = result
            self.cache[name] = func
        err = ct.c_void_p()
        value = func(*values, ct.byref(err))
        if err.value:
            try:
                msg = self.dll.ob_error_message(err).decode('utf-8', 'replace')
            finally:
                self.dll.ob_delete_error(err)
            raise RuntimeError(f'Orbbec {name}: {msg}')
        return value


def acquire_depth(root, serial, receive, stopped, *, seconds=None, preserve_detail=False):
    """Run in a dedicated process. Publish native frame index, epoch µs and uint16 mm."""
    # The vendor distribution resolves OpenNI plugins/config relative to Example/bin.
    os.chdir(root / 'Example/bin')
    P, U, I = ct.c_void_p, ct.c_uint32, ct.c_int
    count_frames = 0
    with ExitStack() as stack:
        stack.enter_context(os.add_dll_directory(str(root / 'SDK/lib')))
        stack.enter_context(os.add_dll_directory(str(root / 'Example/bin')))
        api = SDK(root).call

        def owned(create, destroy, types=(), *values):
            handle = api(create, P, types, *values)
            if not handle:
                raise RuntimeError(f'Orbbec {create} returned no handle')
            stack.callback(api, destroy, None, (P,), handle)
            return handle

        context = owned('create_context', 'delete_context')
        devices = owned('query_device_list', 'delete_device_list', (P,), context)
        count = api('device_list_device_count', U, (P,), devices)
        serials = [api('device_list_get_device_serial_number', ct.c_char_p, (P, U), devices, i)
                   for i in range(count)]
        if serials.count(serial.encode('ascii')) != 1:
            raise RuntimeError(f'Depth serial {serial} missing or ambiguous among {serials}')
        dev = owned('device_list_get_device_by_serial_number', 'delete_device',
                    (P, ct.c_char_p), devices, serial.encode('ascii'))
        pipe = owned('create_pipeline_with_device', 'delete_pipeline', (P,), dev)
        profiles = owned('pipeline_get_stream_profile_list', 'delete_stream_profile_list', (P, I), pipe, 3)
        profile = owned('stream_profile_list_get_video_stream_profile', 'delete_stream_profile',
                        (P, I, I, I, I), profiles, 640, 480, 11, 30)  # Y11 unpacked by SDK into uint16
        config = owned('create_config', 'delete_config')
        api('config_enable_stream', None, (P, P), config, profile)
        api('pipeline_start_with_config', None, (P, P), pipe, config)
        stack.callback(api, 'pipeline_stop', None, (P,), pipe)
        if preserve_detail:
            noise_filter = 24  # OB_PROP_DEPTH_SOFT_FILTER_BOOL
            if api('device_is_property_supported', ct.c_bool, (P, I, I), dev, noise_filter, 3):
                original = api('device_get_bool_property', ct.c_bool, (P, I), dev, noise_filter)
                if original:
                    types = (P, I, ct.c_bool)
                    stack.callback(api, 'device_set_bool_property', None, types, dev, noise_filter, original)
                    api('device_set_bool_property', None, types, dev, noise_filter, False)
                    if api('device_get_bool_property', ct.c_bool, (P, I), dev, noise_filter):
                        raise RuntimeError('Orbbec depth filter did not enter detail mode')
                print('DEPTH_DETAIL software_filter=0', flush=True)
        start = time.monotonic()
        last_index = None
        while not stopped() and (seconds is None or time.monotonic() - start < seconds + 0.25):
            with ExitStack() as frame_stack:
                fs = api('pipeline_wait_for_frameset', P, (P, U), pipe, 350)
                if not fs:
                    continue
                frame_stack.callback(api, 'delete_frame', None, (P,), fs)
                frame = api('frameset_depth_frame', P, (P,), fs)
                if not frame:
                    continue
                frame_stack.callback(api, 'delete_frame', None, (P,), frame)
                idx = api('frame_index', ct.c_uint64, (P,), frame)
                if idx == last_index or time.monotonic() - start < 0.25:
                    continue
                width = api('video_frame_width', U, (P,), frame)
                height = api('video_frame_height', U, (P,), frame)
                size = api('frame_data_size', U, (P,), frame)
                if (width, height, size) != (640, 480, 640*480*2):
                    raise RuntimeError(f'Unexpected depth frame dimensions {(width, height, size)}')
                scale = api('depth_frame_get_value_scale', ct.c_float, (P,), frame)
                if not math.isfinite(scale) or scale <= 0:
                    raise RuntimeError(f'Invalid depth scale {scale}')
                ptr = api('frame_data', P, (P,), frame)
                if not ptr:
                    raise RuntimeError('Missing depth data')
                stamp = api('frame_system_time_stamp_us', ct.c_uint64, (P,), frame)
                raw = np.frombuffer(ct.string_at(ptr, size), np.uint16).reshape(height, width)
                if scale == 1.0:
                    mm = raw
                else:
                    rounded = np.rint(raw.astype(np.float64) * scale)
                    rounded[rounded > 65535] = 0
                    mm = rounded.astype(np.uint16)
                receive(idx, stamp, mm, scale)
                count_frames += 1
                last_index = idx
    return count_frames


def depth_worker(out, root, serial, seconds, preserve_detail=False):
    frames = []

    def save(idx, stamp, mm, scale):
        name = f'depth_{len(frames):05d}.png'
        save_png(out / name, mm)
        frames.append({'file': name, 'system_us': stamp, 'frame': idx, 'scale_mm': 1.0,
                       'source_scale_mm': scale})

    if not acquire_depth(root, serial, save, lambda: False,
                         seconds=seconds, preserve_detail=preserve_detail):
        raise RuntimeError('No depth frames were received')
    write_json(out / 'depth.json', frames)


@asynccontextmanager
async def colour_reader(serial, select_calibrated=False, require_calibrated=True):
    from winrt.windows.media.capture import (MediaCapture, MediaCaptureInitializationSettings,
        MediaCaptureSharingMode, MediaCaptureMemoryPreference, StreamingCaptureMode)

    group, info, link, chain = await find_colour(serial)
    settings = MediaCaptureInitializationSettings()
    settings.source_group = group
    settings.sharing_mode = MediaCaptureSharingMode.SHARED_READ_ONLY
    settings.streaming_capture_mode = StreamingCaptureMode.VIDEO
    settings.memory_preference = MediaCaptureMemoryPreference.CPU
    capture = MediaCapture()
    reader = None
    reader_started = False
    restore_fmt = None
    access = 'shared'
    try:
        await capture.initialize_async(settings)
        src = capture.frame_sources[info.id]
        native = rgb_profile(src)
        original = native
        if select_calibrated and not calibrated(native):
            capture.close()
            capture = MediaCapture()
            settings.sharing_mode = MediaCaptureSharingMode.EXCLUSIVE_CONTROL
            await capture.initialize_async(settings)
            access = 'exclusive'
            src = capture.frame_sources[info.id]
            formats = list(src.supported_formats)
            previous = next((f for f in formats if format_profile(f) == original), None)
            target = next((f for f in formats if calibrated(format_profile(f))), None)
            if previous is None or target is None:
                raise RuntimeError(f'Cannot select and restore the calibrated mode. Original {original}, '
                                   f'supported formats {[format_profile(f) for f in formats]}')
            restore_fmt = previous
            await src.set_format_async(target)
            native = rgb_profile(src)
        if require_calibrated:
            validate_rgb(native)
        reader = await capture.create_frame_reader_with_subtype_async(src, 'BGRA8')
        status = await reader.start_async()
        if int(status) != 0:
            raise RuntimeError(f'Colour reader failed to start: {status}')
        reader_started = True
        meta = dict(mode=f'WinRT {access} colour', original_rgb_profile=original,
                    restored_rgb_profile=None, rgb_profile=native, rgb_group=group.display_name,
                    rgb_device_id=link, rgb_usb_chain=chain)
        yield reader, src, meta
    finally:
        try:
            if reader_started:
                await reader.stop_async()
        finally:
            try:
                if reader is not None:
                    reader.close()
            finally:
                try:
                    if restore_fmt is not None:
                        await src.set_format_async(restore_fmt)
                        restored = rgb_profile(src)
                        if restored != original:
                            raise RuntimeError(f'Failed to restore colour profile {original}: {restored}')
                        if reader_started:
                            meta['restored_rgb_profile'] = restored
                finally:
                    capture.close()


def latest_colour(reader, source, profile, last_stamp):
    from winrt.windows.storage.streams import Buffer
    frame = reader.try_acquire_latest_frame()
    if frame is None:
        return None
    try:
        stamp = frame.system_relative_time.total_seconds()
        if stamp == last_stamp:
            return None
        sb = frame.video_media_frame.software_bitmap
        w, h = profile['width'], profile['height']
        if rgb_profile(source) != profile or (sb.pixel_width, sb.pixel_height) != (w, h):
            raise RuntimeError('Colour profile changed during capture')
        buf = Buffer(w*h*4)
        sb.copy_to_buffer(buf)
        return stamp, cv2.cvtColor(np.frombuffer(buf, np.uint8).reshape(h,w,4), cv2.COLOR_BGRA2BGR)
    finally:
        frame.close()


async def capture(out, root, serial, seconds, select_calibrated=False, preserve_detail=False):
    rgb = []
    async with colour_reader(serial, select_calibrated) as (reader, src, meta):
        with (out / 'depth.log').open('w', encoding='utf-8') as log:
            command=[sys.executable, str(Path(__file__).resolve()), '--depth-worker',
                     '--out', str(out), '--sdk-dir', str(root), '--serial', serial, '--seconds', str(seconds)]
            if preserve_detail:
                command.append('--preserve-depth-detail')
            proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                    creationflags=subprocess.CREATE_NO_WINDOW)
            try:
                deadline = time.monotonic() + seconds + 12
                epoch_offset = time.time() - time.perf_counter()
                last_stamp = None
                while proc.poll() is None:
                    if time.monotonic() >= deadline:
                        raise TimeoutError('Depth worker timed out')
                    await asyncio.sleep(.025)
                    sample = latest_colour(reader, src, meta['rgb_profile'], last_stamp)
                    if sample is None:
                        continue
                    last_stamp, bgr = sample
                    name = f'rgb_{len(rgb):05d}.png'
                    save_png(out / name, bgr)
                    rgb.append({'file':name, 'epoch':epoch_offset+last_stamp, 'width':640, 'height':360})
                if proc.returncode:
                    raise RuntimeError(f'Depth worker failed ({proc.returncode}). See {out / "depth.log"}')
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=8)
    if not rgb:
        raise RuntimeError('No colour frames were received')
    depth = json.loads((out / 'depth.json').read_text(encoding='utf-8'))
    if max(rgb[0]['epoch'], depth[0]['system_us']/1e6) > min(rgb[-1]['epoch'], depth[-1]['system_us']/1e6):
        raise RuntimeError('Colour and depth timestamp intervals do not overlap')
    write_json(out / 'rgb.json', rgb)
    write_json(out / 'capture_meta.json', {
        **meta, 'serial': serial, 'mode': meta['mode'] + ' + Orbbec SDK v1 native depth',
        'depth_profile': {'width': 640, 'height': 480, 'fps': 30,
                                                  'format': 'Y11', 'storage': 'uint16', 'png_unit': 'mm'},
        'rgb_frames': len(rgb), 'depth_frames': len(depth),
        'preserve_depth_detail_requested': preserve_detail,
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='new batch directory')
    parser.add_argument('--sdk-dir', type=Path, required=True, help='extracted Orbbec SDK v1 root')
    parser.add_argument('--serial', required=True)
    parser.add_argument('--seconds', type=float, default=4)
    parser.add_argument('--select-calibrated-profile', action='store_true',
                        help='temporarily select native 640x360 NV12 30 fps if exclusive access is available')
    parser.add_argument('--depth-worker', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--preserve-depth-detail', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    out, root = args.out.resolve(), sdk_root(args.sdk_dir)
    if args.depth_worker:
        depth_worker(out, root, args.serial, args.seconds, args.preserve_depth_detail)
    else:
        out.mkdir(parents=True, exist_ok=False)
        asyncio.run(capture(out, root, args.serial, args.seconds, args.select_calibrated_profile,
                            args.preserve_depth_detail))
        print(out / 'capture_meta.json')


if __name__ == '__main__':
    main()
