"""Live colour, green mango detection and synchronized stereo range for the PC console."""
import asyncio
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import AsyncExitStack, ExitStack
from pathlib import Path
import threading
import time
import tkinter as tk
from tkinter import ttk
from live_pick_sight import LivePickSight, LiveSightUnavailable


DEFAULT_SERIAL = 'AY4J53100HG'


async def _stream(serial, stop, publish, detector, model_error, sight,generation,
                  scene_detector=None,scene_error=''):
    from capture_pc import calibrated, colour_reader, latest_colour
    from live_depth import DepthStream
    from mango_detector import front_scene_observations
    from observe_pc import FrameObserver
    from pick_sight import suggestions
    async with AsyncExitStack() as stack:
        try:
            reader, src, meta = await stack.enter_async_context(colour_reader(serial, True))
        except (OSError, RuntimeError):
            if stop.is_set():
                return
            # Another camera client may control the format. RGB preview can use its native size.
            reader, src, meta = await stack.enter_async_context(colour_reader(serial, require_calibrated=False))
        last_stamp = None
        last_frame = time.monotonic()
        epoch_offset=time.time()-time.perf_counter()
        calibrated_front=serial==DEFAULT_SERIAL and calibrated(meta['rgb_profile'])
        factory=Path(__file__).resolve().parents[3]/'rdk_x5_dev'/'yolo26'
        depth_resources=stack.enter_context(ExitStack())
        scene_pool=(stack.enter_context(ThreadPoolExecutor(max_workers=1)) if scene_detector else None)
        depth=observer=None
        retry_at=0.
        frame_index=0
        depth_status=''
        while not stop.is_set():
            sample = latest_colour(reader, src, meta['rgb_profile'], last_stamp)
            if sample is not None:
                last_stamp, bgr = sample
                last_frame = time.monotonic()
                # Both networks use this exact exposure. The green target and its
                # depth reach the picking controller without waiting on the overlay.
                scene_frame=scene_pool.submit(scene_detector.detect,bgr) if scene_detector is not None else None
                boxes = []
                if detector is not None:
                    try:
                        boxes = detector.detect(bgr)
                    except Exception as exc:
                        model_error = f'识别出错：{exc}'
                        sight.invalidate(generation)
                        detector = None
                ranges=[]
                if calibrated_front and detector is not None:
                    try:
                        if depth is None and time.monotonic()>=retry_at:
                            if observer is None:
                                observer=FrameObserver(serial,factory,detector=detector)
                            depth=depth_resources.enter_context(DepthStream(serial,preserve_detail=True))
                            if generation is None:
                                generation=sight.start(serial)
                            depth_resources.callback(sight.invalidate,generation)
                        if depth is not None:
                            epoch=epoch_offset+last_stamp
                            pair=depth.nearest(epoch)
                            entry=observer.analyze(bgr,pair.mm if pair is not None else None,
                                rgb_epoch=epoch,depth_epoch=pair.system_us/1e6 if pair is not None else None,
                                depth_frame=pair.frame if pair is not None else None,rgb_index=frame_index,boxes=boxes)
                            if not stop.is_set():
                                sight.push(serial,entry,generation,bgr=bgr)
                            ranges=[item.get('surface_optical_z_mm') for item in entry.get('yolo_boxes',())]
                            depth_status='双目已同步' if entry['status']=='observed' else '等待有效同步深度'
                            if entry['status']=='observed' and boxes:
                                try:
                                    options=sight.wait(serial,lambda data:suggestions(data,3)[0],timeout=0)
                                except LiveSightUnavailable:
                                    options=[]
                                ready=[f'{"高果" if s.mark==1 else "低果"}外伸 {s.length:.1f} mm'
                                       for s in options if s.mark in (1,2) and s.length is not None]
                                if ready:
                                    depth_status=' / '.join(ready)
                    except Exception as exc:
                        sight.invalidate(generation)
                        depth_resources.close()
                        depth=generation=None
                        retry_at=time.monotonic()+2
                        depth_status=f'双目重连 · {str(exc)[:95]}'
                elif serial==DEFAULT_SERIAL:
                    depth_status='等待标定分辨率或识别模型'
                frame_index+=1
                detail=model_error or f'青芒果 {len(boxes)} 个'+(f' · {depth_status}' if depth_status else '')
                observations=[]
                if scene_frame is not None:
                    try:
                        observations,ambiguous=front_scene_observations(bgr,scene_frame.result())
                        if ambiguous:
                            detail+=' · 夹爪位置待确认'
                    except Exception as exc:
                        scene_detector=None
                        scene_error=f'黄果与夹爪识别出错：{exc}'
                if scene_error:
                    detail+=f' · {scene_error}'
                if calibrated_front and generation is not None and not stop.is_set():
                    sight.observe_detachment(serial,generation,bgr,epoch_offset+last_stamp,
                        [box.xyxy for box in boxes],[box.xyxy for box in observations if box.label=='gripper'])
                publish((bgr,[*boxes,*observations],detail,last_stamp,ranges))
            elif time.monotonic()-last_frame > 2:
                raise TimeoutError('相机没有返回新画面')
            await asyncio.sleep(.008)


def _worker(serial, stop, mailbox, sight,generation=None):
    try:
        from mango_detector import MangoDetector
        detector = MangoDetector()
        error = ''
    except Exception as exc:
        detector = None
        error = f'识别模型未加载：{exc}'
    scene_detector=None
    scene_error=''
    if serial==DEFAULT_SERIAL:
        try:
            from mango_detector import SCENE_MODEL, SceneDetector
            if SCENE_MODEL.is_file():
                scene_detector=SceneDetector()
        except Exception as exc:
            scene_error=f'黄果与夹爪模型未加载：{exc}'
    while not stop.is_set():
        if generation is None:
            generation=sight.start(serial)
        try:
            asyncio.run(_stream(serial, stop, mailbox.append, detector, error,sight,generation,
                                scene_detector,scene_error))
        except Exception as exc:
            reason = str(exc)
            if reason.startswith('Expected one WinRT colour source'):
                reason = f'未找到指定相机 {serial}'
            mailbox.append((None, (), f'{reason[:140]} · 正在重连', None, ()))
            sight.invalidate(generation)
            stop.wait(2)
        finally:
            sight.invalidate(generation)
            generation=None


class PreviewPanel:
    def __init__(self, parent):
        self.serial = DEFAULT_SERIAL
        self.thread = None
        self.stop = threading.Event()
        self.mailbox = deque(maxlen=1)
        self.sight=LivePickSight()
        self.paused = False
        self.photo = None
        self.status = tk.StringVar(value='正在连接相机')
        self.camera = tk.StringVar(value=f'Gemini E  ·  {self.serial}')
        header = ttk.Frame(parent)
        header.pack(fill='x', pady=(0,5))
        ttk.Label(header, textvariable=self.camera).pack(side='left')
        ttk.Label(header, textvariable=self.status).pack(side='right')
        self.canvas = tk.Canvas(parent, width=640, height=350, bg='#17201e',
                                highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)

    def _clear(self, message):
        self.canvas.delete('all')
        self.photo = None
        self.status.set(message)
        self.canvas.create_text(self.canvas.winfo_width()/2, self.canvas.winfo_height()/2,
                                fill='#e1ece6', text=message, font=('Microsoft YaHei UI',11))

    def pause(self, message):
        self.paused = True
        self.stop.set()
        self.sight.invalidate()
        self._clear(message)
        return self.thread

    def change_camera(self, serial):
        if serial != self.serial:
            self.pause('正在切换相机')
            self.serial = serial
            self.camera.set(f'Gemini E  ·  {serial}')
            self.paused = False

    def poll(self):
        if self.paused:
            return
        if self.thread is None or not self.thread.is_alive():
            self.stop = threading.Event()
            self.mailbox = deque(maxlen=1)
            generation=self.sight.start(self.serial)
            self.thread = threading.Thread(target=_worker, args=(self.serial,self.stop,self.mailbox,self.sight,generation),
                                           name='mango-camera-preview', daemon=True)
            self._clear('正在连接相机')
            self.thread.start()
        if self.stop.is_set() or not self.mailbox:
            return
        bgr, boxes, detail, stamp, ranges = self.mailbox.pop()
        if bgr is None:
            self._clear(detail)
            return
        import cv2
        from PIL import Image, ImageTk
        canvas = self.canvas
        w, h = canvas.winfo_width(), canvas.winfo_height()
        if w < 2 or h < 2:
            return
        ih, iw = bgr.shape[:2]
        scale = min(w/iw,h/ih)
        dw, dh = max(1,round(iw*scale)), max(1,round(ih*scale))
        left, top = (w-dw)//2, (h-dh)//2
        rgb = cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        image = Image.fromarray(rgb).resize((dw,dh),Image.Resampling.BILINEAR)
        canvas.delete('all')
        self.photo = ImageTk.PhotoImage(image,master=canvas)
        canvas.create_image(left,top,anchor='nw',image=self.photo)
        for i,box in enumerate(boxes):
            x,y,r,b = box.xyxy
            x,r = left+x*dw/iw, left+r*dw/iw
            y,b = top+y*dh/ih, top+b*dh/ih
            name,color={'green_mango':('青芒果','#76e498'),'yellow_mango':('黄芒果','#ffda63'),
                        'gripper':('夹爪','#6bceff')}[box.label]
            canvas.create_rectangle(x,y,r,b,outline=color,width=2)
            surface=f' · {ranges[i]:.0f} mm' if box.label=='green_mango' and i<len(ranges) and ranges[i] is not None else ''
            label = canvas.create_text(x+4, y, anchor='sw', fill='white',
                                       text=f'{name}  {box.score:.0%}'+surface,font=('Microsoft YaHei UI',10,'bold'))
            x0,y0,x1,y1 = canvas.bbox(label)
            canvas.move(label,min(0,left+dw-x1-3),max(0,top-y0+2))
            x0,y0,x1,y1 = canvas.bbox(label)
            bg = canvas.create_rectangle(x0-3,y0-1,x1+3,y1+1,fill='#253d33',outline='')
            canvas.tag_lower(bg,label)
        frame_time = time.time() - time.perf_counter() + stamp
        self.status.set(f'{detail}   ·   {time.strftime("%H:%M:%S", time.localtime(frame_time))}')
