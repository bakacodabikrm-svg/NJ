"""Manual picking controls for the Windows USB-CAN bench."""
import os
import json
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

import arm_usbcan as motor
import upper_reset
from arm_geometry import CLAW_LENGTH_MM, MAX_PICK_STROKE_MM, PC_PICK_AXES, jaw_reach_mm, require_pc_pick_axis
from console_preview import PreviewPanel
import live_pick_sight


PRESET_LIMIT = '固定果位 · 软件限位'
LIMITS = {PRESET_LIMIT: 'preset-only', '未确认': 'unassigned', '左输入 · 高有效': 'left-high', '左输入 · 低有效': 'left-low',
          '右输入 · 高有效': 'right-high', '右输入 · 低有效': 'right-low', 'F407 反馈文件': 'f407'}
AXES = dict(zip(('升降','伸缩','夹爪'), PC_PICK_AXES))
ACTION_NAMES = {'status': '读取状态', 'enable': '使能', 'reference': '确认机械基准',
                'clear-stall': '解除堵转',
                'save-auto-home':'保存上电自动回零',
                'home-top': '向上寻顶', 'fruit-height': '果位定位', 'pull': '下拉脱果',
                'out': '前进外伸', 'in': '后退内收', 'extend': '伸到外端', 'retract': '收回内端',
                'close': '夹紧采摘', 'open': '松爪放果', 'stop': '停止'}


def action_args(node, action, *, fruit=None, degrees=None, bottom='unassigned', limit_file=None):
    args = motor.parameters([action, '--id', str(node)])
    args.fruit, args.bottom, args.limit_file = fruit, bottom, limit_file
    if action in ('fruit-height', 'pull', 'out', 'in', 'extend', 'retract'):
        args.rpm, args.accel, args.decel, args.current = motor.pick_rail_motion(node)
    elif action in ('close', 'open'):
        args.slope, args.grip_ma, args.open_ma = 1500, 1500, 2000
    if degrees is not None:
        args.degrees = float(degrees)
    motor.validate(args)
    return args


class Console:
    def __init__(self, root):
        self.root = root
        root.title('芒果机器人 · 采摘控制台')
        root.geometry(f'{min(1240,root.winfo_screenwidth()-30)}x{min(820,root.winfo_screenheight()-85)}')
        root.minsize(900,620)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('.', font=('Microsoft YaHei UI', 10))
        style.configure('TButton', padding=(7, 5))
        style.configure('Pick.TButton', background='#216147', foreground='white')
        style.map('Pick.TButton', background=[('active', '#174832')])
        style.configure('Stop.TButton', background='#9e3b30', foreground='white')
        style.map('Stop.TButton', background=[('active', '#7e3027')])
        self.events = queue.Queue()
        self.active = None
        self.last_node = None
        self.closing = False
        self.cancel = threading.Event()
        self.stop_pending = False
        self.widgets = []
        self.pc_busy = False
        self.pc_cancel = threading.Event()
        self.pc_profile = ''
        self.pc_result_file = ''
        self.pc_targets = []
        self.pc_job = 0
        self.pick_arm=tk.StringVar(value=str(AXES['伸缩']))
        self.pick_mark=tk.StringVar()
        self.pick_mm=tk.StringVar()
        self.parallel_preextend=tk.BooleanVar(value=True)
        self.detach_once=tk.BooleanVar(value=False)
        self.retry_action=None
        self.sight_options=[]
        self.sight_stroke=None
        self.sight_memory={}
        self.grasp_samples=[]
        self.grasp_calibration=None
        self.nodes = {kind: tk.StringVar(value=str(node)) for kind, node in AXES.items()}
        self.limits = {AXES['升降']: tk.StringVar(value=PRESET_LIMIT)}
        self.files = {}
        self.ext_step = tk.StringVar()
        self.ext_mm = tk.StringVar(value='10')
        self.ext_reach = tk.StringVar(value='含爪总长待读取')
        self.ext_input = self.ext_mm
        self.updating_step = False
        for var in (self.ext_mm, self.ext_step):
            var.trace_add('write', lambda *_, source=var: self.sync_extension_step(source))
        self.nodes['伸缩'].trace_add('write', self.extension_axis_changed)
        self.sync_extension_step(self.ext_mm)
        self.pull_step = tk.StringVar(value='5000')
        self.summary = tk.StringVar(value='待机')
        self.feedback = tk.StringVar(value='尚未读取电机')
        self.jaw_settings = tk.StringVar()
        self.home_settings = tk.StringVar()

        frame = ttk.Frame(root, padding=16)
        frame.pack(fill='both', expand=True)
        header = ttk.Frame(frame)
        header.pack(fill='x', pady=(0, 10))
        ttk.Label(header, text='采摘控制台', font=('Microsoft YaHei UI', 20, 'bold')).pack(side='left')
        self.button(header,'一键复位（ID1/3/5）',self.start_upper_reset).pack(side='left',padx=(18,4))
        ttk.Label(header, text='USB-CAN   /   500 kbit/s', foreground='#495e54').pack(side='right')
        workspace = ttk.Frame(frame)
        workspace.pack(fill='both',expand=True)
        workspace.columnconfigure(0,weight=1)
        workspace.rowconfigure(0,weight=1)
        camera = ttk.Frame(workspace)
        camera.grid(row=0,column=0,sticky='nsew',padx=(0,12))
        self.preview = PreviewPanel(camera)
        cards = ttk.Notebook(workspace)
        cards.grid(row=0,column=1,sticky='nsew')
        self.cards = {}
        for kind, node in AXES.items():
            panel = ttk.Frame(cards, padding=10)
            cards.add(panel,text=kind)
            self.cards[kind] = panel
            row = ttk.Frame(panel)
            row.pack(fill='x')
            ttk.Label(row, text=f'电机 ID{node}').pack(side='left')
            self.buttons(panel, kind, [('读状态', 'status'), ('使能', 'enable')])

        lift = self.cards['升降']
        self.buttons(lift, '升降', [('寻找堵转零点 ↑', 'home-top'), ('手动标记顶端', 'reference')])
        self.buttons(lift, '升降', [('保存上电自动回零', 'save-auto-home')])
        ttk.Label(lift, textvariable=self.home_settings).pack(anchor='w', pady=2)
        for index, mark in motor.LIFT_FRUIT_MARKS.items():
            self.button(lift, f'果{index}  {mark.label}  ·  CW {mark.cw_deg_from_top}°',
                        lambda n=index: self.run('升降', 'fruit-height', fruit=n), primary=True).pack(fill='x', pady=2)
        self.field(lift, '下拉角度（°）', self.pull_step)
        self.buttons(lift, '升降', [('下拉脱果 ↓', 'pull')])
        rpm, accel, decel, current = motor.PICK_LIFT_MOTION
        ttk.Label(lift, text=f'果位定位与下拉限速 {rpm} rpm · {current} mA\n'
                            f'加速 {accel} · 减速 {decel} rpm/s').pack(anchor='w')
        ttk.Label(lift, text='下限开关来源').pack(anchor='w', pady=(5, 0))
        self.limit_choice = ttk.Combobox(lift, values=list(LIMITS), state='readonly')
        self.limit_choice.pack(fill='x')
        self.widgets.append((self.limit_choice, 'readonly'))
        self.file_button = self.button(lift, '选择 F407 反馈文件', self.choose_file)
        self.file_button.pack(fill='x', pady=2)

        ext = self.cards['伸缩']
        self.field(ext, '每次前进 / 后退距离（mm）', self.ext_mm)
        self.field(ext, '每次前进 / 后退角度（°）', self.ext_step)
        self.buttons(ext, '伸缩', [('前进 · CW 外伸', 'out'), ('后退 · CCW 内收', 'in')])
        self.buttons(ext, '伸缩', [('伸到外端', 'extend'), ('收回内端', 'retract')])
        self.buttons(ext, '伸缩', [('手动标记内端', 'reference')])
        ttk.Label(ext, text=f'固定爪长 {CLAW_LENGTH_MM:g} mm').pack(anchor='w', pady=(6,0))
        ttk.Label(ext, textvariable=self.ext_reach).pack(anchor='w')
        rpm, accel, decel, current = motor.PICK_EXTENSION_MOTION
        ttk.Label(ext, text='从内端起 0～12200°（0～200 mm）\n'
                            f'梯形位置模式 · 限速 {rpm} rpm · 限流 {current} mA\n'
                            f'加速 {accel} · 减速 {decel} rpm/s').pack(anchor='w', pady=8)

        jaw = self.cards['夹爪']
        self.button(jaw, '夹紧采摘 · CW', lambda: self.run('夹爪', 'close'), primary=True).pack(fill='x', pady=3)
        self.button(jaw, '松爪放果 · CCW', lambda: self.run('夹爪', 'open')).pack(fill='x', pady=3)
        self.button(jaw, '解除堵转', lambda: self.run('夹爪', 'clear-stall')).pack(fill='x', pady=3)
        ttk.Label(jaw, textvariable=self.jaw_settings, justify='left', wraplength=255).pack(anchor='w', pady=8)
        self.refresh()

        self.pick_tabs=ttk.Notebook(frame)
        self.pick_tabs.pack(fill='x',pady=(6,0))
        simple=ttk.Frame(self.pick_tabs,padding=5)
        pc=ttk.Frame(self.pick_tabs,padding=5)
        xyz=ttk.Frame(self.pick_tabs,padding=5)
        self.pc_file_tab=pc
        self.pick_tabs.add(simple,text='摘取目标')
        self.pick_tabs.add(xyz,text='三轴视觉')
        self.pick_tabs.add(pc,text='已有视觉文件')
        row=ttk.Frame(simple)
        row.pack(fill='x')
        ttk.Label(row,text=f'伸缩臂 ID{AXES["伸缩"]}').pack(side='left',padx=4)
        mark=ttk.Combobox(row,textvariable=self.pick_mark,values=('上果','下果'),state='readonly',width=5)
        mark.pack(side='left',padx=4)
        self.widgets.append((mark,'readonly'))
        ttk.Label(row,text='从内端前进（mm）').pack(side='left')
        length=ttk.Entry(row,textvariable=self.pick_mm,width=7)
        length.pack(side='left',padx=4)
        self.widgets.append((length,'normal'))
        ttk.Label(row,text='串口').pack(side='left')
        self.pc_port=ttk.Combobox(row,width=8,postcommand=self.list_pc_ports)
        self.pc_port.pack(side='left',padx=3)
        self.widgets.append((self.pc_port,'normal'))
        self.list_pc_ports()
        self.button(row,'发送摘取目标',self.send_simple,primary=True).pack(side='left',padx=4)
        self.pick_reach=tk.StringVar()
        ttk.Label(row,textvariable=self.pick_reach).pack(side='left',padx=3)
        self.pick_mm.trace_add('write', self.update_pick_reach)
        self.pick_arm.trace_add('write', self.update_pick_reach)
        tools=ttk.Frame(simple)
        tools.pack(fill='x',pady=(3,0))
        self.button(tools,'相机识别测距',self.measure_pc).pack(side='left')
        self.sight_box=ttk.Combobox(tools,state='readonly',width=37)
        self.sight_box.pack(side='left',padx=4)
        self.widgets.append((self.sight_box,'readonly'))
        self.sight_box.bind('<<ComboboxSelected>>',lambda _:self.apply_sight())
        self.button(tools,'按果面深度换算',self.apply_manual_depth).pack(side='left',padx=4)
        self.button(tools,'导入果位和长度',self.choose_pc_result).pack(side='left')
        cycle_tools=ttk.Frame(simple)
        cycle_tools.pack(fill='x',pady=(3,0))
        self.button(cycle_tools,'高芒果一键摘取',lambda:self.start_front_pick(1),primary=True).pack(side='left',padx=(0,3))
        self.button(cycle_tools,'低芒果一键摘取',lambda:self.start_front_pick(2),primary=True).pack(side='left')
        parallel=ttk.Checkbutton(cycle_tools,text='并行定位（升降时张爪或预伸）',variable=self.parallel_preextend)
        parallel.pack(side='left',padx=8)
        self.widgets.append((parallel,'normal'))
        self.retry_button=ttk.Button(cycle_tools,text='继续重抓',command=self.advance_pick_retry,state='disabled')
        self.retry_button.pack(side='left')
        detach=ttk.Frame(cycle_tools)
        detach.pack(side='left',padx=8)
        self.detach_option=ttk.Checkbutton(detach,text='低果离枝后同步内收（本轮组合路径已确认）',
                                           variable=self.detach_once)
        self.detach_note=ttk.Label(detach,text='低果离枝 · 仅观察计时（同步内收待验证）')
        self.widgets.append((self.detach_option,'normal'))
        self.refresh_detachment_mode()
        self.button(pc,'本机相机标定',self.choose_pc_profile).pack(side='left')
        self.button(pc,'采集并分析',self.analyze_pc).pack(side='left',padx=3)
        self.button(pc,'读取视觉结果',self.choose_pc_result).pack(side='left')
        self.pc_target_box=ttk.Combobox(pc,state='readonly',width=30)
        self.pc_target_box.pack(side='left',padx=3)
        self.widgets.append((self.pc_target_box,'readonly'))
        self.button(pc,'发送摘取目标',self.send_pc,primary=True).pack(side='left')

        xyz_row=ttk.Frame(xyz)
        xyz_row.pack(fill='x')
        self.button(xyz_row,'识别果心并计算三轴',lambda:self.measure_pc(xyz=True)).pack(side='left')
        self.xyz_box=ttk.Combobox(xyz_row,state='readonly',width=35)
        self.xyz_box.pack(side='left',padx=4)
        self.widgets.append((self.xyz_box,'readonly'))
        self.xyz_box.bind('<<ComboboxSelected>>',self.apply_xyz)
        self.button(xyz_row,'打开爪心标记',self.show_grasp_marker).pack(side='left')
        self.button(xyz_row,'采一组爪心与角度',self.record_grasp).pack(side='left',padx=4)
        self.button(xyz_row,'重新示教',self.reset_grasp).pack(side='left')
        self.xyz_readout=tk.StringVar(value='等待双目测量')
        self.grasp_progress=tk.StringVar(value='ID1／ID3 示教 0/4 · 核验 0/3')
        ttk.Label(xyz,textvariable=self.xyz_readout,justify='left',wraplength=860).pack(anchor='w',pady=(6,0))
        ttk.Label(xyz,textvariable=self.grasp_progress,wraplength=860).pack(anchor='w')

        bar = ttk.Frame(frame, padding=(0, 10))
        bar.pack(fill='x')
        ttk.Label(bar, textvariable=self.summary, font=('Microsoft YaHei UI', 12, 'bold'),
                  wraplength=680).pack(side='left')
        self.stop_button = ttk.Button(bar, text='停止当前电机  Esc', style='Stop.TButton', command=self.stop)
        self.stop_button.pack(side='right')
        self.stop_button.configure(state='disabled')
        ttk.Label(frame, textvariable=self.feedback).pack(anchor='w', pady=(0, 6))
        logbox = ttk.LabelFrame(frame, text='操作记录', padding=5)
        logbox.pack(fill='x')
        self.log = tk.Text(logbox, height=4, state='disabled', wrap='word', font=('Microsoft YaHei UI', 9))
        scroll = ttk.Scrollbar(logbox, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.log.pack(fill='both', expand=True)
        ttk.Button(frame, text='打开记录目录', command=lambda: os.startfile(motor.log_directory())).pack(anchor='e', pady=(5, 0))
        root.bind('<Escape>', lambda _: self.stop())
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(40, self.pump)

    def button(self, parent, label, callback, primary=False):
        button = ttk.Button(parent, text=label, command=callback, style='Pick.TButton' if primary else 'TButton')
        self.widgets.append((button, 'normal'))
        return button

    def buttons(self, parent, kind, choices):
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=4)
        for col, (label, action) in enumerate(choices):
            row.columnconfigure(col, weight=1, uniform='pair')
            self.button(row, label, lambda act=action: self.run(kind, act)).grid(row=0, column=col, sticky='ew', padx=1)

    def field(self, parent, label, var):
        row = ttk.Frame(parent)
        row.pack(fill='x', pady=3)
        ttk.Label(row, text=label).pack(side='left')
        entry = ttk.Entry(row, textvariable=var, width=7)
        entry.pack(side='right')
        self.widgets.append((entry, 'normal'))

    def sync_extension_step(self, source):
        if self.updating_step:
            return
        self.ext_input = source
        in_mm = source is self.ext_mm
        other = self.ext_step if in_mm else self.ext_mm
        ratio = motor.extension_deg_per_mm(int(self.nodes['伸缩'].get()))
        try:
            value = float(source.get())
            converted = value * ratio if in_mm else value / ratio
            display = f'{converted:.10g}' if math.isfinite(converted) and converted > 0 else ''
        except ValueError:
            display = ''
        self.updating_step = True
        try:
            other.set(display)
        finally:
            self.updating_step = False

    def extension_axis_changed(self,*_):
        self.ext_reach.set('含爪总长待读取')
        self.sync_extension_step(self.ext_input)

    def refresh(self, _event=None):
        lift = int(self.nodes['升降'].get())
        self.limit_choice.configure(textvariable=self.limits[lift])
        self.home_settings.set('果位以驱动器上电回顶的 0° 为基准')
        jaw = int(self.nodes['夹爪'].get())
        args = action_args(jaw, 'open')
        self.jaw_settings.set(f'ID{jaw} · CW 力矩夹紧 {args.grip_ma} mA，斜率 {args.slope} mA/s\n'
                              f'CCW 直通限速松开 {args.open_deg:g}°（相对），限流 {args.open_ma} mA\n'
                              f'夹紧 / 松开限速 {args.open_rpm:g} rpm')

    def choose_file(self):
        node = int(self.nodes['升降'].get())
        path = filedialog.askopenfilename(parent=self.root, title=f'ID{node} 下限反馈', filetypes=[('JSON', '*.json')])
        if path:
            self.files[node] = path
            self.limits[node].set('F407 反馈文件')

    def list_pc_ports(self):
        from serial.tools.list_ports import comports
        ports=list(comports())
        self.pc_port.configure(values=[p.device for p in ports])
        dap=[p.device for p in ports if (p.vid,p.pid)==(0xef1a,0x74e5)]
        if not self.pc_port.get() and len(dap)==1:
            self.pc_port.set(dap[0])

    def update_pick_reach(self,*_):
        try:
            stroke=float(self.pick_mm.get())
            valid=0<=stroke<=MAX_PICK_STROKE_MM[int(self.pick_arm.get())]
        except (ValueError,KeyError):
            valid=False
        self.pick_reach.set(f'目标含爪总长 {jaw_reach_mm(stroke):.1f} mm' if valid else '')

    def clear_sight(self):
        self.sight_options=[]
        self.sight_stroke=None
        self.sight_box.configure(values=())
        self.sight_box.set('')
        self.xyz_box.configure(values=())
        self.xyz_box.set('')
        self.xyz_readout.set('等待双目测量')
        self.pick_mm.set('')
        self.pick_mark.set('')

    def apply_manual_depth(self):
        import pick_sight

        levels={'上果':1,'下果':2}
        mark=levels.get(self.pick_mark.get())
        if self.pick_arm.get()!='3' or self.preview.serial!=pick_sight.FRONT_CAMERA_SERIAL or mark is None:
            self.line('请选择当前相机侧 ID3，并选上果或下果')
            return
        depth=simpledialog.askfloat('果面深度换算','输入相机果面光轴深度（mm）',parent=self.root,minvalue=1)
        if depth is None:
            return
        self.sight_box.set('')
        stroke,note,estimate=pick_sight.stroke_suggestion(mark,depth)
        self.pick_mm.set('' if stroke is None else f'{stroke:.1f}')
        method='估算' if estimate else '实测换算'
        msg=(note if stroke is None else
             f'{self.pick_mark.get()} · 果面深度 {depth:g} mm · {method}从内端伸出 {stroke:.1f} mm')
        if stroke is not None and note:
            msg+=f' · {note}'
        self.summary.set(msg)
        self.line(msg)

    def apply_sight(self):
        i=self.sight_box.current()
        if i<0:
            return
        s=self.sight_options[i]
        self.pick_mark.set({1:'上果',2:'下果',None:''}[s.mark])
        self.pick_mm.set('' if s.length is None else f'{s.length:.1f}')
        msg=s.label()
        if s.length is not None:
            method='估算' if s.estimated_stroke else '实测换算'
            msg+=f' · {method}从内端伸出 {s.length:.1f} mm'
        if s.calibration_note:
            msg+=f' · {s.calibration_note}'
        elif s.length is None:
            msg+=' · 请填写本臂前进长度'
        if self.sight_stroke is not None and s.length is not None:
            remaining=s.length-self.sight_stroke
            msg+=f' · 按轴回读还需{"外伸" if remaining>=0 else "内收"} {abs(remaining):.1f} mm'
        self.summary.set(msg)
        self.line(msg)

    def apply_xyz(self,_event=None):
        import pick_sight

        i=self.xyz_box.current()
        if i<0:
            return
        fruit=self.sight_options[i]
        text=(fruit.label()+' · 已测果面，果心待复核' if fruit.surface_only else
              f'果心 · 镜头右侧 {fruit.point[0]:+.1f} mm · 向树侧 {pick_sight.outward_mm(fruit.point):.1f} mm'
              f' · 离地 {pick_sight.vertical(fruit.point):.1f} mm')
        if self.grasp_calibration is None or fruit.surface_only:
            if fruit.length is not None:
                angle=fruit.length*motor.extension_deg_per_mm(3)
                method='按下果固定高度估算' if fruit.estimated_stroke else '按果面深度实测换算'
                text+=f'\n{method}，ID3 从内端外伸 {fruit.length:.1f} mm（CW {angle:.0f}°）'
            elif not fruit.calibration_note:
                text+='\n当前果位暂无伸出建议'
            if fruit.calibration_note:
                text+=f' · {fruit.calibration_note}'
            text+=' · 连续三轴对位需复核果心并完成爪心示教'
        else:
            aim=self.grasp_calibration.aim(fruit.point)
            if aim.within_calibration:
                length=aim.extension_deg/motor.extension_deg_per_mm(3)
                text+=(f'\n底盘 X 沿镜头画面向右 {aim.camera_right_mm:+.1f} mm'
                       f' · ID3 从内端外伸 {length:.1f} mm（CW {aim.extension_deg:.0f}°）'
                       f' · ID1 从顶端下降 CW {aim.lift_deg:.0f}°')
            else:
                text+='\n果心超出已核验的夹爪活动区域'
        self.xyz_readout.set(text)

    def show_grasp_marker(self):
        import tempfile
        from pathlib import Path
        from PIL import Image
        from grasp_calibration import marker_image

        path=Path(tempfile.gettempdir())/'芒果机器人_爪心标记.png'
        Image.fromarray(marker_image()).save(path,dpi=(300,300))
        os.startfile(path)

    def reset_grasp(self):
        self.grasp_samples=[]
        self.grasp_calibration=None
        self.grasp_progress.set('ID1／ID3 示教 0/4 · 核验 0/3')
        self.apply_xyz()

    def record_grasp(self):
        if self.pc_busy or self.active or self.closing:
            return
        import grasp_calibration as grasp
        from pick_sight import FRONT_CAMERA_SERIAL

        if self.preview.serial!=FRONT_CAMERA_SERIAL:
            self.line('爪心示教适用于当前 ID1／ID3 固定相机')
            return
        if self.grasp_calibration is not None:
            self.line('本次示教已核验。调整相机或夹爪安装后请重新示教')
            return
        samples=list(self.grasp_samples)
        self.summary.set('正在读取两轴角度与爪心深度')
        def sample():
            angle,point=grasp.capture(FRONT_CAMERA_SERIAL)
            if any(math.dist(angle,known)<10 for known,_ in samples):
                raise ValueError('这个姿态已采过，请改变伸缩或升降位置')
            samples.append((angle,point))
            count=len(samples)
            calibration=None
            if count==grasp.FIT_COUNT+grasp.CHECK_COUNT:
                calibration=grasp.GraspCalibration(samples)
            msg=f'爪心已采集 · ID3 {angle[0]:.1f}° · ID1 {angle[1]:.1f}°'
            return (samples,calibration),msg
        self.pc_worker(sample,uses_camera=True,result_event='grasp_result')

    def measure_pc(self,xyz=False):
        if self.pc_busy or self.active or self.closing:
            return
        import pick_sight
        import pc_pick
        self.clear_sight()
        arm=3 if xyz else int(self.pick_arm.get())
        serial=self.preview.serial
        if xyz and serial!=pick_sight.FRONT_CAMERA_SERIAL:
            self.line('三轴测量适用于当前 ID1／ID3 固定相机')
            return
        bands=self.sight_memory.get((arm,serial))
        live=serial==pick_sight.FRONT_CAMERA_SERIAL
        self.summary.set('正在采集青果和双目深度')
        def measure():
            report=(self.preview.sight.wait(serial,lambda data:data,cancel=self.pc_cancel,timeout=3.)
                    if live else pc_pick.camera_report(serial))
            options,new_bands=pick_sight.suggestions(report,arm,bands)
            stroke=None
            if not xyz and any(s.length is not None for s in options):
                try:
                    with motor.connection(arm) as bus:
                        s=motor.state(bus)
                        motor.check_home_idle(bus)
                        if motor.power_on_home(bus) and abs(s.rpm)<=1 and not s.flags&12 and -1<=s.q<=motor.EXT_TRAVEL_DEG[arm]+2:
                            stroke=max(0.,s.q/motor.extension_deg_per_mm(arm))
                except (RuntimeError,OSError,ValueError):
                    pass  # The camera measures an absolute target even without USB-CAN.
            msg=f'识别到 {len(options)} 个多帧深度确认的青果'
            previews=pick_sight.range_preview(report,arm,new_bands) if not options else []
            if previews:
                names={1:'上果',2:'下果',None:'果位待选'}
                parts=[]
                for mark,depth,length,note in previews:
                    detail=f'预估伸出 {length:.1f} mm' if length is not None else note
                    if length is not None and note:
                        detail+=f' · {note}'
                    parts.append(f'{names[mark]} · 果面 {depth:g} mm · {detail}')
                msg=' / '.join(parts)+' · 等待多帧复核'
            elif not options:
                frames=report['frames']
                recent=[f for f in frames if frames[-1]['rgb_epoch']-f['rgb_epoch']<=.16]
                for frame in reversed(recent):
                    surfaces=[f"{box['surface_optical_z_mm']:.0f}" for box in frame.get('yolo_boxes',())
                              if box.get('range_status')=='measured']
                    if surfaces:
                        msg=f'果面光轴深度 {" / ".join(surfaces)} mm · 果心未通过多帧复核'
                        break
                else:
                    boxes=[box for f in recent for box in f.get('yolo_boxes',())]
                    if any(box.get('range_status') for box in boxes):
                        msg='已识别青果，果面有效深度不足，暂不能计算伸出量'
                    elif boxes:
                        msg='已识别青果，彩色和深度尚未同步，请重新测量'
            return (arm,serial,new_bands,options,stroke),msg
        self.pc_worker(measure,uses_camera=not live,result_event='xyz_result' if xyz else 'sight_result')

    def send_simple(self):
        if self.pc_busy or self.active or self.closing:
            return
        import pc_pick
        try:
            if self.pick_mark.get() not in ('上果','下果') or not self.pick_mm.get().strip():
                raise ValueError('请选择上果或下果，并填写从内端前进的长度（mm）')
            target=pc_pick.mark_length(int(self.pick_arm.get()),1 if self.pick_mark.get()=='上果' else 2,
                                       float(self.pick_mm.get()))
        except ValueError as exc:
            self.line(str(exc))
            return
        i=self.sight_box.current()
        selected=self.sight_options[i] if i>=0 else None
        if not selected or (selected.mark,selected.length)!=(target.mark,target.extension_dmm/10):
            self.start_send(lambda:target)
            return
        serial=self.preview.serial
        from pick_sight import FRONT_CAMERA_SERIAL
        live=serial==FRONT_CAMERA_SERIAL
        bands=self.sight_memory.get((target.extend_id,serial))
        refresh=not 0<=time.time()-selected.captured<pc_pick.MAX_AGE-1
        def resolve():
            item=selected
            if refresh:
                import pick_sight
                import math
                report=(self.preview.sight.wait(serial,lambda data:data,cancel=self.pc_cancel,timeout=3.)
                        if live else pc_pick.camera_report(serial))
                options,_=pick_sight.suggestions(report,target.extend_id,bands)
                matches=[s for s in options if s.mark==selected.mark and s.length is not None
                         and math.dist(s.point,selected.point)<=15]
                if len(matches)!=1:
                    raise ValueError('当前画面无法复核所选果，请重新识别或手动输入')
                item=matches[0]
            return pc_pick.mark_length(target.extend_id,item.mark,item.length,captured=item.captured)
        self.start_send(resolve,uses_camera=refresh and not live)

    def choose_pc_profile(self):
        import pc_pick
        path=filedialog.askopenfilename(parent=self.root,title='选择该相机安装位的标定',filetypes=[('JSON','*.json')])
        if path:
            try:
                with open(path,encoding='utf-8-sig') as file:
                    profile=json.load(file)
                if 'extend_id' in profile and profile['extend_id']!=AXES['伸缩']:
                    raise ValueError(f'此标定用于 ID{profile["extend_id"]}，当前采摘使用伸缩臂 ID3')
                pc_pick.check_target_camera(profile,AXES['伸缩'])
                serial=profile['serial']
                if not isinstance(serial,str) or not serial.strip():
                    raise ValueError('标定缺少相机序列号')
            except (ValueError,KeyError,OSError,TypeError) as exc:
                self.line(f'相机标定无效  {exc}')
                return
            self.preview.change_camera(serial)
            self.detach_once.set(False)
            self.refresh_detachment_mode()
            self.reset_grasp()
            self.clear_sight()
            self.sight_memory.clear()
            self.pc_profile=path
            self.pc_result_file=''
            self.set_pc_targets([])
            self.line('视觉标定  '+path)

    def choose_pc_result(self):
        path=filedialog.askopenfilename(parent=self.root,title='读取 PC 视觉程序的目标 JSON',filetypes=[('JSON','*.json')])
        if path:
            self.pc_result_file=''
            self.set_pc_targets([])
            self.clear_sight()
            try:
                import pc_pick
                target=pc_pick.read_result(path,int(self.pick_arm.get()))
                require_pc_pick_axis(target.extend_id)
                if target.captured is None:
                    self.pick_tabs.select(0)
                    self.pick_mark.set('上果' if target.mark==1 else '下果')
                    self.pick_mm.set(f'{target.extension_dmm/10:.1f}')
                    self.pc_result_file=''
                    self.line('已填入 '+target.label())
                    return
                self.pick_tabs.select(self.pc_file_tab)
                self.set_pc_targets([target])
                self.pc_result_file=path
                self.line('视觉输出  '+self.pc_targets[0].label())
            except Exception as exc:
                self.line(str(exc))

    def set_pc_targets(self,targets):
        self.pc_targets=targets
        self.pc_target_box.configure(values=[t.label() for t in targets])
        self.pc_target_box.set('')
        if targets:
            self.pc_target_box.current(0)

    def refresh_detachment_mode(self):
        available=live_pick_sight.detachment_profile_validated(self.preview.serial)
        if available:
            self.detach_note.grid_remove()
            self.detach_option.grid(row=0,column=0,sticky='w')
        else:
            self.detach_once.set(False)
            self.detach_option.grid_remove()
            self.detach_note.grid(row=0,column=0,sticky='w')
        return available

    def start_front_pick(self,mark):
        if self.active or self.pc_busy or self.closing:
            return
        import front_pick

        serial=self.preview.serial
        bottom=LIMITS[self.limits[front_pick.LIFT].get()]
        limit_file=self.files.get(front_pick.LIFT)
        parallel=self.parallel_preextend.get()
        available=self.refresh_detachment_mode()
        if mark!=2:
            self.detach_once.set(False)
        overlap=available and mark==2 and self.detach_once.get()
        calibration=self.grasp_calibration
        try:
            degrees=float(self.pull_step.get())
        except ValueError:
            self.line('请填写升降页的下拉角度')
            return
        self.summary.set('准备相机侧一键摘取')
        if mark==2:
            self.line('低果离枝 · '+('本轮试验已确认组合路径，满足离枝条件后同步内收' if overlap else '观察计时，先下拉再内收'))
        def wait_retry(stage,target):
            guidance=''
            if stage=='repositioned' and calibration is not None and not target.surface_only:
                aim=calibration.aim(target.point)
                if aim.within_calibration:
                    guidance=f'底盘沿相机画面 X 方向对位：向右 {aim.camera_right_mm:+.1f} mm'
            result=queue.Queue(maxsize=1)
            self.events.put(('cycle_retry_wait',(stage,result,guidance)))
            while not self.pc_cancel.is_set():
                try:
                    result.get(timeout=.08)
                except queue.Empty:
                    continue
                return
            raise InterruptedError('已停止一键摘取')

        def task():
            result=front_pick.run(mark,serial,bottom,limit_file,degrees,self.pc_cancel,
                                  lambda msg:self.events.put(('cycle_status',msg)),
                                  parallel=parallel,live_sight=self.preview.sight,wait_retry=wait_retry,
                                  overlap_detached=overlap)
            return None,result
        self.pc_worker(task,stoppable=True)

    def start_upper_reset(self):
        if self.active or self.pc_busy or self.closing:
            return
        self.summary.set('准备复位 · 相机侧 ID1/3/5')
        def task():
            result=upper_reset.run((1,3,5),self.pc_cancel,lambda msg:self.events.put(('cycle_status',msg)))
            return None,result
        self.pc_worker(task,stoppable=True,operation='一键复位')

    def advance_pick_retry(self):
        if self.retry_action is None or self.pc_cancel.is_set() or self.closing:
            return
        _,result=self.retry_action
        self.retry_action=None
        self.retry_button.configure(state='disabled')
        result.put_nowait(True)

    def pc_worker(self,task,*,uses_camera=False,result_event='pc_result',stoppable=False,operation='一键摘取'):
        self.pc_busy=True
        self.pc_cancel.clear()
        for widget,_ in self.widgets:
            widget.configure(state='disabled')
        self.stop_button.configure(state='normal' if stoppable else 'disabled',
                                   text=f'停止{operation}  Esc' if stoppable else '停止当前电机  Esc')
        holder=self.preview.pause('正在采集 RGB-D，完成后恢复预览') if uses_camera else None
        def worker():
            try:
                if holder is not None:
                    holder.join(timeout=7)
                    if holder.is_alive():
                        raise RuntimeError('相机尚未释放，请稍后重新采集')
                self.events.put((result_event,task()))
            except Exception as exc:
                self.events.put(('pc_result',(None,str(exc))))
        threading.Thread(target=worker,daemon=False).start()

    def analyze_pc(self):
        if self.pc_busy or self.active or self.closing:
            return
        profile=self.pc_profile
        self.pc_result_file=''
        self.set_pc_targets([])
        if not profile:
            self.line('请先选择相机与机械臂标定文件')
            return
        self.summary.set('正在采集 RGB-D 并识别青果')
        def analyze():
            import pc_pick
            targets=pc_pick.capture_targets(profile)
            active=[t for t in targets if t.extend_id==AXES['伸缩']]
            return active,f'分析完成，ID3 可达青果 {len(active)} 个'
        self.pc_worker(analyze,uses_camera=True)

    def send_pc(self):
        if self.pc_busy or self.active or self.closing:
            return
        index=self.pc_target_box.current()
        if index<0:
            self.line('请选择已分析的青果')
            return
        if not self.pc_port.get().strip():
            self.line('请在「摘取目标」选择 F407 串口')
            return
        selected=self.pc_targets[index]
        profile=self.pc_profile
        source=self.pc_result_file
        self.set_pc_targets([])
        recapture=not source and not 0<=time.time()-selected.captured<=1
        def resolve():
            import pc_pick
            if source:
                target=pc_pick.read_result(source,selected.extend_id)
                if ((target.track_id,target.extend_id,target.mark)!=(selected.track_id,selected.extend_id,selected.mark)
                        or target.captured is None or target.captured<selected.captured or abs(target.extension_dmm-selected.extension_dmm)>150):
                    raise ValueError('视觉输出已更换目标或果实移动，请重新选果')
                return target
            return pc_pick.reacquire(selected,pc_pick.capture_targets(profile)) if recapture else selected
        self.start_send(resolve,uses_camera=recapture)

    def start_send(self,resolve,*,uses_camera=False):
        port=self.pc_port.get().strip()
        if not port:
            self.line('请在「摘取目标」选择 F407 串口')
            return
        self.pc_job=max(self.pc_job+1,int((time.time()-1735689600)*10))
        job=self.pc_job
        self.summary.set(f'正在向 {port} 发送任务 {job}')
        def send():
            import pc_pick
            import serial
            target=resolve()
            require_pc_pick_axis(target.extend_id)
            if self.pc_cancel.is_set():
                return None,'已取消发送'
            with serial.Serial(port,115200,timeout=.12,write_timeout=.4) as uart:
                reply=pc_pick.submit(uart,target,job,cancel=self.pc_cancel)
            return None,f'任务 {job} · {target.label()} · {reply}'
        self.pc_worker(send,uses_camera=uses_camera)

    def line(self, text):
        self.log.configure(state='normal')
        self.log.insert('end', time.strftime('%H:%M:%S')+'  '+text+'\n')
        self.log.see('end')
        self.log.configure(state='disabled')

    def run(self, kind, action, fruit=None):
        if self.active or self.pc_busy or self.closing:
            return
        node = int(self.nodes[kind].get())
        if action == 'reference':
            where = '机械最顶端' if kind == '升降' else '最内端'
            if not messagebox.askokcancel('确认机械基准', f'ID{node} 已停在{where}？确认后将记录这个位置。', parent=self.root):
                return
        degrees = None
        if action in ('out', 'in'):
            if not self.ext_mm.get().strip() or not self.ext_step.get().strip():
                self.line(f'ID{node} 请填写大于 0 的点动距离或角度')
                return
            degrees = self.ext_step.get()
            if float(degrees) > motor.EXT_TRAVEL_DEG[node]:
                self.line(f'ID{node} 单次点动距离超过 {motor.EXT_TRAVEL_MM} mm 行程')
                return
        elif action == 'pull':
            degrees = self.pull_step.get()
        try:
            args = action_args(node, action, fruit=fruit, degrees=degrees,
                               bottom=LIMITS[self.limits[node].get()] if kind == '升降' else 'unassigned',
                               limit_file=self.files.get(node))
        except (ValueError, KeyError) as exc:
            self.line(f'ID{node} 参数无效  {exc}')
            return
        self.start(args)

    def start(self, args):
        self.active = args
        self.last_node = args.id
        self.cancel = threading.Event()
        args.cancel = self.cancel
        for widget, _ in self.widgets:
            widget.configure(state='disabled')
        self.stop_button.configure(state='normal', text=f'停止 ID{args.id}  Esc')
        title = f'ID{args.id}  {ACTION_NAMES[args.action]}'
        if args.action in ('out', 'in'):
            step_mm = args.degrees / motor.extension_deg_per_mm(args.id)
            title += f' · {step_mm:g} mm（{args.degrees:g}°）'
        if args.fruit:
            title += f' · 果{args.fruit}'
        self.summary.set(title)
        self.line(title)
        def worker():
            last = 0.
            def report(record):
                nonlocal last
                if record['stage'] in ('moving','close','release'):
                    now = time.monotonic()
                    if now-last < .09:
                        return
                    last = now
                self.events.put(('record', record))
            try:
                motor.run_logged(args, report)
            except motor.usb.core.USBError as exc:
                self.events.put(('error', f'USB-CAN 通信失败，请核对连接并关闭厂家上位机的 CAN。{exc}'))
            except TimeoutError as exc:
                self.events.put(('error', f'{exc}。请检查电机供电和 CAN 接线'))
            except Exception as exc:
                self.events.put(('error', str(exc)))
            finally:
                self.events.put(('done', None))
        threading.Thread(target=worker, daemon=False).start()

    def stop(self):
        if self.pc_busy:
            self.pc_cancel.set()
            self.retry_button.configure(state='disabled')
            if self.stop_button['state']=='normal':
                self.summary.set('正在停止当前操作')
            return
        if self.active:
            self.cancel.set()
            self.stop_pending = self.active.action in ('reference', 'enable', 'status')
            self.summary.set(f'正在停止 ID{self.active.id}')
        elif self.last_node is not None:
            self.start(action_args(self.last_node, 'stop'))

    def pump(self):
        while not self.events.empty():
            event, item = self.events.get_nowait()
            if event=='cycle_status':
                self.line(item)
                if not self.pc_cancel.is_set():
                    self.summary.set(item)
            elif event=='cycle_retry_wait':
                if not self.closing and not self.pc_cancel.is_set():
                    stage,result,guidance=item
                    self.retry_action=(stage,result)
                    caption='收至内端以便对位' if stage=='half_retracted' else '底盘已停稳 · 重抓'
                    self.retry_button.configure(text=caption,state='normal')
                    if guidance:
                        self.line(guidance)
            elif event in ('pc_result','sight_result','xyz_result','grasp_result'):
                self.pc_busy=False
                self.detach_once.set(False)
                self.retry_action=None
                self.retry_button.configure(text='继续重抓',state='disabled')
                self.preview.paused=self.closing
                targets,msg=item
                if event in ('sight_result','xyz_result'):
                    arm,serial,bands,options,self.sight_stroke=targets
                    self.sight_memory[(arm,serial)]=bands
                    self.sight_options=options
                    box=self.xyz_box if event=='xyz_result' else self.sight_box
                    box.configure(values=[s.label() for s in options])
                elif event=='grasp_result':
                    self.grasp_samples,self.grasp_calibration=targets
                    count=len(self.grasp_samples)
                    if self.grasp_calibration is None:
                        self.grasp_progress.set(f'ID1／ID3 示教 {min(count,4)}/4 · 核验 {max(count-4,0)}/3')
                    else:
                        self.grasp_progress.set(f'ID1／ID3 示教完成 · 核验最大误差 {self.grasp_calibration.error_mm:.1f} mm')
                    self.apply_xyz()
                elif targets is not None:
                    self.set_pc_targets(targets)
                self.summary.set(msg)
                self.line(msg)
                if event=='sight_result' and self.sight_options:
                    self.sight_box.current(0)
                    self.apply_sight()
                elif event=='xyz_result' and self.sight_options:
                    self.xyz_box.current(0)
                    self.apply_xyz()
                elif event=='xyz_result':
                    self.xyz_readout.set(msg)
                for widget,state in self.widgets:
                    widget.configure(state=state)
                self.stop_button.configure(state='normal' if self.last_node is not None else 'disabled',
                                           text='停止当前电机  Esc')
            elif event == 'record':
                m = item.get('motor')
                if m:
                    if self.active.id in motor.EXT_TRAVEL_DEG and self.active.id==int(self.nodes['伸缩'].get()):
                        zero=item.get('reference_deg')
                        if zero is not None:
                            angle=m['q']-zero
                            if -2<=angle<=motor.EXT_TRAVEL_DEG[self.active.id]+2:
                                stroke=max(0,min(motor.EXT_TRAVEL_MM,angle/motor.extension_deg_per_mm(self.active.id)))
                                self.ext_reach.set(f'回读滑台 {stroke:.1f} mm · 含爪总长 {jaw_reach_mm(stroke):.1f} mm')
                            else:
                                self.ext_reach.set('位置超出行程，含爪总长待核对')
                        elif item['stage'] in ('status','start','stopped','protective_stop'):
                            self.ext_reach.set('含爪总长待读取')
                    self.feedback.set(f"ID{self.active.id}    实际 {m['q']:.1f}°    目标 {m['target']:.1f}°    "
                                      f"{m['rpm']:.1f} rpm    {m['mA']} mA    "
                                      f"使能 {m['flags']&1}    堵转 {int(bool(m['flags']&4))}    保护 {int(bool(m['flags']&8))}")
                label = {'reference':'本次上电的基准已记录', 'enabled':'已使能', 'status':'状态已读取', 'arrived':'位置到达',
                         'stall_cleared':'堵转已解除 · 驱动已失能', 'stall_not_present':'当前无堵转',
                         'lower_limit_stop':'触及下限，已停止', 'closed':'夹爪接触后已停稳', 'complete':'松爪到位',
                         'stopped':'已停止', 'protective_stop':'已保护停机', 'top_contact_candidate':'检测到接触，核对实际顶端后点「确认顶端 A」',
                         'auto_home_saved':'上电自动回零已保存并回读一致',
                         'home_approach':'CCW 快速接近，目标为顶端下方 2000°',
                         'shuttle_homing':'CCW 低速连续寻顶 · 90 rpm', 'fault_disabled':'故障后已失能'}.get(item['stage'])
                if label:
                    self.summary.set(f'ID{self.active.id}  {label}')
                    self.line(label)
            elif event == 'error':
                self.summary.set(item)
                self.line(item)
            elif event == 'done':
                self.active = None
                if self.stop_pending:
                    self.stop_pending = False
                    self.start(action_args(self.last_node, 'stop'))
                else:
                    for widget, state in self.widgets:
                        widget.configure(state=state)
        if not self.closing:
            self.preview.poll()
        if self.closing and not self.active and not self.pc_busy and not self.preview_running():
            self.root.destroy()
        else:
            self.root.after(40, self.pump)

    def preview_running(self):
        return self.preview.thread is not None and self.preview.thread.is_alive()

    def close(self):
        self.closing = True
        self.pc_cancel.set()
        self.preview.pause('正在关闭相机')
        if self.active:
            self.stop()
        elif not self.pc_busy and not self.preview_running():
            self.root.destroy()


if __name__ == '__main__':
    root = tk.Tk()
    Console(root)
    root.mainloop()
