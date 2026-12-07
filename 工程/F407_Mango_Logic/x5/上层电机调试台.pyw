"""Mouse controls for arm_usbcan. Launch with pythonw on Windows."""
import os
import queue
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import arm_usbcan as motor
from arm_geometry import PC_PICK_AXES

AXIS_ORDER = (3, 1, 5, 4, 2, 6)
COMMANDS = {'伸缩': [('向外伸 · CW','out'), ('向内收 · CCW','in')],
            '升降': [('上升 · CCW','up'), ('下降 · CW','down'), ('向上寻顶 · 限力矩','seek-top')],
            '夹爪': [('试合并停 · CW','close'), ('松开 · CCW','open'), ('夹紧后松开','cycle')]}
BOTTOM = {'未选择接线':'unassigned', '驱动左输入 · 高有效':'left-high', '驱动左输入 · 低有效':'left-low',
          '驱动右输入 · 高有效':'right-high', '驱动右输入 · 低有效':'right-low', 'F407 实时反馈文件':'f407'}
RAIL = [('degrees','相对角度','°'), ('rpm','速度上限','rpm'), ('current','电流上限','mA'),
        ('accel','加速度','rpm/s'), ('decel','减速度','rpm/s')]
GRIP = [('grip_ma','夹紧电流','mA'),('slope','电流斜率','mA/s'),('grip_rpm','夹紧限速','rpm'),
        ('open_deg','松开角度','°'),('open_rpm','松开限速','rpm'),('open_ma','松开限流','mA'),
        ('close_limit','夹紧行程上限','°'),('close_seconds','夹紧时限','s'),('open_seconds','松开时限','s')]
LABELS = {'log_file':'记录文件','start':'驱动反馈','status':'回读完成','settings':'本次参数',
          'position_accepted':'驱动已受理位置指令','arrived':'滑台已到位','close_accepted':'驱动已受理合爪',
          'release_accepted':'驱动已受理松爪','closed':'合爪接触并停止','complete':'松爪到位',
          'interrupted':'动作中断','error':'调试结果','protective_stop':'已保护停机','restored':'通信超时设置已恢复',
          'enabled':'驱动已使能','stopped':'已停止','reference':'已记录本次上电的机械基准',
          'lower_limit_stop':'触及下限，已停','top_contact_candidate':'寻顶检测到接触，请核对实际顶端',
          'seek_top':'已开始限程寻顶','heartbeat_unverified':'通信超时设置回读异常',
          'shuttle_leg':'正在前往','shuttle_cycle':'往返完成','shuttle_homing':'正在确认本次上电的顶端 A',
          'supply_fault':'总线电压回报异常','fault_disabled':'故障后已确认失能'}


class Bench:
    def __init__(self, root):
        self.root = root
        root.title('芒果疏果机器人 · 上层电机调试台')
        root.geometry('1020x715')
        root.minsize(925, 630)
        style = ttk.Style(root)
        style.theme_use('clam')
        root.configure(background='#f1f4f3')
        style.configure('.', font=('Microsoft YaHei UI',10), background='#f1f4f3', foreground='#18352c')
        style.configure('TButton', padding=(10,6))
        style.configure('Primary.TButton', background='#176749',foreground='white')
        style.map('Primary.TButton',background=[('active','#10543b')])
        style.configure('Stop.TButton', background='#a53c32',foreground='white')
        style.map('Stop.TButton',background=[('active','#8a3029')])
        style.configure('Info.TLabel',foreground='#49685c')
        self.node = 5
        self.busy = self.closing = False
        self.next_poll = 0
        self.events = queue.Queue()
        self.cancel = threading.Event()
        self.live = tk.BooleanVar()
        self.station = {}
        self.values = {}
        self.bottom_choices = {}
        self.bottom_files = {}
        self.repeats = tk.StringVar(value='1')
        self.last_log = ''
        self.motion_buttons = []
        self.header = ttk.Frame(root, padding=(20,14,20,9))
        self.header.pack(fill='x')
        ttk.Label(self.header,text='上层电机调试台',font=('Microsoft YaHei UI',19,'bold')).pack(side='left')
        ttk.Label(self.header,text='USB-CAN  /  500 kbit/s  /  X 固件',style='Info.TLabel').pack(side='right')
        body = ttk.Frame(root,padding=(20,0,20,12)); body.pack(fill='both',expand=True)
        body.columnconfigure(1,weight=1);body.rowconfigure(0,weight=1)
        side = ttk.Frame(body,padding=(0,4,18,0));side.grid(row=0,column=0,sticky='nsew')
        ttk.Label(side,text='电机',font=('Microsoft YaHei UI',12,'bold')).pack(anchor='w',pady=5)
        self.axes = tk.Listbox(side,exportselection=False,width=24,height=9,font=('Microsoft YaHei UI',11),
                               relief='flat',bg='#ffffff',fg='#234439',selectbackground='#176749',activestyle='none')
        self.axes.pack(fill='x')
        for n in AXIS_ORDER:
            group,axis,size=motor.AXES[n]
            axis_group = '另一轴' if n == 2 else (group if n == 1 else group+'组')
            self.axes.insert('end',f'{axis_group}   ID{n}   {axis}   {size}步进')
        self.axes.selection_set(2);self.axes.bind('<<ListboxSelect>>',self.select)
        self.live_check=ttk.Checkbutton(side,text='连续读取所选轴',variable=self.live)
        self.live_check.pack(anchor='w',pady=(12,4))
        self.read=ttk.Button(side,text='读取状态',command=lambda:self.run('status'));self.read.pack(fill='x',pady=3)
        self.enable=ttk.Button(side,text='使能所选轴',command=lambda:self.run('enable'));self.enable.pack(fill='x',pady=3)
        ttk.Button(side,text='停止所选轴',style='Stop.TButton',command=self.stop).pack(fill='x',pady=(14,4))
        ttk.Button(side,text='打开调试记录',command=lambda:os.startfile(motor.log_directory())).pack(fill='x',pady=3)
        self.main=ttk.Frame(body);self.main.grid(row=0,column=1,sticky='nsew')
        self.main.columnconfigure(0,weight=1);self.main.rowconfigure(4,weight=1)
        self.title=ttk.Label(self.main,font=('Microsoft YaHei UI',15,'bold'));self.title.grid(row=0,column=0,sticky='w',pady=5)
        self.telemetry=tk.StringVar(value='待读取')
        ttk.Label(self.main,textvariable=self.telemetry,style='Info.TLabel',wraplength=680).grid(row=1,column=0,sticky='w',pady=(0,7))
        self.params=ttk.LabelFrame(self.main,text='运动参数',padding=(9,6));self.params.grid(row=2,column=0,sticky='ew')
        self.controls=ttk.Frame(self.main);self.controls.grid(row=3,column=0,sticky='ew',pady=9)
        logframe=ttk.LabelFrame(self.main,text='运行记录',padding=5);logframe.grid(row=4,column=0,sticky='nsew')
        self.console=tk.Text(logframe,height=6,wrap='word',state='disabled',font=('Microsoft YaHei UI',9),
                             bg='#ffffff',fg='#244038',relief='flat')
        scroll=ttk.Scrollbar(logframe,command=self.console.yview);scroll.pack(side='right',fill='y')
        self.console.configure(yscrollcommand=scroll.set);self.console.pack(fill='both',expand=True)
        self.update_axis();root.protocol('WM_DELETE_WINDOW',self.close);root.after(35,self.pump)

    def select(self, _event):
        ids=self.axes.curselection()
        if not ids or self.busy:return
        self.node=AXIS_ORDER[ids[0]];self.telemetry.set('待读取');self.update_axis()

    def update_axis(self):
        n=self.node;group,kind,size=motor.AXES[n]
        for w in (*self.params.winfo_children(),*self.controls.winfo_children()):w.destroy()
        self.motion_buttons.clear()
        side = '另一轴' if n == 2 else (group if n == 1 else group+'组')
        self.title.configure(text=f'{side} {kind}   ·   ID{n}')
        self.lock(False)
        if n not in PC_PICK_AXES:
            ttk.Label(self.params,text='此轴暂停动作，可读取状态或手动停机。').grid(row=0,column=0,padx=6,pady=5)
            return
        config=motor.parameters(['status','--id',str(n)])
        fields=GRIP if kind=='夹爪' else list(RAIL)
        if kind=='升降':fields += [('slope','寻顶电流斜率','mA/s'),('close_seconds','寻顶时限','s')]
        if n not in self.station:
            self.station[n]={k:tk.StringVar(value=format(getattr(config,k),'g')) for k,_,_ in fields}
        self.values=self.station[n]
        for i,(key,label,unit) in enumerate(fields):
            row,col=divmod(i,3)
            box=ttk.Frame(self.params,padding=(2,3));box.grid(row=row,column=col,sticky='ew',padx=4)
            ttk.Label(box,text=label+'  ('+unit+')').pack(anchor='w')
            ttk.Entry(box,textvariable=self.values[key],width=14).pack(anchor='w')
        for col in range(3):self.params.columnconfigure(col,weight=1)
        row=(len(fields)+2)//3
        if n==5:
            ttk.Label(self.params,text='松开角度从当前实测位置算起。2000 mA 已实测松果，实际到位以编码器回读为准。',style='Info.TLabel').grid(row=row,column=0,columnspan=3,sticky='w',padx=6,pady=5)
        if kind!='夹爪':
            travel='20200°' if kind=='升降' else '12200°'
            ttk.Label(self.params,text=f'T 型加减速位置模式  ·  全行程 {travel}',style='Info.TLabel').grid(row=row,column=0,columnspan=3,sticky='w',padx=6,pady=5)
        if kind=='升降':
            marks = '    '.join(f'果{code}（{mark.label}） CW {mark.cw_deg_from_top}°'
                                for code, mark in motor.LIFT_FRUIT_MARKS.items())
            row += 1
            ttk.Label(self.params,text=f'距 ID{n} 顶端 A：{marks}').grid(row=row,column=0,columnspan=3,sticky='w',padx=6,pady=3)
            self.bottom_choices.setdefault(n,tk.StringVar(value='未选择接线'))
            b=ttk.Combobox(self.params,values=list(BOTTOM),state='readonly',width=20,textvariable=self.bottom_choices[n])
            ttk.Label(self.params,text='已核对的下限来源').grid(row=row+1,column=0,sticky='w',padx=6)
            b.grid(row=row+1,column=1,sticky='w')
            ttk.Button(self.params,text='选择 F407 反馈文件',command=self.pick_limit).grid(row=row+1,column=2)
        if n==1:
            row+=2
            ttk.Label(self.params,text=f'往返调试点 B：距顶端 A {motor.ID1_POINT_B:g}°').grid(row=row,column=0,columnspan=2,sticky='w',padx=6)
            cycle_box=ttk.Frame(self.params)
            cycle_box.grid(row=row,column=2,sticky='w')
            ttk.Label(cycle_box,text='往返次数（0 为连续）').pack(side='left')
            ttk.Entry(cycle_box,textvariable=self.repeats,width=5).pack(side='left')
        actions=list(COMMANDS[kind])
        if kind!='夹爪':
            actions.append(('标记当前为'+('顶端' if kind=='升降' else '内端'),'reference'))
        if n==1:
            actions.append(('A → B → A 往返','shuttle'))
        for i,(label,act) in enumerate(actions):
            btn=ttk.Button(self.controls,text=label,style=('Primary.TButton' if i==0 else 'TButton'),
                           command=lambda a=act:self.run(a))
            btn.pack(side='left',padx=(0,5));self.motion_buttons.append(btn)

    def pick_limit(self):
        name=filedialog.askopenfilename(title='实时下限反馈文件',filetypes=[('JSON','*.json')])
        if name:self.bottom_files[self.node]=name;self.line('下限数据文件 '+name)

    def line(self,text):
        self.console.configure(state='normal');self.console.insert('end',time.strftime('%H:%M:%S')+'  '+text+'\n')
        self.console.see('end');self.console.configure(state='disabled')

    def lock(self,on):
        self.busy=on
        self.read.configure(state='disabled' if on else 'normal')
        movable=self.node in PC_PICK_AXES
        for b in [self.enable,*self.motion_buttons]:b.configure(state='normal' if movable and not on else 'disabled')
        self.axes.configure(state='disabled' if on else 'normal')

    def run(self,act,quiet=False):
        if self.busy:return
        if act not in ('status','stop') and self.node not in PC_PICK_AXES:
            self.line(f'ID{self.node} 已暂停动作。');return
        if act=='reference' and not messagebox.askokcancel('确认机械基准','滑台已停在实际机械基准处？此按钮只记录当前位置。',parent=self.root):return
        args=motor.parameters([act,'--id',str(self.node)])
        try:
            if act not in ('status','stop','enable','reference'):
                for field,entry in self.values.items():
                    cast = int if field in ('current','accel','decel','slope','grip_ma','open_ma') else float
                    setattr(args,field,cast(entry.get()))
                if self.node in self.bottom_choices:args.bottom=BOTTOM[self.bottom_choices[self.node].get()]
                args.limit_file=self.bottom_files.get(self.node)
                if act=='shuttle':args.repeats=int(self.repeats.get())
            motor.validate(args)
        except (ValueError,TypeError) as exc:
            self.line('参数无效  '+str(exc));return
        self.cancel=threading.Event();args.cancel=self.cancel
        self.lock(True);self.running_action=act
        def worker():
            last=0.
            def report(r):
                nonlocal last
                if r['stage'] in ('close','release','moving'):
                    if time.monotonic()-last<.09:return
                    last=time.monotonic()
                self.events.put(('record',r,quiet))
            try:
                if quiet:motor.execute(args,report)
                else:motor.run_logged(args,report)
            except Exception as exc:self.events.put(('failure',str(exc),quiet))
            finally:self.events.put(('done',None,quiet))
        threading.Thread(target=worker,daemon=False).start()

    def stop(self):
        if self.busy:
            self.live.set(False);self.cancel.set()
            if self.running_action in ('status','reference','enable'):
                self.stop_pending=True
            self.line('正在停止所选轴')
        else:self.run('stop')

    def pump(self):
        while not self.events.empty():
            event,r,quiet=self.events.get()
            if event=='record':
                m=r.get('motor')
                if m:
                    flags=m['flags']
                    self.telemetry.set(f"实际 {m['q']:.1f}°    目标 {m['target']:.1f}°    {m['rpm']:.1f} rpm    "
                        f"{m['mA']} mA    {'已使能' if flags&1 else '已失能'}    堵转 {int(bool(flags&4))}    保护 {int(bool(flags&8))}")
                stage=r['stage']
                if not quiet and stage not in ('moving','close','release'):
                    extra=r.get('reason', r.get('path',''))
                    if 'travel_deg' in r:extra=f"{r['travel_deg']:.1f}°"
                    if 'release_deg' in r:extra=f"{r['release_deg']:.1f}°"
                    if stage=='shuttle_leg':extra=f"{r['point']}  ·  距顶端 {r['offset']:g}°"
                    if stage=='shuttle_cycle':extra=f"第 {r['cycle']} 次"
                    self.line(LABELS.get(stage,stage)+('  '+str(extra) if extra else ''))
            elif event=='failure':
                if quiet:self.live.set(False)
                self.line(str(r))
            else:
                self.lock(False);self.next_poll=time.monotonic()+.65
                if getattr(self,'stop_pending',False):
                    self.stop_pending=False;self.run('stop')
        if self.closing and not self.busy:self.root.destroy();return
        if not self.closing and self.live.get() and not self.busy and time.monotonic()>=self.next_poll:self.run('status',True)
        self.root.after(35,self.pump)

    def close(self):
        self.closing=True;self.live.set(False)
        if self.busy:self.cancel.set()
        else:self.root.destroy()


if __name__=='__main__':
    app=tk.Tk()
    Bench(app)
    app.mainloop()
