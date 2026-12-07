"""Join F407 acknowledged commands with X5 targets and the operator's harvest result."""
from datetime import datetime
import json
from pathlib import Path
import re
import struct
import threading
import subprocess
import tarfile
import tempfile
import os
import shutil

from field_learning import DATA, QUIET, load, save


def parse_record(line):
    end=re.fullmatch(r'ARMEND run=(\d+) token=(\d+) seq=(\d+) ms=(\d+) state=(done|empty|fault)',line)
    if end and int(end[1]) and int(end[2]):
        return dict(kind='end',run=int(end[1]),token=int(end[2]),seq=int(end[3]),ms=int(end[4]),state=end[5])
    m=re.fullmatch(r'ARMSTEP run=(\d+) token=(\d+) seq=(\d+) phase=([A-Z_]+) id=([135]) op=(CD|CB|C5) sent=(\d+) ack=(\d+) obs=(\d+) q10=(-?\d+/-?\d+/-?\d+) ma=(\d+/\d+/\d+) goal10=(-?\d+) args=([0-9a-fA-F]+)',line)
    if not m or not all(int(m[i]) for i in (1,2,3)) or len(m[13])!={'CD':30,'CB':22,'C5':16}[m[6]]:
        return None
    return dict(kind='step',run=int(m[1]),token=int(m[2]),seq=int(m[3]),phase=m[4],motor=int(m[5]),
                op=m[6],sent=int(m[7]),ack=int(m[8]),obs=int(m[9]),q=[int(i) for i in m[10].split('/')],
                ma=[int(i) for i in m[11].split('/')],goal10=int(m[12]),args=m[13])


def record_steps(records,root=DATA):
    for r in records:
        path=root/'control_steps'/f"{r['run']}-{r['token']}.jsonl"
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('a',encoding='utf8') as f:
            f.write(json.dumps(r)+'\n')


def decision(row,mark,vision):
    motor,op=row['motor'],row['op']
    goal=row['goal10']/10
    args=bytes.fromhex(row['args'])
    phase=row['phase']
    if motor==5 and op=='C5' and phase=='GRIP':
        _,slope,current,_,rpm=struct.unpack('>BHHBH',args)
        stage,action='grip',dict(current_ma=current,slope_ma_s=slope,rpm=rpm/10)
    elif motor==5 and op=='CB':
        _,rpm,_,_,_,ma=struct.unpack('>BHIBBH',args)
        stage,action='release' if phase=='RELEASE' else 'open',dict(target_deg=goal,rpm=rpm/10,limit_ma=ma)
    elif motor in (1,3) and op=='CD':
        _,acc,dec,rpm,_,_,_,ma=struct.unpack('>BHHHIBBH',args)
        action=dict(rpm=rpm/10,limit_ma=ma,accel=acc,decel=dec)
        if motor==1:
            stage='pull' if phase=='PULL' else 'lift'
            action['target_deg']=goal
        else:
            stage='retract' if phase in ('RETRACT','EMPTY_RETRACT') else 'extend'
            action['target_mm']=round(goal/61,2)
    else:
        raise ValueError('Unexpected motor or opcode')
    xyz=vision.get('camera_point_mm') or []
    return dict(stage=stage,motor_id=motor,accepted=True,observed_at=row['obs']/1000,command_at=row['sent']/1000,
                ack_at=row['ack']/1000,action=action,observation=dict(mark=mark,depth_mm=vision.get('surface_mm'),
                camera_x_mm=xyz[0] if len(xyz)==3 else None,fruit_height_mm=vision.get('height_mm'),
                lift_deg=row['q'][0]/10,slide_mm=round(row['q'][1]/610,2),jaw_deg=row['q'][2]/10,jaw_ma=row['ma'][2]))


def export_reviewed(root):
    from field_arm_rl import validate_episode
    runs=load(root/'runs.json',{})
    reviews=load(root/'outcomes.json',{})
    written=0
    for run,row in runs.items():
        attempts=row.get('attempts') or []
        if isinstance(attempts,dict):
            attempts=attempts.values()
        for a in attempts:
            review=reviews.get(f"{run}/{a.get('id')}",{})
            key=f"{run}-{a.get('token')}"
            trace=root/'control_steps'/f'{key}.jsonl'
            if type(review.get('success')) is not bool or not trace.is_file() or not a.get('pick_observation'):
                continue
            # A track can be attempted again at another stop. A target-only review
            # cannot label multiple attempts uniquely.
            if sum(s.get('id')==a.get('id') and bool(s.get('pick_observation')) for s in attempts)!=1:
                continue
            try:
                records=[json.loads(s) for s in trace.read_text(encoding='utf8').splitlines()]
                *steps,end=records
                if (end['kind']!='end' or not steps or any(s['kind']!='step' for s in steps)
                        or [s['seq'] for s in steps]!=list(range(1,end['seq']+1))
                        or any(str(s['run'])!=run or s['token']!=a['token'] for s in records)):
                    continue
                obj=dict(episode_id='wire-'+key,group_id='route-'+run,source='F407 ARMSTEP / X5 / human review',
                         outcome='detached' if review['success'] else 'missed',hardware_interrupted=end['state']=='fault',
                         end_at=end['ms']/1000,decisions=[decision(s,a['mark'],a['pick_observation']) for s in steps])
                validate_episode(obj)
            except (KeyError,ValueError,TypeError,struct.error):
                continue
            save(root/'arm_episodes'/f'wire-{key}.json',obj)
            written+=1
    return written


def sync_finished_vision(root):
    """Copy completed optical-motion journals over the same read-only SSH connection as the preview."""
    cache=root/'telemetry'
    cache.mkdir(parents=True,exist_ok=True)
    rows=load(root/'runs.json',{}).items()
    names=[f'right-{run}.jsonl' for run,r in rows if re.fullmatch(r'\d{1,10}',run) and
           r.get('phase') in ('done','fault') and not (cache/f'right-{run}.jsonl').exists()]
    if not names:
        return '已使用本机归档'
    try:
        with tempfile.TemporaryFile() as archive:
            remote='cd ~/projects/mango_robot/right_k1_runs && tar -czf - -- '+' '.join(names)
            ret=subprocess.run(['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=3','rdk-x5',remote],
                               stdout=archive,stderr=subprocess.DEVNULL,timeout=30,creationflags=QUIET)
            if ret.returncode:
                # Some old summaries can outlive their remote jsonl. Tar still
                # archives the remaining files and emits a non-zero exit code.
                if archive.tell()==0:
                    return 'X5 归档不可用，使用已缓存数据'
            archive.seek(0)
            copied=0
            with tarfile.open(fileobj=archive,mode='r:gz') as pack:
                for member in pack:
                    if member.name not in names or not member.isfile() or not member.size:
                        continue
                    dest=cache/member.name
                    with pack.extractfile(member) as src, tempfile.NamedTemporaryFile(dir=cache,delete=False) as out:
                        shutil.copyfileobj(src,out)
                        tmp=out.name
                    os.replace(tmp,dest)
                    copied+=1
        return f'已同步 {copied} 份 X5 运动视觉记录'
    except (OSError,tarfile.TarError,subprocess.TimeoutExpired,EOFError):
        return 'X5 归档暂不可用，使用已缓存数据'


class ControlLearner:
    def __init__(self,root=DATA):
        self.root=Path(root)
        self.lock=threading.Lock()
        self.result=load(self.root/'control_policies/latest.json',{})
        self.status='complete' if self.result else 'idle'
        self.message=''

    def snapshot(self):
        with self.lock:
            return dict(status=self.status,message=self.message,result=self.result)

    def start(self):
        with self.lock:
            if self.status=='running':
                return
            self.status,self.message='running','正在匹配视觉、驱动应答和现场摘果结果'
        threading.Thread(target=self._run,daemon=True,name='field-control-training').start()

    def _run(self):
        try:
            import field_arm_rl
            import field_drive_rl
            count=export_reviewed(self.root)
            stamp=datetime.now().strftime('%Y%m%d-%H%M%S-%f')
            folder=self.root/'control_policies'/stamp
            result=dict(stamp=stamp,reviewed_episodes=count,vision_archive=sync_finished_vision(self.root))
            for name,module,title in [('arm',field_arm_rl,'升降、伸缩与夹爪'),('drive',field_drive_rl,'底盘横移')]:
                with self.lock:
                    self.message='正在按独立趟次训练和评估'+title
                model=module.fit_archive(telemetry_root=self.root)
                save(folder/(name+'.json'),model)
                if name=='drive':
                    result[name]=dict(method=model['algorithm']['name'],summary=model['dataset'],validation=model['evaluation'])
                else:
                    result[name]={k:model.get(k) for k in ('method','summary','validation')}
            save(self.root/'control_policies/latest.json',result)
            with self.lock:
                self.status,self.message,self.result='complete','已完成独立趟次评估',result
        except Exception as exc:
            with self.lock:
                self.status,self.message='failed',str(exc)
