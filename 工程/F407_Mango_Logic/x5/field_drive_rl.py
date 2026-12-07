"""Offline, support-constrained fitted Q iteration for logged chassis speed bands.

Only imports Python's standard library. No serial, network, motor or deployment API.
"""
import argparse
from bisect import bisect_left
from collections import Counter, defaultdict
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
from statistics import mean, median_low
import tarfile
import zipfile


ROOT = Path(__file__).resolve().parents[3]
GAMMA_PER_S = .85
BACKUPS = 6
MIN_RUNS = 2
SH = re.compile(r'^(\d+\.\d+) SH RUN leg=(\d+) dir=(-?1) cmd=(-?\d+) v=(-?\d+) f=(-?\d+) yaw=(-?\d+) FBLR=(-?\d+)/(-?\d+)/(-?\d+)/(-?\d+) why=(.*?) rev=SHUTTLE75R22$')


def load_json(path, default):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8-sig'))
    except (OSError, UnicodeError, ValueError):
        return default


def json_rows(lines):
    for line in lines:
        try:
            row = json.loads(line)
        except (ValueError, UnicodeError):
            continue
        if isinstance(row, dict):
            yield row


def finite(x):
    return type(x) in (float,int) and math.isfinite(x)


@dataclass(frozen=True)
class Transition:
    run: str
    state: str
    command: int
    next_state: str
    dt: float
    progress: float
    yaw_deg: float
    delta_speed: float
    stable_stop: bool
    reference: str

    @property
    def action(self):
        # Labels describe intervals; the representative reported for each
        # supported cell is an actual recorded command, never an interpolant.
        return next((f'{lo}-{hi}' for lo,hi in
                    ((0,0),(1,60),(61,180),(181,350),(351,550))
                    if lo<=self.command<=hi),'551+')

    @property
    def reward(self):
        # A unit of reward per 100 mm of independently observed approach.
        return (self.progress/100. - .35*self.dt - .08*self.dt*abs(self.yaw_deg)
                - .002*self.delta_speed + float(self.stable_stop))


def fit_q(samples):
    """Tabular finite-horizon FQI, averaging per run before averaging runs."""
    groups=defaultdict(lambda:defaultdict(list))
    for e in samples:
        groups[(e.state,e.action)][e.run].append(e)
    q={}
    for _ in range(BACKUPS):
        value={}
        for (s,a),v in q.items():
            if len(groups[s,a])>=MIN_RUNS:
                value[s]=max(value.get(s,-math.inf),v)
        q={key:mean(mean(e.reward + (0 if e.stable_stop else
               GAMMA_PER_S**e.dt * value.get(e.next_state,0.))
               for e in batch) for batch in runs.values()) for key,runs in groups.items()}
    return q,groups


def legacy_samples(archive, evidence):
    path=archive/'F407_直行测试_CAN1/Build/Course/baselines/R26_R22_lateral_baseline.zip'
    if not path.is_file():
        return []
    with zipfile.ZipFile(path) as z:
        baseline=json.loads(z.read('baseline.json'))
        name=next(n for n in z.namelist() if n.endswith('/uart.log'))
        lines=z.read(name).decode().splitlines()
        settings=json.loads(z.read(name.replace('uart.log','setup.json')))['settings']
    info=dict(kind='R22_SHUTTLE',source=str(path),member=name,settings=settings,
              revision=baseline['measured_controller'],packaged_firmware=baseline['firmware'],
              packaged_firmware_board_tested=baseline['board_tested_r26'])
    evidence.append(info)
    grouped=defaultdict(list)
    for line in lines:
        m=SH.match(line)
        if not m: continue
        t,leg,sign,cmd,vel,_,yaw,front,_,left,right,why=m.groups()
        if int(leg)==0 or why=='SHUTTLE': continue  # approach to initial wall, partial leg
        # In the legacy shuttle dir<0 is body-left, unlike the R31 route enum.
        direction='left' if sign=='-1' else 'right'
        run=f'R22/{int(leg):02d}/{direction}'
        grouped[run].append((float(t),int(cmd),int(vel),int(yaw)/100,
                             int(left if sign=='-1' else right),why,int(front)))
    out=[]
    for run,rows in sorted(grouped.items()):
        direction=run.split('/')[-1]
        def state(d,v):
            band='dock' if d<=100 else 'near' if d<=220 else 'approach'
            return f'R22/{direction}/{band}/'+('slow' if abs(v)<=80 else 'rolling')
        for a,b in zip(rows,rows[1:]):
            ta,cmd,v,_,d,why,_=a
            tb,next_cmd,next_v,yaw,next_d,next_why,_=b
            dt=tb-ta
            # This close wall is the endpoint explicitly selected by the R22
            # controller. Reject the CH7 GAP phase (changing reflector), as
            # well as UART bursts, large gaps, and inconsistent range jumps.
            accepted={'CH7 APPROACH','END ALIGN','ROUND WAIT'}
            if (why not in accepted or next_why not in accepted or why=='ROUND WAIT'
                    or not .08<=dt<=1.05 or not (45<=d<=500 and 45<=next_d<=500)
                    or abs(next_d-d)>600*dt+12 or abs(yaw)>4 or cmd<0 or next_cmd<0):
                continue
            stable=(abs(next_d-75)<=6 and abs(next_v)<=12 and next_cmd==0 and abs(yaw)<=1.5
                    and next_why in {'END ALIGN','ROUND WAIT'})
            out.append(Transition(run,state(d,v),cmd,state(next_d,next_v),dt,
                    abs(d-75)-abs(next_d-75),yaw,abs(next_v-v),stable,'destination_tof_mm'))
            if stable: break
    info.update(logged_legs=len(grouped),eligible_transitions=len(out))
    return out


def modern_drive_rows(records):
    """Real F407 ROWDRV board times; ignore mixed/partial UART lines and repeated snapshots."""
    by_run=defaultdict(dict)
    for row in records:
        line=row.get('rx','')
        if not line.startswith('ROWDRV ') or not re.search(r' rpm=-?\d+/-?\d+/-?\d+/-?\d+$',line):
            continue
        v=dict(re.findall(r'(\w+)=(-?[\d/-]+)',line))
        try:
            if v['pose']!='1' or v['ph'] not in ('1','2'):
                continue
            by_run[v['run']][int(v['t'])]=dict(t=int(v['t']),phase=int(v['ph']),
                command=-int(v['cmdFL'].split('/')[1]),speed=-int(v['velFL'].split('/')[1]),
                yaw=int(v['yaw10'])/10.)
        except (KeyError,ValueError,IndexError):
            continue
    return by_run


def camera_poses(records):
    poses={}
    for row in records:
        m=row.get('capture_motion') or {}; bg=row.get('background_pose') or {}
        at=row.get('capture_monotonic_s'); t=m.get('board_ms')
        if (row.get('serial')!='AY4J53100HG' or not m.get('pose_valid')
                or m.get('phase') not in ('scout','approach') or not finite(t)
                or not bg.get('valid') or not finite(at) or not finite(bg.get('frame_s'))
                or abs(at-bg['frame_s'])>.002 or not finite(bg.get('inliers')) or bg['inliers']<14
                or not finite(bg.get('median_error_mm')) or bg['median_error_mm']>7):
            continue
        try:
            x=bg['anchor_from_camera'][0][3]
        except (KeyError,TypeError,IndexError):
            continue
        if finite(x) and finite(m.get('v_mm_s')) and type(bg.get('segment')) is int:
            poses[t]=(bg['segment'],-x,m['v_mm_s'],m['phase'])  # local optical anchor, not ground tape
    return poses


def interpolate(poses,times,t):
    i=bisect_left(times,t)
    if i<len(times) and t==times[i]: return poses[t]
    if not 0<i<len(times): return None
    ta,tb=times[i-1:i+1]
    a,b=poses[ta],poses[tb]
    if a[0]!=b[0] or a[3]!=b[3] or tb-ta>500: return None
    return a[0],a[1]+(b[1]-a[1])*(t-ta)/(tb-ta)


def modern_samples(run,drive,poses):
    out=[];times=sorted(poses)
    rows=[drive[k] for k in sorted(drive)]
    for i,a in enumerate(rows):
        # Evaluate each actual command once, through the next RGB-D sample.
        # Feedback velocity at exposure is paired on the board clock; no
        # assumed command continuity across the approx. 1 s UART poll gap.
        j=bisect_left(times,a['t']+80)
        if j>=len(times): continue
        end=times[j]
        if i+1<len(rows) and rows[i+1]['t']<end: continue
        dt=(end-a['t'])/1000.
        if not .08<=dt<=.5 or a['command']<0: continue
        p,q=interpolate(poses,times,a['t']),poses[end]
        if p is None or q is None or p[0]!=q[0]: continue
        if q[3]!=('scout' if a['phase']==1 else 'approach'): continue
        if abs(q[1]-p[1])>650*dt+20: continue
        def state(v):
            return 'R31/right/'+q[3]+('/slow' if abs(v)<=80 else '/rolling')
        out.append(Transition('R31/'+run,state(a['speed']),a['command'],state(q[2]),dt,q[1]-p[1],
                              a['yaw'],abs(q[2]-a['speed']),False,'background_optical_minus_x_mm'))
    return out


def summarize(samples):
    q,groups=fit_q(samples)
    rows=[]
    for (state,action),v in sorted(q.items()):
        runs=groups[state,action]
        observed=[e.command for batch in runs.values() for e in batch]
        rows.append(dict(state=state,action_band_mm_s=action,recorded_command_mm_s=median_low(observed),
                    n=len(observed),runs=len(runs),q=round(v,4)))
    return rows


def evaluate(samples):
    # Leave whole physical legs/runs out. No random neighboring frame split.
    errors=[];matches=0;decisions=0;held=[];votes=defaultdict(list)
    for run in sorted({e.run for e in samples}):
        train=[e for e in samples if e.run!=run]; test=[e for e in samples if e.run==run]
        q,groups=fit_q(train)
        values=defaultdict(dict)
        for (state,act),score in q.items():
            if len(groups[state,act])>=MIN_RUNS: values[state][act]=score
        for state in {e.state for e in test}:
            if len(values[state])>=2:
                votes[state].append(max(values[state],key=values[state].get))
        supported=0
        for e in test:
            if e.action not in values[e.state]: continue
            supported+=1
            nxt=max(values[e.next_state].values(),default=0.)
            errors.append(abs(q[e.state,e.action]-e.reward-
                        (0 if e.stable_stop else GAMMA_PER_S**e.dt*nxt)))
            if len(values[e.state])>1:
                decisions+=1
                matches+=max(values[e.state],key=values[e.state].get)==e.action
        held.append(dict(run=run,n=len(test),supported=supported,
                         logged_reward_sum=round(sum(e.reward for e in test),3)))
    return dict(split='leave_one_physical_leg_or_run_out',folds=held,
          held_rows=len(samples),supported_held_rows=len(errors),
          supported_td_mae=round(mean(errors),4) if errors else None,
          held_with_action_overlap=decisions,greedy_matches_logged=matches,
          fold_winners=dict(votes),measured_policy_return=None)


def candidate_actions(table,evaluation):
    """Publish a provisional ranking only if repeated leave-one-run-out fits agree."""
    rows=defaultdict(list)
    for cell in table:
        if cell['runs']>=3: rows[cell['state']].append(cell)
    result=[]
    for state,options in sorted(rows.items()):
        if len(options)<2: continue
        ordered=sorted(options,key=lambda x:x['q'],reverse=True)
        best=ordered[0]
        votes=evaluation['fold_winners'].get(state,[])
        if best['q']>ordered[1]['q'] and len(votes)>=3 and all(v==best['action_band_mm_s'] for v in votes):
            result.append(dict(state=state,band_mm_s=best['action_band_mm_s'],
                observed_example_mm_s=best['recorded_command_mm_s'],agreeing_folds=len(votes)))
    return result


def fit_archive(workspace=None,*,telemetry_root=None):
    root=Path(workspace or ROOT)
    engineering=root/'工程'
    logs=engineering/'整车调试交接/实测记录/2026-11-29'
    evidence=[]; samples=legacy_samples(engineering,evidence)
    recent=logs/'R31_10_起步确认'
    records=[]
    for path in sorted(recent.glob('*续录*.jsonl')):
        with path.open(encoding='utf-8-sig') as src: records.extend(json_rows(src))
    drives=modern_drive_rows(records)
    telemetry=Path(telemetry_root or Path(os.getenv('LOCALAPPDATA',Path.home()))/'MangoRobot/无线采摘工作台')
    cache=telemetry/'telemetry'
    if cache.is_dir():
        for path in sorted(cache.glob('*.jsonl')):
            if not path.stem.isdecimal(): continue
            with path.open(encoding='utf-8-sig') as f:
                seen=Counter()
                for r in json_rows(f):
                    c=r.get('chassis') or {}; d=c.get('drive') or {}; route=c.get('route') or {}
                    if not d.get('pose_valid') or d.get('run_id')!=route.get('run_id'): continue
                    seen['pose_snapshots']+=1
                    if (route.get('direction')!=-1 or not finite(d.get('board_ms')) or not finite(d.get('yaw_deg'))
                            or d.get('phase') not in (1,2)): continue
                    try:
                        t=int(d['board_ms']);run=str(d['run_id'])
                        drives[run][t]=dict(t=t,phase=d['phase'],command=-d['cmd_mm_s'][1],
                                            speed=-d['feedback_mm_s'][1],yaw=d['yaw_deg'])
                    except (KeyError,TypeError,IndexError): continue
                    seen['registered_snapshots']+=1
                evidence.append(dict(kind='PC_ROWDRV',source=str(path),counts=dict(seen)))
    camera={}
    for path in sorted(recent.glob('X5实车两趟*.tar.gz')):
        with tarfile.open(path,'r:gz') as tar:
            for m in tar.getmembers():
                match=re.fullmatch(r'right-(\d+)\.jsonl',Path(m.name).name)
                if match and m.isfile():
                    with tar.extractfile(m) as f: camera[match[1]]=camera_poses(json_rows(f))
    for path in sorted(cache.glob('right-*.jsonl')):
        with path.open(encoding='utf-8-sig') as f:
            camera[path.stem[6:]]=camera_poses(json_rows(f))
    for run in sorted(set(drives)|set(camera)):
        batch=modern_samples(run,drives.get(run,{}),camera.get(run,{}))
        samples.extend(batch)
        evidence.append(dict(kind='R31_right_camera_and_ROWDRV',run=run,
              registered_drive_frames=len(drives.get(run,{})),usable_camera_frames=len(camera.get(run,{})),
              transitions=len(batch)))
    forward=next((logs/'R31_11_直行一米').glob('*实测摘要*.json'),None)
    if forward:
        d=load_json(forward,{})
        evidence.append(dict(kind='FORWARD_endpoint_only',run=d.get('run'),tape_mm=d.get('fixed_target_tape_ground_mm'),
            wheel_mm=d.get('raw_at_done_mm'),laser_delta_mm=d.get('laser_FBLR_delta_mm'),
            same_reflector_verified=d.get('same_reflector_verified'),transitions=0))
    table=summarize(samples); evaluation=evaluate(samples)
    return dict(schema='chassis.offline_fqi.v1',mode='offline',deployable=False,
          algorithm=dict(name='support-constrained tabular fitted Q iteration',backups=BACKUPS,
                         discount_per_second=GAMMA_PER_S,minimum_runs_to_bootstrap=MIN_RUNS),
          sources=evidence,dataset=dict(transitions=len(samples),runs=len({e.run for e in samples}),
                         reference_counts=dict(Counter(e.reference for e in samples))),
          evaluation=evaluation,policy=dict(selected=None,rows=table,
                         historical_candidates=candidate_actions(table,evaluation),
                         reason='No separately measured outcome for a changed field policy.'),
          reward='delta independent progress mm /100 - 0.35*seconds - 0.08*abs(yaw_deg)*seconds - 0.002*abs(delta wheel speed mm/s) + 1 for confirmed wall stop',
          scope='Observed lateral speed bands only. No variation sufficient to learn motor current, torque, gains or acceleration.',
          limits=['Endpoint laser approach and optical -X are separate reference domains. Neither is full-route ground tape.',
                  'Wheel speed differences describe smoothness; wheel distance is never a progress reward.',
                  'R22 legs share a session. No R26 duplicate trial, no unsupported action backup, no causal policy return.',
                  'Sparse ROWDRV snapshots record instantaneous orders. The command between polls is unobserved.'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace',type=Path)
    parser.add_argument('--telemetry-root',type=Path)
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    result=fit_archive(args.workspace,telemetry_root=args.telemetry_root)
    content=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)
    if args.out:
        from field_learning import save
        save(args.out,result)
    else: print(content)
