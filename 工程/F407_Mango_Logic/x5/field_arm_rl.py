"""Offline fitted Q iteration on reviewed ID1/3/5 picks. No device or motion interfaces."""
import argparse
import itertools
import json
import math
import os
import re
import struct
import tempfile
from collections import Counter, defaultdict
from pathlib import Path, PureWindowsPath
from statistics import mean, median

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
MODEL_FILE = HERE / 'field_models' / 'arm_q_v1.json'
LOCAL = Path(os.getenv('LOCALAPPDATA') or Path.home()) / 'MangoRobot'
MOTORS = dict(lift=1, open=5, extend=3, grip=5, pull=1, retract=3, release=5)
VALUE = dict(lift='target_deg', open='target_deg', extend='target_mm', grip='current_ma',
             pull='target_deg', retract='target_mm', release='target_deg')
OBS_KEYS = ('mark', 'depth_mm', 'camera_x_mm', 'lift_deg', 'slide_mm', 'jaw_deg', 'jaw_ma','fruit_height_mm')
PARAMS = {'target_deg','target_mm','current_ma','slope_ma_s','rpm','limit_ma','accel','decel'}
GAMMA, TIME_COST, INTERRUPTION_COST, MIN_TRIALS = .95, .01, .25, 3


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def load_model(path=None):
    return json.loads(Path(path or MODEL_FILE).read_text(encoding='utf-8-sig'))


def save_model(model, path=None):
    path = Path(path or MODEL_FILE)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', encoding='utf8', dir=path.parent, delete=False) as f:
        json.dump(model, f, ensure_ascii=False, allow_nan=False, indent=2)
        tmp = f.name
    os.replace(tmp, path)
    return path


def validate_episode(raw):
    """Accepted decisions only. All timestamps are seconds on one clock, including camera."""
    if raw.get('outcome') not in ('detached','missed'):
        raise ValueError('unconfirmed outcome')
    if not raw.get('episode_id') or not raw.get('group_id') or not number(raw.get('end_at')):
        raise ValueError('missing episode identity, evaluation group or end time')
    if type(raw.get('hardware_interrupted', False)) is not bool:
        raise ValueError('invalid hardware flag')
    decisions = []
    for d in raw.get('decisions', []):
        s = d.get('stage')
        if (s not in MOTORS or d.get('motor_id') != MOTORS[s] or d.get('accepted') is not True):
            raise ValueError('unconfirmed command or wrong motor')
        times = [d.get(k) for k in ('observed_at','command_at','ack_at')]
        if (not all(map(number,times)) or not times[0] <= times[1] <= times[2] <= raw['end_at']
                or (decisions and decisions[-1]['ack_at'] > times[1])):
            raise ValueError('timestamps conflict')
        obs = {k:v for k,v in d['observation'].items() if k in OBS_KEYS and number(v)}
        if obs.get('mark') not in (1,2,3) or (obs.get('mark')==3 and not number(obs.get('fruit_height_mm'))):
            raise ValueError('missing fruit mark')
        act = {k:v for k,v in d['action'].items() if k in PARAMS and number(v)}
        if VALUE[s] not in act or (s == 'grip' and 'slope_ma_s' not in act):
            raise ValueError('missing accepted action parameters')
        if s not in ('pull','retract','release'):
            # Contact of this attempt is only available after the grip command.
            obs.pop('jaw_ma', None)
            obs.pop('jaw_deg', None)
        decisions.append(dict(stage=s, motor_id=MOTORS[s], command_at=times[1], ack_at=times[2],
                              observed_at=times[0], accepted=True, observation=obs, action=act))
    if not decisions:
        raise ValueError('no acknowledged actions')
    return dict(episode_id=str(raw['episode_id']), group_id=str(raw['group_id']),
                source=str(raw.get('source','')), outcome=raw['outcome'],
                hardware_interrupted=raw.get('hardware_interrupted',False), end_at=raw['end_at'],
                decisions=decisions)


def _intent(msg):
    for pattern, stage in [('ID1 定位','lift'),('ID5 张开','open'),('ID3 从内端伸出','extend'),
                           ('ID5 合爪','grip'),('ID1 下拉','pull'),('ID3 带果收回','retract'),
                           ('ID5 在内端松爪','release')]:
        if pattern in msg:
            return stage
    return None


def _action(stage, row, msg):
    b = bytes.fromhex(row['data'])
    if stage == 'grip':
        _, slope, current, _, speed = struct.unpack('>BHHBH',b)
        return dict(current_ma=current, slope_ma_s=slope, rpm=speed/10)
    if stage in ('open','release'):
        _, speed, _, _, _, current = struct.unpack('>BHIBBH',b)
        return dict(target_deg=round(row['goal'],1), rpm=speed/10, limit_ma=current)
    _, acc, dec, speed, _, _, _, current = struct.unpack('>BHHHIBBH',b)
    target = row['target']
    if stage == 'extend':
        match = re.search(r'([\d.]+)\s*mm', msg)
        if not match or abs(float(match[1])-target/61) > .5:
            raise ValueError('slide target and status disagree')
        target = float(match[1])
    elif stage == 'retract':
        target /= 61.
    return {VALUE[stage]:round(target,1),'rpm':speed/10,'limit_ma':current,'accel':acc,'decel':dec}


def history_episode(path, outcome, group_id):
    rows = [json.loads(line) for line in path.read_text(encoding='utf-8-sig').splitlines() if line.strip()]
    # grasp_pose is written later. Only the camera values explicitly traced to an earlier
    # exposure may be reconstructed before that decision. Its jaw/lift snapshots may not.
    photos = [r for r in rows if r['stage']=='grasp_pose' and number(r.get('fruit_captured_at'))
              and r['fruit_captured_at'] <= r['t']]
    obs, pending, active, decisions = {}, None, None, []
    for r in rows:
        kind, t = r['stage'], r['t']
        if kind == 'cycle_status':
            msg = r['message']
            for token, mark in [('低芒果',2),('高芒果',1)]:
                if token in msg:
                    obs['mark'] = mark
            pending = None
            stage = _intent(msg)
            if stage:
                state = dict(obs)
                photo = max((p for p in photos if p['fruit_captured_at'] <= t),
                            key=lambda p:p['fruit_captured_at'], default=None)
                if photo:
                    if number(photo.get('fruit_surface_optical_z_mm')):
                        state['depth_mm'] = photo['fruit_surface_optical_z_mm']
                    if photo.get('fruit_center_camera_mm'):
                        state['camera_x_mm'] = photo['fruit_center_camera_mm'][0]
                pending = (stage, t, msg, state)
                active = stage
        elif kind in ('position_accepted','close_accepted','release_accepted'):
            if not pending or r.get('ack') != '02':
                raise ValueError('unmatched acknowledged command')
            stage, when, msg, state = pending
            expected = ('close_accepted' if stage=='grip' else 'release_accepted'
                        if stage in ('open','release') else 'position_accepted')
            if kind != expected or r.get('node', MOTORS[stage]) != MOTORS[stage]:
                raise ValueError('command differs from announced motor')
            decisions.append(dict(stage=stage, motor_id=MOTORS[stage], observed_at=when,
                                  command_at=when, ack_at=t, observation=state,
                                  action=_action(stage,r,msg), accepted=True))
            pending = None
        elif kind == 'arrived' and active in ('lift','pull','extend','retract'):
            if active in ('lift','pull'):
                obs['lift_deg'] = r['motor']['q']-r['reference_deg']
            else:
                obs['slide_mm'] = (r['motor']['q']-r['reference_deg'])/61.
        elif kind == 'grip_contact':
            obs.update(jaw_deg=r['motor']['q'],jaw_ma=r['motor']['mA'])
    return validate_episode(dict(episode_id=path.stem,group_id=group_id,source=path.name,
                                 outcome=outcome,hardware_interrupted=rows[-1]['stage']=='cycle_failed',
                                 end_at=rows[-1]['t'],decisions=decisions))


def archive_episodes(workspace=None, telemetry_root=None):
    archive = Path(workspace or PROJECT)/'工程/整车调试交接/实测记录/2026-11-27'
    files = [('夹爪区域试验_182211/试验结果.json','samples'),('绿芒果换边随机试验_190002/随机摆位结果.json','records')]
    episodes, omitted = {}, Counter()
    def add(ep):
        if ep['episode_id'] in episodes:
            raise ValueError('duplicate episode identity')
        episodes[ep['episode_id']] = ep
    for name, key in files:
        path = archive/name
        if not path.is_file():
            omitted['missing_review_file'] += 1
            continue
        for r in load_model(path)[key]:
            result = r.get('outcome')
            if type(r.get('detached_confirmed')) is bool:
                result = 'detached' if r['detached_confirmed'] else 'missed'
            if result == 'gripped_and_detached':
                result = 'detached'
            if result not in ('detached','missed'):
                omitted[result or 'unknown'] += 1
                continue
            fname = PureWindowsPath(r['source_log']).name
            log = Path(r['source_log'])
            if not log.is_file():
                log = LOCAL/'上层调试'/fname
            if not log.is_file():
                omitted['missing_motor_log'] += 1
                continue
            # Each historical motor log is one physical cycle. Do not split its rows.
            try:
                add(history_episode(log,result,log.stem))
            except (ValueError, KeyError, struct.error) as e:
                omitted[str(e)] += 1
    root = Path(telemetry_root) if telemetry_root is not None else LOCAL/'无线采摘工作台'
    for path in sorted((root/'arm_episodes').glob('*.json')):
        try:
            add(validate_episode(load_model(path)))
        except (ValueError, KeyError, TypeError) as e:
            omitted[str(e)] += 1
    return list(episodes.values()), dict(omitted)


def _state(stage, obs):
    """Comparable decisions share stage and fruit level and coarse pre-action sensor bins."""
    fields = [('depth_mm',40),('camera_x_mm',25)]
    if obs.get('mark')==3:
        fields.append(('fruit_height_mm',10))
    if stage in ('extend','grip','pull','retract','release'):
        fields.append(('lift_deg',500))
    if stage in ('grip','pull','retract','release'):
        fields.append(('slide_mm',25))
    if stage in ('pull','retract','release'):
        fields.extend([('jaw_deg',200),('jaw_ma',250)])
    parts = [stage,str(obs.get('mark'))]
    for name, width in fields:
        val = obs.get(name)
        # Round to nearest bin to keep encoder noise around 0 and fixed heights together.
        parts.append(str(math.floor(val/width+.5)) if number(val) else '?')
    return '|'.join(parts)


def _action_key(stage,action):
    # Compare control settings as issued. Only the slide uses 10 mm experimental bins.
    # Release target is the work opening; ignore subdegree rounding from the encoder.
    items = dict(action)
    if stage == 'extend':
        items['target_mm'] = math.floor(items['target_mm']/10+.5)*10
    if stage in ('open','release'):
        items['target_deg'] = round(items['target_deg'])
    return json.dumps(items,sort_keys=True,separators=(',',':'))


def _steps(ep):
    seq = ep['decisions']
    for i,d in enumerate(seq):
        nxt = seq[i+1] if i+1<len(seq) else None
        reward = -TIME_COST*((nxt['command_at'] if nxt else ep['end_at'])-d['command_at'])
        if nxt is None:
            reward += 1 if ep['outcome']=='detached' else -1
            if ep['hardware_interrupted']:
                reward -= INTERRUPTION_COST
        yield (d,reward,nxt)


def _pair(d):
    return _state(d['stage'],d['observation']), _action_key(d['stage'],d['action'])


def _fit(episodes):
    transitions, groups, actions = defaultdict(list), defaultdict(set), defaultdict(list)
    for ep in episodes:
        for d,r,nxt in _steps(ep):
            key = _pair(d)
            transitions[key].append((r,_pair(nxt) if nxt else None))
            groups[key].add(ep['group_id'])
            actions[key].append(d['action'])
    supported = defaultdict(list)
    for key, ids in groups.items():
        if len(ids)>=MIN_TRIALS:
            supported[key[0]].append(key)
    q = {key:0. for key in transitions}
    # If no alternative has independent support, bootstrap the demonstrated next
    # action. Never maximize an unseen action, including in rare terminal states.
    for iteration in range(32):
        def target(reward,nxt):
            if nxt is None:
                return reward
            choices = supported.get(nxt[0])
            value = (max(q[k]-.15/math.sqrt(len(groups[k])) for k in choices)
                     if choices and len(choices)>1 else q[choices[0]] if choices else q[nxt])
            return reward + GAMMA*value
        updated = {k:mean(target(r,nxt) for r,nxt in records) for k,records in transitions.items()}
        delta = max((abs(q[k]-updated[k]) for k in q),default=0)
        q = updated
        if delta<1e-7:
            break
    result = defaultdict(list)
    for k in sorted(q):
        vals = actions[k]
        stage = k[0].split('|')[0]
        value = VALUE[stage]
        middle = median(a[value] for a in vals)
        actual = min(vals,key=lambda a:abs(a[value]-middle))
        result[k[0]].append(dict(key=k[1], action=actual,support=len(groups[k]),q=round(q[k],5),
                                 conservative_q=round(q[k]-.15/math.sqrt(len(groups[k])),5),
                                 observed_min=min(a[value] for a in vals),observed_max=max(a[value] for a in vals)))
    return dict(result),iteration+1


def recommend(model, stage, observation):
    key = _state(stage,observation)
    eligible = sorted((r for r in model['states'].get(key,[]) if r['support']>=MIN_TRIALS),
                      key=lambda r:-r['conservative_q'])
    best = eligible[0] if eligible else {}
    return dict(stage=stage,status='ranked' if len(eligible)>1 else 'observed_only' if eligible
                else 'insufficient_support', action=best.get('action'),support=best.get('support',0),
                alternatives=eligible,state=key,control_enabled=False)


def _held_out(episodes):
    groups = sorted({e['group_id'] for e in episodes})
    errors, baseline_errors, folds, covered = [], [], [], 0
    counts, scored = Counter(), Counter()
    # Group folds by run ID. If multiple targets came from one run they stay together.
    for i in range(min(5,len(groups))):
        test = set(groups[i::5])
        train = [e for e in episodes if e['group_id'] not in test]
        table,_ = _fit(train)
        # Same held-out rows, same return units. Baseline uses only fruit level and phase
        # and is fitted from training trials alone.
        baseline = defaultdict(list)
        for e in train:
            observed = 0.
            for d,r,_ in reversed(list(_steps(e))):
                observed = r+GAMMA*observed
                baseline[d['stage'],d['observation']['mark']].append(observed)
        n, sup = 0, 0
        for e in episodes:
            if e['group_id'] not in test:
                continue
            observed = 0.
            for d,r,_ in reversed(list(_steps(e))):
                observed = r+GAMMA*observed
                s,a = _pair(d)
                match = next((row for row in table.get(s,[]) if row['key']==a
                              and row['support']>=MIN_TRIALS),None)
                n += 1
                counts[d['stage']] += 1
                if match:
                    sup += 1
                    scored[d['stage']] += 1
                    errors.append(abs(match['q']-observed))
                    baseline_errors.append(abs(mean(baseline[d['stage'],d['observation']['mark']])-observed))
        covered += n
        folds.append(dict(held_out_groups=sorted(test),decisions=n,supported=sup))
    return dict(method='held-out run groups; compare Q with discounted logged returns on supported logged actions',
                decisions=covered,supported=len(errors),coverage=round(len(errors)/covered,4) if covered else 0,
                mean_absolute_return_error=round(mean(errors),4) if errors else None,folds=folds,
                mark_stage_baseline_mae=round(mean(baseline_errors),4) if baseline_errors else None,
                stage_coverage={s:dict(total=counts[s],supported=scored[s]) for s in MOTORS},
                policy_improvement_verified=False)


def fit_episodes(raw_episodes):
    episodes = [validate_episode(e) for e in raw_episodes]
    if len({e['episode_id'] for e in episodes}) != len(episodes):
        raise ValueError('duplicate episode identity')
    if not episodes:
        raise ValueError('no reviewed, acknowledged arm trajectories')
    states,iterations = _fit(episodes)
    summary = {}
    for stage in MOTORS:
        rows = [d['action'] for e in episodes for d in e['decisions'] if d['stage']==stage]
        params = {}
        for name in sorted(set(itertools.chain.from_iterable(rows))):
            vals = [r[name] for r in rows if name in r]
            params[name] = dict(min=min(vals),max=max(vals),distinct=len(set(vals)),samples=len(vals))
        summary[stage] = dict(motor=MOTORS[stage],decisions=len(rows),parameters=params)
    return dict(schema_version=1,method='support-constrained tabular fitted Q iteration',
                control_enabled=False,states=states,validation=_held_out(episodes),
                summary=dict(episodes=len(episodes),groups=len({e['group_id'] for e in episodes}),
                             outcomes=dict(Counter(e['outcome'] for e in episodes)),
                             hardware_interruptions=sum(e['hardware_interrupted'] for e in episodes),
                             decisions=sum(len(e['decisions']) for e in episodes),stages=summary,
                             ranked_states=sum(sum(a['support']>=MIN_TRIALS for a in v)>1 for v in states.values())),
                training=dict(gamma=GAMMA,time_cost_per_s=TIME_COST,interruption_cost=INTERRUPTION_COST,
                              reward_detached=1,reward_missed=-1,min_independent_runs=MIN_TRIALS,
                              iterations=iterations,conservatism=.15,episodes=[e['episode_id'] for e in episodes]))


def fit_archive(workspace=None, *, telemetry_root=None):
    episodes, omitted = archive_episodes(workspace,telemetry_root)
    model = fit_episodes(episodes)
    model['summary']['excluded'] = omitted
    return model


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--workspace',type=Path)
    p.add_argument('--telemetry-root',type=Path)
    p.add_argument('--output',type=Path,default=MODEL_FILE)
    args=p.parse_args()
    result=fit_archive(args.workspace,telemetry_root=args.telemetry_root)
    save_model(result,args.output)
    print(json.dumps({k:v for k,v in result['summary'].items() if k!='stages'},ensure_ascii=False))
