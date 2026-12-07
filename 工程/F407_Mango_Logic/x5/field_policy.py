"""Offline comparison of the first grasp at a shared, reachable stopping station."""
import json
import math
from pathlib import Path
from statistics import mean, median

from field_learning import ARCHIVE, load


def finite(value):
    return type(value) in (float,int) and math.isfinite(value)


def fit_cycle_times(archive=ARCHIVE):
    """Measured arm time from the first lift-position command through the completed release."""
    archive=Path(archive)
    trials={}
    for r in load(archive/'夹爪区域试验_182211/试验结果.json',{}).get('samples',[]):
        if type(r.get('detached_confirmed')) is bool and r.get('fruit_center_camera_mm'):
            trials[r['source_log']]=(r['fruit_mark'],r['fruit_center_camera_mm'][0])
    for r in load(archive/'绿芒果换边随机试验_190002/随机摆位结果.json',{}).get('records',[]):
        pose=r.get('pose') or {}
        if (r.get('outcome') in ('missed','gripped_and_detached') and pose.get('fruit_center_camera_mm')
                and pose.get('type') in ('high','low')):
            trials[r['source_log']]=(1 if pose['type']=='high' else 2,pose['fruit_center_camera_mm'][0])
    groups={}
    for path,(mark,x) in trials.items():
        try:
            with Path(path).open(encoding='utf-8-sig') as f:
                rows=[json.loads(line) for line in f if line.strip()]
        except (OSError,ValueError):
            continue
        start=next((r.get('t') for r in rows if r.get('stage')=='cycle_status'
                    and 'ID1 定位' in r.get('message','')),None)
        end=rows[-1].get('t') if rows and rows[-1].get('stage')=='complete' else None
        if finite(start) and finite(end) and end>start:
            groups.setdefault((mark,25*math.floor(x/25)),[]).append(end-start)
    bins=[dict(mark=m,x_min=x,x_max=x+25,n=len(v),mean_s=round(mean(v),3),
               median_s=round(median(v),3),min_s=round(min(v),3),max_s=round(max(v),3))
          for (m,x),v in sorted(groups.items())]
    return dict(trials=len(trials),complete=sum(b['n'] for b in bins),bins=bins,
                source='2026-11-27 reviewed motor logs; lift positioning through release')


def station_sample(target,station):
    """Recheck a projected 3D grasp against the production success/miss envelopes."""
    from row_scout import front_geometry
    if target.get('serial')!='AY4J53100HG' or target.get('depth_source')!='measured':
        return None,'missing_measured_grasp'
    xyz=target.get('camera_point_mm')
    surface=target.get('surface')
    if (not isinstance(xyz,(list,tuple)) or len(xyz)!=3 or not all(map(finite,xyz))
            or not finite(surface) or not finite(target.get('last_s'))):
        return None,'missing_station_geometry'
    delta=station-target['last_s']
    if abs(delta)>.01:
        rate=target.get('view_rate')
        span=target.get('view_fit_span_mm')
        if (not isinstance(rate,(tuple,list)) or len(rate)!=4 or not all(map(finite,rate))
                or not finite(span) or not 0<=delta<=min(200.,3*span)):
            return None,'missing_observed_motion'
        xyz=[p+v*delta for p,v in zip(xyz,rate[:3])]
        surface+=rate[3]*delta
    if surface<=0 or xyz[2]<surface:
        return None,'invalid_depth'
    mark,stroke,_,reason=front_geometry(xyz,surface)
    if mark!=target.get('mark') or reason!='reachable':
        return None,reason if reason!='reachable' else 'different_fruit_height'
    return dict(mark=mark,x_mm=xyz[0],depth_mm=surface,stroke_mm=stroke),'reachable'


def intervals(wins,n):
    # 90% Wilson interval flags rankings that the small trial counts cannot distinguish.
    z=1.645
    p=wins/n
    den=1+z*z/n
    middle=(p+z*z/(2*n))/den
    half=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/den
    return max(0.,middle-half),min(1.,middle+half)


def evaluate_window(targets,outcome_model,cycle_times,*,current_s_mm,travel_speed_mm_s=None,
                    stop_overhead_s=None,earliest_stop_mm=None,frame_time_s=None):
    """Compare one stop without moving it. Inputs use the same route/odometry coordinates."""
    result=dict(online=False,selection='none',selected_id=None,baseline_id=None,stop_mm=None,
                ranking=[],remaining_same_stop=[],later_in_route=[],excluded=[],score_unit='expected_fruit/min',
                precision_note='Observed trial bins, no paired field comparison; costs use historical arm cycles.')
    if (not finite(current_s_mm) or not 0<=current_s_mm<=2200 or
            (earliest_stop_mm is not None and not finite(earliest_stop_mm))):
        result['reason']='invalid_current_station'
        return result
    floor=max(current_s_mm,earliest_stop_mm if earliest_stop_mm is not None else current_s_mm)
    candidates=[]
    for t in targets:
        target_id=t.get('id')
        if t.get('status')!='candidate' or t.get('mark') not in (1,2):
            reason=t.get('reason') or 'not_a_reachable_candidate'
        elif t.get('serial') not in (None,'AY4J53100HG'):
            reason='other_camera'
        elif not finite(t.get('stop')) or not floor<=t['stop']<=2200:
            reason='outside_stoppable_route'
        elif frame_time_s is not None and (not finite(frame_time_s) or not finite(t.get('last_at'))
                or not 0<=frame_time_s-t['last_at']<.48):
            reason='stale_observation'
        elif type(target_id) is not int or target_id<=0:
            reason='invalid_target'
        else:
            _,own_station=station_sample(t,t['stop'])
            if own_station not in ('reachable','missing_station_geometry','missing_measured_grasp',
                                   'missing_observed_motion'):
                result['excluded'].append(dict(id=target_id,reason=own_station))
                continue
            candidates.append(t)
            continue
        result['excluded'].append(dict(id=target_id,reason=reason))
    candidates.sort(key=lambda t:(t['stop'],t['id']))
    if not candidates:
        result['reason']='no_reachable_candidate'
        return result
    first=candidates[0]
    station=first['stop']
    result.update(selection='first_reachable',selected_id=first['id'],baseline_id=first['id'],stop_mm=station)
    at_stop=station-current_s_mm
    travel=(at_stop/travel_speed_mm_s if finite(travel_speed_mm_s) and travel_speed_mm_s>0 else
            0. if at_stop==0 else None)
    overhead=stop_overhead_s if finite(stop_overhead_s) and stop_overhead_s>=0 else None
    result.update(travel_s=travel,stop_overhead_s=overhead)
    for t in candidates:
        if t['stop']-station>10:
            result['later_in_route'].append(t['id'])
            continue
        sample,reason=station_sample(t,station)
        if t is not first and sample is None and t['stop']!=station:
            result['later_in_route'].append(t['id'])
            continue
        r=dict(id=t['id'],nominal_stop_mm=t['stop'],station_sample=sample,reason=reason)
        result['ranking'].append(r)
        if sample is None:continue
        def matches(b):
            return b['mark']==sample['mark'] and b['x_min']<=sample['x_mm']<b['x_max']
        obs=next((b for b in outcome_model if matches(b)),None)
        costs=next((b for b in cycle_times.get('bins',[]) if matches(b)),None)
        if obs is None or costs is None or obs['n']<3 or costs['n']<3:
            r['reason']='insufficient_bin_samples'
            continue
        r.update(n=obs['n'],wins=obs['wins'],time_n=costs['n'],arm_s=costs['mean_s'],
                 probability=(obs['wins']+1)/(obs['n']+2))
        if travel is None or overhead is None:
            r['reason']='missing_travel_or_stop_cost'
            continue
        total=travel+overhead+costs['mean_s']
        lower,upper=intervals(obs['wins'],obs['n'])
        r.update(expected_fruit_per_min=round(60*r['probability']/total,4),total_s=round(total,3),
                 lower_rate=60*lower/(travel+overhead+costs['max_s']),
                 upper_rate=60*upper/(travel+overhead+costs['min_s']),reason='scored')
    group=result['ranking']
    result['reason']='earliest_window_only'
    if len(group)>1:
        if not all(r['reason']=='scored' for r in group):
            result['reason']='incomplete_evidence_keep_arrival_order'
        else:
            remaining=group.copy()
            ranked=[]
            while remaining:
                # A single PICK currently resumes travel. Never let its tie-breaker
                # advance even a near neighbour past an earlier nominal arrival.
                first_stop=remaining[0]['nominal_stop_mm']
                tied=[r for r in remaining if r['nominal_stop_mm']==first_stop]
                best=max(tied,key=lambda r:r['expected_fruit_per_min'])
                if not all(best['lower_rate']>r['upper_rate'] for r in tied if r is not best):
                    best=tied[0]
                ranked.append(best)
                remaining.remove(best)
            result['ranking']=ranked
            if ranked[0]['id']!=first['id']:
                result['selection']='offline_rate'
                result['selected_id']=ranked[0]['id']
                result['reason']='distinct_rates_at_same_stop'
            else:
                result['reason']='arrival_order_supported_or_rate_uncertain'
    result['remaining_same_stop']=[r['id'] for r in result['ranking'] if r['id']!=result['selected_id']]
    return result
