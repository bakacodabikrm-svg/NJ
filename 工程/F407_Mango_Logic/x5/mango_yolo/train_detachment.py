"""Calibrate a temporal bench-tree event detector from complete recorded pull cycles."""
import argparse
import hashlib
from itertools import product
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from detachment import DetachmentTracker, MODEL
from mango_detector import MangoDetector, SceneDetector, front_scene_observations


def load(path):
    return json.loads(path.read_text(encoding='utf8'))


def dump(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=1)+'\n',encoding='utf8')


def historic(root):
    for group,name,file,key in [('fit','夹爪区域试验_182211','试验结果.json','samples'),
                                 ('holdout','绿芒果换边随机试验_190002','随机摆位结果.json','records')]:
        folder=root/name
        files=sorted((int(p.stem)/1000,p) for p in (folder/'原始画面').glob('*.jpg'))
        for i,row in enumerate(load(folder/file)[key]):
            if not row.get('pose',True) or row.get('outcome') in ('pregrasp_interruption','unconfirmed'):
                continue
            log=[json.loads(l) for l in Path(row['source_log']).read_text(encoding='utf8').splitlines()]
            start=log[0]['t']
            pull=next((r['t'] for r in log if r['stage']=='position_accepted' and r.get('target',-1) in (6000,16000)),None)
            retract=next((r['t'] for r in log if r['stage']=='position_accepted' and r.get('target')==0),None)
            if pull is None or retract is None:
                continue
            ev=row.get('evidence',{})
            label=int(Path(ev['detached']).stem)/1000 if 'detached' in ev else None
            yield dict(group=group,id=Path(row['source_log']).stem,pull=pull,retract=retract,
                       detached_frame=label,start=start,files=files)


def prospective(root):
    for row in load(root/'trials.json'):
        if not row.get('pull') or not row.get('retract'):
            continue
        files=sorted((int(p.stem)/1000,p) for p in (root/row['folder']).glob('*.jpg'))
        yield dict(id=row['trial'],group='prospective',start=row['start'],pull=row['pull'],
                   retract=row['retract'],files=files)


def extract(rows):
    green,scene=MangoDetector(),SceneDetector()
    result=[]
    for row in rows:
        frames=row.pop('files')
        reference=min(frames,key=lambda pair:abs(pair[0]-row['start']))
        if abs(reference[0]-row['start'])>.5:
            row.update(frames=[],reason='无同步锁定帧')
        else:
            im=cv2.imdecode(np.fromfile(reference[1],np.uint8),1)
            choices=green.detect(im)
            if len(choices)!=1:
                row.update(frames=[],reason='锁定时目标非唯一')
            else:
                tracker=DetachmentTracker(im,choices[0].xyxy)
                row.update(reference=reference[1].name,box=choices[0].xyxy,frames=[])
                for epoch,p in frames:
                    if row['pull']<epoch<row['retract']:
                        im=cv2.imdecode(np.fromfile(p,np.uint8),1)
                        same,_=front_scene_observations(im,scene.detect(im))
                        f,reason=tracker._features(im,green.detect(im),[box for box in same if box.label=='gripper'])
                        row['frames'].append(dict(t=epoch,file=p.name,f=f,reason=reason))
        result.append(row)
    return result


def event(row,minimum):
    tracker=object.__new__(DetachmentTracker)
    tracker.window=[]
    tracker.profile={'minimum':minimum}
    tracker.start_pull(row['pull'])
    for sample in row['frames']:
        if tracker._update(sample['t'],sample['f'],sample['reason']).status=='DETACHED':
            return sample['t']


def fit(rows):
    # Labels name the first archived *reviewed* positive image, not the break instant.
    # Avoid defining a positive by motor time alone. Candidates must run only during the pull.
    train=[r for r in rows if r['group'] in ('fit','development')]
    best=None
    for drop,gap,vac,overlap in product((.12,.2,.30,.38),(.065,.10,.15,.20),(.32,.50,.68),(.10,.20,.30)):
        minimum=dict(drop=drop,gap=gap,vacancy=vac,overlap=overlap)
        true=false=0
        for row in train:
            t=event(row,minimum)
            if t is not None:
                if row['detached_frame'] is None or (row.get('earliest_verified') and t<row['earliest_verified']):
                    false+=1
                else:
                    true+=1
        # Prefer zero false releases, then positive-cycle coverage, then stricter evidence.
        score=(-false,true,gap,vac,overlap,drop)
        if best is None or score>best[0]:
            best=(score,minimum)
    return best[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--prospective',action='store_true')
    p.add_argument('--mode',choices=('extract_archive','extract_development','calibrate','blind'))
    p.add_argument('--labels',type=Path,help='Manual event reviews for the six development trials only')
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if args.mode=='calibrate':
        rows=load(args.out/'archive_features.json')+load(args.out/'development_features.json')
        labels={r['trial']:r for r in load(args.labels) if r['partition']=='calibration'}
        dev=[r for r in rows if r['group']=='development']
        if len(dev)!=6 or set(labels)!={r['id'] for r in dev}:
            raise ValueError('Expected independent reviews for the first six trials only')
        for r in dev:
            label=labels[r['id']]
            if label['review']!='visible_gap_and_fruit_retained':
                raise ValueError('Development trial needs independent retained fruit evidence')
            r['earliest_verified']=r['detached_frame']=label['separated']['epoch']
        model=load(MODEL)
        model['minimum']=fit(rows)
        # A fresh fit needs its own independent qualification.
        model['enabled_for_control']=False
        dump(MODEL,model)
    elif args.mode=='extract_development':
        rows=extract(list(prospective(args.root))[:6])
        for r in rows:
            r['group']='development'
        dump(args.out/'development_features.json',rows)
        return
    elif args.mode=='blind':
        rows=extract(list(prospective(args.root))[6:])
        dump(args.out/'blind_features.json',rows)
    elif args.mode=='extract_archive':
        dump(args.out/'archive_features.json',extract(historic(args.root)))
        return
    else:
        cache=args.out/('prospective_features.json' if args.prospective else 'archive_features.json')
        rows=extract(prospective(args.root) if args.prospective else historic(args.root))
        dump(cache,rows)
    model=load(MODEL)
    if args.mode is None and not args.prospective:
        model['minimum']=fit(rows)
        dump(MODEL,model)
    report=[dict(id=r['id'],group=r['group'],pull=r['pull'],retract=r['retract'],
                 visible_positive_label=r.get('detached_frame'),event_epoch=event(r,model['minimum']),
                 frames=len(r['frames'])) for r in rows]
    dump(args.out/('blind_events.json' if args.mode=='blind' else 'prospective_events.json' if args.prospective else 'archive_events.json'),report)
    if args.mode=='blind':
        # Join independent visual reviews only after all predictions have been written.
        reviews={r['trial']:r for r in load(args.root/'same_fixture_holdout_labels.json')}
        for row in report:
            review=reviews[row['id']]
            row['outcome']=review['review']
            row['first_visible_gap_epoch']=(review.get('separated') or {}).get('epoch')
            t=row['event_epoch']
            if t is not None:
                row.update(after_pull_s=t-row['pull'],before_original_retraction_s=row['retract']-t)
        leads=[r['before_original_retraction_s'] for r in report if r['event_epoch'] is not None]
        dump(args.out/'blind_review.json',dict(model_sha256=hashlib.sha256(MODEL.read_bytes()).hexdigest(),
             same_fixture_trials=len(report),events=len(leads),
             triggers_before_confirmed_gap=sum(r['event_epoch'] is not None and
                (r['first_visible_gap_epoch'] is None or r['event_epoch']<r['first_visible_gap_epoch']) for r in report),
             median_available_lead_s=float(np.median(leads)) if leads else None,rows=report))
    for group in sorted({r['group'] for r in rows}):
        data=[r for r in report if r['group']==group]
        print(group,len(data),'events',sum(r['event_epoch'] is not None for r in data),
              'outcome positives',sum(r['visible_positive_label'] is not None for r in data)
              if group!='prospective' else 'scored independently')


if __name__=='__main__':
    main()
