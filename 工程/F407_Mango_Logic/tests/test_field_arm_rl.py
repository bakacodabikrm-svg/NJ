import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import field_arm_rl as arm


def example(i=0, outcome='detached'):
    stages = [('extend',dict(target_mm=185)),('grip',dict(current_ma=1500,slope_ma_s=1500)),
              ('pull',dict(target_deg=16000)),('retract',dict(target_mm=0))]
    ds=[]
    for n,(stage,action) in enumerate(stages):
        obs=dict(mark=2,depth_mm=292,camera_x_mm=80,lift_deg=11000)
        if n>=1:
            obs['slide_mm']=185
        if n>=2:
            obs.update(jaw_deg=-400,jaw_ma=1498)
        ds.append(dict(stage=stage,motor_id=arm.MOTORS[stage],command_at=n+.1,ack_at=n+.2,
                       observed_at=n,accepted=True,observation=obs,action=action))
    return dict(episode_id=str(i),group_id='row-'+str(i),outcome=outcome,end_at=4,
                source='test',hardware_interrupted=False,decisions=ds)


class ArmLearningTest(unittest.TestCase):
    def test_rejects_unknown_unacknowledged_wrong_motor_or_future_features(self):
        for modify in (lambda e:e.update(outcome='unconfirmed'),
                       lambda e:e['decisions'][0].update(accepted=False),
                       lambda e:e['decisions'][0].update(motor_id=4),
                       lambda e:e['decisions'][0].update(observed_at=.19)):
            e=example()
            modify(e)
            with self.assertRaises(ValueError):
                arm.validate_episode(e)
        e=example()
        e['decisions'][1]['observation'].update(jaw_ma=25,jaw_deg=30)
        ds=arm.validate_episode(e)['decisions']
        self.assertNotIn('jaw_ma',ds[1]['observation'])
        self.assertEqual(ds[2]['observation']['jaw_ma'],1498)

    def test_terminal_evidence_changes_earlier_q_across_multiple_real_decisions(self):
        wins=[example(i) for i in range(4)]
        bad=copy.deepcopy(wins)
        for e in bad:
            e['outcome']='missed'
        decision=wins[0]['decisions'][0]
        def initial_q(eps):
            model=arm.fit_episodes(eps)
            rec=arm.recommend(model,decision['stage'],decision['observation'])
            self.assertEqual(rec['status'],'observed_only')
            self.assertFalse(rec['control_enabled'])
            return rec['alternatives'][0]['q']
        self.assertAlmostEqual(initial_q(wins)-initial_q(bad),2*arm.GAMMA**3,places=4)
        bad[0]['hardware_interrupted']=True
        self.assertLess(initial_q(bad),0)

    def test_supported_only_and_off_policy_claims(self):
        episodes=[example(i) for i in range(6)]
        for i in range(3):
            episodes[i]['decisions'][0]['action']['target_mm']=170
        obs=episodes[0]['decisions'][0]['observation']
        model=arm.fit_episodes(episodes)
        self.assertEqual(arm.recommend(model,'extend',obs)['status'],'ranked')
        self.assertEqual(arm.recommend(model,'extend',dict(obs,mark=1))['action'],None)
        self.assertFalse(model['validation']['policy_improvement_verified'])
        self.assertEqual(arm.recommend(arm.fit_episodes(episodes[:3]+episodes[3:4]),'extend',obs)['status'],'observed_only')

    def test_distinct_run_support_and_fold_separation(self):
        episodes=[example(i) for i in range(9)]
        for i,e in enumerate(episodes):
            e['group_id']='row-'+str(i//3)
        model=arm.fit_episodes(episodes)
        self.assertEqual(model['summary']['groups'],3)
        groups=[g for f in model['validation']['folds'] for g in f['held_out_groups']]
        self.assertEqual(len(groups),len(set(groups)))
        self.assertEqual(model['validation']['supported'],0)  # 2 independent training runs in each fold

    def test_camera_and_contact_cutoff_in_reconstructed_log(self):
        def r(t,stage,**kw):
            return dict(t=t,stage=stage,**kw)
        lines=[r(1,'cycle_status',message='低芒果 · ID1 定位 11000°'),
               r(1.1,'position_accepted',ack='02',target=11000,data='010dac09c446500000c34b02000bb8'),
               r(2,'cycle_status',message='ID3 从内端伸出 197.8 mm'),
               r(2.1,'position_accepted',ack='02',target=12065.8,data='0011940fa052080001d74e020003e8'),
               r(3,'cycle_status',message='ID5 合爪并保持力矩'),
               r(3.1,'close_accepted',ack='02',data='0005dc05dc007530'),
               r(4,'grip_contact',motor={'q':-6.8,'mA':1498}),
               r(4.1,'grasp_pose',fruit_captured_at=1.8,fruit_surface_optical_z_mm=304,
                 fruit_center_camera_mm=[99.5,98.1,319.3]),
               r(5,'cycle_status',message='ID1 下拉 5000°'),
               r(5.1,'position_accepted',target=16000,ack='02',data='000dac09c446500000c34b02000bb8'),
               r(6,'complete')]
        with tempfile.TemporaryDirectory() as root:
            p=Path(root)/'e.jsonl'
            p.write_text('\n'.join(map(json.dumps,lines)),encoding='utf8')
            ds=arm.history_episode(p,'detached','test')['decisions']
        self.assertNotIn('depth_mm',ds[0]['observation'])
        self.assertEqual(ds[1]['observation']['depth_mm'],304)
        self.assertNotIn('jaw_ma',ds[2]['observation'])
        self.assertEqual(ds[3]['observation']['jaw_ma'],1498)

    def test_retraining_accepts_live_episode_and_round_trips(self):
        with tempfile.TemporaryDirectory() as root:
            root=Path(root)
            (root/'arm_episodes').mkdir()
            (root/'arm_episodes/ok.json').write_text(json.dumps(example()),encoding='utf8')
            invalid=example(1,outcome='unconfirmed')
            (root/'arm_episodes/unknown.json').write_text(json.dumps(invalid),encoding='utf8')
            fitted=arm.fit_archive(root,telemetry_root=root)
            self.assertEqual(fitted['summary']['episodes'],1)
            self.assertEqual(fitted['summary']['excluded']['unconfirmed outcome'],1)
            arm.save_model(fitted,root/'model.json')
            self.assertEqual(fitted,arm.load_model(root/'model.json'))


if __name__ == '__main__':
    unittest.main()
