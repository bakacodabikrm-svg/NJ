import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from field_drive_rl import Transition, candidate_actions, evaluate, fit_q, modern_samples, summarize


def step(run,s,cmd,n,progress,stop=False):
    return Transition(run,s,cmd,n,.4,progress,0,0,stop,'measured_tof')


class OfflineChassisRL(unittest.TestCase):
    def test_bootstraps_only_supported_continuations_and_keeps_runs_disjoint(self):
        rows=[e for run in ('a','b','c') for e in
              (step(run,'far',100,'near',12),step(run,'near',25,'dock',25,True))]
        q,_=fit_q(rows)
        self.assertGreater(q['far','61-180'],rows[0].reward)
        self.assertAlmostEqual(q['near','1-60'],rows[1].reward)
        one_run,_=fit_q(rows[:2]*8)
        self.assertAlmostEqual(one_run['far','61-180'],rows[0].reward)
        rep=evaluate(rows)
        self.assertEqual(len(rep['folds']),3)
        self.assertEqual(rep['supported_held_rows'],6)
        self.assertIsNone(rep['measured_policy_return'])
        self.assertFalse(candidate_actions(summarize(rows),rep))

    def test_supported_action_uses_an_actual_recorded_command(self):
        rows=[step(run,'a',cmd,'end',10,True) for run,cmd in [('a',22),('b',44)]]
        table=summarize(rows)
        self.assertIn(table[0]['recorded_command_mm_s'],{22,44})
        self.assertEqual({x['action_band_mm_s'] for x in table},{'1-60'})

    def test_no_pairing_gaps_cross_segment_or_wheel_as_ground(self):
        drive={100:dict(t=100,phase=1,command=120,speed=90,yaw=.3)}
        poses={0:(4,1,90,'scout'),300:(4,7,105,'scout')}
        e=modern_samples('3',drive,poses)[0]
        self.assertAlmostEqual(e.progress,4)
        self.assertEqual(e.delta_speed,15)
        for bad in ({}, {0:poses[0],300:(5,100,120,'scout')},
                    {0:poses[0],700:poses[300]}, {0:poses[0],300:(4,7,105,'approach')}):
            self.assertFalse(modern_samples('3',drive,bad))

    def test_rank_abstains_on_disagreement(self):
        table=[dict(state='s',action_band_mm_s=a,runs=4,q=v,recorded_command_mm_s=c)
               for a,v,c in [('61-180',2,110),('1-60',1,40)]]
        self.assertTrue(candidate_actions(table,{'fold_winners':{'s':['61-180']*3}}))
        self.assertFalse(candidate_actions(table,{'fold_winners':{'s':['61-180','1-60','61-180']}}))
        self.assertEqual(json.loads(json.dumps(summarize([]))),[])


if __name__=='__main__':
    unittest.main()
