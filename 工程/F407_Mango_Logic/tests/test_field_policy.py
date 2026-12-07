import json
import math
from pathlib import Path
import sys
import tarfile
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from field_learning import ARCHIVE, Learning
from field_policy import evaluate_window, fit_cycle_times


def candidate(number,mark,x,depth,stop=900.,observed_at=900.):
    # The X,Z pairs used by the tests are from independent labelled grasps.
    z=depth+15.
    pitch=math.radians(35.)
    h=462. if mark==1 else 369.
    y=(630.-h-z*math.sin(pitch))/math.cos(pitch)
    return dict(id=number,status='candidate',mark=mark,stop=stop,serial='AY4J53100HG',
                depth_source='measured',camera_point_mm=[x,y,z],surface=depth,last_s=observed_at,
                last_at=10.,view_rate=[1.,0.,0.,0.],view_fit_span_mm=50.)


class PolicyTests(unittest.TestCase):
    def setUp(self):
        # Deliberately different amounts of evidence in the two real grasp windows.
        self.model=[dict(mark=1,x_min=150,x_max=175,n=4,wins=1),
                    dict(mark=2,x_min=100,x_max=125,n=8,wins=8)]
        self.times={'bins':[dict(mark=b['mark'],x_min=b['x_min'],x_max=b['x_max'],
                                 n=b['n'],min_s=11.,mean_s=12.,max_s=13.) for b in self.model]}
        self.first=candidate(1,1,156.8,233.)
        self.second=candidate(2,2,104.9,298.5)

    def evaluate(self,ts,**kwargs):
        args=dict(current_s_mm=850.,travel_speed_mm_s=100.,stop_overhead_s=1.2)
        args.update(kwargs)
        return evaluate_window(ts,self.model,self.times,**args)

    def test_same_station_scores_future_x_and_keeps_first_fruit_for_recheck(self):
        # It is the station's predicted X that belongs in the trained 100–125 mm bin.
        self.second['last_s']=860.
        self.second['camera_point_mm'][0]-=40.
        late=candidate(3,2,104.9,298.5,stop=1000.,observed_at=1000.)
        r=self.evaluate([late,self.second,self.first])
        self.assertEqual((r['selection'],r['selected_id'],r['baseline_id'],r['remaining_same_stop'],
                          r['later_in_route'],r['stop_mm']),('offline_rate',2,1,[1],[3],900.))
        self.assertAlmostEqual(r['ranking'][0]['station_sample']['x_mm'],104.9)
        self.assertEqual(r['travel_s'],.5)
        self.assertFalse(r['online'])

    def test_missing_costs_support_or_forecast_falls_back(self):
        for change in ({'stop_overhead_s':None},{'travel_speed_mm_s':None}):
            self.assertEqual(self.evaluate([self.first,self.second],**change)['selected_id'],1)
        self.second['last_s']=815
        self.second['view_rate']=None
        self.assertEqual(self.evaluate([self.first,self.second])['reason'],'incomplete_evidence_keep_arrival_order')
        self.second['last_s']=900.
        self.model[0]['n']=2
        self.assertEqual(self.evaluate([self.first,self.second])['selected_id'],1)

    def test_later_reachable_station_cannot_preempt_earlier_fruit(self):
        self.second['stop']=980
        self.second['last_s']=980
        r=self.evaluate([self.second,self.first])
        self.assertEqual(r['selected_id'],1)
        self.assertEqual(r['later_in_route'],[2])
        self.assertEqual(self.evaluate([self.first,self.second],earliest_stop_mm=920)['selected_id'],2)
        self.assertIsNone(self.evaluate([self.first,self.second],frame_time_s=11.)['selected_id'])

    def test_higher_rated_nearby_stop_cannot_displace_earlier_arrival(self):
        self.second['stop']=905.
        r=self.evaluate([self.second,self.first])
        self.assertEqual((r['selected_id'],r['remaining_same_stop'],r['stop_mm']),(1,[2],900.))

    def test_positive_outcome_value_does_not_override_invalid_height(self):
        # Depth is physically available, but this height was not taught.
        self.second['camera_point_mm'][1]=24.
        r=self.evaluate([self.second])
        self.assertIsNone(r['selected_id'])
        self.assertEqual(r['excluded'][0]['reason'],'unknown_height')

    def test_indistinguishable_values_keep_original_order(self):
        self.model[0].update(n=8,wins=8)
        self.assertEqual(self.evaluate([self.second,self.first])['selected_id'],1)

    def test_archive_does_not_create_an_action_for_measured_midheight(self):
        path=ARCHIVE.parent/'2026-11-29/R31_10_起步确认/X5实车两趟_825674_3642567676.tar.gz'
        if not path.is_file():
            self.skipTest('Field archive unavailable')
        with tarfile.open(path) as data:
            run=json.load(data.extractfile('run-3642567676.json'))
        self.assertEqual(run['phase'],'done')
        self.assertIsNone(self.evaluate(run['targets'])['selected_id'])

    def test_historical_timing_uses_only_completed_mechanical_cycles(self):
        # Missing original logs on another workstation yield missing timings and fallback.
        times=fit_cycle_times()
        if times['complete']==0:
            self.skipTest('Original motor logs unavailable on this workstation')
        with tempfile.TemporaryDirectory() as path:
            model=Learning(Path(path)).outcome_model
        self.assertEqual(sum(b['n'] for b in model),25)
        self.assertEqual((times['trials'],times['complete']),(25,24))
        self.assertEqual(sum(b['n'] for b in times['bins']),24)
