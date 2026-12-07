import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from field_control_learning import decision, export_reviewed, parse_record, record_steps
from field_learning import load,save

GRIP='ARMSTEP run=92 token=6 seq=1 phase=GRIP id=5 op=C5 sent=500 ack=501 obs=475 q10=54730/118462/-35000 ma=55/51/15 goal10=-35000 args=0005dc05dc007530'
END='ARMEND run=92 token=6 seq=1 ms=980 state=done'


class ControlTrace(unittest.TestCase):
    def test_review_requires_unbroken_trace_station_measurement_and_human_result(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            view=dict(camera_point_mm=[127,100,284],height_mm=420.4,surface_mm=284)
            attempt=dict(id=12,mark=3,token=6,pick_observation=view)
            save(root/'runs.json',{'92':{'attempts':[attempt]}})
            record_steps([parse_record(GRIP)],root)
            self.assertEqual(export_reviewed(root),0)
            save(root/'outcomes.json',{'92/12':{'success':True}})
            self.assertEqual(export_reviewed(root),0)
            record_steps([parse_record(END)],root)
            self.assertEqual(export_reviewed(root),1)
            episode=load(root/'arm_episodes/wire-92-6.json')
            d=episode['decisions'][0]
            self.assertEqual((d['action']['current_ma'],d['action']['rpm'],d['observation']['camera_x_mm']),
                             (1500,3000,127))
            self.assertAlmostEqual(d['observation']['slide_mm'],194.2)
            self.assertEqual(episode['end_at'],.98)

    def test_spliced_or_wrong_length_wire_line_is_not_an_action(self):
        for line in (GRIP+'bad',GRIP[:-2],GRIP.replace('06','')+'x',GRIP.replace('token=6','token=0')):
            self.assertIsNone(parse_record(line))
