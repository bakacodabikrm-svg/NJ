"""Passive monitor packet boundaries and telemetry/camera freshness. No hardware required."""
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'rdk_x5_dev'))
import watch_f407 as watch


class PassiveMonitorTests(unittest.TestCase):
    def test_pcap_records_in_partial_and_coalesced_reads(self):
        for endian,magic in (('<',b'\xd4\xc3\xb2\xa1'),('>',b'\xa1\xb2\xc3\xd4')):
            header=magic+struct.pack(endian+'HHIIII',2,4,0,0,256,1)
            payload=b'example'
            ip=bytearray(24)
            ip[0]=0x46
            ip[9]=17
            frame=12*bytes(1)+b'\x08\x00'+ip+struct.pack('>4H',32727,32728,len(payload)+8,0)+payload
            record=struct.pack(endian+'4I',15,500000,len(frame),len(frame))+frame
            parser=watch.Pcap()
            stream=header+record+record
            decoded=[]
            for i in range(0,len(stream),11):
                decoded.extend(parser.feed(stream[i:i+11]))
            self.assertEqual(decoded,[(15.5,payload)]*2)
            self.assertIsNone(watch.ethernet_payload(frame[:-2]))
            self.assertIsNone(watch.ethernet_payload(frame[:20]+b'\x20\x00'+frame[22:]))

    def test_freshness_uses_capture_time_and_suppresses_old_values(self):
        old=(15.,{'board_ms':22})
        self.assertEqual(watch.fresh_sample(old,15.033),{'fresh':True,'age_ms':33,'board_ms':22})
        self.assertEqual(watch.fresh_sample(old,16.),{'fresh':False,'age_ms':1000})
        self.assertEqual(watch.fresh_sample(None,16.),{'fresh':False,'age_ms':None})

    def test_camera_uses_live_frame_headers_independently_of_stream_map(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(watch.time,'time',return_value=20.), \
                patch.object(watch.time,'monotonic',return_value=15.):
            root=Path(folder)
            doc=root/'status.json'
            doc.write_text(json.dumps({'timestamp':19.5,'streams':[
                {'type':t,'serial':'camera','stream_index':1,'live':True} for t in ('rgb','depth')]}))
            for kind,at in (('rgb',14.98),('depth',10.)):
                (root/f'mango_yolo26_{kind}1.bin').write_bytes(struct.pack('<Qd',25,at))
            rgb,depth=watch.camera_status(doc,root)['streams']
            self.assertEqual((rgb['fresh'],rgb['sequence'],rgb['age_ms']),(True,25,20))
            self.assertFalse(depth['fresh'])
            self.assertNotIn('sequence',depth)
            doc.write_text('{"timestamp":10,"streams":[]}')
            self.assertEqual(watch.camera_status(doc,root)['reason'],'stale_stream_map')


if __name__=='__main__':
    unittest.main()
