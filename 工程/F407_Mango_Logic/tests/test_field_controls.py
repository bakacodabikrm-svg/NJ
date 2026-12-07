import http.client
import json
import sys
import threading
import time
import tempfile
import unittest
from contextlib import ExitStack
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace
from urllib.parse import urlsplit

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from field_workbench import Handler, OperatorControls, PORT, Workbench, WorkbenchHTTPServer, start_control_ports, record_jog_load
from wireless_chassis import WirelessChassis, ChassisTelemetry, START, STOP, POWER


class FakeChassis:
    def __init__(self):
        self.epoch=1
        self.actions=[]

    def snapshot(self):
        return dict(connection_epoch=self.epoch,last_action=self.actions[-1] if self.actions else '')

    def start(self):
        self.actions.append('start')

    def stop(self):
        self.actions.append('stop')


class ControlTests(unittest.TestCase):
    def test_right_jog_load_samples_record_each_individual_measurement(self):
        hw=WirelessChassis()
        current="JOGLOAD run=9 start_ms=120 req_ms=183 ms=184 id=4 goal_raw=-5 s=2 phase_mA=2202"
        voltage=current.replace("phase_mA=2202","bus_mV=14749").replace("id=4","id=1")
        for line in (current,voltage,current.replace("ms=184","ms=193"),current.replace("goal_raw=-5","goal_raw=0")):
            hw._line(line)
        samples=hw.drain_jog_load()
        self.assertEqual(hw.drain_jog_load(),[])
        self.assertEqual(len(samples),2)
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            record_jog_load(samples,folder)
            rows=[json.loads(line) for line in (folder/'telemetry/jog-9.load.jsonl').read_text().splitlines()]
        self.assertEqual((rows[0]['wheel_id'],rows[0]['phase_mA'],rows[0]['board_ms']),(4,2202,184))
        self.assertNotIn('bus_mV',rows[0])
        self.assertEqual(rows[1]['bus_mV'],14749)

    def test_existing_page_cannot_be_shared_by_a_second_workbench(self):
        with WorkbenchHTTPServer(('127.0.0.1',0),Handler) as original:
            with self.assertRaises(OSError):
                with WorkbenchHTTPServer(original.server_address,Handler):
                    self.fail('second workbench bound the active port')

    def test_stop_does_not_wait_for_start_write_receipt_and_ports_are_scoped(self):
        entered=threading.Event()
        release=threading.Event()
        class Receipt:
            def result(self):
                entered.set()
                if not release.wait(2):
                    raise RuntimeError('simulated write did not finish')
                return '启动写入'
        class Chassis(FakeChassis):
            def start(self):
                super().start()
                return Receipt()
        hw=Chassis()
        app=SimpleNamespace(token='test',controls=OperatorControls(hw,lambda:True))
        with ExitStack() as cleanup:
            root=SimpleNamespace(app=app,server_port=30555)
            start_control_ports(root,cleanup)
            def post(key,operation,body,origin='http://127.0.0.1:30555'):
                url=urlsplit(root.motion_urls[key])
                conn=http.client.HTTPConnection(url.hostname,url.port,timeout=2)
                cleanup.callback(conn.close)
                conn.request('POST','/actions/'+operation,json.dumps(body),
                             headers={'Origin':origin,'Content-Type':'text/plain; charset=utf-8'})
                return conn
            def status(*args):
                res=post(*args).getresponse()
                res.read()
                return res.status
            signed=dict(token=app.token)
            self.assertEqual(status('stop_url','stop',signed,'http://unrelated.invalid'),403)
            self.assertEqual(status('stop_url','stop',{'token':'other'}),403)
            self.assertEqual(status('stop_url','start',signed),404)
            self.assertEqual(status('motion_url','stop',signed),404)
            ticket=app.controls.snapshot()['ticket']
            slow=post('motion_url','start',dict(signed,ticket=ticket))
            try:
                self.assertTrue(entered.wait(1))
                self.assertEqual(status('stop_url','stop',signed),200)
                self.assertEqual(status('motion_url','start',dict(signed,ticket=ticket)),409)
                self.assertEqual(hw.actions,['start','stop'])
            finally:
                release.set()
            res=slow.getresponse()
            self.assertEqual(json.load(res)['result']['message'],'启动写入')

    def test_power_caps_only_and_no_automatic_queries(self):
        self.assertNotIn(POWER,WirelessChassis.POLL)
        hw=WirelessChassis(clock=lambda:1.)
        hw._port_open=True
        hw._line('ROW220 KEYS DEFAULT RIGHT mode=OPEN')
        hw._line('X5 rev=SHUTTLE75R31.12-RIDGES eth=100M-full peer=1 bench=OFF job=0 '
                 'flags=6 wheel_age=10 vFL=0/0 yaw10=30 rate10=0 arm=IDLE last=0 result=0')
        cap='ROWREMOTE start=1 stop=1 jog_min_mm=20 jog_max_mm=1000 jog_forward=1'
        hw._line(cap)
        with self.assertRaises(RuntimeError):
            hw.read_power()
        hw._line(cap+' power=1')
        self.assertTrue(hw.snapshot()['can_read_power'])
        hw.read_power()
        with self.assertRaises(RuntimeError):
            hw.read_power()
        self.assertIsNone(hw._pending)  # Motion and one-off power reads use separate slots.
        hw.stop()
        self.assertIsNone(hw._power_queued)
        self.assertEqual(hw.snapshot()['power']['state'],'cancelled')
        hw._line('ROW220 OTHER TASK ACTIVE')
        with self.assertRaises(RuntimeError):
            hw.read_power()

    def test_power_read_partial_zero_current_and_no_stale_wheel_mixing(self):
        hw=ChassisTelemetry()
        def line(s):
            return hw.read('ROWPOWER '+s,4)
        def result():
            return hw.snapshot(4,True)['power']
        self.assertFalse(line('id=1 phase_mA=9'))
        self.assertTrue(line('READ ID1..4'))
        for i in range(1,5):
            for fields in ('bus_mV=15222','phase_mA=0','open_mA=1200 closed_stall_max_mA=2400 max_output_mV=4010',
                           'flags=0x0D enabled=1 stall=1 protected=1'):
                self.assertTrue(line('id='+str(i)+' '+fields))
        self.assertTrue(line('id=1 fw=EMM loop=1 raw_per_rpm=10'))
        self.assertTrue(line('id=2 fw=EMM loop=1 raw_per_rpm=1'))
        self.assertTrue(line('id=3 fw=X loop=0 raw_per_rpm=0'))
        self.assertFalse(line('id=2 fw=EMM loop=1 raw_per_rpm=2'))
        self.assertFalse(line('id=3 fw=X loop=1 raw_per_rpm=10'))
        self.assertTrue(line('id=1 stall_guard=1 stall_rpm=8 stall_mA=3000 stall_ms=2000'))
        self.assertFalse(line('id=1 stall_guard=1 stall_rpm=8 stall_mA=3000 stall_ms=90000'))
        self.assertTrue(line('DONE'))
        self.assertEqual(result()['state'],'done')
        self.assertEqual(result()['wheels']['4']['phase_mA'],0)
        self.assertEqual(result()['wheels']['4']['flags'],13)
        self.assertEqual(result()['wheels']['1']['stall_ms'],2000)
        self.assertEqual(result()['wheels']['1']['raw_per_rpm'],10)
        self.assertEqual(result()['wheels']['3']['fw'],'X')
        self.assertNotIn('stall_ms',result()['wheels']['4'])
        line('READ ID1..4')
        self.assertFalse(line('id=1 bus_mV=99000'))
        self.assertFalse(line('id=1 op=FF TIMEOUT'))
        self.assertFalse(line('id=1 flags=0x0D enabled=1 stall=0 protected=0'))
        line('id=1 op=24 TIMEOUT')
        line('id=2 op=42 UNRECOGNIZED_REPLY')
        line('DONE')
        self.assertEqual(result()['state'],'partial')
        self.assertEqual(result()['wheels'],{'1':{'errors':{'24':'TIMEOUT'}},'2':{'errors':{'42':'UNRECOGNIZED_REPLY'}}})
        line('READ ID1..4')
        line('CANCEL ACTIVE')
        self.assertEqual(result()['state'],'cancelled')
        self.assertEqual(result()['wheels'],{})
        line('BUSY')
        self.assertEqual(result()['state'],'busy')

    def test_one_operator_query_reaches_serial_once_with_four_wheel_replies(self):
        sent=threading.Event()
        writes=[]
        class Wire:
            def __init__(self):
                self.buf=bytearray()
            @property
            def in_waiting(self):
                return len(self.buf)
            def write(self,b):
                command=b.decode().strip()
                writes.append(command)
                if command==POWER:
                    lines=['ROWPOWER READ ID1..4']
                    for i in range(1,5):
                        lines.extend(f'ROWPOWER id={i} '+msg for msg in [
                            'flags=0x01 enabled=1 stall=0 protected=0','bus_mV=15000',
                            'phase_mA=0','open_mA=900 closed_stall_max_mA=1500 max_output_mV=5000'])
                    self.buf.extend(('\n'.join(lines+['ROWPOWER DONE',''])).encode())
                    sent.set()
                return len(b)
            def read(self,n):
                time.sleep(.002)
                b=self.buf[:n]
                del self.buf[:n]
                return b
            def close(self):
                pass
        hw=WirelessChassis(serial_factory=lambda _:Wire())
        hw.connect()
        try:
            until=time.monotonic()+1
            while not hw.snapshot()['port_open'] and time.monotonic()<until:time.sleep(.002)
            hw._line('ROWREMOTE start=1 stop=1 jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1')
            hw._line('ROW220 KEYS DEFAULT RIGHT mode=OPEN')
            hw._line('X5 rev=SHUTTLE75R31.12-RIDGES eth=100M-full peer=1 bench=OFF job=0 '
                     'flags=6 wheel_age=10 vFL=0/0 yaw10=30 rate10=0 arm=IDLE last=0 result=0')
            Workbench.action(SimpleNamespace(chassis=hw),'wheel-power',{})
            self.assertTrue(sent.wait(1))
            until=time.monotonic()+1
            while hw.snapshot()['power']['state']!='done' and time.monotonic()<until:time.sleep(.002)
            self.assertEqual(hw.snapshot()['power']['state'],'done')
            self.assertTrue(hw.snapshot()['can_read_power'])
            self.assertEqual(writes.count(POWER),1)
            self.assertFalse(any(c==START or c==STOP or c.startswith('row220 jog ') for c in writes))
        finally:
            hw.disconnect()

    def test_expiration_reconnect_and_duplicate(self):
        now, hw = [100.], FakeChassis()
        c=OperatorControls(hw,lambda:True,lambda:now[0])
        def ticket():
            return dict(ticket=c.snapshot()['ticket'])
        old=ticket()
        now[0]+=3
        with self.assertRaises(ValueError):
            c.submit('start',old)
        old=ticket()
        hw.epoch+=1
        with self.assertRaises(ValueError):
            c.submit('start',old)
        current=ticket()
        c.submit('start',current)
        with self.assertRaises(ValueError):
            c.submit('start',current)
        self.assertEqual(hw.actions,['start'])

    def test_auto_pick_jog_preserves_direction_and_distance_without_pc_preview(self):
        class Chassis(FakeChassis):
            def jog(self, direction, mm, guide, *, rear_mm, auto_pick):
                self.actions.append((direction, mm, guide, rear_mm, auto_pick))
        hw = Chassis()
        controls = OperatorControls(hw, lambda: False)
        for direction, mode in (('right', {}), ('left', {'auto_pick_mode': 'pick'})):
            ticket = controls.snapshot()['ticket']
            controls.submit('jog', dict(ticket=ticket, direction=direction, mm=75000,
                                        guide='ridge', rear_mm=10, auto_pick=True, **mode))
        self.assertEqual(hw.actions, [('right', 75000, 'ridge', 10, True),
                                      ('left', 75000, 'ridge', 10, True)])

    def test_stop_during_slow_state_invalidates_delayed_browser_start(self):
        # Real local HTTP handlers with in-memory hardware. The earlier POST reaches
        # the server first but its body doesn't finish arriving until after STOP.
        hw=FakeChassis()
        launched=threading.Event()
        release=threading.Event()
        def state():
            launched.set()
            release.wait(2)
            return {}
        obj=SimpleNamespace(token='test',state=state,controls=OperatorControls(hw,lambda:True))
        obj.action=lambda name,body: Workbench.action(obj,name,body)
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        server.app=obj
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        conns=[]
        def conn():
            c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=2)
            conns.append(c)
            return c
        headers={'Host':f'127.0.0.1:{PORT}','X-Field-Session':'test'}
        try:
            slow=conn()
            slow.request('GET','/api/state',headers=headers)
            self.assertTrue(launched.wait(1))
            quick=conn()
            quick.request('GET','/api/control',headers=headers)
            ticket=json.load(quick.getresponse())['ticket']
            delayed=conn()
            body=json.dumps(dict(ticket=ticket)).encode()
            delayed.putrequest('POST','/actions/start',skip_host=True)
            for k,v in headers.items():delayed.putheader(k,v)
            delayed.putheader('Content-Length',str(len(body)))
            delayed.endheaders()
            stop=conn()
            stop.request('POST','/actions/stop',body=b'{}',headers=headers)
            self.assertEqual(stop.getresponse().status,200)
            self.assertFalse(release.is_set())
            delayed.send(body)
            self.assertEqual(delayed.getresponse().status,409)
            self.assertEqual(hw.actions,['stop'])
        finally:
            release.set()
            slow.getresponse().read()
            for c in conns:c.close()
            server.shutdown()
            server.server_close()
            thread.join(1)

    def test_slow_serial_write_does_not_block_stop_or_snapshot(self):
        writing, resume, stopped=threading.Event(),threading.Event(),threading.Event()
        writes=[]
        class Wire:
            in_waiting=0
            def write(self,b):
                name=b.decode().strip()
                writes.append(name)
                if name==START:
                    writing.set()
                    resume.wait(2)
                elif name==STOP:
                    stopped.set()
                return len(b)
            def read(self,_):
                time.sleep(.002)
                return b''
            def close(self):
                pass
        hw=WirelessChassis(serial_factory=lambda _:Wire())
        hw.connect()
        try:
            due=time.monotonic()+1
            while not hw.snapshot()['port_open'] and time.monotonic()<due:time.sleep(.001)
            hw._line('ROWREMOTE start=1 stop=1')
            hw._line('ROW220 KEYS DEFAULT RIGHT mode=OPEN')
            hw.start()
            self.assertTrue(writing.wait(1))
            at=time.monotonic()
            self.assertTrue(hw.snapshot()['can_stop'])
            hw.stop()
            self.assertLess(time.monotonic()-at,.3)
            resume.set()
            self.assertTrue(stopped.wait(1))
            self.assertEqual([c for c in writes if c in (START,STOP)],[START,STOP])
        finally:
            resume.set()
            hw.disconnect()


if __name__=='__main__':
    unittest.main()
