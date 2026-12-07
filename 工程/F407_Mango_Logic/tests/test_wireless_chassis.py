from pathlib import Path
import sys
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"x5"))
from wireless_chassis import ChassisTelemetry, WirelessChassis, START, STOP


READY = "ROW220 KEYS DEFAULT RIGHT mode=RIDGES"
CAP = "ROWREMOTE start=1 stop=1"
JOG_CAP = CAP+" jog_min_mm=20 jog_max_mm=200"
TRAIN_CAP = (CAP+" jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1"
            +" jog_right2200=1 ridge_jog=1 ridge_bidir=1 train=1")
TRAIN_RIGHT = "row220 train right 2200"
TRAIN_LEFT = "row220 train left 2200"
JOG = "ROWJOG RUN dir=LEFT s=4 goal=100 why=JOG rev=SHUTTLE75R31.11-RIDGES"
X5 = ("X5 rev=SHUTTLE75R31.11-RIDGES eth=100M-full peer=1 bench=OFF job=0 flags=6 "
      "wheel_age=38 vFL=0/0 yaw10=375 rate10=0 arm=IDLE last=0 result=0")
TRAIN_X5 = X5.replace("31.11","31.22")
RUN = ("ROW220 RUN run=825674 phase=1 dir=-1 s=412 goal=2200 target=0 "
       "why=ROW220 SCOUT mode=RIDGES rev=SHUTTLE75R31.11-RIDGES")
DONE = RUN.replace(" RUN ", " DONE ").replace("s=412", "s=2201").replace("SCOUT","END")
FAULT = ("BASEFAULT cause=ACK_REJECTED run=825674 ms=297784 mode=2 step=8 id=1 op=F6 "
         "elapsed_ms=0 limit_ms=80 can_id=100 dlc=3 data=F6E26B delta_mm10=0 limit_mm10=0")
TOF = ("TOF bits F/B/L/R weak=0 idle=8 SDA/SCL=3 frame_age_ms=5/22/90/350 "
       "raw_status=9/9/9/-1 recoveries=0/0/0/0")
DRIVE = ("ROWDRV t=147 run=825674 ph=1 pose=1 obs=0 s=412 x=25 line=27 yaw10=0 rate10=0 "
         "turn10=0 cmdFL=5/-100 velFL=4/-93 wheelGoal=3/4/-2/-1 rpm=3/3/-2/-1")


class FakeSerial:
    def __init__(self):
        self.lock = threading.RLock()
        self.data = bytearray()
        self.commands = []
        self.closed = False
        self.lose_command = None
        self.responses = {"row220 remote": CAP, "row220 status": READY, "x5status": X5}

    def push(self, line):
        with self.lock:
            self.data.extend((line+"\r\n").encode())

    def write(self, payload):
        cmd = payload.decode().strip()
        with self.lock:
            self.commands.append(cmd)
            if cmd==self.lose_command:
                raise OSError("lost wireless DAP")
            if cmd in self.responses:
                self.push(self.responses[cmd])
        return len(payload)

    def read(self, count):
        time.sleep(.003)
        with self.lock:
            n = min(7, count, len(self.data))  # Fragment real-length replies.
            value = bytes(self.data[:n])
            del self.data[:n]
            return value

    @property
    def in_waiting(self):
        return len(self.data)

    def close(self):
        self.closed = True


def wait_for(check):
    end = time.monotonic()+3
    while time.monotonic()<end:
        if check():
            return
        time.sleep(.008)
    raise AssertionError("timed out waiting for synthetic UART")


def training_frame(run, direction, state):
    distance, reason = (2195, "END") if state=="DONE" else (800, "MOVE")
    return (f"ROWJOG {state} dir={direction} s={distance} goal=2200 raw_mm={distance} "
            f"scale_milli=1000 run={run} ms=6200 start_ms=1300 why={reason} rev=SHUTTLE75R31.22-RIDGES")


class TelemetryTests(unittest.TestCase):
    def test_wheel_status_before_leg_does_not_show_zero_as_current(self):
        t=ChassisTelemetry()
        t.read('BASEWHEELS ms=24981 flags=03/01/01/01 rpm=0/0/0/0',1)
        t.read('ROWJOG RUN dir=RIGHT s=4 goal=2200 run=25123 ms=26323 start_ms=25123 why=MOVE rev=R31.24',1.3)
        self.assertFalse(t.snapshot(1.3,True)['wheel_status']['fresh'])
        t.read('BASEWHEELS ms=26400 flags=01/01/01/01 rpm=8/0/0/4',1.4)
        self.assertTrue(t.snapshot(1.5,True)['wheel_status']['fresh'])
        self.assertFalse(t.snapshot(2.4,True)['wheel_status']['fresh'])

    def test_jog_wheel_feedback_belongs_to_current_jog(self):
        route=('ROWJOG RUN dir=RIGHT s=3 goal=100 raw_mm=3 scale_milli=1000 '
               'run=825674 ms=160 start_ms=120 why=START rev=SHUTTLE75R31.15-RIDGES')
        t=ChassisTelemetry()
        for version,frame,expect in [('31.15',DRIVE,True),('31.14',DRIVE,False),
                                     ('31.15',DRIVE.replace('825674','825673'),False),
                                     ('31.15',DRIVE.replace('t=147','t=119'),False)]:
            with self.subTest(version=version,frame=frame):
                self.assertTrue(t.read(route.replace('31.15',version),1))
                self.assertTrue(t.read(frame,2))
                wheel=t.snapshot(2,True)['drive']
                if expect:
                    self.assertEqual(wheel['rpm'],[3,3,-2,-1])
                else:
                    self.assertIsNone(wheel)
        t.read(route.replace("ROWJOG RUN","ROWJOG STOPPED"),3)
        parked=DRIVE.replace("pose=1","pose=0").replace("3/4/-2/-1","0/0/0/0").replace("3/3/-2/-1","0/0/0/0")
        t.read(parked,3)
        drive=t.snapshot(3,True)["drive"]
        self.assertEqual((drive["cmd_mm_s"],drive["feedback_mm_s"]),([0,0],[0,0]))
        t.read(JOG,3)  # Legacy ROWJOG without a run ID.
        t.read(DRIVE,3)
        self.assertIsNone(t.snapshot(3,True)['drive'])

    def test_fixed_right_jog_frozen_time(self):
        t=ChassisTelemetry()
        fmt='ROWJOG {} dir=RIGHT s=2200 goal=2200 run=37 ms={} start_ms=1000{} why=JOG rev=TEST'
        def route(state,tick,extra=''):
            self.assertTrue(t.read(fmt.format(state,tick,extra),1))
            return t.groups['route'][1]
        self.assertEqual(route('RUN',2000)['duration_ms'],1000)
        self.assertEqual(route('STOPPED',5010)['duration_ms'],4010)
        self.assertEqual(route('STOPPED',15010)['duration_ms'],4010)
        self.assertEqual(route('DONE',28000,' end_ms=6000')['duration_ms'],5000)
        self.assertEqual(route('DONE',32000,' end_ms=6000')['duration_ms'],5000)

    def test_live_wheel_flags_have_an_independent_timestamp_and_missing_slots(self):
        telemetry=ChassisTelemetry()
        self.assertTrue(telemetry.read('BASEWHEELS ms=18 flags=0D/05/-/03 rpm=-20/0/-/7',2))
        s=telemetry.snapshot(2,True)['wheel_status']
        self.assertEqual((s['flags'],s['rpm']),([13,5,None,3],[-20,0,None,7]))
        self.assertTrue(telemetry.read('BASEFAULT none',3))
        self.assertTrue(telemetry.read('BASEWHEELS ms=19 flags=01/01/01/01 rpm=0/0/0/0',4))
        self.assertFalse(telemetry.read('BASEWHEELS ms=20 flags=0D/01/FF rpm=0/0/0/0',5))
        self.assertEqual(telemetry.snapshot(5,True)['wheel_status']['flags'],[1,1,1,1])
        self.assertFalse(telemetry.snapshot(100,True)['wheel_status']['fresh'])
        for field in ('output_limit_raw','max_output_mV'):
            self.assertTrue(telemetry.read('ROWPOWER READ ID1..4',101))
            self.assertTrue(telemetry.read('ROWPOWER id=1 open_mA=1200 closed_stall_max_mA=3000 '+field+'=5000',102))
            wheel=telemetry.snapshot(102,True)['power']['wheels']['1']
            self.assertEqual(wheel['output_limit_raw'],5000)
            self.assertNotIn('max_output_mV',wheel)
        api=WirelessChassis(clock=lambda:2)
        api._port_open=True
        for line in (X5,CAP+' jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1',
                     RUN.replace(' RUN ',' STOPPED ').replace('SCOUT','CAN'),FAULT):
            api._line(line)
        status=api.snapshot()
        self.assertTrue(status['can_jog'] and status['power_fault_stop'])
        self.assertFalse(status['can_read_power'])

    def test_jog_last_action_reports_actual_result(self):
        api=WirelessChassis(clock=lambda:0)
        cases = [('STOPPED','CAN',3,'底盘驱动故障'),
                 ('STOPPED','WHEEL STALL',40,'轮电机疑似堵转'),
                 ('STOPPED','NO PROGRESS',28,'横移持续无进展'),
                 ('DONE','END',100,'右移已完成')]
        for state,reason,progress,expected in cases:
            with self.subTest(state=state):
                route=JOG.replace('dir=LEFT','dir=RIGHT').replace('why=JOG','run=825674 why=JOG')
                api._motion_command='row220 jog right 100'
                api._start_sent=0
                api._line(route)
                self.assertIn('已开始横移',api.snapshot()['last_action'])
                api._line(FAULT)
                terminal=route.replace(' RUN ',f' {state} ').replace('s=4',f's={progress}').replace('why=JOG','why='+reason)
                api._line(terminal)
                result=api.snapshot()
                self.assertIn(expected,result['last_action'])
                self.assertIn(f'{progress} / 100 mm',result['last_action'])
                self.assertEqual(result['fault']['id'],1)
                api._start_sent=0
                api._line(terminal)
                self.assertIsNotNone(api._start_sent)

    def test_jog_startup_and_recovery_status_keep_the_jog_running(self):
        api=WirelessChassis(clock=lambda:0)
        api._port_open=True
        api._line(CAP)
        route=JOG.replace('why=JOG','run=825674 why=JOG')
        phases = [('START FOLLOW','等待四轮跟随'), ('START RAMP','正在平滑提速'),
                  ('RECOVERY UNLOAD','正在卸载'), ('RECOVERY PROBE','低速试走'),
                  ('RECOVERY HOLD','零速等待'), ('RECOVERY RESUMED','继续本趟横移')]
        for phase,message in phases:
            with self.subTest(phase=phase):
                api._line(route.replace('why=JOG','why='+phase))
                status=api.snapshot()
                self.assertEqual(status['route']['state'],'RUN')
                self.assertIn(message,status['last_action'])
                self.assertTrue(status['can_stop'])

    def test_fault_snapshot_correlates_run_drive_and_board_time(self):
        t=ChassisTelemetry()
        route='ROWJOG STOPPING dir=RIGHT s=3 goal=100 raw_mm=3 scale_milli=1000 run=11388 ms=15000 start_ms=11388 why=CAN rev=R31.14'
        fault=FAULT.replace('825674','11388').replace('297784','13721')
        line='BASEFAULTDRIVE run=11388 id=1 fault_ms=13721 flags=0x0D flags_ms=13740 rpm=NA rpm_ms=0 bus_mV=14720 bus_ms=13790'
        t.read(route,0)
        t.read(fault,0)
        self.assertTrue(t.read(line.replace('id=1 ','id=3 '),0))
        self.assertNotIn('drive_sample',t.snapshot(1,True)['fault'])
        self.assertTrue(t.read(line.replace('fault_ms=13721','fault_ms=17000'),0))
        self.assertNotIn('drive_sample',t.snapshot(1,True)['fault'])
        self.assertFalse(t.read(line.replace('rpm_ms=0','rpm_ms=8'),0))
        self.assertTrue(t.read(line,1))
        # The latched first fault survives gaps between status polls.
        t.read(route,9)
        f=t.snapshot(9,True)['fault']
        self.assertFalse(f['fresh'])
        self.assertEqual(f['drive_sample']['flags'],13)
        self.assertIsNone(f['drive_sample']['rpm'])
        self.assertEqual(f['drive_sample']['bus_mV'],14720)
        t.read(route.replace('run=11388','run=11233'),10)
        self.assertIsNone(t.snapshot(10,True)['fault'])

    def test_first_fault_task_and_freshness(self):
        t = ChassisTelemetry()
        for line in (RUN, DRIVE, X5, FAULT, TOF, "ROWLASER F/B/L/R=80/74/340/-1",
                     "ROWSCALE left_milli=492 right_milli=537 forward_milli=1000",
                     "IMU yaw_cdeg=3754 age_ms=44 frames=682 control_yaw_cdeg=0 wheel_backup=0"):
            self.assertTrue(t.read(line, 7), line)
        s = t.snapshot(7.15, True)
        self.assertEqual((s["route"]["s_mm"], s["drive"]["rpm"], s["arm"]["phase"]),
                         (412,[3,3,-2,-1],"IDLE"))
        self.assertEqual((s["fault"]["id"], s["fault"]["frame"]), (1, "F6E26B"))
        self.assertEqual(s["laser"]["valid"], [True, True, True, None])
        self.assertEqual(s["imu"]["yaw_deg"], 37.54)
        self.assertEqual((s["scale"]["left_milli"],s["scale"]["right_milli"],s["scale"]["forward_milli"]),
                         (492,537,1000))
        self.assertTrue(s["can1"]["valid"] and s["ethernet"]["peer"])
        for expired in (t.snapshot(19,True), t.snapshot(7.15,False)):
            self.assertFalse(expired["connected"] or expired["route"]["fresh"])
            self.assertEqual(expired["laser"]["distance_mm"],[None]*4)

    def test_incomplete_and_wrong_firmware(self):
        t = ChassisTelemetry()
        self.assertFalse(t.read(RUN+X5, 0))
        self.assertFalse(t.read(RUN[:45], 0))
        self.assertTrue(t.read(RUN+" raw_mm=924 scale_milli=446", .5))
        self.assertEqual(t.snapshot(.5,True)["route"]["raw_mm"],924)
        for line in (X5,CAP,"HEALTH uptime=50000"):
            self.assertTrue(t.read(line, 1))
        t.read("HEALTH uptime=3", 2)
        self.assertFalse(t.remote)
        self.assertIsNone(t.snapshot(2,True)["arm"])
        t.read(X5,3)
        t.read(CAP,3)
        t.read(X5.replace("31.11","31.10"),4)
        self.assertFalse(t.remote)


class TransportTests(unittest.TestCase):
    def test_scored_ten_legs_confirm_best_and_end_without_eleventh(self):
        self.prepare_training()
        self.api._line(TRAIN_CAP+" score5=1")
        self.fake.responses.update({"row220 train begin 10":"ROWTRAIN READY",
                                    "row220 train end":"ROWTRAIN END"})
        self.api.train(10,scored=True).result(1)
        profile=(100,20,-100,-20)
        for i in range(10):
            side="RIGHT" if i%2==0 else "LEFT"
            motion=TRAIN_RIGHT if side=="RIGHT" else TRAIN_LEFT
            if i>=8:
                wait_for(lambda:self.fake.commands.count("row220 train profile")==i-7)
                self.api._line("ROWPROFILE right=100/20 left=-100/-20")
                wait_for(lambda:self.fake.commands.count("row220 train profile 100 20 -100 -20")==i-7)
                self.api._line("ROWPROFILE right=100/20 left=-100/-20")
            wait_for(lambda:self.fake.commands.count(motion)==i//2+1)
            run=301+i
            start=8000+6000*i
            slip,trim=profile[:2] if side=="RIGHT" else profile[2:]
            self.api._line(f"ROWCAND run={run} dir={side} slip_milli={slip} trim100={trim}")
            fmt=f" dir={side} s={{}} goal=2200 run={run} ms={{}} start_ms={start}"
            self.api._line("ROWJOG RUN"+fmt.format(0,start)+" why=START rev=SHUTTLE75R31.22-RIDGES")
            for ms in range(0,5100,100):
                self.api._line(f"ROWTRACE run={run} ms={start+ms} s={round(ms*.44)} yaw100=3 peak100=5 gap=64/62 age=10/12 cmd=440 vel=440 valid=7")
            self.api._line("ROWJOG DONE"+fmt.format(2200,start+5000)+f" end_ms={start+5000} why=END rev=SHUTTLE75R31.22-RIDGES")
            self.api._line(TRAIN_X5)
        wait_for(lambda:self.fake.commands.count("row220 train profile 100 20 -100 -20")==3)
        self.api._line("ROWPROFILE right=100/20 left=-100/-20")
        wait_for(lambda:not self.api.snapshot()["training_active"])
        trial=self.api.snapshot()["trials"]
        self.assertEqual(trial["result"],"complete")
        self.assertEqual(trial["applied"],list(profile))
        self.assertTrue(trial["ranking"]["complete"])
        self.assertEqual(len(trial["reports"]),10)
        self.assertEqual(len(self.api.drain_trials()),11)
        self.assertEqual(self.fake.commands.count(TRAIN_RIGHT),5)
        self.assertEqual(self.fake.commands.count(TRAIN_LEFT),5)

    def prepare_training(self):
        # Hold periodic replies so only the explicitly released wheel and
        # route frames can authorize the next leg.
        with self.fake.lock:
            self.fake.responses={"row220 remote":TRAIN_CAP}
        self.api._line(TRAIN_X5)
        self.api._line(TRAIN_CAP)
        self.api._line(training_frame(100,"LEFT","DONE"))

    def begin_training(self):
        self.prepare_training()
        self.api.train(12).result(1)
        self.assertEqual(self.fake.commands.count("row220 train begin 12"),1)
        self.assertNotIn(TRAIN_RIGHT,self.fake.commands)
        self.fake.push("ROWTRAIN READY")
        wait_for(lambda:TRAIN_RIGHT in self.fake.commands)

    def test_training_reverses_only_after_matching_end_and_new_stopped_feedback(self):
        self.begin_training()
        self.api._line(training_frame(100,"LEFT","DONE"))
        self.assertTrue(self.api.snapshot()["training_active"])
        self.api._line(training_frame(101,"RIGHT","RUN"))
        self.api._line(training_frame(101,"RIGHT","DONE"))
        self.api._line(training_frame(101,"RIGHT","DONE"))
        with self.api._lock:
            self.api._training_tick(self.api._clock())
            self.assertIsNone(self.api._pending)
        for frame in (TRAIN_X5.replace("vFL=0/0","vFL=0/8"),TRAIN_X5.replace("flags=6","flags=4"),
                      TRAIN_X5.replace("arm=IDLE","arm=PICK")):
            with self.api._lock:
                self.api._line(frame)
                self.api._training_tick(self.api._clock())
                self.assertIsNone(self.api._pending)
        self.assertNotIn(TRAIN_LEFT,self.fake.commands)
        self.fake.push(TRAIN_X5)
        wait_for(lambda:TRAIN_LEFT in self.fake.commands)
        self.api._line(training_frame(101,"RIGHT","DONE"))
        self.api._line(training_frame(102,"LEFT","RUN"))
        self.api._line(training_frame(102,"LEFT","DONE"))
        self.api._line(TRAIN_X5)
        wait_for(lambda:self.fake.commands.count(TRAIN_RIGHT)==2)
        self.assertEqual([c for c in self.fake.commands if c in (TRAIN_RIGHT,TRAIN_LEFT)],
                         [TRAIN_RIGHT,TRAIN_LEFT,TRAIN_RIGHT])
        self.api.stop().result(1)
        self.api._line(training_frame(103,"RIGHT","DONE"))
        self.api._line(TRAIN_X5)
        self.assertFalse(self.api.snapshot()["training_active"])
        self.assertEqual(self.fake.commands.count(TRAIN_LEFT),1)

    def test_training_refusal_and_wrong_terminal_do_not_advance(self):
        self.begin_training()
        self.api._line(training_frame(101,"RIGHT","RUN"))
        self.api._line(training_frame(102,"RIGHT","DONE"))
        wait_for(lambda:STOP in self.fake.commands)
        self.assertFalse(self.api.snapshot()["training_active"])
        self.assertNotIn(TRAIN_LEFT,self.fake.commands)
        self.api._line(READY)
        self.prepare_training()
        self.api.train(7).result(1)
        self.fake.push("ROWTRAIN REFUSED paired ridge clearance")
        wait_for(lambda:not self.api.snapshot()["training_active"])
        self.assertIn("垄间净距",self.api.snapshot()["training_message"])
        self.assertEqual(self.fake.commands.count(STOP),1)
        self.assertEqual(self.fake.commands.count(TRAIN_RIGHT),1)

    def test_training_validates_measurement_and_does_not_resume_after_link_loss(self):
        with self.assertRaises(RuntimeError):
            self.api.train(0)
        self.prepare_training()
        for bad in (None,True,-1,201,12.5,"12"):
            with self.subTest(bad=bad),self.assertRaises(ValueError):
                self.api.train(bad)
        self.fake.lose_command=TRAIN_RIGHT
        self.api.train(0).result(1)
        self.fake.push("ROWTRAIN READY")
        wait_for(lambda:self.fake.closed)
        self.assertFalse(self.api.snapshot()["training_active"])
        again=FakeSerial()
        self.api._open=lambda name:again
        self.api.connect()
        wait_for(lambda:self.api.snapshot()["can_start"])
        self.assertFalse(any(cmd.startswith("row220 train ") and not cmd.endswith("status") for cmd in again.commands))

    def setUp(self):
        self.fake = FakeSerial()
        self.api = WirelessChassis(serial_factory=lambda name: self.fake)
        self.api.connect()
        self.addCleanup(self.api.disconnect)
        wait_for(lambda:self.api.snapshot()["can_start"])

    def test_explicit_start_and_stop_once(self):
        self.assertNotIn(START,self.fake.commands)
        self.assertIn("已写入", self.api.stop().result())
        self.assertEqual(self.fake.commands.count(STOP),1)
        wait_for(lambda:self.api.snapshot()["can_start"])
        self.assertIn("已写入", self.api.start().result())
        with self.assertRaises(RuntimeError):
            self.api.start()
        wait_for(lambda:START in self.fake.commands)
        self.fake.responses["row220 status"]=RUN
        self.fake.push("ROWREMOTE STARTED")
        self.fake.push(RUN)
        wait_for(lambda:(self.api.snapshot()["route"] or {}).get("state")=="RUN")
        self.fake.responses["row220 status"]=DONE
        self.api.stop().result()
        wait_for(lambda:self.api.snapshot()["can_start"])
        self.api.stop().result()
        self.assertEqual(self.fake.commands.count(START),1)
        self.assertEqual(self.fake.commands.count(STOP),3)

    def test_stop_is_transmitted_when_f407_is_already_stopping(self):
        line=RUN.replace(' RUN ',' STOPPING ').replace('SCOUT','CAN')
        self.fake.responses['row220 status']=line
        self.fake.push(line)
        wait_for(lambda:self.api.snapshot()['route'].get('state')=='STOPPING')
        self.assertTrue(self.api.snapshot()['can_stop'])
        self.assertIn('已写入', self.api.stop().result())
        self.assertFalse(self.api.snapshot()['can_start'])
        self.assertIn('已写入', self.api.stop().result())
        self.assertEqual(self.fake.commands.count(STOP),2)

    def test_loss_does_not_replay_start_after_reconnect(self):
        self.fake.lose_command = START
        with self.assertRaisesRegex(RuntimeError,"写入中断"):
            self.api.start().result()
        wait_for(lambda:self.fake.closed)
        s = self.api.snapshot()
        self.assertFalse(s["port_open"] or s["can_start"])
        replacement = FakeSerial()
        self.api._open = lambda name: replacement
        self.api.connect()
        wait_for(lambda:self.api.snapshot()["can_start"])
        self.assertNotIn(START,replacement.commands)
        self.assertNotIn(STOP,replacement.commands)

    def test_physical_key_busy_and_idle_cancel(self):
        self.fake.responses["row220 status"]=RUN
        self.fake.push(RUN)
        wait_for(lambda:not self.api.snapshot()["can_start"])
        with self.assertRaises(RuntimeError):
            self.api.start()
        self.api.stop()
        wait_for(lambda:STOP in self.fake.commands)
        self.assertNotIn(START,self.fake.commands)
        self.assertEqual(self.fake.commands.count(STOP),1)

    def test_pending_start_can_be_cancelled_before_write(self):
        with self.api._lock:
            start=self.api.start()
            stop=self.api.stop()
            self.assertIs(stop,self.api.stop())
        with self.assertRaisesRegex(RuntimeError, "停车取消"):
            start.result()
        self.assertIn("已写入",stop.result())
        wait_for(lambda:self.api.snapshot()["can_start"])
        self.assertNotIn(START,self.fake.commands)
        self.assertEqual(self.fake.commands.count(STOP),1)

    def test_jog_checks_capability_mm_and_is_single_shot(self):
        self.assertFalse(self.api.snapshot()["can_jog"])
        with self.assertRaises(RuntimeError):
            self.api.jog("left")
        self.fake.push(JOG_CAP)
        wait_for(lambda:self.api.snapshot()["can_jog"])
        self.assertEqual(self.api.snapshot()["jog_range_mm"],[20,200])
        for direction,length in (("left",19),("right",201),("left",20.5),("right",True),("up",100)):
            with self.assertRaises(ValueError):
                self.api.jog(direction,length)
        self.api.jog("left")
        with self.assertRaises(RuntimeError):
            self.api.jog("right",20)
        with self.assertRaises(RuntimeError):
            self.api.start()
        wait_for(lambda:"row220 jog left 100" in self.fake.commands)
        self.fake.responses["row220 status"]=JOG
        self.fake.push(JOG)
        wait_for(lambda:self.api.snapshot()["route"].get("kind")=="jog")
        s=self.api.snapshot()
        self.assertEqual((s["route"]["direction"],s["route"]["s_mm"],s["route"]["goal_mm"]),("LEFT",4,100))
        self.assertIsNone(s["route"]["run_id"])
        self.assertFalse(s["can_start"] or s["can_jog"])
        with self.api._lock:
            stop=self.api.stop()
            self.assertIs(stop,self.api.stop())
        stop.result()
        self.assertEqual(self.fake.commands.count(STOP),1)
        complete=JOG.replace(" RUN "," STOPPED ").replace("why=JOG","why=UART")
        self.fake.responses["row220 status"]=complete
        self.fake.push(complete)
        wait_for(lambda:self.api.snapshot()["can_jog"])
        self.assertEqual(self.fake.commands.count("row220 jog left 100"),1)
        self.assertNotIn(START,self.fake.commands)

    def test_fixed_right_2200_requires_exact_capability_and_direction(self):
        cap=CAP+' jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1'
        self.fake.push(cap)
        wait_for(lambda:self.api.snapshot()['can_jog'])
        with self.assertRaises(ValueError):
            self.api.jog('right',2200)
        self.fake.push(cap+' jog_right2200=1')
        wait_for(lambda:self.api.snapshot()['jog_right2200_supported'])
        for direction,mm in [('left',2200),('forward',2200),('right',2199),('right',1001),('right',2201)]:
            with self.assertRaises(ValueError):
                self.api.jog(direction,mm)
        self.api.jog('right',2200).result()
        self.assertEqual(self.fake.commands.count('row220 jog right 2200'),1)
        self.assertNotIn(START,self.fake.commands)

    def test_centered_jog_requires_capability_and_sends_one_addressed_command(self):
        cap=CAP+' jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1 jog_right2200=1'
        self.fake.push(cap)
        wait_for(lambda:self.api.snapshot()['can_jog'])
        with self.assertRaises(RuntimeError):
            self.api.jog('right',2200,'ridge')
        self.fake.push(cap+' ridge_jog=1')
        wait_for(lambda:self.api.snapshot()['ridge_jog_supported'])
        self.api.jog('right',2200,'ridge').result()
        self.assertEqual(self.fake.commands.count('row220 jog ridge right 2200'),1)
        self.assertNotIn('row220 jog right 2200',self.fake.commands)

    def test_existing_extended_range_accepts_rear_overhang(self):
        profile_cap=TRAIN_CAP+' score5=1 jog_right_max_mm=4000 jog_speed_max_mm_s=470 jog_torque_max_ma=3000'
        self.fake.responses['row220 remote']=profile_cap
        self.fake.push(profile_cap)
        wait_for(lambda:self.api.snapshot()['jog_right_max_mm']==4000 and self.api.snapshot()['can_calibrate_forward'])
        self.assertEqual(self.api.snapshot()['jog_range_mm'],[20,1000])
        self.assertEqual(self.api.snapshot()['jog_speed_max_mm_s'],470)
        self.assertEqual(self.api.snapshot()['jog_torque_max_ma'],3000)
        for direction,mm in [('left',4001),('right',4001)]:
            with self.subTest(direction=direction,mm=mm),self.assertRaises(ValueError):
                self.api.jog(direction,mm)
        with self.assertRaises(ValueError):
            self.api.jog('right',1000,rear_mm=10)
        for guide in ('auto','ridge'):
            self.api.jog('right',4000,guide,rear_mm=10,speed_mm_s=400).result()
            ridge='ridge ' if guide=='ridge' else ''
            self.assertEqual(self.fake.commands.count(f'row220 jog {ridge}right 4000 rearover 10 speed 400'),1)
            self.fake.push('ROWJOG REFUSED busy or feedback unavailable')
            wait_for(lambda:self.api.snapshot()['can_jog'])
        for speed in (79,471,True,270.5):
            with self.subTest(speed=speed),self.assertRaises(ValueError):
                self.api.jog('left',100,speed_mm_s=speed)
        self.api.jog('left',100,rear_mm=10,speed_mm_s=400).result()
        self.assertEqual(self.fake.commands.count('row220 jog left 100 rearover 10 speed 400'),1)
        self.fake.push('ROWJOG REFUSED busy or feedback unavailable')
        wait_for(lambda:self.api.snapshot()['can_jog'])
        self.fake.responses['row220 remote']=TRAIN_CAP
        self.fake.push(TRAIN_CAP)
        wait_for(lambda:self.api.snapshot()['jog_right_max_mm'] is None)
        with self.assertRaises(ValueError):
            self.api.jog('right',4000)
        with self.assertRaises(RuntimeError):
            self.api.jog('right',100,speed_mm_s=400)

    def test_long_jog_and_auto_pick_each_send_one_motion_command(self):
        cap = TRAIN_CAP+' score5=1 jog_speed_max_mm_s=470 jog_long=1 jog_auto_pick=1'
        self.fake.responses['row220 remote'] = cap
        self.fake.push(cap)
        wait_for(lambda: self.api.snapshot()['jog_auto_pick'] and self.api.snapshot()['can_jog'])
        self.api.jog('right', 75000, rear_mm=10).result()
        self.assertEqual(self.fake.commands.count('row220 jog right 75000 rearover 10'), 1)
        self.fake.push('ROWJOG REFUSED busy or feedback unavailable')
        wait_for(lambda: self.api.snapshot()['can_jog'])
        self.api.jog('left', 75000, 'ridge', rear_mm=10, speed_mm_s=280, auto_pick=True).result()
        self.assertEqual(self.fake.commands.count('row220 jog pick ridge left 75000 rearover 10 speed 280'), 1)
        self.assertNotIn(START, self.fake.commands)

    def test_torque_reports_four_readbacks_and_detects_partial_result(self):
        cap=(TRAIN_CAP+' score5=1 jog_right_max_mm=4000 jog_speed_max_mm_s=470 jog_torque_max_ma=5000'
             +' train_adaptive_mm=3000 train_adaptive_speed_max_mm_s=550')
        self.fake.responses["row220 remote"]=cap
        self.fake.push(cap)
        self.fake.push("BASEWHEELS ms=1 flags=01/01/01/01 rpm=1/-1/0/0")
        wait_for(lambda:self.api.snapshot()["can_set_torque"])
        self.assertEqual(self.api.snapshot()["train_adaptive_mm"],3000)
        for current in (999,5001,False,2000.5):
            with self.assertRaises(ValueError):
                self.api.set_torque_current(current)

        for requested, missing, outcome in ((5000, None, "done"), (2500, 3, "partial")):
            command=f"row220 torque {requested}"
            self.api.set_torque_current(requested).result()
            self.assertFalse(self.api.snapshot()["can_jog"])
            self.fake.push(f"ROWTORQUE READ ma={requested}")
            for wheel in range(1,5):
                if wheel != missing:
                    self.fake.push(f"ROWTORQUE id={wheel} mA={requested} result=VERIFIED")
            self.fake.push(f"ROWTORQUE DONE ma={requested} ok=1")
            wait_for(lambda:self.api.snapshot()["torque"]["state"]==outcome)
            self.assertEqual(self.fake.commands.count(command),1)
            self.assertTrue(self.api.snapshot()["can_jog"])

    def test_adaptive_tune_uses_verified_current_and_three_metre_legs(self):
        cap=(TRAIN_CAP+' score5=1 jog_right_max_mm=4000 jog_speed_max_mm_s=470 jog_torque_max_ma=3000'
             +' train_adaptive_mm=3000 train_adaptive_speed_max_mm_s=550')
        self.fake.responses["row220 remote"]=cap
        self.fake.push(cap)
        self.fake.push("BASEWHEELS ms=1 flags=01/01/01/01 rpm=0/0/0/0")
        wait_for(lambda:self.api.snapshot()["can_set_torque"])

        self.api.train(10, scored=True, adaptive=True).result()
        self.assertIn("row220 torque 3000",self.fake.commands)
        self.assertNotIn("row220 train begin 10 adaptive",self.fake.commands)
        self.fake.push("ROWTORQUE READ ma=3000")
        for wheel in (1,3,4):
            self.fake.push(f"ROWTORQUE id={wheel} mA=3000 result=ALREADY")
        self.fake.push("ROWTORQUE DONE ma=3000 ok=1")
        wait_for(lambda:"row220 can" in self.fake.commands and self.api._training["phase"]=="refresh_wheels")
        self.assertNotIn("row220 train begin 10 adaptive",self.fake.commands)
        self.api._line("BASEWHEELS ms=2 flags=01/01/01/01 rpm=2/0/0/0")
        self.assertNotIn("row220 train begin 10 adaptive",self.fake.commands)
        self.fake.push("BASEWHEELS ms=3 flags=01/01/01/01 rpm=1/0/-1/0")
        wait_for(lambda:"row220 train begin 10 adaptive" in self.fake.commands)
        # Recover a lost READY using only a new status query.
        wait_for(lambda:"row220 train status" in self.fake.commands)
        self.fake.push("ROWTRAIN active=1 next=RIGHT yaw0_cdeg=0 trim10=0/0")
        wait_for(lambda:"row220 train profile" in self.fake.commands)
        self.fake.push("ROWPROFILE right=0/0 left=0/0")
        wait_for(lambda:"row220 train profile 0 0 0 0" in self.fake.commands)
        wait_for(lambda:self.fake.commands.count("row220 train profile")>=2)
        self.fake.push("ROWPROFILE right=0/0 left=0/0")
        wait_for(lambda:"row220 train right 3000 speed 550" in self.fake.commands)
        self.api.stop().result()
        self.assertEqual(self.fake.commands.count("row220 train right 3000 speed 550"),1)
        self.assertEqual(self.fake.commands.count("row220 train begin 10 adaptive"),1)
        self.assertEqual(self.fake.commands.count("row220 train profile 0 0 0 0"),1)
        self.assertNotIn("row220 train left 3000 speed 550",self.fake.commands)

    def test_jog_is_never_retried_after_lost_reply(self):
        self.fake.push(JOG_CAP)
        wait_for(lambda:self.api.snapshot()["can_jog"])
        self.fake.lose_command="row220 jog right 200"
        self.api.jog("right",200)
        wait_for(lambda:self.fake.closed)
        self.assertFalse(self.api.snapshot()["can_jog"])
        self.assertEqual(self.fake.commands.count("row220 jog right 200"),1)

    def test_stalled_read_does_not_delay_start_or_stop(self):
        reading, release=threading.Event(),threading.Event()
        original=self.fake.read
        def stalled_read(count):
            reading.set()
            release.wait(2.)
            return original(count)
        self.fake.read=stalled_read
        try:
            self.assertTrue(reading.wait(1.))
            self.assertIn("已写入", self.api.start().result(.25))
            self.assertIn("已写入", self.api.stop().result(.25))
            self.assertEqual([c for c in self.fake.commands if c in (START,STOP)], [START,STOP])
        finally:
            release.set()
        wait_for(lambda:self.api.snapshot()["can_start"])

    def test_busy_write_rejects_motion_without_sending_it_later(self):
        writing, release=threading.Event(),threading.Event()
        original=self.fake.write
        def stalled_write(payload):
            if payload.strip()==b"row220 power":
                writing.set()
                release.wait(2.)
            return original(payload)
        self.fake.write=stalled_write
        self.api._line(JOG_CAP.replace("=200","=1000")+" jog_forward=1 power=1")
        self.api._line(X5)
        try:
            self.api.read_power()
            self.assertTrue(writing.wait(1.))
            for action in (self.api.start, lambda:self.api.jog("left"),self.api.calibrate_forward):
                with self.assertRaisesRegex(RuntimeError,"未发送"):
                    action()
            stop=self.api.stop()
            self.assertFalse(stop.done())
        finally:
            release.set()
        self.assertIn("已写入",stop.result())
        commands=self.fake.commands[self.fake.commands.index("row220 power"):]
        self.assertEqual(commands[:2],["row220 power",STOP])
        self.assertFalse(any(c==START or c.startswith("row220 jog ") for c in commands))

    def test_forward_metre_has_own_capability_direction_and_run_id(self):
        self.fake.push(JOG_CAP.replace("=200","=1000"))
        wait_for(lambda:self.api.snapshot()["can_jog"])
        with self.assertRaises(RuntimeError):
            self.api.calibrate_forward()
        self.fake.push(JOG_CAP.replace("=200","=1000")+" jog_forward=1")
        wait_for(lambda:self.api.snapshot()["can_calibrate_forward"])
        self.api.calibrate_forward()
        with self.assertRaises(RuntimeError):
            self.api.calibrate_forward()
        wait_for(lambda:"row220 jog forward 1000" in self.fake.commands)
        self.fake.push("ROWJOG RUN dir=FORWARD s=425 goal=1000 raw_mm=425 scale_milli=1000 "
                       "run=29 ms=12345 start_ms=10200 why=JOG rev=SHUTTLE75R31.11-RIDGES")
        wait_for(lambda:self.api.snapshot()["route"].get("direction")=="FORWARD")
        route=self.api.snapshot()["route"]
        self.assertEqual((route["jog_run_id"],route["board_ms"],route["raw_mm"],route["scale_milli"]),
                         (29,12345,425,1000))
        self.assertIsNone(route["run_id"])
        self.assertEqual(route["start_board_ms"],10200)
        self.assertNotIn("row220 jog right 1000",self.fake.commands)

    def test_lateral_scale_calibration_dispatches_rowscale(self):
        self.fake.push(JOG_CAP.replace("=200","=1000")+" jog_forward=1")
        wait_for(lambda:self.api.snapshot()["can_calibrate_forward"])
        with self.assertRaises(ValueError):
            self.api.calibrate_lateral("forward", 2200, 1700)
        with self.assertRaises(ValueError):
            self.api.calibrate_lateral("left", 2200, 100)  # ratio < 0.25
        receipt = self.api.calibrate_lateral("left", 2200, 1700)
        self.assertIn("横移比例标定", receipt.result())
        wait_for(lambda:"row220 scale left 2200 1700" in self.fake.commands)
        self.fake.push("ROWSCALE left_milli=773 right_milli=1000 forward_milli=1000")
        wait_for(lambda:(self.api.snapshot()["scale"] or {}).get("left_milli")==773)

    def test_ridge_short_jog_passes_rearover_and_stop_triggers_x5status_poll(self):
        self.fake.push(JOG_CAP.replace("=200","=1000")+" ridge_jog=1")
        self.fake.push(X5)
        wait_for(lambda:self.api.snapshot()["can_jog"])
        receipt = self.api.jog("left", 100, guide="ridge", rear_mm=10)
        receipt.result()
        wait_for(lambda:"row220 jog ridge left 100 rearover 10" in self.fake.commands)
        self.fake.push("ROWJOG RUN dir=LEFT s=50 goal=100 raw_mm=50 scale_milli=1000 run=77 ms=1050 start_ms=1000 why=MOVE rev=SHUTTLE75R31.33-RIDGES")
        wait_for(lambda:self.api.snapshot()["route"]["state"]=="RUN")
        before_cnt = self.fake.commands.count("x5status")
        self.fake.push("ROWJOG STOPPED dir=LEFT s=65 goal=100 raw_mm=65 scale_milli=1000 run=77 ms=1200 start_ms=1000 end_ms=1200 why=UART rev=SHUTTLE75R31.33-RIDGES")
        wait_for(lambda:self.fake.commands.count("x5status") > before_cnt)

    def test_stop_prioritizes_row220_status_until_stopped_ack(self):
        self.fake.push(JOG_CAP.replace("=200", "=1000") + " ridge_jog=1")
        self.fake.push(X5)
        wait_for(lambda: self.api.snapshot()["can_jog"])
        self.api.jog("right", 500, guide="ridge", rear_mm=10).result()
        wait_for(lambda: any(c.startswith("row220 jog ") for c in self.fake.commands))
        self.fake.push("ROWJOG RUN dir=RIGHT s=180 goal=500 raw_mm=180 scale_milli=1000 run=88 ms=1100 start_ms=1000 why=MOVE rev=SHUTTLE75R31.11-RIDGES")
        wait_for(lambda: (self.api.snapshot()["route"] or {}).get("state") == "RUN")

        stopping = "ROWJOG STOPPING dir=RIGHT s=260 goal=500 raw_mm=260 scale_milli=1000 run=88 ms=1250 start_ms=1000 why=UART rev=SHUTTLE75R31.11-RIDGES"
        self.fake.responses["row220 status"] = stopping
        self.api.stop().result()
        stop_idx = self.fake.commands.index(STOP)
        wait_for(lambda: self.fake.commands[stop_idx + 1:].count("row220 status") >= 3)
        polls_while_stopping = [c for c in self.fake.commands[stop_idx + 1:] if c != STOP]
        self.assertTrue(all(c == "row220 status" for c in polls_while_stopping), f"Unexpected polls: {polls_while_stopping}")

        stopped = "ROWJOG STOPPED dir=RIGHT s=280 goal=500 raw_mm=280 scale_milli=1000 run=88 ms=1450 start_ms=1000 end_ms=1450 why=UART rev=SHUTTLE75R31.11-RIDGES"
        self.fake.responses["row220 status"] = stopped
        self.fake.push(stopped)
        wait_for(lambda: self.api.snapshot()["can_jog"])


if __name__ == "__main__":
    unittest.main()
