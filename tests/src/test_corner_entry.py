"""用矩形台面与围栏的射线交点测试六探头定位；虚拟时钟，无真实硬件。"""
import copy
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from fightcar import corner_entry as entry


class Course:
    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw
        self.now = 0.
        self.wheels = entry.STOP
        self.log = []
        self.crossings = []

    def apply(self, wheels):
        self.wheels = wheels
        return True

    def advance(self, dt):
        # 传给原摆正驱动接口的命令使用 align_test.json 的轮向。
        left, right = -self.wheels.left, -self.wheels.right
        a = math.radians(self.yaw)
        self.x += math.cos(a) * (left + right) * .065 * dt
        self.y += math.sin(a) * (left + right) * .065 * dt
        self.yaw += (left - right) * .10 * dt
        self.now += dt
        if abs(left) == 1023 and left == right:
            self.crossings.append((self.x, self.y, self.yaw))

    def read(self):
        a = math.radians(self.yaw)
        def origin(f, l):
            return self.x + f*math.cos(a) - l*math.sin(a), self.y + f*math.sin(a) + l*math.cos(a)

        def distance(f, l, angle, high=False):
            x, y = origin(f, l)
            dx, dy = math.cos(a + angle), math.sin(a + angle)
            hits = []
            for lo, hi in ((0, 380),) if high else ((0, 380), (70, 310)):
                for pos in (lo, hi):
                    for start, delta, other, other_delta in ((x, dx, y, dy), (y, dy, x, dx)):
                        if abs(delta) > 1e-9:
                            t = (pos-start)/delta
                            if t >= 0 and lo <= other + t*other_delta <= hi:
                                hits.append(t)
            d = min(hits, default=math.inf)
            return None if d < 10 else math.inf if d > 80 else d

        cm = dict(zip(entry.NAMES, (
            distance(12, 6, 0), distance(12, -6, 0), distance(12, 0, 0, True),
            distance(0, 10, math.pi/2), distance(0, -10, -math.pi/2), distance(-12, 0, math.pi))))
        gray = tuple(1800 if all(70 <= coord <= 310 for coord in origin(f, 0)) else 500 for f in (12, -12))
        return entry.Frame(cm, gray)


class CornerTests(unittest.TestCase):
    def setUp(self):
        self.align = entry.align.load(ROOT / "config/align_test.json")
        self.ascent = entry.climb.load(ROOT / "config/climb_after_align.json")
        self.cfg = entry.load(ROOT / "config/corner_entry.json", self.align, self.ascent)

    def course(self, world, **options):
        # 理想传感器的正对距离和是走廊宽 70 减去前后探头偏移 24。
        curve = entry.align.RearAlignmentCurve({"points": [[10,46], [25,46], [44,46]],
                                               "tolerance_cm": 1.5, "confirm_frames": 6})
        geometry_cfg = dict(self.cfg, calibration_overrides={})
        entry.run_course(geometry_cfg, self.align, self.ascent, curve, world.read, world.apply,
                         clock=lambda:world.now, sleep=world.advance, log=world.log.append, **options)

    def test_straight_tip_and_wall_to_climb(self):
        for pose, initial in (((190,42,90),entry.STRAIGHT), ((42,42,45),entry.TIP),
                              ((42,42,-90),entry.WALL), ((338,42,-90),entry.WALL)):
            with self.subTest(pose=pose):
                world = Course(*pose)
                self.assertEqual(entry.classify(world.read().cm,self.cfg), initial)
                self.course(world)
                self.assertTrue(world.crossings)
                self.assertEqual(world.wheels, entry.STOP)
                self.assertEqual(world.read().gray,(1800,1800))
                if initial != entry.STRAIGHT:
                    self.assertIn(initial, world.log)
                    self.assertTrue(any('已驶入直边走廊' in line for line in world.log))

    def test_outward_diagonal_and_missing_values_are_uncertain(self):
        world = Course(42,42,225)
        self.assertEqual(entry.classify(world.read().cm,self.cfg), entry.UNKNOWN)
        cm = Course(190,42,90).read().cm
        for key in ('low_left','low_right','high','left','right'):
            self.assertEqual(entry.classify(dict(cm, **{key:None}),self.cfg), entry.UNKNOWN)

    def test_outward_diagonal_and_near_end_relocate_before_alignment(self):
        for pose in ((42,42,225), (73,42,90), (78,42,90)):
            with self.subTest(pose=pose):
                world = Course(*pose)
                self.course(world, locate_only=True)
                self.assertTrue(any("已驶入直边走廊" in line for line in world.log))
                self.assertGreater(world.x, 85)
                self.assertFalse(world.crossings)
                self.assertEqual(world.wheels, entry.STOP)

    def test_locate_only_completes_with_gray_above_previous_below_limits(self):
        world = Course(42,42,45)
        original_read = world.read
        def read():
            frame = original_read()
            frame.gray = (1800,1800)
            return frame
        world.read = read
        self.course(world,locate_only=True)
        self.assertTrue(any("车尾摆正并停稳" in line for line in world.log))
        self.assertFalse(world.crossings)
        self.assertEqual(world.wheels,entry.STOP)

    def test_failed_rear_reference_never_starts_runup(self):
        world = Course(190,42,90)
        original_read = world.read
        def read():
            frame = original_read()
            frame.cm["rear"] = None
            return frame
        world.read = read
        self.align["timeout_s"] = 3.
        with self.assertRaises(TimeoutError):
            self.course(world)
        self.assertFalse(world.crossings)
        self.assertEqual(world.wheels, entry.STOP)

    def test_unknown_until_timeout_stops_without_charging(self):
        world = Course(42,42,45)
        self.cfg["timeout_s"] = 2
        world.read = lambda: entry.Frame(dict.fromkeys(entry.NAMES), (500,500))
        with self.assertRaisesRegex(TimeoutError, "定位超时"):
            self.course(world)
        self.assertFalse(world.crossings)
        self.assertEqual(world.wheels, entry.STOP)

    def test_search_runs_continuously_until_candidate_then_waits_for_complete_stop(self):
        world = Course(190,42,90)
        candidate = world.read().cm
        sent = []
        stop_at = None
        sample_times = []
        def read():
            sample_times.append(world.now)
            cm = dict(candidate)
            if world.now < .4:
                cm["low_right"] = None
            return entry.Frame(cm,(500,500))
        def apply(wheels):
            nonlocal stop_at
            sent.append((world.now,wheels))
            if wheels != entry.STOP:
                return True
            if stop_at is None:
                stop_at = world.now
            return world.now >= stop_at + .16
        nav = entry.Navigator(self.cfg,self.ascent,read,apply,
                              clock=lambda:world.now,sleep=world.advance)
        nav.deadline = 3
        frame = nav.scan(1, lambda cm: entry.classify(cm,self.cfg) == entry.STRAIGHT)
        self.assertEqual(entry.classify(frame,self.cfg),entry.STRAIGHT)
        self.assertGreaterEqual(stop_at,.4)
        before_stop = [wheels for now,wheels in sent if now < stop_at]
        speed = self.cfg["turn_speed"]
        self.assertGreater(len(before_stop),10)
        self.assertEqual(set(before_stop),{entry.WheelCommand(speed,-speed)})
        self.assertTrue(all(wheels == entry.STOP for now,wheels in sent if now >= stop_at))
        after_stop = [now for now in sample_times if now > stop_at]
        self.assertGreaterEqual(min(after_stop),stop_at+.16+.12)

    def test_search_timeout_always_finishes_with_stop(self):
        world = Course(42,42,45)
        sent = []
        nav = entry.Navigator(self.cfg,self.ascent,
                              lambda: entry.Frame(dict.fromkeys(entry.NAMES),(500,500)),
                              lambda wheels: sent.append(wheels) or True,
                              clock=lambda:world.now,sleep=world.advance)
        nav.deadline = .25
        with self.assertRaises(TimeoutError):
            nav.scan(1,lambda cm: entry.classify(cm,self.cfg)!=entry.UNKNOWN)
        self.assertEqual(sent[-1],entry.STOP)
        self.assertTrue(all(wheels!=entry.STOP for wheels in sent[:-1]))

    def test_status_is_throttled_and_does_not_keep_old_valid_distances(self):
        now = [0.]
        frame = entry.Frame(dict(low_left=20.,low_right=22.,high=math.inf,
                                 left=math.inf,right=math.inf,rear=30.), (500,500))
        lines, reads = [], []
        def read():
            reads.append(now[0])
            return frame
        cfg = dict(self.cfg,equal_cm=1.5,pair_bias_cm=.25)
        nav = entry.Navigator(cfg,self.ascent,read,lambda wheels:True,
                              clock=lambda:now[0],log=lines.append)
        nav.deadline = 5.
        nav.phase = "搜索直边/角落·连续旋转"
        for i in range(75):
            now[0] = i * .02
            if now[0] >= .5:
                frame.cm['low_right'] = None
                frame.range_status['low_right'] = '标定范围外'
            nav.sample()
        self.assertEqual(len(reads),75)  # 日志不另开采集，也不减少原有采样。
        self.assertEqual(len(lines),3)
        self.assertIn('左前(ADC1)=20.00cm 右前(ADC2)=22.00cm',lines[0])
        self.assertIn('+1.75cm / 容差±1.5cm [未齐平]',lines[0])
        self.assertIn('搜索直边/角落',lines[0])
        self.assertIn('右前(ADC2)=未知',lines[1])
        self.assertIn('差(右-左-偏置)=不可比较',lines[1])
        self.assertIn('标定范围外',lines[1])
        self.assertNotIn('22.00cm',lines[1])

    def test_scan_logs_candidate_lost_after_stop_without_extra_motion(self):
        world = Course(190,42,90)
        candidate = world.read().cm
        stopped = [False]
        lines, sent = [], []
        def read():
            cm = dict(candidate)
            if stopped[0]:
                cm['low_right'] = None
            return entry.Frame(cm,(500,500))
        def apply(wheels):
            sent.append(wheels)
            if wheels == entry.STOP:
                stopped[0] = True
            return True
        nav = entry.Navigator(self.cfg,self.ascent,read,apply,clock=lambda:world.now,
                              sleep=world.advance,log=lines.append)
        nav.deadline = 3.
        nav.searching = True
        result = nav.scan(1,lambda cm:entry.classify(cm,self.cfg)==entry.STRAIGHT)
        self.assertIsNone(result['low_right'])
        self.assertTrue(any('当帧命中停止条件' in line for line in lines))
        self.assertIn('停稳五帧结果：不再满足停止条件',lines[-1])
        self.assertIn('候选=待确认',lines[-1])
        self.assertEqual(sent,[entry.WheelCommand(self.cfg['turn_speed'],-self.cfg['turn_speed']),entry.STOP])

    def test_straight_recheck_reports_why_high_sensor_failed(self):
        cm = Course(190,42,90).read().cm
        lines = []
        nav = entry.Navigator(self.cfg,self.ascent,None,None,log=lines.append)
        nav.turn = lambda direction:dict(cm,high=25.)
        self.assertFalse(nav.verify_straight(cm))
        self.assertIn('复核失败：前高未判为远值（25.00cm）',lines[-1])
        self.assertIn('左前(ADC1)',lines[-1])

    def test_still_unknown_reports_missing_frames_separately_from_jitter(self):
        world = Course(190,42,90)
        for values, expected in (([None]*5,'有限0/5、稳定0/5、远0/5、无效5/5'),
                                 ([15.,20.,25.,30.,35.],'有限5/5、稳定1/5、远0/5、无效0/5')):
            readings=iter(values)
            def read():
                frame=world.read()
                frame.cm['low_right']=next(readings)
                frame.raw=(100,200,300,400,500,600)
                return frame
            nav=entry.Navigator(self.cfg,self.ascent,read,world.apply,
                                clock=lambda:world.now,sleep=world.advance,log=lambda line:None)
            nav.deadline=world.now+2
            self.assertIsNone(nav.still()['low_right'])
            self.assertIn('ADC2未知：'+expected,nav.still_notes)
            self.assertIn('ADC2=200/200/200/200/200',nav.still_adc)

    def test_wall_search_reports_its_actual_sensor_gate(self):
        origin=dict(low_left=20.,low_right=20.,high=20.,left=15.,right=math.inf,rear=math.inf)
        lines=[]
        nav=entry.Navigator(self.cfg,self.ascent,None,None,log=lines.append)
        nav.turn=lambda direction,fraction:dict(origin)
        with self.assertRaisesRegex(ValueError,'未能从侧距最低点确认沿墙方向'):
            nav.along_wall_heading(origin,entry.WALL)
        self.assertIn('此阶段不以双前齐平结束',lines[0])
        self.assertIn('进入角落的判定依据',lines[1])
        self.assertIn('前高(ADC5)=20.00cm',lines[1])
        self.assertIn('后(ADC6)=远',lines[1])
        self.assertIn('寻向条件未满足：前高未判为远值',lines[-1])
        self.assertIn('左侧(ADC3)=15.00cm',lines[-1])

    def test_measurement_requires_evidence_for_far_and_supports_individual_calibration(self):
        class Board:
            adc = [300]*10
            def ADC_Get_All_Channel(self):
                return self.adc
        up = Board()
        up.adc[5] = 160
        up.adc[1] = 400
        cfg = copy.deepcopy(self.cfg)
        cfg["far_adc_bands"] = {}
        self.assertIsNone(entry.range_reader(up,cfg,self.align,self.ascent)().cm["high"])
        cfg["far_adc_bands"] = {"high":[155,165]}
        cfg["calibration_overrides"] = {"low_left":{"points":[[200,60],[400,30],[800,10]]}}
        sample = entry.range_reader(up,cfg,self.align,self.ascent)()
        self.assertEqual(sample.cm["high"], math.inf)
        self.assertEqual(sample.cm["low_left"], 30)
        self.assertIsNotNone(sample.cm["low_right"])

    def test_calibrated_sides_use_sensor_distance_and_do_not_extrapolate(self):
        class Board:
            adc = [0]*10
            def ADC_Get_All_Channel(self):
                return self.adc
        up = Board()
        for key, channel in (("left", 3), ("right", 4)):
            for adc, cm in self.cfg["calibration_overrides"][key]["points"]:
                up.adc[channel] = int(adc)
                frame = entry.range_reader(up, self.cfg, self.align, self.ascent)()
                self.assertAlmostEqual(frame.cm[key], cm)
        up.adc[3], up.adc[4] = 251, 773
        frame = entry.range_reader(up, self.cfg, self.align, self.ascent)()
        self.assertIsNone(frame.cm["left"])
        self.assertIsNone(frame.cm["right"])
        self.assertFalse(entry.far(frame.cm["left"], self.cfg))

    def test_front_reference_matches_equal_range_without_inventing_absolute_distance(self):
        class Board:
            adc = [0, 749, 329, 443, 1195, 307, 628, 500, 500, 0]
            def ADC_Get_All_Channel(self):
                return self.adc
        cfg = copy.deepcopy(self.cfg)
        for name in ("low_left", "low_right", "high"):
            cfg["calibration_overrides"][name]["distance_offset_cm"] = None
        frame = entry.range_reader(Board(), cfg, self.align, self.ascent)()
        self.assertEqual(entry.reference_pair(frame), 0)
        self.assertEqual(frame.reference_cm, dict(low_left=11, low_right=11, high=11))
        self.assertIsNone(frame.cm["low_left"])
        self.assertEqual(frame.range_status["low_left"], "缺前距基准")
        with self.assertRaisesRegex(ValueError, "distance_offset_cm"):
            entry.require_distance_origins(cfg, self.align)
        commands = []
        with self.assertRaisesRegex(ValueError, "distance_offset_cm"):
            entry.run_course(cfg, self.align, self.ascent, None, lambda: frame, commands.append)
        self.assertEqual(commands, [])
        for key in ("low_left", "low_right", "high"):
            cfg["calibration_overrides"][key]["distance_offset_cm"] = 41
        frame = entry.range_reader(Board(), cfg, self.align, self.ascent)()
        self.assertEqual([frame.cm[k] for k in ("low_left", "low_right", "high")], [30,30,30])
        entry.require_distance_origins(cfg, self.align)

    def test_high_sensor_ambiguous_far_rows_remain_unusable(self):
        class Board:
            adc = [0, 749, 329, 443, 1195, 292, 628, 500, 500, 0]
            def ADC_Get_All_Channel(self):
                return self.adc
        frame = entry.range_reader(Board(), self.cfg, self.align, self.ascent)()
        self.assertIsNone(frame.cm["high"])
        self.assertEqual(frame.range_status["high"], "标定范围外")

    def test_stopped_consensus_accepts_one_spike_but_rejects_mixed_evidence(self):
        world = Course(190,42,90)
        for values, expected in (([math.inf,math.inf,20,math.inf,math.inf],math.inf),
                                 ([math.inf,math.inf,20,20,math.inf],None)):
            iterator = iter(values)
            def read():
                frame = world.read()
                frame.cm["high"] = next(iterator)
                return frame
            nav = entry.Navigator(self.cfg,self.ascent,read,world.apply,
                                  clock=lambda: world.now,sleep=world.advance)
            nav.deadline = world.now + 2
            self.assertEqual(nav.still()["high"],expected)

    def test_old_alignment_curve_uses_its_original_conversion(self):
        raw = (749,329,859,443,1195,628)
        frame = entry.Frame(dict(high=999,rear=888), (500,500), raw)
        class Curve:
            def read(self, front, rear, level):
                return front, rear, level
        expected_front = entry.align.converter(self.align["front_calibration"], "old_front")(859)
        expected_rear = entry.align.converter(self.align["rear_calibration"], "old_rear")(628)
        self.assertEqual(entry.alignment_reading(frame, self.align, Curve()),
                         (expected_front, expected_rear, None))


if __name__ == "__main__":
    unittest.main()
