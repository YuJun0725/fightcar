"""Pure-state and protocol checks; no cameras, motor library or network access."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src'))
from fightcar.behaviors.approach_car import CarApproach, CarFrame, STOP
from fightcar.car_approach_test import load_config, parse_frame, run_trial


class ApproachTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config(ROOT/'config/car_approach_test.json')
        self.cfg['search']['mode'] = 'continuous'
        self.control = CarApproach(self.cfg)

    def frame(self, number, now, x=.5, bottom=.5, boxes=None):
        return CarFrame((number, number), now, tuple(boxes) if boxes is not None else ((x-.1, bottom-.2, x+.1, bottom, .9),))

    def lock(self, x=.5):
        self.assertEqual(self.control.tick(self.frame(1, 0, x), 0), STOP)
        return self.control.tick(self.frame(2, .1, x), .1)

    def test_wait_for_vision_and_confirm_distinct_frames(self):
        self.assertEqual(self.control.tick(None, 0), STOP)
        frame = self.frame(1, .1)
        self.assertEqual(self.control.tick(frame, .1), STOP)
        self.assertEqual(self.control.tick(frame, .2), STOP)
        self.assertEqual(self.control.hits, 1)
        wheels = self.control.tick(self.frame(2, .3), .3)
        motion = self.cfg['motion']
        self.assertEqual(wheels.left, motion['forward_sign'] * motion['forward_speed'])
        self.assertEqual(wheels.right, wheels.left)

    def test_forward_speed_override_is_temporary(self):
        path = ROOT/'config/car_approach_test.json'
        original = load_config(path)
        for speed in (350, 450, 512):
            cfg = load_config(path, speed=speed)
            self.assertEqual(cfg['motion'], dict(original['motion'], forward_speed=speed))
            self.assertEqual(cfg['search'], original['search'])
            cfg['search']['mode'] = 'continuous'
            self.control = CarApproach(cfg)
            wheels = self.lock()
            self.assertEqual((wheels.left, wheels.right), (-speed, -speed))
        self.assertEqual(load_config(path), original)
        for invalid in (349, 513, 450.5):
            with self.assertRaisesRegex(ValueError, '--speed'):
                load_config(path, speed=invalid)

    def test_steer_gain_only_changes_moving_correction(self):
        path = ROOT/'config/car_approach_test.json'
        def command(x, gain=None, bottom=.4):
            cfg = load_config(path, speed=450, steer_gain=gain)
            cfg['search']['mode'] = 'continuous'
            control = CarApproach(cfg)
            control.tick(self.frame(1, 0, x, bottom), 0)
            return control.tick(self.frame(2, .1, x, bottom), .1)
        for x in (.35, .65):
            for gain, difference in ((None, 132), (450, 100), (900, 198)):
                wheels = command(x, gain)
                self.assertEqual(abs(wheels.left-wheels.right), difference)
        for x, bottom in ((.5, .4), (.1, .4), (.9, .4), (.65, .8)):
            self.assertEqual(command(x, 4000, bottom), command(x, 1, bottom))
        for invalid in (0, 4001, float('nan')):
            with self.assertRaisesRegex(ValueError, '--steer-gain'):
                load_config(path, steer_gain=invalid)

    def test_no_target_search_only_with_fresh_vision(self):
        wheels = self.control.tick(self.frame(1, 0, boxes=[]), 0)
        self.assertLess(wheels.left, 0)
        self.assertGreater(wheels.right, 0)
        self.assertEqual(self.control.tick(self.frame(1, 0, boxes=[]), 1), STOP)

    def test_small_error_moves_and_steers(self):
        wheels = self.lock(.6)
        self.assertLess(wheels.left, wheels.right)
        for speed in (wheels.left, wheels.right):
            self.assertGreater(speed * self.cfg['motion']['forward_sign'], 0)

    def test_large_error_turns_without_forward(self):
        wheels = self.lock(.8)
        self.assertEqual(wheels.left, -wheels.right)
        self.assertLess(wheels.left, 0)

    def test_correction_matches_board_turns_on_both_sides(self):
        # 与实车已校正的方块对准方向一致。目标从右侧进入中心时保持同向纠偏。
        for x, direction in ((.775, -1), (.225, 1)):
            self.control = CarApproach(self.cfg)
            spin = self.lock(x)
            self.assertEqual((spin.left, spin.right), (350 * direction, -350 * direction))
            bend = self.control.tick(self.frame(3, .2, .5 - .15 * direction), .2)
            self.assertEqual(self.control.phase, 'APPROACH')
            self.assertGreater((bend.left - bend.right) * direction, 0)
            self.assertLess(max(bend.left, bend.right), 0)

    def test_deadband_no_oscillation(self):
        wheels = self.lock(.51)
        self.assertEqual(wheels.left, wheels.right)

    def test_association_does_not_jump_to_high_score_elsewhere(self):
        self.lock(.4)
        wheels = self.control.tick(self.frame(3, .2, boxes=[(.31,.3,.51,.5,.7),(.7,.3,.9,.5,.99)]), .2)
        self.assertAlmostEqual(self.control.center(self.control.reference)[0], .41)
        self.assertLess(wheels.right, wheels.left)

    def test_unmatched_target_stops_then_research(self):
        self.lock(.4)
        self.assertEqual(self.control.tick(self.frame(3, .2, x=.85), .2), STOP)
        self.assertEqual(self.control.phase, 'LOST_HOLD')
        self.control.tick(self.frame(4, .4, boxes=[]), .4)
        self.control.tick(self.frame(5, .71, boxes=[]), .71)
        self.assertIsNone(self.control.reference)
        self.assertEqual(self.control.phase, 'RESEARCH')
        self.assertNotEqual(self.control.tick(self.frame(6, .8, boxes=[]), .8), STOP)

    def test_reacquire_during_hold(self):
        self.lock()
        self.control.tick(self.frame(3,.2,boxes=[]),.2)
        self.assertNotEqual(self.control.tick(self.frame(4,.3),.3), STOP)

    def test_arrival_first_near_frame_stops_and_latches(self):
        self.lock()
        self.control.tick(self.frame(3,.2,bottom=.65),.2)
        self.assertEqual(self.control.tick(self.frame(4,.3,bottom=.76),.3),STOP)
        self.assertEqual(self.control.phase,'ARRIVAL_CONFIRM')
        self.control.tick(self.frame(5,.4,bottom=.78),.4)
        self.assertEqual(self.control.phase,'ARRIVED')
        self.assertEqual(self.control.tick(self.frame(6,.5,boxes=[]),.5),STOP)

    def test_near_start_does_not_spin(self):
        self.cfg['search']['mode']='step'
        self.assertEqual(self.control.tick(self.frame(1,0,bottom=.8),0),STOP)

    def test_clipped_car_on_right_needs_alignment_before_arrival(self):
        box = ((.844, .30, 1., .754, .86),)
        self.assertEqual(self.control.tick(self.frame(1, 0, boxes=box), 0), STOP)
        for i in (2, 3):
            t = i * .1
            spin = self.control.tick(self.frame(i, t, boxes=box), t)
            self.assertEqual(self.control.phase, 'NEAR_ALIGN')
            self.assertLess(spin.left, 0)
            self.assertEqual(spin.left, -spin.right)
        for i, x in enumerate((.78, .63), 4):
            t = i * .1
            spin = self.control.tick(self.frame(i, t, x, .74), t)
            self.assertEqual(self.control.phase, 'NEAR_ALIGN')
            self.assertEqual(spin.left, -spin.right)
        for i, phase in [(6, 'ARRIVAL_CONFIRM'), (7, 'ARRIVED')]:
            t = i * .1
            self.assertEqual(self.control.tick(self.frame(i, t, .55, .76), t), STOP)
            self.assertEqual(self.control.phase, phase)

    def test_near_left_resets_arrival_and_duplicate_frames_do_not_confirm(self):
        self.control.tick(self.frame(1, 0, bottom=.65), 0)
        self.control.tick(self.frame(2, .1, bottom=.70), .1)
        for i, x in [(3, .5), (4, .39), (5, .5), (6, .5)]:
            t = i * .1
            frame = self.frame(i, t, x, .76)
            wheels = self.control.tick(frame, t)
            self.control.tick(frame, t+.01)
            if i == 4:
                self.assertEqual(self.control.phase, 'NEAR_ALIGN')
                self.assertGreater(wheels.left, 0)
                self.assertEqual(wheels.left, -wheels.right)
            else:
                self.assertEqual(self.control.phase, 'ARRIVED' if i == 6 else 'ARRIVAL_CONFIRM')

    def test_near_alignment_does_not_survive_lost_target(self):
        self.control.tick(self.frame(1, 0, .65, .65), 0)
        self.control.tick(self.frame(2, .1, .65, .70), .1)
        self.control.tick(self.frame(3, .2, .65, .76), .2)
        self.assertEqual(self.control.phase, 'NEAR_ALIGN')
        self.assertEqual(self.control.tick(None, .3), STOP)
        self.control.tick(self.frame(4, .4, .65, .45), .4)
        wheels = self.control.tick(self.frame(5, .5, .65, .45), .5)
        self.assertEqual(self.control.phase, 'APPROACH')
        self.assertLess(max(wheels.left, wheels.right), 0)

    def test_step_waits_for_send_and_settled_capture(self):
        self.cfg['search']['mode']='step'
        self.control.tick(self.frame(1,0,boxes=[]),0,False)
        self.control.tick(self.frame(2,.3,boxes=[]),.3,False)
        self.assertIsNone(self.control.search_at)
        self.control.tick(self.frame(3,.4,boxes=[]),.4,True)
        self.control.tick(self.frame(4,.61,boxes=[]),.61,True)
        self.assertEqual(self.control.phase,'SEARCH_OBSERVE')
        self.control.tick(self.frame(5,.63),.63,True)
        self.control.tick(self.frame(6,.7),.7,True)
        self.assertIsNone(self.control.reference)
        self.control.tick(self.frame(7,.8),.8,True)
        self.assertEqual(self.control.phase,'CONFIRM')

    def test_step_brakes_on_sighting_then_waits_for_delayed_frame(self):
        self.cfg['search']['mode'] = 'step'
        self.assertNotEqual(self.control.tick(self.frame(1, 0, boxes=[]), 0), STOP)
        sighting = self.frame(2, .1, x=.775)
        self.assertEqual(self.control.tick(sighting, .2, False), STOP)
        self.assertEqual(self.control.phase, 'SEARCH_BRAKE')
        self.control.tick(sighting, .4, True)
        old = self.frame(3, .54, x=.775)
        for now in (.82, .91):
            self.assertEqual(self.control.tick(old, now), STOP)
            self.assertIsNone(self.control.reference)
        self.assertEqual(self.control.tick(self.frame(4, .65, x=.775), .94), STOP)
        self.assertEqual(self.control.phase, 'CONFIRM')
        wheels = self.control.tick(self.frame(5, .81, x=.775), 1.1)
        self.assertEqual(self.control.phase, 'ALIGN')
        self.assertEqual((wheels.left, wheels.right), (-350, 350))

    def test_step_after_stale_frame_requires_fresh_empty_view_before_spin(self):
        self.cfg['search']['mode'] = 'step'
        self.assertEqual(self.control.tick(self.frame(1, 0), .6), STOP)
        self.assertEqual(self.control.tick(self.frame(2, .62, boxes=[]), .8), STOP)
        self.assertEqual(self.control.tick(self.frame(3, .94, boxes=[]), 1.31), STOP)
        self.assertNotEqual(self.control.tick(self.frame(4, 1.1, boxes=[]), 1.4), STOP)

    def record(self):
        return {'ok':True,'age_s':.1,'timestamp_s':5000.,'sequence':1,'image_size':[1000,500],
                'targets':[{'class_id':0,'confidence':.9,'bbox_xyxy':[400,100,600,300]}]}

    def test_protocol_normalization_and_different_host_clock(self):
        frame=parse_frame(self.record(),self.cfg,10.)
        self.assertAlmostEqual(frame.timestamp,9.9)
        self.assertEqual(frame.boxes[0],(.4,.2,.6,.6,.9))

    def test_protocol_stale_and_unavailable(self):
        record=self.record();record['ok']=False
        self.assertIsNone(parse_frame(record,self.cfg,10))
        record=self.record();record['age_s']=2
        with self.assertRaises(ValueError):parse_frame(record,self.cfg,10)

    def test_protocol_invalid_box(self):
        for box in [[-1,0,500,400],[0,0,float('nan'),400]]:
            record=self.record();record['targets'][0]['bbox_xyxy']=box
            with self.assertRaises(ValueError):parse_frame(record,self.cfg,10)

    def test_read_failure_still_drains_stop(self):
        sent=[]
        def fail():
            raise OSError('simulated input failure')
        with self.assertRaises(OSError):
            run_trial(self.cfg,fail,lambda w: sent.append(w) or True)
        self.assertEqual(sent[-1],STOP)

    def test_frame_gap_requires_reconfirmation(self):
        self.lock()
        self.assertEqual(self.control.tick(self.frame(3,1),1),STOP)
        self.assertEqual(self.control.phase,'CONFIRM')

    def test_wheel_commands_stay_within_driver_limit(self):
        self.cfg['motion'].update(forward_speed=512,near_speed=512,turn_speed=512,steer_gain=4000)
        wheels=self.lock(.74)
        self.assertLessEqual(max(abs(wheels.left),abs(wheels.right)),1023)

    def test_nonzero_wheels_reach_starting_threshold(self):
        for sign in (-1,1):
            self.cfg['motion']['forward_sign']=sign
            for bottom in (.3,.6,.74):
                for i in range(101):
                    x=.1+i*.008
                    self.control=CarApproach(self.cfg)
                    self.control.tick(self.frame(1,0,x,bottom),0)
                    wheels=self.control.tick(self.frame(2,.1,x,bottom),.1)
                    self.assertTrue(all(350<=abs(v)<=1023 for v in (wheels.left,wheels.right)),(x,bottom,wheels))

    def test_search_and_near_speeds_are_at_least_350(self):
        self.assertNotIn('edge',self.cfg)
        self.assertGreaterEqual(self.cfg['search']['speed'],350)
        self.lock()
        wheels=self.control.tick(self.frame(3,.2,bottom=.65),.2)
        self.assertGreaterEqual(min(abs(wheels.left),abs(wheels.right)),350)


if __name__ == '__main__':
    unittest.main()
