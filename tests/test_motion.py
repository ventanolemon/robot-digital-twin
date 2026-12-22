"""Sensor fusion and identification without surface labels or physical poses."""
import math
import unittest

from twin.motion import MotionEstimate, PRIOR
from twin.braking import stopping_path
from tools.grip_replay import replay


class TestMotion(unittest.TestCase):
    def test_coasting_chassis_with_locked_wheels(self):
        m = MotionEstimate(.0005)
        for k in range(201):
            t = k*.01
            accelerating = .3 < t <= .7
            braking = .9 < t <= 1.3
            accel = 1.5 if accelerating else -1.5 if braking else 0
            distance = .75 * min(.4, max(0.,t-.3))**2 + .6*max(0., t-.7)
            count = round(min(distance,.24) / m.scale)
            m.sample(t,(1000*accel/9.81,0,1000),(0,0,0),[count]*4)
            if k == 100:
                self.assertEqual(m.wheel_speed,0)
                self.assertGreater(m.velocity,.39)
                self.assertGreater(m.slip,.35)
                self.assertGreater(m.confidence,.6)
        self.assertAlmostEqual(m.velocity,0,places=2)

    def test_wheel_spin_and_evidence_decay(self):
        m = MotionEstimate(.0005)
        for k in range(70):
            m.sample(k*.01, (140,0,1000), (0,0,0), [k*20]*4)
        self.assertLess(m.mu,PRIOR)
        self.assertGreater(m.confidence,.5)
        self.assertAlmostEqual(m.velocity,.95,delta=.025)
        self.assertGreater(stopping_path(.6,m.mu,.044),stopping_path(.6,.4,.044))
        m.sample(2.,(0,0,1000),(0,0,0),[100]*4)
        self.assertFalse(m.valid)
        self.assertEqual(m.confidence,0.)
        self.assertEqual(m.mu,PRIOR)
        m.sample(2.01,(math.nan,0,1000),(0,0,0),[100]*4)
        self.assertFalse(m.valid)

    def test_one_spinning_front_wheel_and_low_demand(self):
        m = MotionEstimate(.0005)
        for k in range(41):
            m.sample(k*.01,(0.,0.,1000.),(0.,0.,0.),[k*20,0,0,0])
        self.assertGreater(m.wheel_slip[0],.90)
        self.assertLess(max(m.wheel_slip[1:]),.02)
        self.assertLess(m.mu,PRIOR)
        self.assertAlmostEqual(m.velocity,0.)

    def test_grade_and_imu_lever_do_not_imply_acceleration(self):
        m = MotionEstimate(.0005)
        m.up = (-.15,0.,math.sqrt(1-.15**2))
        for k in range(100):
            m.sample(k*.01,(-150,0,988.686),(0,0,0),[0]*4)
        self.assertAlmostEqual(m.grade,.15,places=3)
        self.assertAlmostEqual(m.velocity,0.,places=3)
        self.assertEqual(m.confidence,0)
        m = MotionEstimate(.0005,imu=(0.,0.,.1))
        for i in range(21):
            w = i*.02
            m.sample(i*.01, (200/9.81 if i else 0, 0, 1000),
                     (0, math.degrees(w),0),[0]*4)
        self.assertLess(abs(m.velocity), .02)

    def test_stationary_csv_replay_and_calibration(self):
        rows = [dict(t=i*.01, ax=0,ay=0,az=1000, gx=.4,gy=-.5,gz=.9,
                     enc_lf=0,enc_rf=0,enc_lr=0,enc_rr=0) for i in range(140)]
        result = list(replay(rows,.0005,(0,0,0),(1,2,3),1.,.044))
        self.assertEqual(result[-1][-1],150)
        self.assertEqual(result[-1][5],0.)
        rows[20]['enc_lf'] = 10
        with self.assertRaises(ValueError):
            list(replay(rows,.0005,(0,0,0),(1,2,3),1.,.044))

    def test_speed_error_after_a_turn_is_corrected_while_rolling(self):
        # A wrong inertial speed used to stay outside the gate for good.
        m = MotionEstimate(.0005)
        for k in range(120):
            m.sample(k*.01, (0,0,1000), (0,0,0), [k*10]*4)
            if k == 20:
                m.velocity = .95
        self.assertAlmostEqual(m.wheel_speed,.5,places=2)
        self.assertAlmostEqual(m.velocity,.5,delta=.03)

    def test_sideways_slide_in_a_turn_is_not_forward_speed(self):
        # At a constant rate the centre slides at -pivot * w. The accelerometer
        # at the origin then measures the centripetal part of this motion.
        m = MotionEstimate(.0005, imu=(0.,0.,0.), pivot=.065)
        w = 2.
        for k in range(200):
            m.sample(k*.01, (1000*.065*w*w/9.81,0,1000), (0,0,math.degrees(w)),
                     [-k*4,k*4,-k*4,k*4])
        self.assertLess(abs(m.velocity),.02)

    def test_heading_on_a_slope(self):
        m = MotionEstimate(.0005)
        tilt = math.radians(9)
        m.up = (0.,math.sin(tilt),math.cos(tilt))
        # Vertical rotation of 1 rad/s in the axes of a rover rolled by 9 degrees.
        for k in range(101):
            m.sample(k*.01, (0,1000*math.sin(tilt),1000*math.cos(tilt)),
                     (0,math.degrees(math.sin(tilt)),math.degrees(math.cos(tilt))), [0]*4)
        self.assertAlmostEqual(m.yaw,.99,delta=.012)
