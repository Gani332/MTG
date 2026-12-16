"""wheel_gyro: wheel displacement + gyro heading recovers a circle that wheel yaw alone gets wrong."""
import math
import unittest

import numpy as np

from pipeline.adapters import wheel_gyro as WG


def scenario(upside_down=False, bias=0.01):
    """5 s still, 60 s on a 1 m radius circle at 0.2 m/s, 5 s still. Wheel odometry integrates twice the true yaw
    rate (the fleet's /odom fault); the gyro measures the true rate plus a constant bias."""
    t_odom = np.arange(0, 70, 0.05); t_imu = np.arange(0, 70, 0.005)
    v = lambda t: np.where((t >= 5) & (t < 65), 0.2, 0.0)
    w_true = lambda t: v(t) / 1.0
    # wheel odometry as inputs.py integrates it (midpoint heading), with the doubled yaw
    x = y = th = 0.0; p = []
    for k, t in enumerate(t_odom):
        if k:
            dt = t - t_odom[k - 1]; wz = 2 * float(w_true(t)); vx = float(v(t))
            mid = th + 0.5 * wz * dt
            x += vx * math.cos(mid) * dt; y += vx * math.sin(mid) * dt; th += wz * dt
        p.append((x, y, math.atan2(math.sin(th), math.cos(th))))
    s = -1.0 if upside_down else 1.0
    gyro = np.zeros((len(t_imu), 3)); gyro[:, 2] = s * (w_true(t_imu) + bias)
    accel = np.zeros((len(t_imu), 3)); accel[:, 2] = s * 9.81
    # truth: same circle with the true yaw
    th_t = np.concatenate([[0], np.cumsum(w_true(t_odom[1:]) * np.diff(t_odom))])
    xt = np.concatenate([[0], np.cumsum(v(t_odom[1:]) * np.cos(th_t[:-1] + 0.5 * np.diff(th_t)) * np.diff(t_odom))])
    yt = np.concatenate([[0], np.cumsum(v(t_odom[1:]) * np.sin(th_t[:-1] + 0.5 * np.diff(th_t)) * np.diff(t_odom))])
    ns = lambda t: (t * 1e9).astype(np.int64)
    return ns(t_odom), np.array(p), ns(t_imu), gyro, accel, np.c_[xt, yt, th_t]


class WheelGyro(unittest.TestCase):
    def check(self, upside_down):
        t_o, p_o, t_i, g, a, truth = scenario(upside_down)
        rows, rep = WG.integrate(t_o, p_o, t_i, g, a)
        est = np.array([r[1:] for r in rows])
        self.assertAlmostEqual(rep["gyro_bias_rad_s"], 0.01, places=6)
        self.assertEqual(rep["gravity_sign"], -1.0 if upside_down else 1.0)
        # < 3 cm: the synthetic wheel steps switch speed at the step end and the gyro at the exact time, a 0.01 rad
        # heading offset that grows to ~2 cm around the circle (a test artefact, not the method)
        self.assertLess(float(np.abs(est[:, :2] - truth[:, :2]).max()), 0.03)
        wheel_err = float(np.abs(p_o[:, :2] - truth[:, :2]).max())
        self.assertGreater(wheel_err, 0.5)                                        # wheel yaw alone is far off

    def test_upright_board(self):
        self.check(False)

    def test_upside_down_board(self):
        self.check(True)

    def test_body_steps_invert_midpoint_integration(self):
        t_o, p_o, *_ = scenario()
        d, dth, dt = WG.body_steps(t_o, p_o)
        self.assertLess(float(np.abs(d[:, 1]).max()), 1e-9)                       # no sideways motion
        self.assertAlmostEqual(float(d[:, 0].sum()), 0.2 * 60, places=6)


if __name__ == "__main__":
    unittest.main()
