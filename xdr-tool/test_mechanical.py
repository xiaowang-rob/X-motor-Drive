import unittest
from unittest.mock import Mock, patch

import numpy as np

from app.mechanical import Capture, CHANNELS, estimate
from app.services.device_service import DeviceService
from protocol import Pidx, CmdId, FbId


def samples(dt=.001, sign=1, j=.0001, b=.0002):
    t = np.arange(0, 2, dt)
    v = sign * (40 + 20*np.sin(2*np.pi*t))
    a = sign * 40*np.pi*np.cos(2*np.pi*t)
    iq = (j*a + b*v + sign*.003 + .002)/.1
    return np.column_stack((v, iq, np.zeros_like(t)))


def sweep_samples(dt=.0005):
    time = np.arange(0, 4.25, dt)
    v = np.interp(time, [0, .25, .5, 1, 1.5, 2, 2.5, 3, 3.5, 3.75, 4.25],
                  [0, 20, 20, 60, 20, 60, 20, 60, 20, 0, 0])
    iq = (.0001*np.gradient(v, dt) + .0002*v + .002)/.1
    return np.column_stack((v, iq, np.zeros_like(v)))


class MechanicalTests(unittest.TestCase):
    def test_sweep_checks(self):
        from app.mechanical import estimate_sweep, low_speed_report
        for dt in (.001, .0005):
            data = sweep_samples(dt)
            fit = estimate_sweep(data, dt, .1)
            self.assertAlmostEqual(fit.j, .0001, delta=1e-7)
            self.assertAlmostEqual(fit.b, .0002, delta=1e-7)
            with self.assertRaises(ValueError):
                estimate_sweep(data[:1000], dt, .1)
            with self.assertRaises(ValueError):
                estimate_sweep(data + [0, 0, .2], dt, .1)
            data[round(1.5/dt):round(2.5/dt), 1] += .12
            with self.assertRaises(ValueError):
                estimate_sweep(data, dt, .1)
            data[:, 0] = np.where(np.arange(len(data))*dt < 1.75, 5, 10)
            self.assertTrue(all(row[-1] for row in low_speed_report(data, dt)))
            data[round(.7/dt):round(.8/dt), 0] = 0
            self.assertFalse(low_speed_report(data, dt)[0][-1])
            data[:, 0] = 5 + 3*np.sin(2*np.pi*11*np.arange(len(data))*dt)
            row = low_speed_report(data, dt)[0]
            self.assertEqual(row[4], 11)
            self.assertAlmostEqual(row[5], 13.82, places=2)
            self.assertFalse(row[-1])

    def test_order_candidate(self):
        from app.mechanical import OrderFit, compensation_candidate
        from app.ripple import pack
        terms = [OrderFit(t, n, .3, -.2, .01) for t in (5, 10) for n in (14, 28)]
        selected = compensation_candidate(terms)
        self.assertEqual([r[0] for r in selected], [14, 28])
        self.assertLessEqual(sum(np.hypot(a,b) for _,a,b in selected), 200)
        self.assertEqual(len(pack(1, selected)), 21)
        terms[2] = OrderFit(10, 14, -.3, .2, .01)
        self.assertEqual([r[0] for r in compensation_candidate(terms)], [28])
        terms[3] = OrderFit(10, 28, .3, -.2, .3)
        with self.assertRaises(ValueError):
            compensation_candidate(terms)

    def test_angle_locked_orders(self):
        from app.mechanical import order_fit, LOW_SPEED_CHANNELS
        for dt in (.001, .0005):
            time = np.arange(0, 4.25, dt)
            speed = np.where(time < 1.75, 5., 10.)
            theta = (5.9 + dt*np.cumsum(speed)) % (2*np.pi)
            iq = .25 + .13*np.cos(14*theta) - .05*np.sin(28*theta)
            data = np.column_stack((speed, iq, theta))
            c = Capture()
            c.start(.02, low_speed=True)
            c.subscription(LOW_SPEED_CHANNELS, True, dt == .0005)
            c.append(data, 0)
            c.subscription([], True, False)
            with self.assertRaises(ValueError):
                c.fit(.02)
            terms = order_fit(c.frames, dt, 7, .02, .00001, .00002)
            self.assertEqual([r.order for r in terms], [14, 28, 14, 28])
            for r in terms:
                self.assertAlmostEqual(r.cosine, .13 if r.order == 14 else 0.)
                self.assertAlmostEqual(r.sine, -.05 if r.order == 28 else 0.)
                self.assertLess(r.spread, 1e-9)
            data[:, 2] = 0
            with self.assertRaises(ValueError):
                order_fit(data, dt, 7, .02, .00001, .00002)

    def test_verify_never_applies_gains(self):
        s = Mock(mechanical=Capture(), _verify_low_speed=True)
        s.config_page.get_parameter.return_value = 0.
        s.mechanical.start(.1)
        s.mechanical.subscription(CHANNELS, True, False)
        s.mechanical.append(sweep_samples(.001), 0)
        s.mechanical.subscription([], True, False)
        DeviceService._confirm_sweep(s)
        s._send_payload.assert_not_called()
        self.assertIn("未通过", s._event.call_args.args[0])

    def test_sweep_profile(self):
        # Simulate the three firmware ramps with a constant load.
        dt = .0005
        t = np.arange(0, 4, dt)
        v = np.minimum(40*t, 5)
        ramp = (t >= .25) & (t < 3.25)
        v[ramp] = 25 - 40*np.abs((t[ramp]-.25) % 1 - .5)
        v[t >= 3.25] = np.maximum(0, 5-40*(t[t >= 3.25]-3.25))
        iq = (.0001*np.gradient(v, dt) + .0002*v + .002)/.1
        fit = estimate(np.column_stack((v, iq, np.zeros_like(v))), dt, .1)
        self.assertAlmostEqual(fit.j, .0001, delta=1e-7)
        self.assertAlmostEqual(fit.b, .0002, delta=1e-7)

    def test_sweep_requires_live_data(self):
        import struct
        s = Mock(_stream_channels=(), _stream_pending=None, _wave_map={}, _reads=[],
                 _write_steps=[], mechanical=Capture())
        s._sweep_timer.isActive.return_value = False
        s.config_page.get_parameter.return_value = .1
        s._set_subscription.side_effect = lambda: setattr(s, "_stream_pending", True)
        DeviceService._start_sweep(s, 20.)
        self.assertEqual(tuple(s._wave_map.values()), CHANNELS)
        s.mechanical.subscription(CHANNELS, True, True)
        for n in (99, 1):
            frames = [(0, 0, 0)]*n
            s.mechanical.append(frames, 0)
            DeviceService._sweep_samples(s, frames)
            if n == 99:
                s._send_payload.assert_not_called()
        cmd, payload, _ = s._send_payload.call_args.args
        self.assertEqual((cmd, payload), (CmdId.CMD_MECH_TUNNING, struct.pack("<ffB", .1, 20., 1)))
        self.assertFalse(s.mechanical.frames)
        s._sweep_timer.isActive.return_value = True
        DeviceService._on_frame(s, cmd, bytes([FbId.FB_EXECUTE, 0]))
        self.assertFalse(s._wave_map)
        self.assertIs(s._sweep_fit, True)
        DeviceService._abort_sweep(s, "丢点")
        self.assertFalse(s._sweep_fit)
        self.assertEqual(s._send_empty.call_args.args[0], CmdId.CMD_DISABLE)
        self.assertEqual(s.mechanical.error, "丢点")

    def test_two_rates_and_directions(self):
        for dt in (.001, .0005):
            for signs in ((1,), (-1,), (1, -1)):
                fit = estimate(np.vstack([samples(dt, s) for s in signs]), dt, .1)
                self.assertAlmostEqual(fit.j, .0001, delta=1e-8)
                self.assertAlmostEqual(fit.b, .0002, delta=1e-8)
                self.assertEqual(fit.directions, len(signs))

    def test_reject_unreliable(self):
        x = samples()
        for data in (x[:900], x[:, :2], x*[0, 1, 1], x*[1, -1, 1],
                     x+[0, 0, .2], x+[0, np.nan, 0], x*[0, 1, 1]+[40, 0, 0],
                     np.vstack((x, samples(sign=-1, j=.0002))),
                     np.vstack((x, samples(sign=-1, b=.0004)))):
            with self.assertRaises(ValueError):
                estimate(data, .001, .1)
        x[:, 1] += np.sin(np.arange(len(x))*.011)
        with self.assertRaises(ValueError):
            estimate(x, .001, .1)

    def test_bad_capture(self):
        c = Capture()
        for kt in (0, -1, np.nan):
            with self.assertRaises(ValueError):
                c.start(kt)
        for channels, timed, loss, count in (
                (CHANNELS[::-1], True, 0, 1), (CHANNELS, False, 0, 1),
                (CHANNELS, True, 1, 1), (CHANNELS, True, 0, 16)):
            c.start(.1)
            c.subscription(channels, timed, False)
            c.append(list(samples())*count, loss)
            c.subscription([], timed, False)
            with self.assertRaises(ValueError):
                c.fit(.1)

    @patch('app.services.device_service.MessageBox')
    def test_confirmed_controller_apply(self, box):
        import struct
        s = Mock(mechanical=Capture())
        s.config_page.get_parameter.return_value = .1
        c = s.mechanical
        c.start(.1)
        c.subscription(CHANNELS, True, True)
        c.append(sweep_samples(), 0)
        s._verify_low_speed = False
        with self.assertRaises(ValueError):
            c.fit(.1)
        c.subscription([], True, True)
        with self.assertRaises(ValueError):
            c.fit(.2)
        box.return_value.exec_.return_value = False
        DeviceService._confirm_sweep(s)
        s._send_payload.assert_not_called()
        box.return_value.exec_.return_value = True
        DeviceService._confirm_sweep(s)
        cmd, payload, _ = s._send_payload.call_args.args
        self.assertEqual(cmd, CmdId.CMD_PID_TUNNING)
        scope, kt, j, b = struct.unpack("<Bfff", payload)
        self.assertEqual(scope, 2)
        self.assertAlmostEqual(kt, .1)
        self.assertAlmostEqual(j, .0001, places=8)
        self.assertAlmostEqual(b, .0002, places=8)
        s.config_page.set_parameter.assert_not_called()
        c.invalidate("断连")
        with self.assertRaises(ValueError):
            c.fit(.1)
