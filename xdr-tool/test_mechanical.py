import unittest
from unittest.mock import Mock, patch

import numpy as np

from app.mechanical import Capture, CHANNELS, estimate
from app.services.device_service import DeviceService
from protocol import Pidx


def samples(dt=.001, sign=1, j=.0001, b=.0002):
    t = np.arange(0, 2, dt)
    v = sign * (40 + 20*np.sin(2*np.pi*t))
    a = sign * 40*np.pi*np.cos(2*np.pi*t)
    iq = (j*a + b*v + sign*.003 + .002)/.1
    return np.column_stack((v, iq, np.zeros_like(t)))


class MechanicalTests(unittest.TestCase):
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
    def test_only_confirmed_local_write(self, box):
        s = Mock(_connected=True, _stream_channels=(), _stream_pending=None,
                 _wave_map={}, _timed_stream=True, mechanical=Capture())
        s.config_page.get_parameter.return_value = .1
        s.control_page.wave_ch = [Mock() for _ in CHANNELS]
        for combo in s.control_page.wave_ch:
            combo.findData.return_value = 0
        DeviceService._mechanical_action(s, 'mechanical_capture')
        s.control_page._start_preset.assert_called_once_with(CHANNELS)
        c = s.mechanical
        c.subscription(CHANNELS, True, True)
        c.append(samples(.0005), 0)
        with self.assertRaises(ValueError):
            c.fit(.1)
        c.subscription([], True, True)
        with self.assertRaises(ValueError):
            c.fit(.2)
        box.return_value.exec_.return_value = False
        DeviceService._mechanical_action(s, 'mechanical_fit')
        s.config_page.set_parameter.assert_not_called()
        box.return_value.exec_.return_value = True
        DeviceService._mechanical_action(s, 'mechanical_fit')
        values = dict(call.args for call in s.config_page.set_parameter.call_args_list)
        self.assertAlmostEqual(values[Pidx.PARAM_MOTOR_J], .0001, places=8)
        self.assertAlmostEqual(values[Pidx.PARAM_MOTOR_B], .0002, places=8)
        s._send_payload.assert_not_called()
        c.invalidate("断连")
        with self.assertRaises(ValueError):
            c.fit(.1)
