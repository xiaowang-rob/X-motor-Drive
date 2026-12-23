import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from bench_sincos import cycles, load_coast, screen


def coast(index, order=3, amplitude=.01, decel=760, variable=False):
    rng = np.random.default_rng(index)
    us = np.cumsum(rng.integers(98, 103, 1000))
    t = us * 1e-6
    a = 2*np.pi*(130*t - .5*decel*t*t)*(-1)**index + index*1.1
    if variable:
        amplitude *= (130 / (130-decel*t))**2
    measured = a + amplitude*(.8*np.cos(order*a) - .6*np.sin(order*a))
    return us, measured % (2*np.pi)


class CoastOrdersTest(unittest.TestCase):
    def test_direction_wrap_and_unknown_order(self):
        for order in range(1, 7):
            with self.subTest(order=order):
                result = screen([coast(i, order) for i in range(3)])
                self.assertEqual(list(result), [order])
                np.testing.assert_allclose(result[order], [.008, -.006], atol=.0002)

    def test_reject_nonrepeatable(self):
        self.assertFalse(screen([coast(i, amplitude=0) for i in range(3)]))
        self.assertFalse(screen([coast(i, variable=True, amplitude=.004) for i in range(3)]))
        self.assertFalse(screen([coast(0), coast(1), coast(2, amplitude=-.01)]))

    def test_validation_does_not_train(self):
        train = [coast(0), coast(1)]
        self.assertEqual(screen(train + [coast(2)]),
                         screen(train + [coast(2, amplitude=.011)]))
        with self.assertRaises(ValueError):
            screen(train)
        with self.assertRaises(ValueError):
            screen([coast(i, decel=0) for i in range(3)])
        t, a = train[0]
        with self.assertRaisesRegex(ValueError, "重复"):
            screen(train + [(t + 10000, a.copy())])

    def test_csv_uses_device_time(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "coast.csv"
            path.write_text("phase_rad,label,time_us\n1.25,free,55\n1.5,free,155\n",
                            encoding="utf-8-sig")
            np.testing.assert_array_equal(load_coast(path), ([55, 155], [1.25, 1.5]))
            for text in ("phase_rad,t_s\n1,0", "time_us,phase_rad,phase_rad\n1,1,1",
                         "time_us,phase_rad\n100,"):
                path.write_text(text, encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_coast(path)

    def test_invalid_capture(self):
        t, a = coast(0)
        for times, angle in [(t[:90], a[:90]), (t[::-1], a), (t, a*0),
                             (t, a[:-1]), (t[::8], a[::8]), (t, np.abs(a-np.pi)),
                             (np.delete(t, 22), np.delete(a, 22)),
                             (t, np.where(t == t[42], np.nan, a))]:
            with self.assertRaises(ValueError):
                cycles(times, angle)


if __name__ == "__main__":
    unittest.main()
