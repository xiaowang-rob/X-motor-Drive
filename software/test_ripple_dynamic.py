import unittest
import numpy as np
from app.ripple import dynamic_shape, dynamic_spectrum


class DynamicRippleTest(unittest.TestCase):
    def test_unseen_order_and_wrap(self):
        spectra = []
        for speed in (8, 12):
            directions = []
            for sign in (1, -1):
                x = np.arange(4000)*speed*sign/1000
                theta = (x+.002*np.sin(17*x))%(2*np.pi)
                directions.append(dynamic_spectrum(theta, 1000, sign, [(speed-1,speed+1)])[0])
            spectra.append(directions)
        z = np.array([spectra, spectra])
        orders, coeff = dynamic_shape(z)
        self.assertEqual(orders.tolist(), [17])
        self.assertAlmostEqual(coeff[0].imag, -1., places=3)
        z[1] *= -1
        with self.assertRaises(ValueError):
            dynamic_shape(z)

    def test_reject(self):
        with self.assertRaises(ValueError):
            dynamic_shape(np.zeros((2,2,2,64)))
        with self.assertRaises(ValueError):
            dynamic_spectrum(np.arange(3000)*.01, 1000, -1, [(9,11)])
        with self.assertRaises(ValueError):
            dynamic_spectrum([0,np.nan,2], 500, 1, [(9,11)])
