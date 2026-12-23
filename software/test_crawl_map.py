import unittest
import numpy as np
from app.crawl_map import learn, packets


class MapTests(unittest.TestCase):
    def test_repeatability(self):
        runs=[]
        for i in range(8):
            dt = .001 if i%2 else .0005
            t = np.arange(0,4.25,dt)
            a = (2*t+i*np.pi/4)%(2*np.pi)
            runs.append((np.column_stack((t*0+2,.1+.2*np.sin(24*a),a)),dt))
        table,scores = learn(runs,.02,1e-5,0,1)
        self.assertGreater(min(scores),.99)
        self.assertLess(np.std(table-200*np.sin(24*np.arange(512)*2*np.pi/512)),5)
        with self.assertRaises(ValueError):
            learn([runs[0]]*8,.02,1e-5,0)
        runs[0][0][:,1] *= -1
        with self.assertRaises(ValueError):
            learn(runs,.02,1e-5,0)

    def test_limits_and_order(self):
        z=np.tile([600,-600],256)
        for n in (1,2):
            blocks,start=packets(z,.02,5,n)
            self.assertEqual(len(blocks),32)
            self.assertEqual(start[8],24+n)
            self.assertEqual(start[9:],blocks[-1][1][2:])
            for i,(data,ack) in enumerate(blocks):
                self.assertEqual(data[:2],bytes([5,i]))
                self.assertEqual(len(data),34)
                self.assertEqual(ack[:2],bytes([145,i+1]))
        for bad,current,speed in ((z,4,1),(z,5,3),(z[:-1],5,1),(z+1,5,1),(z*0,5,1),(z*0+2,5,1)):
            with self.assertRaises(ValueError):
                packets(bad,.02,current,speed)
