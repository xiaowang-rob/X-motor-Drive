import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock
import numpy as np

from app import anticog
from app.anticog_runner import refine


class TestProfile(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cfg=dict(motor_ke=.02,motor_j=.00001,motor_rated_current=5,
                      rotor_enc=3,ripple_enable=False,fw_enable=False,vlkp=.2,vlki=10)
        self.pairs=[]
        for speed in (1,2):
            dirs=[]
            for run in range(2):
                d=Path(tmp.name)/f'{speed}-{run}'
                d.mkdir()
                dirs.append(d)
                (d/'tuned.json').write_text(json.dumps(self.cfg))
                (d/'status.json').write_text(json.dumps(dict(missing=0,reply='9100',
                                                         heartbeat=dict(duty=0,fault='NONE'))))
                np.tile(np.array([100,-100],dtype='<i2')*speed,256).tofile(d/'map.bin')
                x=np.zeros(4250,dtype='u1,3<f4,<u4,<u4')
                x['f2']=np.arange(len(x))
                x['f0']=3
                x['f1'][:,0]=speed
                x['f1'][:,2]=(run+speed*x['f2']*.001)%(2*np.pi)
                x.tofile(d/'sweep.bin')
            self.pairs.append(dirs)
        self.profile=anticog.verified_profile('unit',self.pairs)

    def test_wrong_device_or_profile(self):
        for serial,cfg in [('other',self.cfg),('unit',dict(self.cfg,vlki=0))]:
            with self.assertRaises(ValueError):
                anticog.transactions(self.profile,serial,cfg)
        self.profile['tables'][1][0]-=1
        with self.assertRaises(ValueError):
            anticog.transactions(self.profile,'unit',self.cfg)

    def test_interrupted_load(self):
        steps=anticog.transactions(self.profile,'unit',self.cfg)
        idle=bytes([145])+bytes(9)
        req=Mock(side_effect=[idle]+[r for _,r in steps[:34]]+[b'',idle,idle])
        with self.assertRaises(ValueError):
            anticog.install(req,self.profile,'unit',self.cfg)
        self.assertEqual([c.args[0][0] for c in req.call_args_list[-2:]],[9,10])
        self.assertNotIn(8,[c.args[0][0] for c in req.call_args_list])

    def test_reject_duplicate(self):
        self.pairs[0][1]=self.pairs[0][0]
        with self.assertRaises(ValueError):
            anticog.verified_profile('unit',self.pairs)

    def test_refine(self):
        t=np.arange(4250)*.001
        x=np.column_stack([1+.3*np.cos(24*t),np.zeros(len(t)),t])
        z=refine(np.zeros(512),x,1,self.cfg)
        self.assertLessEqual(max(abs(z)),126)
        angle=np.arange(512)*2*np.pi/512
        self.assertLessEqual(max(abs(z[angle>3.6])),3)
        mask=(angle>.8)&(angle<3)
        expected=-.2*np.cos(24*angle)-.4*np.sin(24*angle)
        self.assertGreater(np.corrcoef(z[mask],expected[mask])[0,1],.98)
        self.assertEqual(np.argmax(abs(np.fft.rfft(z))),24)
