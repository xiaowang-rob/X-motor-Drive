"""Offline V8 USB replay from xdr-tool. No physical device or Qt event loop."""
from time import perf_counter_ns
import struct
import tracemalloc
import os
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from PyQt5.QtWidgets import QApplication
from app.waveform_widget import WaveformWidget
from test_debug_cli import FakeFirmware
from app.services.usb_transport import UsbFrameParser
import numpy as np
from test_usb_connection import load_service
from app.services import payload_codec as codec
from app.services.usb_transport import build_usb_packet
from protocol import CmdId, Didx

channels = (Didx.DATA_POSITION, Didx.DATA_VELOCITY, Didx.DATA_CURRENT)
cmd = CmdId.CMD_DATA_STREAM

def packet(i):
    body = b''.join(struct.pack('<BfffII',3,k,-k,.25,k,k//2) for k in (2*i,2*i+1))
    return build_usb_packet(cmd,body)

def replay(data, batch):
    service,_ = load_service()
    service._decoder = codec.StreamDecoder(channels,paired=True)
    capacity = service._stream_frames.maxlen
    times = []
    for i in range(0,len(data),batch):
        start = perf_counter_ns()
        for raw in data[i:i+batch]:
            for ident, body in service._usb_parser.feed(raw):
                service._dispatch_frame(ident,body)
        points,lost = service.take_stream_frames()
        times.append((perf_counter_ns()-start)/1e3)
        count = min(batch,len(data)-i)*2
        assert len(points)==min(count,capacity) and lost==max(count-capacity,0)
        end = 2*i+count-1
        assert points[-1]==(end,-end,.25)
    received,overruns,errors,seq,_,gaps = service.stream_stats()
    assert (received,errors,seq,gaps)==(len(data)*2,0,len(data)*2-1,0)
    return times,overruns

if __name__=='__main__':
    data = [packet(i) for i in range(16000)]
    replay(data[:512],16)
    samples = [replay(data,16)[0] for _ in range(5)]
    print('USB A2 batch of 16 packets, microseconds p50/p95/p99',
          np.percentile(samples,[50,95,99]).round(2))
    print('200 ms stall, lost samples per stall',replay(data[:200],200)[1])
    tracemalloc.start()
    replay(data,16)
    print('peak Python KiB (includes test harness)',round(tracemalloc.get_traced_memory()[1]/1024,1))
    tracemalloc.stop()
    print('300 ms stall, lost samples',replay(data[:300],300)[1])
    fw, parser = FakeFirmware(), UsbFrameParser()
    times = []
    for _ in range(5000):
        pid = 5
        start = perf_counter_ns()
        fw.write(build_usb_packet(CmdId.CMD_PARAM_READ,bytes([pid])))
        [(answer,raw)] = parser.feed(fw.read(64))
        assert answer==CmdId.CMD_PARAM_READ and codec.unpack_param(raw)[0].id==pid
        times.append((perf_counter_ns()-start)/1e3)
    print('in-process parameter roundtrip us',np.percentile(times,[50,95,99]).round(2))
    app = QApplication.instance() or QApplication([])
    plot = WaveformWidget()
    plot.resize(1024,512)
    plot.show()
    app.processEvents()
    times = []
    for i in range(600):
        start = perf_counter_ns()
        for row in range(3):
            plot.add_waveform_data(row,np.sin((np.arange(32)+i*32)/40+row))
        plot._batch_update_plot()
        app.processEvents()
        if i>=200:
            times.append((perf_counter_ns()-start)/1e6)
    assert plot._counts==[6000]*3
    print('offscreen 3-channel update ms',np.percentile(times,[50,95,99]).round(3))
    plot.close()
