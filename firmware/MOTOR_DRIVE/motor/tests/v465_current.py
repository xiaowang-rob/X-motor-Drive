"""Replay locked-rotor V4.6.5B A/B/C traces without connecting to a board."""
import csv
import json
import struct
import numpy as np
from v463_current import ROOT, park_q

p = ROOT / 'build/V465B'
data, traces = [], []
for i in range(24):
    a = np.array(list(struct.iter_unpack('<12f8H', (p/f'step{i:02}.bin').read_bytes())))
    meta = json.loads((p/f'step{i:02}.json').read_text())
    assert a.shape == (200,20) and np.array_equal(a[2:,12:15],a[:-2,16:19])
    assert meta['auto']==meta['final']==[0]*6 and meta['done']==[0,2,200]
    t = meta['target']
    j = i%3
    ns = [0,150,200][j]
    k = np.flatnonzero(a[:,1])[0]
    assert np.all(a[k:k+80,1]==t) and np.count_nonzero(a[:,1])==80
    q = a[k:k+80,3]*np.sign(t)
    off = a[k+80:k+160,3]*np.sign(t)
    def first(n):
        mask = np.convolve((q>=.9*abs(t)).astype(int),np.ones(n),'valid')==n
        return np.argmax(mask)*.05 if mask.any() else np.nan
    angle = a[:,6]
    pwm = park_q(a[None,:,16:19],angle[None,:])[0]*a[:,8]/4249
    base = park_q(np.clip(a[None,:,9:12]/.4,-1,1),angle[None,:])[0]*a[:,8]*.002
    extra = (pwm-base-a[:,5])*np.sign(t)*1000
    tail = q[-20:]
    row = [t,'ABC'[j],first(1),first(5),max(q),1000*(tail.mean()-abs(t)),
           1000*tail.std(),1000*max(abs(a[k:k+80,2])),1000*max(0,-min(off)),
           1000*np.sqrt(np.mean(off[-20:]**2)),np.median(extra[k:k+80]),meta['timing'][1]]
    data.append(row)
    traces.append((t,(np.arange(200)-k)*.05,a))

with (p/'metrics.csv').open('w',newline='') as f:
    w=csv.writer(f)
    w.writerow('target_A variant first90_ms five90_ms peak_A end_error_mA end_std_mA peak_id_mA reverse_mA rest_rms_mA added_q_mV peak_ticks'.split())
    w.writerows(data)

svg=['<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="1080" font-family="Segoe UI, sans-serif" fill="#192f47">',
     '<rect width="100%" height="100%" fill="#f6f9fc"/>',
     '<text x="48" y="36" font-size="22">V4.6.5B   |   Locked rotor   ·   Iq (A)</text>']
colors=['#334155','#007d83','#d15415']
for j,label in enumerate(['A  Baseline','B  +150 ns','C  +200 ns']):
    svg.append(f'<text x="{536+j*185}" y="36" fill="{colors[j]}">{label}</text>')
for i in range(8):
    t=traces[3*i][0]
    svg.append(f'<g transform="translate({65+i%2*545} {91+i//2*245})">'
               f'<text y="-10" font-size="16">{t:+g} A</text><rect width="470" height="177" fill="white"/>')
    def y(v):
        return 88.5 - 85*(v/abs(t)-.5*np.sign(t))
    for a in [0,.5*t,t]:
        svg.append(f'<path d="M0 {y(a)}h470" stroke="#c4ced7"/><text x="-6" y="{y(a)+4}" text-anchor="end">{a:g}</text>')
    for tick in range(9):
        x=47*(tick+1)
        svg.append(f'<path d="M{x} 0v177" stroke="#dce3ea"/><text x="{x}" y="196" text-anchor="middle">{tick}</text>')
    svg.append(f'<path d="M0 {y(0)}H47V{y(t)}H235V{y(0)}H470" fill="none" stroke="#72849a" stroke-dasharray="4 3"/>')
    for j,c in enumerate(colors):
        _,ts,a=traces[3*i+j]
        xy=" ".join(f"{47*(s+1):.2f},{y(q):.2f}" for s,q in zip(ts,a[:,3]) if -1<=s<=9)
        svg.append(f'<polyline points="{xy}" fill="none" stroke="{c}" stroke-width="1.7"/>')
    svg.append('</g>')
svg.append('<text x="490" y="1060">Time from step (ms)</text></svg>')
(p/'comparison.svg').write_text(''.join(svg),encoding='utf8')
import xml.etree.ElementTree as ET
assert len(ET.parse(p/'comparison.svg').findall('.//{*}polyline'))==24
print("Peak cycles",max(row[-1] for row in data))

