import numpy as np
a=np.arange(360)*np.pi/180
q=np.linspace(-.51,.51,2041)
x=q[:,None,None]*np.cos(a[:,None]-np.arange(3)*np.pi*2/3)
z=np.clip(x,-.24,.24)
y=9.375*z*(.0184+.77097*abs(z)-.39320*z)
y-=(y.max(2,keepdims=True)+y.min(2,keepdims=True))*.5
t=np.clip((abs(q)-.24)*6.25,0,1)[:,None,None]
base=np.clip(x,-.4,.4)
w=t*t*(3-2*t)
print('unbounded',abs(y+w*(base-y)).max())
y=np.clip(y,-.4,.4)
y+=w*(base-y)
assert abs(y).max()<=.400001 and abs((y-base)[abs(q)>=.4]).max()<1e-6
print(abs(y).max(),abs(np.diff(y,axis=0)).max(),abs(y[len(q)//2]).max())

