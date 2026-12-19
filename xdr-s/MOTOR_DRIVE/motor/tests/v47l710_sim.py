import numpy as np, subprocess, itertools
m=np.load('build/l710.npz')
coefs=[(int(n),round(180*c.real),round(-180*c.imag)) for n,c in zip(m['orders'],m['relative'])]
print(coefs)
params=[(.1,.30),(.15,.3),(.2,.5),(.22,1),(.24,.3),(.28,.3)]
text=str(len(coefs))+'\n'+''.join(f'{h} {a/1000} {b/1000}\n' for h,a,b in coefs)
for (kp,ki),g,c,d,s,x in itertools.product(params,[1000,1500,2000],[2.3,3.5],[.05,.15],[2,-2],[.895,2.005]):
 text+=f'{g} {c} {d} {s} {kp} {ki} {x}\n'
with open('build/l710sim.csv','w') as out:
 subprocess.run(['build/v47l710_sim.exe'],input=text,text=True,stdout=out,check=True)
a=np.genfromtxt('build/l710sim.csv',delimiter=',',names=True).reshape(len(params),-1,2)
for p,r in zip(params,a):
 print(p,'max V',r['maxvel'].max(axis=0),'trips',(r['maxvel']>=150/14).sum(axis=0),'std',np.median(r['std'],axis=0),'improve',sum(r['std'][:,1]<r['std'][:,0]),'max I',r['peak'].max(axis=0))
