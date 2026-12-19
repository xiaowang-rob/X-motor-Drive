"""Offline L7.5. Run v47l75.exe adaptive > build/v47l75.csv first."""
import numpy as np

def rms(v):
    return np.sqrt(np.mean(v*v))

def paired(rows):
    a,b = rows[:128],rows[128:][::-1]
    assert np.all(a['dir']==1) and np.all(b['dir']==-1)
    assert np.all(a['index']==np.arange(1,129)) and np.array_equal(a['index'],b['index'])
    ok = (a['valid']==1) & (b['valid']==1)
    # Both approaches share a disturbance but have different measured angles.
    def basis(r):
        phase = r['pos'][ok,None]*np.arange(1,49)
        return np.stack((np.sin(phase),np.cos(phase)),axis=-1)
    return (basis(a)+basis(b))/2, (a['amp'][ok]+b['amp'][ok])/2

def learn(train,check):
    x,y = paired(train)
    z,w = paired(check)
    if min(len(y),len(w)) < 116:
        return 'coverage',None
    y,w = y-y.mean(),w-w.mean()
    if rms(y)<.01:
        return 'weak',None
    selected = []
    residual = y
    for _ in range(4):
        score = np.linalg.norm(np.einsum('ijk,i->jk',x,residual),axis=1)*2/len(y)
        score[selected]=0
        if score.max()<max(.008,.15*rms(y)):
            break
        selected.append(int(score.argmax()))
        design = x[:,selected].reshape(len(y),-1)
        coef = np.linalg.lstsq(design,y,rcond=None)[0]
        residual = y-design@coef
    if not selected or rms(w-z[:,selected].reshape(len(w),-1)@coef) >= .5*rms(w):
        return 'repeat',None
    return 'accept',(np.array(selected)+1,coef)

def main():
    data = np.genfromtxt('build/v47l75.csv',names=True,delimiter=',').reshape(2,27,256)
    assert np.all(data['pass']==np.arange(1,3)[:,None,None])
    assert np.isfinite(data.view(float)).all()
    for key in ('gain','friction','cog','distortion'):
        assert np.all(data[key]==data[key][0,:,0][None,:,None])
    for a,b in zip(*data):
        status,model = learn(a,b)
        print(int(a['gain'][0]),a['friction'][0],a['cog'][0],a['distortion'][0],
              len(paired(a)[1]),len(paired(b)[1]),status,end=' ')
        # Oracle is used only for scoring after the acceptance decision.
        if model:
            changed = b.copy()
            changed["amp"] *= -1
            assert learn(a,changed)[0] == "repeat"
            assert a["cog"][0] > 0
            h,c = model
            assert set(h)=={24,28}
            angle = b['pos'][b['valid']==1,None]*h
            estimate = np.stack((np.sin(angle),np.cos(angle)),axis=-1).reshape(len(angle),-1)@c
            truth = b['truth'][b['valid']==1]
            print(h, round(1000*rms(truth-estimate),2),'mA')
        else:
            print()
    print('median seconds/scan',np.median(data['ticks'].sum(axis=2))*50e-6)

if __name__=='__main__':
    main()
