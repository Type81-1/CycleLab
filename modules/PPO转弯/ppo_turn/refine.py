"""On-policy residual steering at 50 Hz, fitting a clipped Gaussian policy."""
import numpy as np
from geometry import build,inputs
from scipy.linalg import expm
from pathlib import Path
import sys
base=np.loadtxt('straight.txt')[:6]
rng=np.random.default_rng(1027)
N,H=96,250
def model():
    A=np.zeros((8,8))
    A[0,1]=A[2,3]=1
    A[1,[0,2,3]]=[9.81/.64,16.91/.64,2.12/.64]
    A[3,2:4]=[-1700,-100];A[3,6]=1700
    A[4,2]=4; A[4,7]=-4
    A[5,[1,2,4]]=[-.6,2,4]
    return expm(.02*A)[:6].T
F=model()
# Local simulator around logged Gazebo rollouts. The linear model propagates
# only the change caused by a new steering action. Logs provide the nominal state.
source=np.loadtxt('v5/weights.txt')
segments=[]
for name in ('circle','s','eight'):
    d=np.genfromtxt('v5/'+name+'.csv',delimiter=',',names=True).view(np.recarray)[::2]
    pts=build(name)[0]
    feat=inputs(pts[:,3],.02)
    axis=np.arange(len(pts))*.02
    f=np.array([np.interp(d.s,axis,column) for column in feat.T]).T
    segments.append(np.column_stack((f,d.ey,d.epsi,d.roll,d.kappa,d.command)))
def sample(n):
    k=[]
    for j in range(n//2):
        data=segments[rng.choice(3,p=[.27,.31,.42])]
        i=rng.integers(100,len(data)-H-1)
        k.append(data[i:i+H+1])
    return np.stack(k+k,axis=1)
def rollout(data,w,sigma):
    x=np.zeros((N,6))
    eps=rng.standard_normal((H,N))
    eps[:,N//2:]=-eps[:,:N//2]
    f=data[:H,:,:4]
    mu=f@w
    diff=mu-f@source+sigma*eps
    rewards=[];ends=[]
    for t in range(H):
        u=np.clip(data[t,:,8]+x@base+diff[t],-.53,.53)-data[t,:,8]
        x=x@F[:6]+u[:,None]*F[6]+(data[t,:,7]**2*x[:,5])[:,None]*F[7]
        ey=data[t+1,:,4]+x[:,5]
        err=200*ey**2+.04*x[:,1]**2+.04*u*u
        rewards.append(1-np.log1p(err))
        ends.append(abs(ey)>1.)
    return mu,eps,np.array(rewards),np.array(ends)
def train(out):
    out.mkdir(exist_ok=True)
    w=source.copy();m=np.zeros(4);q=np.zeros(4);step=0
    log=open(out/'updates.csv','w')
    print('iteration,reward,terminations,sigma,scale,w0,w1,w2,w3',file=log)
    for it in range(250):
        amp=1
        sigma=.012*max(.07,(1-it/240)**1.45 if it<240 else 0)
        data=sample(N);f=data[:,:,:4]
        old,eps,r,done=rollout(data,w,sigma)
        # Paired rollouts use the same route with opposite Gaussian exploration.
        ret=np.empty_like(r);g=0
        for t in reversed(range(H)):
            g=r[t]+.998*(~done[t])*g;ret[t]=g
        adv=ret-ret.reshape(H,2,N//2).mean(axis=1)[:,np.arange(N)%(N//2)]
        adv=(adv.ravel()-adv.mean())/(adv.std()+1e-9)
        obs=f[:H].reshape(-1,4);old=old.ravel();eps=eps.ravel()
        for epoch in range(5):
            for ids in np.split(rng.permutation(len(obs)),6):
                a=adv[ids];z=eps[ids]+(old[ids]-obs[ids]@w)/sigma
                ratio=np.exp(np.minimum(.5*(eps[ids]**2-z**2),10))
                active=np.where(a>0,ratio<1.2,ratio>.8)
                grad=obs[ids].T@(a*ratio*active*z)/(len(ids)*sigma)
                step+=1;m=.9*m+.1*grad;q=.999*q+.001*grad**2
                w+=np.array([1.,.7,.65,.45])*.0018*(sigma/.012)**1.25*m/(1-.9**step)/(np.sqrt(q/(1-.999**step))+1e-8)
        print(it,r.mean(),done.sum(),sigma,amp,*w,sep=',',file=log,flush=True)
        if it%10==0 or it==249:print(it,round(r.mean(),3),done.sum(),w,flush=True)
    np.savetxt(out/'weights.txt',w)
if __name__=='__main__':train(Path(sys.argv[1]))
