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
roads=np.column_stack([build(k)[0][::4,3] for k in ['circle','s','eight']])
def sample(n,amp):
    kind=rng.integers(0,3,n)
    start=rng.integers(0,len(roads)-H-40,n)
    k=roads[start+np.arange(H+40)[:,None],kind]*rng.choice([-1,1],n)*amp
    k[:,n//2:]=k[:,:n//2]
    return k,inputs(k,.08)
def rollout(k,f,w,sigma):
    x=np.zeros((N,6))
    # Reduce reset transients by beginning at the appropriate nominal lean.
    x[:,0]=-1.72*k[0];x[:,2]=k[0];x[:,4]=-.5*k[0]
    eps=rng.standard_normal((H,N))
    eps[:,N//2:]=-eps[:,:N//2]
    mu=f[:H]@w
    rewards=[];states=[];ends=[]
    for t in range(H):
        states.append(x)
        u=np.clip(x@base+mu[t]+sigma*eps[t],-.53,.53)
        x=x@F[:6]+u[:,None]*F[6]+k[t,:,None]*F[7]
        done=(abs(x[:,0])>.62)|(abs(x[:,5])>2)|(abs(x[:,4])>.65)
        err=x[:,5]**2*35+4*(x[:,4]+.5*k[t])**2+1.5*(x[:,0]+1.72*k[t])**2+.02*x[:,1]**2+40*(x[:,0]+1.72*k[t])**2
        rewards.append(1-np.log1p(err)-8*done)
        ends.append(done)
        x[done]=0
    return np.array(states),mu,eps,np.array(rewards),np.array(ends)
def train(out):
    out.mkdir(exist_ok=True)
    w=np.zeros(4);m=w.copy();q=w.copy();step=0
    log=open(out/'updates.csv','w')
    print('iteration,reward,terminations,sigma,scale,w0,w1,w2,w3',file=log)
    for it in range(250):
        amp=min(1,.12+it/125)
        sigma=.033*max(.07,(1-it/240)**1.45 if it<240 else 0)
        k,f=sample(N,amp)
        x,old,eps,r,done=rollout(k,f,w,sigma)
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
                w+=np.array([1.,.22,.14,.045])*.005*(sigma/.033)**1.25*m/(1-.9**step)/(np.sqrt(q/(1-.999**step))+1e-8)
        print(it,r.mean(),done.sum(),sigma,amp,*w,sep=',',file=log,flush=True)
        if it%10==0 or it==249:print(it,round(r.mean(),3),done.sum(),w,flush=True)
    np.savetxt(out/'weights.txt',w)
if __name__=='__main__':train(Path(sys.argv[1]))
