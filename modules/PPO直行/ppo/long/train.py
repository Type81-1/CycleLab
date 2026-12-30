"""Batched Gaussian PPO with a linear actor and a quadratic fitted value baseline."""
import numpy as np
from scipy.linalg import expm
import sys
rng=np.random.default_rng(2026)
N,H=96,320
def bicycle(v):
    h=.64; b=.53
    A=np.zeros((7,7))
    A[0,1]=A[2,3]=1
    A[1,[0,2,3]]=[9.81/h,v*v/h,b*v/h]
    A[3,2:4]=[-1700,-100];A[3,6]=1700
    A[4,2]=v
    A[5,[1,2,4]]=[-.57,b*v,v]
    return expm(.02*A)[:6].T
def features(x,motor):
    if motor:return np.column_stack((np.tanh(x[:,0]*2)*6,x[:,1]*.35))
    f=x*[6,1.3,1,.015,1,.4]
    f[:,1]-=4.3*x[:,2]
    return f
def basis(f):
    i,j=np.triu_indices(f.shape[1])
    return np.column_stack((np.ones(len(f)),f[:,i]*f[:,j]))
def train(motor,iters):
    name='motor' if motor else 'steer'
    dim=2 if motor else 6
    w=np.zeros(dim);m=w.copy();q=w.copy();step=0
    if not motor:
        # Rejection sample a marginally stable starting point (no teacher).
        candidates=rng.normal(size=(20000,6))*[1,1,2,1,2,1]
        raw=candidates@features(np.eye(6),False).T
        F=bicycle(4)
        rho=abs(np.linalg.eigvals(F[:6]+raw[:,:,None]*F[6])).max(axis=1)
        ids=np.where((rho>.994)&(rho<.9998))[0]
        print('candidate count',len(ids),flush=True)
        w=candidates[ids[0]].copy()
        print('initial',w,raw[ids[0]],rho[ids[0]],flush=True)
        np.savetxt('initial.txt',w)
    log=open('logs/'+name+'.csv','w')
    print('iteration,reward,failures,std,'+','.join('w'+str(i) for i in range(dim)),file=log)
    for it in range(iters):
        v=rng.uniform(3.4,4.5) if it>40 else 4
        F=bicycle(v)
        def initial(n):
            if motor:
                vel=rng.uniform(0,5,n)
                return np.column_stack((4-vel,vel))
            return rng.normal(size=(n,6))*[.014,.05,.012,.04,.025,.06]
        x=initial(N)
        sigma=(2.0 if motor else .085)*max(.24,1-it/iters)
        lim=12 if motor else .53
        batch=[]
        for t in range(H):
            obs=features(x,motor)
            mu=obs@w
            eps=rng.standard_normal(N)
            u=np.clip(mu+sigma*eps,-lim,lim)
            if motor:
                dv=(u-.13333*x[:,1])*.02/4.42
                x[:,1]+=dv;x[:,0]-=dv
                r=-np.tanh(5*abs(x[:,0]))-.2*abs(x[:,0])-.00002*u*u
                done=abs(x[:,0])>5
            else:
                x=x@F[:6]+u[:,None]*F[6]
                if t%36==12:x[:,1]+=rng.normal(0,.08,N)
                cost=(x*x)@np.array([300,2,.3,.0001,16,12])+.4*u*u
                done=(abs(x[:,0])>.25)|(abs(x[:,5])>1.5)|(abs(x[:,4])>.6)
                r=1-np.minimum(cost,5)-done*8.
            batch.append((obs,mu,eps,r,done))
            if done.any():x[done]=initial(done.sum())
        obs,mu,eps,r,done=[np.array(a) for a in zip(*batch)]
        obs=obs.reshape(-1,dim)
        # Fit V to discounted Monte Carlo targets; truncate bootstrapping at falls.
        ret=np.empty_like(r);g=0
        for t in reversed(range(H)):
            g=r[t]+.996*(~done[t])*g;ret[t]=g
        B=basis(obs)
        c=np.linalg.solve(B.T@B+.05*np.eye(B.shape[1]),B.T@ret.ravel())
        value=(B@c).reshape(H,N)
        adv=np.empty_like(r);g=0;next_v=basis(features(x,motor))@c
        for t in reversed(range(H)):
            g=r[t]-value[t]+.996*(~done[t])*(next_v+.98*g)
            adv[t]=g;next_v=value[t]
        adv=(adv.ravel()-adv.mean())/(adv.std()+1e-9)
        mu=mu.ravel();eps=eps.ravel()
        # Exact analytic gradient of PPO clipped likelihood-ratio objective.
        for epoch in range(5):
            for ids in np.split(rng.permutation(len(obs)),6):
                f=obs[ids];a=adv[ids];e=eps[ids]
                z=e+(mu[ids]-f@w)/sigma
                ratio=np.exp(np.minimum(.5*(e*e-z*z),10))
                active=np.where(a>0,ratio<1.2,ratio>.8)
                grad=f.T@(a*active*ratio*z)/(len(ids)*sigma)
                step+=1
                m=.9*m+.1*grad;q=.999*q+.001*grad**2
                w+=(.002 if not motor else .01)*max(.1,1-it/iters)*m/(1-.9**step)/(np.sqrt(q/(1-.999**step))+1e-8)
        print(it,r.mean(),done.sum(),sigma,*w,sep=',',file=log,flush=True)
        if it%10==0 or it==iters-1:
            print(name,it,round(r.mean(),3),done.sum(),np.round(w,4),flush=True)
            np.savetxt(name+'.txt',w)
    log.close()
if __name__=='__main__':
    train(False,420)
    # motor trained separately
