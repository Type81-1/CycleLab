"""Two clipped PPO policies: slope response and one decision per detected barrier."""
import numpy as np,sys
from pathlib import Path
out=Path(sys.argv[1]);out.mkdir(exist_ok=True)
rng=np.random.default_rng(2027)
def prob(x):
    e=np.exp(x-x.max(axis=1,keepdims=True))
    return e/e.sum(axis=1,keepdims=True)
def norm(x):return (x-x.mean())/(x.std()+1e-9)
def update(w,g,m,q,t,lr):
    m*=.9;m+=.1*g;q*=.999;q+=.001*g*g
    w+=lr*m/(1-.9**t)/(np.sqrt(q/(1-.999**t))+1e-8)
def clip(r,a):return r*np.where(a>0,r<1.2,r>.8)
# Randomized single-obstacle episodes. Reward based on actual swept clearance.
def scenario(n):
    c=rng.uniform(-1.95,1.95,n)
    width=rng.uniform(.75,1.45,n)
    mid=2*c+rng.uniform(-.065,.065,n)
    f=np.column_stack([np.ones(n),mid,abs(mid),width-1.1+rng.uniform(-.08,.04,n)])
    return c,width,f
options=np.array([0,1.55,-1.55,1.85,-1.85])
def cost(c,width,y):
    gap=abs(c-y)-width/2-.90
    return 9*(gap<0)+18*np.maximum(.27-gap,0)+.7*y*y+.06*np.maximum(0,2.1-gap)
W=np.zeros((4,5));m=W.copy();q=m.copy();step=0
log=[]
for epoch in range(200):
    n=2048
    c,width,f=scenario(n)
    old=prob(f@W)
    a=(rng.random(n)[:,None]>np.cumsum(old,axis=1)).sum(axis=1)
    mask=np.eye(5)[a]
    reward=-cost(c,width,options[a]+rng.normal(0,.045,n))
    # Linear value baseline from this batch
    B=np.column_stack([f,f[:,2]**2])
    adv=norm(reward-B@np.linalg.solve(B.T@B+1e-5*np.eye(5),B.T@reward))
    for _ in range(5):
        for i in np.split(rng.permutation(n),4):
            p=prob(f[i]@W)
            ratio=(p*mask[i]).sum(1)/(old[i]*mask[i]).sum(1)
            grad=f[i].T@((p*-1+mask[i])*(adv[i]*clip(ratio,adv[i]))[:,None])/len(i)
            step+=1;update(W,grad,m,q,step,.032)
    log.append([epoch,reward.mean(),np.mean(reward< -9)])
np.savetxt(out/'avoid.csv',log,delimiter=',',header='iteration,reward,unsafe_fraction',comments='')
print('decision',log[0],log[-1],W)
# Longitudinal rollouts with random hills, paired action noise and frozen drive policy.
base=np.loadtxt('base.txt')
w=np.zeros(1);m=w.copy();q=w.copy();step=0;log=[]
N,H=128,120
for epoch in range(145):
    freq=rng.uniform(.7,3.2,N//2);phase=rng.uniform(-np.pi,np.pi,N//2)
    pitch=rng.uniform(.04,.12,N//2)*np.sin(freq*np.arange(H)[:,None]*.02+phase)
    pitch=np.tile(pitch,(1,2));s=np.sin(pitch)
    eps=rng.normal(size=(H,N));eps[:,N//2:]=-eps[:,:N//2]
    sigma=max(.10,.85*(1-epoch/145))
    f=10*s
    mu=f*w[0];u=mu+sigma*eps
    v=np.full(N,4.);R=np.empty_like(u)
    for t in range(H):
        torque=np.clip(base[6]*np.tanh(2*(4-v))+base[7]*v+u[t],-12,12)
        v+=.02*(torque-.13333*v+13.4*9.81*.30*s[t])/4.42
        R[t]=1-200*(v-4)**2-.00001*u[t]**2
    rt=np.empty_like(R);g=0
    for t in reversed(range(H)):
        g=R[t]+.985*g;rt[t]=g
    adv=norm(rt-np.tile((rt[:,:N//2]+rt[:,N//2:])/2,(1,2))).ravel()
    f,mu,eps=f.ravel(),mu.ravel(),eps.ravel()
    for _ in range(4):
        for i in np.split(rng.permutation(len(f)),4):
            e=eps[i]+(mu[i]-f[i]*w[0])/sigma
            ratio=np.exp(.5*(eps[i]**2-e**2))
            grad=np.mean(f[i]*adv[i]*clip(ratio,adv[i])*e)/sigma
            step+=1;update(w,grad,m,q,step,.016*sigma)
    log.append([epoch,R.mean(),w[0]*10])
print('slope',log[0],log[-1])
np.savetxt(out/'grade.csv',log,delimiter=',',header='iteration,reward,gain',comments='')
np.savetxt(out/'weights.txt',np.r_[w*10,W.T.ravel()])
