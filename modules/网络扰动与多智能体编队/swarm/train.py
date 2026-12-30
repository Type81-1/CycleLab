"""Cooperative MAPPO. Two local longitudinal residual actors share parameters.
Central value critic sees both local states, true errors and true leader motion.
Train in a 50 Hz batched longitudinal simulator; evaluate in Gazebo separately."""
import torch as T,numpy as np,csv
from pathlib import Path
from torch import nn
T.set_num_threads(1);T.manual_seed(186)
root=Path('swarm')
actor=nn.Linear(7,1,bias=False)
nn.init.zeros_(actor.weight)
critic=nn.Sequential(nn.Linear(18,32),nn.Tanh(),nn.Linear(32,32),nn.Tanh(),nn.Linear(32,1))
opt=T.optim.Adam(actor.parameters(),lr=.006)
cv=T.optim.Adam(critic.parameters(),lr=.004)
def rollout(seed,B=80,H=300,std=.26):
 rng=np.random.default_rng(seed)
 dt=.02;N=H+75
 t=np.arange(N)*dt-1.5
 # Random speed changes with random onset, rate and direction.
 up=rng.choice([-1,1],(B,1))
 a=rng.uniform(.65,1.2,(B,1))
 start=rng.uniform(.4,3.4,(B,1))
 v=3.375+up*(np.clip((t-start)*a,0,1.25)-.625)
 s=np.cumsum(v*dt,axis=1)
 s-=.5*v*dt
 seq=np.arange(N)[None,None,:]
 jitter=rng.uniform(0,10,(B,1,1))
 delay=np.maximum(1,np.rint(rng.uniform(14,18,(B,1,1))+jitter*rng.uniform(-1,1,(B,2,N)))).astype(int)
 drop=rng.random((B,2,N))<rng.uniform(0,.5,(B,1,1))
 onset=rng.integers(76,190,(B,2,1))
 drop|=(seq>=onset)&(seq<onset+rng.integers(0,30,(B,2,1)))
 traces=np.zeros((B,2,N+40),int)
 idx=np.arange(B)[:,None,None];wing=np.arange(2)[None,:,None]
 np.maximum.at(traces,(idx,wing,seq+delay),np.where(drop,0,seq))
 fresh=np.maximum.accumulate(traces,axis=2)
 latest=fresh[:,:,75:N];old=fresh[:,:,70:N-5];lag=(seq[:,:,75:]-latest)*dt
 speed=v[idx,latest];A=np.clip((speed-v[idx,old])/(np.maximum(1,latest-old)*dt),-1.2,1.2)
 horizon=np.minimum(.45,lag)
 estimate=s[idx,latest]+speed*lag+.5*horizon*horizon*A
 speed=np.clip(speed+horizon*A,0,4.05)
 pos=s[:,75,None]+rng.normal(0,.045,(B,2))
 u=v[:,75,None]+rng.normal(0,.04,(B,2))
 phase=rng.random((B,1))*6.28
 noise=rng.normal(0,std,(H,B,2));theta=actor.weight.detach().numpy().ravel()
 O=[];G=[];U=[];R=[];errs=[]
 for k in range(H):
  j=k+75
  ex=pos-estimate[:,:,k];dv=u-speed[:,:,k];acc=A[:,:,k];age=lag[:,:,k];vel=speed[:,:,k]
  obs=np.clip(np.stack([5*ex,2*dv,acc,age*acc,(vel-3.375)*acc,5*age*ex,np.zeros_like(vel)],-1),-3,3)
  error=pos-s[:,j,None]
  state=np.column_stack([obs.reshape(B,-1),error*5,v[:,j]-3.375,(v[:,j]-v[:,j-1])/dt])
  act=obs@theta+noise[k]
  correction=.65*np.tanh(act)
  target=np.clip(vel-1.4*ex+correction,2.3,5.25)
  # first-order motor lag plus asymmetric load and curvature disturbances
  un=u+np.clip((target-u)*.17,-.052,.052)+.004*np.sin(phase+k*.044)*np.array([[1,-1]])
  pos+=.5*dt*(u+un)
  reward=-35*np.mean(error**2,1)-14*(error[:,0]-error[:,1])**2-.12*np.mean((u-v[:,j,None])**2,1)-.05*np.mean(correction**2,1)
  O.append(obs);G.append(state);U.append(act);R.append(reward);errs.append(error)
  u=un
 return [T.tensor(np.array(z),dtype=T.float32) for z in (O,G,U,R)],100*np.sqrt(np.mean(np.square(errs)))
def evaluate():
 with T.no_grad():return rollout(908731,128,std=0)[1]
best=evaluate()
print('initial',best,flush=True)
with (root/'training.csv').open('w') as f:
 log=csv.writer(f);log.writerow(['iteration','team_steps','team_reward','validation_cm','best_cm'])
 for it in range(1,121):
  std=.27-.12*it/120
  (o,g,u,r),_=rollout(11200+it,std=std)
  with T.no_grad():
   val=critic(g).squeeze(-1);adv=T.zeros_like(r);next_v=0;next_adv=0
   for k in reversed(range(len(r))):
    adv[k]=r[k]+.985*next_v-val[k]+.985*.96*next_adv
    next_v=val[k];next_adv=adv[k]
   returns=(adv+val).flatten();adv=((adv-adv.mean())/(adv.std()+1e-6)).flatten()
   g=g.flatten(0,1);o=o.flatten(0,1);u=u.flatten(0,1)
   old=actor(o).squeeze(-1).clone()
  for _ in range(3):
   for ix in T.randperm(len(g)).split(4000):
    mu=actor(o[ix]).squeeze(-1)
    ratio=T.exp(((u[ix]-old[ix]).square()-(u[ix]-mu).square())/(2*std**2))
    advantage=adv[ix,None]
    loss=-T.minimum(advantage*ratio,advantage*ratio.clamp(.8,1.2)).mean()
    opt.zero_grad();loss.backward();T.nn.utils.clip_grad_norm_(actor.parameters(),.5);opt.step()
    mse=(critic(g[ix]).squeeze(-1)-returns[ix]).square().mean()
    cv.zero_grad();mse.backward();T.nn.utils.clip_grad_norm_(critic.parameters(),2);cv.step()
  score=evaluate() if it%4==0 else None
  if score is not None and score<best:
   best=score
   np.savetxt(root/'actor.tmp',actor.weight.detach().numpy())
   (root/'actor.tmp').replace(root/'actor.txt')
   T.save(dict(actor=actor.state_dict(),critic=critic.state_dict(),iteration=it),root/'best.pt')
  log.writerow([it,it*24000,r.mean().item(),score,best]);f.flush()
  if score is not None:print(it,score,best,flush=True)
print('test',rollout(91813,192,std=0)[1])
