from pathlib import Path
import json,sys,itertools
from network import trace,seeds
import pandas as pd,numpy as np
R=Path('swarm/results');out=R.parent/'report';out.mkdir(exist_ok=True)
labels=dict(stress='连续断联',mixed='丢包及抖动',loss='单独丢包',jitter='单独抖动',clean='固定延迟')
algos=dict(L='传统',P='PPO',M='MAPPO')
runs={};rows=[];links=[];replay={}
def rms(x):return np.sqrt(np.mean(x*x))*100
def score(profile,seed,a):
 title=labels[profile];algo=algos[a]
 tag=f'{a}_{profile}-{seed}_';f=R/tag
 files=[R/(tag+str(i)+'.csv') for i in range(3)]
 if '--check' in sys.argv and not all(p.exists() and len(p.read_text().splitlines())==3602 for p in files):return
 ds=[pd.read_csv(p) for p in files]
 l,b,c=ds;t=l.t
 lines=f.read_text().splitlines();route=np.loadtxt(lines[-4000:]);x,y,h=route.T
 for i,d in enumerate(ds):
  assert len(d)==3601 and np.allclose(d.t,np.arange(3601)*.01) and np.isfinite(d.values).all()
  assert d.ground.iloc[-1]>10000 and np.min(np.diff(d.s))>-.005 and np.max(np.diff(d.s))<.062
  if not i:continue
  latest,packets=trace(profile,seed,i)
  assert np.array_equal(packets,np.loadtxt(str(f)+str(i)+'.packets'))
  assert np.array_equal(latest,np.loadtxt(str(f)+str(i)+'.net'))
  assert np.array_equal(latest[::2],d.seq)
  sent,delay,arrive=packets.T
  # independent replay using sorted arrivals and monotonically advancing packet numbers
  order=np.argsort(arrive);order=order[arrive[order]>=0]
  n=np.searchsorted(arrive[order],np.arange(7201)*5,side='right')
  assert np.array_equal(np.r_[-1,np.maximum.accumulate(order)][n],latest)
  assert np.array_equal(d.age_ms,np.where(d.seq<0,-1,10*np.arange(len(t))-d.seq*20-1))
  age=d.age_ms[t>=2.4];delivered=(arrive>=0)&(arrive<=36000)
  used=np.unique(latest[latest>=0])
  links.append([title,seed,algo,i,len(sent),sum(arrive<0),100*np.mean(arrive<0),sum(delivered),len(used),sum(delivered)-len(used),delay[delivered].std(),age.mean(),np.percentile(age,95),age.max(),np.diff(np.r_[0,np.where(np.diff(latest)>0)[0]+1,7200]).max()*5])
  if a=='M':
   weights=np.loadtxt(str(f)+'actor')
   assert np.array_equal(weights,np.loadtxt('swarm/actor.txt'))
   z=d[(t>2.4)&(np.arange(len(t))%2==0)]
   obs=np.column_stack([5*z.ex,2*(z.v/z.ratio-z.speed_msg),z.accel,z.age_ms*.001*z.accel,(z.speed_msg-3.375)*z.accel,z.age_ms*.005*z.ex,z.speed_msg-3.375])
   assert np.max(abs(.65*np.tanh(np.clip(obs,-3,3)@weights)-z.action))<1e-6
  else:assert (d.action==0).all()
 dists=np.min([np.hypot(u.x-v.x,u.y-v.y) for u,v in itertools.combinations(ds,2)],axis=0)
 err=[]
 for side,d in [(1.6,b),(-1.6,c)]:
  index=(l.s-3)*20
  xx=np.interp(index,np.arange(len(x)),x-side*np.sin(h))
  yy=np.interp(index,np.arange(len(y)),y+side*np.cos(h))
  err.append(np.hypot(d.x-xx,d.y-yy))
 err=np.array(err)
 lat=np.array([d.ey for d in ds])
 roll=max(abs(np.degrees(d.roll)).max() for d in ds)
 hits=sum(d.hits.iloc[-1] for d in ds);other=sum(d.other.iloc[-1] for d in ds)
 objs=json.loads(f.with_suffix('.json').read_text())
 gaps=[];ob=[]
 for k,(xx,yy,vx,vy,at,when) in enumerate(objs):
  X=l['x'+str(k)];Y=l['y'+str(k)]
  assert np.max(np.hypot(X-xx-t*vx,Y-yy-t*vy))<.01
  ob.append(np.stack([X,Y],axis=1)[::5].round(4).tolist())
  for j,d in enumerate(ds):
   dist=np.hypot(d.x-X,d.y-Y)-1.45
   gaps.append(dist.min())
 gap=min(gaps)
 safe=hits==other==0 and roll<30 and dists.min()>2 and gap>0 and min(d.s.iloc[-1] for d in ds)>120 and l['mask'].iloc[-1]==3
 rows.append([title,seed,algo,rms(err),100*err.max(),rms(b.s-c.s),rms(lat),roll,dists.min(),gap,hits,other,l.s.iloc[-1]-10,int(safe)])
 runs[profile,seed,a]=(ds,err)
 replay[title+' / '+str(seed)+' / '+algo]=dict(obs=ob,path=route[::5,:2].round(4).tolist(),cars=[d[['x','y','yaw','v','roll','s','ey','mask','idx','avoid','age_ms','action']].values[::5].round(5).tolist() for d in ds])
for profile in labels:
 for seed in (seeds if profile!='clean' else seeds[:1]):
  for a in 'MPL':score(profile,seed,a)
df=pd.DataFrame(rows,columns='网络 种子 系统 车位RMSE_cm 车位峰值_cm 两翼进度差RMS_cm 横向RMSE_cm 横滚峰值_deg 最小车间距_m 估算净距_m 障碍接触 车间接触 领车进度_m 安全完赛'.split())
net=pd.DataFrame(links,columns='网络 种子 系统 车号 发包 丢包 丢包率_pct 到达 采用 未采用 时延标准差_ms 平均年龄_ms P95年龄_ms 最大年龄_ms 最长无更新_ms'.split())
print('runs',len(df));print(df.groupby(['网络','系统'],sort=False)[['车位RMSE_cm','车位峰值_cm','两翼进度差RMS_cm','安全完赛']].mean().round(3))
if '--check' in sys.argv:sys.exit()
assert len(rows)==39 and len(links)==78
def save(d,name):d.to_csv(out/(name+'.csv'),index=False,encoding='utf-8-sig',float_format='%.6f')
save(df,'逐次实验');save(net,'通信统计')
summary=df.groupby(['网络','系统'],sort=False).agg(次数=('种子','size'),安全完赛=('安全完赛','sum'),平均车位RMSE_cm=('车位RMSE_cm','mean'),样本标准差_cm=('车位RMSE_cm','std'),最坏峰值_cm=('车位峰值_cm','max'),平均两翼进度差RMS_cm=('两翼进度差RMS_cm','mean'),最小车距_m=('最小车间距_m','min'),最小净距_m=('估算净距_m','min')).reset_index()
save(summary,'分组汇总')
(out/'网络编队回放.html').write_text(Path('swarm/player.html').read_text().replace('DATASET',json.dumps(replay,ensure_ascii=False,separators=(',',':'))))
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/mnt/c/Windows/Fonts/msyh.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'svg.fonttype':'path','text.color':'#18344c','axes.labelcolor':'#18344c','axes.spines.top':False,'axes.spines.right':False,'axes.titlecolor':'#18344c'})
fig,ax=plt.subplots(2,2,figsize=(12.8,8))
fig.subplots_adjust(left=.075,right=.96,top=.80,bottom=.11,hspace=.51,wspace=.23)
fig.text(.05,.92,'三角编队  /  丢包、网络抖动与连续断联',fontsize=21)
fig.text(.05,.86,'Gazebo 三车实测。各随机工况使用 3 组配对种子，固定延迟各 1 次。柱高为均值，误差线为样本标准差。',fontsize=11)
colors=['#145e9d','#cc5423','#008571']
order=['clean','loss','jitter','mixed','stress']
for j,a in enumerate(algos):
 for i,vec in enumerate([order[:-1],order[-1:]]):
  q=ax[0,i];k='车位RMSE_cm'
  vals=[df.loc[(df.网络==labels[n])&(df.系统==algos[a]),k] for n in vec]
  m=[z.mean() for z in vals];sd=[z.std() if len(z)>1 else 0 for z in vals]
  xx=np.arange(len(vec))+.255*(j-1)
  q.bar(xx,m,.235,yerr=sd,color=colors[j],capsize=2,label=algos[a],error_kw={'elinewidth':1,'ecolor':'#304560'})
  for x,v,e in zip(xx,m,sd):q.text(x,v+e+(.13 if i==0 else .5),f'{v:.2f}',ha='center',fontsize=8.7,color=colors[j])
  q.set_xticks(np.arange(len(vec)),[labels[n] for n in vec]);q.set_ylabel('两翼车位 RMSE (cm)')
  q.set_ylim(0,8.7 if not i else 30)
 ds,err=runs['stress',17,a]
 q=ax[1,1];q.plot(ds[0].t,100*err.max(axis=0),label=algos[a],color=colors[j],lw=1.5)
ax[0,0].set_title('固定延迟与随机扰动',loc='left');ax[0,1].set_title('高丢包、抖动及四段额外断联',loc='left')
ax[0,0].legend(frameon=False,ncol=3,loc='upper left',fontsize=9)
ax[1,1].set_title('连续断联  /  种子 17',loc='left');ax[1,1].set(xlabel='时间 (s)',ylabel='两翼中较大的车位误差 (cm)',xlim=(0,36));ax[1,1].set_ylim(0,118);ax[1,1].legend(frameon=False,ncol=3,fontsize=9,loc='upper right')
q=ax[1,0];q.set_title('同一组断联记录  /  种子 17',loc='left')
for j,d in enumerate(ds[1:]):q.plot(d.t,np.where(d.age_ms>=0,d.age_ms,np.nan),lw=1,color=['#625499','#bc7c24'][j],label=['左翼','右翼'][j])
q.legend(frameon=False,ncol=2,fontsize=9);q.set(xlabel='时间 (s)',ylabel='最新可用消息年龄 (ms)',xlim=(0,36))
for q in ax.flat:q.grid(axis='y',alpha=.2);q.set_axisbelow(True)
fig.text(.075,.025,'所有链路的基础单向延迟为 300 ms。下排是单次时间序列，按相同时间轴对齐。',fontsize=10)
for ext in ['png','svg']:fig.savefig(out/('通信与编队.'+ext),dpi=190)
fig,ax=plt.subplots(1,2,figsize=(11,4.6));fig.subplots_adjust(top=.74,bottom=.16,left=.09,right=.96,wspace=.3)
fig.text(.055,.88,'双跟车 MAPPO  /  简化纵向模型训练',fontsize=19)
train=pd.read_csv('swarm/training.csv')
ax[0].plot(train.iteration,train.team_reward,lw=1,color='#80b9c7')
ax[0].plot(train.iteration,train.team_reward.rolling(8).mean(),color='#145e9d',label='8 轮滑动均值')
ax[0].legend(frameon=False);ax[0].set(xlabel='训练轮次',ylabel='每步平均团队奖励')
z=train.dropna();ax[1].plot(z.iteration,z.validation_cm,color='#008571',marker='.',label='验证集')
q=z.loc[z.validation_cm.idxmin()];ax[1].scatter([q.iteration],[q.validation_cm],color='#cc5423',label=f'第 {int(q.iteration)} 轮   {q.validation_cm:.2f} cm',zorder=3)
ax[1].legend(frameon=False);ax[1].set(xlabel='训练轮次',ylabel='纵向车位 RMSE (cm)')
for q in ax:q.grid(axis='y',alpha=.2)
fig.savefig(out/'训练曲线.png',dpi=180)
