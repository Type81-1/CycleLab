from pathlib import Path
import json,sys,itertools
import pandas as pd,numpy as np
R=Path('triangle/results');out=R.parent/'report';out.mkdir(exist_ok=True)
labels=dict(blend='S 弯横穿 · 300 ms',u='180° 回转',s='连续 S 弯',flat='直道横穿',sync='S 弯横穿 · 0 ms',short='S 弯横穿 · 150 ms',long='S 弯横穿 · 600 ms',raw='S 弯横穿 · 300 ms 无补偿')
runs={};rows=[];events=[];replay={}
def rms(x):return np.sqrt(np.mean(x*x))*100
for key,title in labels.items():
 for a,algo in [('L','传统'),('P','PPO')]:
  tag=a+'_'+key+'_';f=R/tag
  if '--check' in sys.argv and (not f.exists() or not (R/(tag+'2.csv')).exists() or len((R/(tag+'2.csv')).read_text().splitlines())!=3602):continue
  ds=[pd.read_csv(R/(tag+str(i)+'.csv')) for i in range(3)]
  l,b,c=ds;t=l.t
  lines=f.read_text().splitlines();delay=int(lines[0].split()[2])
  route=np.loadtxt(lines[-4000:]);x,y,h=route.T
  for i,d in enumerate(ds):
   assert len(d)==3601 and np.allclose(d.t,np.arange(3601)*.01) and np.isfinite(d.values).all()
   assert d.ground.iloc[-1]>10000 and np.min(np.diff(d.s))>-.005 and np.max(np.diff(d.s))<.062
   if i:
    ages=d.age_ms[t>=1]
    assert ages.min()>=delay and ages.max()<delay+20 and np.allclose(ages%10,9)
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
    events.append([title,algo,k+1,j,when,t.iloc[dist.argmin()],dist.min(),np.interp(10+at,d.s,t)-when])
  gap=min(gaps,default=np.nan)
  safe=hits==other==0 and roll<30 and dists.min()>2 and min(gaps,default=1)>0 and min(d.s.iloc[-1] for d in ds)>120 and l['mask'].iloc[-1]==(3 if objs else 0)
  rows.append([title,algo,delay,ages.min(),ages.max(),rms(err),100*err.max(),rms(lat),100*abs(lat).max(),roll,dists.min(),gap,hits,other,l.s.iloc[-1]-10,int(safe)])
  runs[key,a]=(ds,err,dists,route)
  replay[title+' / '+algo]=dict(obs=ob,path=route[::5,:2].round(4).tolist(),cars=[d[['x','y','yaw','v','roll','s','ey','mask','idx','avoid','age_ms']].values[::5].round(5).tolist() for d in ds])
df=pd.DataFrame(rows,columns='工况 系统 延迟_ms 最小消息年龄_ms 最大消息年龄_ms 车位RMSE_cm 车位峰值_cm 横向RMSE_cm 横向峰值_cm 横滚峰值_deg 最小车间距_m 估算净距_m 障碍接触 车间接触 领车进度_m 安全完赛'.split())
print(df.round(3).to_string(index=False))
if '--check' in sys.argv:sys.exit()
assert len(rows)==16 and len(events)==72
df.to_csv(out/'实验对比.csv',index=False,encoding='utf-8-sig',float_format='%.6f')
pd.DataFrame(events,columns='工况 系统 障碍 车号 横穿中心线时刻_s 最近时刻_s 估算净距_m 通过横穿断面滞后_s'.split()).to_csv(out/'横穿明细.csv',index=False,encoding='utf-8-sig',float_format='%.6f')
(out/'三角编队回放.html').write_text(Path('triangle/player.html').read_text().replace('DATASET',json.dumps(replay,ensure_ascii=False,separators=(',',':'))))
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/mnt/c/Windows/Fonts/msyh.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'svg.fonttype':'path','text.color':'#153752','axes.labelcolor':'#153752','axes.spines.top':False,'axes.spines.right':False,'axes.titlecolor':'#153752'})
fig,axes=plt.subplots(2,2,figsize=(12,7.7));fig.subplots_adjust(top=.80,bottom=.12,left=.08,right=.96,wspace=.22,hspace=.5)
fig.text(.055,.92,'三角编队  /  移动障碍横穿与消息延迟',fontsize=21)
fig.text(.055,.86,'同一条连续 S 弯，横穿时刻为 9.50 s 和 22.65 s。误差按两翼实际位置与目标车位的平面距离计算。',fontsize=11)
colors=['#14659b','#cf562e']
for j,(a,algo) in enumerate([('L','传统控制'),('P','PPO')]):
 ds,err,gaps,pts=runs['blend',a]
 q=axes[0,j];q.set_title(algo+'   /   300 ms 延迟',loc='left')
 for d,col,n in zip(ds,['#e07b30','#23619c','#098472'],['领车','左翼','右翼']):q.plot(t,d.v,color=col,label=n,lw=1.6)
 for at in [9.5,22.65]:q.axvline(at,ls='--',color='#aa4852',lw=1.2)
 q.set(xlim=(0,36),ylim=(0,5),xlabel='时间 (s)',ylabel='车速 (m/s)');q.legend(ncol=3,loc='lower right',fontsize=9,frameon=False)
 q=axes[1,0]
 q.plot([0,150,300,600],[rms(runs[k,a][1]) for k in ['sync','short','blend','long']],color=colors[j],lw=2,marker=['o','s'][j],label=algo)
 q.set(xticks=[0,150,300,600],xlabel='设定单向延迟 (ms)',ylabel='车位 RMSE (cm)',ylim=(0,13))
 q=axes[1,1]
 for z,k in enumerate(['raw','blend']):
  value=rms(runs[k,a][1]);xpos=z+(j-.5)*.34
  q.bar(xpos,value,.32,color=colors[j]);q.text(xpos,value+3,f'{value:.2f}',ha='center',color=colors[j])
q.set_xticks([0,1],['关闭补偿','开启补偿']);q.set_ylim(0,150);q.set_ylabel('车位 RMSE (cm)')
axes[1,0].legend(frameon=False);axes[1,0].set_title('开启补偿时的车位误差',loc='left');axes[1,1].set_title('300 ms 延迟下的补偿效果',loc='left')
for q in axes.flat:q.set_axisbelow(True);q.grid(axis='y',alpha=.2)
fig.text(.055,.03,'上排竖虚线表示移动障碍通过道路中心线的时刻。下排蓝色为传统控制，橙色为 PPO，每个点或柱对应一次 36 秒仿真。',fontsize=10)
for ext in ['png','svg']:fig.savefig(out/('三角编队实验.'+ext),dpi=190)
