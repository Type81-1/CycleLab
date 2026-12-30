from pathlib import Path
import numpy as np,pandas as pd,json,itertools
out=Path('convoy/report');out.mkdir(exist_ok=True)
R=Path('convoy/final')
names=dict(bend='弯道避障 A',mirror='弯道避障 B',flat='直道避障',u='180° 回转',s='连续 S 弯')
rows=[];passes=[];replay={};runs={}
for scene,title in names.items():
 for a,label in [('L','传统'),('P','PPO')]:
  prefix=f'{a}_{scene}_'
  obs=json.loads((R/(prefix+'.json')).read_text())
  route=np.loadtxt((R/prefix).read_text().splitlines()[-4000:])[:,:2]
  assert len(route)==4000
  ds=[pd.read_csv(R/(prefix+str(i)+'.csv')) for i in range(3)]
  l,b,c=ds;t=l.t
  for i,d in enumerate(ds):
   assert np.allclose(d.t,np.arange(3601)/100) and np.isfinite(d.values).all()
   assert np.max(abs(d.s-l.s+3*i-d.ex))<.001
   assert abs(np.hypot(d.x-d.rx,d.y-d.ry)-abs(d.ey)).max()<.00001
   assert d.ground.iloc[-1]>10000 and np.min(np.diff(d.s))>-.005 and np.max(np.diff(d.s))<.06
  eu=np.min([np.hypot(u.x-v.x,u.y-v.y) for u,v in itertools.combinations(ds,2)],axis=0)
  err=np.array([l.s-b.s-3,b.s-c.s-3]);lat=np.array([d.ey for d in ds])
  roll=max(abs(np.degrees(d.roll)).max() for d in ds)
  hits=sum(d.hits.iloc[-1] for d in ds);other=sum(d.other.iloc[-1] for d in ds)
  gaps=[]
  for k,(x,y,at) in enumerate(obs):
   first=np.where(l.seen>=k+1)[0]
   for i,d in enumerate(ds):
    dist=np.hypot(d.x-x,d.y-y)
    m=dist.argmin();gap=dist[m]-1.45;gaps.append(gap)
    assert abs(d.idx[m]*.05-10-at)<2
    passes.append([title,label,k+1,i,x,y,t.iloc[first[0]] if len(first) else -1,t.iloc[m],d.offset.iloc[m],gap*100])
  def rms(y):return 100*np.sqrt(np.mean(y*y))
  ok=(hits==other==0 and roll<30 and eu.min()>2 and err[:,500:].__abs__().max()<.25 and abs(lat).max()<.25 and c.idx.iloc[-1]>=2800 and l.seen.iloc[-1]==len(obs) and min(gaps,default=1)>0)
  rows.append([title,label,rms(err[:,500:]),abs(err[:,500:]).max()*100,rms(lat),abs(lat).max()*100,eu.min(),eu[500:].min(),roll,l.seen.iloc[-1],min(gaps,default=np.nan)*100,hits,other,c.idx.iloc[-1]*.05-10,int(ok)])
  runs[scene,a]=(ds,obs,route,err,eu)
  replay[title+'  /  '+label]=dict(obs=obs,path=route[::5].round(4).tolist(),cars=[d[['x','y','yaw','v','roll','s','ey','seen','idx']].values[::5].round(5).tolist() for d in ds])
df=pd.DataFrame(rows,columns='场景 控制器 间隔RMSE_cm 间隔峰值_cm 横向RMSE_cm 横向峰值_cm 全程最小中心距_m 5秒后最小中心距_m 横滚峰值_deg 发现障碍数 最小估算净距_cm 障碍接触计数 车间接触计数 末车基线进度_m 通过'.split())
print(df.round(3).to_string(index=False))
df.to_csv(out/'编队对比.csv',encoding='utf-8-sig',index=False,float_format='%.5f')
pd.DataFrame(passes,columns='场景 控制器 障碍序号 车号 障碍X_m 障碍Y_m 领车发现时刻_s 最近时刻_s 绕行目标_m 估算净距_cm'.split()).to_csv(out/'逐车避障.csv',encoding='utf-8-sig',index=False,float_format='%.5f')
if Path('convoy/player.html').exists():(out/'弯道编队回放.html').write_text(Path('convoy/player.html').read_text().replace('DATASET',json.dumps(replay,ensure_ascii=False,separators=(',',':'))))
assert len(passes)==54 and df['通过'].sum()==10
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/mnt/c/Windows/Fonts/msyh.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'svg.fonttype':'path','text.color':'#173750','axes.labelcolor':'#173750','axes.spines.top':False,'axes.spines.right':False,'axes.titlecolor':'#173750'})
fig=plt.figure(figsize=(12,8))
gs=fig.add_gridspec(3,2,height_ratios=[1,1,1.45],top=.84,bottom=.09,left=.08,right=.96,hspace=.65,wspace=.24)
fig.text(.05,.93,'三车纵队  /  弯道集体避障',fontsize=21,weight='bold')
fig.text(.05,.88,'目标速度 4 m/s  ·  红色为仿真路障，灰色虚线为原中心线，蓝线为传统控制领车，橙线为 PPO 领车。轨迹接近时会重叠。',fontsize=11)
colors=['#145e9d','#ce572a']
for i,k in enumerate(['bend','mirror']):
 q=fig.add_subplot(gs[i,:]);ds,obs,pts,_,_=runs[k,'L']
 q.plot(*pts.T,ls='--',color='#90a1b2')
 for j,a in enumerate('LP'):
  l=runs[k,a][0][0];q.plot(l.x,l.y,lw=2,ls=['-','--'][j],color=colors[j])
 for x,y,_ in obs:q.add_patch(plt.Circle((x,y),.55,color='#d53f4a',zorder=5))
 q.set_xlim(-1,132);q.set_ylim(-2,12);q.set_aspect('equal',adjustable='box');q.set_title(names[k]+'    /    平面坐标 (m)',loc='left',fontsize=11)
 q.grid(alpha=.18)
for j,a in enumerate('LP'):
 q=fig.add_subplot(gs[2,j]);ds,obs,pts,e,eu=runs['bend',a]
 for i,lab in enumerate(['领车与跟车 1','跟车 1 与跟车 2']):
  q.plot(t,100*e[i],label=lab,color=['#1263a2','#00846e'][i],lw=1.6)
 for x,y,_ in obs:
  times=[t.iloc[np.argmin(np.hypot(d.x-x,d.y-y))] for d in ds]
  q.axvspan(min(times),max(times),color='#edc27d',alpha=.32)
 q.set(xlim=(5,36),ylim=(-2.7,2.7),xlabel='时间 (s)',ylabel='相邻弧长间隔减 3 m (cm)')
 q.set_title('布局 A    /    '+['传统控制','PPO'][j],fontsize=11,loc='left')
 q.grid(alpha=.18);q.legend(ncol=2,fontsize=9,frameon=False,loc='lower right')
fig.text(.08,.018,'下排从第 5 秒开始，阴影从领车最接近路障时开始，到末车最接近同一路障时结束。',fontsize=10)
for ext in ['png','svg']:fig.savefig(out/('弯道避障.'+ext),dpi=220)
