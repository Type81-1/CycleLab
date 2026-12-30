from pathlib import Path
import numpy as np,pandas as pd,json,itertools
out=Path('fleet/report');out.mkdir(exist_ok=True)
rows=[]; replay={}
for f in sorted(Path('fleet/final').glob('*_0.csv')):
 a,v,F,_=f.stem.split('_')
 data=[pd.read_csv(f.with_name(f.name[:-5]+str(i)+'.csv')) for i in range(3)]
 l,b,c=data;t=l.t
 for i,d in enumerate(data):
  assert np.allclose(d.t,np.arange(3601)/100) and np.isfinite(d.values).all()
  assert np.allclose(d.force,np.where((t>=14)&(t<14.15)&(i==1),float(F),0))
  assert np.max(abs(d.x-l.x-d.dx-d.ex))<.0011
  assert np.max(abs(d.y-(l.y if i else 0)-d.dy-d.ey))<.0001
 gaps=np.min([np.hypot(u.x-w.x,u.y-w.y) for u,w in itertools.combinations(data,2)],axis=0)
 err=np.array([np.hypot(d.ex,d.ey) for d in (b,c)])
 roll=max(abs(np.degrees(d.roll)).max() for d in data)
 bad=np.flatnonzero((t>=14.15)&(t<20)&(err.max(axis=0)>.05))
 reset=max(1415,bad[-1]+1 if len(bad) else 0)
 name=('传统控制' if a=='L' else 'PPO')+f' · {v} m/s · {F} N'
 rows.append([name,np.sqrt((err[:,300:]**2).mean())*100,err[:,1300:1400].max()*100,err[:,1415:2000].max()*100,(reset-1415)/100 if reset<=1950 else np.nan,roll,gaps.min(),gaps[300:].min(),err[:,-100:].max()*100,abs(b.ey[500:1300]).max()*100,abs(c.ey[500:1300]).max()*100])
 replay[name]=[d[['x','y','yaw','v','roll','dx','dy','ex','ey','force']].values[::5].round(5).tolist() for d in data]
df=pd.DataFrame(rows,columns='方案 3秒后相对位置RMSE_cm 三角初段峰值_cm 撤力后至收队前峰值_cm 恢复_s 峰值横滚_deg 最小中心距_m 3秒后最小中心距_m 末秒峰值_cm 展开左横偏_cm 展开右横偏_cm'.split())
print(df.round(3).to_string(index=False))
df.to_csv(out/'编队指标.csv',index=False,encoding='utf-8-sig',float_format='%.5f')
tmpl=Path('fleet/player.html')
if tmpl.exists():(out/'三车编队回放.html').write_text(tmpl.read_text().replace('DATASET',json.dumps(replay,ensure_ascii=False,separators=(',',':'))))
assert len(df)==6 and df.notna().all().all()
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/mnt/c/Windows/Fonts/msyh.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'svg.fonttype':'path','text.color':'#153854','axes.labelcolor':'#153854','axes.spines.top':False,'axes.spines.right':False})
fig,ax=plt.subplots(2,2,figsize=(12,6.5),sharex=True)
fig.subplots_adjust(top=.8,hspace=.25,wspace=.19,bottom=.12,left=.08,right=.97)
fig.text(.05,.92,'三车编队  /  从纵队展开，受扰后收回',fontsize=19)
fig.text(.05,.86,'基准车速 4 m/s    ·    14 s 时左跟车受到 20 N 侧推    ·    蓝色为左跟车，绿色为右跟车，虚线为目标',fontsize=11)
for j,a in enumerate('LP'):
 l,b,c=[pd.read_csv(f'fleet/final/{a}_4_20_{i}.csv') for i in range(3)]
 for q in ax[:,j]:
  q.grid(axis='y',alpha=.2);q.axvspan(14,14.15,color='#df682c');q.set_xticks([0,5,10,14,20,25,29,36]);q.set_xlim(0,36)
 for d,col in zip((b,c),('#1262ab','#008567')):
  ax[0,j].plot(t,d.y-l.y,color=col,lw=2)
  ax[0,j].plot(t,d.dy,'--',color='#748294',lw=1.3)
  ax[1,j].plot(t,100*np.hypot(d.ex,d.ey),color=col,lw=1.8)
 ax[0,j].set_title(['LQR + PID','PPO'][j])
 ax[0,j].set_ylim(-2.1,2.1)
 ax[1,j].set_ylim(0,43);ax[1,j].set_xlabel('仿真时间 (s)')
ax[0,0].set_ylabel('相对领车的横向位置 (m)');ax[1,0].set_ylabel('二维车位误差 (cm)')
for ext in ['png','svg']:fig.savefig(out/('编队响应.'+ext),dpi=220)
