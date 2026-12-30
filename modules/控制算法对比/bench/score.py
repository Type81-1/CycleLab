"""Score each Gazebo recording. Run from bicycle_ws using python bench/score.py."""
from pathlib import Path
import pandas as pd,numpy as np,sys,json
sys.path.append(str(Path.cwd()))
from ppo_road.world import layouts,elevation
from geometry import build
base=Path('bench')
out=base/'out'
out.mkdir(exist_ok=True)
cases=pd.read_csv(base/'cases.csv')
if len(cases)==144:cases=pd.concat([cases,pd.read_csv(base/'extra.csv')],ignore_index=True)
scenes=dict(right='右转圆',flat='平地直行',mixed='原布局',shift='换位布局',extra='居中布局',circle='圆形',s='S形',eight='八字形')
algos={'L':'传统','P':'PPO'}
def rms(x):return np.sqrt(np.mean(x**2))
def settled(t,bad):
    idx=np.flatnonzero(bad)
    if len(idx)==0:return 0.
    i=idx[-1]+1
    return t[i]-t[0] if i<len(t) and t[-1]-t[i]>=.50-1e-7 else np.nan
paths={k:build(k) for k in ('circle','s','eight','right')}
def read(k):return pd.read_csv(base/'raw'/(k+'.csv')).to_records(index=False)
def score(c):
    d=read(c.id)
    assert len(d)==100*c.seconds+1 and np.allclose(d.t,np.arange(len(d))*.01,rtol=0,atol=1e-7)
    for col in d.dtype.names:assert np.isfinite(d[col]).all(),(c.id,col)
    assert abs(d.y[0]-c.y0)<1e-6 and abs(d.ref[-1]-c.speed)<.001
    assert np.allclose(d.force,np.where((d.t>=5)&(d.t<5.15),c.force,0))
    roll=abs(np.degrees(d.roll));v=d.v-c.speed;steady=d.t>=3
    fall=roll.max()>=45
    Y=d.y*100
    r=dict(id=c.id,scene=c.scene,v=c.speed,F=abs(c.force),rep=c.rep,seed=c.seed,y0=c.y0*100,push=c.force,ctrl=c.controller,T=c.seconds,
           passed=not fall,roll=roll.max(),vrms=rms(v[steady]),vmax=max(abs(v[steady])),finish=d.x[-1],yend=Y[-1])
    if c.scene=='flat':
        window=d.t<5
        r.update(settle=settled(d.t[window],abs(v[window])>.02*c.speed),overshoot=max(0,v[window].max())*100/c.speed,
          peakY=max(abs(Y[d.t>=5])),peakR=max(roll[d.t>=5]),straightRMS=rms(Y[steady]))
        if c.force:
            mask=d.t>=5.15
            r.update(recovery=settled(d.t[mask],roll[mask]>.2),back=settled(d.t[mask],abs(Y[mask])>5))
        r['passed'] &= d.x[-1]>.8*c.speed*c.seconds and abs(Y[-1])<=5
    elif c.scene in paths:
        pts,lap=paths[c.scene]
        target=12+lap*(2 if c.scene=='s' else 1)
        assert np.all(np.diff(d.s)>=-.001) and np.diff(d.s).max()<.07
        assert max(abs(np.hypot(d.x-d.rx,d.y-d.ry)-abs(d.ey)))<.002
        r.update(track=rms(d.ey)*100,peakE=max(abs(d.ey))*100,completion=np.interp(target,d.s,d.t) if d.s[-1]>=target else np.nan)
        r['passed'] &= d.s[-1]>=target and r['peakE']<50
        if c.scene=='eight':
            idx=np.array([np.argmin(abs(d.s-12-u*lap)) for u in [0,.5,1]])
            r['passed'] &= max(np.hypot(d.x[idx]-12,d.y[idx]))<.5 and max(abs(d.epsi[idx]))<.2
    else:
        obs=layouts[c.scene]
        gaps=[]
        for x,y in obs:
            gaps.append(100*(np.hypot(np.maximum(abs(d.x-x)-.6,0),np.maximum(abs(d.y-y)-.55,0)).min()-.9))
        seen=np.flatnonzero(np.diff(d.seen)>0)+1
        assert d.ground[-1]>0 and (np.diff(d.contacts)>=0).all()
        r.update(gap=min(gaps),hits=int(d.contacts[-1]>0),seen=len(seen),plan='路径 '+ '/'.join('%+.2f'%z for z in d.offset[seen]),peakY=max(abs(Y)),pitch=max(abs(np.degrees(d.pitch))))
        r['passed'] &= r['hits']==0 and d.x[-1]>=120 and abs(Y[-1])<5 and r['peakY']<=210
    r['passed']=int(r['passed'])
    return r
labels=dict(id='实验编号',scene='场景',v='车速设定_m_s',F='侧推强度_N',rep='重复序号',seed='种子',y0='初始横移_cm',push='带符号推力_N',ctrl='控制器',T='时长_s',passed='通过_1是',roll='全程峰值横滚_deg',vrms='速度RMSE_m_s',vmax='速度绝对误差峰值_m_s',finish='终点X_m',yend='终点Y_cm',settle='速度调节时间_s',overshoot='起步超调_pct',peakY='横移峰值_cm',peakR='5秒后峰值横滚_deg',straightRMS='直行横移RMS_cm',recovery='横滚恢复_s',back='中线恢复_s',track='轨迹RMSE_cm',peakE='轨迹误差峰值_cm',completion='路线完成_s',gap='保守净距_cm',hits='发生碰撞_1是',seen='目标计数',plan='绕行目标_m',pitch='峰值俯仰_deg')
def save(df,name):
    a=df.copy()
    for k,mp in [('scene',scenes),('ctrl',algos)]:
        if k in a:a[k]=a[k].replace(mp)
    a.rename(columns=labels).to_csv(out/(name+'.csv'),encoding='utf-8-sig',index=False,float_format='%.7f')
def main():
    partial='--partial' in sys.argv
    completed={l.split()[1] for l in (base/'run.log').read_text().splitlines() if l.startswith('OK ')} if partial else set()
    runs=pd.DataFrame([score(c) for c in cases.itertuples() if not partial or c.id in completed])
    print(len(runs),runs.groupby(['scene','ctrl']).passed.agg(['sum','size']))
    if partial:return
    assert len(runs)==152 and runs.id.is_unique
    keys=['scene','v','F','rep','seed','push','y0']
    L,P=[runs[runs.ctrl==k].set_index(keys) for k in 'LP']
    assert L.index.equals(P.index) and len(L)==76
    metrics=[k for k in runs.columns if k not in keys+['ctrl','T','id','plan']]
    diff=(P[metrics]-L[metrics]).reset_index()
    diff['传统编号']=L.id.values;diff['PPO编号']=P.id.values
    save(diff,'03_配对差值_PPO减传统')
    save(runs,'02_逐次指标')
    rows=[]
    for (scene,v,F,ctrl),g in runs.groupby(['scene','v','F','ctrl'],sort=False):
        assert len(g)==4
        for k in metrics:
            x=g[k].dropna()
            if not len(x):continue
            rows.append(dict(scene=scene,v=v,F=F,ctrl=ctrl,指标=labels[k],有效数=len(x),均值=x.mean(),样本标准差=x.std(),最小值=x.min(),最大值=x.max()))
    save(pd.DataFrame(rows),'01_分工况统计')
    runs.to_csv(base/'scores.csv',index=False)
    print('failures',runs.loc[runs.passed==0,'id'].to_list())
if __name__=='__main__':main()
