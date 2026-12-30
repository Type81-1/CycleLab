from geometry import build,inputs
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from scipy.spatial import cKDTree
from scipy.interpolate import CubicSpline
font='/mnt/c/Windows/Fonts/msyh.ttc'
fm.fontManager.addfont(font)
plt.rcParams.update({'font.family':fm.FontProperties(fname=font).get_name(),'axes.unicode_minus':False,'font.size':10})
fig,ax=plt.subplots(3,3,figsize=(13,8.2),gridspec_kw={'height_ratios':[2.2,1,1]})
fig.subplots_adjust(left=.065,right=.975,top=.84,bottom=.09,wspace=.26,hspace=.43)
fig.text(.05,.935,'PPO 自主转弯与轨迹跟踪',fontsize=20,weight='bold',color='#183752')
fig.text(.05,.89,'Gazebo 11    /    目标速度 4 m/s    /    前 12 m 直线加速，之后进入弯道    /    误差按完整仿真统计',color='#48657a',fontsize=11)
for j,(name,title,n,secs) in enumerate([('circle','圆形',1,21),('s','S 形',2,24),('eight','八字形',1,35)]):
    d=np.genfromtxt('logs/'+name+'.csv',delimiter=',',names=True).view(np.recarray)
    path,lap=build(name)
    coeff=np.loadtxt('weights.txt')
    straight=np.loadtxt('straight.txt')
    raw=(inputs(path[:,3],.02)@coeff)
    assert max(abs(np.interp(d.s,np.arange(len(raw))*.02,raw)-d.residual))<.001
    calc=np.column_stack((d.roll,d.rate,d.steer,d.steer_rate,d.epsi,d.ey))@straight[:6]+d.residual
    assert max(abs(np.clip(calc,-.53,.53)[::2]-d.command[::2]))<.0001
    end=12+n*lap
    assert d.t[-1]==secs and np.all(np.isfinite(d.view(float)))
    assert np.all(np.diff(d.s)>=-.001) and np.max(np.diff(d.s))<.06 and d.s[-1]>end
    assert np.max(abs(d.roll))<.5 and max(abs(d.v[d.t>3]-4))<.05
    # Verify logged positions against a dense independent nearest-point search.
    f=CubicSpline(np.arange(len(path))*.02,path[:,:2])
    dist,_=cKDTree(f(np.arange(0,139,.001))).query(np.c_[d.x,d.y])
    assert max(dist)<.1
    # Branch-aware verification independent of the plugin's progress estimate.
    dense=f(np.arange(0,139,.001))
    idx=0
    for px,py,ey,progress in zip(d.x,d.y,d.ey,d.s):
        lo=max(0,idx-5)
        near=dense[lo:idx+90]
        ds=(near[:,0]-px)**2+(near[:,1]-py)**2
        idx=lo+np.argmin(ds)
        assert abs(np.sqrt(ds.min())-abs(ey))<.001 and abs(idx*.001-progress)<.002
    if name=='eight':
        for part in [0,.5,1]:
            i=np.argmin(abs(d.s-(12+part*lap)))
            print('crossing',d.t[i],d.x[i],d.y[i],np.degrees(d.yaw[i]))
            assert np.hypot(d.x[i]-12,d.y[i])<.1 and abs(d.epsi[i])<.05
    err=100*d.ey
    rms=np.mean(err**2)**.5
    print(name,'lap m',lap,'completion t',np.interp(end,d.s,d.t),'rms cm',rms,'peak cm',max(abs(err)),'roll deg',max(abs(np.degrees(d.roll))),'v',min(d.v[d.t>3]),max(d.v[d.t>3]))
    a,b,c=ax[:,j]
    # Rotate both curves equally to display the path in its own axes.
    angle=[0,np.arctan(np.pi/6),np.pi/4][j]
    z=(d.x-12+1j*d.y)*np.exp(1j*angle)
    r=(path[:,0]-12+1j*path[:,1])*np.exp(1j*angle)
    r=r[:int(d.s[-1]/.02)+1]
    a.plot(r.real,r.imag,lw=4.6,color='#a8c6dc',label='参考线')
    a.plot(z.real,z.imag,lw=1.5,color='#004a80',ls='--',label='实测轨迹')
    a.scatter(z.real[0],z.imag[0],color='#ec7726',s=26,zorder=4,label='起点')
    a.set_aspect('equal',adjustable='datalim')
    a.set_title(title+'   /   '+str(secs)+' s',weight='bold',fontsize=13,color='#173653')
    a.grid(color='#eaf0f4')
    b.set_title(f'横向误差 RMS  {rms:.2f} cm',fontsize=11)
    b.plot(d.t,err,color='#007f79',lw=1.6)
    b.set_ylim(-3.2,3.2)
    c.plot(d.t,np.degrees(d.roll),color='#bd552a',lw=1.6)
    c.set_ylim(-25,25)
    c.set_xlabel('时间 (s)')
    for sub in [b,c]:
        sub.set_xlim(0,secs)
        sub.grid(axis='y',color='#dbe5ed')
        sub.axvspan(0,np.interp(12,d.s,d.t),color='#e9f0f5',alpha=.55)
    for sub in [a,b,c]:
        sub.spines[:].set_visible(False)
        sub.tick_params(length=0,pad=4,colors='#48657a')
ax[0,0].set_ylabel('位置 (m)')
ax[1,0].set_ylabel('横向误差 (cm)')
ax[2,0].set_ylabel('横滚角 (°)')
fig.legend(*ax[0,0].get_legend_handles_labels(),loc='upper right',bbox_to_anchor=(.97,.97),ncol=3,frameon=False)
fig.savefig('tracking.png',dpi=155)
