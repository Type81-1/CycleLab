from world import elevation,layouts
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib import font_manager as fm
font='/mnt/c/Windows/Fonts/msyh.ttc'
fm.fontManager.addfont(font)
plt.rcParams.update({'font.family':fm.FontProperties(fname=font).get_name(),'axes.unicode_minus':False,'font.size':10})
def read(name):
    d=np.genfromtxt('logs/'+name+'.csv',delimiter=',',names=True).view(np.recarray)
    assert np.isfinite(d.view(float)).all()
    return d
crash=read('crash')
print('Control first contact',crash.t[crash.contacts>0][0])
fig,axs=plt.subplots(5,1,figsize=(11,9),sharex=True,gridspec_kw={'height_ratios':[1,1.4,1.4,1,1]})
fig.subplots_adjust(left=.115,right=.96,top=.87,bottom=.08,hspace=.32)
fig.text(.065,.936,'PPO 坡道行驶与自主避障',fontsize=19,weight='bold',color='#143451')
fig.text(.065,.895,'Gazebo 11    /    目标速度 4 m/s    /    橙色方块为实体障碍物，圆点为首次检测位置    /    横纵轴比例不同',color='#415f77')
blue,green,orange='#195b96','#008378','#db6027'
for a in axs:
    a.spines[:].set_visible(False)
    a.set_xticks(range(0,125,10));a.set_xlim(0,124)
    a.grid(color='#dee6ed',lw=.6)
    a.tick_params(length=0,pad=5,colors='#44586d')
x=np.arange(-1,130)
z=np.array([elevation(i) for i in x])
axs[0].fill_between(x,0,z,color='#d4e5ec')
axs[0].plot(x,z,color='#537891',label='路面')
axs[0].set_ylabel('高度 (m)')
for j,name in enumerate(['mixed','shift','empty']):
    d=read(name)
    obs=layouts[name]
    detections=np.flatnonzero(np.diff(d.seen)>0)+1
    assert len(detections)==len(obs)
    assert d.t[-1]==32 and d.x[-1]>120 and d.contacts[-1]==0 and d.ground[-1]>1000
    assert max(abs(d.roll))<.3 and max(abs(d.y))<2 and abs(d.y[-1])<.05
    zerr=d.z-.61-np.interp(d.x,x,z)
    assert max(abs(zerr))<.05
    v=d.v[d.t>3]
    assert max(abs(v-4))<.25
    print(name,'x end',d.x[-1],'final y',d.y[-1],'peak roll',np.degrees(max(abs(d.roll))),'peak pitch',np.degrees(max(abs(d.pitch))),'speed',v.min(),v.max(),'peak error',max(abs(d.ey)),'height error',max(abs(zerr)),'contacts',d.contacts[-1])
    if j==2:
        assert max(abs(d.y))<.1
        continue
    if j==0:
        axs[0].plot(d.x,d.z,color=blue,label='车架中心')
        axs[0].legend(loc='upper right',ncol=2,frameon=False,fontsize=9)
    a=axs[j+1]
    a.set_ylim(-2.4,2.4)
    a.set_ylabel(['原布局','换位后'][j]+'\n横向位置 (m)')
    a.plot(d.x,d.target,color='#a0b6c3',lw=3.5)
    a.plot(d.x,d.y,color=[blue,green][j],lw=1.6)
    a.scatter(d.x[detections],d.y[detections],color=[blue,green][j],s=30,zorder=5)
    for (cx,cy),i in zip(obs,detections):
        a.add_patch(Rectangle((cx-.6,cy-.55),1.2,1.1,color=orange,zorder=4))
        # A conservative 0.90 m radius bounds the complete simulated bicycle.
        gap=np.hypot(np.maximum(abs(d.x-cx)-.6,0),np.maximum(abs(d.y-cy)-.55,0))-.9
        assert gap.min()>.1 and d.offset[i]*cy<0 and d.x[i]<cx-13
        print('block',cx,'detect x',d.x[i],'offset',d.offset[i],'sample clearance lower bound',gap.min())
    label=['原布局','换位后'][j]
    axs[3].plot(d.x,np.degrees(d.roll),color=[blue,green][j],label=label)
    if j==0:
        other=read('no_grade')
        assert other.t[-1]==32 and other.contacts[-1]==0
        for data,color,label in [(other,'#c56334','关闭坡度补偿'),(d,blue,'开启坡度补偿')]:
            mask=data.t>3
            print(label,'speed RMSE',np.sqrt(np.mean((data.v[mask]-4)**2)), 'peak',max(abs(data.v[mask]-4)))
            axs[4].plot(data.x[mask],data.v[mask],color=color,label=label,lw=1)
        axs[4].legend(loc='upper right',fontsize=8,frameon=False,ncol=2)
        axs[4].set_ylim(3.86,4.19)
axs[3].set_ylabel('横滚角 (°)')
axs[3].legend(loc='upper right',ncol=2,fontsize=9,frameon=False)
axs[4].set_ylabel('车速 (m/s)\n起步 3 s 后')
axs[4].set_xlabel('纵向位置 (m)')
fig.savefig('terrain.png',dpi=150)

e=read("extra")
assert e.t[-1]==32 and e.contacts[-1]==0 and e.seen[-1]==3 and e.x[-1]>120
print("extra",e.x[-1],e.y[-1],max(abs(np.degrees(e.roll))),e.offset[np.where(np.diff(e.seen)>0)[0]+1])
for cx,cy in layouts["extra"]:
    gap=np.hypot(np.maximum(abs(e.x-cx)-.6,0),np.maximum(abs(e.y-cy)-.55,0))-.9
    assert gap.min()>0
    print(cx,gap.min())
weights=np.loadtxt("base.txt")
for name in ["mixed","shift","empty","extra","no_grade"]:
    d=read(name)
    grade=0 if name=="no_grade" else np.loadtxt("trained/weights.txt")[0]
    u=np.column_stack((d.roll,d.rate,d.steer,d.steer_rate,d.epsi,d.ey))@weights[:6]+d.residual
    tau=weights[6]*np.tanh(2*(d.ref-d.v))+weights[7]*d.v+grade*np.sin(d.pitch)
    assert max(abs(np.clip(u,-.53,.53)[::2]-d.command[::2]))<.0001
    assert max(abs(np.clip(tau,-12,12)[::2]-d.torque[::2]))<.001
print("command verification passed")
