import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
font='/mnt/c/Windows/Fonts/msyh.ttc'
fm.fontManager.addfont(font)
plt.rcParams.update({'font.family':fm.FontProperties(fname=font).get_name(),'axes.unicode_minus':False,'font.size':11})
def read(name):return np.genfromtxt('results/'+name+'.csv',delimiter=',',names=True).view(np.recarray)
for name in ['straight','push','slow','fast','ablation']:
    d=read(name)
    assert np.isfinite(d.view(float)).all()
    roll=np.abs(np.degrees(d.roll))
    v=d.ref.max()
    print(name,'distance',d.x[-1],'peak speed',max(d.v),'peak roll',roll.max(),'peak y',max(abs(d.y)),'last5 speed',d.v[d.t>=d.t[-1]-5].mean())
    if name=='ablation':
        print('fall',d.t[roll>45][0])
        continue
    assert max(roll)<5 and max(abs(d.y))<.4 and max(abs(d.v[d.t>10]-v))<.03
    print('settled 2%',d.t[np.where(abs(d.v-v)>.02*v)[0][-1]+1])
    if max(roll)>.2:print('recovery after force',d.t[np.where(roll>.2)[0][-1]+1]-5.15)
s,p,a=map(read,['straight','push','ablation'])
assert np.array_equal(p[:500],a[:500])
fig,axs=plt.subplots(3,1,figsize=(10,7.4))
fig.subplots_adjust(left=.12,right=.96,top=.85,bottom=.1,hspace=.5)
fig.text(.075,.932,'单轨两轮车   /   直行与侧向扰动测试',fontsize=19,weight='bold',color='#153551')
fig.text(.075,.886,'Gazebo 11     ·     目标速度 4 m/s     ·     5.00 至 5.15 秒向车架施加 15 N 侧向力',color='#566979')
blue,green,red='#12609B','#008878','#bf5227'
for ax,label in zip(axs,['速度 (m/s)','横滚角 (°)','横向偏移 (cm)']):
    ax.spines[:].set_visible(False)
    ax.grid(axis='y',color='#dee6ed')
    ax.tick_params(length=0,pad=5,colors='#425769')
    ax.set_ylabel(label)
    ax.set_xlim(0,20)
    ax.set_xticks(range(0,21,2))
    ax.axvspan(5,5.15,color='#efbe68',alpha=.46)
axs[0].plot(p.t,p.v,color=blue,lw=2,label='实测车速')
axs[0].plot(p.t,p.ref,'--',color=red,label='斜坡给定')
axs[0].set_ylim(-.15,5)
axs[0].legend(loc='lower right',frameon=False,ncol=2)
axs[1].plot(p.t,np.degrees(p.roll),color=green,lw=2,label='开启 LQR')
end=np.where(abs(np.degrees(a.roll))>2)[0][0]+1
axs[1].plot(a.t[500:end],np.degrees(a.roll[500:end]),color=red,lw=2,ls='--',label='第 5 秒关闭 LQR')
axs[1].set_ylim(-2.1,2.1)
axs[1].legend(loc='upper right',frameon=False,ncol=2)
axs[1].text(6,-1.55,'关闭后横滚角很快超过 45°，曲线截断',color=red,fontsize=10)
axs[2].plot(s.t,s.y*100,'--',color='#85929c',label='无扰动')
axs[2].plot(p.t,p.y*100,color=blue,lw=2,label='有扰动')
axs[2].legend(loc='upper right',frameon=False,ncol=2)
axs[2].set_xlabel('仿真时间 (s)')
fig.savefig('results/response.png',dpi=155)
