import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
font='/mnt/c/Windows/Fonts/msyh.ttc'
fm.fontManager.addfont(font)
plt.rcParams.update({'font.family':fm.FontProperties(fname=font).get_name(),'axes.unicode_minus':False,'font.size':10})
fig,axs=plt.subplots(1,3,figsize=(12,3.8))
fig.subplots_adjust(left=.058,right=.98,top=.75,bottom=.22,wspace=.32)
fig.text(.05,.89,'PPO 训练进程与两阶段验证',fontsize=16,color='#173653',weight='bold')
for a in axs:
    a.spines[:].set_visible(False)
    a.grid(axis='y',color='#dee6ed',zorder=0)
    a.tick_params(length=0,pad=5,colors='#425769')
for a,v,color,title in zip(axs[:2],['v5','v6'],['#166398','#008978'],['第一阶段 · 逐步增大曲率','第二阶段 · 校准后微调']):
    y=np.loadtxt(v+'/updates.csv',delimiter=',',skiprows=1)[:,1]
    a.plot(y,color=color,alpha=.35)
    a.plot(range(9,len(y)),np.convolve(y,np.ones(10)/10,'valid'),color=color,lw=2)
    a.set_title(title)
    a.set_ylabel('每步平均奖励')
    a.set_xlabel('迭代次数')
a=axs[-1]
for i,(folder,color) in enumerate([('v5','#166398'),('logs','#008978')]):
    r=[]
    for name in ['circle','s','eight']:
        y=np.genfromtxt(folder+'/'+name+'.csv',names=True,delimiter=',')['ey']
        r.append(100*np.sqrt(np.mean(y*y)))
    bars=a.bar(np.arange(3)+.35*(i-.5),r,.34,color=color,zorder=3)
    a.bar_label(bars,fmt='%.2f',fontsize=9)
a.set_xticks(range(3),['圆形','S 形','八字形'])
a.set_title('Gazebo 横向误差 RMS (cm)')
a.set_ylim(0,8.5)
fig.text(.05,.044,'深色曲线为 10 轮移动平均。两阶段奖励定义不同，蓝色和绿色柱分别对应微调前后。',color='#45647b')
fig.savefig('learning.png',dpi=145)
