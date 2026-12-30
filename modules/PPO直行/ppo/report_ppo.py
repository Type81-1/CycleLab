from metrics import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
font='/mnt/c/Windows/Fonts/msyh.ttc'
fm.fontManager.addfont(font)
plt.rcParams.update({'font.family':fm.FontProperties(fname=font).get_name(),'axes.unicode_minus':False,'font.size':10})
s,p,n,b,a=[read(k) for k in ['straight','longtest','reverse','initial','cutoff']]
assert np.array_equal(p[:500],a[:500])
w=np.loadtxt('long/policy.txt')
for d in [s,p,n]:
    assert abs(d.y[-1])<.01 and max(abs(d.roll))<.04 and min(d.v[d.t>=2])>3.9
    u=np.column_stack((d.roll,d.rate,d.steer,d.steer_rate,d.yaw,d.y))@w[:6]
    motor=w[6]*np.tanh(2*(d.ref-d.v))+w[7]*d.v
    assert np.max(abs(np.clip(u,-.53,.53)[::2]-d.command[::2]))<.0001
    assert np.max(abs(np.clip(motor,-12,12)[::2]-d.torque[::2]))<.001
    print(metrics(d))
print('disabled >45 deg',a.t[abs(a.roll)>np.pi/4][0])
fig,ax=plt.subplots(2,2,figsize=(12,7))
fig.subplots_adjust(left=.08,right=.965,top=.81,bottom=.11,wspace=.25,hspace=.48)
fig.text(.055,.925,'PPO 自行车    /    训练与 Gazebo 验证',fontsize=19,color='#173657',weight='bold')
fig.text(.055,.867,'上排为简化动力学模型的训练记录，下排为 Gazebo 实测。侧推从 5.00 s 持续至 5.15 s，力为 15 N。',color='#43617a',fontsize=11)
blue,green,red='#12609B','#008878','#c6572c'
for q in ax.ravel():
    q.spines[:].set_visible(False)
    q.grid(axis='y',color='#dee6ed')
    q.tick_params(length=0,pad=5,colors='#425769')
for q,path,title,color in zip(ax[0],['long/logs/steer.csv','logs/motor.csv'],['转向策略','驱动策略'],[blue,green]):
    r=np.loadtxt(path,delimiter=',',skiprows=1)[:,1]
    q.plot(r,color=color,alpha=.32)
    q.plot(np.arange(9,len(r)),np.convolve(r,np.ones(10)/10,'valid'),color=color,lw=2)
    q.set_xlabel('训练迭代（从 0 开始）')
    q.set_ylabel('每步平均奖励')
    q.set_title(title+' · 深色为 10 轮移动平均')
ax[0,0].axvline(71,color=red,ls='--')
ax[0,0].text(81,.22,'部署第 71 号检查点',color=red)
q=ax[1,0]
q.set_title('无扰动直行 · 前 6 秒')
q.plot(s.t,s.v,lw=2,color=blue,label='实测')
q.plot(s.t,s.ref,ls='--',color=red,label='给定')
q.set_xlim(0,6);q.set_xlabel('时间 (s)');q.set_ylabel('车速 (m/s)')
q.legend(frameon=False,loc='lower right')
q=ax[1,1]
q.set_title('相同侧推 · 保持驱动策略不变')
q.axvspan(5,5.15,color='#efbe68',alpha=.65)
for d,c,l in [(b,red,'初始转向策略'),(p,green,'PPO 训练后')]:
    q.plot(d.t,100*d.y,color=c,label=l,lw=2)
q.set_xlim(0,20);q.set_xlabel('时间 (s)');q.set_ylabel('横向位置 (cm)')
q.legend(frameon=False,loc='upper left')
fig.savefig('ppo_results.png',dpi=150)
