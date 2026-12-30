from score import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D
from functools import lru_cache
for fn in ('msyh','msyhbd'):fm.fontManager.addfont('/mnt/c/Windows/Fonts/'+fn+'.ttc')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10,'axes.titleweight':'bold','axes.titlecolor':'#203954','text.color':'#203954','axes.labelcolor':'#324960','svg.fonttype':'path','savefig.facecolor':'white'})
colors=['#145EA0','#C84F22'];names=['传统控制','PPO'];mute='#50667c'
def page(num,title,note,nr=2,nc=3,h=6.5):
    f,a=plt.subplots(nr,nc,squeeze=False,figsize=(12,h))
    f.subplots_adjust(left=.077,right=.976,top=1-1.32/h,bottom=.75/h,hspace=.55,wspace=.3)
    f.text(.047,1-.46/h,title,color='#122f49',fontsize=18,weight='bold')
    f.text(.047,1-.82/h,note,color=mute,fontsize=10.1)
    f.legend(handles=[Line2D([0],[0],color=c,lw=2.6,label=n,ls=style) for c,n,style in zip(colors,names,['-','--'])],loc='upper right',bbox_to_anchor=(.98,1-.18/h),ncol=2,frameon=False)
    for q in a.flat:
        q.spines[:].set_visible(False)
        q.grid(axis='y',color='#dce5ec',lw=.7)
        q.set_axisbelow(True);q.tick_params(length=0,pad=5,colors=mute,labelsize=9)
    return f,a
def save(f,num):
    for ext in ['png','svg']:
        folder=out/ext.upper();folder.mkdir(exist_ok=True)
        f.savefig(folder/(num+'.'+ext),dpi=260)
    plt.close(f)
@lru_cache(None)
def data(scene,v,F,rep,ctrl):return read(f'{scene}_{v}_{F:02}_{rep}_{ctrl}')
def line(q,j,x,y,**kw):
    q.plot(x,y,color=colors[j],lw=1.9,ls=['-','--'][j],**kw)
def bars(q,D,groups,metric,lab,unit,scale=1,digits=2):
    x=np.arange(len(groups))
    for j,c in enumerate('LP'):
        groups2=[D[(D.ctrl==c)&(D[lab]==g)][metric].dropna()*scale for g in groups]
        y=np.array([a.mean() for a in groups2]);er=[a.std() for a in groups2]
        b=q.bar(x+(j-.5)*.36,y,.33,color=colors[j],yerr=er,capsize=2,error_kw={'lw':.9,'ecolor':'#243d52'})
        for p,e in zip(b,er):
            q.annotate(f'{p.get_height():.{digits}f}',(p.get_x()+.165,p.get_height()+e),xytext=(0,4),textcoords='offset points',ha='center',fontsize=8.3,color=colors[j])
    q.set_ylim(0,q.get_ylim()[1]*1.22)
    q.set_xticks(x,[scenes.get(g,str(g)) for g in groups])
    q.set_title(unit,pad=8,fontsize=11)
def plot(D):
    flat=D[D.scene=='flat'];zero=flat[flat.F==0];push=flat[flat.F>0]
    f,a=page(1,'01    平地起步与稳速','无侧推，每个设定速度各重复 4 次。上排为平均车速与斜坡给定（灰色点线），下排为均值和样本标准差。')
    for k,v in enumerate([3,4,5]):
        q=a[0,k]
        d=data('flat',v,0,1,'L')
        q.plot(d.t,d.ref,color='#8899a8',ls=':',lw=1.6)
        for j,c in enumerate('LP'):
            line(q,j,d.t,np.mean([data('flat',v,0,i,c).v for i in range(1,5)],axis=0))
        q.set(xlim=(0,4),ylim=(0,5.5),xlabel='时间 (s)',title=f'目标速度 {v} m/s')
    a[0,0].set_ylabel('车速 (m/s)')
    for q,m,l,s in zip(a[1],['settle','vrms','straightRMS'],['速度调节时间 (s)','3 秒后速度 RMSE (mm/s)','3 秒后横移 RMS (mm)'],[1,1000,10]):
        bars(q,zero,[3,4,5],m,'v',l,s);q.set_xlabel('目标速度 (m/s)')
    save(f,'01_起步与稳速')
    f,a=page(2,'02    侧推强度与恢复能力','第 5 秒施加 0.15 s 侧推，左右各两次。点为 4 次均值，竖线为样本标准差。恢复时间从侧推结束起算。',3,3,8.9)
    for col,v in enumerate([3,4,5]):
        for row,(m,u) in enumerate([('peakR','峰值横滚角 (°)'),('peakY','最大横移 (cm)'),('recovery','横滚恢复时间 (s)')]):
            q=a[row,col]
            for j,c in enumerate('LP'):
                s=push[(push.ctrl==c)&(push.v==v)].groupby('F')[m]
                q.errorbar([10,20,30],s.mean(),yerr=s.std(),capsize=4,marker=['o','s'][j],ls=['-','--'][j],color=colors[j],lw=1.8)
            q.set(xticks=[10,20,30],xlim=(8,32),ylim=(0,[4.2,31,6.5][row]))
            if row==0:q.set_title(f'{v} m/s')
            if row==2:q.set_xlabel('侧推强度 (N)')
            if col==0:q.set_ylabel(u)
    save(f,'02_抗扰动矩阵')
    f,a=page(3,'03    同一次侧推下的车身与路线响应','4 m/s，+20 N，第 1 对试验。浅色带标出施力时段，横滚角图的灰色虚线标出 ±0.2° 恢复范围。',2,1,6.4)
    for j,c in enumerate('LP'):
        d=data('flat',4,20,1,c)
        line(a[0,0],j,d.t,np.degrees(d.roll));line(a[1,0],j,d.t,d.y*100)
    for x in [.2,-.2]:a[0,0].axhline(x,ls=':',color=mute,lw=1)
    for q,l in zip(a[:,0],['横滚角 (°)','横向位置 (cm)']):
        q.axvspan(5,5.15,color='#F7DE9F',alpha=.6);q.set(xlim=(4,16),ylabel=l)
    a[1,0].set_xlabel('仿真时间 (s)');save(f,'03_侧推响应')
    curves=['circle','s','eight']
    f,a=page(4,'04    转弯与连续变向','目标速度 4 m/s。上排为第 1 对试验的有符号跟踪误差，下排加入未参与训练的右转圆，误差线为样本标准差。')
    for k,scene in enumerate(curves):
        q=a[0,k]
        for j,c in enumerate('LP'):
            d=data(scene,4,0,1,c);line(q,j,d.t,d.ey*100)
        q.set(title=scenes[scene],xlim=(0,d.t[-1]),xlabel='时间 (s)')
    a[0,0].set_ylabel('法向误差 (cm)')
    for q,m,l in zip(a[1],['track','peakE','roll'],['轨迹 RMSE (cm)','最大绝对误差 (cm)','最大绝对横滚角 (°)']):bars(q,D,curves+['right'],m,'scene',l,digits=1 if m=='roll' else 2)
    save(f,'04_轨迹跟踪')
    hills=['mixed','shift','extra']
    f,a=page(5,'05    起伏路面与三种障碍布局','曲线为第 1 对试验。方块表示路障，横纵轴比例不同。下排统计 4 次重复的均值与样本标准差。',4,3,9.4)
    grid=a[0,0].get_gridspec()
    for k,scene in enumerate(hills):
        for b in a[k]:b.remove()
        q=f.add_subplot(grid[k,:]);q.spines[:].set_visible(False);q.tick_params(length=0,colors=mute,labelsize=9)
        q.axhline(0,color='#d4e0e8')
        for j,c in enumerate('LP'):
            d=data(scene,4,0,1,c);line(q,j,d.x,d.y)
        for x,y in layouts[scene]:q.add_patch(Rectangle((x-.6,y-.55),1.2,1.1,color='#253D53'))
        q.set(xlim=(0,124),ylim=(-2.3,2.3),ylabel=scenes[scene]+'\n横移 (m)',xticks=range(0,121,10))
        if k==2:q.set_xlabel('纵向位置 (m)')
    for q,m,l,s in zip(a[3],['gap','roll','vrms'],['保守净距 (cm)','最大绝对横滚角 (°)','3 秒后速度 RMSE (mm/s)'],[1,1,1000]):
        bars(q,D,hills,m,'scene',l,s,1 if m=='gap' else 2)
    save(f,'05_地形与避障')
if __name__=='__main__':plot(pd.read_csv(base/'scores.csv'))
