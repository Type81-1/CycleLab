import json,os,csv,math,gzip,base64,sys
from pathlib import Path
from math import *
D=Path(__file__).resolve().parent
root=Path.home()/'bicycle_ws'
os.chdir(root)
def read(p):return list(csv.DictReader(open(p,encoding='utf-8-sig')))
def js(x):return json.dumps(x,separators=(',',':'),ensure_ascii=False,allow_nan=False)
def pack(x):return base64.b64encode(gzip.compress(js(x).encode(),compresslevel=3)).decode()
def catalog():
 rows=[]
 def add(g,n,a,k,pre,s=36,opt='标准工况',seed=17,y=0):
  rows.append(dict(id=len(rows),g=g,n=n,a=a,k=k,pre=pre,T=int(s),opt=opt,seed=int(seed),y=float(y)))
 names=dict(circle='圆形轨迹',s='连续 S 弯',eight='八字交叉',right='右转圆环',mixed='起伏坡道 · 原布局',shift='起伏坡道 · 换位',extra='起伏坡道 · 居中')
 for r in read('bench/cases.csv'):
  k=r['scene'];a=r['controller']
  n=names.get(k,('直线稳速' if int(r['force'])==0 else '侧推恢复')+' · '+r['speed']+' m/s'+(' · '+str(abs(int(r['force'])))+' N' if int(r['force']) else ''))
  add('bench',n,a,k,'bench/raw/'+r['id'],r['seconds'],'第 '+r['rep']+' 次 · 种子 '+r['seed'],r['seed'],r['y0'])
 for n,k,l,p,t in [('长程直行','flat','results/straight','ppo/logs/straight',30),('侧推 15 N','flat','results/push','ppo/logs/demo',20),('第 5 秒关闭转向','flat','results/ablation','ppo/logs/cutoff',10),('起伏坡道 · 无障碍','empty','results/empty','ppo_road/logs/empty',32),('关闭避障','crash','results/crash','ppo_road/logs/crash',9)]:
  for a,pre in zip('LP',[l,p]):add('control',n,a,k,pre,t)
 for a in 'LP':
  for v,F in [('4','20'),('3.5','-15'),('4.5','25')]:add('fleet',f'纵队 ⇄ 三角 · {v} m/s · {F} N',a,'line',f'fleet/final/{a}_{v}_{F}_',36)
  for k,n in dict(bend='弯道避障 A',mirror='弯道避障 B',flat='直道避障',u='180° 回转',s='连续 S 弯').items():add('convoy',n,a,k,f'convoy/final/{a}_{k}_')
  for k,n in dict(blend='S 弯横穿 · 300 ms',u='180° 回转',s='连续 S 弯',flat='直道横穿',sync='S 弯横穿 · 0 ms',short='S 弯横穿 · 150 ms',long='S 弯横穿 · 600 ms',raw='300 ms · 关闭补偿').items():add('triangle',n,a,k,f'triangle/results/{a}_{k}_')
 for k,n in dict(mixed='丢包与抖动',stress='连续断联',loss='随机丢包',jitter='网络抖动',clean='固定延迟').items():
  for seed in ([17] if k=='clean' else [17,41,73]):
   for a in 'LPM':add('swarm',n,a,k,f'swarm/results/{a}_{k}-{seed}_',36,'种子 '+str(seed),seed)
 for n,k,a,pre,t in [('起步关闭平衡','flat','L','results/off',10),('低速反向侧推 · 3 m/s','flat','L','results/slow',20),('高速侧推 · 5 m/s','flat','L','results/fast',20),('反向侧推 · 4 m/s','flat','P','ppo/logs/reverse',20),('圆形 · 关闭转弯残差','circle','P','ppo_turn/logs/circle_zero',21),('坡道 · 关闭坡度补偿','mixed','P','ppo_road/logs/no_grade',32)]:
  add('control',n,a,k,pre,t)
 return rows
def single(r):return r['g'] in ('bench','control')
def files(r,pre):return [Path(pre+i+'.csv') for i in ([''] if single(r) else ['0','1','2'])]
layouts={'mixed':[(24,.22),(55,-.24),(89,.18)],'shift':[(20,-.3),(50,.3),(82,-.14)],'extra':[(23,0),(53,.48),(86,-.41)]}
def coords(r):
 g,k,pre=r['g'],r['k'],r['pre'];obs=[];road=[]
 if g in ('convoy','triangle','swarm'):
  road=[[float(q) for q in z.split()[:2]] for z in Path(pre).read_text().splitlines()[-4000::10]]
  obs=json.loads(Path(pre+'.json').read_text())
 elif g in ('bench','control') and k in ('circle','s','right','eight'):
  road=[[float(q) for q in z.split()[:2]] for z in Path('bench/'+k+'L.path').read_text().splitlines()[::20]]
 else:
  road=[[i,0] for i in range(-18,186)]
  obs=layouts.get('mixed' if k=='crash' else k,[])
 return road,obs
def frame(d):
 get=lambda k:float(d.get(k,0))
 return [round(float(d[key]),5) if key in d else 0 for key in ('x','y','yaw','roll','v','ref','ey','torque','age_ms','action','force','pitch','avoid','steer','s','ex','dx','dy','command','x0','y0','x1','y1')]+[get('contacts')+get('hits')+get('other')]
