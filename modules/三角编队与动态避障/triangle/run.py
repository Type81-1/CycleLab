import subprocess as sp,sys,os,re,concurrent.futures as cf
from pathlib import Path
root=Path.cwd()
out=root/'triangle/results';out.mkdir(exist_ok=True)
gui='--gui' in sys.argv
def call(*a):return sp.check_output([sys.executable,*a],text=True)
s=call('track.py',*(['--gui'] if gui else []))
a,b=s.split('<model name="bicycle">')
b,c=b.split('</model>',1)
b=re.sub('<sensor .*?</sensor>|<plugin name="joints".*?</plugin>','',b,flags=re.S)
s=a.replace('bicycle','leader').replace('-1.8 -3.2 1.35','-9 -6 5')
for i,(name,x,col) in enumerate([('leader',0,'1 0.26 0.035'),('left',-3.4,'0.04 0.32 0.95'),('right',-5.7,'0.025 0.7 0.42')]):
 m=b.replace('0 0 0.302',f'{-3 if i else 0} {[0,1.6,-1.6][i]} 0.302',1).replace('1 0.26 0.035',col)
 m=m.replace('<plugin name="drive" filename="libcourse_drive.so"/>',f'<plugin name="drive_{name}" filename="libtriangle.so"><index>{i}</index></plugin>')
 s+=f'<model name="{name}">'+m+'</model>'
import numpy as np,json
g=call('gains.py').strip()
config=Path('ppo/long/policy.txt').read_text()+'\n'+str(len(g.splitlines()))+'\n'+g+'\n'+Path('ppo_turn/weights.txt').read_text()+'\n'
def route(scene):
 d=np.arange(-10,190,.05)
 h=np.zeros_like(d)
 if scene=="u":h=np.clip((d-14)/16,0,np.pi)
 elif scene!='flat':h=.39*np.sin(2*np.pi*np.clip(d-10,0,100)/50)
 z=np.cumsum(.05*np.exp(1j*(h+np.roll(h,1))/2));z-=z[200]
 obs=[]
 if scene not in ('s','u'):
  for at,when,vel in [(34,9.5,1.85),(78,22.65,-1.95)]:
   i=int((at+10)*20)
   v=1j*vel*np.exp(1j*h[i]);origin=z[i]-v*when
   obs.append([origin.real,origin.imag,v.real,v.imag,at,when])
 return np.column_stack((z.real,z.imag,h)),obs
def make(file,scene):
 pts,obs=route(scene)
 extra=''
 for i,(x,y,vx,vy,at,when) in enumerate(obs):
  shape='<geometry><cylinder><radius>.55</radius><length>1.5</length></cylinder></geometry>'
  extra+=f'<model name="block_{i}"><static>false</static><pose>{x} {y} .8 0 0 0</pose><plugin name="motion" filename="libcross.so"><velocity>{vx} {vy} 0</velocity></plugin><link name="body"><gravity>false</gravity><collision name="wall">{shape}</collision><visual name="red">{shape}<material><ambient>.92 .13 .05 1</ambient><diffuse>.9 .12 .05 1</diffuse></material></visual></link></model>'
 if gui:
  extra+='<model name="guide"><static>true</static><link name="paint">'
  for j,(x,y,h) in enumerate(pts[::40]):
   extra+=f'<visual name="v{j}"><pose>{x} {y} .002 0 0 {h}</pose><geometry><box><size>1 .06 .002</size></box></geometry><material><ambient>.05 .4 .6 1</ambient></material></visual>'
  extra+='</link></model>'
 world=file.with_suffix('.world')
 world.write_text(s+extra+'</world></sdf>')
 file.with_suffix('.json').write_text(json.dumps(obs))
 return world,pts
def run(case):
 j,(algo,tag)=case
 scene,delay,comp=tests[tag]
 file=out/('live' if gui else f'{algo}_{tag}_')
 world,pts=make(file,scene)
 with file.open('w') as f:
  f.write(f'{int(algo=="P")} 4 {delay} {comp}\n'+config)
  np.savetxt(f,pts,fmt='%.13g')
 env=dict(os.environ,TRIANGLE=str(file),GAZEBO_PLUGIN_PATH=str(root/'triangle/build')+':'+os.environ['GAZEBO_PLUGIN_PATH'],GAZEBO_MASTER_URI=f'http://127.0.0.1:{12820+j}',ROS_DOMAIN_ID=str(95+j))
 args=['gazebo','-u'] if gui else ['gzserver','--iters','36001']
 print(file,flush=True)
 import time,signal
 cmd=args+['-s','libgazebo_ros_init.so',str(world)]
 if gui:return sp.run(cmd,env=env,check=True)
 logs=[Path(str(file)+str(k)+'.csv') for k in range(3)]
 for f in logs:f.write_text('')
 proc=sp.Popen(cmd,env=env)
 try:
  for _ in range(900):
   if all(b'\n36,' in f.read_bytes()[-350:] for f in logs):break
   if proc.poll()!=None:break
   time.sleep(.2)
 finally:
  if proc.poll()==None:proc.send_signal(signal.SIGINT)
  try:proc.wait(6)
  except sp.TimeoutExpired:proc.kill();proc.wait()
 for f in logs:assert len(f.read_text().splitlines())==3602,f
tests=dict(blend=('bend',300,1),u=('u',0,1),s=('s',0,1),flat=('flat',0,1),sync=('bend',0,1),short=('bend',150,1),long=('bend',600,1),raw=('bend',300,0))
selected=[k for k in tests if k in sys.argv] or (['blend'] if gui else tests)
cases=[(a,k) for k in selected for a in (['P' if 'P' in sys.argv else 'L'] if gui else 'LP')]
with cf.ThreadPoolExecutor(3) as pool:list(pool.map(run,enumerate(cases)))
