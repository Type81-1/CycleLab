import subprocess as sp,sys,os,re,concurrent.futures as cf
from pathlib import Path
root=Path.cwd()
out=root/'convoy/final';out.mkdir(exist_ok=True)
gui='--gui' in sys.argv
def call(*a):return sp.check_output([sys.executable,*a],text=True)
s=call('track.py',*(['--gui'] if gui else []))
a,b=s.split('<model name="bicycle">')
b,c=b.split('</model>',1)
b=re.sub('<sensor .*?</sensor>|<plugin name="joints".*?</plugin>','',b,flags=re.S)
s=a.replace('bicycle','leader').replace('-1.8 -3.2 1.35','-9 -6 5')
for i,(name,x,col) in enumerate([('leader',0,'1 0.26 0.035'),('left',-3.4,'0.04 0.32 0.95'),('right',-5.7,'0.025 0.7 0.42')]):
 m=b.replace('0 0 0.302',f'{x} 0 0.302',1).replace('1 0.26 0.035',col)
 m=m.replace('<plugin name="drive" filename="libcourse_drive.so"/>',f'<plugin name="drive_{name}" filename="libconvoy.so"><index>{i}</index></plugin>')
 s+=f'<model name="{name}">'+m+'</model>'
import numpy as np,json
g=call('gains.py').strip()
config=Path('ppo/long/policy.txt').read_text()+'\n'+str(len(g.splitlines()))+'\n'+g+'\n'+Path('ppo_turn/weights.txt').read_text()+'\n'
def route(scene):
 d=np.arange(-10,190,.05)
 h=np.zeros_like(d)
 if scene=='u':h=np.clip((d-14)/13,0,np.pi)
 elif scene!='flat':h=.47*np.sin(2*np.pi*np.clip(d-10,0,120)/60)
 z=np.cumsum(.05*np.exp(1j*(h+np.roll(h,1))/2));z-=z[200]
 obs=[]
 if scene in ('flat','bend','mirror'):
  for at,off in ([(29,.27),(60,-.31),(93,.22)] if scene!='mirror' else [(24,-.25),(56,.25),(88,-.32)]):
   i=int((at+10)*20)
   a=z[i]+1j*off*np.exp(1j*h[i])
   obs.append([a.real,a.imag,at])
 return np.column_stack((z.real,z.imag,h)),obs
def make(file,scene):
 pts,obs=route(scene)
 extra=''
 for i,(x,y,at) in enumerate(obs):
  shape='<geometry><cylinder><radius>.55</radius><length>1.5</length></cylinder></geometry>'
  extra+=f'<model name="block_{i}"><static>true</static><pose>{x} {y} .75 0 0 0</pose><link name="body"><collision name="wall">{shape}</collision><visual name="red">{shape}<material><ambient>.92 .13 .05 1</ambient><diffuse>.9 .12 .05 1</diffuse></material></visual></link></model>'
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
 j,(algo,scene)=case
 file=out/('live' if gui else f'{algo}_{scene}_')
 world,pts=make(file,scene)
 with file.open('w') as f:
  f.write(f'{int(algo=="P")} 4 0\n'+config)
  np.savetxt(f,pts,fmt='%.13g')
 env=dict(os.environ,CONVOY=str(file),GAZEBO_PLUGIN_PATH=str(root/'convoy/build')+':'+os.environ['GAZEBO_PLUGIN_PATH'],GAZEBO_MASTER_URI=f'http://127.0.0.1:{12620+j}',ROS_DOMAIN_ID=str(110+j))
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
scenes=['u','s','flat','bend','mirror']
selected=[k for k in scenes if k in sys.argv] or (['bend'] if gui else scenes)
cases=[(a,k) for k in selected for a in (['P' if 'P' in sys.argv else 'L'] if gui else 'LP')]
with cf.ThreadPoolExecutor(3) as pool:list(pool.map(run,enumerate(cases)))
