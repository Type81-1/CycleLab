import subprocess as sp,sys,os,re,concurrent.futures as cf
from pathlib import Path
root=Path.cwd()
out=root/'fleet/final';out.mkdir(exist_ok=True)
gui='--gui' in sys.argv
def call(*a):return sp.check_output([sys.executable,*a],text=True)
s=call('track.py',*(['--gui'] if gui else []))
a,b=s.split('<model name="bicycle">')
b,c=b.split('</model>',1)
b=re.sub('<sensor .*?</sensor>|<plugin name="joints".*?</plugin>','',b,flags=re.S)
s=a.replace('bicycle','leader').replace('-1.8 -3.2 1.35','-9 -6 5')
for i,(name,x,col) in enumerate([('leader',0,'1 0.26 0.035'),('left',-3.4,'0.04 0.32 0.95'),('right',-5.7,'0.025 0.7 0.42')]):
 m=b.replace('0 0 0.302',f'{x} 0 0.302',1).replace('1 0.26 0.035',col)
 m=m.replace('<plugin name="drive" filename="libcourse_drive.so"/>',f'<plugin name="drive_{name}" filename="libfleet.so"><index>{i}</index></plugin>')
 s+=f'<model name="{name}">'+m+'</model>'
world=out/('gui.world' if gui else 'fleet.world')
world.write_text(s+c.replace('1.35 .001','3.2 .001'))
config=Path('ppo/long/policy.txt').read_text()+'\n'+call('gains.py')
def run(case):
 j,(algo,v,F)=case
 file=out/('live' if gui else f'{algo}_{v}_{F}_')
 file.write_text(f'{int(algo=="P")} {v} {F}\n'+config)
 env=dict(os.environ,FLEET=str(file),GAZEBO_PLUGIN_PATH=str(root/'fleet/build')+':'+os.environ['GAZEBO_PLUGIN_PATH'],GAZEBO_MASTER_URI=f'http://127.0.0.1:{12560+j}',ROS_DOMAIN_ID=str(100+j))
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
cases=[('P' if 'P' in sys.argv else 'L',4,20)] if gui else [(a,v,f) for v,f in [(4,20),(3.5,-15),(4.5,25)] for a in 'LP']
with cf.ThreadPoolExecutor(3) as pool:list(pool.map(run,enumerate(cases)))
