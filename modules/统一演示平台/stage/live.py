from core import *
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import time,signal,threading,subprocess as sp,shutil,tempfile,secrets,traceback,re
rows=catalog();local='127.0.0.1';port=18762
current=None;lock=threading.Lock()
class Job:
 def __init__(self,r):
  self.r=r;self.key=secrets.token_hex(8);self.stop=threading.Event();self.msg='';self.done=False;self.cars=[[] for _ in files(r,'')]
 def run(self):
  try:
   with tempfile.TemporaryDirectory(prefix='cyclelab_') as td:self.execute(Path(td))
  except Exception as e:
   traceback.print_exc();self.msg='仿真未完成，请检查 WSL 终端。'+str(e)[:180]
  finally:self.done=True
 def execute(self,td):
  r=self.r;g=r['g'];a=r['a'];k=r['k'];pre=r['pre'];p=str(td/'config')
  env=dict(os.environ,GAZEBO_MASTER_URI='http://127.0.0.1:13684',ROS_DOMAIN_ID='122',OPENBLAS_NUM_THREADS='1')
  for x in ['PPO_CONFIG','BIKE_TERRAIN','BIKE_SETTINGS','BIKE_PATH','BIKE_NO_AVOID']:env.pop(x,None)
  shutil.copyfile(pre,p)
  if single(r):
   rough=k in ('mixed','shift','extra','empty','crash');turn=k in ('s','eight','circle','right')
   if rough:env['BIKE_TERRAIN']='mixed' if k=='crash' else k
   if k=='crash':env['BIKE_NO_AVOID']='1'
   if turn:env['BIKE_PATH']=str(root/(pre+'.path')) if g=='control' else str(root/'bench'/(k+a+'.path'))
   world=sp.check_output([sys.executable,'ppo_road/world.py' if rough else 'track.py'],env=env,text=True,timeout=12)
   world=world.replace('<model name="bicycle"><pose>0 0 0.302',f'<model name="bicycle"><pose>0 {r["y"]} 0.302')
   if a=='L':env['BIKE_SETTINGS']=p
   else:
    pkg,plugin=('ppo_terrain','ppo_terrain_drive') if rough else ('ppo_corner','ppo_corner_drive') if turn else ('bike_ppo','ppo_drive')
    world=world.replace('libcourse_drive.so','lib'+plugin+'.so')
    env['GAZEBO_PLUGIN_PATH']=str(root/'install'/pkg/'lib')+':'+env['GAZEBO_PLUGIN_PATH'];env['PPO_CONFIG']=p
  else:
   world=Path('fleet/final/fleet.world' if g=='fleet' else pre+'.world').read_text()
   env[g.upper()]=p;env['GAZEBO_PLUGIN_PATH']=str(root/g/'build')+':'+env['GAZEBO_PLUGIN_PATH']
   if g=='swarm':
    for suffix in ['1.net','2.net']+(['actor'] if a=='M' else []):shutil.copyfile(pre+suffix,p+suffix)
  wf=td/'stage.world'
  wf.write_text(world.replace('<real_time_update_rate>0<','<real_time_update_rate>1000<'))
  if self.stop.is_set():return
  paths=files(r,p);offset=[0]*len(paths);headers=[None]*len(paths);steps=[0]*len(paths)
  cmd=['gzserver','--seed',str(r['seed']),'--iters',str(r['T']*1000+1),'-s','libgazebo_ros_init.so',str(wf)]
  proc=sp.Popen(cmd,env=env);start=time.monotonic()
  try:
   while not self.stop.wait(.055):
    for j,f in enumerate(paths):
     if not f.exists():continue
     with f.open('rb') as fp:
      fp.seek(offset[j]);data=fp.read()
     data=data[:data.rfind(b'\n')+1];offset[j]+=len(data)
     for line in data.decode().splitlines():
      if headers[j]==None:headers[j]=line.split(',');continue
      if steps[j]%5==0:self.cars[j].append(frame(dict(zip(headers[j],line.split(',')))))
      steps[j]+=1
    if min(steps)>=r['T']*100+1:break
    if proc.poll()!=None or time.monotonic()-start>120:raise RuntimeError('Gazebo 没有返回完整数据')
  finally:
   if proc.poll()==None:proc.send_signal(signal.SIGINT)
   try:proc.wait(3)
   except sp.TimeoutExpired:proc.kill();proc.wait()
def cancel():
 global current
 if current and not current.done:
  current.stop.set();current.th.join(16)
  if not current.done:raise RuntimeError('busy')
class API(BaseHTTPRequestHandler):
 def log_message(self,*a):pass
 def send(self,v,typ='application/json',status=200):
  b=v if type(v)==bytes else js(v).encode()
  self.send_response(status);self.send_header('Content-Type',typ);self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(b)));self.end_headers()
  try:self.wfile.write(b)
  except (BrokenPipeError,ConnectionResetError):pass
 def do_GET(self):
  if self.path=='/':return self.send((D/'index.html').read_bytes(),'text/html; charset=utf-8')
  if self.path=='/ping':return self.send({'app':'cyclelab'})
  j=current;m=re.fullmatch('/frames/([0-9a-f]{16})/(\\d+)',self.path)
  if j and m and m[1]==j.key:
   done=j.done;n=min(map(len,j.cars))
   return self.send(dict(done=done,error=j.msg,cars=[c[int(m[2]):n] for c in j.cars]))
  self.send({},status=404)
 def do_POST(self):
  global current
  if self.headers.get('Host')!=f'{local}:{port}' or self.headers.get('X-Cycle')!='1' or self.headers.get('Origin')!=f'http://{local}:{port}':return self.send({},status=403)
  with lock:
   if self.path=='/stop':
    if current and current.key==self.headers.get('X-Job'):current.stop.set()
    return self.send({})
   m=re.fullmatch('/run/([0-9]{1,3})',self.path)
   if not m or int(m[1])>=len(rows):return self.send({},status=400)
   cancel();j=current=Job(rows[int(m[1])]);j.th=threading.Thread(target=j.run,daemon=True);j.th.start();self.send(dict(key=j.key))
if __name__=='__main__':
 server=ThreadingHTTPServer((local,port),API)
 print('CycleLab   http://127.0.0.1:18762',flush=True)
 try:server.serve_forever()
 except KeyboardInterrupt:pass
 finally:cancel();server.server_close()
