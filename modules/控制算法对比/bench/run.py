import os,sys,subprocess as sp,time,signal,csv,concurrent.futures as cf,queue
from pathlib import Path
root=Path.cwd()
dest=root/'bench'
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
for k in ['PPO_CONFIG','BIKE_TERRAIN','BIKE_SETTINGS','BIKE_PATH','BIKE_NO_AVOID']:os.environ.pop(k,None)
def call(*args,**kw): return sp.check_output([sys.executable,*args],text=True,**kw)
def txt(f):return Path(f).read_text()
base=txt('ppo/long/policy.txt')
assert base==txt('ppo_turn/straight.txt')==txt('ppo_road/base.txt')
assert txt('ppo_turn/weights.txt')==txt('ppo_road/turn.txt')
gains=call('gains.py','4','0','20','32','1.2','.2','1').split('\n',1)[1]
terrain=['mixed','shift','extra']
curves={'circle':21,'s':24,'eight':35,'right':24}
worlds={'flat':call('track.py')}
for scene in terrain:
    worlds[scene]=call('ppo_road/world.py',env=dict(os.environ,BIKE_TERRAIN=scene))
for scene in curves:
    if '--extra' in sys.argv and scene!='right':continue
    call('bench/geometry.py',scene,dest/(scene+'L.path'))
    call('ppo_turn/geometry.py',scene,dest/(scene+'P.path'),'ppo_turn/weights.txt')
rows=[]
for i,(seed,y,sign) in enumerate([(17,-.01,1),(41,.01,-1),(73,.01,1),(97,-.01,-1)],1):
    for scene,v,force in [('flat',v,f) for v in (3,4,5) for f in (0,10,20,30)]+[(s,4,0) for s in terrain+list(curves)]:
        for ctrl in ['L','P']:
            sec=curves.get(scene,32 if scene in terrain else 18)
            key=f'{scene}_{v}_{force:02}_{i}_{ctrl}'
            rows.append((key,scene,v,force*sign,i,seed,y,ctrl,sec))
extra='--extra' in sys.argv
if extra:rows=[r for r in rows if r[1]=='right']
with open(dest/('extra.csv' if extra else 'cases.csv'),'w') as f:
    writer=csv.writer(f);writer.writerow('id scene speed force rep seed y0 controller seconds'.split());writer.writerows(rows)
off=10 if extra else 0
pool=queue.Queue()
workers=int(os.getenv('JOBS','4'))
for j in range(workers):pool.put(j)
def launch(row,j):
    key,scene,v,force,i,seed,y,ctrl,sec=row
    p=dest/'raw'/key
    output=p.with_suffix('.csv')
    if output.exists() and len(output.read_text().splitlines())==sec*100+2:return
    text=worlds.get(scene,worlds['flat'])
    pose='<model name="bicycle"><pose>0 0 0.302'
    assert pose in text
    text=text.replace(pose,f'<model name="bicycle"><pose>0 {y} 0.302')
    env=dict(os.environ,GAZEBO_MASTER_URI=f'http://127.0.0.1:{12070+j+off}',ROS_DOMAIN_ID=str(80+j+off))
    if scene in terrain:env['BIKE_TERRAIN']=scene
    if scene in curves:env['BIKE_PATH']=str(dest/(scene+ctrl+'.path'))
    if ctrl=='L':
        env['BIKE_SETTINGS']=str(p)
        p.write_text(f'{v} {force} {sec} 32 1.2 .2 1\n'+gains)
    else:
        pkg,plugin=('ppo_terrain','ppo_terrain_drive') if scene in terrain else ('ppo_corner','ppo_corner_drive') if scene in curves else ('bike_ppo','ppo_drive')
        text=text.replace('libcourse_drive.so','lib'+plugin+'.so')
        env['GAZEBO_PLUGIN_PATH']=str(root/'install'/pkg/'lib')+':'+env['GAZEBO_PLUGIN_PATH']
        env['PPO_CONFIG']=str(p)
        ext=txt('ppo_road/turn.txt')+txt('ppo_road/trained/weights.txt') if scene in terrain else ''
        p.write_text(f'{v} {force} 999\n'+base+ext)
    world=dest/f'worker{j+off}.world';world.write_text(text)
    for attempt in range(2):
        output.write_text('')
        with open(str(p)+'.log','a') as log:
            proc=sp.Popen(['gzserver','--seed',str(seed),'--iters',str(sec*1000+1),'-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so',str(world)],env=env,stdout=log,stderr=log)
            start=time.monotonic()
            try:
                while proc.poll() is None and time.monotonic()-start<130:
                    time.sleep(.2)
                    with output.open('rb') as f:
                        f.seek(max(0,output.stat().st_size-600))
                        lines=f.read().splitlines()
                        if lines and lines[-1].startswith(f'{sec},'.encode()):break
            finally:
                if proc.poll() is None:proc.send_signal(signal.SIGINT)
                try:proc.wait(5)
                except sp.TimeoutExpired:proc.kill();proc.wait()
        if len(output.read_text().splitlines())==sec*100+2:
            print('OK',key,round(time.monotonic()-start,1),flush=True);return
    print('FAILED',key,flush=True)
def job(row):
    j=pool.get()
    try:launch(row,j)
    finally:pool.put(j)
with cf.ThreadPoolExecutor(workers) as ex:list(ex.map(job,rows))
