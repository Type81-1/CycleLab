from core import *
import numpy as np,pandas as pd
def encode(r):
 g=r['g'];pre=r['pre'];road,obs=coords(r)
 ds=[pd.read_csv(f) for f in files(r,pre)]
 cars=[];t=ds[0].t
 assert all(len(d)==100*r['T']+1 and np.max(np.abs(d.t-np.arange(len(d))*.01))<1e-6 for d in ds),pre
 for d in ds:cars.append([frame(row) for row in d.iloc[::5].to_dict('records')])
 l=ds[0];roll=max(abs(np.degrees(d.roll)).max() for d in ds)
 speed=np.sqrt(((l.v[t>=3]-l.ref[t>=3])**2).mean())
 m={'峰值横滚 (°)':roll,'速度误差 (m/s)':speed}
 rms=lambda x:np.sqrt(np.mean(np.square(x)))*100
 if single(r):
  if 'ey' in l:m['横向 RMSE (cm)']=rms(l.ey)
  else:m['横移峰值 (cm)']=abs(l.y[t>=5]).max()*100
  if 'contacts' in l:m['路障接触']=int(l.contacts.iloc[-1]>0)
  if 'force' in l:m['侧推 (N)']=l.force.max()+l.force.min()
 else:
  b,c=ds[1:];m.pop('速度误差 (m/s)')
  m['最小车距 (m)']=min(np.hypot(x.x-y.x,x.y-y.y).min() for x,y in [(l,b),(b,c),(l,c)])
  if g=='fleet':m['车位 RMSE (cm)']=rms([np.hypot(d.ex,d.ey)[300:] for d in [b,c]])
  elif g=='convoy':m['间隔 RMSE (cm)']=rms([(l.s-b.s-3)[500:],(b.s-c.s-3)[500:]])
  else:
   x,y,h=np.loadtxt(Path(pre).read_text().splitlines()[-4000:]).T
   errs=[]
   for side,d in [(1.6,b),(-1.6,c)]:
    xx=np.interp((l.s-3)*20,np.arange(len(x)),x-side*np.sin(h))
    yy=np.interp((l.s-3)*20,np.arange(len(y)),y+side*np.cos(h))
    errs.append(np.hypot(d.x-xx,d.y-yy))
   m['车位 RMSE (cm)']=rms(errs);m['消息年龄峰值 (ms)']=max(b.age_ms.max(),c.age_ms.max())
  if 'hits' in l:m['碰撞']=int(any(d.hits.max()+d.other.max()>0 for d in ds))
 r['m']={k:round(float(v),5) for k,v in m.items()}
 r['z']=pack(dict(cars=cars,road=np.round(road,5).tolist(),obs=obs))
if __name__=='__main__':
 rows=catalog()
 for r in rows:
  encode(r)
  if r['id']%25==0:print(r['id'],flush=True)
 (D/'data.json').write_text(js(rows))
 charts=[]
 for group,pat in [('bench','bench/out/PNG/*.png'),('fleet','fleet/report/*.png'),('convoy','convoy/report/*.png'),('triangle','triangle/report/*.png'),('swarm','swarm/report/*.png')]:
  for p in sorted(root.glob(pat)):charts.append([group,p.stem,base64.b64encode(p.read_bytes()).decode()])
 (D/'charts.json').write_text(js(charts));print(len(rows),len(charts))
