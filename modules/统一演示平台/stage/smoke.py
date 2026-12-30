from live import *
import urllib.request as u
url='http://127.0.0.1:18762'
def api(s,post=False):
 req=u.Request(url+s,headers={'Origin':url,'X-Cycle':'1'},method='POST' if post else 'GET')
 return json.load(u.urlopen(req,timeout=25))
for g,a,k in [('swarm','M','stress'),('bench','P','eight'),('bench','L','mixed'),('control','P','crash'),('fleet','L','line'),('convoy','P','bend'),('triangle','L','blend')]:
 r=next(i for i in rows if (i['g'],i['a'],i['k'])==(g,a,k))
 key=api('/run/'+str(r['id']),True)['key'];start=time.time()
 n=0
 while True:
  time.sleep(.45);v=api('/frames/'+key+'/'+str(n));n+=len(v['cars'][0])
  if v['done']:break
  assert time.time()-start<130
 print(g,a,k,n,v['error'],round(time.time()-start,1),flush=True)
assert api('/ping')['app']=='cyclelab'
