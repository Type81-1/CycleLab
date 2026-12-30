from pathlib import Path
import base64
import csv,json
root=Path.home()/'bicycle_ws';tables={}
for name in ('bench','fleet','convoy','triangle','swarm'):
 for f in sorted((root/name/('out' if name=='bench' else 'report')).glob('*.csv')):
  tables[name+'/'+f.stem]=list(csv.reader(f.open(encoding='utf-8-sig')))
d=Path(__file__).parent
read=lambda n:(d/n).read_text()
charts=json.loads(read('charts.json'))
for label,f in [('传统 · 平衡响应','results/response.png'),('传统 · 轨迹跟踪','curves/tracking.png'),('传统 · 起伏路','terrain/terrain.png'),('PPO · 直行','ppo/ppo_results.png'),('PPO · 转弯训练','ppo_turn/learning.png'),('PPO · 轨迹跟踪','ppo_turn/tracking.png'),('PPO · 起伏路','ppo_road/terrain.png')]:
 charts.append(['control',label,base64.b64encode((root/f).read_bytes()).decode()])
html=read('page.html').replace('@@RAW@@',json.dumps(tables,ensure_ascii=False).replace('</','<\\/')).replace('@@CODE@@','\n'.join(read(n+'.js') for n in ['app','draw','ui'])).replace('@@DATA@@',read('data.json')).replace('@@CHARTS@@',json.dumps(charts,ensure_ascii=False))
(d/'index.html').write_text(html)
