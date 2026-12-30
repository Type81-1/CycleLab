from score import *
from html import escape
from base64 import b64encode
from zipfile import ZipFile,ZIP_DEFLATED
D=pd.read_csv(base/'scores.csv')
flat=D[D.scene=='flat'];push=flat[flat.F>0];zero=flat[flat.F==0]
tracks=D[D.scene.isin(paths)]
road=D[D.scene.isin(['mixed','shift','extra'])]
def table(headers,rows):
    return '<section><table><thead><tr>'+''.join('<th>'+str(x)+'</th>' for x in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+str(x)+'</td>' for x in row)+'</tr>' for row in rows)+'</tbody></table></section>'
def pair(g,key,digits=2,factor=1):
    return ' / '.join(f'{g[g.ctrl==c][key].mean()*factor:.{digits}f}' for c in 'LP')
def make_tables():
    output=[]
    output.append(('表 1　无扰动起步与直行',['速度 (m/s)','调节时间 (s)','超调 (%)','速度 RMSE (mm/s)','横移 RMS (mm)'],[[v,pair(g,'settle'),pair(g,'overshoot'),pair(g,'vrms',2,1000),pair(g,'straightRMS',2,10)] for v,g in zero.groupby('v')]))
    output.append(('表 2　双向侧推响应',['速度 (m/s)','推力 (N)','峰值横滚 (°)','峰值横移 (cm)','横滚恢复 (s)','回中线 (s)'],[[v,F,*[pair(g,k) for k in ['peakR','peakY','recovery','back']]] for (v,F),g in push.groupby(['v','F'])]))
    output.append(('表 3　固定路线跟踪',['路线','轨迹 RMSE (cm)','峰值误差 (cm)','峰值横滚 (°)','完成时间 (s)'],[[scenes[n],*[pair(g,k) for k in ['track','peakE','roll','completion']]] for n,g in tracks.groupby('scene',sort=False)]))
    output.append(('表 4　起伏路与避障',['布局','碰撞试验数','每次最小净距均值 (cm)','峰值横滚 (°)','速度 RMSE (mm/s)'],[[scenes[n],' / '.join(str(int(g[g.ctrl==c].hits.sum())) for c in 'LP'),pair(g,'gap'),pair(g,'roll'),pair(g,'vrms',2,1000)] for n,g in road.groupby('scene',sort=False)]))
    return output
def explorer():
    data={}
    for (scene,v,F,rep),g in D.groupby(['scene','v','F','rep'],sort=False):
        n=scenes[scene]+f' · {v} m/s'+(f' · {F} N' if scene=='flat' else '')
        g=g.sort_values('ctrl');r=g.iloc[0]
        assert list(g.ctrl)==['L','P']
        details=['vrms','roll']+(['peakR','peakY','recovery','back'] if F else ['settle','straightRMS'] if scene=='flat' else ['track','peakE','completion'] if scene in paths else ['gap','pitch','hits'])
        def format_value(x):return '未恢复' if pd.isna(x) else f'{x:.5g}'
        t=table(['指标','传统控制','PPO'],[[labels[k].replace('_m_s',' (m/s)').replace('_',' / '),*[format_value(x) for x in g[k]]] for k in details])
        lines=[]
        for key in g.id:
            z=read(key)[::5]
            fields={'横滚角 (°)':np.degrees(z.roll),'车速 (m/s)':z.v,'转角 (°)':np.degrees(z.steer),'后轮扭矩 (N·m)':z.torque}
            if scene in paths:fields={'跟踪误差 (cm)':100*z.ey,**fields}
            else:fields={'横向位置 (cm)':z.y*100,**fields}
            lines.append([np.round(a,5).tolist() for a in fields.values()])
        meta=f'初始横移 {r.y0:+.0f} cm　｜　侧推 {r.push:+.0f} N　｜　记录 {r.id[:-2]}'
        data.setdefault(n,[]).append(dict(names=list(fields),meta=meta,T=int(r['T']),lines=lines,push=int(F),table=t))
    assert len(data)==19 and all(len(g)==4 for g in data.values())
    return json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':'))
def fmt(t):return ''.join('<p>'+escape(x)+'</p>' for x in t.split('\n') if x.strip())
intro=(base/'intro.txt').read_text()
method=(base/'method.txt').read_text()
tabs=make_tables()
report=fmt(intro)+'<p><b>读表顺序　传统控制 / PPO</b>　每格为同一工况各 4 次的均值，碰撞列为次数。组内离散程度见分工况统计表。</p>'
md='# 两轮车运动控制对比实验\n\n'+intro+'\n\n表格均按传统控制 / PPO 排列，每格为 4 次重复的均值，碰撞列为次数。\n'
for title,headers,rows in tabs:
    report+='<h3>'+title+'</h3>'+table(headers,rows)
    md+='\n## '+title+'\n\n'+'\n'.join('| '+' | '.join(map(str,row))+' |' for row in [headers,['---']*len(headers),*rows])+'\n'
figs=''
captions=(base/'captions.txt').read_text().strip().splitlines()
png=sorted((out/'PNG').glob('*.png'));assert len(png)==len(captions)==5
for p,cap in zip(png,captions):
    md+=f'\n![{p.stem}](PNG/{p.name})\n\n{cap}\n'
    figs+='<figure><img alt="'+p.stem+'" src="data:image/png;base64,'+b64encode(p.read_bytes()).decode()+'"><figcaption>'+cap+'</figcaption></figure>'
md+='\n## 试验方法与评价口径\n\n'+method
(out/'课程报告素材.md').write_text(md)
html=(base/'template.html').read_text().replace('@@REPORT@@',report).replace('@@METHOD@@',fmt(method)).replace('@@FIGS@@',figs).replace('@@DATA@@',explorer())
(out/'实验对比.html').write_text(html)
with ZipFile(out/'原始记录_100Hz.zip','w',ZIP_DEFLATED) as z:
    for key in D.id:z.write(base/'raw'/(key+'.csv'),'raw/'+key+'.csv')
    z.writestr('manifest.csv',cases.to_csv(index=False))
with ZipFile(out/'复现实验.zip','w',ZIP_DEFLATED) as z:
    for pat in ['src/**/*','env.sh','track.py','gains.py','requirements.lock','ppo/long/policy.txt','ppo_turn/geometry.py','ppo_turn/weights.txt','ppo_turn/straight.txt','ppo_road/world.py','ppo_road/base.txt','ppo_road/turn.txt','ppo_road/trained/weights.txt','bench/cases.csv','bench/*.py','bench/*.txt','bench/*.html','bench/*.log','bench/replay']:
        for f in Path('.').glob(pat):
            if f.is_file() and '__pycache__' not in str(f):z.write(f)
