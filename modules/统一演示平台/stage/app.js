'use strict';
const $=s=>document.getElementById(s),all=s=>Array.from(document.querySelectorAll(s));
const glyph={save:'M12 3v12m-5-5 5 5 5-5M4 16v5h16v-5',bench:'M2 16a4 4 0 1 0 8 0 4 4 0 1 0-8 0M14 16a4 4 0 1 0 8 0 4 4 0 1 0-8 0M6 16l5-9h4l3 9M8 5h4',control:'M3 6h18M3 12h18M3 18h18M7 4v4m9 2v4m-6 2v4',fleet:'M12 3l3 7-3-1-3 1zM5 12l3 8-3-1-3 1zM19 12l3 8-3-1-3 1z',convoy:'M4 19h10a4 4 0 0 0 0-8H9a3 3 0 0 1 0-6h10m-3-3 3 3-3 3',triangle:'M12 4 3 20h18zM12 11v4m0 2v.2',swarm:'M2 8q10-9 20 0M5 12q7-7 14 0m-11 4q4-4 8 0m-4 3v1',full:'M3 9V3h6m6 0h6v6m0 6v6h-6m-6 0H3v-6',reset:'M3 11a9 9 0 1 1 2 7M3 4v7h7',play:'m7 4 12 8-12 8z',pause:'M8 5v14m8-14v14',close:'M5 5l14 14M5 19 19 5',focus:'M3 4h18v16H3zM9 4v16',next:'m5 5 10 7-10 7zM19 5v14',stop:'M6 6h12v12H6z',plus:'M4 12h16M12 4v16',minus:'M4 12h16'};
function icon(k){return '<span class="icon"><svg viewBox="0 0 24 24" fill="'+(k=='play'?'currentColor':'none')+'" stroke="currentColor" stroke-width="'+(k=='pause'?3.5:1.7)+'" stroke-linecap="round" stroke-linejoin="round"><path d="'+glyph[k]+'"/></svg></span>'}
all('[data-i]').forEach(b=>b.innerHTML=icon(b.dataset.i));
const groups={bench:'单车控制',control:'对照实验',fleet:'动态变队',convoy:'纵队避障',triangle:'三角编队',swarm:'网络扰动'},algos={L:'LQR + PID',P:'PPO',M:'MAPPO'},colors=['#55edc8','#71afff','#ffb25c'],modes=['跟随','俯视','全程'],deg=180/Math.PI,terrain=['mixed','shift','extra','empty','crash'];
let row,data,t=0,duration=0,playing=false,vehicle=0,cam=0,zoom=1,turn=0,epoch=0,job='',online=false,mode='档案回放',toastTimer,runIndex=-1,dirty=true,lastDraw=0,archive=null;
const unique=a=>[...new Set(a)],clamp=(x,a,b)=>Math.max(a,Math.min(b,x)),fmt=(x,d=2)=>Number(x).toFixed(d);
function options(node,list,v){node.replaceChildren(...list.map(x=>new Option(...(Array.isArray(x)?x:[x,x]))));if(v!=null)node.value=v}
function toast(s){$('toast').textContent=s;$('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,4200)}
const first=(g,k,a='P',seed=17)=>rows.find(r=>r.g===g&&r.k===k&&r.a===a&&r.seed===seed);
const tour=[
 [rows.find(r=>r.pre.endsWith('flat_4_20_1_L')),4,'侧推后的自平衡','观察第 5 秒的横滚角和回中过程。'],
 [first('bench','eight'),6,'八字交叉跟踪','切到全程视角，查看交点处的转向。'],
 [first('bench','extra'),3,'起伏路与障碍','切换俯仰角曲线，观察坡道绕行。'],
 [first('fleet','line','L'),4,'展开与收队','第 14 秒左翼受推，随后恢复队形。'],
 [first('convoy','bend'),4,'三车共享绕行路线','比较三辆车依次经过路障的轨迹。'],
 [first('triangle','blend'),6,'动态横穿让行','观察两翼速度差及领车恢复巡航。'],
 [first('swarm','mixed','M'),5,'双智能体协同','切换 PPO 与 MAPPO，对比车位误差。'],
 [first('swarm','stress','M',41),15,'断联压力测试','重点观察消息年龄、修正量与车距。']];
function talk(j){$('talk').close();runIndex=j;const [r,start]=tour[j];cam=j===1?2:0;choose(r,start,true,true)}
$('talkList').innerHTML=tour.map(([r,start,n,txt],i)=>'<button><span class="over">0'+(i+1)+'　/　'+algos[r.a]+'</span><b>'+n+'</b><small>'+txt+'</small></button>').join('');
all('#talkList button').forEach((b,i)=>b.onclick=()=>talk(i));
$('tour').onclick=()=>$('talk').showModal();
all('.close').forEach(b=>b.onclick=()=>b.closest('dialog').close());
$('home').onclick=()=>{document.body.classList.remove('focused');runIndex=-1;dirty=true};
function next(){if(runIndex>=0)return talk((runIndex+1)%tour.length);let list=unique(rows.filter(r=>r.g===row.g).map(r=>r.n));pick(row.g,list[(list.indexOf(row.n)+1)%list.length])}
$('next').onclick=next;
function pick(g,n,opt,a){
 let r=rows.filter(r=>r.g===g&&(!n||r.n===n)&&(!opt||r.opt===opt));
 let item=r.find(x=>x.a===(a||row.a))||r[0];let same=g===row.g&&row.n===item.n;choose(item,same?t:0,same?playing:true)
}
$('groups').innerHTML=Object.entries(groups).map(([k,n])=>'<button class="group" data-g="'+k+'">'+icon(k)+n+'<span class="count">'+rows.filter(r=>r.g===k).length+'</span></button>').join('');
all('.group').forEach(b=>b.onclick=()=>pick(b.dataset.g));
$('scene').onchange=e=>pick(row.g,e.target.value);
$('option').onchange=e=>pick(row.g,row.n,e.target.value);
$('vehicle').onchange=e=>{vehicle=+e.target.value;dirty=true};
function settings(){
 all('.group').forEach(b=>b.classList.toggle('active',b.dataset.g===row.g));
 let group=rows.filter(x=>x.g===row.g),subset=group.filter(x=>x.n===row.n);
 options($('scene'),unique(group.map(x=>x.n)),row.n);options($('option'),unique(subset.map(x=>x.opt)),row.opt);
 $('alg').replaceChildren(...Object.keys(algos).map(a=>{let b=document.createElement('button');b.textContent=a==='L'?'LQR':algos[a];b.title=algos[a];b.disabled=!subset.some(x=>x.a===a);if(row.a===a)b.className='active';b.onclick=()=>pick(row.g,row.n,row.opt,a);return b}));
 $('title').textContent=row.n;
 $('subtitle').textContent=algos[row.a]+'　/　'+groups[row.g]+'　/　'+row.opt;
 let names=data.cars.length===1?['自行车']:row.g==='convoy'?['领车','跟车 1','跟车 2']:['领车','左翼','右翼'];
 vehicle=clamp(vehicle,0,names.length-1);options($('vehicle'),names.map((n,j)=>['观察车辆　'+n,j]),vehicle);
 $('legend').innerHTML=names.map((n,j)=>'<span class="leg"><i style="background:'+colors[j]+'"></i>'+n+'</span>').join('');
 $('insight').innerHTML='<strong>'+(runIndex>=0?tour[runIndex][2]:algos[row.a]+' · '+(names.length>1?'三车协同':'单车控制'))+'</strong>'+(runIndex>=0?tour[runIndex][3]:({bench:terrain.includes(row.k)?'观察起伏路面上的俯仰与绕行动作。':row.k==='flat'?'对比速度给定、横滚角和横向位移。':'虚线为参考轨迹，实线为实测行驶轨迹。',fleet:'5 秒展开，14 秒左翼受推，20 秒开始收队。',control:'含故意关闭控制的对照，注意第 5 秒后的变化。',convoy:'沿规划路径前进，目标相邻弧长间隔 3 m。',triangle:'两翼落后 3 m，向左右各展开 1.6 m。',swarm:row.a==='M'?'两翼分别用 MAPPO 修正速度，领车负责让行。':'两翼按领车消息调速，基础延迟 300 ms。'})[row.g]);
 plots();camera();controls()
}
async function decode(r){
 const s=new Blob([Uint8Array.from(atob(r.z),c=>c.charCodeAt(0))]).stream().pipeThrough(new DecompressionStream('gzip'));
 return new Response(s).json()
}
async function choose(r,start=0,play=true,keep=false){
 if(!r)return;$('toast').hidden=true;let equal=row&&row.g===r.g&&row.n===r.n;
 const token=++epoch;halt();playing=false;
 const decoded=await decode(r);if(token!==epoch)return;
 if(!keep)runIndex=-1;
 if(equal&&t>=row.T&&play)start=0; if(!equal){turn=0;zoom=1;vehicle=r.g==='swarm'?1:0;if(!keep)cam=0}
 row=r;data=archive=decoded;t=Math.min(start,row.T);duration=row.T;mode='档案回放';playing=play;settings();dirty=true
}
function controls(){
 document.body.classList.toggle('loading',mode==='正在启动');$('series').disabled=!!job; $('mode').textContent=(mode==='档案回放'?'REPLAY':mode==='现场仿真'?'LIVE':'GAZEBO')+'  /  '+mode;
 $('mode').classList.toggle('live',!!job);
 $('play').innerHTML=icon(playing?'pause':'play');$('play').disabled=$('seek').disabled=$('reset').disabled=$('rate').disabled=!!job;
 $('seek').max=Math.round(duration*20);$('launch').innerHTML=icon(job?'stop':'play')+(job?'结束现场仿真':online?'启动 Gazebo':'离线回放模式');
 $('launch').classList.toggle('danger',!!job);
 $('launchTip').textContent=online?(job?'切换场景将结束本次仿真':'在本机运行当前条件'):'现场运行请打开平台启动器';
 $('launch').disabled=!online;
 $('connection').textContent=online?'Gazebo 已连接':'离线可用';$('connection').classList.toggle('idle',!online);
 dirty=true;
}
const post=(path,key='')=>fetch(path,{method:'POST',headers:{'X-Cycle':'1','X-Job':key}}).then(res=>{if(!res.ok)throw Error(res.status);return res.json()});
function halt(){if(job&&job!=='pending')post('/stop',job).catch(()=>{});job=''}
$('launch').onclick=async()=>{
 if(job)return choose(row,0,false);
 let token=++epoch;playing=false;job='pending';mode='正在启动';controls();
 try{
  let j=await post('/run/'+row.id);if(token!==epoch){post('/stop',j.key);return}
  job=j.key;let cars=archive.cars.map(()=>[]);let begin=Date.now();
  while(token===epoch){
   let res=await fetch('/frames/'+job+'/'+cars[0].length);if(!res.ok)throw Error('现场服务中断');
   let v=await res.json();if(token!==epoch)return;
   if(v.error)throw Error(v.error);
   cars.forEach((a,i)=>a.push(...v.cars[i]));
   if(cars[0].length){data={...archive,cars};t=(cars[0].length-1)/20;mode='现场仿真';controls()}
   if(v.done){if(!cars[0].length)throw Error('没有数据');job='';duration=t;mode='现场回看';controls();toast('仿真已完成，可拖动时间轴回看。');return}
   if(Date.now()-begin>135000)throw Error('启动超时');
   await new Promise(ok=>setTimeout(ok,95))
  }
 }catch(e){if(token===epoch){toast('现场仿真未完成，已返回档案。'+e.message);choose(row,0,false)}}
};
if(location.protocol==='http:')fetch('/ping').then(r=>r.json()).then(r=>{online=r.app==='cyclelab';controls()}).catch(()=>{});
window.addEventListener('pagehide',()=>{if(job)fetch('/stop',{method:'POST',headers:{'X-Cycle':'1','X-Job':job},keepalive:true}).catch(()=>{})});
function play(){if(job)return;if(t>=duration)t=0;playing=!playing;controls()}
$('play').onclick=play;$('reset').onclick=()=>{t=0;playing=true;controls()};
$('seek').oninput=e=>{t=e.target.value/20;playing=false;controls()};
$('focus').onclick=()=>{document.body.classList.toggle('focused');dirty=true};
$('full').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen().catch(()=>toast('请按 F11 全屏'));
document.onkeydown=e=>{
 if(document.querySelector('dialog[open]')||e.target.tagName==='SELECT'||e.altKey||e.ctrlKey)return;
 if(e.code==='Space'){e.preventDefault();play()}
 if(e.code==='KeyF')$('full').click();
 if(e.code==='KeyN')next();
 if(!job&&['ArrowLeft','ArrowRight'].includes(e.key)){e.preventDefault();playing=false;t=clamp(t+(e.key==='ArrowLeft'?-1:1),0,duration);controls()}
};
function camera(){
 $('camera').innerHTML=modes.map((m,i)=>'<button class="'+(cam===i?'activeCam':'ghost')+'">'+m+'</button>').join('')+'<button title="缩小" class="square ghost">'+icon('minus')+'</button><button title="放大" class="square ghost">'+icon('plus')+'</button>';
 all('#camera button').forEach((b,i)=>b.onclick=()=>{if(i<3){cam=i;zoom=1;turn=0}else zoom=clamp(zoom*(i===3?.85:1.18),.55,2.4);dirty=true;camera()})
}
let drag=null;
$('world').onpointerdown=e=>{drag=[turn,e.clientX];e.target.setPointerCapture(e.pointerId)};
$('world').onpointermove=e=>{if(drag&&cam===0){turn=drag[0]+(e.clientX-drag[1])*.009;dirty=true}};
$('world').onlostpointercapture=()=>drag=null;
