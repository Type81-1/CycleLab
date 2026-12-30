const fields={
 v:['车速','m/s',q=>q[4]],roll:['横滚角','°',q=>q[3]*deg],yaw:['航向角','°',q=>q[2]*deg],lat:['横向误差','cm',q=>100*q[6]],y:['横向位置','cm',q=>q[1]*100],steer:['转向指令','°',q=>q[18]*deg],force:['侧向推力','N',q=>q[10]],pitch:['俯仰角','°',q=>q[11]*deg],age:['消息年龄','ms',q=>q[8]],act:['策略修正','m/s',q=>q[9]],torque:['后轮扭矩','N·m',q=>q[7]],gap:['最近车距','m',(q,i)=>gap(data.cars.map(a=>a[i]))],ref:['目标车速','m/s',q=>q[5]],err:['速度偏差','m/s',q=>q[4]-q[5]]
};
function gap(p){return Math.min(...[[0,1],[0,2],[1,2]].map(([a,b])=>hypot(p[a][0]-p[b][0],p[a][1]-p[b][1])))}
const nodes=all('.plot');
function plots(){
 let single=data.cars.length===1,net=['triangle','swarm'].includes(row.g),flat=single&&row.k==='flat',rugged=single&&terrain.includes(row.k);
 let third=net?'age':flat?'y':rugged?'pitch':row.g==='fleet'?'gap':'lat';
 let presets=['v','roll',third];
 let keys=['v','roll','ref','err','yaw','steer','torque',...(single?[]:['gap']),...(net?['age']:[]),...(row.a==='M'?['act']:[]),...(flat||row.g==='fleet'?['y','force']:['lat']),...(rugged?['pitch']:[])];
 nodes.forEach((el,i)=>{
  el.innerHTML='<div class="between"><select aria-label="曲线 '+(i+1)+'"></select><span><output style="color:'+colors[i]+'"></output> <small></small></span></div><canvas></canvas>';
  let s=el.querySelector('select');options(s,keys.map(k=>[fields[k][0],k]),presets[i]);s.onchange=()=>dirty=true
 })
}
function chart(el,j,i){
 let key=el.querySelector('select').value,[name,unit,get]=fields[key],d=data.cars[vehicle],lo=Math.max(0,i-200),n=lo+200;
 let a=d.slice(lo,i+1).map((q,k)=>get(q,lo+k)),b=key==='v'?d.slice(lo,i+1).map(q=>q[5]):[];
 let val=a.at(-1),warn=key==='age'&&(val<0||vehicle===0);
 el.querySelector('output').textContent=warn?'—':fmt(val,key==='age'?0:2);el.querySelector('small').textContent=unit;
 let [c,w,h]=canvas(el.lastChild),left=36,right=w-5,top=12,bottom=h-22;
 if(warn){c.fillStyle='#97adc3';c.font='12px Microsoft YaHei';c.fillText(vehicle===0?'领车发送消息，请选择跟车':'等待首个数据包',6,h/2);return}
 let min=Math.min(...a,...b,0),max=Math.max(...a,...b,0),pad=Math.max(key==='age'?10:.02,(max-min)*.14);
 max+=pad;min-=pad;if(key==='age'){min=0;a=a.map(n=>Math.max(0,n))}
 let X=k=>left+k/200*(right-left),Y=v=>top+(max-v)/(max-min)*(bottom-top);
 c.font='11px Consolas';c.fillStyle='#8ea7c0';c.textAlign='right';c.lineWidth=1;
 for(let k=0;k<3;k++){let v=min+(max-min)*k/2,y=Y(v);c.fillText(fmt(v,max-min<1?2:max-min>50?0:1),left-6,y+3);c.strokeStyle='#25394d';c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke()}
 for(let k=0;k<=2;k++){c.textAlign=k===0?'left':k===1?'center':'right';c.fillText(fmt((lo+k*100)/20,1)+'s',X(k*100),h-4)}
 function series(arr,color,main){
  c.beginPath();arr.forEach((v,k)=>k?c.lineTo(X(k),Y(v)):c.moveTo(X(k),Y(v)));
  c.strokeStyle=color;c.lineWidth=main?2:1.2;c.setLineDash(main?[]:[4,4]);c.stroke();
  if(main){let x=X(arr.length-1),y=Y(val);c.lineTo(x,bottom);c.lineTo(left,bottom);c.closePath();let g=c.createLinearGradient(0,top,0,bottom);g.addColorStop(0,color+'39');g.addColorStop(1,color+'02');c.fillStyle=g;c.fill();c.beginPath();c.arc(x,y,3,0,2*PI);c.fillStyle=color;c.fill()}
 }
 if(b.length){series(b,'#93a4b8',false);c.textAlign='right';c.fillStyle='#adbed2';c.font='10px Microsoft YaHei';c.fillText('虚线 · 给定',right,10)}series(a,colors[j],true)
}
function render(){
 let i=clamp(Math.floor(t*20+.0001),0,data.cars[0].length-1),p=data.cars.map(a=>a[i]),q=p[vehicle],single=p.length===1;
 draw(p,i);nodes.forEach((el,j)=>chart(el,j,i));
 $('clock').textContent=fmt(t,1)+' / '+fmt(row.T,0)+' s';$('seek').value=i;
 let vmax=Math.max(...p.map(z=>Math.abs(z[3])*deg)),hits=p.some(z=>z[23]>0);
 let state=hits?'有接触':vmax>=45?'倾倒':p[0][12]?'减速让行':p.some(z=>z[10])?'侧推中':t<2?'起步':row.g==='fleet'&&((t>=5&&t<=13)||(t>=20&&t<=29))?'变队中':playing||job?'行驶中':'已暂停';
 if(t>=duration&&!job&&!hits&&vmax<45)state='已结束';
 let list=[['当前车速',fmt(q[4]),'m/s'],['横滚角',fmt(q[3]*deg),'°'],single?[row.k==='flat'?'横向位置':'横向误差',fmt(100*(row.k==='flat'?q[1]:q[6])),'cm']:['最近车距',fmt(gap(p)),'m'],['运行状态',state,'']];
 $('kpis').innerHTML=list.map(([k,v,u],j)=>'<div class="kpi"><small>'+k+'</small><div><span class="num" style="'+(j===3?'font-size:clamp(15px,1.45vw,22px);letter-spacing:0;color:'+(hits||vmax>=45?'#ff805a':'#52e3c3'):'')+'">'+v+'</span><small class="unit">'+u+'</small></div></div>').join('');
}
let stamp=0;
function loop(now){
 requestAnimationFrame(loop);
 if(!data)return;
 if(playing){t=Math.min(duration,t+Math.min(.1,(now-stamp)*.001)*Number($('rate').value));if(t>=duration){playing=false;controls()}}
 stamp=now;
 if(dirty||playing&&now-lastDraw>44){dirty=false;lastDraw=now;render()}
}
window.addEventListener('resize',()=>dirty=true);new ResizeObserver(()=>dirty=true).observe($('screen'));
$('series').onclick=()=>{
 const csv=['t,vehicle,x,y,yaw,roll,v,ref,ey,torque,age_ms,action,force,pitch,avoid,steer,s,ex,dx,dy,command,x0,y0,x1,y1,contact_count'];
 data.cars.forEach((arr,j)=>arr.forEach((q,i)=>csv.push([i/20,j,...q].join(','))));
 let link=URL.createObjectURL(new Blob([csv.join('\r\n')],{type:'text/csv'}));download(link,'CycleLab_'+row.id+'_'+mode+'.csv');setTimeout(()=>URL.revokeObjectURL(link),2000)
};
function download(url,name){let a=document.createElement('a');a.href=url;a.download=name;a.click()}
let sheet=[];
function table(){
 let file=$('raw').value;
 $('rn').disabled=!!file;
 if(file){
  sheet=rawTables[file];
  $('table').innerHTML=sheet.map((cells,i)=>'<tr>'+cells.map(v=>i?'<td>'+v+'</td>':'<th>'+v+'</th>').join('')+'</tr>').join('');
  $('total').textContent=(sheet.length-1)+' 行';
  $('note').textContent='原实验统计表，空白表示不适用或未达到条件。横向滚动可查看全部列。';return
 }

 let g=$('rg').value,n=$('rn').value;
 let items=rows.filter(r=>r.g===g&&(!n||r.n===n)),keys=unique(items.flatMap(r=>Object.keys(r.m)));
 sheet=[['场景','算法','条件','时长 (s)',...keys],...items.map(r=>[r.n,algos[r.a],r.opt,r.T,...keys.map(k=>r.m[k]??'')])];
 $('total').textContent=items.length+' 次存档 · 100 Hz';
 $('table').innerHTML=sheet.map((cells,i)=>{
  let tag=i?'td':'th',r=items[i-1];
  return '<tr class="'+(r===row?'chosen':'')+'"><'+tag+'>'+(i?'<button data-row="'+r.id+'">回放</button>':'操作')+'</'+tag+'>'+cells.map(v=>'<'+tag+'>'+(v===''?'—':typeof v==='number'?Number(v.toFixed(4)):v)+'</'+tag+'>').join('')+'</tr>'
 }).join('');
 all('[data-row]').forEach(b=>b.onclick=()=>{$('results').close();choose(rows[b.dataset.row])});
 $('note').textContent='仅列出历史实验。'+({bench:'车速误差为第 3 秒后相对速度给定的 RMSE。侧推后的横移峰值从第 5 秒起计。',control:'关闭控制用于展示失稳或碰撞，结果需与启用控制的条件分开解读。',fleet:'第 3 秒起统计两翼相对实际领车的二维目标车位误差。',convoy:'第 5 秒起统计前后两段相邻弧长间隔相对 3 m 的误差。',triangle:'全程统计两翼相对领车实测进度所定义目标点的平面车位误差。',swarm:'同种子使用相同网络记录。MAPPO 学习两翼调速，领车按规则让行。回放显示 20 Hz。'})[g];
}
function figure(){let f=figs[+$('chart').value];$('figure').src='data:image/png;base64,'+f[2];$('figure').alt=f[1]}
function filter(n){
 let g=$('rg').value;options($('raw'),[['场景对比',''],...Object.keys(rawTables).filter(k=>k.startsWith(g+'/')).map(k=>[k.split('/')[1],k])]);options($('rn'),[['全部场景',''],...unique(rows.filter(r=>r.g===g).map(r=>r.n))],n||'');table();
 let target=g;
 let j=figs.findIndex(f=>f[0]===target&&(target!=='swarm'||f[1].includes('通信')));
 if(g==='bench'&&n)j=figs.findIndex(f=>f[1].startsWith(row.k==='flat'?(n.includes('侧推')?'02':'01'):terrain.includes(row.k)?'05':'04'));
 options($('chart'),figs.map(([group,n],i)=>[groups[group]+' / '+n,i]),Math.max(0,j));figure()
}
$('raw').onchange=table;$('rg').onchange=()=>filter();$('rn').onchange=table;$('chart').onchange=figure;
$('save').onclick=()=>download($('figure').src,$('figure').alt+'.png');
$('csv').onclick=()=>{let u=URL.createObjectURL(new Blob(['\uFEFF'+sheet.map(r=>r.map(v=>JSON.stringify(String(v)).replaceAll(String.fromCharCode(92,34),String.fromCharCode(34,34))).join(',')).join('\r\n')],{type:'text/csv;charset=utf-8'}));download(u,'CycleLab_'+groups[$('rg').value]+'.csv');setTimeout(()=>URL.revokeObjectURL(u),2000)};
$('res').onclick=$('compare').onclick=()=>{if(!job){playing=false;controls()}options($('rg'),Object.entries(groups).map(([k,n])=>[n,k]),row.g);filter(row.n);$('results').showModal();$('results').scrollTop=0};
requestAnimationFrame(loop);choose(first('swarm','mixed','M'),6.8,true).catch(e=>toast(String(e)));
