function canvas(node){
 let w=node.clientWidth,h=node.clientHeight,r=Math.min(devicePixelRatio,2);
 if(node.width!==Math.round(w*r)||node.height!==Math.round(h*r)){node.width=Math.round(w*r);node.height=Math.round(h*r)}
 let c=node.getContext('2d');c.setTransform(r,0,0,r,0,0);c.clearRect(0,0,w,h);return [c,w,h]
}
const {sin,cos,PI,hypot}=Math;
function height(x){
 function step(a,b){return .5*(1-cos(PI*clamp((x-a)/b,0,1)))}
 return step(10,18)-step(33,18)+.18*(step(54,5)-step(59,5))+.24*(step(64,5)-step(69,5))+.18*(step(74,5)-step(79,5))+.55*(step(87,12)-step(99,12))
}
function draw(p,i){
 const [c,W,H]=canvas($('world'));if(!W||!H)return;
 const lead=p[0],multi=p.length>1,rugged=!multi&&terrain.includes(row.k),ground=rugged?height:()=>0;
 let road=data.road,wide=multi?3.25:rugged?3:2.05;
 if(!data.map){
  const a=road.slice(0,Math.min(road.length,row.g==='convoy'||row.g==='triangle'||row.g==='swarm'?320:road.length));
  let xs=a.map(q=>q[0]),ys=a.map(q=>q[1]),x1=Math.min(...xs),x2=Math.max(...xs),y1=Math.min(...ys),y2=Math.max(...ys);
  data.map={a,mx:(x1+x2)/2,my:(y1+y2)/2,dx:x2-x1+9,dy:y2-y1+9};
  data.lane=road.map(([x,y],j)=>{let q=road[Math.min(j+1,road.length-1)],v=road[Math.max(0,j-1)],a=Math.atan2(q[1]-v[1],q[0]-v[0]);return [x,y,-sin(a),cos(a)]})
 }
 let {mx,my,dx,dy}=data.map,alpha=cam===0?.68+turn:0,heading=cam===2?0:lead[2]-alpha,co=cos(heading),si=sin(heading),incl=cam===0?.56:1,up=cam===0?.83:0;
 let X=cam===2?mx:lead[0],Y=cam===2?my:lead[1],Z=ground(X),s=zoom*(cam===2?Math.min((W-38)/dx,(H-135)/dy):Math.min(W/(multi?11:7.6),H/(multi?8.1:6.3)));
 const px=cam===2?W*.5:W*(multi?.58:.44),py=cam===2?H*.53:H*(cam===0?(multi?.47:.57):.53);
 function P(x,y,z=0){let a=x-X,b=y-Y;return [px+s*(co*a+si*b),py-s*(incl*(co*b-si*a)+up*(ground(x)-Z+z))]}
 function path(points,color,l=1,fill=false){
  if(points.length<2)return;
  c.beginPath();c.moveTo(...points[0]);for(let i=1;i<points.length;i++)c.lineTo(...points[i]);
  if(fill){c.closePath();c.fillStyle=color;c.fill()}else{c.strokeStyle=color;c.lineWidth=l;c.stroke()}
 }
 function dot([x,y],r,color){c.fillStyle=color;c.beginPath();c.arc(x,y,r,0,2*PI);c.fill()}
 const bg=c.createLinearGradient(0,0,0,H);bg.addColorStop(0,'#102639');bg.addColorStop(.55,'#112a3c');bg.addColorStop(1,'#0a1928');c.fillStyle=bg;c.fillRect(0,0,W,H);
 let rad=Math.min(250,Math.ceil((W+H)/s*1.5)),step=s<12?5:1;
 for(let n=-rad;n<rad;n+=step){
  let x=Math.floor(X/step)*step+n,y=Math.floor(Y/step)*step+n;
  path([P(x,Y-rad),P(x,Y+rad)],x%5?'#183548':'#204053',.9);
  path([P(X-rad,y),P(X+rad,y)],y%5?'#183548':'#204053',.9)
 }
 const lane=f=>data.lane.map(([x,y,n,m])=>P(x+f*n,y+f*m));
 c.lineJoin='round';c.lineCap='round';
 if(cam!==2){
  path([...lane(wide),...lane(-wide).reverse()],'#24374a',1,true);
  for(let a of [-1,1]){
   path(lane(a*wide),'#4a7185',Math.max(1,s*.035));path(lane(a*(wide-.12)),'#b5cddd88',s*.018);
   let ls=lane(a*(wide+.16));for(let j=0;j<ls.length-3;j+=8){path([ls[j],ls[j+1]],'#5ce0c690',Math.max(1,.07*s))}
  }
 }else path(lane(0),'#304963',Math.max(3,s*wide*2));
 c.setLineDash([Math.max(5,s*.44),Math.max(5,s*.45)]);path(lane(0),'#b3cada88',Math.max(1.2,s*.023));c.setLineDash([]);
 if(multi){path([P(...p[1].slice(0,2)),P(lead[0],lead[1]),P(p[2][0],p[2][1]),P(p[1][0],p[1][1])],'#a0dcd865',1.2)}
 for(let j=0;j<p.length;j++){
  let trail=data.cars[j].slice(cam===2?0:Math.max(0,i-65),i+1).map(q=>P(q[0],q[1],.018));
  path(trail,colors[j]+'27',8);path(trail,colors[j]+'bc',2.2)
 }
 const objects=data.obs.map((q,j)=>q.length>3?[lead[19+2*j],lead[20+2*j]]:q);
 objects.forEach(([x,y],k)=>{
  let [u,v]=P(x,y);if(u< -s||u>W+s||v< -s||v>H+2*s)return;
  if(cam!==0){dot([u,v],Math.max(4,s*.55),'#ff7356');return}
  let ring=z=>Array.from({length:36},(_,i)=>P(x+.55*cos(i*PI/18),y+.55*sin(i*PI/18),z));
  if(multi){
   for(let [a,b,col] of [[0,1.5,'#ba4937'],[.25,.38,'#ffd8be'],[1,1.13,'#fff0d7']]){
    let g=c.createLinearGradient(u-.55*s,0,u+.55*s,0);g.addColorStop(0,col);g.addColorStop(.38,a?'#ffffff':'#ff805c');g.addColorStop(1,a?'#b7bcc2':'#7c362d');c.fillStyle=g;c.fillRect(u-s*.55,v-b*up*s,1.1*s,(b-a)*up*s);path(ring(a),col,1,true);path(ring(b),a?'#c45638':'#ff996f',1,true)
   }
   path(ring(1.5),'#ffbd8f',1.6)
  }else{
   let box=z=>[[-.6,-.55],[.6,-.55],[.6,.55],[-.6,.55]].map(([a,b])=>P(x+a,y+b,z));
   let a=box(0),b=box(1.45);for(let n of [0,3,1,2]){let j=(n+1)%4;path([a[n],a[j],b[j],b[n]],n%2?'#a44330':'#de6441',1,true)}path(b,'#fc9a74',1,true)
  }
 });
 function bike(q,j){
  let [x,y,h,r]=q,col=colors[j],origin=P(x,y);
  if(cam===2){dot(origin,7,'#06192c');dot(origin,5,col);return}
  const A=cos(h),B=sin(h),cr=cos(r),sr=sin(r);
  function m(dx,z,l=0){let b=l*cr-z*sr;return P(x+dx*A-b*B,y+dx*B+b*A,z*cr+l*sr+.015)}
  let line=(a,b,w,ink)=>path([m(...a),m(...b)],ink,Math.max(1,s*w));
  c.save();c.translate(...origin);c.rotate(-Math.atan2(sin(h-heading)*incl,cos(h-heading)));c.scale(s,s);c.fillStyle='#02080e85';c.beginPath();c.ellipse(0,0,.88,.15,0,0,PI*2);c.fill();c.restore();
  if(cam===1){
   line([-.68,0],[.67,0],.17,'#05111a');line([-.49,0],[.47,0],.115,col);line([.41,0,-.31],[.41,0,.31],.07,col);line([-.31,0],[-.12,0],.2,'#96adbf');dot(m(.6,0),s*.065,'#fff')
  }else{
   for(const u of [-.5,.5]){
    let wheel=(a,b)=>m(u+b*cos(a),.30+b*sin(a),u>0?b*cos(a)*sin(q[13]||q[18]||0):0);
    let rim=b=>Array.from({length:41},(_,i)=>wheel(i*PI/20,b));
    path(rim(.275),'#07101b',.094*s);path(rim(.254),'#b2c4d6',.024*s);path(rim(.30),'#536475',.014*s);
    for(let k=0;k<10;k++)path([m(u,.30),wheel(k*PI/5-t*q[4]/.3,.24)],'#92a8bb',Math.max(.7,.011*s));
    dot(m(u,.3),.048*s,'#dce6eb')
   }
   for(const [a,b] of [[[-.5,.3],[-.15,.7]],[[-.5,.3],[.04,.32]],[[.04,.32],[.34,.72]],[[.34,.72],[-.15,.7]],[[-.15,.7],[.04,.32]],[[.5,.3],[.34,.72]]]){
    line(a,b,.08,'#091420');line(a,b,.055,col)
   }
   line([-.15,.68],[-.21,.89],.036,'#c8d4e1');line([-.32,.89],[-.10,.89],.066,'#061322');
   line([.34,.72],[.31,.94],.055,'#a6bfce');line([.31,.94,-.3],[.31,.94,.3],.045,'#d5eaf8');
   line([-.11,.55],[.22,.58],.13,'#091421');line([-.06,.575],[.14,.585],.022,col);dot(m(.36,.81),.04*s,'#fff7d2');dot(m(-.41,.47),.03*s,'#ff7754')
  }
  if(s>32){let [u,v]=m(0,1.14);c.fillStyle='#071520e8';c.beginPath();c.roundRect(u-19,v-15,38,20,6);c.fill();c.fillStyle=col;c.font='bold 12px Consolas';c.textAlign='center';c.fillText(['01','02','03'][j],u,v)}
 }
 p.map((q,j)=>[q,j]).sort((a,b)=>P(a[0][0],a[0][1])[1]-P(b[0][0],b[0][1])[1]).forEach(([q,j])=>bike(q,j));
 if(cam!==2&&W>460){
  const mw=Math.min(W*.23,170),mh=88,ox=W-mw-16,oy=16;
  c.fillStyle='#081523e8';c.beginPath();c.roundRect(ox,oy,mw,mh,10);c.fill();c.strokeStyle='#425e73';c.lineWidth=1;c.stroke();
  let z=Math.min((mw-16)/dx,(mh-24)/dy),map=(x,y)=>[ox+mw/2+z*(x-mx),oy+mh/2+6-z*(y-my)];
  path(data.map.a.map(q=>map(...q)),'#607c97',2.4);
  for(let q of objects){let a=map(...q);if(a[1]>oy+12&&a[1]<oy+mh-5)dot(a,3,'#ff845e')}
  path(data.cars[0].slice(0,i+1).map(q=>map(q[0],q[1])),colors[0],1.8);dot(map(lead[0],lead[1]),4,'#edffff');
  c.fillStyle='#98b6c8';c.font='10px Consolas';c.textAlign='left';c.fillText('ROUTE',ox+9,oy+15)
 }
}
