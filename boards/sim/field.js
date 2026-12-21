/* 场地坐标 [世界 X, 世界 Y, 离地高度]，单位 mm，逆时针为正。
 * 路线独立于 mission.py，位置由几何构造，不向实车下发。 */
'use strict';
const ArenaPlan=(()=>{
 const K=typeof module!=='undefined'?require('./motion.js'):Kinematics;
 const {rad,cfg}=K;
 const dims={size:2400,corner:450,cc:425,ring:41.5,raw:[0,1279],starts:[[1052,1052],[1052,-1052]],
   obstacles:[[700,-700],[-600,750]],rough:[0,-1127],stage:[-1127,0],qr:[1050,0,300],height:76};
 const colors=['green','black','yellow','yellow','black','green'];
 const roughSlots=[3,2,1,3,1,2],stageSlots=[3,2,1,1,2,3];
 const stations={raw:[10.55,982,90],rough:[0,-917,-90],stage:[-917,0,-180]};
 const rotate=([x,y],a)=>[x*Math.cos(a*rad)-y*Math.sin(a*rad),x*Math.sin(a*rad)+y*Math.cos(a*rad)];
 const add=([x,y],[u,v])=>[x+u,y+v];
 const pivot=s=>add([s.forward,s.left],rotate([-6.5,-50],s.turn));
 const baseAt=([x,y,a])=>[...add([x,y],rotate([6.5,50],a)),a];
 function ring(zone,n){return zone==='rough'?[(2-n)*150,-1127,6]:[-1127,(n-2)*150,6]}
 function raw(i,a){return [...add(dims.raw,rotate([100,0],90+i%3*120+a)),90]}
 const height=205;
 function ik([x,y]){
   const d=Math.hypot(x,y),r=Math.sqrt(d*d-cfg.side**2);
   if(!(d>=110.2&&d<=286.74))throw Error('演示目标超出导轨支撑估算范围 '+d);
   return {reach:r,theta:(Math.atan2(y,x)-Math.atan2(cfg.side,r))/rad};
 }
 function plan(){
   const steps=[],marks={},nav=[],locations=['raw','raw','raw','hidden','hidden','hidden'];
   const carry={reach:137,theta:0,h:height};
   // 选择起始相位，让黑色物料的顶面落在白盘内侧，便于与深色边框区分。
   let s={...K.home,...carry,forward:1052,left:1052,turn:-90,table:-120},time=0,batch=1,zone='home',wheels=[0,0,0,0];
   function step(name,dur,change={},trip=[0,0,0]){
     const to={...s,...change},end=Math.round((time+dur)*1000)/1000;
     const travel=K.body(...trip);
     steps.push({name,start:time,end,duration:end-time,from:s,to,zone,batch,loc:locations.slice(),travel,wheels:wheels.slice()});
     wheels=wheels.map((x,i)=>x+travel[i]);time=end;s=to;
   }
   function goto(x,y,yaw,label){
     const da=(yaw-s.turn+540)%360-180;
     if(Math.abs(da)>.01)step('底盘转向',Math.abs(da)/75,{turn:s.turn+da},[0,0,da]);
     const [f,l]=rotate([x-s.forward,y-s.left],-s.turn);
     const distance=Math.hypot(f,l);
     if(distance>.01){
       nav.push([[s.forward,s.left],[x,y]]);
       step(label,distance/335,{forward:x,left:y},[f,l,0]);
     }
   }
   function look(key,xy){
     const target=ik([xy[0]-35.20,xy[1]]);
     step('调整下视相机',.74,{...target,h:235,grip:zone==='raw'?1155:1644});
     marks[key]=time;step('观察 · '+({raw:'转盘物料',rough:'粗加工环位',stage:'暂存环位'}[zone]),1.85);
   }
   function target(loc,i){
     if(loc.startsWith('slot')){
       const [l,f]=K.slot(Number(loc.slice(-1)),K.position(s).tray);
       return [f,l,cfg.cupFloor+4.81];
     }
     const [x,y,z]=loc==='raw'?raw(i,s.table):ring(loc,(loc==='stage'?stageSlots:roughSlots)[i]);
     const [cx,cy]=pivot(s);
     return [...rotate([x-cx,y-cy],-s.turn),z+(loc==='stage'&&i>=3?76:0)];
   }
   function transfer(i,dest){
     const source=locations[i],deck=source.startsWith('slot')?source:dest;
     const us=cfg.slots[Number(deck.slice(-1))];
     if(s.us!==us)step('抬高换槽',Math.abs(us-s.us)/970,{us});
     for(const picking of [true,false]){
       const loc=picking?source:dest,p=target(loc,i);
       step(picking?'转向取料点':'转向放料点',.83,ik(p));
       step(picking?'下降取料':'下降放料',.63,{h:p[2]});
       step(picking?'夹紧':'释放',.34,{grip:picking?2133:1644});
       locations[i]=picking?'tool':dest;
       step('抬升避让',.63,{h:height});
     }
   }
   marks.home=0;
   step('启停区 1',.9);
   zone='transit';goto(700,1052,-90,'移出启停区');goto(700,0,-90,'前往扫码位');
   zone='qr';marks.qr=time;step('扫码 · 侧视相机',2.15);
   for(batch=1;batch<=2;batch++){
     const offset=(batch-1)*3;
     zone='transit';
     goto(0,0,s.turn,'进入中间车道');
     goto(...baseAt(stations.raw),'驶向原料转盘');
     zone='raw';
     if(batch===2){
       step('转盘复位',1.3,{table:-480});
       for(let j=3;j<6;j++)locations[j]='raw';
     }
     look('raw'+batch,[310,10.55]);
     step('调整转运高度',.36,{h:height,grip:1644});
     for(let j=0;j<3;j++){
       const angle=-180-120*j-360*(batch-1);
       if(s.table!==angle)step('原料盘转位',.88,{table:angle});
       transfer(offset+j,'slot'+j);
     }
     step('收臂转运',.8,carry);
     zone='transit';goto(0,0,-90,'返回中间车道');goto(...baseAt(stations.rough),'驶向粗加工区');
     zone='rough';look('rough'+batch,[210,0]);step('调整转运高度',.36,{h:height});
     for(let j=0;j<3;j++)transfer(offset+j,'rough');
     step('加工停留',.85);
     for(let j=0;j<3;j++)transfer(offset+j,'slot'+j);
     step('收臂转运',.8,carry);
     zone='transit';goto(0,0,-90,'返回中间车道');goto(...baseAt(stations.stage),'驶向暂存区');
     zone='stage';look('stage'+batch,[210,0]);step('调整转运高度',.36,{h:height});
     for(let j=0;j<3;j++)transfer(offset+j,'stage');
     step('收臂转运',.8,carry);
   }
   batch=2;zone='transit';goto(0,0,0,'驶向中央');goto(0,1052,90,'沿中线返回');goto(1052,1052,0,'返回启停区');
   zone='home';step('回到启停区',1);
   return {mode:'field',total:time,steps,marks,nav};
 }
 function sample(plan,t,offsets={}){
   t=Math.min(plan.total,Math.max(0,t));
   let j=plan.steps.findIndex(e=>e.end>t);if(j<0)j=plan.steps.length-1;
   const step=plan.steps[j],q=Math.min(1,Math.max(0,(t-step.start)/step.duration)),u=q*q*(3-2*q);
   const s={};
   for(const k of Object.keys(step.from))s[k]=step.from[k]+(step.to[k]-step.from[k])*u;
   Object.assign(s,offsets);
   const [cx,cy]=pivot(s);
   const point=([f,l])=>add([cx,cy],rotate([f,l],s.turn));
   const [f,l]=rotate([s.reach,cfg.side],s.theta);
   const p={l,f,base:s.h-4.81,reach:s.reach,theta:s.theta,tray:K.position(s).tray};
   const blocks=step.loc.map((where,i)=>{
     if(where==='hidden')return null;
     if(where==='tool')return [...point([f,l]),s.h];
     if(where==='raw')return raw(i,s.table);
     if(where==='stage'||where==='rough'){
       const xyz=ring(where,where==='stage'?stageSlots[i]:roughSlots[i]);
       if(where==='stage'&&i>=3)xyz[2]+=76;return xyz;
     }
     const [left,front]=K.slot(Number(where.slice(-1)),p.tray);
     return [...point([front,left]),cfg.cupFloor+4.81];
   });
   return {s,p,t,j,step,u,blocks,items:[],wheels:step.travel.map((d,i)=>step.wheels[i]+d*u),done:t>=plan.total,mode:'field'};
 }
 return {dims,colors,plan,sample,raw,ring,rotate};
})();
if(typeof module!=='undefined')module.exports=ArenaPlan;
