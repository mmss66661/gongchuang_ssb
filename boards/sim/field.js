/* 2027 智能搬运初赛，图 1～5、表 2～3。单位 mm、s、度。
 * 轨迹是可回放的几何预演。转盘时钟与车体、机械臂、识别服务完全独立。 */
'use strict';
const ArenaPlan=(()=>{
 const K=typeof module!=='undefined'?require('./motion.js'):Kinematics;
 const {rad,cfg}=K;
 const dims={size:2400,cross:400,corner:450,cc:425,starts:[[1050,1050],[1050,-1050]],
   rough:[0,-1125],stage:[-1125,0],panel:[580,150],rings:[53,58,65,75,85,95],line:1.5,
   qrSize:80,qrBoard:[297,210],height:60,bottom:50,top:30,band:8,disc:300,pcd:200};
 const defaults={period:8,dir:-1,pauses:0,dwell:1,phase:0,error:0,start:1,
   rawX:0,overlap:80,tableH:90,qrY:0,qrH:105,task:'452+321+254+312',
   slots:[0,1,2,0,1,2],obstacles:[[-872,735],[-845,-820]]};
 const names=['','red','yellow','blue','green','black','lightblue'];
 const rotate=([x,y],a)=>[x*Math.cos(a*rad)-y*Math.sin(a*rad),x*Math.sin(a*rad)+y*Math.cos(a*rad)];
 const add=([x,y],[u,v])=>[x+u,y+v];
 const pivot=s=>add([s.forward,s.left],rotate([-6.5,-50],s.turn));
 const baseAt=([x,y,a])=>[...add([x,y],rotate([6.5,50],a)),a];
 const mod=(n,m)=>((n%m)+m)%m;
 function ring(zone,n){return zone==='rough'?[(2-n)*150,dims.rough[1],6]:[dims.stage[0],(n-2)*150,6]}
 function layout(options={}){
   const opt={...defaults,...options};
   for(const [k,a,b] of [['period',6,10],['pauses',0,3],['dwell',0,60],['rawX',-100,100],
        ['qrY',-100,100],['overlap',75,85],['tableH',80,100],['error',-10,10],['qrH',105,500]]){
      if(!Number.isFinite(opt[k])||opt[k]<a||opt[k]>b)throw Error('参数越界 '+k);
   }
   if(![-1,1].includes(opt.dir)||![1,2].includes(opt.start)||!Number.isInteger(opt.pauses)||
      !Number.isFinite(opt.phase)||opt.phase<0)throw Error('工况参数错误');
   const groups=opt.task.split('+');
   if(groups.length!==4||groups.some((x,i)=>!(i%2?/^[1-3]{3}$/:/^[1-6]{3}$/).test(x)||new Set(x).size!==3)||
      [...groups[0]].sort().join('')!==[...groups[2]].sort().join(''))throw Error('任务码格式错误');
   for(const n of [0,3])if(opt.slots.slice(n,n+3).slice().sort().join('')!=='012')throw Error('转盘摆位重复');
   const colors=Array.from(groups[0]+groups[2],c=>names[Number(c)]);
   const roughSlots=Array.from(groups[1]+groups[3],Number);
   const stageSlots=colors.map(c=>roughSlots[colors.indexOf(c)]);
   return {...opt,colors,roughSlots,stageSlots,raw:[opt.rawX,1350-opt.overlap],qr:[1200,opt.qrY,opt.qrH]};
 }
 function draw(tasks,rand=Math.random,stops=defaults){
   const int=(lo,hi)=>lo+Math.floor(rand()*(hi-lo+1));
   function mix(seq){
     const p=seq.slice();
     for(let i=p.length-1;i>0;i--){const j=int(0,i);[p[i],p[j]]=[p[j],p[i]]}
     return p;
   }
   // 抽签样例限制在预演路线以外的灰色车道，实际比赛数量和位置由现场决定。
   const anchors=[[-938,-850],[-909,804],[487,907],[450,-933],[-463,-861]];
   const obstacles=mix(anchors).slice(0,int(1,4))
     .map(([x,y])=>[x+int(-44,44),y+int(-44,44)]);
   const period=int(60,100)/10,{pauses,dwell}=stops;
   return {task:tasks[int(0,tasks.length-1)],slots:[...mix([0,1,2]),...mix([0,1,2])],
     start:int(1,2),dir:rand()<.5?-1:1,period,pauses,dwell,phase:rand()*(period+pauses*dwell),error:int(-20,20)/10,
     rawX:int(-100,100),qrY:int(-100,100),overlap:int(75,85),tableH:int(80,100),obstacles};
 }
 // 三个经过场内中线的候选停车点，每圈可选 0 / 1 / 2 / 3 次停留。
 // period 仅含转动时间。停留增加周期，绝不由夹爪、任务阶段或帧率决定。
 function clock(o){
   const leg=o.period/3,cycle=o.period+o.pauses*o.dwell;
   const dwell=[0,1,2].map(i=>i<o.pauses?o.dwell:0);
   const begin=[0,leg+dwell[0],2*leg+dwell[0]+dwell[1]];
   function at(time){
     const t=time+o.phase,rev=Math.floor(t/cycle),u=t-rev*cycle;
     const k=u<begin[1]?0:u<begin[2]?1:2;
     const d=u-begin[k]-dwell[k];
     return {angle:-180+(o.pauses?o.error:0)+o.dir*(360*rev+120*(k+Math.max(0,d)/leg)),
             moving:d>=0,dwellLeft:Math.max(0,-d),cycle};
   }
   function capture(i,earliest){
     const k=mod(-o.dir*o.slots[i],3);
     const base=begin[k]+dwell[k]/2-o.phase;
     return base+cycle*Math.ceil((earliest-base)/cycle);
   }
   return {at,capture,cycle};
 }
 function raw(o,i,a){return [...add(o.raw,rotate([dims.pcd/2,0],90+o.slots[i]*120+a)),o.tableH]}
 const height=205;
 function ik([x,y]){
   const d=Math.hypot(x,y),r=Math.sqrt(d*d-cfg.side**2);
   if(!(d>=110.2&&d<=286.74))throw Error('演示目标超出导轨支撑估算范围 '+d);
   return {reach:r,theta:(Math.atan2(y,x)-Math.atan2(cfg.side,r))/rad};
 }
 function relative(s,[x,y,z]){
   const [cx,cy]=pivot(s);
   return [...rotate([x-cx,y-cy],-s.turn),z];
 }
 function plan(options={}){
   const o=layout(options),spin=clock(o);
   const steps=[],marks={},nav=[],locations=['raw','raw','raw','hidden','hidden','hidden'];
   const carry={reach:137,theta:0,h:height},fold={reach:119,theta:0,h:110};
   // 主点偏下，光轴向近侧偏置 19 mm，给进入场内的物料留画幅。
   const rawView=[297-19,cfg.side],lensOffset=35.20;
   const [homeX,homeY]=dims.starts[o.start-1],homeYaw=o.start===1?90:0;
   let s={...K.home,...fold,forward:homeX,left:homeY,turn:homeYaw},time=0,batch=1,zone='home',wheels=[0,0,0,0];
   let picked=0,placed=0;
   function step(name,dur,change={},trip=[0,0,0],follow=null){
     if(dur<1e-6)return;
     const to={...s,...change},end=time+dur;
     const travel=K.body(...trip);
     steps.push({name,start:time,end,duration:dur,from:s,to,zone,batch,loc:locations.slice(),travel,wheels:wheels.slice(),follow,picked,placed});
     wheels=wheels.map((x,i)=>x+travel[i]);time=end;s=to;
   }
   function goto(x,y,yaw,label){
     const da=mod(yaw-s.turn+180,360)-180;
     if(Math.abs(da)>.01)step('底盘转向',Math.abs(da)/72,{turn:s.turn+da},[0,0,da]);
     const [f,l]=rotate([x-s.forward,y-s.left],-s.turn);
     const distance=Math.hypot(f,l);
     if(distance>.01){
       nav.push([[s.forward,s.left],[x,y]]);
       step(label,Math.max(Math.abs(f+l),Math.abs(f-l))/285,{forward:x,left:y},[f,l,0]);
     }
   }
   function look(key,xy){
     const target=ik([xy[0]-lensOffset,xy[1]]);
     step('调整下视相机',.74,{...target,h:235,grip:zone==='raw'?1155:1644});
     marks[key]=time;step('观察 · '+({raw:'转盘物料',rough:'粗加工环位',stage:'暂存环位'}[zone]),1.85);
   }
   function target(loc,i){
     if(loc.startsWith('slot')){
       const [l,f]=K.slot(Number(loc.slice(-1)),K.position(s).tray);
       return [f,l,cfg.cupFloor+4.81];
     }
     const point=ring(loc,(loc==='stage'?o.stageSlots:o.roughSlots)[i]);
     if(loc==='stage'&&i>=3)point[2]+=dims.height;
     return relative(s,point);
   }
   function intercept(i){
     // 预判目标到达场内一侧的时刻。下降和闭爪时按转盘实际相位连续追踪。
     const aim=t=>ik(relative(s,raw(o,i,spin.at(t).angle)));
     const reach=.84,lower=.56,close=.24;
     const at=spin.capture(i,time+reach+lower+close);
     // 换槽后若时间充裕，先将镜头转回原料区，避免等料时一直俯拍车载料盘。
     if(i%3!==0&&at-time-reach-lower-close>1.1){
       step('回看转盘',.74,{...ik([rawView[0]-lensOffset,rawView[1]]),h:235,grip:1155});
     }
     step('等待目标进入抓取区',at-time-reach-lower-close);
     step('预判转盘位置',reach,{...aim(at-lower-close),h:height,grip:1644});
     step('跟随下降',lower,{...aim(at-close),h:o.tableH},undefined,i);
     step('夹紧',close,{...aim(at),grip:2133},undefined,i);
   }
   function transfer(i,dest){
     const source=locations[i],deck=source.startsWith('slot')?source:dest;
     const us=cfg.slots[Number(deck.slice(-1))];
     if(s.us!==us)step('车载料盘换槽',Math.abs(us-s.us)/970,{us});
     for(const picking of [true,false]){
       const loc=picking?source:dest;
       if(loc==='raw')intercept(i);
       else{
         const point=target(loc,i);
         step(picking?'转向取料点':'转向放料点',.83,ik(point));
         step(picking?'下降取料':'下降放料',.63,{h:point[2]});
         step(picking?'夹紧':'释放',.34,{grip:picking?2133:1644});
       }
       locations[i]=picking?'tool':dest;
       if(!picking){if(dest.startsWith('slot'))picked++;else placed++}
       step('抬升避让',.63,{h:height});
     }
   }
   marks.home=0;step('启停区 '+o.start,.9);
   zone='transit';
   goto(875,homeY,homeYaw,'移出启停区');
   goto(875,o.qrY+6.5,90,'驶向二维码板');
   zone='qr';marks.qr=time;step('扫码 · 达妙外侧',2.15);
   step('展开机械臂',.76,carry);
   for(batch=1;batch<=2;batch++){
     const offset=(batch-1)*3;
     zone='transit';
     if(batch===1)goto(875,0,90,'驶向横向车道');
     goto(0,0,90,'进入中间车道');
     goto(0,920,90,'沿十字车道北行');
     goto(...baseAt([o.rawX+10.55,o.raw[1]-297,90]),'对准原料转盘');
     zone='raw';
     if(batch===2)for(let j=3;j<6;j++)locations[j]='raw';
     look('raw'+batch,rawView);
     for(let j=0;j<3;j++)transfer(offset+j,'slot'+j);
     step('收臂转运',.8,carry);
     zone='transit';goto(0,920,90,'驶离原料区');goto(0,0,90,'返回中间车道');
     goto(0,-895,-90,'驶向粗加工区');goto(50,-895,-90,'对准加工板');
     zone='rough';look('rough'+batch,[236.5,0]);step('调整转运高度',.36,{h:height});
     for(let j=0;j<3;j++)transfer(offset+j,'rough');
     step('加工停留',.85);
     for(let j=0;j<3;j++)transfer(offset+j,'slot'+j);
     step('收臂转运',.8,carry);
     zone='transit';goto(0,-895,-90,'驶离加工板');goto(0,0,-90,'返回中间车道');
     goto(-895,0,-180,'驶向暂存区');goto(-895,-50,-180,'对准暂存板');
     zone='stage';look('stage'+batch,[236.5,0]);step('调整转运高度',.36,{h:height});
     for(let j=0;j<3;j++)transfer(offset+j,'stage');
     step('收臂转运',.8,carry);
     zone='transit';goto(-895,0,-180,'驶离暂存板');goto(0,0,-180,'返回中间车道');
   }
   batch=2;goto(875,0,90,'前往右侧车道');goto(875,homeY,90,'返回启停区');
   step('收回机械臂',.8,fold);goto(homeX,homeY,homeYaw,'返回抽签起点');
   zone='home';step('回到启停区 '+o.start,1);
   return {mode:'field',total:time,steps,marks,nav,o,spin};
 }
 function sample(plan,t,offsets={}){
   t=Math.min(plan.total,Math.max(0,t));
   let j=plan.steps.findIndex(e=>e.end>t);if(j<0)j=plan.steps.length-1;
   const step=plan.steps[j],q=Math.min(1,Math.max(0,(t-step.start)/step.duration)),u=q*q*(3-2*q);
   const s={};
   for(const k of Object.keys(step.from))s[k]=step.from[k]+(step.to[k]-step.from[k])*u;
   const table=plan.spin.at(t),o=plan.o;s.table=table.angle;
   if(step.follow!==null)Object.assign(s,ik(relative(s,raw(o,step.follow,s.table))));
   Object.assign(s,offsets);
   const [cx,cy]=pivot(s);
   const point=([f,l])=>add([cx,cy],rotate([f,l],s.turn));
   const [f,l]=rotate([s.reach,cfg.side],s.theta);
   const p={l,f,base:s.h-4.81,reach:s.reach,theta:s.theta,tray:K.position(s).tray};
   const blocks=step.loc.map((where,i)=>{
     if(where==='hidden')return null;
     if(where==='tool')return [...point([f,l]),s.h];
     if(where==='raw')return raw(o,i,s.table);
     if(where==='stage'||where==='rough'){
       const xyz=ring(where,where==='stage'?o.stageSlots[i]:o.roughSlots[i]);
       if(where==='stage'&&i>=3)xyz[2]+=dims.height;return xyz;
     }
     const [left,front]=K.slot(Number(where.slice(-1)),p.tray);
     return [...point([front,left]),cfg.cupFloor+4.81];
   });
   return {s,p,t,j,step,u,blocks,table,items:[],wheels:step.travel.map((d,i)=>step.wheels[i]+d*u),done:t>=plan.total,mode:'field'};
 }
 return {dims,defaults,colors:layout().colors,layout,draw,plan,sample,raw,ring,rotate,pivot,clock};
})();
if(typeof module!=='undefined')module.exports=ArenaPlan;
