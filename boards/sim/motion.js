/* 旧示教的离线运动学回放。所有长度 mm，角度 deg，时间 s。绝不读取或写入串口。 */
'use strict';
const Kinematics = (() => {
  const rad=Math.PI/180, norm=Math.hypot, clamp=(x,l,h)=>Math.min(h,Math.max(l,x));
  // 照片中耳片下表面贴着碳板上表面。两高度来自替代网格，不能当作实测标定。
  const mount={deckTop:80.3213,earBase:72.3213};
  mount.dy=mount.deckTop-mount.earBase;
  const cfg={x0:57923,z0:36145,xPick:44805,zPick:6577,high:64000,home:-180,pick:-236.6,drop:-117.6,
    xPer:-Math.PI*39,zPer:80,side:10.55,turn:182.5,diameter:76,half:1644,closed:2133,slots:[2500,1640,774],
    restS:165.46518,cupFloor:94.3213+mount.dy,gripToBase:107.5};
  // 水平向量用 [左,前]。第 1 槽暂取 CAD 快照中离云台最远的杯位，非实测初相。
  const tray=[139.5,-10], cups=[[51.42175,7.5368],[-19.20996,-48.32161],[-32.2118,40.7848]];
  function rotate([l,f],a){const c=Math.cos(a*rad),s=Math.sin(a*rad);return [c*l+s*f,c*f-s*l]}
  function slot(i,a){const [l,f]=rotate(cups[i],a);return [l+tray[0],f+tray[1]]}
  const target=slot(0,0);
  const s0=Math.sqrt(norm(...target)**2-cfg.side**2);
  const theta0=(Math.atan2(...target)-Math.atan2(cfg.side,s0))/rad;
  const yawZero=cfg.drop-theta0;
  const trayAngle=us=>us>=1640?(us-2500)*120/860:-120+(us-1640)*120/866;
  const trayUS=a=>a>=-120?2500+a*860/120:1640+(a+120)*866/120;
  function position(s){
    const dx=(s.x-cfg.x0)*cfg.xPer/65536, dz=(s.z-cfg.z0)*cfg.zPer/65536;
    const theta=s.dm-yawZero, reach=s0+dx, [l,f]=rotate([cfg.side,reach],theta);
    return {dx,dz,reach,theta,l,f,base:cfg.cupFloor+dz,tray:trayAngle(s.us)};
  }
  const home={x:57923,z:36145,dm:-180,grip:1644,us:2500};
  const pick=position({...home,x:cfg.xPick,z:cfg.zPick,dm:cfg.pick});
  // 夹爪开度与指端转角未实测。半开取 CAD 姿态，闭合按锥体与指弧的近似接触位。
  function jaw(us){return us>=cfg.half?-(us-cfg.half)*39.3/489:(cfg.half-us)*32/489}
  function body(f,l,deg){
    const r=deg*rad*cfg.turn;
    return [f+l-r,f-l+r,f-l-r,f+l+r];
  }
  function pulses(dist){return dist.map((x,i)=>Math.round(Math.abs(x)*3200/(Math.PI*cfg.diameter))*Math.sign(x)*(i%2?-1:1))}
  function plan(mode){
    const steps=[]; let total=0;
    let from={...home,forward:0,left:0,turn:0,spread:0,spin:0};
    function add(name,duration,change,extra={}){
      const to={...from,...change};
      const end=Math.round((total+duration)*1000)/1000;
      steps.push({name,from,to,start:total,end,duration,...extra});
      total=end;from=to;
    }
    if(mode==='rear'||mode==='wheel'){
      add(mode==='rear'?'车尾模块分离':'抽出电机轴和轮毂',2.6,{spread:100});
      add('分解视图',1.7,{});
      add('组件复位',2.6,{spread:0});
      if(mode==='wheel')add('麦轮旋转一圈',4,{spin:360});
    }else if(mode==='drive'){
      const wheels=[0,0,0,0];
      for(const [name,fw,lt,angle,d] of [['直行',230,0,0,2],['向左横移',0,185,0,1.7],['原地左转',0,0,90,2.4],['向左后斜移',-185,230,0,3.1],['回正车头',0,0,-90,2.4]]){
        const [dl,df]=rotate([lt,fw],from.turn),travel=body(fw,lt,angle);
        add(name,d,{forward:from.forward+df,left:from.left+dl,turn:from.turn+angle},
          {wheels:wheels.slice(),travel,fw,lt,angle});
        travel.forEach((x,i)=>wheels[i]+=x);
      }
    }else if(mode==='mount'){
      add('第一槽转向第二槽',2.4,{us:cfg.slots[1]});
      add('第二槽停留',.8,{});
      add('第二槽转向第三槽',2.4,{us:cfg.slots[2]});
    }else{
      const n=mode==='three'?3:1;
      for(let i=0;i<n;i++){
        const step=(name,d,m,hold='waiting')=>add(name,d,m,{i,hold});
        if(!i)step('抬升至转运高度',1.25,{z:cfg.high});
        step('伸臂并转向取料点',i?3.4:1.9,{x:cfg.xPick,dm:cfg.pick});
        step('下降取料',2.15,{z:cfg.zPick});
        step('夹紧物料',.6,{grip:cfg.closed});
        step('带料抬升',2.15,{z:cfg.high},'attached');
        step('收臂并转向料盘',3.4,{x:cfg.x0,dm:cfg.drop},'attached');
        step('下降至料槽',1.25,{z:cfg.z0},'attached');
        step('松爪放料',.6,{grip:cfg.half},'released');
        step('抬升避让',1.25,{z:cfg.high},'released');
        if(i<2)step('转到第'+(i+2)+'槽',1.65,{us:cfg.slots[i+1]},'released');
      }
    }
    return {mode,total,steps};
  }
  function sample(plan,t){
    t=clamp(t,0,plan.total);
    const index=plan.steps.findIndex(s=>s.end>t),j=index<0?plan.steps.length-1:index;
    const step=plan.steps[j],q=clamp((t-step.start)/step.duration,0,1),u=q*q*(3-2*q);
    const s={};
    for(const k in step.from)s[k]=step.from[k]+(step.to[k]-step.from[k])*u;
    const wheels=step.travel?step.travel.map((d,i)=>step.wheels[i]+d*u):[0,0,0,0];
    const p=position(s);
    const items=[];
    if(step.hold){
      for(let i=0;i<step.i+(step.hold==='released'?1:0);i++){
        const [l,f]=slot(i,p.tray);items.push({l,f,base:cfg.cupFloor});
      }
      if(step.hold!=='released')items.push(step.hold==='attached'?p:pick);
    }
    return {s,p,t,step,j,items,wheels,u,mode:plan.mode,done:t>=plan.total};
  }
  // 随杯壁等量上移取样面，重新切取四块保留的紫色支撑。输入为云台局部坐标。
  function sections(vertices,indices,y=98.5+mount.dy){
    const segs=[];
    for(let j=0;j<indices.length;j+=3){
      const pts=[];
      for(let k=0;k<3;k++){
        const a=3*indices[j+k],b=3*indices[j+(k+1)%3];
        if((vertices[a+1]<y)===(vertices[b+1]<y))continue;
        const r=(y-vertices[a+1])/(vertices[b+1]-vertices[a+1]);
        pts.push([vertices[a]+(vertices[b]-vertices[a])*r,vertices[a+2]+(vertices[b+2]-vertices[a+2])*r]);
      }
      if(pts.length===2)segs.push(pts);
    }
    return segs;
  }
  function supportGap(segs,theta,plate){
    let gap=Infinity;
    for(let i=0;i<3;i++){
      const [x,z]=rotate(slot(i,plate),-theta);
      for(const [[a,b],[c,d]] of segs){
        const dx=c-a,dz=d-b;
        const t=clamp(((x-a)*dx+(z-b)*dz)/(dx*dx+dz*dz||1),0,1);
        const min=norm(x-a-dx*t,z-b-dz*t),max=Math.max(norm(x-a,z-b),norm(x-c,z-d));
        gap=Math.min(gap,Math.max(0,min-29.17149,27.67149-max));
      }
    }
    return gap;
  }
  return {cfg,mount,home,rad,s0,yawZero,position,slot,pick,jaw,plan,sample,sections,supportGap,body,pulses,trayUS};
})();
if(typeof module!=='undefined')module.exports=Kinematics;
