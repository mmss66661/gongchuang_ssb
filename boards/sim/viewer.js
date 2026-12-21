'use strict';
(async function run(){
 const $=id=>document.getElementById(id),K=Kinematics,{rad,cfg}=K,T=THREE;
 const scene=new T.Scene(),screen=$('scene'),canvas=$('model');
 const renderer=new T.WebGLRenderer({canvas,alpha:true,antialias:true});
 renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;
 renderer.setPixelRatio(Math.min(devicePixelRatio||1,1.7));
 const camera=new T.OrthographicCamera(-1,1,1,-1,1,5000);
 const v=(x,y,z)=>new T.Vector3(x,y,z);
 function group(parent,pos=[0,0,0]){const g=new T.Group();g.position.set(...pos);parent.add(g);return g}
 const mat=(color,metalness=.08,roughness=.58)=>new T.MeshStandardMaterial({color,metalness,roughness,side:T.DoubleSide});
 const colors={motor:mat(0x253142,.35),carbon:mat(0x1a2a36),plate:mat(0x344659,.25),steel:mat(0xa7b8c9,.46,.38),rail:mat(0x8295a9,.5,.35),
  purple:mat(0x8873e7),darkpurple:mat(0x6247c6),rubber:mat(0x1e2932),white:mat(0xf9f9fa),shine:mat(0xd3dfeb,.5,.3),
  board:mat(0x126e60),brass:mat(0xe6aa53,.45),red:mat(0xf44234),green:mat(0x12b88c),blue:mat(0x3884e8)};
 function mesh(parent,geo,m,pos){
   const o=new T.Mesh(geo,m);if(pos)o.position.set(...pos);
   o.castShadow=o.receiveShadow=true;parent.add(o);return o;
 }
 scene.add(new T.HemisphereLight(0xf8faff,0xc8d4f0,1.7));
 const lamp=new T.DirectionalLight(0xfff3df,2.22);lamp.position.set(-410,860,490);scene.add(lamp);
 lamp.castShadow=true;lamp.shadow.mapSize.set(1536,1536);
 Object.assign(lamp.shadow.camera,{left:-590,right:590,bottom:-590,top:590,near:100,far:2100});
 lamp.shadow.bias=-.00038;lamp.shadow.normalBias=.62;lamp.shadow.radius=2;
 const rim=new T.DirectionalLight(0xd5e7ff,1.58);rim.position.set(200,500,-400);scene.add(rim);
 const ground=mesh(scene,new T.PlaneGeometry(4600,4600),new T.ShadowMaterial({opacity:.165,color:0x213b56}));
 ground.rotation.x=-Math.PI/2;ground.castShadow=false;
 const grid=new T.GridHelper(4000,80,0x759da8,0x97b0bf);grid.material.transparent=true;
 grid.material.opacity=.32;grid.material.depthWrite=false;grid.position.y=.4;scene.add(grid);
 const car=group(scene,[0,4.81,0]),pivot=group(car,[-50,0,-6.5]);
 const {origins}=window.assembly;
 // 固定的安装耳、壳体和碳板共用车身坐标。只有上方输出轴、圆舵盘和料盘共用旋转节点。
 const mount=group(pivot,origins.tray);mount.position.y+=K.mount.dy;
 const rotor=group(mount);
 const root={base:group(car),deck:group(car),yaw:group(pivot),housing:group(mount),
   shaft:group(rotor),horn:group(rotor),tray:group(rotor),cargo:new T.Group()};
 root.lift=group(root.yaw);root.slide=group(root.lift);root.supports=group(root.yaw);
 for(const k of ['top','bottom'])root[k]=group(root.yaw,origins[k]);
 root.pinion=group(root.lift,origins.pinion);
 for(const k of ['servoGear','fingerL','fingerR'])root[k]=group(root.slide,origins[k]);
 let segments=[];
 async function unpack(data,nodes,materials){
   const src=Uint8Array.from(atob(data.mesh),c=>c.charCodeAt(0));
   const stream=new Blob([src]).stream().pipeThrough(new DecompressionStream('gzip'));
   const buf=await new Response(stream).arrayBuffer();
   let pos=0;
   for(const [node,material,n,m] of data.parts){
     const verts=Float32Array.from(new Int16Array(buf,pos,n*3),x=>x/64);pos+=n*6;
     const tri=new Uint16Array(buf,pos,m*3);pos+=m*6;
     if(node==='supports')segments=K.sections(verts,tri);
     const geo=new T.BufferGeometry();
     geo.setAttribute('position',new T.BufferAttribute(verts,3));geo.setIndex(new T.BufferAttribute(tri,1));geo.computeVertexNormals();
     mesh(nodes[node],geo,materials[material]);
   }
   if(pos!==buf.byteLength)throw Error('装配网格长度不符');
 }
 function palette(data){
   const result={};
   for(const [k,c] of Object.entries(data.colors)){
      const metal=['steel','gold','edge','foil','copper'].includes(k);
      result[k]=mat(parseInt(c,16),metal?.55:k==='enamel'?.21:.05,k==='screen'?.16:metal?.32:k==='enamel'?.34:.58);
   }
   return result;
 }
 const modules={
    rear:{pack:'电池与绑带',display:'后置主屏',power:'配电板',reg:'降压板',control:'主控板',keys:'八键板',monitor:'小屏',io:'转接板',cables:'线束示意'},
    wheel:{rim:'双侧轮片',roller:'八个滚子',axles:'轴承与销轴',flange:'圆孔轮毂',screws:'正面螺钉',lock:'侧面锁紧',dshaft:'电机 D 轴'}
 };
 const details=mode=>mode==='rear'||mode==='wheel';
 const rearGroup=group(car),wheelDemo=group(scene);
 const groups=(parent,dict)=>Object.fromEntries(Object.keys(dict).map(k=>{const o=group(parent);o.name=k;return [k,o]}));
 const rear=groups(rearGroup,modules.rear),wheelParts=groups(wheelDemo,modules.wheel);
 await Promise.all([unpack(window.assembly,root,colors),unpack(window.rearAssembly,rear,palette(window.rearAssembly)),
    unpack(window.wheel76Assembly,wheelParts,palette(window.wheel76Assembly))]);
 if(!segments.length)throw Error('缺少支撑截线');
 const enabled={};
 function toggleList(mode){
   $('layers').hidden=$('cadFiles').hidden=!details(mode);
   $('layers').replaceChildren();
   if(!details(mode))return;
   $('stepLink').href='rear/'+(mode==='rear'?'GC_Rear.step':'GC_Wheel76.step');
   $('renderLink').href='rear/'+(mode==='rear'?'Rear_preview.png':'Wheel_preview.png');
   for(const [k,name] of Object.entries(modules[mode])){
     const label=document.createElement('label'),input=document.createElement('input');
     input.type='checkbox';input.id='layer-'+k;input.checked=enabled[k]!==false;
     input.onchange=()=>{enabled[k]=input.checked;update()};
     label.append(input,name);$('layers').append(label);
   }
 }
  // 以模型孔心为准绘制示意紧固件。安装螺柱固定，舵盘的四颗螺钉随盘转。
 function fastener(parent,r,y0,y1,x,z,material,sides=24){
   mesh(parent,new T.CylinderGeometry(r,r,y1-y0,sides),material,[x,(y0+y1)/2,z]);
 }
 const ear=K.mount.earBase,bolts=group(root.housing);
 for(const x of [-5,5])for(const z of [-14,34]){
   fastener(bolts,1.45,ear-3,ear+3,x,z,colors.steel);
   fastener(bolts,2.65,ear+3,ear+4.5,x,z,colors.brass,12);
   fastener(bolts,1.20,ear+4.5,ear+4.58,x,z,colors.motor,6);
   fastener(bolts,2.8,ear-12,ear-3,x,z,colors.brass,6);
 }
 for(const [x,z] of [[-6.428,-2.771],[-2.771,6.428],[2.771,-6.428],[6.428,2.771]]){
   fastener(root.horn,1.37,86.92,94.32,x,z,colors.steel);
   for(let j=0;j<5;j++)fastener(root.horn,1.48,87+j*.49,87.21+j*.49,x,z,colors.shine);
   fastener(root.horn,2.25,94.32,95.38,x,z,colors.shine);
   fastener(root.horn,1.02,95.38,95.45,x,z,colors.motor,6);
 }
 const wheels=[],cargo=[];
 for(let i=0;i<4;i++){
   const left=i%2===0,front=i>=2,mount=group(car,[left?80:-80,33.32,front?102.5:-102.5]);
   // 模型 +X 朝轮外。左后与右前同旋向，前后改变辊轴的手性，轴头始终朝电机。
   const wheel=wheelDemo.clone();wheel.scale.set(left?1:-1,1,front?-1:1);
   mount.add(wheel);wheels.push(mount);
 }
 for(const c of ['red','green','blue']){
   const o=root.cargo.clone();o.children[0].material=colors[c];o.visible=false;pivot.add(o);cargo.push(o);
 }
 const plinth=mesh(pivot,new T.CylinderGeometry(34,39,K.pick.base+2.68,48),mat(0x7393a2),[K.pick.l,(K.pick.base-6.68)/2,K.pick.f]);
 const pad=mesh(pivot,new T.CylinderGeometry(34.5,34.5,2,48),mat(0x377776),[K.pick.l,K.pick.base-1,K.pick.f]);
 const axisArrow=new T.ArrowHelper(v(0,0,1),v(0,-3,156),52,0x128579,17,18);car.add(axisArrow);
 const pathArm=group(pivot),pathDrive=group(scene);
 function line(parent,list,color,dash){
   const geom=new T.BufferGeometry().setFromPoints(list);
   const style=dash?new T.LineDashedMaterial({color,dashSize:5,gapSize:3}):new T.LineBasicMaterial({color});
   const path=new T.Line(geom,style);path.computeLineDistances();parent.add(path);
 }
 for(const mode of ['one','drive']){
   const pl=K.plan(mode),p=[];
   for(let i=0;i<=400;i++){
     const a=K.sample(pl,pl.total*i/400);
     if(mode==='drive')p.push(v(a.s.left,1,a.s.forward));
     else if(a.j>=4&&a.j<=6)p.push(v(a.p.l,a.p.base+45,a.p.f));
   }
   line(mode==='drive'?pathDrive:pathArm,p,mode==='drive'?0x017e85:0xd97126,true);
 }
 const focus=v(0,185,0);let az=-.74,el=.51,span=550,cam='iso',drag=null;
 let plan=K.plan('one'),time=0,playing=false,custom=null,last=0,invalid=true,current;
 const arena=makeArena({T,renderer,scene,car,root,group,mesh,mat,v,$,seek,pause,update,getState:()=>({plan,time})});
 function resize(){
   const w=screen.clientWidth,h=screen.clientHeight;
   if(!w||!h)return;
   renderer.setSize(w,h,false);const r=w/h;
   const half=Math.max(span,span*.99/r)/2;
   Object.assign(camera,{top:half,bottom:-half,left:-half*r,right:half*r});
   camera.updateProjectionMatrix();invalid=true;
 }
 function press(selector,key,value){document.querySelectorAll(selector).forEach(b=>b.setAttribute('aria-pressed',b.dataset[key]===value?'true':'false'))}
 function view(which){
   cam=which;press('[data-camera]','camera',cam);
   const drive=plan.mode==='drive',mountView=plan.mode==='mount';
   az=cam==='side'?-Math.PI/2:cam==='top'?Math.PI:cam==='close'?.24:-.32;
   el=cam==='top'?Math.PI/2-.0001:cam==='side'?.035:cam==='close'?.28:.54;
   span=drive?810:cam==='top'?590:550;
   focus.set(...(drive?[92,148,115]:[-28,161,33]));
   if(cam==='close'){span=drive?510:270;focus.set(...(drive?[0,150,0]:[0,164,30]))}
   if(mountView){
     // 从板侧看连接处，视线略高于板面以免碳板前缘遮挡安装耳。
     focus.copy(mount.getWorldPosition(v(0,0,0)));
     if(cam==='close'){span=65;az=-1.43;el=.014;focus.y+=78}
     else if(cam==='side'){span=92;az=-Math.PI/2;el=0;focus.y+=71}
     else{span=228;focus.y+=78;if(cam==='iso'){az=1.21;el=.24}}
   }
   if(plan.mode==='field'){
      az=cam==='top' ? -Math.PI/2 : -.92;
      el=cam==='top'?Math.PI/2-.0001:cam==='side'?.36:.96;
      span=cam==='close'?620:cam==='side'?890:cam==='top'?3330:3520;
      focus.set(0,cam==='close'?215:cam==='side'?140:15,0);
      if(cam==='scanner'){az=-Math.PI/2+.73;el=.20;span=184}
      if(cam==='lcd'){az=Math.PI;el=.07;span=114}
   }
   if(plan.mode==='rear'){
      focus.set(-5,118,-124);span=cam==='close'?175:214;
      az=cam==='side'?Math.PI/2:cam==='iso'?2.74:Math.PI;
      el=cam==='top'?1.5706:cam==='iso'?.48:.08;
      if(cam==='top')focus.z=-123;
   }
   if(plan.mode==='wheel'){
     focus.set(-11,0,0);span=cam==='close'?62:124;
     az=cam==='iso'?-1.05:cam==='side'?Math.PI/2:cam==='close'?-1.21:0;
     el=cam==='top'?1.569:cam==='side'?0:.26;
   }
   resize();
 }
 function plot(){
   if(!invalid)return;
   const cen=focus.clone();
   if(plan.mode==='field'){
     arena.labels.visible=span>=1800;
     if(cam==='scanner'||cam==='lcd')arena[cam==='scanner'?'side':'display'].getWorldPosition(cen);
     if(cam==='close'||cam==='side'){
       cen.add(v(current.s.left,0,current.s.forward));
       if(cam==='close')cen.add(v(140*Math.sin(current.s.turn*rad),0,140*Math.cos(current.s.turn*rad)));
     }
   }else if(cam==='close'&&!details(plan.mode)&&plan.mode!=='mount'&&current){
     if(plan.mode==='drive')cen.add(v(current.s.left,0,current.s.forward));
     else cen.set(current.p.l-50,current.p.base+77,current.p.f-6.5);
   }
   const bearing=cam==='scanner'||cam==='lcd'?az+current.s.turn*rad:az;
   camera.position.set(Math.sin(bearing)*Math.cos(el),Math.sin(el),Math.cos(bearing)*Math.cos(el)).multiplyScalar(1400).add(cen);
   camera.lookAt(cen);renderer.render(scene,camera);invalid=false;
 }
 canvas.oncontextmenu=e=>e.preventDefault();
 canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,e.button===2||e.shiftKey]};
 canvas.onpointerup=canvas.onpointercancel=canvas.onlostpointercapture=()=>drag=null;
 canvas.onpointermove=e=>{
   if(!drag)return;
   const dx=e.clientX-drag[0],dy=e.clientY-drag[1];drag[0]=e.clientX;drag[1]=e.clientY;
   if(drag[2]){
     if((cam==='close'||cam==='side'||cam==='scanner'||cam==='lcd')&&!details(plan.mode)&&plan.mode!=='mount'){
       focus.copy(camera.position).addScaledVector(camera.getWorldDirection(v(0,0,0)),1400);
       if(cam==='scanner'||cam==='lcd')az+=current.s.turn*rad;
       cam='free';
     }
     const unit=camera.top*2/screen.clientHeight;
     focus.addScaledVector(v(1,0,0).applyQuaternion(camera.quaternion),-dx*unit);
     focus.addScaledVector(v(0,1,0).applyQuaternion(camera.quaternion),dy*unit);
   }else{az-=dx*.008;el=Math.min(Math.PI/2-.001,Math.max((plan.mode==='mount'||details(plan.mode))?-1.5:.015,el+dy*.007))}
   press('[data-camera]','camera','free');invalid=true;
 };
 canvas.onwheel=e=>{e.preventDefault();span=Math.max(plan.mode==='mount'||details(plan.mode)?18:85,Math.min(plan.mode==='field'?4800:1550,span*Math.exp(e.deltaY*.001)));resize()};
 new ResizeObserver(resize).observe(screen);
 function move(a){
   const {mode,s,p}=a,mountView=mode==='mount',drive=mode==='drive';
   car.position.x=s.left;car.position.z=s.forward;car.rotation.y=s.turn*rad;
   wheels.forEach((w,i)=>w.rotation.x=a.wheels[i]/38);
   const tail=mode==='rear',wheel=mode==='wheel',detail=details(mode),spread=s.spread/100;
   car.visible=!wheel;wheelDemo.visible=wheel;
   const field=mode==='field';
   arena.sync(a);
   root.base.visible=root.yaw.visible=!mountView&&!detail;
   axisArrow.visible=!field&&!mountView&&!detail;
   mount.visible=!detail;rearGroup.visible=!mountView&&!wheel;
   ground.visible=grid.visible=!mountView&&!detail&&!field;
   for(const w of wheels)w.visible=!mountView&&!detail;
   for(const [key,obj] of Object.entries(rear)){
      obj.visible=!tail||enabled[key]!==false;
      obj.position.set(...window.rearAssembly.explode[key]).multiplyScalar(tail?spread:0);
   }
   if(tail){
      rear.cables.visible=spread===0&&enabled.cables!==false;
      $('layer-cables').disabled=spread>0;
      $('layer-cables').checked=rear.cables.visible;
   }
   if(wheel){
      wheelDemo.rotation.x=s.spin*rad;
      for(const [key,obj] of Object.entries(wheelParts))obj.visible=enabled[key]!==false;
      wheelParts.dshaft.position.x=-40*spread;
      wheelParts.flange.position.x=wheelParts.lock.position.x=-16*spread;
      wheelParts.screws.position.x=12*spread;
   }
   root.yaw.rotation.y=p.theta*rad;
   rotor.rotation.y=p.tray*rad;
   root.tray.visible=!mountView||$('showTray').checked;
   root.lift.position.y=p.base+cfg.gripToBase-215.9186;root.slide.position.z=p.reach-cfg.restS;
   root.pinion.rotation.x=-root.slide.position.z/19.5;
   root.bottom.rotation.x=root.top.rotation.x=-root.lift.position.y/(80/(2*Math.PI));
   root.fingerL.rotation.z=K.jaw(s.grip)*rad;
   root.fingerR.rotation.z=root.servoGear.rotation.z=-root.fingerL.rotation.z;
   cargo.forEach((o,i)=>{
     const m=a.items[i];o.visible=!!m&&!custom;
     if(m)o.position.set(m.l,m.base,m.f);
   });
   plinth.visible=pad.visible=!(mountView||drive||detail||field);
   pathArm.visible=$('path').checked&&!mountView&&!drive&&!detail&&!field;
   pathDrive.visible=$('path').checked&&drive;
   invalid=true;
 }
 const rows={
    field:[],
    rear:[['spread','分解程度',0,100,1,'%']],
    wheel:[['spread','分解程度',0,100,1,'%'],['spin','轮体旋转',0,360,1,'°']],
    arm:[['x','X 伸缩 · ID 5',578,63894,1,''],['z','Z 升降 · ID 6',0,65535,1,''],['dm','达妙回转',-360,0,.1,'°'],['grip','夹爪 · PB6',1155,2133,1,'µs'],['us','料盘 · PB7',774,2500,1,'µs']],
    mount:[['us','料盘 · PB7',774,2500,1,'µs']],
    drive:['左后 · ID 1','右后 · ID 2','左前 · ID 3','右前 · ID 4'].map((txt,i)=>[i,txt,-5600,5600,1,'脉冲'])
 };
 const fmt=(x,n=1)=>x.toFixed(n).replace(/^-0\.0+$/,'0.'+'0'.repeat(n));
 function metrics(items){$('nums').innerHTML=items.map(([label,value])=>'<div>'+label+'<strong>'+value+'</strong></div>').join('')}
 function status(level,head,body){$('status').className=level;$('statusHead').textContent=head;$('statusText').textContent=body}
 function activeRows(){return rows[plan.mode]||rows.arm}
 function setup(){
   const drive=plan.mode==='drive',mountView=plan.mode==='mount';
   $('panelTitle').textContent=drive?'本段四轮脉冲':mountView?'料盘安装':'关节读数';
   $('tag').textContent=drive?'CW 为正':mountView?'S20F · 270°':'0x31 · 单圈';
   $('path').parentElement.hidden=mountView;
   $('showTray').parentElement.hidden=!mountView;
   $('axes').textContent=mountView?'输出轴朝上 · 示意装配':'每格 50 mm';
   $('hint').textContent=drive?'76 mm 轮径 · 205 mm 轴距 · 160 mm 轮距。每轮显示本段累计指令脉冲，车身坐标从起点累计。':
    mountView?'近看舵盘连接处，侧视检查安装耳与碳板。取消“显示料盘”可看输出轴和固定螺钉，拖动滑块试转。':
    '从旧示例归位后开始。可暂停拖动关节试姿态，继续播放会恢复原轨迹。安装零角和高度为演示假设。';
   $('go').textContent=mountView?'转至第二槽':drive?'跳到左转结束':'跳到取料最低点';
   $('review').hidden=drive;
   $('review').textContent=mountView?'转至第三槽':'查看料盘安装';
   toggleList(plan.mode);
   const isRear=plan.mode==='rear',isWheel=plan.mode==='wheel';
   if(isRear||isWheel){
     $('panelTitle').textContent=isRear?'车尾总成':'麦轮与 D 轴';
     $('tag').textContent=isRear?'按照片估算':'REV · 76 mm';
     $('axes').textContent=isRear?'后置屏幕朝向车尾':'轴孔及紧固件为估算';
     $('path').parentElement.hidden=true;
     $('go').textContent='分解查看';$('review').textContent=isRear?'正后视图':'看轮外侧';
     $('hint').textContent=isRear?'分解时隐藏线束。单独勾选各组件查看屏幕后方的布置。':'从电机侧观察圆孔和两颗锁紧螺钉。切到外侧看四颗正面螺钉。';
   }
   const field=plan.mode==='field';
   $('telemetry').hidden=!field;document.body.classList.toggle('field',field);
   if(field){
     arena.changed();$('panelTitle').textContent='虚拟相机';$('tag').textContent='只读 · 不控制实车';
     $('go').textContent='上一工位';$('review').textContent='下一工位';
     $('axes').textContent='2.4 × 2.4 m · 规划演示';
     $('hint').textContent='点击画面放大。相机输入来自三维渲染，识别结果不参与运动决策。';
   }
   const names=field?['全场','俯视','跟车','近看']:isRear?['立体','俯视','左侧','正后']:isWheel?['内侧','俯视','外侧','近看']:['立体','俯视','侧视','近看'];
   document.querySelectorAll('[data-camera]').forEach((b,i)=>{
     if(i<names.length)b.textContent=names[i];else b.hidden=!field;
   });
   $('readouts').innerHTML=activeRows().map(([k,name,min,max,step,unit])=>
    '<div class="read"><label for="slider'+k+'">'+name+'</label><output id="out'+k+'"></output><input type="range" id="slider'+k+'" min="'+min+'" max="'+max+'" step="'+step+'" '+(drive?'disabled':'')+'></div>').join('');
   if(!drive)for(const [k] of activeRows())$('slider'+k).oninput=e=>{
     pause();if(!custom)custom={...current.s};custom[k]=Number(e.target.value);update();
   };
   $('segments').innerHTML=plan.steps.map(s=>'<i style="flex:'+s.duration+'"></i>').join('');
   $('seek').max=plan.total;
 }
 function update(){
   const a=plan.mode==='field'?ArenaPlan.sample(plan,time):K.sample(plan,time),mountView=a.mode==='mount',drive=a.mode==='drive';
   if(custom){
     a.s={...custom};a.p=K.position(a.s);
   }
   const {step,s,p}=a,gap=K.supportGap(segments,p.theta,p.tray);
   current=a;move(a);
   const vals=drive?K.pulses(step.travel.map(d=>d*a.u)):s;
   for(const [k,name,min,max,res,unit] of activeRows()){
     const num=vals[k];$('slider'+k).value=num;
     $('out'+k).innerHTML=(drive&&num>0?'+':'')+fmt(num,res===1?0:res===.1?1:2)+'<small>'+unit+'</small>';
   }
   $('order').textContent=custom?'手动':(a.j+1).toString().padStart(2,'0')+' / '+plan.steps.length;
   $('stage').textContent=custom?'姿态预览':a.done?(details(plan.mode)?'演示完成':drive?'行驶结束':mountView?'已转到第三槽':a.mode==='three'?'三槽已满':'放料完成，等待第 2 件'):(a.mode==='three'?'第 '+(step.i+1)+' 件 · ':'')+step.name;
   $('timer').textContent=fmt(time)+' / '+fmt(plan.total)+' s';
   $('seek').value=time;
   Array.from($('segments').children).forEach((el,i)=>el.className=i<a.j||a.done?'done':i===a.j?'live':'');
   $('next').disabled=a.done&&!custom;$('prev').disabled=time===0&&!custom;
   $('play').textContent=playing?'Ⅱ　暂停':custom?'回到轨迹':a.done?'↻　重播':'▶　播放';
   if(a.mode==='field'){
      $('raceToggle').textContent=playing?'Ⅱ 暂停预演':a.done?'↻ 重播预演':'▶ 播放预演';
      const name=({raw:'原料区',rough:'粗加工区',stage:'暂存区',qr:'扫码位',home:'启停区',transit:'转运中'})[step.zone];
      $('stage').textContent=a.done?'两批完成 · 返回启停区':step.name;
      $('order').textContent='第 '+step.batch+' 批';
      const yaw=((s.turn%360+540)%360)-180;
      const dist=Math.hypot(p.l,p.f);
      $('axes').textContent='2.4 × 2.4 m · '+(step.zone==='transit'?'转运中':name);
      if(step.zone==='home'&&plan.envelope){
        const [w,d,h]=plan.envelope;
        const over=w>300||d>300||h>400;
        status(over?'warn':'',name+' '+plan.o.start+' · '+(over?'模型超出限值':'模型尺寸预检'),
          '投影 '+fmt(w)+' × '+fmt(d)+' mm，高 '+fmt(h)+' mm。限值 300 × 300 × 400 mm，需实测含线束尺寸。');
      }else status('','第 '+step.batch+' 批 · '+name,'车心 ('+fmt(s.forward,0)+', '+fmt(s.left,0)+') mm　航向 '+fmt(yaw,0)+'°　臂展 '+fmt(dist,0)+' mm');
      return;
   }
   if(a.mode==='rear'){
      metrics([['主屏外框估算','100 × 60 mm'],['车尾板宽','110 mm']]);
      status('','后置屏幕与右侧配电板','按实物照片估算安装位置，线束仅示意走向。板孔、端子、绑带及线束余量有待测量。');
   }else if(a.mode==='wheel'){
      metrics([['参考轴径','5 mm'],['轮毂圆孔估算','5.1 mm'],['削平深度估算','0.5 mm'],['端面孔分布圆','Ø24 mm']]);
      status('warn','原六角轮毂已替换','单面削平电机轴插入圆孔，两颗径向螺钉相隔约 90°。未模拟螺纹和公差，尺寸仅用于装配预览。');
   }else if(mountView){
      const slot=cfg.slots.indexOf(Math.round(s.us));
      metrics([['料位',slot<0?'换槽中':'第 '+(slot+1)+' 槽'],['盘相对第一槽',fmt(p.tray)+'°'],
        ['舵机指令',Math.round((s.us-500)*270/2000)+'°'],['输出轴','竖直向上']]);
      status('','壳体固定，舵盘带动料盘','安装耳压在碳板上表面，机身穿过板孔向下。输出轴、圆舵盘和三槽料盘同轴转动。壳体和紧固件尺寸为模型近似。');
   }else if(drive){
      metrics([['前进 X',fmt(s.forward)+' mm'],['左移 Y',fmt(s.left)+' mm'],['车身航向',fmt(s.turn)+'°'],['转向系数','182.5 mm']]);
      status('','理想无滑动模型','直行、横移、左转、斜移、回正。只计算底盘几何轨迹，未模拟惯导纠偏和轮胎打滑。');
   }else{
      metrics([['相对归位 · X 伸出',fmt(p.dx,2)+' mm'],['相对归位 · Z 升高',fmt(p.dz,2)+' mm'],
        ['臂相对车头',fmt(p.theta)+'°'],['支撑截面间隔',fmt(gap,2)+' mm']]);
      if(s.z<34500||s.z>65000)status('danger','Z 超出待核对的单圈范围','当前 Z '+Math.round(s.z)+'，参考范围 34500～65000。仅离线显示旧轨迹，请核实圈次和实际高度。');
      else if(gap<.0001)status('danger','支撑截面出现重叠','请用解算台检查紫色支撑与杯壁的相对位置。');
      else status('warn','旧取料高度待核对','旧点 Z 6577 低于后报下限 34500。同圈计算相差 34.09 mm。仿真只提示，不阻断回放。');
   }
 }
 function pause(){playing=false;last=0}
 function seek(t){
   pause();custom=null;time=Math.max(0,Math.min(t,plan.total));update();
 }
 function toggle(){
   if(playing)pause();
   else{if(time>=plan.total)time=0;custom=null;playing=true;last=0}
   update();
 }
 let scenario={};
 const ruleKeys=['period','dir','pauses','dwell','error','tableH','overlap','start'];
 function configureRace(){
   const o=plan.o;
   arena.configure(plan);
   for(const k of ruleKeys)$(k).value=o[k];
   $('rawRight').value=1200-o.rawX;$('qrTop').value=1200-o.qrY;
   $('dwell').disabled=$('error').disabled=!o.pauses;
   $('raceInfo').textContent='启停 '+o.start+'　'+o.period+' 秒/圈　'+(o.pauses?o.pauses+' 停 × '+o.dwell+' s':'不停转')+'　障碍 '+o.obstacles.length;
 }
 function choose(mode){
   plan=mode==='field'?ArenaPlan.plan(scenario):K.plan(mode);
   if(mode==='field')configureRace();
   press('[data-mode]','mode',mode);setup();seek(0);view(mode==='mount'?'close':mode==='field'?'top':'iso');
   if(mode==='field'){
     // 仅测起始姿态的可见装配网格，排除轨迹、隐藏物料和标注。
     car.updateMatrixWorld(true);
     const box=new T.Box3();
     car.traverseVisible(node=>{if(node.isMesh)box.expandByObject(node,true)});
     plan.envelope=[box.max.z-box.min.z,box.max.x-box.min.x,box.max.y];
     update();
   }
 }
 $('raceEdit').onclick=()=>{
   $('raceFields').hidden=!$('raceFields').hidden;
   $('raceEdit').setAttribute('aria-expanded',String(!$('raceFields').hidden));
 };
 $('pauses').onchange=()=>{$('dwell').disabled=$('error').disabled=+$('pauses').value===0};
 $('raceFields').onsubmit=e=>{
   e.preventDefault();
   for(const k of ruleKeys)if(!$(k).disabled)scenario[k]=Number($(k).value);
   scenario.rawX=1200-Number($('rawRight').value);scenario.qrY=1200-Number($('qrTop').value);
   choose('field');$('raceEdit').click();
 };
 $('raceDefault').onclick=()=>{scenario={};choose('field')};
 $('raceDraw').onclick=()=>{
   scenario=ArenaPlan.draw(Object.keys(window.ruleCodes),Math.random,plan.o);
   choose('field');
 };
 document.querySelectorAll('[data-mode]').forEach(b=>b.onclick=()=>choose(b.dataset.mode));
 document.querySelectorAll('[data-camera]').forEach(b=>b.onclick=()=>view(b.dataset.camera));
 $('raceToggle').onclick=$('play').onclick=toggle;$('reset').onclick=()=>seek(0);
 // 时间轴按毫秒取整，最右端可能略小于包含完整转盘相位的总时长。
 $('seek').oninput=e=>seek(plan.total-Number(e.target.value)<.001?plan.total:Number(e.target.value));
 $('path').onchange=update;
 $('prev').onclick=()=>seek(time>current.step.start+.002?current.step.start:plan.steps[Math.max(0,current.j-1)].start);
 $('next').onclick=()=>seek(current.step.end);
 $('showTray').onchange=update;
 function station(dir){
   const nodes=Object.values(plan.marks);
   const pos=dir>0?nodes.find(t=>t>time+.01):nodes.reverse().find(t=>t<time-.01);
   arena.changed();seek(pos??(dir>0?plan.total:0));
 }
 $('go').onclick=()=>plan.mode==='field'?station(-1):seek((details(plan.mode)||plan.mode==='mount')?plan.steps[0].end:plan.steps[2].end);
 $('review').onclick=()=>{
   if(plan.mode==='field')station(1);
   else if(details(plan.mode)){seek(0);view(plan.mode==='rear'?'close':'side')}
   else if(plan.mode==='mount')seek(plan.total);
   else choose('mount');
 };
 document.addEventListener('keydown',e=>{
   if(e.target.closest('input,button,select,summary,a'))return;
   if(e.code==='Space'){e.preventDefault();toggle()}
   if(e.code==='ArrowLeft')seek(time-.2);
   if(e.code==='ArrowRight')seek(time+.2);
 });
 document.addEventListener('visibilitychange',()=>{if(document.hidden){pause();update()}});
 function frame(now){
   if(playing&&last){
     time=Math.min(plan.total,time+(now-last)*.001*Number($('rate').value));
     if(time>=plan.total)pause();
     update();
   }
   if(playing)last=now;
   plot();arena.render(now);requestAnimationFrame(frame);
 }
 const initial=location.hash.slice(1);
 choose(initial==='field'?'field':details(initial)?initial:'one');plot();$('notice').hidden=true;requestAnimationFrame(frame);
})().catch(error=>{
 console.error(error);document.getElementById('notice').textContent='无法加载 3D 视图。请保留同目录 sim 文件夹，并使用支持 WebGL 的新版 Edge 或 Chrome。 '+error.message;
});
