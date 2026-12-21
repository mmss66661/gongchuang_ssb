'use strict';
function makeArena({T,renderer,scene,car,root,group,mesh,mat,v,$,seek,pause,update,getState}){
 const {dims:D}=ArenaPlan, arena=group(scene), hints=group(arena), rig=group(car);
 const block=(parent,xyz,whd,m)=>mesh(parent,new T.BoxGeometry(...whd),m,xyz);
 const tube=(parent,xyz,r,h,m)=>mesh(parent,new T.CylinderGeometry(r,r,h,40),m,xyz);
 function texture(width,height,paint){
   const c=document.createElement('canvas');c.width=width;c.height=height;
   paint(c.getContext('2d'),width,height);
   const t=new T.CanvasTexture(c);t.colorSpace=T.SRGBColorSpace;t.anisotropy=4;
   return new T.MeshBasicMaterial({map:t,side:T.DoubleSide,transparent:true});
 }
 function groundPatch(x,y,z,w,h,m){
   const g=mesh(arena,new T.PlaneGeometry(w,h),m,[y,z,x]);
   g.rotation.set(-Math.PI/2,0,-Math.PI/2);
   g.castShadow=false;return g;
 }
 // +世界 X 沿 Three.js +Z，+世界 Y 沿 +X。场地标注只在外部观察视图出现。
 const floor=mat(0xbcc6cb),ivory=mat(0xd6d4cc),paint=mat(0xe6ce78),navy=mat(0x215577);
 block(arena,[0,-20,0],[6600,12,6600],mat(0x82949e));
 block(arena,[0,-12,0],[2400,24,2400],floor);
 for(const a of [-1,1])for(const b of [-1,1]){
   block(arena,[a*D.cc,.65,b*D.cc],[D.corner,1.3,D.corner],paint);
   tube(arena,[a*D.cc,1.39,b*D.cc],7,.12,mat(0xbda358));
 }
 for(const a of [-1,1]){
   block(arena,[1196*a,1,0],[8,2,2400],navy);
   block(arena,[0,1,1196*a],[2400,2,8],navy);
 }
 for(const [x,y] of D.starts)block(arena,[y,1,x],[300,2,300],mat(0x4285b6));
 for(const [x,y] of D.obstacles){
   tube(arena,[y,50,x],25,100,mat(0x23354b));
   tube(arena,[y,88,x],25.4,12,mat(0xef9531));
 }
 function label(x,y,txt,color='#12394b'){
   const m=texture(512,100,(c,w,h)=>{
     c.fillStyle=color;c.beginPath();c.roundRect(4,4,w-8,h-8,24);c.fill();
     c.fillStyle='white';c.font='bold 50px "Microsoft YaHei",sans-serif';c.textAlign='center';c.textBaseline='middle';c.fillText(txt,w/2,h/2);
   });
   const sprite=new T.Sprite(new T.SpriteMaterial({map:m.map,depthTest:false,transparent:true}));
   sprite.scale.set(510,100,1);sprite.position.set(y,42,x);sprite.renderOrder=20;hints.add(sprite);
 }
 for(const [x,y,txt] of [[0,1540,'原料转盘'],[0,-1400,'粗加工区'],[-1440,0,'暂存区'],[1370,0,'二维码'],[1020,830,'启停 01'],[1020,-830,'启停 02']])label(x,y,txt);
 for(const zone of ['rough','stage']){
   const [x,y]=D[zone],rough=zone==='rough';
   block(arena,[y,3,x],rough?[150,6,580]:[580,6,150],ivory);
   for(let n=1;n<=3;n++){
     const [fx,fy]=ArenaPlan.ring(zone,n);
     const m=texture(384,384,(c,w,h)=>{
       c.fillStyle='#f5f3ee';c.fillRect(0,0,w,h);
       c.translate(w/2,h/2);c.strokeStyle='#151719';c.fillStyle='#131518';
       for(const r of [157,142,126,110,94]){c.lineWidth=r===94?7:5;c.beginPath();c.arc(0,0,r,0,Math.PI*2);c.stroke()}
       c.textAlign='center';c.textBaseline='middle';c.font='bold 144px Arial';c.fillText(n,0,5);
     });
     const g=groundPatch(fx,fy,6.15,100,100,m);
     // 将字顶朝向对应工位外沿。
     g.rotation.z=rough?Math.PI/2:0;
   }
 }
 const qrBoard=texture(464,464,(c,w,h)=>{
   c.fillStyle='white';c.fillRect(0,0,w,h);c.fillStyle='black';
   const a=window.taskMatrix;
   a.forEach((row,y)=>[...row].forEach((q,x)=>{if(q==='1')c.fillRect(x*16,y*16,16,16)}));
 });
 tube(arena,[0,150,1070],12,300,mat(0x59697b));
 block(arena,[0,300,1052],[210,297,8],ivory);
 const qr=mesh(arena,new T.PlaneGeometry(110.5,110.5),qrBoard,[0,300,1047.8]);qr.rotation.y=Math.PI;
 const table=group(arena,[D.raw[1],0,D.raw[0]]);
 tube(table,[0,35,0],40,70,navy);tube(table,[0,80,0],150,20,ivory);
 block(table,[0,90.2,135],[8,.4,19],navy);
 const solids=ArenaPlan.colors.map(col=>{
   const g=group(arena);
   const m=mat(({green:0x16804a,black:0x282829,yellow:0xf1ad09})[col],.04,.49);
   tube(g,[0,4,0],20,8,m);
   mesh(g,new T.CylinderGeometry(15,20,60,48),m,[0,38,0]);
   tube(g,[0,72,0],15,8,m);
   // 轻微倒角，形成可辨认的顶面边缘。
   const edge=mesh(g,new T.TorusGeometry(14.45,.55,8,48),m,[0,75.5,0]);edge.rotation.x=Math.PI/2;
   return g;
 });
 const lineMat=new T.LineDashedMaterial({color:0x007669,dashSize:29,gapSize:16});
 const route=new T.LineSegments(new T.BufferGeometry().setFromPoints(ArenaPlan.plan().nav.flat().map(([x,y])=>v(y,3,x))),lineMat);
 route.computeLineDistances();hints.add(route);
 // 夹爪顶板的开孔中心与四个安装孔来自 CAD，板卡与镜头外形为占位件。
 const sensor=group(root.slide,[10.55,282.691,200.665]);
 const green=mat(0x146458),black=mat(0x121923),metal=mat(0xbecbd5,.45),glass=mat(0x0e537b,.45,.18);
 block(sensor,[0,2,0],[32,1.6,32],green);
 block(sensor,[0,4.4,0],[12,3.2,12],black);
 for(const a of [-13.5,13.5])for(const b of [-13.5,13.5])tube(sensor,[a,2.1,b],1.45,4.2,metal);
 tube(sensor,[0,-4,0],8,10,black);tube(sensor,[0,-9.8,0],7,2,metal);tube(sensor,[0,-11,0],5.6,1.4,glass);
 block(sensor,[0,4.3,-12],[15,3,4],ivory);
 const armCam=new T.PerspectiveCamera(42,640/360,1,4500);
 sensor.add(armCam);armCam.position.set(0,-12,0);armCam.rotation.set(-Math.PI/2,0,Math.PI);
 // 下视相机光轴 -Y，图像上方沿伸臂 +Z，屏幕右方 -X。内参从 1280×720 等比缩小。
 const fx=941.751506/2,fy=942.622659/2,cx=619.613417/2,cy=405.010229/2;
 function lens(){
   const f=Number($('lens').value);
   armCam.projectionMatrix.makePerspective(-cx/(fx*f),(640-cx)/(fx*f),cy/(fy*f),-(360-cy)/(fy*f),1,4500);
   armCam.projectionMatrixInverse.copy(armCam.projectionMatrix).invert();
   $('angleHint').textContent='水平 '+((Math.atan(cx/(fx*f))+Math.atan((640-cx)/(fx*f)))*180/Math.PI).toFixed(1)+'°';
 }
 lens();
 // 侧相机支架为演示假设，扫码停车时使光轴穿过码板中心。
 const tower=group(rig,[40,0,-119]);
 block(tower,[0,188,0],[8,215,8],mat(0x4c5a6d));block(tower,[0,82,0],[20,3.3,25],black);
 const side=group(tower,[0,295,0]);side.rotation.y=Math.atan2(310,119);
 block(side,[0,0,0],[34,28,16],black);block(side,[0,0,8.6],[31,25,1.2],green);
 for(const [z,r,h,m] of [[12,9,6,black],[16,7,2,metal],[17.2,5,1,glass]]){
   const lens=tube(side,[0,0,z],r,h,m);lens.rotation.x=Math.PI/2;
 }
 const qrCam=new T.PerspectiveCamera(60,4/3,1,4500);side.add(qrCam);qrCam.rotation.y=Math.PI;qrCam.position.z=18;
 const cv=$('optic'),ctx=cv.getContext('2d');
 const target=new T.WebGLRenderTarget(640,360,{colorSpace:T.SRGBColorSpace});
 const localHost=['127.0.0.1','localhost'].includes(location.hostname)&&location.protocol==='http:';
 let a=null,stamp=0,req=0,busy=false,dirty=true,lastDraw=-Infinity,retry=0,rawFrame=null;
 const names={green:'绿',blue:'蓝',lightblue:'浅蓝',yellow:'黄',red:'红',black:'黑',ring_1:'环 1',ring_2:'环 2',ring_3:'环 3'};
 function drawBox(image,res){
   ctx.putImageData(image,0,0);
   const list=[];
   for(const det of res.boxes){
     const [x,y,w,h]=det.box,txt=names[det.label]+' '+Math.round(det.score*100)+'%';
     ctx.strokeStyle='#0e393c';ctx.lineWidth=5;ctx.strokeRect(x,y,w,h);
     ctx.strokeStyle='#70ffc4';ctx.lineWidth=2.6;ctx.strokeRect(x,y,w,h);
     ctx.font='bold 17px "Microsoft YaHei",sans-serif';ctx.fillStyle='#083e40';
     const width=ctx.measureText(txt).width+12,tx=Math.min(640-width,x),ty=y>26?y-25:y+2;
     ctx.fillRect(tx,ty,width,24);ctx.fillStyle='#fff';ctx.fillText(txt,tx+5,ty+18);
     list.push(txt);
   }
   $('runtime').textContent=(res.qr!==undefined?'QR':'YOLO')+' · '+res.ms+' ms';
   $('detectText').textContent=res.qr!==undefined?(res.qr?'扫码结果　'+res.qr:'当前帧未解码'):
     list.length?'模型检出 '+list.length+' 个　'+list.join('　'):'当前帧没有超过阈值的检测框';
 }
 async function infer(image,feed,gen){
   const serial=++req;busy=true;
   try{
     const r=await fetch('/api/frame',{method:'POST',headers:{'Content-Type':'application/octet-stream','X-Scene-Camera':feed,'X-Confidence':$('conf').value},
                 body:image.data,signal:AbortSignal.timeout(6000)});
     if(!r.ok)throw Error('HTTP '+r.status);
     const result=await r.json();
     if(serial===req&&gen===stamp&&arena.visible){
       rawFrame=image;drawBox(image,result);
     }
   }catch(error){
     if(gen===stamp){$('runtime').textContent='未连接';$('detectText').textContent='推理服务不可用，请启动本地视觉服务。';retry=performance.now()+2000;}
   }finally{busy=false}
 }
 function changed(){
   stamp++;dirty=true;rawFrame=null;lastDraw=-Infinity;
   $('runtime').textContent='';$('detectText').textContent='';
 }
 function render(now){
   if(!arena.visible||!dirty||!a)return;
   const live=$('realtime').checked&&localHost&&now>retry;
   if((live&&busy)||now-lastDraw<(live?135:70))return;
   const feed=$('feed').value==='auto'?(a.step.zone==='qr'?'qr':'arm'):$('feed').value;
   const h=feed==='arm'?360:480;
   if(cv.height!==h){cv.height=h;target.setSize(640,h)}
   const cam=feed==='arm'?armCam:qrCam;
   const saved=hints.visible;hints.visible=false;
   renderer.setRenderTarget(target);
   renderer.render(scene,cam);
   const pixel=new Uint8Array(h*640*4);
   renderer.readRenderTargetPixels(target,0,0,640,h,pixel);
   renderer.setRenderTarget(null);hints.visible=saved;
   const image=ctx.createImageData(640,h);
   for(let i=0;i<h;i++)image.data.set(pixel.subarray((h-1-i)*2560,(h-i)*2560),i*2560);
   dirty=false;lastDraw=now;
   $('optName').textContent=(feed==='arm'?'下视':'侧向')+' · 640×'+h;
   if(!rawFrame||!live){rawFrame=image;ctx.putImageData(image,0,0)}
   if(live)infer(image,feed,stamp);
   else if(!localHost)$('detectText').textContent='本地文件仅显示原图。运行 boards/start_vision.cmd 打开带识别的页面。';
   else if(!$('realtime').checked)$('detectText').textContent='实时原图 · 点击“暂停并识别”查看检测结果。';
 }
 function sync(state){
   const field=state.mode==='field';
   arena.visible=field;rig.visible=field;
   if(!field){a=null;return}
   if(!a||a.step.zone!==state.step.zone||a.step.batch!==state.step.batch||Math.abs(a.t-state.t)>.7)changed();
   a=state;dirty=true;
   table.rotation.y=state.s.table*Math.PI/180;
   state.blocks.forEach((p,i)=>{solids[i].visible=!!p;if(p)solids[i].position.set(p[1],p[2],p[0])});
   hints.visible=$('path').checked;
   const name=['raw','rough','stage'].includes(state.step.zone)?state.step.zone+state.step.batch:state.step.zone;
   document.querySelectorAll('[data-jump]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.jump===name)));
 }
 function jump(k){
   const state=getState();changed();seek(state.plan.marks[k]);
 }
 $('lens').onchange=()=>{lens();changed();update()};
 $('feed').onchange=$('realtime').onchange=()=>{changed();update()};
 $('conf').oninput=()=>{$('confText').textContent=(+$('conf').value).toFixed(2);changed();update()};
 $('once').onclick=()=>{pause();$('realtime').checked=true;changed();update()};
 cv.onclick=()=>{if(!document.fullscreenElement)$('sensorBox').requestFullscreen?.();else document.exitFullscreen()};
 $('saveFrame').onclick=()=>{
    if(!rawFrame)return;
    const raw=document.createElement('canvas');raw.width=640;raw.height=rawFrame.height;
    raw.getContext('2d').putImageData(rawFrame,0,0);
    const link=document.createElement('a');link.download='sim-'+Date.now()+'.png';link.href=raw.toDataURL();link.click();
 };
 document.querySelectorAll('[data-jump]').forEach(b=>b.onclick=()=>jump(b.dataset.jump));
 $('once').disabled=$('realtime').disabled=!localHost;
 $('realtime').checked=localHost;
 return {sync,render,jump,changed};
}
