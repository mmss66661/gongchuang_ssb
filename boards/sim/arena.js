'use strict';
function makeArena({T,renderer,scene,car,root,group,mesh,mat,v,$,seek,pause,update,getState}){
 const {dims:D}=ArenaPlan, arena=group(scene), hints=group(arena), labels=group(hints), rig=group(car);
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
 const floor=mat(0xc6c4c6),ivory=mat(0xdbd9d4),paint=mat(0xf2eabc),navy=mat(0x425363);
 block(arena,[0,-20,0],[6600,12,6600],mat(0xc9ced1));
 block(arena,[0,-12,0],[D.size,24,D.size],floor);
 for(const a of [-1,1])for(const b of [-1,1]){
   block(arena,[a*D.cc,.65,b*D.cc],[D.corner,1.3,D.corner],paint);
 }
 for(const [x,y] of D.starts)block(arena,[y,.7,x],[300,1.4,300],mat(0x244bda));
 const obstacles=Array.from({length:4},()=>tube(arena,[0,50,0],25,100,mat(0x111317)));
 function label(x,y,txt,color='#12394b'){
   const m=texture(512,100,(c,w,h)=>{
     c.fillStyle=color;c.beginPath();c.roundRect(4,4,w-8,h-8,24);c.fill();
     c.fillStyle='white';c.font='bold 50px "Microsoft YaHei",sans-serif';c.textAlign='center';c.textBaseline='middle';c.fillText(txt,w/2,h/2);
   });
   const sprite=new T.Sprite(new T.SpriteMaterial({map:m.map,depthTest:false,transparent:true}));
   sprite.scale.set(360,87,1);sprite.position.set(y,42,x);sprite.renderOrder=20;labels.add(sprite);return sprite;
 }
 const rawLabel=label(0,1545,'原料转盘'),qrLabel=label(1410,0,'二维码');
 label(0,-1375,'粗加工区');label(-1410,0,'暂存区');
 label(1050,822,'启停区 1');label(1050,-822,'启停区 2');
 for(const zone of ['rough','stage']){
   const [x,y]=D[zone],rough=zone==='rough';
   const [len,wid]=D.panel;
   block(arena,[y,3,x],rough?[wid,6,len]:[len,6,wid],ivory);
   for(let n=1;n<=3;n++){
     const [fx,fy]=ArenaPlan.ring(zone,n);
     const m=texture(384,384,(c,w,h)=>{
       c.fillStyle='#f5f3ee';c.fillRect(0,0,w,h);
       c.translate(w/2,h/2);c.strokeStyle='#151719';c.fillStyle='#131518';
       const per=w/100;
       D.rings.forEach((outer,i)=>{
         const r=(outer-D.line)*per/2;
         c.lineWidth=D.line*per;
         c.setLineDash(i%2?[Math.PI*r/18,Math.PI*r/18]:[]);
         c.beginPath();c.arc(0,0,r,0,Math.PI*2);c.stroke();
       });
       c.textAlign='center';c.textBaseline='middle';c.font='bold 153px Arial';c.fillText(n,0,5);
     });
     const g=groundPatch(fx,fy,6.15,100,100,m);
     // 将字顶朝向对应工位外沿。
     g.rotation.z=rough?Math.PI/2:0;
   }
 }
 const board=group(arena);
 tube(board,[0,-52,15],9,106,mat(0x60666a));
 block(board,[0,0,4],[D.qrBoard[0],D.qrBoard[1],8],ivory);
 const qrBoard=texture(464,464,()=>{});
 qrBoard.map.magFilter=T.NearestFilter;
 const qr=mesh(board,new T.PlaneGeometry(D.qrSize,D.qrSize),qrBoard,[0,0,-.15]);qr.rotation.y=Math.PI;
 const table=group(arena),support=tube(arena,[0,35,0],75,70,navy);
 tube(table,[0,-8,0],D.disc/2,16,ivory);
 block(table,[0,.18,135],[5,.36,20],navy);
 const palette={red:0xd02c31,yellow:0xf1ad09,blue:0x185ca6,green:0x16804a,black:0x282829,lightblue:0x59c2d1};
 const solids=ArenaPlan.colors.map(col=>{
   const g=group(arena);
   const m=mat(palette[col],.04,.49);
   tube(g,[0,D.band/2,0],D.bottom/2,D.band,m);
   mesh(g,new T.CylinderGeometry(D.top/2,D.bottom/2,D.height-2*D.band,56),m,[0,D.height/2,0]);
   tube(g,[0,D.height-D.band/2,0],D.top/2,D.band,m);
   return g;
 });
 const lineMat=new T.LineDashedMaterial({color:0x007669,dashSize:29,gapSize:16});
 const route=new T.LineSegments(new T.BufferGeometry(),lineMat);
 hints.add(route);
 function configure(plan){
   const {o}=plan;
   board.position.set(o.qrY,o.qrH,1200);
   const image=qrBoard.map.image,c=image.getContext('2d');
   c.fillStyle='white';c.fillRect(0,0,464,464);c.fillStyle='black';
   window.ruleCodes[o.task].forEach((row,y)=>[...row].forEach((q,x)=>{if(q==='1')c.fillRect(x*16,y*16,16,16)}));
   qrBoard.map.needsUpdate=true;
   table.position.set(o.raw[1],o.tableH,o.raw[0]);
   support.position.set(o.raw[1],(o.tableH-16)/2,o.raw[0]);support.scale.y=(o.tableH-16)/70;
   rawLabel.position.z=o.rawX;qrLabel.position.x=o.qrY;
   solids.forEach((g,i)=>g.children[0].material.color.set(palette[o.colors[i]]));
   obstacles.forEach((g,i)=>{
      g.visible=!!o.obstacles[i];
      if(g.visible)g.position.set(o.obstacles[i][1],50,o.obstacles[i][0]);
   });
   route.geometry.dispose();
   route.geometry=new T.BufferGeometry().setFromPoints(plan.nav.flat().map(([x,y])=>v(y,3,x)));
   route.computeLineDistances();
 }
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
 // 达妙固定外壳朝车右的切面，局部 -X 向外。与升降、伸缩和云台上板解耦。
 const side=group(rig,[-78.5,57,-6.5]);side.rotation.y=-Math.PI/2;
 block(side,[0,0,1.75],[24,24,3.5],black);
 block(side,[0,0,4.35],[32,28,1.7],green);
 for(const x of [-13,13])for(const y of [-11,11]){
   const screw=tube(side,[x,y,5.7],1.25,1,metal);screw.rotation.x=Math.PI/2;
 }
 block(side,[0,0,7.8],[17,17,5.2],black);
 for(const [z,r,h,m] of [[12.4,7.8,4,black],[15,7.1,1.2,metal],[16,5.8,.9,glass]]){
   const lens=tube(side,[0,0,z],r,h,m);lens.rotation.x=Math.PI/2;
 }
 const qrCam=new T.PerspectiveCamera(60,4/3,1,4500);
 side.add(qrCam);qrCam.rotation.y=Math.PI;qrCam.position.z=17;
 // 车尾屏预演按任务和交接状态刷新，实际扫码结果只由相机面板报告。
 const lcd=texture(840,530,()=>{});
 const display=mesh(rig,new T.PlaneGeometry(84,53),lcd,[18,113.32,-167.2]);
 display.rotation.y=Math.PI;display.castShadow=false;
 let displayed='';
 function updateDisplay(code,picked,placed){
   const key=code+' '+picked+' '+placed;
   if(key===displayed)return;
   displayed=key;
   const c=lcd.map.image.getContext('2d');
   c.fillStyle='#09202c';c.fillRect(0,0,840,530);
   c.textAlign='center';c.textBaseline='middle';c.fillStyle='white';
   c.font='bold 180px Consolas, monospace';
   c.fillText(code.slice(0,8),420,101,806);
   c.fillText(code.slice(8),420,273,806);
   c.fillStyle='#7dffcf';c.font='bold 166px "Microsoft YaHei",sans-serif';
   // 右下角有线束，数字留在屏幕左侧。
   c.fillText('抓'+picked+'  放'+placed,315,443,598);
   lcd.map.needsUpdate=true;
 }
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
   $('optName').textContent=(feed==='arm'?'下视':'达妙外侧')+' · 640×'+h;
   if(!rawFrame||!live){rawFrame=image;ctx.putImageData(image,0,0)}
   if(live)infer(image,feed,stamp);
   else if(!localHost)$('detectText').textContent='本地文件仅显示原图。运行 boards/start_vision.cmd 打开带识别的页面。';
   else if(!$('realtime').checked)$('detectText').textContent='实时原图 · 点击“暂停并识别”查看检测结果。';
 }
 function sync(state){
   const field=state.mode==='field';
   arena.visible=field;rig.visible=!['mount','rear','wheel'].includes(state.mode);
   display.visible=field;
   if(!field){a=null;return}
   if(!a||a.step.zone!==state.step.zone||a.step.batch!==state.step.batch||Math.abs(a.t-state.t)>.7)changed();
   a=state;dirty=true;
   table.rotation.y=state.s.table*Math.PI/180;
   const o=getState().plan.o;
   $('tableLive').textContent=(state.table.moving?'匀速转动':'停留 '+state.table.dwellLeft.toFixed(1)+' s')+
     ' · '+(o.dir>0?'逆时针':'顺时针')+' · '+(((state.s.table%360)+360)%360).toFixed(1)+'°';
   const code=state.t>=getState().plan.marks.qr?o.task:'';
   $('raceTask').textContent=code?'预设 '+code:'等待扫码';
   $('liveCount').textContent='抓 '+state.step.picked+'　放 '+state.step.placed;
   updateDisplay(code||'---+---+---+---',state.step.picked,state.step.placed);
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
 return {sync,render,jump,changed,configure,side,display,labels};
}
