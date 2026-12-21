// Run from project root with node tests/simulation_test.cjs. No CAD or browser required.
'use strict';
const assert = require('node:assert/strict');
const K = require('../boards/sim/motion.js');
const {cfg} = K;
const fs = require('node:fs'), path = require('node:path');
const header = fs.readFileSync(path.join(__dirname,'../Core/Inc/arm_config.h'),'utf8');
for (const [name,value] of Object.entries({
    ARM_HOME_X:cfg.x0, ARM_HOME_Z:cfg.z0, ARM_PICK_X:cfg.xPick, ARM_PICK_Z:cfg.zPick,
    ARM_HOME_YAW_DEG:cfg.home, ARM_PICK_YAW_DEG:cfg.pick, ARM_DROP_YAW_DEG:cfg.drop,
    ARM_GRIP_CLOSE_US:cfg.closed, ARM_GRIP_PARTIAL_US:cfg.half, ARM_CARRY_Z:cfg.high
})) {
    const line=header.split('\n').find(l=>l.startsWith('#define '+name+' '));
    assert(line && Number(line.split(/\s+/)[2].replace(/[uf()]/g,''))===value,name+' is out of sync');
}
global.window={};
require('../boards/sim/assembly.js');
const {parts,mesh} = global.window.assembly;
const bytes=require('node:zlib').gunzipSync(Buffer.from(mesh,'base64'));
let offset=0, supports, triangles=0;
const bounds={};
for (const [node,material,n,m] of parts){
    const v=new Int16Array(bytes.buffer,bytes.byteOffset+offset,n*3);offset+=n*6;
    const t=new Uint16Array(bytes.buffer,bytes.byteOffset+offset,m*3);offset+=m*6;
    assert(t.every(i=>i<n),node+' '+material);
    assert.notEqual(node,'foot','absent bracket must not be in the assembly');
    const pts=Float32Array.from(v,x=>x/64);
    if(node==='supports')supports=K.sections(pts,t);
    if(['deck','housing','shaft','horn','tray'].includes(node)){
        const y=pts.filter((_,i)=>i%3===1);
        bounds[node]=[Math.min(...y),Math.max(...y)];
        if(node==='housing'){
            const ear=[];
            for(let i=0;i<pts.length;i+=3)if(pts[i+2]>32)ear.push(pts[i+1]);
            bounds.ear=[Math.min(...ear),Math.max(...ear)];
        }
    }
    triangles+=m;
}
assert.equal(offset,bytes.length);
assert(supports.length>0);
const dy=K.mount.dy,eq=(a,b)=>assert(Math.abs(a-b)<.02,a+' != '+b);
eq(bounds.ear[0]+dy,bounds.deck[1]);
assert(bounds.housing[0]+dy<bounds.deck[0]);
eq(bounds.shaft[0],bounds.housing[1]);
assert(bounds.shaft[1]>bounds.horn[0]);
eq(bounds.horn[1],bounds.tray[0]);
eq(bounds.tray[0]+dy+3,cfg.cupFloor);
const mount=K.plan('mount');
for(const [t,us,ang] of [[0,2500,0],[mount.steps[0].end,1640,-120],[mount.total,774,-240]]){
    const a=K.sample(mount,t);eq(a.s.us,us);eq(a.p.tray,ang);
    assert.equal(a.items.length,0);
}
const gap = a=>K.supportGap(supports,a.p.theta,a.p.tray);
for (const mode of ['one','three']){
    const plan=K.plan(mode);
    let min=Infinity,unverified=0,maxOffset=0;
    for(let i=0;i<=Math.ceil(plan.total*100);i++){
        const a=K.sample(plan,i*.01), {step,s,p}=a;
        min=Math.min(min,gap(a));
        if(s.z<34500)unverified++;
        if(step.from.x!==step.to.x||step.from.dm!==step.to.dm||step.from.us!==step.to.us)assert.equal(s.z,cfg.high);
        if(step.name==='夹紧物料'){
            assert.equal(s.x,cfg.xPick);assert.equal(s.z,cfg.zPick);assert.equal(s.dm,cfg.pick);
        }
        if(step.name==='松爪放料'){
            const item=a.items[step.i];
            maxOffset=Math.max(maxOffset,Math.hypot(item.l-p.l,item.f-p.f));
            assert.equal(s.z,cfg.z0);assert.equal(s.dm,cfg.drop);assert.equal(s.us,cfg.slots[step.i]);
        }
        if(step.hold==='attached')assert.equal(a.items[step.i],p);
    }
    assert(unverified>0);assert(maxOffset<.1);assert(Number.isFinite(min)&&min>0);
    const end=K.sample(plan,plan.total);
    assert.equal(end.items.length,mode==='one'?1:3);
    assert.equal(end.s.us,mode==='one'?1640:774);
    assert.equal(end.s.z,cfg.high);assert.equal(end.s.grip,cfg.half);
    console.log(mode,'min support section gap (mm)',min.toFixed(3),'max slot residual (mm)',maxOffset.toFixed(4));
    for(const step of plan.steps)if(step.from.us!==step.to.us){
        assert.equal(step.from.dm,cfg.drop);assert.equal(step.to.dm,cfg.drop);
    }
    assert.equal(plan.steps.filter(s=>s.to.dm===cfg.home&&s.from.dm!==cfg.home).length,0);
}
assert.deepEqual(K.pulses(K.body(1000,0,0)),[13403,-13403,13403,-13403]);
assert.deepEqual(K.pulses(K.body(0,100,0)),[1340,1340,-1340,-1340]);
assert.deepEqual(K.pulses(K.body(0,0,90)),[-3842,-3842,-3842,-3842]);
const drive=K.plan('drive'),end=K.sample(drive,drive.total);
assert(Math.hypot(end.s.left,end.s.forward,end.s.turn)<1e-9);
// Validate the fitted STEP-derived meshes, not the former scaled placeholder wheel.
assert(!parts.some(([node])=>node==='wheel'));
require('../boards/sim/rear.js');
require('../boards/sim/wheel76.js');
function asset(data){
    const buf=require('node:zlib').gunzipSync(Buffer.from(data.mesh,'base64'));
    let offset=0;const rows={};
    for(const [node,col,n,m] of data.parts){
        assert(data.colors[col]&&m>0&&n>0);
        const v=new Int16Array(buf.buffer,buf.byteOffset+offset,n*3);offset+=6*n;
        const ix=new Uint16Array(buf.buffer,buf.byteOffset+offset,m*3);offset+=6*m;
        assert(ix.every(i=>i<n),node);
        rows[node]??=[];
        for(let i=0;i<v.length;i+=3)rows[node].push([v[i]/64,v[i+1]/64,v[i+2]/64]);
    }
    assert.equal(offset,buf.length);
    return rows;
}
const rear=asset(window.rearAssembly),wheel=asset(window.wheel76Assembly);
assert.equal(Object.keys(rear).length,9);
assert.equal(Object.keys(wheel).length,7);
const radial=([x,y,z])=>Math.hypot(y,z);
const range=a=>a.reduce(([l,h],v)=>[Math.min(l,v),Math.max(h,v)],[Infinity,-Infinity]);
const [hole]=range(wheel.flange.map(radial));
const [shaftStart,shaftEnd]=range(wheel.dshaft.map(p=>p[0]));
const [,shaftR]=range(wheel.dshaft.map(radial));
const [,outerR]=range(wheel.roller.map(radial));
assert(Math.abs(hole-2.55)<.02&&Math.abs(shaftR-2.5)<.02&&hole>shaftR);
assert(Math.abs(outerR-38)<.2);
assert.equal(shaftStart,-26);assert.equal(shaftEnd,-4);
assert(Math.abs(range(wheel.dshaft.filter(p=>p[0]>-20).map(p=>p[2]))[0]+2)<.02);
assert(range(rear.display.map(p=>p[2]))[1]<-150);
assert(range(rear.pack.map(p=>p[1]))[0]>=80.3);
for(const key of ['wheel','rear']){
    const plan=K.plan(key);
    assert.equal(K.sample(plan,plan.steps[0].end).s.spread,100);
    assert.equal(K.sample(plan,plan.total).s.spread,0);
    assert.equal(K.sample(plan,plan.total).s.spin,key==='wheel'?360:0);
}
const field=require('../boards/sim/field.js');
const race=field.plan();
assert.equal(race.steps.filter(s=>s.name==='夹紧').length,24);
assert.equal(race.steps.filter(s=>s.name==='释放').length,24);
assert.equal(Object.keys(race.marks).length,8);
const first=field.sample(race,0),last=field.sample(race,race.total);
assert.equal(last.s.forward,first.s.forward);assert.equal(last.s.left,first.s.left);
// 验证转盘、夹爪和料盘交接点连续，允许第二批在原料区补料时出现。
for(const step of race.steps){
    const before=field.sample(race,step.start-.000001),after=field.sample(race,step.start);
    for(const [i,p] of before.blocks.entries()){
        if(!p)continue;
        assert(Math.hypot(...p.map((v,j)=>v-after.blocks[i][j]))<.01,step.name+' 物料跳变');
    }
    for(const q of [0,.5,1]){
        const a=field.sample(race,step.start+step.duration*q);
        const r=Math.hypot(a.p.f,a.p.l);
        assert(r>=110.2&&r<286.75);
        assert(a.wheels.every(Number.isFinite));
        if(step.from.us!==step.to.us)assert(a.s.h>=205);
    }
}
for(let i=0;i<3;i++){
    const p=last.blocks[i],j=field.colors.lastIndexOf(field.colors[i]),q=last.blocks[j];
    assert.equal(q[2]-p[2],76);
    assert(Math.hypot(q[0]-p[0],q[1]-p[1])<.01);
}
console.log('PASS 7 scenes, 24 transfers, 2 batches, wheel and arm kinematics, all 3 stacks');
