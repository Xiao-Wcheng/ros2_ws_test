const {test}=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
const make=runInNewContext(['resources/model.js','src/studio.js'].map(
  f=>readFileSync(join(__dirname,'..',f),'utf8')).join('\n')+
  '\n(dz=0)=>studioEngine({...studioK,slab:{...studioK.slab,z:studioK.slab.z+dz}})');
const near=(a,b,eps=.001)=>assert.ok(Math.abs(a-b)<eps,a+' expected '+b);
function detection(e,dz=0){
  const [x,y,z]=[-449.5,1.3,-201.051007+dz];
  const [c,s]=e.K.ori;
  return {center:[640,360],point_id:13,state:'unbound',decision:'AVAILABLE',valid_depth_samples:12,
    camera_xyz_mm:[0,0,660],rpy_rad:[Math.PI,0,Math.atan2(-s,-c)],base_tcp_mm:[x,y,z],
    R_B_G:[[-c,-s,0],[-s,c,0],[0,0,-1]]};
}
const {plan,capture,begin,detections}=require('./detection_fixture.cjs');
test('the binocular bundle contains no target height and both eye projections use the same extrinsics',()=>{
  const a=make(),b=make(40),g=a.stereoGeometry(a.simSnapshot());
  assert.equal(JSON.stringify(g),JSON.stringify(b.stereoGeometry(b.simSnapshot())));
  const f=a.frames(a.s.q),left=a.wrist(f,a.lenses.left),right=a.wrist(f,a.lenses.right),rgb=a.wrist(f,a.lenses.rgb);
  for(const xyz of [[652,95,-316],[690,1,-241],[625,88,-108]]){
    const l=left.project(...xyz),r=right.project(...xyz);
    near(l[1],r[1]);
    near(g.stereo.baseline_m*1000*g.stereo.left.fx/(l[0]-r[0]),l[2]);
    const [u,v,z]=rgb.project(...xyz);
    const ray=[(u-640)*z/900,(v-360)*z/900,z,1000];
    const base=a.toBase(...xyz);
    for(let i=0;i<3;i++)near(g.T_B_C[i].reduce((v,x,j)=>v+x*ray[j],0),base[i]);
  }
});
test('hand-eye direction, units, tool offset and stale frames are checked',()=>{
  const e=make(),frame=e.simSnapshot(),identity=[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]];
  assert.match(e.calibrate(JSON.stringify({T_B_C:identity}),'T_F_C','m'),/T_B_C/);
  assert.ok(e.calibrate('[[0]]','T_F_C','m'));
  const bad=structuredClone(identity);bad[2][2]=-1;
  assert.ok(e.calibrate(JSON.stringify(bad),'T_F_C','mm'));
  assert.equal(e.calibrate(JSON.stringify({T_G_C:identity}),'T_G_C','mm'),null);
  assert.throws(()=>e.stereoGeometry(frame));
  const tool=e.simSnapshot().baseCamera;
  const offset=structuredClone(identity);
  [0.009032,-0.010492,0.275181].forEach((v,i)=>offset[i][3]=v);
  assert.equal(e.calibrate(JSON.stringify(offset),'T_F_C','m'),null);
  e.simSnapshot().baseCamera.forEach((x,i)=>near(x,tool[i]));
  const g=e.simSnapshot();e.reset();
  assert.match(e.executePlan(g,detection(e),{}),/重新识别/);
});
test('valid measured XYZ survives SDK execution, seat scoring, wire feed, observation and confirmation',()=>{
  const e=make(),d=detection(e,5),f=capture(e,[d]),p=plan(e,d);
  assert.ok(e.select(0));
  assert.equal(e.executePlan(f,d,p),null);
  assert.ok(!e.pending.contact);
  e.advance(e.job.T);e.advance(e.job.T);e.advance(.75);
  assert.equal(e.job.type,'pulse');
  near(e.tying().progress,.25);
  near(e.pending.contact.z_mm,5,.005);
  near(e.pending.contact.xy_mm,Math.hypot(1.5,1.3),.005);
  const q=e.toBase(...e.jaw(e.s.q));
  d.base_tcp_mm.forEach((x,i)=>near(q[i],x,.005));
  const key=e.tying().key;
  e.advance(30);assert.equal(e.s.phase,'review');assert.equal(e.tying().progress,1);
  assert.ok(e.check(true));e.advance(30);
  assert.ok(e.ready());assert.equal(e.s.results[key],'done');
  capture(e,[d]);
  assert.equal(e.points().length,0);
  assert.ok(!e.select(0));
  assert.ok(e.executePlan(e.simSnapshot(),d,p));
  assert.ok(!e.job);
});
test('wrong measured height is preserved until evaluation and never creates a fake tie',()=>{
  const e=make(),d=detection(e,25),reply=plan(e,d);
  const f=capture(e,[d]);assert.ok(e.select(0));
  assert.equal(e.executePlan(f,d,reply),null);
  e.advance(30);
  near(e.toBase(...e.jaw(e.s.q))[2],d.base_tcp_mm[2],.005);
  assert.ok(!e.job&&!e.tying()&&!e.s.pulse&&!e.check(true));
  assert.match(e.target().miss,/未出丝/);
  assert.ok(e.backHome());e.advance(30);assert.ok(e.ready());
});
test('no motion for invalid depth, rejection, stale data, out of range, incomplete path or incorrect rotation',()=>{
  const e=make(),d=detection(e),p=plan(e,d);
  for(const bad of [{state:'bound'},{decision:'REJECTED'},{valid_depth_samples:0},
       {camera_xyz_mm:null},{R_B_G:null},{R_B_G:[[1,0,0],[0,1,0],[0,0,1]]}]){
    const row={...d,...bad},f=capture(e,[row]);
    if(e.points().length)assert.ok(e.select(0));
    assert.ok(e.executePlan(f,row,p));assert.ok(!e.job);
  }
  const f=capture(e,[d]);assert.ok(e.select(0));
  assert.equal(e.executePlan(f,d,{ok:false,error:'超出执行范围'}),'超出执行范围');
  p.path_rad.pop();assert.ok(e.executePlan(f,d,p));
  assert.ok(e.ready()&&!e.job&&!e.s.pulse);
});
test('no default targets, no implicit selection, no built-in binding route',()=>{
  const e=make();
  assert.equal(e.points().length,0);
  assert.equal(e.target(),null);assert.equal(e.s.sel,-1);
  assert.ok(!e.select(0)&&!e.atObservation());
  for(const action of ['once','approach','lower','fire'])assert.equal(e.point(action),false);
  const rows=detections(e,11);
  rows[1].state='bound';
  rows[2].decision='REJECTED';
  rows[3].valid_depth_samples=0;
  rows[9].R_B_G[0][0]=0;
  const frame=capture(e,rows);
  assert.equal(e.target(),null);
  assert.deepEqual(Array.from(e.points(),p=>p.name),['视觉 P01','视觉 P05','视觉 P06','视觉 P07','视觉 P08','视觉 P09','视觉 P11']);
  assert.ok(e.executePlan(frame,rows[0],plan(e,rows[0])));
  assert.ok(!e.job&&e.select(6)&&!e.select(7));
  assert.equal(e.target().detection,rows[10]);
  assert.ok(e.lock()&&!e.select(1)&&e.lock());
  assert.equal(e.target().detection,rows[10]);
  assert.ok(e.select(-1));assert.equal(e.target(),null);
  assert.equal(e.points().length,7);
  capture(e,[]);assert.equal(e.points().length,0);
});
test('only the current frame and explicitly selected detection can start motion',()=>{
  const e=make(),d=detection(e),reply=plan(e,d);
  const first=capture(e,[d]),other={...d,point_id:1},second=capture(e,[d,other]);
  assert.ok(!e.setDetections(first,[d]));
  assert.ok(e.select(0));
  for(const [frame,sample] of [[first,d],[second,other],[second,{...d}],[{...second},d]]){
    assert.ok(e.executePlan(frame,sample,reply));
    assert.equal(e.job,null);
  }
  const unselected=e.snapshot();
  assert.equal(unselected.sel,-1);
  assert.ok(e.restore(unselected));assert.equal(e.points().length,0);
  assert.ok(!e.setDetections(second,[d]));
  const f=capture(e,[d]);assert.ok(e.select(0));
  e.clearDetections();
  assert.equal(e.target(),null);assert.ok(!e.setDetections(f,[d]));
  capture(e,[d]);assert.ok(e.select(0));assert.equal(e.calibrate(''),null);
  assert.equal(e.points().length,0);
  capture(e,[d]);assert.ok(e.select(0)&&e.jog(0,1));assert.equal(e.points().length,0);
  e.advance(3);assert.ok(e.free()&&!e.home());
  const lifted=capture(e,[d]);assert.ok(e.select(0)&&e.config('lift',75));
  assert.equal(e.target().detection,d);
  assert.match(e.executePlan(lifted,d,reply),/高度/);
  const newer=plan(e,d);
  assert.equal(e.executePlan(e.simSnapshot(),d,newer,true),null);
  newer.path_rad[2][0]=NaN; // The accepted trajectory is frozen inside the engine.
  e.clearDetections();e.advance(30);
  assert.ok(e.point('lower'));e.advance(30);assert.ok(e.point('fire'));e.advance(30);
  assert.ok(e.check(true));e.advance(30);
  assert.equal(e.target(),null);assert.equal(e.points().length,0);
  const trace=e.dump().records.filter(r=>['arm.approach','arm.align','binding.trigger'].includes(r.kind));
  assert.equal(trace.length,3);
  assert.ok(trace.every(r=>r.args.solver===newer.solver&&r.args.lift_mm===75&&r.args.point_id===13));
});
test('persisted approach and aligned phases allow retraction but never a new descent or trigger',()=>{
  const e=make();begin(e,true);e.advance(30);
  for(const phase of ['above','aligned']){
    if(phase==='aligned'){assert.ok(e.point('lower'));e.advance(30)}
    assert.equal(e.s.phase,phase);
    const f=make();
    assert.ok(f.restore(e.snapshot()));
    assert.ok(!f.point('lower')&&!f.point('fire')&&!f.s.pulse);
    assert.equal(f.points().length,0);
    assert.ok(f.backHome());f.advance(30);assert.ok(f.ready());
    assert.equal(f.target(),null);
  }
});
