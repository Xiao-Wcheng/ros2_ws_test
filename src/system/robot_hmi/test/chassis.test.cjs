const {capture}=require('./detection_fixture.cjs');
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
const {make,meshes}=runInNewContext(['resources/model.js','src/studio.js'].map(
  path=>readFileSync(join(__dirname,'..',path),'utf8')).join('\n')+
  '\n;({make:()=>studioEngine(studioK), meshes:studioMeshes})');
const near=(a,b,t=1e-6)=>assert.ok(Math.abs(a-b)<t,`${a} instead of ${b}`);
test('highlight the final world rail throughout all cycles and pause, never the intermediate bar',()=>{
  const e=make();
  assert.ok(e.step('right'));
  for(const dt of [0,1.4,1.6,3,2.9]){
    e.advance(dt);near(e.destination,671.5);
  }
  e.pause();e.advance(20);near(e.destination,671.5);
  e.pause();e.advance(1);assert.equal(e.destination,null);
  e.config('bars',2);e.step('left');near(e.destination,371.5);
  e.stop();assert.equal(e.destination,null);
  e.step('forward');assert.equal(e.destination,null);
});

test('preview has separate tyre, shaft, carriage and foot geometry',()=>{
  for(let i=7;i<=12;i++){
    const parts=meshes.filter(p=>p[0]===i&&!p[4]);
    assert.ok(parts.length>=2,'missing chassis visuals for group '+i);
  }
});
test('wheel axes stay fixed, angle is signed distance over each rolling radius',()=>{
  const e=make();
  assert.ok(e.step('forward'));
  e.advance(.5);
  const m=e.frames(e.s.q);
  for(let i=0;i<4;i++){
    // 25 mm slot root, 5/27 flank, a 3 mm radius round bar.
    const f=m[i+7], angle=-25/(i%2?25:25.101161);
    near(f[3],i%2?-8:251.5);near(f[7],i<2?-150:150);
    near(f[11],-284.2);near(f[4],Math.cos(angle),.0001);near(f[8],Math.sin(angle),.0001);
  }
  const neutral=e.frames(e.s.q,false);
  near(neutral[7][8],0);
  assert.ok(e.pause());e.advance(1);assert.deepEqual(e.frames(e.s.q),m);
  assert.ok(e.stop());assert.deepEqual(e.frames(e.s.q),m);
  assert.ok(e.config('distance',25)&&e.step('back'));e.advance(.5);
  assert.deepEqual(e.frames(e.s.q),neutral);
});
test('each bar gets a complete support cycle, feet stay planted as the body moves',()=>{
  for(const sign of [-1,1]){
    const e=make(),start=e.frames(e.s.q);
    assert.ok(e.config('bars',2)&&e.step(sign>0?'right':'left'));
    for(let cycle=0;cycle<2;cycle++){
      e.advance(.5);
      const free=e.frames(e.s.q);
      for(let i of [11,12])near(free[i][3]-start[i][3],75*sign);
      near(e.s.x,cycle*sign*150);
      e.advance(.5);
      const support=e.frames(e.s.q);
      assert.ok(support[0][11]>0);
      near(support[12][11]-start[12][11],-28.301,.1);
      near(support[6][11]-start[6][11],support[0][11]);
      const foot=e.s.x+support[12][3];
      for(let i=0;i<4;i++){
        e.advance(.25);
        const m=e.frames(e.s.q);
        near(e.s.x+ m[12][3],foot);
        near(m[12][11],support[12][11]);near(m[7][8],start[7][8]);
        near(m[11][3]-start[11][3],m[12][3]-start[12][3]);
        assert.ok(Math.abs(m[11][3]-start[11][3])<=100);
      }
      e.advance(1);near(e.s.x,(cycle+1)*sign*150);
      assert.deepEqual(e.frames(e.s.q),start);
    }
    assert.equal(e.s.count[1],1);
  }
});
test('stop between bars keeps the load supported until explicit seating, without counting the aborted step',()=>{
  const e=make(),start=e.frames(e.s.q);
  e.step('left');e.advance(1.25);const m=e.frames(e.s.q);
  assert.ok(e.pause());e.advance(10);assert.deepEqual(e.frames(e.s.q),m);
  assert.ok(e.stop());near(e.s.x,-37.5);
  assert.deepEqual(e.frames(e.s.q),m);
  assert.ok(!e.step('forward')&&!e.point('once')&&!e.jog(0,1));
  assert.ok(e.seat());e.advance(10);
  near(e.s.x,0);assert.deepEqual(e.frames(e.s.q),start);
  assert.equal(e.s.count[1],0);
  assert.ok(e.reset());near(e.s.x,0);
});
test('stopping anywhere in a transfer freezes the support, including directly over a rail',()=>{
  for(const dir of ['left','right'])for(const dt of [.12,.75,.9,1,1.45,2,2.1,2.4,2.8,3.9]){
    const e=make();
    assert.ok(e.step(dir));e.advance(dt);
    const start=e.frames(e.s.q),x=e.s.x, saved=e.snapshot();
    assert.ok(e.stop());e.advance(30);
    assert.ok(e.needsSeat&&!e.ready()&&!e.jog(0,1)&&!e.point('once'));
    const restored=make();
    assert.ok(restored.restore(saved));
    for(const sim of [e,restored]){
      const unchanged=()=>sim.frames(sim.s.q).flat().forEach((v,i)=>near(v,start.flat()[i]));
      unchanged();assert.ok(sim.needsSeat&&sim.seat());unchanged();
      near(sim.destination,221.5+Math.round(x/150)*150);
      sim.advance(.012);const mid=sim.frames(sim.s.q);
      assert.ok(sim.stop());assert.deepEqual(sim.frames(sim.s.q),mid);
      assert.ok(sim.seat());sim.advance(10);
      near(sim.s.x,Math.round(x/150)*150);assert.ok(sim.ready());
      assert.equal(sim.s.count[1],0);near(sim.chassis.rise,0);near(sim.chassis.slide,0);
    }
  }
});
test('the two V grooves track one upper longitudinal bar, then land N bars away in one command',()=>{
  for(const bars of [1,2,3,7,10])for(const sign of [-1,1]){
    const e=make();
    function verify(index){
      const worldX=e.scene.x0+(16+index)*150;
      const f=e.frames(e.s.q);
      for(const group of [7,9]){
        const w=f[group];
        near(e.s.x+w[3]-30*w[2],worldX);
        // Circle-to-flank perpendicular distance = nominal bar radius.
        near((w[11]-25-(e.scene.z+3))/Math.hypot(1,5/27),3,.001);
      }
      near(f[9][7]-f[7][7],300);
      assert.equal(e.target(),null);capture(e);assert.ok(e.select(0));
      near(e.target().wx,worldX+300);near(e.target().z,e.scene.z);
    }
    verify(0);e.step('forward');e.advance(3);verify(0);
    e.config('bars',bars);assert.ok(e.step(sign>0?'right':'left'));
    e.advance(100);verify(bars*sign);assert.equal(e.s.count[1],1);
    e.step('back');e.advance(3);verify(bars*sign);
    e.step(sign>0?'left':'right');e.advance(100);verify(0);
  }
});
test('recognized targets sit on the slab, out of bounds steps are declined',()=>{
  const e=make();
  assert.equal(e.scene.length,5000);
  capture(e);
  assert.equal(e.points().length,6);
  for(const p of e.points()){
    near((p.wx-e.scene.x0)%150,0);near((p.wy-e.scene.y0)%150,0);
  }
  e.config('bars',10);assert.ok(e.step('right'));e.advance(99);
  assert.equal(e.step('right'),false);assert.equal(e.s.x,1500);
});
