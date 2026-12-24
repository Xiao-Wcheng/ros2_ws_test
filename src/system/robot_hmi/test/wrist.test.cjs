const {test}=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
const engine=runInNewContext(['resources/model.js','src/studio.js'].map(
  p=>readFileSync(join(__dirname,'..',p),'utf8')).join('\n')+
  '\n;()=>studioEngine(studioK)');
const {detections,capture,begin}=require('./detection_fixture.cjs');
const near=(a,b,t=.01)=>assert.ok(Math.abs(a-b)<t,`${a} expected near ${b}`);
test('camera uses the URDF housing, positive optical depth and the moving chassis',()=>{
  const e=engine(),cam=e.wrist();
  near(cam.origin[0],704.11,.1);near(cam.origin[1],109.02,.1);near(cam.origin[2],349.2,.1);
  const center=cam.project(685.9,101.1,-300);
  near(center[0],320,.3);near(center[1],180,.3);near(center[2],649.5,.4);
  assert.ok(cam.project(704,109,500)[2]<0);
  e.step('forward');e.advance(2);
  const after=e.wrist().project(685.9,101.1,-300);
  near(after[1]-center[1],100*cam.focal/center[2],.2);
  const p=e.wrist().project(685.9,201.1,-300);
  p.forEach((x,i)=>near(x,center[i]));
});
test('real joint transforms change the virtual frame, independent of the orbit camera',()=>{
  const e=engine(),before=e.wrist().project(650,150,-300);
  assert.ok(e.jog(5,5));e.advance(1);
  const after=e.wrist().project(650,150,-300);
  assert.ok(Math.hypot(after[0]-before[0],after[1]-before[1])>4);
  e.backHome();e.advance(5);
  assert.deepEqual(e.wrist().project(650,150,-300),before);
});
test('wrist sees the surface getting closer during approach and lowering',()=>{
  const e=engine(),p=begin(e,true),distance=()=>e.wrist().project(p.wx,p.wy,p.z)[2];
  const home=distance();
  e.advance(30);const above=distance();
  e.point('lower');e.advance(30);
  assert.ok(home>above&&distance()>200);near(above-distance(),100,.1);
});

test('test detections stay in the optical frustum from HOME to verification',()=>{
  for(const dy of [-75,-1,0,70,74,75,100]){
    const e=engine();
    if(dy){
      e.config('distance',Math.abs(dy));e.step(dy>0?'forward':'back');e.advance(60);
    }
    capture(e);
    assert.equal(e.points().length,6);
    for(const p of e.points()){
      const cam=e.wrist(),[x,y,d]=cam.project(p.wx,p.wy,p.z);
      assert.ok(d>5&&x>0&&x<cam.width&&y>0&&y<cam.height,p.name+' at Y='+dy);
    }
  }
  for(const lift of [50,100,200])for(let i=0;i<6;i++){
    const e=engine();
    e.config('lift',lift);
    const p=begin(e,true,detections(e),i);
    for(const step of ['approach','lower','fire']){
      if(step!=='approach')assert.ok(e.point(step));
      e.advance(60);
      const cam=e.wrist(),[x,y,z]=cam.project(p.wx,p.wy,p.z);
      assert.ok(z>5&&x>12&&x<cam.width-12&&y>12&&y<cam.height-12);
    }
    assert.equal(e.s.phase,'review');
    near(e.jaw(e.s.q)[2],p.z+lift);
  }
});

test('wrist depth detects tool occlusion and the lift exposes the intersection for review',()=>{
  const ctx={
    createImageData:(w,h)=>({data:new Uint8ClampedArray(w*h*4)}),
    putImageData(){},drawImage(){},save(){},restore(){},
  };
  const cad=runInNewContext(['resources/model.js','src/renderer.js'].map(
    p=>readFileSync(join(__dirname,'..',p),'utf8')).join('\n')+'\ncadRaster(studioMeshes)',
    {atob,document:{createElement:()=>({getContext:()=>ctx})}});
  const e=engine();
  const visibility=()=>{
    const f=e.frames(e.s.q),cam=e.wrist(f);
    cad(ctx,cam.width,cam.height,f.map(m=>e.mul(cam.view,m)),false,false,{focal:cam.focal});
    return cam.sight(e.target(),cad.wristDepth).kind;
  };
  assert.equal(e.wrist().sight({wx:0,wy:0,z:900},cad.wristDepth).kind,'outside');
  for(const lift of [50,100,200]){
    assert.ok(e.config('lift',lift));
    begin(e,true);e.advance(60);
    assert.equal(visibility(),'clear');
    assert.ok(e.point('lower'));e.advance(60);
    assert.equal(visibility(),'occluded');
    assert.ok(e.point('fire'));e.advance(60);
    assert.equal(visibility(),'clear');
    assert.ok(e.check(false));e.advance(60);
  }
});
