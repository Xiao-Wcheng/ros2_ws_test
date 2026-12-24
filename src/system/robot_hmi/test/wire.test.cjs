const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {runInNewContext} = require('node:vm');
const {drawSlab, bindingWire, wireRadius} = runInNewContext(
  readFileSync(join(__dirname, '../src/slab.js'), 'utf8')+
  '\n({drawSlab, bindingWire, wireRadius})');
const distance = (a,b) => Math.hypot(...a.map((v,i)=>v-b[i]));
const length = p => p.reduce((l,v,i)=>i?l+distance(v,p[i-1]):0,0);

test('0.8 mm wire passes twice under and over both 6 mm bars without penetrating them',()=>{
  assert.equal(wireRadius,.4);
  const p=bindingWire(6);
  let down=0,up=0;
  for(let i=1;i<p.length;i++){
    const a=p[i-1], b=p[i];
    assert.ok(distance(a,b)<.7);
    if(a[2]>0&&b[2]<=0)down++;
    if(a[2]<0&&b[2]>=0)up++;
    for(const t of [0,.5,1]){
      const [x,y,z]=a.map((v,j)=>v+(b[j]-v)*t);
      assert.ok(Math.hypot(x,z-3)>=3+wireRadius);
      assert.ok(Math.hypot(y,z+3)>=3+wireRadius);
    }
  }
  assert.deepEqual([down,up],[2,2]);
  const low=Math.min(...p.map(v=>v[2]));
  assert.ok(low<=-6.4&&low>=-6.6);
  assert.ok(p[0][2]>11&&p.at(-1)[2]>11&&distance(p[0],p.at(-1))>.8);
});

test('feed advances uniformly along the strand, then both ends twist above the contact',()=>{
  assert.equal(bindingWire(6,0).length,0);
  const half=length(bindingWire(6,.36)), full=length(bindingWire(6,.72));
  assert.ok(Math.abs(2*half-full)<1e-6);
  const partial=bindingWire(6,.86), done=bindingWire(6);
  assert.ok(length(partial)>full&&length(partial)<length(done));
  const twists=done.slice(0,done.findIndex(v=>v[2]<7)).filter((p,i)=>i&&p[1]*done[i-1][1]<0);
  assert.equal(twists.length,4);
});

function render(project,camera,extra={}){
  const plates=[],strokes=[],dots=[];
  let path;
  const ctx={
    canvas:{width:640,height:360},save(){},restore(){},clip(){},closePath(){},
    fillRect(x,y,w,h){dots.push({u:x+w/2,v:y+h/2,w,h,color:this.fillStyle})},
    createLinearGradient(x,y,u,v){return {floor:u===640&&v===360,addColorStop(){}}},
    beginPath(){path=[]},moveTo(x,y){path.push([x,y])},lineTo(x,y){path.push([x,y])},
    fill(){if(typeof this.fillStyle!=='string'&&this.fillStyle.floor)plates.push(path)},
    stroke(){strokes.push({path,width:this.lineWidth,color:this.strokeStyle})},
  };
  drawSlab(ctx,{x0:-150,y0:-150,length:300,pitch:150,diameter:6,z:0,results:{},...extra},project,false,camera);
  return {plates,strokes,dots};
}

test('the top of the slab is 25 mm below the bottom of the lower bar',()=>{
  const {plates}=render((x,y,z)=>[320+x,180+y-z],false);
  assert.equal(plates.length,1);
  assert.equal(Math.min(...plates[0].map(v=>v[1])),180-150+6+25);
});

test('the wrist sees only the front wrap through the centre, and the finished tie survives release',()=>{
  const project=(x,y,z)=>[320+6400*x/(320-z),180-6400*y/(320-z),320-z];
  const renderTie=extra=>render(project,true,extra).strokes;
  const feeding=progress=>renderTie({tying:{key:'0,0',progress}});
  const done=renderTie({results:{'0,0':'done'}});
  assert.deepEqual(feeding(0),[]);
  assert.ok(feeding(.25).length>0);
  assert.notDeepEqual(feeding(.5),done);
  assert.deepEqual(feeding(1),done);
  // At 20 px/mm a 0.8 mm wire behind the contact plane would be narrower
  // than 16 px. No such spans may be painted over the centre of the bars.
  const front=done.filter(s=>s.color==='#414c55'&&s.path.some(([u,v])=>Math.hypot(u-320,v-180)<40));
  assert.ok(front.length&&front.every(s=>s.width>16&&s.width<17));
  assert.deepEqual(renderTie({results:{'0,0':'retry'}}),[]);
});

test('IR dots have separate stereo disparities on the slab and the two cylindrical bar surfaces',()=>{
  const f=290,baseline=50;
  const eye=offset=>(x,y,z)=>[320+f*(x-offset)/(365-z),180-f*y/(365-z),365-z];
  const ir={infrared:true};
  const left=render(eye(0),true,ir).dots,right=render(eye(baseline),true,ir).dots;
  assert.deepEqual(render(eye(0),true,ir).dots,left);
  assert.equal(left.length,right.length);
  let floor=0,lower=0,upper=0;
  left.forEach(({u,v,w,h},i)=>{
    assert.ok(w===h&&w>1);
    assert.ok(Math.abs(v-right[i].v)<1e-7);
    const z=365-f*baseline/(u-right[i].u);
    if(Math.abs(z+31)<1e-6)floor++;
    else if(z>=-.55&&z<=1e-6)lower++;
    else if(z>=5.45&&z<=6.000001)upper++;
    else assert.fail('dot off physical surface at z='+z);
  });
  assert.ok(floor>=2400&&lower>=290&&upper>=290);
  const rgb=render(eye(0),true).dots;
  assert.ok(rgb.length<floor&&rgb.every(d=>d.w>d.h));
  assert.deepEqual(render(eye(0),true,{infrared:false}).dots,rgb);
});
