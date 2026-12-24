const test=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');

// Render a flat plate of CAD at a chosen screen depth. Transparent samples
// reveal the underlying slab and opaque ones show the front of the plate.
function raster(){
  let image;
  const ctx={
    createImageData:(w,h)=>({w,data:new Uint8ClampedArray(w*h*4)}),
    putImageData:i=>{image=i},save(){},restore(){},drawImage(){},
  };
  const factory=runInNewContext(readFileSync(join(__dirname,'../src/renderer.js'),'utf8')+'\ncadRaster',
    {atob,document:{createElement:()=>({getContext:()=>ctx})}});
  const triangle=Buffer.from(new Int16Array([-2000,-2000,0,2000,-2000,0,0,2000,0]).buffer).toString('base64');
  const draw=factory([[0,'#ec880a',triangle,'AAABAAIA']]);
  return (depth,steel,aa=false,focal=0)=>{
    const m=[1,0,0,32,0,1,0,32,0,0,1,depth,0,0,0,1];
    draw(ctx,64,64,[m],false,aa,{steel,focal});
    const {w,data}=image;
    return (x,y)=>data[(y*w+x)*4+3]!==0;
  };
}
const steel={x:7,y:-3,z:5,r:3,view:[1,0,0,25.5,0,1,0,35.5,0,0,1,-5,0,0,0,1]};

test('the nearer cylinder blocks a tool behind the steel, never a tool in front',()=>{
  const render=raster();
  const mid=render(4.8,steel);
  assert.equal(mid(32,32),false);
  assert.equal(mid(34,10),false);
  assert.equal(mid(35,10),true);
  assert.equal(mid(15,32),true);
  const back=render(-1,steel);
  assert.equal(back(15,32),false);
  assert.equal(back(15,15),true);
  assert.equal(render(7,steel)(32,32),true);
  assert.equal(render(-1)(32,32),true);
});
test('oblique projection accounts for changing axis depth and ray length inside the bar',()=>{
  const tilted={x:0,y:0,z:0,r:3,view:[1,0,0,32.5,0,.6,-.8,32.5,0,.8,.6,9,0,0,0,1]};
  const render=raster();
  // At (32.5,32.5) the ray enters the upper bar at depth 19.
  const mask=render(18.5,tilted);
  assert.equal(mask(32,32),false);
  assert.equal(mask(32,31),true);
  assert.equal(render(19.1,tilted)(32,32),true);
});
test('supersampling scales both layers and wrist perspective ignores the detail mask',()=>{
  const render=raster(),mask=render(4,steel,true);
  assert.equal(mask(64,64),false);
  assert.equal(mask(71,64),true);
  assert.equal(render(7,steel,true)(64,64),true);
  assert.equal(render(50,{...steel,z:90},false,100)(32,32),true);
});
