const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {runInNewContext} = require('node:vm');
const draw = runInNewContext(readFileSync(join(__dirname, '../src/slab.js'), 'utf8')+'\ndrawSlab');
const scene = {x0:-100, y0:-150, length:5000, pitch:150, diameter:8, z:-300, results:{}};

// Record projected silhouettes. No DOM, native canvas or screenshot dependency.
function render(project, camera=false, results={}, dark=false,extra={}) {
  const paths=[];
  let current;
  const point=(x,y)=>{
    assert.ok(Number.isFinite(x)&&Number.isFinite(y));
    current.push([x,y]);
  };
  const ctx={
    canvas:{width:640,height:360},
    save(){}, restore(){}, clip(){}, beginPath(){}, closePath(){}, fillRect(){}, fill(){}, stroke(){},
    moveTo(x,y){paths.push(current=[]);point(x,y)}, lineTo:point,
    createLinearGradient(){return {addColorStop(){}}},
  };
  draw(ctx,{...scene,results,...extra},project,dark,camera);
  return paths;
}
test('camera guide overlay is limited to the destination, off-screen targets paint nothing',()=>{
  const project=(x,y,z)=>[x,y,1];
  const overlay=x=>render(project,false,{},false,{highlightX:x,overlayOnly:true});
  const bands=overlay(350);
  assert.ok(bands.length>0&&bands.every(path=>path.every(([x])=>Math.abs(x-350)<20)));
  assert.equal(overlay(1100).length,0);
});

test('the main view keeps the world pitch and puts lower bars below the crossing',()=>{
  const bars=render((x,y,z)=>[x+10, y-(z+300)+50, 1]);
  const spans=(axis,extent)=>bars.flatMap(path=>{
    const along=path.map(p=>p[1-axis]),across=path.map(p=>p[axis]);
    if(Math.max(...along)-Math.min(...along)<extent) return [];
    const a=Math.min(...across),b=Math.max(...across);
    return Math.abs(b-a-8)<1e-6?[(a+b)/2]:[];
  });
  // Lower layer is 4 mm below the crossing, upper layer runs along Y.
  // This projection tilts around X, so the vertical bars retain full width.
  const x=spans(0,350);
  for (const at of [60,210,360,510]) assert.ok(x.includes(at));
  assert.ok(bars.some(p=>Math.max(...p.map(v=>v[0]))-Math.min(...p.map(v=>v[0]))>=630 &&
    Math.abs((Math.max(...p.map(v=>v[1]))+Math.min(...p.map(v=>v[1])))/2-54)<1e-6));
});

test('wrist translation moves the steel in pixels and doubling depth halves its apparent width',()=>{
  for(const [cx,cz,centre,width] of [[200,164,320,8],[250,164,270,8],[200,624,320,4]]) {
    // Keep the finite end of the rod outside the field of view at both heights.
    const paths=render((x,y,z)=>[320+460*(x-cx)/(cz-z),180-460*(y-300)/(cz-z),cz-z],true);
    assert.ok(paths.some(path=>{
      const x=path.map(p=>p[0]),y=path.map(p=>p[1]);
      // An off-axis cylinder subtends a slightly wider angle than a flat strip.
      const radius=width/2*Math.hypot(1,(centre-320)/460);
      return Math.max(...y)-Math.min(...y)>=359 &&
             Math.abs(Math.min(...x)-(centre-radius))<.01 &&
             Math.abs(Math.max(...x)-(centre+radius))<.01;
    }));
  }
});

test('a bar crossing the near plane stays on screen and geometry behind the lens disappears',()=>{
  const paths=render((x,y,z)=>[320+460*y/x,180-460*z/x,x],true);
  assert.ok(paths.some(p=>p.some(([u,v])=>Math.abs(u-320)<10&&v>=359) &&
                          p.some(([u,v])=>Math.abs(u-320)<10&&v<230)));
  assert.equal(render((x,y,z)=>[x,y,z],true).length,0);
});

test('only confirmed ties change the projected wrist frame, independent of the UI theme',()=>{
  const pose=(x,y,z)=>[320+460*(x-200)/-z,180-460*(y-150)/-z,-z];
  const before=render(pose,true);
  assert.deepEqual(render(pose,true,{'200,150':'retry'},true),before);
  const after=render(pose,true,{'200,150':'done'});
  assert.ok(after.length>before.length);
  for(const p of after.slice(before.length))
    for(const [x,y] of p)assert.ok(Math.hypot(x-320,y-180)<45);
});


test('inclined ribs wrap the 6 mm bar at fixed physical pitch in the scene and both lenses',()=>{
  for (const [camera,infrared] of [[false,false],[true,false],[true,true]]){
    const cut=dx=>render((x,y,z)=>[x+dx,y,100],camera,{},false,{diameter:6,infrared})
      .filter(p=>p.length===10&&Math.abs(p[0][1]-150)<4&&Math.abs(p[0][1]-p[4][1])>5)
      .filter(p=>p[0][0]>80&&p[0][0]<300);
    const bars=cut(0);
    assert.ok(bars.length>=90);
    const [first,next]=bars;
    assert.ok(Math.abs(first[0][0]-first[4][0])>3);
    assert.ok(Math.abs(next[0][0]-first[0][0]-4.5)<1e-6);
    const moved=cut(1.2);
    assert.ok(moved.some(p=>Math.abs(p[0][0]-bars[5][0][0]-1.2)<1e-6));
  }
});
