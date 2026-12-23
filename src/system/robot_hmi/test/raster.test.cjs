const test=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
function projected(guide,depth,camera=true){
  const data=new Uint8ClampedArray(100*100*4);
  const ctx={createImageData:()=>({data}),putImageData(){},drawImage(){},save(){},restore(){}};
  const raster=runInNewContext(readFileSync(join(__dirname,'../src/renderer.js'),'utf8')+'\ncadRaster',
    {atob,document:{createElement:()=>({getContext:()=>ctx})}});
  const triangle=Buffer.from(new Int16Array([-100,-100,0,100,-100,0,0,100,0]).buffer).toString('base64');
  const draw=raster([[0,'#ec880a',triangle,'AAABAAIA',guide]]);
  const m=[1,0,0,0,0,1,0,0,0,0,1,depth,0,0,0,1];
  draw(ctx,100,100,[m],false,false,{focal:camera?100:0});
  return data.filter((v,i)=>i%4===3&&v>0).length;
}
test('wrist sees solid geometry in front of the lens, scaled by depth',()=>{
  const close=projected(null,50);
  assert.ok(close>740&&close<860);
  assert.ok(Math.abs(projected(null,100)*4-close)<8);
  assert.equal(projected(null,-50),0);
});
test('wheel highlight paint never leaks into simulated RGB',()=>{
  assert.equal(projected('guide',100),0);
});
