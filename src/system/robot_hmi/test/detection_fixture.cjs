// Test-only input data and paths. The Studio engine never creates its own detections.
const assert=require('node:assert/strict');

function fixtureIK(e,x,y,z){
  const {K,jaw,valid}=e;
  const minus=(a,b)=>a.map((x,i)=>x-b[i]);
  const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
  const cross=(a,b)=>a.map((_,i)=>a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3]);
  // Synthetic vertical poses for deterministic unit tests only.
  function ik(x,y,z) {
    const a=[Math.atan2(y-11,x-223),-0.15,-2.25];
    const wrist=v=>[...v,0,-Math.PI-v[1]-v[2],v[0]-Math.atan2(K.ori[3],K.ori[0])];
    for(let n=0;n<30;n++) {
      const q=wrist(a),p=jaw(q),e=minus([x,y,z],p);
      if(Math.hypot(...e)<0.001) return valid(q)?q:null;
      const j=a.map((_,i)=>{
        const b=a.slice();b[i]+=1e-5;
        return minus(jaw(wrist(b)),p).map(v=>v*1e5);
      });
      const det=dot(j[0],cross(j[1],j[2]));
      if(Math.abs(det)<1e-5) return null;
      const d=a.map((_,i)=>dot(e,cross(j[(i+1)%3],j[(i+2)%3]))/det);
      const k=Math.max(1,Math.hypot(...d)/0.4);
      a.forEach((_,i)=>a[i]+=d[i]/k);
    }
    return null;
  }
  return ik(x,y,z);
}

function detections(e,count=6){
  const [c,s]=e.K.ori;
  return Array.from({length:count},(_,i)=>{
    const x=e.scene.guideX+2*e.pitch+i%2*e.pitch;
    const y=(Math.round(e.s.y/e.pitch)+1-Math.floor(i/2))*e.pitch-e.s.y;
    const z=e.scene.z,[u,v,d]=e.wrist(undefined,e.lenses.rgb).project(x+e.s.x,y+e.s.y,z);
    return {point_id:i+1,center:[u,v],base_tcp_mm:e.toBase(x,y,z),state:'unbound',
      decision:'AVAILABLE',score:.96,valid_depth_samples:12,camera_xyz_mm:[0,0,d],
      R_B_G:[[-c,-s,0],[-s,c,0],[0,0,-1]],rpy_rad:[Math.PI,0,Math.atan2(-s,-c)]};
  });
}

function plan(e,d){
  const p=e.measured(d),lift=e.s.cfg.lift,n=Math.ceil(lift/2);
  return {ok:true,solver:'test fixture',max_fk_mm:.001,
    path_rad:Array.from({length:n+1},(_,i)=>fixtureIK(e,p.x,p.y,p.z+lift*(1-i/n)))};
}

function capture(e,rows=detections(e)){
  const frame=e.simSnapshot();
  assert.ok(e.setDetections(frame,rows));
  return frame;
}

function begin(e,stepByStep=false,rows=detections(e),index=0){
  const frame=capture(e,rows);
  assert.ok(e.select(index));
  const d=e.target().detection;
  assert.equal(e.executePlan(frame,d,plan(e,d),stepByStep),null);
  return e.target();
}

module.exports={fixtureIK,detections,plan,capture,begin};
