// Offline only. Length in mm, angle in radians, time in seconds.
function studioEngine(K) {
  const I=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
  const mul=(a,b)=>a.map((_,i)=>{
    const r=i&12,c=i%4;
    return a[r]*b[c]+a[r+1]*b[c+4]+a[r+2]*b[c+8]+a[r+3]*b[c+12];
  });
  function spin(a) {
    const c=Math.cos(a),s=Math.sin(a);
    return [c,-s,0,0,s,c,0,0,0,0,1,0,0,0,0,1];
  }
  function translate(x,y,z){
    const m=I.slice();m[3]=x;m[7]=y;m[11]=z;return m;
  }
  function chain(q) {
    const f=[I];
    q.forEach((a,i)=>f.push(mul(mul(f[i],K.frames[i]),spin(a))));
    return f;
  }
  const jaw=q=>{const m=mul(chain(q)[6],K.jaw);return [m[3],m[7],m[11]]};
  const valid=q=>Array.isArray(q)&&q.length===6&&q.every((x,i)=>Number.isFinite(x)&&x>=K.limits[i][0]&&x<=K.limits[i][1]);
  const minus=(a,b)=>a.map((x,i)=>x-b[i]);
  const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
  const cross=(a,b)=>a.map((_,i)=>a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3]);
  const gap=(a,b)=>Math.max(...minus(a,b).map(Math.abs));
  const directions={forward:[0,1,'单步前进'],back:[0,-1,'单步后退'],left:[-1,0,'左移一步'],right:[1,0,'右移一步']};
  const {pitch,z:plane,guideX,diameter}=K.slab;
  const scene={...K.slab,x0:guideX-16*pitch,y0:-16*pitch};
  const clearance=-280.95-(plane+diameter); // lowest edge of the extended foot plates (mm)
  const lift=24,stroke=clearance+lift;
  const rules={distance:[1,1000,100],bars:[1,10,3],longSpeed:[1,300,50],latSpeed:[1,300,50],armRate:[1,100,50],lift:[50,200,100]};
  const okParam=(k,v)=>Object.hasOwn(rules,k)&&Number.isInteger(v)&&v>=rules[k][0]&&v<=rules[k][1];
  const initial=()=>({x:0,y:0,q:K.home.slice(),count:[0,0],sel:-1,planned:null,results:{},locked:false,paused:false,phase:'idle',seq:0,pulse:0,
    cfg:Object.fromEntries(Object.entries(rules).map(([k,r])=>[k,r[2]])),history:[],log:[],saved:null,held:null});
  const s=initial();
  let instruction='';
  let job=null,next=[],event=null;
  // Offline illustration, one cycle per bar. The configured lateral speed
  // is the average over the cycle, not an actuator speed or PLC timing.
  const between=()=>Math.abs(s.x-Math.round(s.x/pitch)*pitch)>1e-6;
  const needsSeat=()=>!job&&(!!s.held||between());
  const neutral={slide:0,extension:0,rise:0,stage:''};
  function support(a){
    if(!a&&s.held){
      const {slide,extension}=s.held;
      return {slide,extension,rise:Math.max(0,extension-clearance),stage:'机构已暂停'};
    }
    if(!a&&between()){
      // Both directions put the feet halfway between the same pair of bars.
      return {slide:(Math.floor(s.x/pitch)+.5)*pitch-s.x,extension:stroke,rise:lift,stage:'保持支撑'};
    }
    if(!a?.dx||a.t>=a.T)return neutral;
    const cycles=a.t*a.speed/pitch,done=Math.floor(cycles);
    const k=(cycles-done)*6,dir=Math.sign(a.dx);
    const travel=Math.min(1,Math.max(0,(k-2)/2));
    const slide=dir*pitch/2*(k<1?k:k<5?1-2*travel:k-6);
    const extension=stroke*Math.max(0,Math.min(1,k-1,5-k));
    return {slide,extension,rise:Math.max(0,extension-clearance),cycle:done+1,
      x:a.from[0]+dir*pitch*(done+travel),
      stage:['滑架预移','伸杆支撑','支撑横移','支撑横移','落轮收杆','滑架回中'][Math.floor(k)]};
  }
  function frames(q,simulation=true){
    const f=chain(q),{slide,extension,rise}=simulation?support(job):neutral;
    K.radii.forEach((r,i)=>f.push(mul(K.chassis[i],spin(simulation&&s.y?-s.y/r:0))));
    const carriage=mul(K.chassis[4],translate(0,0,slide));
    f.push(carriage,mul(mul(carriage,K.chassis[5]),translate(0,0,extension)));
    return rise?f.map(m=>mul(translate(0,0,rise),m)):f;
  }
  function wrist(f=frames(s.q),lens=null){
    // Housing X is forward. Optical right/down/forward are -Y, -Z, +X.
    const m=mul(f[6],K.camera),origin=[m[3]+s.x,m[7]+s.y,m[11]];
    const view=[-m[1],-m[5],-m[9],0,-m[2],-m[6],-m[10],0,m[0],m[4],m[8],0,0,0,0,1];
    for(const i of [0,4,8])view[i+3]=-dot(view.slice(i,i+3),[m[3],m[7],m[11]]);
    const shift=lens?.shift||0;
    view[3]-=shift;
    // Fixed 60° vertical FOV for the simulated lens. This is deliberately
    // independent of both the preview orbit and the real camera calibration.
    const width=lens?.width||640,height=lens?.height||360,focal=lens?.focal||height/2/Math.tan(Math.PI/6);
    function project(x,y,z){
      x-=origin[0];y-=origin[1];z-=origin[2];
      const depth=x*view[8]+y*view[9]+z*view[10],k=focal/(depth||1e-9);
      return [width/2+k*(x*view[0]+y*view[1]+z*view[2]-shift),
              height/2+k*(x*view[4]+y*view[5]+z*view[6]),depth];
    }
    function sight(p,depthAt){
      const [x,y,d]=project(p.wx,p.wy,p.z);
      if(!(d>5&&x>=0&&x<width&&y>=0&&y<height))return {kind:'outside'};
      return {x,y,kind:depthAt(x,y)<d?'occluded':'clear'};
    }
    return {width,height,focal,view,origin,project,sight};
  }
  // Rigid transforms are row-major and in millimetres. The simulated optical
  // frame is OpenCV right/down/forward, not the CAD camera housing.
  function inverse(m){
    const out=I.slice();
    for(let i=0;i<3;i++){
      for(let j=0;j<3;j++)out[i*4+j]=m[j*4+i];
      out[i*4+3]=-(out[i*4]*m[3]+out[i*4+1]*m[7]+out[i*4+2]*m[11]);
    }
    return out;
  }
  const position=m=>[m[3],m[7],m[11]];
  const baseFromChassis=inverse(K.mount);
  const toBase=(x,y,z)=>position(mul(baseFromChassis,translate(x,y,z)));
  const cameraOptical=mul(K.camera,[0,0,1,0,-1,0,0,0,0,-1,0,0,0,0,0,1]);
  // Nominal Arm_Tip coincides with tool0 in this simulation only. Abc and
  // the actual CAD jaw origin have different offsets and different jobs.
  const flangeAbc=translate(9.032,-10.492,275.181);
  let reference=null,handEye=cameraOptical,calibration='URDF 仿真外参',epoch=0;
  // Detections live only in this browser session. Tokens distinguish two
  // exposures even if the robot never moved between requests.
  const exposures=new WeakMap();
  let serial=0,discarded=0,active=0,available=[];
  function clearDetections(){
    available=[];active=0;discarded=serial;s.sel=-1;
  }
  function calibrate(text,name,unit){
    if(!free())return '请先结束当前动作并解除锁定';
    let taught=null,matrix=cameraOptical,label='URDF 仿真外参';
    if(text){
      if(!['T_F_C','T_G_C'].includes(name)||!['m','mm'].includes(unit))return '请选择方向和单位';
      let obj;
      try{obj=JSON.parse(text)}catch{return '请使用 JSON 格式的 4 × 4 数组'}
      if(obj?.T_B_C!==undefined)return 'T_B_C 只对应拍摄当时，请提供固定的 T_F_C 或 T_G_C';
      if(!Array.isArray(obj)){
        if(!obj?.[name])return '文件没有所选的 '+name+'，请核对矩阵方向';
        if(obj.unit&&obj.unit!==unit)return '平移单位与文件不一致';
        if(obj.R_taught){
          const rows=obj.R_taught;
          if(!Array.isArray(rows)||rows.length!==3||!rows.every(r=>Array.isArray(r)&&r.length===3&&r.every(Number.isFinite))||
             rows.some(r=>Math.abs(dot(r,r)-1)>1e-9)||Math.abs(dot(rows[0],rows[1]))>1e-9||
             gap(cross(rows[0],rows[1]),rows[2])>1e-9)return 'R_taught 须为机械臂 Base 下的三阶旋转矩阵';
          taught=rows;
        }
        obj=obj[name];
      }
      if(obj.length!==4||!obj.every(row=>Array.isArray(row)&&row.length===4&&row.every(Number.isFinite)))
        return '矩阵应有四行四列，且全部为有限数值';
      const [a,b,c]=obj.map(row=>row.slice(0,3));
      if(gap(obj[3],[0,0,0,1])>1e-7||[a,b,c].some(v=>Math.abs(dot(v,v)-1)>.0001)||
         Math.abs(dot(a,b))>.0001||gap(cross(a,b),c)>.0001)
        return '旋转须为右手正交矩阵，末行须为 [0,0,0,1]';
      // Orthonormalize rounded calibration exports after validating handedness.
      const normalize=v=>v.map(x=>x/Math.hypot(...v));
      const X=normalize(a),Z=normalize(cross(a,b)),Y=cross(Z,X);
      matrix=[...X,obj[0][3],...Y,obj[1][3],...Z,obj[2][3],0,0,0,1];
      for(const i of [3,7,11])matrix[i]*=unit==='m'?1000:1;
      if(Math.hypot(...position(matrix))>1000)return '相机偏移超过 1 m，请检查平移单位';
      if(name==='T_G_C')matrix=mul(flangeAbc,matrix);
      label=name+' · '+unit;
    }
    reference=taught;handEye=matrix;calibration=label+(taught?' · 自定义示教':'');epoch++;clearDetections();
    return null;
  }
  function simSnapshot(){
    if(!free())return null;
    const {width,height,focal}=wrist();
    const baseCamera=mul(mul(baseFromChassis,chain(s.q)[6]),handEye);
    const frame={width,height,focal,baseCamera,q:s.q.slice(),x:s.x,y:s.y,seq:s.seq,epoch,calibration,lift:s.cfg.lift};
    exposures.set(frame,++serial);
    return frame;
  }
  function current(frame){
    return free()&&exposures.has(frame)&&frame.epoch===epoch&&frame.seq===s.seq&&frame.x===s.x&&frame.y===s.y&&
      gap(frame.q,s.q)<1e-9;
  }
  // Rectified binocular capture. The stereo RGB preview and capture share
  // the same virtual lens. Optical offsets are measured along the *camera* X axis.
  const baseline=50, leftShift=15;
  const lenses={
    rgb:{width:1280,height:720,focal:900,shift:0},
    left:{width:640,height:480,focal:381,shift:leftShift},
    right:{width:640,height:480,focal:381,shift:leftShift+baseline}
  };
  const three=m=>[0,4,8].map(i=>m.slice(i,i+3));
  function stereoGeometry(frame){
    if(!current(frame))throw Error('仿真姿态已变化，请重新采集');
    const identity=three(I),coeffs=[0,0,0,0,0];
    function camera({width,height,focal:f}){
      return {width,height,fps:30,K:[[f,0,width/2],[0,f,height/2],[0,0,1]],
        coeffs,distortion_model:'brown_conrady'};
    }
    const {width,height,focal}=lenses.left;
    const ir={width,height,fx:focal,fy:focal,cx:width/2,cy:height/2,coeffs,distortion_model:'brown_conrady'};
    const depth=camera(lenses.left),color=camera(lenses.rgb),serial='STUDIO-SIM';
    const T_B_C=[0,4,8,12].map(i=>frame.baseCamera.slice(i,i+4).map((x,j)=>j===3&&i!==12?x/1000:x));
    const rotation=q=>three(mul(baseFromChassis,chain(q)[6]));
    // Only optical calibration and robot kinematics go to RebarPose. No
    // scene dimensions, rebar positions, synthetic depth or expected targets.
    return {frame:'Base',tool:'G',offline_only:true,physical_accuracy_verified:false,
      T_B_C,R_taught:reference||rotation(K.home),capture_state:{R_B_G:rotation(frame.q)},
      engineering_axes:{a_G:{value:[0,0,1]},n_B:{value:[0,0,1]}},
      camera:{serial,intrinsics_source:'custom_opencv',depth,depth_scale_m:.001,
        depth_to_color_rotation_column_major:identity.flat(),depth_to_color_translation_m:[leftShift/1000,0,0],
        factory_rgb:{...color,distortion_model:'inverse_brown_conrady'},
        rgb:{...color,serial,distortion_model:'opencv_brown'}},
      stereo:{left:ir,right:ir,baseline_m:baseline/1000,
        left_to_right:{rotation:identity,translation_m:[-baseline/1000,0,0]}},
      source_metadata:{source_kind:'foundation_stereo',coordinate_frame:'left_ir_optical',units:'m',
        left_ir_intrinsics:depth,depth_to_ir_left:{rotation_column_major:identity.flat(),translation_m:[0,0,0]}},
      depth_settings:{min_depth_m:.15,max_depth_m:1.5,radius_px:3,min_valid_samples:6,
        max_anchor_distance_px:2,max_anchor_deviation_m:.003,max_patch_range_m:.012,max_temporal_spread_m:.004}};
  }
  function measured(d,index=0){
    const vector=v=>Array.isArray(v)&&v.length===3&&v.every(Number.isFinite);
    if(d?.state!=='unbound'||d.decision!=='AVAILABLE'||!vector(d.base_tcp_mm)||!vector(d.camera_xyz_mm)||
        !(d.camera_xyz_mm[2]>0)||!Number.isInteger(d.valid_depth_samples)||d.valid_depth_samples<=0||!vector(d.rpy_rad)||
        !Array.isArray(d.R_B_G)||d.R_B_G.length!==3||!d.R_B_G.every(vector))
      return {error:'没有通过 RebarPose 深度与姿态检查的未绑扎点'};
    const [a,b,c]=d.R_B_G;
    if([a,b,c].some(row=>Math.abs(Math.hypot(...row)-1)>1e-6)||Math.abs(dot(a,b))>1e-6||
       Math.hypot(...minus(cross(a,b),c))>1e-6)return {error:'识别结果的姿态矩阵无效'};
    const base=d.base_tcp_mm.slice();
    const [x,y,z]=position(mul(K.mount,translate(...base))),wx=x+s.x,wy=y+s.y;
    const id=Number.isInteger(d.point_id)?d.point_id:index+1;
    const name='视觉 P'+String(id).padStart(2,'0');
    // The nearest physical crossing is only a result key. Never replace the
    // measured XYZ with that site's position, even for an obviously bad depth.
    const key=(guideX+Math.round((wx-guideX)/pitch)*pitch)+','+Math.round(wy/pitch)*pitch;
    return {name,key,x,y,z,wx,wy,base,depth:d.camera_xyz_mm[2],result:s.results[key]||'open',detection:d};
  }
  function setDetections(frame,detections){
    const id=exposures.get(frame);
    if(!current(frame)||id<=discarded||id<active||!Array.isArray(detections))return false;
    available=detections.map(measured).filter(p=>!p.error&&p.result!=='done');
    active=id;s.sel=-1;
    return true;
  }
  const points=()=>available;
  const target=()=>s.planned?.point??available[s.sel]??null;
  function checkWorkspace(p){
    const [gx,gy]=p.key.split(',').map(Number);
    if(gx<scene.x0||gx>scene.x0+scene.length||gy<scene.y0||gy>scene.y0+scene.length)return '超出执行范围';
    if(s.results[p.key]==='done')return '该交点已确认绑扎，未重复触发';
    if(Math.abs(p.x)<450&&Math.abs(p.y)<340)return '目标位于底盘下方，超出执行范围';
    return null;
  }
  function verifyPath(p,path,lift,rotation){
    const desired=three(K.mount).map(row=>row.map((_,j)=>dot(row,rotation.map(r=>r[j])))).flat();
    const n=Math.ceil(lift/2);
    if(!Array.isArray(path)||path.length!==n+1)return 'SDK 轨迹不完整';
    for(let i=0;i<=n;i++){
      const q=path[i],z=p.z+lift*(1-i/n);
      if(!valid(q)||gap(jaw(q),[p.x,p.y,z])>.01||i&&gap(q,path[i-1])>Math.PI/15)
        return 'SDK 轨迹未通过模型复核';
      const flange=chain(q)[6];
      if(desired.some((v,j)=>Math.abs(v-flange[j+Math.floor(j/3)])>.0001))
        return 'SDK 末端方向未通过模型复核';
    }
    return null;
  }
  function executePlan(frame,d,reply,stepByStep=false){
    if(!current(frame)||!active||exposures.get(frame)<active)return '场景、姿态或标定已改变，请重新识别';
    if(frame.lift!==s.cfg.lift)return '抬枪高度已改变，请重新计算逆解';
    const p=target();
    if(!p||p.detection!==d)return '请先选中本帧识别的未绑扎点';
    const sample=measured(d);
    if(sample.error||gap(sample.base,p.base)>1e-9)return '识别结果已变化，请重新识别';
    if(!reply?.ok)return reply?.error||'SDK 逆解不可用';
    const error=verifyPath(p,reply.path_rad,frame.lift,d.R_B_G)||checkWorkspace(p);
    if(error)return error;
    const path=reply.path_rad.map(q=>q.slice());
    const args={id:p.name,world_mm:[p.wx,p.wy,p.z],base_mm:p.base.slice(),lift_mm:frame.lift,
      solver:reply.solver,max_fk_mm:reply.max_fk_mm,grid_key:p.key,pixel:Array.isArray(d.center)?d.center.slice():null,score:d.score,
      point_id:d.point_id,calibration:frame.calibration,depth_mm:p.depth,valid_depth_samples:d.valid_depth_samples,
      R_B_G:d.R_B_G.map(row=>row.slice()),rpy_rad:d.rpy_rad.slice()};
    s.planned={point:p,path,args};
    const up={q:path[0],name:'到达预备位',phase:'above'};
    const steps=stepByStep?[up]:[up,lower(path),{type:'pulse',at:p}];
    if(run(stepByStep?p.name+' 预备':'单点绑扎 '+p.name,args,steps,stepByStep?'arm.approach':'binding.once'))return null;
    s.planned=null;return '无法启动单点仿真';
  }
  const lower=path=>({q:path[path.length-1],name:'下降对位',phase:'aligned',vertical:true,path});
  const home=()=>gap(s.q,K.home)<1e-8;
  const free=()=>!job&&!s.locked&&s.phase==='idle'&&!needsSeat();
  const ready=()=>free()&&home();
  const armSpeed=()=>Math.PI/3*s.cfg.armRate/100;
  const stamp=()=>new Date().toISOString();
  const observe=()=>({time:stamp(),base_mm:[s.x,s.y],joint_rad:s.q.slice(),jaw_base_mm:jaw(s.q),M62_0:s.pulse,phase:s.phase});
  function note(text) {
    s.log.unshift([new Date().toTimeString().slice(0,8),text]);
    s.log.length=Math.min(s.log.length,12);
  }
  function start(name,args,kind) {
    clearDetections();
    event={id:++s.seq,source:'simulation',kind,action:name,instruction:instruction||null,args,before:observe()};
    note(name);
  }
  function end(status) {
    if(event) {
      s.history.unshift({...event,after:observe(),outcome:status});
      event=null;
      if(s.history.length>250)s.history.pop();
    }
    note(status);
  }
  function tying(){
    if(job?.type==='pulse')return {key:target().key,progress:job.t/job.T};
    if(s.phase==='review'&&event?.signal_reset)return {key:target().key,progress:1};
    return null;
  }
  function config(k,v) {
    if(!free()||!okParam(k,v))return false;
    s.cfg[k]=v;return true;
  }
  function label(text){
    if(!free()||typeof text!=='string'||text.length>100)return false;
    instruction=text.trim();return true;
  }
  function step(dir){
    if(!ready()||!Object.hasOwn(directions,dir))return false;
    const [dx,dy,label]=directions[dir],c=s.cfg;
    const dist=dx?c.bars*pitch:c.distance,speed=dx?c.latSpeed:c.longSpeed;
    const x=s.x+dx*dist,y=s.y+dy*dist;
    // Keep support rails and the nominal work envelope on the finite slab.
    if(x<scene.x0+400||x>scene.x0+scene.length-800||
       y<scene.y0+350||y>scene.y0+scene.length-350){
      note('这一步将超出钢筋板，请缩短步距或反向移动');return false;
    }
    start(label,{dir,distance_mm:dist,speed_mm_s:speed,...(dx?{bars:c.bars,pitch_mm:pitch}:{})},'base.step');
    job={type:'base',name:label,t:0,T:dist/speed,dx:dx*dist,dy:dy*dist,from:[s.x,s.y],speed};
    return true;
  }
  function stoppedSupport(){
    if(!job?.dx)return s.held;
    const {slide,extension}=support(job);
    return Math.abs(slide)+extension>1e-7?{slide,extension}:null;
  }
  function seat(){
    if(s.locked||s.phase!=='idle'||!needsSeat())return false;
    const x=Math.round(s.x/pitch)*pitch;
    const {slide,extension}=support(null);
    const dx=(between()?Math.sign(x-s.x):-Math.sign(slide))*pitch;
    const speed=s.cfg.latSpeed,T=pitch/speed,remaining=Math.abs(x-s.x);
    // If the wheel is already above a rail, unwind the extension first,
    // then center the unloaded slide. Do not start a fresh lateral step.
    const phase=between()?4-2*remaining/pitch:6-extension/stroke-2*Math.abs(slide)/pitch;
    const t=T*phase/6;
    start('就近落轮',{distance_mm:remaining,target_x_mm:x},'base.seat');
    s.held=null;
    job={type:'base',name:'就近落轮',t,T,dx,dy:0,speed,from:[x-dx,s.y],seating:true};
    return true;
  }
  function go(p) {
    if(p.type==='pulse') {
      if(s.pulse||s.phase!=='aligned'||gap(jaw(s.q),[p.at.x,p.at.y,p.at.z])>0.01) {
        next=[];s.phase='manual';end('对位未通过，未触发');return;
      }
      if(s.planned?.point.base){
        // Only now, when the simulated tool has reached its unmodified
        // 6D target, measure the miss against the physical scene.
        const target=p.at,[gx,gy]=target.key.split(',').map(Number);
        const [x,y,z]=jaw(s.q);
        target.offset=Math.hypot(x+s.x-gx,y+s.y-gy);
        target.dz=z-scene.z;
        event.contact={xy_mm:target.offset,z_mm:target.dz};
        if(target.offset>8||Math.abs(target.dz)>10){
          next=[];s.phase='manual';
          target.miss='钳口偏离交点，未出丝。请检查偏差后返回 HOME。';
          end(target.miss);return;
        }
      }
      s.pulse=1;s.phase='pulsing';event.signal_start=observe();note(p.at.name+' · M62.0 置 1，等待模拟清零');
      job={type:'pulse',name:'等待模拟清零',T:3,t:0};return;
    }
    const speed=armSpeed();
    let duration=Math.max(p.min||0.24,gap(s.q,p.q)/speed);
    let knots=null;
    if(p.vertical){
      const n=p.path.length-1;
      knots=[{q:s.q.slice(),t:0}];
      for(let i=1;i<=n;i++){
        const q=p.path[i];
        const last=knots[i-1];
        knots.push({q,t:last.t+Math.max(1e-6,gap(q,last.q)/speed)});
      }
      duration=Math.max(duration,knots[n].t);
    }
    job={type:'arm',name:p.name,t:0,T:duration,from:s.q.slice(),q:p.q,phase:p.phase,knots};
  }
  function run(name,args,paths,kind='arm.jog') {
    if(!paths.length||paths.some(p=>p.type!=='pulse'&&!valid(p.q)))return false;
    start(name,{...args,speed_percent:s.cfg.armRate},kind);
    next=paths.slice(1);go(paths[0]);return true;
  }
  function jog(i,deg){
    if(!free()||!Number.isInteger(i)||i<0||i>5||!Number.isFinite(deg)||![0.1,1,5].includes(Math.abs(deg)))return false;
    const q=s.q.slice();q[i]+=deg*Math.PI/180;
    if(!valid(q)){note('超出模型关节限位');return false}
    return run('J'+(i+1)+' 单步 '+(deg>0?'+':'')+deg+'°',{joint:i+1,delta_deg:deg},[{q,name:'关节单步',phase:'idle',min:0.04}]);
  }
  // One hold is one history record. Never enqueue a series of single steps.
  function beginJog(i,dir){
    if(!free()||!Number.isInteger(i)||i<0||i>5||![1,-1].includes(dir))return false;
    const from=s.q[i],limit=K.limits[i][dir>0?1:0],speed=dir*armSpeed();
    const T=(limit-from)/speed;
    if(!(T>0))return false;
    const name='J'+(i+1)+(dir>0?' 正向':' 反向')+'连续转动';
    start(name,{joint:i+1,direction:dir,speed_percent:s.cfg.armRate},'arm.jog_hold');
    job={type:'jog',name,i,from,speed,limit,t:0,T};
    return true;
  }
  function endJog(){
    if(job?.type!=='jog')return false;
    const {i,from,t,T}=job;
    event.args.duration_s=t;
    event.args.delta_deg=(s.q[i]-from)*180/Math.PI;
    job=null;
    end('J'+(i+1)+(t>=T?' 已到模型限位':' 已停止转动'));
    return true;
  }
  function select(i) {
    if(!free()||!Number.isInteger(i)||i< -1||i>=available.length)return false;
    if(i===-1&&s.sel===-1)return false;
    s.sel=i;
    if(i>=0)note('选中 '+target().name+' · Base '+target().base.map(v=>v.toFixed(1)).join(', ')+' mm');
    return true;
  }
  function point(mode) {
    if(s.locked||job||!s.planned)return false;
    const {point:p,path,args}=s.planned;
    if(p.result==='done')return false;
    if(mode==='lower'&&s.phase==='above'&&gap(s.q,path[0])<1e-9)
      return run(p.name+' 对位',args,[lower(path)],'arm.align');
    if(mode==='fire'&&s.phase==='aligned'&&!s.pulse&&gap(s.q,path[path.length-1])<1e-9)
      return run(p.name+' 单次触发',args,[{type:'pulse',at:p}],'binding.trigger');
    return false;
  }
  function atObservation(){
    const p=target();
    return !!p&&gap(jaw(s.q),[p.x,p.y,p.z+s.cfg.lift])<.01;
  }
  function remainingLift(){
    if(!s.planned)return null;
    const z=jaw(s.q)[2],path=s.planned.path.slice().reverse().filter(q=>jaw(q)[2]>z+1e-6);
    return [s.q.slice(),...path];
  }
  function observeTarget(){
    if(job||s.phase!=='review'||s.locked||s.pulse||atObservation())return false;
    const path=remainingLift();
    if(!path||path.length<2){note('抬枪位置无解，保留待核验记录');return false}
    // Keep the original trigger event open until the operator checks it.
    go({q:path[path.length-1],name:'抬枪观察',phase:'review',vertical:true,path});
    return !!job;
  }
  function retreat() {
    const p=target(),path=[];
    if(s.planned&&(['aligned','verified'].includes(s.phase)||p.miss||s.planned.interruptedLift)&&!atObservation()){
      const lift=remainingLift();
      if(lift.length>1)path.push({q:lift[lift.length-1],name:'抬枪',phase:'above',vertical:true,path:lift});
    }
    path.push({q:K.home.slice(),name:'返回 HOME',phase:'idle'});
    return run('返回 HOME',{lift_mm:s.cfg.lift},path,'arm.home');
  }
  function check(success) {
    if(job||s.locked||s.pulse||s.phase!=='review'||typeof success!=='boolean')return false;
    const p=target();
    p.result=s.results[p.key]=success?'done':'retry';s.phase='verified';
    if(event)event.verification={by:'operator',success,time:stamp()};
    end(p.name+(success?' 已人工确认':' 已标记返工'));
    return retreat();
  }
  function backHome(){
    if(job||s.locked||s.pulse||s.phase==='review'||(home()&&s.phase==='idle'))return false;
    return retreat();
  }
  function pause() {
    if(!job||job.type==='pulse'||job.type==='jog'||s.locked)return false;
    s.paused=!s.paused;note(s.paused?'模拟已暂停':'继续模拟');return true;
  }
  function stop(){
    if(!job||job.type==='pulse')return false;
    if(s.phase==='review'){
      job=null;next=[];s.paused=false;note('抬枪中断，保留待核验记录');return true;
    }
    if(job.type==='jog')return endJog();
    if(job.type==='arm'){
      if(s.planned)s.planned.interruptedLift=!!job.knots;
      s.phase='manual';
    }
    s.held=stoppedSupport();
    job=null;next=[];s.paused=false;
    end(needsSeat()?'保持当前机构姿态，请就近落轮':'模拟中止，保留当前位置');return true;
  }
  function lock(){
    if(job)return false;
    s.locked=!s.locked;note(s.locked?'控制已锁定':'控制已解锁');return true;
  }
  function reset(){
    if(job||s.locked||s.phase==='review'||s.pulse)return false;
    epoch++;clearDetections();
    const cfg=s.cfg;Object.assign(s,initial(),{cfg});event=null;next=[];instruction='';note('模拟场景已重置，保留速度和步距');return true;
  }
  function advance(dt){
    if(!Number.isFinite(dt)||dt<0||!job||s.paused)return;
    if(job.type==='jog'){
      const a=job;
      a.t=Math.min(a.t+dt,a.T);
      s.q[a.i]=a.t===a.T?a.limit:a.from+a.speed*a.t;
      if(a.t===a.T)endJog();
      return;
    }
    while(job&&dt>0) {
      const a=job,delta=Math.min(dt,a.T-a.t);a.t+=delta;dt-=delta;
      const u=Math.min(1,a.t/a.T);
      if(a.type==='base'){
        s.x=a.dx&&u<1?support(a).x:a.from[0]+a.dx;
        s.y=a.from[1]+a.dy*u;
      }
      if(a.type==='arm'){
        if(a.knots){
          const ks=a.knots,t=u*ks[ks.length-1].t;
          let j=1;
          while(j<ks.length-1&&ks[j].t<t)j++;
          const l=ks[j-1],r=ks[j],v=(t-l.t)/(r.t-l.t);
          s.q=l.q.map((x,i)=>x+(r.q[i]-x)*v);
        }else s.q=a.from.map((v,i)=>v+(a.q[i]-v)*u);
      }
      if(a.t+1e-9<a.T)break;
      job=null;
      if(a.type==='base'){
        s.x=a.from[0]+a.dx;s.y=a.from[1]+a.dy;
        if(a.seating)end('两轮已落在同一根纵筋上');
        else{
          s.count[a.dx?1:0]++;
          end(a.name+'完成 · '+Math.abs(a.dx+a.dy)+' mm，'+a.speed+' mm/s');
        }
      }else if(a.type==='pulse') {
        s.pulse=0;s.phase='review';
        if(event)event.signal_reset=observe();
        note('M62.0 已回落，抬枪后等待人工核验');
        observeTarget();
      }else{
        s.q=a.q.slice();s.phase=a.phase;
        if(s.phase==='idle')s.planned=null;
        if(s.phase==='review')note('抬枪完成，等待人工核验');
        else if(next.length)go(next.shift());
        else end(a.name+'完成');
      }
    }
  }
  function storePose(){
    if(!free())return false;
    s.saved=s.q.slice();note('已记录当前关节姿态');return true;
  }
  function recall(){
    if(!free()||!valid(s.saved))return false;
    return run('调用示教姿态',{q_rad:s.saved.slice()},[{q:s.saved.slice(),name:'调用示教姿态',phase:'idle'}],'arm.recall');
  }
  function dump(){
    return {schema:'g-robot.studio/1',source:'simulation',camera:null,base_axes:'X right, Y forward',pitch_mm:pitch,
      continuous_stream:false,records:s.history.slice().reverse(),pending:event,current:observe()};
  }
  function snapshot(){
    const {history,log,...state}=s;
    state.held=stoppedSupport();
    return JSON.parse(JSON.stringify({...state,sel:-1,instruction,history:history.slice(0,4),log:log.slice(0,5),results:Object.fromEntries(Object.entries(s.results).slice(-90)),pending:event,interrupted:job?.type||null}));
  }
  function restore(v){
    if(s.phase==='review'||!v||typeof v.locked!=='boolean'||!Array.isArray(v.count)||![v.seq,...v.count].every(x=>Number.isSafeInteger(x)&&x>=0))return false;
    if(v.held!=null){
      const {slide,extension}=v.held;
      if(!Number.isFinite(slide)||Math.abs(slide)>pitch/2+1e-6||
         !Number.isFinite(extension)||extension<0||extension>stroke+1e-6)return false;
    }
    if(job||!v||!valid(v.q)||![v.x,v.y].every(Number.isFinite)||!v.cfg||!Object.keys(rules).every(k=>okParam(k,v.cfg[k]))||v.sel!==-1||!Array.isArray(v.log)||!Array.isArray(v.history)||!Array.isArray(v.count)||v.count.length!==2||!v.results||!['idle','above','aligned','pulsing','review','manual','verified'].includes(v.phase))return false;
    const review=v.phase==='review'||v.interrupted==='pulse'||v.phase==='pulsing';
    if(review&&(!v.pending?.signal_start||!v.planned))return false;
    if(!v.planned&&['above','aligned','verified'].includes(v.phase))return false;
    if(v.planned){
      const {path,point,args}=v.planned;
      if(!Array.isArray(path)||path.length!==Math.ceil(v.cfg.lift/2)+1||!path.every(valid)||
        !point||![point.x,point.y,point.z,point.wx,point.wy].every(Number.isFinite)||typeof point.key!=='string'||
        !args||measured(point.detection).error||verifyPath(point,path,v.cfg.lift,point.detection.R_B_G))return false;
    }
    epoch++;clearDetections();
    Object.assign(s,initial(),JSON.parse(JSON.stringify(v)),{paused:false,pulse:0});
    event=null;next=[];
    if(review){
      event=v.pending;s.phase='review';note('恢复记录，触发结果需人工核验');
    }else if(v.interrupted||v.planned){
      // A saved descent is useful only to retract the jaw. Never resume a
      // previous capture's lowering or trigger after a reload.
      s.phase=home()||v.interrupted==='jog'?'idle':'manual';
      if(s.phase==='idle')s.planned=null;
      else if(s.planned&&['above','aligned','verified'].includes(v.phase))s.planned.interruptedLift=true;
      note('模拟已中断，未自动恢复运动');
    }
    instruction=typeof s.instruction==='string'?s.instruction.slice(0,100):'';
    delete s.pending;delete s.interrupted;delete s.instruction;
    return true;
  }
  return {s,K,mul,chain,frames,wrist,scene,seat,get needsSeat(){return needsSeat()},get chassis(){return support(job)},
    get destination(){return job?.dx?guideX+job.from[0]+job.dx:null},
    observeTarget,atObservation,calibrate,simSnapshot,lenses,stereoGeometry,measured,setDetections,clearDetections,executePlan,tying,toBase,get calibration(){return calibration},
    jaw,valid,home,ready,free,step,config,label,select,point,check,jog,beginJog,endJog,advance,backHome,pause,stop,lock,reset,recall,storePose,points,target,rules,pitch,plane,note,dump,snapshot,restore,get job(){return job},get pending(){return event},get instruction(){return instruction}};
}
