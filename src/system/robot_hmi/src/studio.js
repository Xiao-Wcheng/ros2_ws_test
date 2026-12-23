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
  // RML63-III-B nominal vertical wrist branch. Solve J1..3, constrain J4..6.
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
  const directions={forward:[0,1,'单步前进'],back:[0,-1,'单步后退'],left:[-1,0,'左移一步'],right:[1,0,'右移一步']};
  const {pitch,z:plane,guideX,diameter}=K.slab;
  const scene={...K.slab,x0:guideX-16*pitch,y0:-16*pitch};
  const clearance=-280.95-(plane+diameter); // lowest edge of the extended foot plates (mm)
  const lift=24,stroke=clearance+lift;
  const rules={distance:[1,1000,100],bars:[1,10,3],longSpeed:[1,300,50],latSpeed:[1,300,50],armRate:[1,100,50],lift:[50,200,100]};
  const okParam=(k,v)=>Object.hasOwn(rules,k)&&Number.isInteger(v)&&v>=rules[k][0]&&v<=rules[k][1];
  const initial=()=>({x:0,y:0,q:K.home.slice(),count:[0,0],sel:0,results:{},locked:false,paused:false,phase:'idle',seq:0,pulse:0,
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
  function wrist(f=frames(s.q)){
    // Housing X is forward. Optical right/down/forward are -Y, -Z, +X.
    const m=mul(f[6],K.camera),origin=[m[3]+s.x,m[7]+s.y,m[11]];
    const view=[-m[1],-m[5],-m[9],0,-m[2],-m[6],-m[10],0,m[0],m[4],m[8],0,0,0,0,1];
    for(const i of [0,4,8])view[i+3]=-dot(view.slice(i,i+3),[m[3],m[7],m[11]]);
    // Fixed 60° vertical FOV for the simulated lens. This is deliberately
    // independent of both the preview orbit and the real camera calibration.
    const width=640,height=360,focal=height/2/Math.tan(Math.PI/6);
    function project(x,y,z){
      x-=origin[0];y-=origin[1];z-=origin[2];
      const depth=x*view[8]+y*view[9]+z*view[10],k=focal/(depth||1e-9);
      return [width/2+k*(x*view[0]+y*view[1]+z*view[2]),
              height/2+k*(x*view[4]+y*view[5]+z*view[6]),depth];
    }
    function sight(p,depthAt){
      const [x,y,d]=project(p.wx,p.wy,p.z);
      if(!(d>5&&x>=0&&x<width&&y>=0&&y<height))return {kind:'outside'};
      return {x,y,kind:depthAt(x,y)<d?'occluded':'clear'};
    }
    return {width,height,focal,view,origin,project,sight};
  }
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
  function points(){
    const x0=guideX+Math.ceil((s.x+475-guideX)/pitch-1e-9)*pitch;
    const y0=pitch*Math.round(s.y/pitch);
    return Array.from({length:6},(_,i)=>{
      const x=x0+(i%2)*pitch,y=y0+(1-Math.floor(i/2))*pitch,key=x+','+y;
      return {key,x:x-s.x,y:y-s.y,z:plane,wx:x,wy:y,name:'P0'+(i+1),result:s.results[key]||'open'};
    });
  }
  const target=()=>points()[s.sel];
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
    // Keep support rails and all six reachable work points on the finite slab.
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
      s.pulse=1;s.phase='pulsing';event.signal_start=observe();note(p.at.name+' · M62.0 置 1，等待模拟清零');
      job={type:'pulse',name:'等待模拟清零',T:3,t:0};return;
    }
    const speed=armSpeed();
    let duration=Math.max(p.min||0.24,gap(s.q,p.q)/speed);
    let knots=null;
    if(p.vertical){
      const [x,y,z]=jaw(s.q),dz=jaw(p.q)[2]-z,n=Math.max(1,Math.ceil(Math.abs(dz)/2));
      knots=[{q:s.q.slice(),t:0}];
      for(let i=1;i<=n;i++){
        const q=i===n?p.q:ik(x,y,z+dz*i/n);
        if(!q){
          next=[];
          if(s.phase==='review'){note('抬枪路径无解，保留待核验记录');return}
          s.phase='manual';end('垂直路径无解，模拟终止');return;
        }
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
    if(!ready()||!Number.isInteger(i)||i<0||i>=6)return false;
    s.sel=i;note('选中 '+target().name+' · 工区坐标 '+target().key+' mm');return true;
  }
  function point(mode) {
    if(s.locked||job)return false;
    const p=target(),args={id:p.name,world_mm:[p.wx,p.wy,p.z],lift_mm:s.cfg.lift};
    if(p.result==='done')return false;
    const up={q:ik(p.x,p.y,p.z+s.cfg.lift),name:'到达预备位',phase:'above'};
    const down={q:ik(p.x,p.y,p.z),name:'下降对位',phase:'aligned',vertical:true};
    const fire={type:'pulse',at:p};
    if(!up.q||!down.q){note('当前示例目标无可用关节解');return false}
    if(mode==='once'&&ready())return run('单点绑扎 '+p.name,args,[up,down,fire],'binding.once');
    if(mode==='approach'&&ready())return run(p.name+' 预备',args,[up],'arm.approach');
    if(mode==='lower'&&s.phase==='above')return run(p.name+' 对位',args,[down],'arm.align');
    if(mode==='fire'&&s.phase==='aligned'&&!s.pulse)return run(p.name+' 单次触发',args,[fire],'binding.trigger');
    return false;
  }
  function atObservation(){
    const p=target();
    return gap(jaw(s.q),[p.x,p.y,p.z+s.cfg.lift])<.01;
  }
  function observeTarget(){
    if(job||s.phase!=='review'||s.locked||s.pulse||atObservation())return false;
    const p=target(),q=ik(p.x,p.y,p.z+s.cfg.lift);
    if(!q){note('抬枪位置无解，保留待核验记录');return false}
    // Keep the original trigger event open until the operator checks it.
    go({q,name:'抬枪观察',phase:'review',vertical:true});
    return !!job;
  }
  function retreat() {
    const p=target(),path=[];
    if(['aligned','verified'].includes(s.phase)&&!atObservation())
      path.push({q:ik(p.x,p.y,p.z+s.cfg.lift),name:'抬枪',phase:'above',vertical:true});
    path.push({q:K.home.slice(),name:'返回 HOME',phase:'idle'});
    return run('返回 HOME',{lift_mm:s.cfg.lift},path,'arm.home');
  }
  function check(success) {
    if(job||s.locked||s.pulse||s.phase!=='review'||typeof success!=='boolean')return false;
    const p=target();
    s.results[p.key]=success?'done':'retry';s.phase='verified';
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
    if(job.type==='arm')s.phase='manual';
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
        s.sel=0;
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
    return JSON.parse(JSON.stringify({...state,instruction,history:history.slice(0,4),log:log.slice(0,5),results:Object.fromEntries(Object.entries(s.results).slice(-90)),pending:event,interrupted:job?.type||null}));
  }
  function restore(v){
    if(s.phase==='review'||!v||typeof v.locked!=='boolean'||!Array.isArray(v.count)||![v.seq,...v.count].every(x=>Number.isSafeInteger(x)&&x>=0))return false;
    if(v.held!=null){
      const {slide,extension}=v.held;
      if(!Number.isFinite(slide)||Math.abs(slide)>pitch/2+1e-6||
         !Number.isFinite(extension)||extension<0||extension>stroke+1e-6)return false;
    }
    if(job||!v||!valid(v.q)||![v.x,v.y].every(Number.isFinite)||!v.cfg||!Object.keys(rules).every(k=>okParam(k,v.cfg[k]))||!Number.isInteger(v.sel)||v.sel<0||v.sel>5||!Array.isArray(v.log)||!Array.isArray(v.history)||!Array.isArray(v.count)||v.count.length!==2||!v.results||!['idle','above','aligned','pulsing','review','manual','verified'].includes(v.phase))return false;
    Object.assign(s,initial(),JSON.parse(JSON.stringify(v)),{paused:false,pulse:0});
    event=null;next=[];
    if(v.phase==='review'||v.interrupted==='pulse'||v.phase==='pulsing'){
      event=v.pending;s.phase='review';note('恢复记录，触发结果需人工核验');
    }else if(v.interrupted){s.phase=home()||v.interrupted==='jog'?'idle':'manual';note('模拟已中断，未自动恢复运动')}
    instruction=typeof s.instruction==='string'?s.instruction.slice(0,100):'';
    delete s.pending;delete s.interrupted;delete s.instruction;
    return true;
  }
  return {s,K,mul,chain,frames,wrist,scene,seat,get needsSeat(){return needsSeat()},get chassis(){return support(job)},
    get destination(){return job?.dx?guideX+job.from[0]+job.dx:null},
    observeTarget,atObservation,
    jaw,ik,valid,home,ready,free,step,config,label,select,point,check,jog,beginJog,endJog,advance,backHome,pause,stop,lock,reset,recall,storePose,points,target,rules,pitch,plane,note,dump,snapshot,restore,get job(){return job},get pending(){return event},get instruction(){return instruction}};
}
