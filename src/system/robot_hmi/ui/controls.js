(()=>{
'use strict';
const root=document.getElementById('grs2601');
const get=k=>root.querySelector('#gr-'+k);
const put=(k,v)=>{const n=get(k);if(n.textContent!==String(v))n.textContent=v};
const use=(k,v)=>{get(k).disabled=!v};
const press=(k,v)=>get(k).setAttribute('aria-pressed',String(v));
const make=(p,tag,cls,text)=>{
  const n=document.createElement(tag);
  if(cls)n.className=cls;
  if(text!==undefined)n.textContent=text;
  p.appendChild(n);return n;
};
const E=studioEngine(studioK),s=E.s,canvas=get('view'),ctx=canvas.getContext('2d');
const cad=cadRaster(studioMeshes);
const monitor=studioMonitor(get,put,paint),live=monitor.state;
const solverAvailable=['http:','https:'].includes(window.location?.protocol);
const standalone=document.documentElement?.dataset?.offline==='true';
let fieldPoint=null;
const real=window.studioReal?.({get,put,vision:()=>inspect(true,true),
  onExecuting(executing){
    get('sim').disabled=executing;
    get('sim').title=executing?'请先核对真机指令结果':'';
    get('feedback-open').disabled=executing;
    if(executing){
      for(const k of ['device-panel','feedback-panel'])if(get(k).open)get(k).close();
    }
  }
});
function realUpdate(){
  if(!live.active||!live.telemetry?.arm||!live.telemetry?.camera)fieldPoint=null;
  real?.update(live.active,mode,live.telemetry,fieldPoint);
}
live.onFeedback=realUpdate;
const vision=window.studioVision?.(get('vision'),{
  capture:stereo=>stereo?simPreview():window.gRobotSimulation.capture(),
  simStereo,simExecute:simulatePoint,
  realSelect(point){
    if(!inspecting||!live.active)return;
    fieldPoint=point;
    get('mode1').click();
  },
  simResults(frame,detections){
    if(!inspecting||live.active||!E.setDetections(frame,detections))return;
    page=0;sceneKey='';
    emptyFrame=E.points().length?null:{seq:s.seq,total:detections.length};
  },
  simClear(){E.clearDetections();page=0;sceneKey='';emptyFrame=null},
  simSelect(detection){
    if(inspecting&&!live.active)selectTarget(E.points().findIndex(p=>p.detection===detection));
  },
  simCalibration:()=>E.calibration,simCalibrate:E.calibrate,
  openDevices:()=>get('devices').click(),
  notify:text=>put('vision-notice',text)
});
let inspecting=false;
function inspect(open,preferBuiltin=false){
  if(open){
    if(!vision||inspecting||get('vision-tab').disabled)return;
    fieldPoint=null;
    releaseJoint();historyOpen=false;resetAsk=false;
  }else if(!inspecting)return;
  if(!open)cancelPlan();
  inspecting=open;
  if(!open)vision.leave();
  update();
  if(open&&preferBuiltin)live.active?vision.enterReal():vision.enterSimulation();
  else if(open)vision.enter(live.active?'ros':'sim');
}
get('vision-tab').onclick=()=>{cancelPlan();inspect(true)};
window.addEventListener('pagehide',()=>inspect(false));
const virtual=get('virtual'),rgb=virtual.getContext('2d',{willReadFrequently:true});
let closeup=false,planning=null,page=0,emptyFrame=null;
let planError=null;
const pageSize=15;
let mechanism=false,simcam=false,frameKey='',frameTime=0;
function theme(dark){
  root.dataset.theme=dark?'dark':'light';
  press('theme',dark);
  get('theme').title=dark?'切换浅色主题':'切换深色主题';
}
let savedTheme;
try{savedTheme=window.localStorage?.getItem('grobot.theme')}catch{}
theme(savedTheme==='dark');
get('theme').onclick=()=>{
  releaseJoint();
  theme(root.dataset.theme!=='dark');
  try{window.localStorage?.setItem('grobot.theme',root.dataset.theme)}catch{}
  update();
};
const clamp=(x,a,b)=>Math.min(b,Math.max(a,x));
const num=x=>Number(x.toFixed(1)).toString();
const modes=['底盘单步','单点绑扎','关节示教'];
let mode=0,plan=false,az=.49,el=.48,zoom=1,marks=[],drag=null,angleStep=1,animation=0,lastTick=0,painted=0,resetAsk=false;
let panX=0,panY=0,sceneKey='',frameRequest=0,wheelTimer=0;
const minZoom=.55,maxZoom=4;
let token='',historyOpen=false;
const fields={},ranges={},buttons=[],axes=[],flow=[];
const names={distance:'前后步距',bars:'横移根数',longSpeed:'纵移速度',latSpeed:'横移速度',armRate:'机械臂速度',lift:'预备高度'};
const units={distance:'mm',bars:'根',longSpeed:'mm/s',latSpeed:'mm/s',armRate:'%',lift:'mm'};
const dirs=['forward','back','left','right'];
function save() {
  if(live.active||!window.openai?.setWidgetState)return;
  token=Date.now()+'-'+Math.random();
  const snap={modelContent:{mode:modes[mode],simulation:true,settings:{...s.cfg},point:mode===1?E.target()?.name??null:null,counts:s.count.slice()},
    privateContent:{gr:3,token,mode,plan,az,el,zoom,angleStep,snapshot:E.snapshot()}};
  try{window.openai.setWidgetState(snap)?.catch(()=>{})}catch{}
}
function restore(saved){
  if(live.active)return;
  const v=saved?.privateContent;
  if(!v||v.gr!==3||v.token===token||E.job||!E.restore(v.snapshot))return;
  token=v.token;
  mode=s.phase==='review'?1:([0,1,2].includes(v.mode)?v.mode:0);
  if([v.az,v.el,v.zoom].every(Number.isFinite)){
    az=v.az;el=clamp(v.el,.05,1.53);zoom=clamp(v.zoom,minZoom,maxZoom);
  }
  plan=v.plan===true;
  angleStep=[.1,1,5].includes(v.angleStep)?v.angleStep:1;
  get('increment').value=angleStep+'°';
  sync();update();
}
function sync(){
  for(const k in fields){
    if(fields[k].valueAsNumber!==s.cfg[k])fields[k].value=s.cfg[k];
    if(ranges[k])ranges[k].value=s.cfg[k];
  }
  get('rate').value=s.cfg.armRate;
  get('instruction').value=E.instruction;
}
function invalid(){
  return Object.keys(fields).find(k=>!fields[k].validity.valid||fields[k].valueAsNumber!==s.cfg[k]);
}
function setupField(k){
  const speed=['longSpeed','latSpeed'].includes(k);
  const group=make(get(speed||k==='distance'||k==='bars'?'fields':'pointcfg'),'div','field');
  const label=make(group,'label','',names[k]);
  const wrap=make(group,'div','number');
  const n=make(wrap,'input');
  const [lo,hi]=E.rules[k];
  Object.assign(n,{id:'gr-v'+k,type:'number',required:true,step:'1',min:lo,max:hi,value:s.cfg[k]});
  label.htmlFor=n.id;
  n.setAttribute('aria-label',names[k]+' '+units[k]+'，'+lo+' 至 '+hi);
  make(wrap,'small','',units[k]);
  fields[k]=n;
  n.oninput=()=>{
    if(n.validity.valid&&E.config(k,n.valueAsNumber)){
      if(ranges[k])ranges[k].value=s.cfg[k];
      if(k==='armRate')get('rate').value=s.cfg[k];
    }
    update(false);
  };
  n.onchange=()=>{if(!invalid())save()};
  if(speed){
    const r=make(group,'input');
    Object.assign(r,{type:'range',step:'1',min:lo,max:hi,value:s.cfg[k]});
    r.setAttribute('aria-label',names[k]+'滑块');
    ranges[k]=r;
    r.oninput=()=>{if(E.config(k,r.valueAsNumber))n.value=s.cfg[k];update(false)};
    r.onchange=save;
  }
}
function interact(fn){
  const old=E.job,was=s.paused;
  resetAsk=false;fn();
  if(E.job&&(!old||was!==s.paused)){lastTick=performance.now();painted=0}
  update();save();schedule();
}
function bind(k,fn){get(k).onclick=ev=>{
  if(live.active&&!['persp','plan','out','in','origin','mode0','mode1','mode2'].includes(k))return;
  if(!get(k).disabled&&ev.detail<2)interact(fn);
}}
// An uncommitted press is a tap only on normal release. Cancellation, loss
// of focus and release after continuous motion never submit a single step.
let jointPress=null;
const holdDelay=300;
function jogAllowed(b){
  return !live.active&&mode===2&&!document.hidden&&!b.disabled&&E.free()&&!invalid();
}
function clearJointPress(){
  const p=jointPress;
  if(!p)return;
  jointPress=null;
  clearTimeout(p.timer);
  if(!E.job)use('stop',false);
  delete p.button.dataset.holding;
  if(p.pointer!=null&&p.button.hasPointerCapture?.(p.pointer))p.button.releasePointerCapture(p.pointer);
  return p;
}
function releaseJoint(tap=false){
  const p=clearJointPress();
  if(!p)return;
  if(p.held)interact(E.endJog);
  else if(tap&&performance.now()-p.start<holdDelay&&jogAllowed(p.button)){
    interact(()=>E.jog(p.axis,p.dir*angleStep));
  }
}
function bindJoint(button,axis,dir){
  function down(pointer,key){
    if(jointPress||!jogAllowed(button))return;
    const p=jointPress={button,axis,dir,pointer,key,start:performance.now(),held:false};
    use('stop',true);
    if(pointer!=null){
      // Window pointerup/cancel also cover browsers without pointer capture.
      try{button.setPointerCapture(pointer)}catch{}
    }
    p.timer=setTimeout(()=>{
      if(jointPress!==p)return;
      if(!jogAllowed(button)){clearJointPress();return}
      interact(()=>{
        p.held=E.beginJog(axis,dir);
        if(p.held)button.dataset.holding='true';
        else clearJointPress();
      });
    },holdDelay);
  }
  button.setAttribute('aria-label','关节 '+(axis+1)+(dir>0?' 增加':' 减小')+'，短按一步，长按连续转动');
  button.onpointerdown=e=>{
    if(e.button!==0||e.isPrimary===false)return;
    e.preventDefault();down(e.pointerId,null);
  };
  button.onlostpointercapture=e=>{
    if(jointPress?.button===button&&jointPress.pointer===e.pointerId)releaseJoint();
  };
  button.oncontextmenu=e=>e.preventDefault();
  button.onkeydown=e=>{
    if(e.key!=='Enter'&&e.key!==' ')return;
    e.preventDefault();
    if(!e.repeat)down(null,e.key);
  };
  button.onkeyup=e=>{
    if(jointPress?.button===button&&jointPress.key===e.key){e.preventDefault();releaseJoint(true)}
  };
  button.onblur=()=>{if(jointPress?.button===button)releaseJoint()};
  // Keep assistive-technology activation, ignore synthetic mouse clicks after pointerup.
  button.onclick=e=>{
    if(e.detail===0&&!e.pointerType&&!jointPress&&jogAllowed(button))interact(()=>E.jog(axis,dir*angleStep));
  };
}
window.addEventListener('pointerup',e=>{if(jointPress?.pointer===e.pointerId)releaseJoint(true)},true);
window.addEventListener('pointercancel',e=>{if(jointPress?.pointer===e.pointerId)releaseJoint()},true);
window.addEventListener('blur',()=>releaseJoint());
window.addEventListener('pagehide',()=>releaseJoint());
window.addEventListener('keydown',e=>{if(e.key==='Escape')releaseJoint()});
document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseJoint()});
function source(active){
  releaseJoint();
  if(active&&standalone||!active&&get('sim').disabled)return;
  if(E.job||s.phase==='review'||s.locked||s.phase!=='idle')return;
  historyOpen=false;resetAsk=false;
  const switched=active!==live.active;
  if(switched){cancelPlan();E.clearDetections();emptyFrame=null;resetCamera()}
  monitor.connect(active);monitor.mode(mode);update();
  if(switched&&inspecting)vision.enter(active?'ros':'sim');
}
get('sim').onclick=()=>source(false);
get('ros').onclick=()=>source(true);
get('feedback-open').onclick=()=>get('feedback-panel').showModal();
get('feedback-close').onclick=()=>get('feedback-panel').close();
for(const view of ['camview','mapview']){
  get(view).onclick=()=>{if(live.active&&live.primary!==view){monitor.view(view);update()}};
}
get('manual').onclick=()=>{
  if(get('manual').disabled)return;
  releaseJoint();
  window.studioManual?.open();
};
get('photo').onclick=()=>{monitor.view('camview');update()};
get('scan').onclick=()=>{monitor.view('mapview');update()};
get('refresh').onclick=()=>source(true);
get('devices').onclick=()=>{
  if(get('devices').disabled)return;
  if(!live.active&&monitor.served)source(true);
  if(live.active||!monitor.served)monitor.devices();
};
get('full').hidden=!document.fullscreenEnabled;
get('full').onclick=async()=>{
  try{if(document.fullscreenElement)await document.exitFullscreen();else await root.requestFullscreen()}
  catch{put('latest','当前窗口未开放全屏权限')}
};
for(const k in names)setupField(k);
dirs.forEach(k=>bind(k,()=>E.step(k)));
bind('seat',E.seat);
put('pitch','模拟筋距 '+E.pitch+' mm');
for(let i=0;i<3;i++)bind('mode'+i,()=>{
  cancelPlan();releaseJoint();inspect(false);mode=i;
  if(closeup&&i!==1)resetCamera();
  if(mechanism&&i!==0)resetCamera();
  monitor.mode(i);sync();
});
for(let i=0;i<6;i++){
  const row=make(get('joints'),'div','axis');
  make(row,'b','','J'+(i+1));
  const minus=make(row,'button','','−'),out=make(row,'output'),plus=make(row,'button','','+');
  bindJoint(minus,i,-1);bindJoint(plus,i,1);
  axes.push([minus,out,plus]);
}
for(const name of ['预备','对位','触发','抬枪','核验'])flow.push(make(get('seq'),'span','',name));
get('rate').oninput=()=>{if(E.config('armRate',get('rate').valueAsNumber))fields.armRate.value=s.cfg.armRate;update(false)};
get('rate').onchange=save;
get('instruction').oninput=()=>E.label(get('instruction').value);
get('instruction').onchange=save;
get('increment').onchange=()=>{angleStep=parseFloat(get('increment').value);update(false);save()};
bind('home',E.backHome);bind('return',E.backHome);
bind('save',E.storePose);bind('recall',E.recall);
// Detections are in capture order. A filtered display index is never sent
// as a point ID or used to reconstruct a position on the slab.
function selectTarget(index){
  if(planning||!E.select(index))return;
  planError=null;
  if(index>=0)page=Math.floor(index/pageSize);
}
function openDetector(){
  if(live.active||planning||!E.free()||!solverAvailable)return;
  resetCamera();inspect(true,true);
}
get('detect').onclick=get('rescan').onclick=openDetector;
bind('prev-page',()=>{page--});
bind('next-page',()=>{page++});
function drawTargets(pts,point,enabled){
  const total=pts.length,pages=Math.ceil(total/pageSize);
  page=clamp(page,0,Math.max(0,pages-1));
  const empty=!total&&!s.planned,hasFrame=emptyFrame?.seq===s.seq;
  get('empty').hidden=!empty;
  get('targets').hidden=!total;
  get('rescan').hidden=!total;
  get('pages').hidden=pages<=1;
  put('page',(page+1)+' / '+pages);
  use('prev-page',enabled&&page>0);use('next-page',enabled&&page<pages-1);
  use('detect',!!vision&&solverAvailable&&E.free()&&!planning);
  use('rescan',!!vision&&solverAvailable&&enabled);
  put('empty-title',!solverAvailable?'请从 Studio 服务打开仿真':
    hasFrame?(emptyFrame.total?'本帧没有可用的未绑扎点':'本帧未检测到交点'):'等待仿真相机识别');
  put('achieved',s.planned?'睿尔曼 SDK · 仿真':total?'可选 '+total:hasFrame?'可选 0':'双目 6D');
  const offset=page*pageSize,visible=pts.slice(offset,offset+pageSize);
  if(buttons.length!==visible.length||buttons.some((b,i)=>b.point!==visible[i])){
    get('targets').replaceChildren();buttons.length=0;
    visible.forEach((t,i)=>{
      const n=make(get('targets'),'button','',t.name.replace(/^视觉 /,''));
      n.point=t;n.dataset.state=t.result;
      n.title=t.name+' · Base '+t.base.map(num).join(' / ')+' mm'+(t.result==='retry'?' · 待返工':'');
      n.setAttribute('aria-label',n.title);
      n.onclick=()=>{
        if(!n.disabled&&!live.active&&!inspecting&&E.points()[offset+i]===t)
          interact(()=>selectTarget(offset+i));
      };
      buttons.push(n);
    });
  }
  for(const b of buttons){
    b.setAttribute('aria-pressed',String(b.point===point));b.disabled=!enabled;
  }
  get('target-summary').hidden=empty;
  put('xyz',point?point.name+' · Base  '+point.base.map(num).join(' / ')+' mm':'请选择未绑扎点');
  put('decision',point?.offset!=null?'仿真接触偏差　XY '+num(point.offset)+' mm　ΔZ '+num(point.dz)+' mm':
    s.planned?'轨迹已核对':point?'RX / RY / RZ　'+point.detection.rpy_rad.map(v=>num(v*180/Math.PI)+'°').join(' / '):
    total?'点击上方编号或三维视图中的标记':'');
}
// Request a complete, checked SDK path on both entry routes. In stepped
// operation the same path is retained for the next two manual actions.
function cancelPlan(){
  planning?.abort();planning=null;
}
async function simulatePoint(frame,point,signal,stepped=false){
  const fromVision=inspecting;
  if(live.active||planning||signal?.aborted||!E.free())return '请先结束当前操作';
  if(!solverAvailable)return '请从本机 Studio 服务打开';
  if(invalid())return '请先修正速度或抬枪参数';
  const p=E.target();
  if(!frame||!point||!p||p.detection!==point)return '该点不可用或已确认，请重新识别并选择未绑扎点';
  const controller=new AbortController();
  planError=null;planning=controller;
  if(!fromVision)update(false);
  const cancel=()=>controller.abort();
  signal?.addEventListener('abort',cancel,{once:true});
  const timer=setTimeout(cancel,8500);
  try{
    const response=await fetch('/api/simulation/ik',{method:'POST',signal:controller.signal,
      headers:{'X-Studio-Request':'simulation','Content-Type':'application/json'},
      body:JSON.stringify({target_mm:p.base,q_rad:frame.q,lift_mm:frame.lift,R_B_G:point.R_B_G})});
    const result=await response.json();
    if(signal?.aborted||controller.signal.aborted||live.active||p!==E.target()||
       inspecting!==fromVision||planning!==controller||invalid())return '已取消本次仿真';
    if(!response.ok)return result.error||'无法请求本机仿真服务';
    const error=E.executePlan(frame,point,result,stepped);
    if(error)return error;
    planning=null;
    mode=1;
    if(fromVision||!closeup)resetCamera();
    monitor.mode(1);
    if(inspecting)inspect(false);
    lastTick=performance.now();painted=0;
    update();save();schedule();
    return null;
  }catch{
    return controller.signal.aborted?'已取消或逆解超时':'离线逆解服务不可用，请从本机 Studio 服务打开';
  }finally{
    clearTimeout(timer);signal?.removeEventListener('abort',cancel);
    if(planning===controller)planning=null;
  }
}
async function runSelected(stepped){
  if(live.active||planning||inspecting||mode!==1||!E.free())return;
  const p=E.target();
  if(!p)return;
  const err=await simulatePoint(E.simSnapshot(),p.detection,null,stepped);
  if(err&&!live.active&&!inspecting&&!planning&&mode===1&&p===E.target()){
    planError={point:p,lift:s.cfg.lift,message:err};
    E.note(err);update();
  }
}
get('once').onclick=()=>{if(!get('once').disabled)return runSelected(false)};
get('next').onclick=()=>{
  if(get('next').disabled||live.active||inspecting||mode!==1||planning)return;
  if(s.phase==='idle')return runSelected(true);
  interact(()=>E.point(({above:'lower',aligned:'fire'})[s.phase]));
};
window.addEventListener('pagehide',cancelPlan);
bind('ok',()=>E.check(true));bind('bad',()=>E.check(false));
bind('observe',E.observeTarget);
bind('pause',E.pause);bind('stop',()=>{clearJointPress();E.stop()});bind('lock',E.lock);
bind('reset',()=>{resetAsk=true});bind('cancel',()=>{});
bind('clear',()=>{E.reset();emptyFrame=null;sync()});
bind('log',()=>{historyOpen=!historyOpen});
bind('dismiss',()=>{historyOpen=false});
root.addEventListener('keydown',ev=>{if(ev.key==='Escape'){releaseJoint();historyOpen=false;resetAsk=false;update()}});
function resetCamera(){closeup=plan=mechanism=simcam=false;az=.49;el=.48;zoom=1;panX=0;panY=0}
function detail(){resetCamera();mechanism=true;az=.54;el=.32}
function zoomAt(factor,x=0,y=0){
  const newZoom=clamp(zoom*factor,minZoom,maxZoom),r=newZoom/zoom;
  panX=clamp(x+(panX-x)*r,-.47*newZoom,.47*newZoom);
  panY=clamp(y+(panY-y)*r,-.47*newZoom,.47*newZoom);
  zoom=newZoom;
}
bind('detail',()=>{
  if(!E.target())return;
  resetCamera();closeup=true;el=.56;az=-.67;monitor.view('model');
});
bind('persp',()=>{if(plan||mechanism||simcam||closeup)resetCamera();monitor.view('model')});
bind('plan',()=>{if(!plan)resetCamera();plan=true;monitor.view('model')});
bind('mechanism',detail);
bind('simcam',()=>{resetCamera();simcam=true});
get('optics').onclick=()=>{if(!simcam&&!live.active)get('simcam').click()};
bind('origin',()=>{if(live.primary==='mapview')return monitor.zoom(0);if(mechanism)detail();else resetCamera()});
bind('in',()=>{if(live.primary==='mapview')return monitor.zoom(1.2);zoomAt(1.2)});
bind('out',()=>{if(live.primary==='mapview')return monitor.zoom(1/1.2);zoomAt(1/1.2)});
const embedded=!!window.openai||window.self!==window.top;
get('export').hidden=embedded;
get('export').onclick=()=>{
  if(embedded)return;
  const blob=new Blob([JSON.stringify(E.dump(),null,2)],{type:'application/json'});
  const a=document.createElement('a');a.href=URL.createObjectURL(blob);
  a.download='g-robot-sim-'+Date.now()+'.json';a.click();
  setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
function status() {
  if(s.locked)return '操作已锁定';
  if(s.paused)return '已暂停 · '+E.job.name;
  if(E.job)return E.job.name;
  if(E.needsSeat)return '机构保持当前位置 · 请在底盘单步中就近落轮';
  if(s.phase==='review')return E.target().name+' 等待人工核验';
  if(s.phase==='above')return '已到预备位';
  if(s.phase==='aligned')return '已对位，可单次触发';
  if((mode===0&&!E.home())||s.phase!=='idle')return '请先返回 HOME';
  if(invalid())return '请修正参数';
  if(mode!==1)return mode===0?'底盘待命':'示教就绪';
  if(planning)return '正在检查逆解与路径';
  if(planError)return E.target().name+' · 规划未通过';
  if(E.target())return E.target().name+' · 等待执行';
  return E.points().length?'请选择视觉交点':emptyFrame?.seq===s.seq?'本帧无可选点':'等待视觉识别';
}
function telemetry(){
  const a=E.job;
  put('y',num(s.y));put('x',num(s.x));put('count',s.count.join(' / '));
  put('time',a?.type==='jog'?num(Math.abs(a.speed)*180/Math.PI)+'°/s · 松开即停':
    a?(a.type==='base'&&!a.seating?num(Math.hypot(s.x-a.from[0],s.y-a.from[1]))+' / '+Math.abs(a.dx+a.dy)+' mm · ':'')+'余 '+(a.T-a.t).toFixed(1)+' s':(E.home()?'HOME':'模拟静止'));
  get('fill').style.width=(a?100*a.t/a.T:0)+'%';
  if(mode===2)axes.forEach((r,i)=>{
    const [min,max]=studioK.limits[i];
    r[1].textContent=(s.q[i]*180/Math.PI).toFixed(2)+'°';
    r[1].style.setProperty?.('--position',(100*(s.q[i]-min)/(max-min)).toFixed(2)+'%');
  });
  const [x,y,z]=E.jaw(s.q);
  put('caption',simcam?'腕部 RGB · 仿真 640 × 360':mechanism?'底盘活动件 · 离线示意':
    mode===0?'钢筋板 · Ø6 mm · 离地 25 mm · 筋距 '+E.pitch+' mm':'CAD 钳口 · 工区 XYZ  '+[x+s.x,y+s.y,z].map(num).join(' / ')+' mm');
  put('tip',closeup?'Ø6 mm · 离地 25 mm · 绑丝 Ø0.8 mm':simcam?'随末端运动 · 未标定':mode===1&&E.points().length?'点击标记选点 · 滚轮缩放':plan?'X 向右 · Y 向前':'拖动旋转 · 滚轮缩放 · Shift 拖动平移');
}
function update(redraw=true) {
  const isLive=live.active,isModel=live.primary==='model';
  if(planError&&(E.target()!==planError.point||s.cfg.lift!==planError.lift))planError=null;
  root.dataset.mode=isLive?'ros':'sim';
  const sections=modes;
  ['base-label','tie-label','arm-label'].forEach((k,i)=>put(k,sections[i]));
  put('section',sections[mode]);put('sectiontag',isLive?'真机操作':'模拟控制');
  press('sim',!isLive);press('ros',isLive);
  const jogging=E.job?.type==='jog';
  use('ros',!standalone&&(!E.job||jogging)&&s.phase==='idle'&&!s.locked);
  use('devices',!get('ros').disabled);
  get('feedback-open').hidden=!isLive;
  get('manual').hidden=isLive||!solverAvailable||!window.studioManual;
  use('manual',!s.locked&&!E.job&&s.phase==='idle'&&!planning&&!inspecting);
  get('devices').hidden=get('ros').hidden=standalone;
  use('vision-tab',!!vision&&!s.locked&&(!E.job||jogging)&&(isLive||s.phase==='idle'));
  get('vision').hidden=!inspecting;
  get('vision-status').hidden=!inspecting||isLive;
  get('livebar').hidden=!isLive;
  realUpdate();
  root.dataset.vision=inspecting?'open':'closed';
  press('vision-tab',inspecting);
  if(inspecting){
    for(let i=0;i<3;i++){
      press('mode'+i,false);
      use('mode'+i,isLive||!['above','aligned','review'].includes(s.phase)||i===1);
    }
    for(const k of ['confirm','details','transport','log','lock'])get(k).hidden=true;
    if(!isLive){put('connection','仅限仿真');get('connection').classList.remove('on')}
    return;
  }
  get('simpanel').hidden=get('transport').hidden=get('lock').hidden=get('log').hidden=isLive;
  put('eventlabel',isLive?'数据来源':'操作记录');
  if(closeup&&!E.target())resetCamera();
  get('detail').hidden=isLive||mode!==1||!E.target();
  press('detail',closeup);
  press('persp',isModel&&!plan&&!mechanism&&!simcam&&!closeup);press('plan',isModel&&plan);
  get('mechanism').hidden=isLive||mode!==0;
  get('simcam').hidden=isLive;
  press('mechanism',mechanism);press('simcam',simcam);
  get('optics').hidden=isLive||closeup||(!simcam&&mode!==1);
  get('optics').classList.toggle('preview',!simcam);
  get('expand').hidden=simcam||closeup;
  if(!E.target())put('expand','仿真相机 ↗');
  get('save-frame').hidden=isLive||!simcam||embedded;
  get('origin').parentElement.hidden=live.primary==='camview'||simcam;
  use('in',isModel?zoom<maxZoom:live.range>.5);use('out',isModel?zoom>minZoom:live.range<30);
  if(isLive){
    get('details').hidden=get('confirm').hidden=true;
    for(let i=0;i<3;i++){press('mode'+i,i===mode);use('mode'+i,true)}
    monitor.draw();return;
  }
  put('connection','仅限仿真');get('connection').classList.remove('on');
  put('ylabel','纵向 · mm');put('xlabel','横向 · mm');put('clabel','纵移 / 横移 · 次');
  const a=E.job,bad=invalid(),ok=E.free()&&!bad,idle=E.ready()&&!bad;
  for(const slider of [get('rate'),...Object.values(ranges)]){
    const fraction=(slider.value-slider.min)/(slider.max-slider.min);
    slider.style.setProperty?.('--progress',(fraction*100).toFixed(1)+'%');
  }
  use('instruction',E.free());
  const manual=!a&&!s.locked&&s.phase!=='review'&&(!E.home()||s.phase!=='idle');
  for(let i=0;i<3;i++){
    press('mode'+i,i===mode);get('pane'+i).hidden=i!==mode;
    use('mode'+i,(!a||jogging)&&(!['above','aligned','review'].includes(s.phase)||i===1));
  }
  for(const k in fields) {
    fields[k].disabled=!E.free()||!!planning;
    if(ranges[k])ranges[k].disabled=!E.free();
  }
  get('error').hidden=!bad;
  if(bad)put('error',names[bad]+'须为 '+E.rules[bad][0]+' 到 '+E.rules[bad][1]+' 的整数');
  dirs.forEach((k,i)=>{
    use(k,idle);
    const mm=i<2?s.cfg.distance:s.cfg.bars*E.pitch;
    const sec=mm/(i<2?s.cfg.longSpeed:s.cfg.latSpeed);
    get(k).querySelector('small').textContent=bad?'参数待修正':mm+' mm · '+num(Math.max(.1,sec))+' s';
  });
  put('total',bad?'':s.cfg.bars+' 根 = '+s.cfg.bars*E.pitch+' mm');
  get('seat').hidden=!E.needsSeat;use('seat',E.needsSeat&&!s.locked);
  put('basehint',E.needsSeat?'滑架或推杆尚未复位。先就近落轮，再开始下一步。':
    !E.home()?'切换到关节示教，返回 HOME 后可移动底盘。':a?.dx?'蓝色高亮为本步目标纵筋。横移速度为整步均速。':
    '前后两轮共用一根纵筋。横移 N 根后，两轮一起落在目标纵筋上。');
  const pts=E.points(),p=E.target();
  drawTargets(pts,p,ok&&!planning);
  const retract=E.pending?.kind==='arm.home',verified=E.pending?.before.phase==='verified';
  const st=retract?(verified?5:3):a?.type==='pulse'?2:s.phase==='review'?(a?3:4):
    a?.name==='下降对位'?1:s.phase==='aligned'?2:s.phase==='above'?1:0;
  const past=retract&&!verified?({above:1,aligned:2}[E.pending.before.phase]||0):st;
  flow.forEach((n,i)=>n.className=!p?'':i===st?'now':i<past?'past':'');
  const review=s.phase==='review';
  get('pointctl').hidden=review;get('verdict').hidden=!review;
  get('observe').hidden=!review||!!a||E.atObservation();
  use('observe',review&&!a&&!s.locked);
  use('ok',review&&!a&&!s.locked);use('bad',review&&!a&&!s.locked);
  const eligible=ok&&!planning&&!!p&&solverAvailable;
  use('once',eligible);
  put('once',retract?'返回 HOME 中':a&&p?'执行中 · '+p.name:'执行单点绑扎'+(p?' · '+p.name:''));
  const stage=({idle:'分步 · 到预备位',above:'分步 · 下降对位',aligned:'单次触发绑扎'})[s.phase];
  put('next',stage||'分步操作');
  use('next',s.phase==='idle'?eligible:!!stage&&!!s.planned&&!a&&!s.locked&&!bad);
  use('return',manual&&!planning);use('home',manual&&!planning);
  const reviewHint=a?'抬枪观察中，完成后请人工核验。':
    !E.pending?.signal_reset?'模拟中断，未记录清零。请人工核验，不自动重发。':
    !E.atObservation()?'抬枪中断，点击「抬枪观察」可继续。':'M62.0 已清零。请核验模拟结果，确认后返回 HOME。';
  get('feedback').dataset.error=String(!!(p?.miss||planError));
  put('feedback',p?.miss||planError?.message||(review?reviewHint:s.pulse?'M62.0 = 1 · 模拟计时 3 秒，禁止重复触发。':
    manual&&s.phase==='manual'?'已停止。返回 HOME 后可重新识别。':
    planning?'正在用睿尔曼 SDK 复核仿真路径…':
    s.planned?'目标取自机械臂 Base。点击「绑点特写」查看钳口和出丝。':
    !solverAvailable?'静态预览无法调用视觉模型和离线逆解。请使用本机 Studio 服务。':
    E.needsSeat?'请先在底盘单步中就近落轮。':
    !pts.length?'在视觉中心点击「单次识别与位姿解算」，有效的未绑扎点会显示在这里。':
    p?'核对 Base 位姿后，可一次执行或分步模拟。':'仅显示位姿有效的未绑扎点，编号与视觉中心一致。'));
  use('increment',ok);use('rate',ok);put('rateval',s.cfg.armRate+'%');
  axes.forEach(([lo,_,hi],i)=>{
    // Keep the held button enabled so pointer capture and keyup survive repaint.
    lo.disabled=jogging?jointPress?.button!==lo:!ok||s.q[i]<=studioK.limits[i][0];
    hi.disabled=jogging?jointPress?.button!==hi:!ok||s.q[i]>=studioK.limits[i][1];
  });
  use('save',ok);use('recall',ok&&!!s.saved);
  put('armhint','短按一步，长按连续转动，松开即停。'+(!E.home()?'回 HOME 后可移动底盘。':'仅检查关节限位，未做碰撞检测。'));
  put('status',status());
  use('lock',!a&&!planning);put('lock',s.locked?'解锁操作':'锁定操作');
  use('pause',!!a&&a.type!=='pulse'&&!jogging);use('stop',!!jointPress||!!a&&a.type!=='pulse');put('pause',s.paused?'继续模拟':'暂停模拟');
  use('reset',!a&&!review&&!s.locked&&!planning);get('confirm').hidden=!resetAsk;
  put('latest',s.log[0]?.join('  ')||'仿真就绪 · 操作仅影响当前模型');
  put('records',s.history.length+' 条动作');
  get('details').hidden=!historyOpen;
  get('log').setAttribute('aria-expanded',String(historyOpen));
  if(historyOpen){
    const h=get('history');h.replaceChildren();
    if(!s.log.length)make(h,'div','','尚无动作记录');
    s.log.slice(0,6).forEach(r=>make(h,'div','',r.join('   ')));
  }
  telemetry();if(redraw)paint();
}
function schedule(){
  if(!animation&&E.job&&!s.paused)animation=requestAnimationFrame(tick);
}
function tick(t){
  animation=0;if(!E.job||s.paused)return;
  const prev=E.job;
  E.advance(Math.max(0,(t-lastTick)/1000));lastTick=t;
  if(prev.type==='jog'&&!E.job)clearJointPress();
  if(!E.job&&closeup&&s.phase==='idle')resetCamera();
  if(prev!==E.job){update();save();painted=t}
  else if(t-painted>=30){telemetry();paint();painted=t}
  schedule();
}
function queuePaint(){
  if(!frameRequest)frameRequest=requestAnimationFrame(()=>{frameRequest=0;paint()});
}
function surface(){return {...E.scene,results:s.results,tying:E.tying()}}
function drawSensor(sensor,transforms,lens,infrared){
  const camera=E.wrist(transforms,lens);
  const {width,height,focal}=camera;
  sensor.width=width;sensor.height=height;
  const context=sensor.getContext('2d',{alpha:false});
  context.fillStyle='#a9b8c5';context.fillRect(0,0,width,height);
  drawSlab(context,{...surface(),infrared},camera.project,false,true);
  cad(context,width,height,transforms.map(m=>E.mul(camera.view,m)),false,false,{focal});
  frameKey=''; // This diagnostic lens has replaced the preview's occlusion cache.
  return context;
}
function simPreview(){
  if(live.active)return null;
  const {width,height}=E.lenses.rgb;
  const context=drawSensor(document.createElement('canvas'),E.frames(s.q),E.lenses.rgb,false);
  return {image:context.getImageData(0,0,width,height)};
}
async function simStereo(signal){
  if(live.active||!inspecting||signal.aborted)throw Error('请从离线仿真采集');
  const frame=E.simSnapshot();
  if(!frame)throw Error('请先结束当前动作并解除锁定');
  const transforms=E.frames(frame.q),files={};
  const geometry=E.stereoGeometry(frame);
  // All three images are drawn synchronously from one frozen set of poses.
  // Only image pixels are serialized, not a rasterizer depth buffer.
  const sensor=document.createElement('canvas');
  for(const [name,lens] of Object.entries(E.lenses)){
    drawSensor(sensor,transforms,lens,name!=='rgb');
    files[name==='rgb'?'rgb.png':name+'_ir.png']=sensor.toDataURL('image/png').split(',')[1];
  }
  files['geometry.json']=btoa(JSON.stringify(geometry));
  return {frame,body:JSON.stringify(files)};
}
function renderWrist(){
  if(live.active||!rgb)return false;
  const {slide,extension}=E.chassis;
  const key=[s.x,s.y,slide,extension,...s.q,JSON.stringify(s.results),JSON.stringify(E.tying())].join('|');
  if(key!==frameKey){
    const f=E.frames(s.q),camera=E.wrist(f);
    rgb.fillStyle='#a9b8c5';rgb.fillRect(0,0,camera.width,camera.height);
    drawSlab(rgb,surface(),camera.project,false,true);
    cad(rgb,camera.width,camera.height,f.map(m=>E.mul(camera.view,m)),false,false,{focal:camera.focal});
    frameKey=key;frameTime=performance.now();
  }
  return true;
}
// A local pixel copy only. No overlay, ROS, joint commands or simulator labels.
window.gRobotSimulation=Object.freeze({
  capture(){
    if(!renderWrist())return null;
    const {width,height,focal}=E.wrist();
    return {source:'simulation',timeMs:frameTime,image:rgb.getImageData(0,0,width,height),
      intrinsics:{fx:focal,fy:focal,cx:width/2,cy:height/2}};
  }
});
get('save-frame').onclick=()=>{
  if(embedded||!simcam||!renderWrist())return;
  virtual.toBlob(blob=>{
    if(!blob)return;
    const a=document.createElement('a');a.download='g-robot-sim-'+Date.now()+'.png';
    a.href=URL.createObjectURL(blob);a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
  },'image/png');
};
function paint(){
  if(inspecting)return;
  const dest=live.active?null:E.destination;
  const overlay=get('guide');
  overlay.hidden=get('optics').hidden||(dest===null&&(mode!==1||!E.target()));
  if(!get('optics').hidden)renderWrist();
  if(!overlay.hidden&&rgb){
    // Keep guidance on a separate layer so capture() and saved PNGs stay clean.
    const g=overlay.getContext('2d');
    g.clearRect(0,0,overlay.width,overlay.height);
    const camera=E.wrist();
    if(dest!==null)drawSlab(g,{...E.scene,highlightX:dest,overlayOnly:true},camera.project,false,true);
    if(mode===1&&E.target()){
      const p=E.target(),{kind,x,y}=camera.sight(p,cad.wristDepth);
      const hint=p.name+' · '+({outside:'视野外',occluded:'模型遮挡',clear:'模拟投影'})[kind];
      if(simcam)put('tip',hint+' · 未标定');
      else put('expand',hint+' ↗');
      if(kind!=='outside'){
        g.save();
        g.beginPath();g.arc(x,y,13,0,Math.PI*2);
        g.strokeStyle='#142438bb';g.lineWidth=4;g.stroke();
        if(kind==='occluded')g.setLineDash([5,4]);
        g.strokeStyle=kind==='occluded'?'#ffbf47':'#27e7ff';g.lineWidth=2;g.stroke();
        g.restore();
      }
    }
  }
  if(simcam&&!live.active)return;
  const w=canvas.clientWidth,h=canvas.clientHeight;
  if(!ctx||!w||!h)return;
  const ratio=Math.min(Math.max(1,window.devicePixelRatio||1),Math.sqrt(5400000/(w*h)),4096/Math.max(w,h));
  const W=Math.round(w*ratio),H=Math.round(h*ratio);
  const dark=root.dataset.theme==='dark',accent=dark?'#49e1c0':'#006ddb',ink=dark?'#d9e8e7':'#365778';
  const kind=live.active?live.visual.kind:'simulation';
  const q=live.active?live.visual.q:s.q;
  const [tx,ty,yaw]=live.active?monitor.relative():[0,0,0];
  const ox=live.active?(live.pose?.x||0)*1000-tx:s.x,oy=live.active?(live.pose?.y||0)*1000-ty:s.y;
  const inset=live.active&&live.primary!=='model';
  const alongside=live.active&&live.hasInset&&!inset;
  const fine=!(drag||wheelTimer||(E.job&&!s.paused&&E.job.type!=='pulse'));
  const chassis=live.active?{slide:0,extension:0}:E.chassis;
  const key=[W,H,dark,kind,...q,tx,ty,yaw,ox,oy,live.pose?.frame,live.pose?.path?.length,
    mechanism,chassis.slide,chassis.extension,dest,
    mode,plan,closeup,az,el,zoom,panX,panY,inset,alongside,fine,s.sel,E.job?.type,E.job?.dx,E.job?.dy,
    live.active?null:JSON.stringify([s.results,E.tying(),E.target()?.key])].join('|');
  // The read-only bridge can publish many identical samples. Avoid rasterizing them again.
  if(sceneKey===key&&canvas.width===W&&canvas.height===H)return;
  if(canvas.width!==W||canvas.height!==H){canvas.width=W;canvas.height=H}
  ctx.clearRect(0,0,W,H);
  const cy=Math.cos(yaw),sy=Math.sin(yaw);
  const rootPose=[cy,-sy,0,tx,sy,cy,0,ty,0,0,1,0,0,0,0,1];
  const badges={simulation:'离线仿真',live:'硬件关节反馈',home:'HOME 参考姿态 · 非实时',held:'反馈中断 · 保留上次姿态'};
  get('source').dataset.pose=kind;
  put('source',inset?({home:'HOME 参考',held:'姿态已冻结',live:'硬件反馈'})[kind]:badges[kind]);
  const rail=Math.round(s.x/E.pitch);
  const atRail=rail===0?'起始纵筋':(rail<0?'左':'右')+'侧第 '+Math.abs(rail)+' 根';
  const action=chassis.cycle&&!E.job.seating?' · 第 '+chassis.cycle+' / '+s.cfg.bars+' 根':'';
  const motion=chassis.stage?chassis.stage+action+'\n滑架 '+num(chassis.slide)+' mm   推杆 '+num(chassis.extension)+' mm':
    E.job?.dy?'沿 '+atRail+' 滚动 · °\n短轮 '+num(-s.y/studioK.radii[0]*180/Math.PI)+'   长轮 '+num(-s.y/studioK.radii[1]*180/Math.PI):
    mode===0?'双轮同轨 · '+atRail+'\n'+(mechanism?'高亮线标记导向纵筋':'切到「底盘机构」查看轮槽'):'';
  put('hud',!live.active&&motion?motion:kind==='home'?'等待机械臂六轴反馈':kind==='held'?'当前关节角未知':
    '钳口中心估算 · CAD 底盘坐标（mm）\n'+E.jaw(q).map((v,i)=>'XYZ'[i]+' '+v.toFixed(1)).join('  │  '));
  const a=inset ? .49 : plan?0:az,b=inset ? .48 : plan?Math.PI/2:el,ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b);
  const tracked=live.active&&live.pose;
  const centerX=alongside ? .415 : .5, centerY=inset ? .54 : .51;
  const cx=mechanism?35:(mode===1&&!live.active?205:155),cz=mechanism?-187:65;
  const u=[ca,sa,0,-cx*(ca*cy+sa*sy),sa*sb,-ca*sb,-cb,cz*cb-cx*sb*(sa*cy-ca*sy),sa*cb,-ca*cb,sb,0,0,0,0,1];
  if(closeup){
    const p=E.target();
    u[3]=-u[0]*p.x-u[1]*p.y;
    u[7]=-u[4]*p.x-u[5]*p.y-u[6]*(p.z+5);
  }
  const frames=E.frames(q,!live.active).map((f,i)=>(mechanism&&i<7)||(closeup&&i!==6)?null:E.mul(rootPose,f));
  const fit=cad.fit(frames.map(f=>f&&E.mul(u,f)),W*(centerX-.045),W*(.955-centerX),H*(centerY-.09),H*(.95-centerY));
  const standard=mechanism?Math.min(W/1100,H/620):Math.min(W/(alongside?1500:1290),H/(plan&&!inset?890:1020));
  // Fit the full transfer at default zoom, including the distant landing rail.
  let railFit=Infinity;
  if(dest!==null){
    const z=E.scene.z+E.scene.diameter/2;
    for(const x of [E.scene.guideX,E.scene.guideX+E.job.dx]){
      railFit=Math.min(railFit,W*.44/(Math.abs(u[0]*x+u[2]*z+u[3])+1),
        H*.43/(Math.abs(u[4]*x+u[6]*z+u[7])+1));
    }
  }
  const scale=(inset?1:zoom)*(closeup?Math.min(W/100,H/74):Math.min(standard,fit,railFit));
  const m=u.map((v,i)=>i<12?v*scale:v);
  m[3]+=W*(centerX+(inset?0:panX));m[7]+=H*(centerY+(inset?0:panY));
  const screen=(x,y,z)=>[m[0]*x+m[1]*y+m[3],m[4]*x+m[5]*y+m[6]*z+m[7]];
  const line=(a,b,col,width=1)=>{
    ctx.strokeStyle=col;ctx.lineWidth=ratio*width;ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke();
  };
  const circle=(x,y,r,col)=>{ctx.fillStyle=col;ctx.beginPath();ctx.arc(x,y,r*ratio,0,Math.PI*2);ctx.fill()};
  const floor=live.active?-315:E.scene.z+E.scene.diameter;
  // Invert the floor projection so the grid remains world-locked during pan
  // and zoom. Keep every fifth line when a shallow view compresses the pitch.
  const [gx,gy]=screen(0,0,floor),sx=(W/2-gx)/scale,syFloor=(H/2-gy)/(scale*sb);
  const midX=ca*sx+sa*syFloor,midY=sa*sx-ca*syFloor;
  const halfX=(Math.abs(ca)*W+Math.abs(sa)*H/sb)/(2*scale);
  const halfY=(Math.abs(sa)*W+Math.abs(ca)*H/sb)/(2*scale);
  const pitch=E.pitch;
  function gridLines(fixedX,center,half,origin,spacing){
    const rgb=dark?'157,190,188':'93,129,166';
    const low=Math.floor((center-half-origin)/pitch),high=Math.ceil((center+half-origin)/pitch);
    for(const major of [false,true]){
      const fade=clamp((spacing*(major?5:1)-5)/12,0,1);
      if(!fade)continue;
      const opacity=(major ? .34 : .20)*fade*(dark ? .79 : 1)*(inset ? .7 : 1);
      const tint=ctx.createLinearGradient(0,0,0,H);
      tint.addColorStop(0,'rgba('+rgb+','+opacity*(plan&&!inset ? .75 : .12)+')');
      tint.addColorStop(.62,'rgba('+rgb+','+opacity+')');
      tint.addColorStop(1,'rgba('+rgb+','+opacity*.72+')');
      ctx.beginPath();
      for(let i=low;i<=high;i++){
        if((i%5===0)!==major)continue;
        const p=origin+i*pitch;
        ctx.moveTo(...(fixedX?screen(p,midY-halfY,floor):screen(midX-halfX,p,floor)));
        ctx.lineTo(...(fixedX?screen(p,midY+halfY,floor):screen(midX+halfX,p,floor)));
      }
      ctx.strokeStyle=tint;ctx.lineWidth=(major?1:.75)*ratio;ctx.stroke();
    }
  }
  const stepPx=scale*pitch*sb/ratio;
  if(!live.active){
    const highlightX=dest??(mechanism&&!E.needsSeat?E.scene.guideX+rail*E.pitch:null);
    drawSlab(ctx,{...surface(),highlightX},(x,y,z)=>screen(x-ox,y-oy,z),dark,false);
  }else{
    gridLines(true,midX,halfX,-ox%(5*pitch),stepPx/Math.hypot(sa,ca*sb));
    gridLines(false,midY,halfY,-oy%(5*pitch),stepPx/Math.hypot(ca,sa*sb));
  }

  // Apply the actual projected chassis basis to the soft contact shadows.
  // Distances are in mm at the nominal wheel and support rail positions.
  const ex=ca*cy+sa*sy,ey=sa*cy-ca*sy;
  ctx.save();
  ctx.transform(scale*ex,scale*sb*ey,scale*ey,-scale*sb*ex,...screen(tx,ty,floor));
  function shadow(x,y,rx,ry,strength){
    ctx.save();ctx.translate(x,y);ctx.scale(rx,ry);
    const shade=ctx.createRadialGradient(0,0,0,0,0,1);
    const color=dark?'3,6,9':'27,53,83';
    shade.addColorStop(0,'rgba('+color+','+strength+')');
    shade.addColorStop(.52,'rgba('+color+','+strength*.59+')');
    shade.addColorStop(1,'rgba('+color+',0)');
    ctx.fillStyle=shade;ctx.fillRect(-1,-1,2,2);ctx.restore();
  }
  shadow(0,0,560,460,dark ? .66 : .28);
  for(const side of [-1,1]){
    shadow(12+chassis.slide,side*240,435,69,dark ? .51 : .24);
    shadow(-155,side*150,208,54,dark ? .7 : .33);
    shadow(221.5,side*150,78,49,dark ? .7 : .33);
  }
  ctx.restore();
  const pts=E.points();
  if(mode===1&&!live.active&&!closeup&&!s.pulse&&s.phase!=='review'&&E.target()){
    const p=E.target(),u=screen(...E.jaw(s.q)),v=screen(p.x,p.y,p.z);
    ctx.setLineDash([4*ratio,4*ratio]);line(u,v,accent,1.3);ctx.setLineDash([]);
  }
  const aJob=E.job;
  if(aJob?.type==='base'){
    const dx=Math.sign(aJob.dx),dy=Math.sign(aJob.dy);
    const c=screen(dx*410,dy*365,-210),f=screen(dx*640,dy*595,-210);
    const theta=Math.atan2(f[1]-c[1],f[0]-c[0]);
    line(c,f,accent,3);
    for(const da of [-.55,.55])line(f,[f[0]-14*ratio*Math.cos(theta+da),f[1]-14*ratio*Math.sin(theta+da)],accent,3);
  }
  if(tracked){
    let prev=null;
    for(const [x,y] of tracked.path||[]){
      const v=screen(x*1000-ox,y*1000-oy,floor);
      if(prev)line(prev,v,'#008869',2);
      prev=v;
    }
  }
  let steel;
  if(closeup&&!live.active){
    const [wx,wy]=E.target().key.split(',').map(Number);
    steel={x:wx-s.x,y:wy-s.y,z:E.scene.z,r:E.scene.diameter/2,view:m};
  }
  cad(ctx,W,H,frames.map(f=>f&&E.mul(m,f)),dark,fine,{guides:!live.active,steel});
  sceneKey=key;
  marks=[];
  if(inset)return;
  if(mode===1&&!live.active&&!closeup){
    for(const [i,t] of (s.planned?[E.target()]:pts).entries()){
      const [x,y]=screen(t.x,t.y,t.z);
      if(s.planned){
        if(s.phase!=='review'&&!s.pulse){
          circle(x,y,8,accent);circle(x,y,3,dark?'#132932':'#ffffff');
        }
        continue;
      }
      marks.push([x/ratio,y/ratio]);
      const col=t.result==='retry'?(dark?'#ffb163':'#b24615'):t.result==='done'||s.sel===i?accent:ink;
      if(s.sel===i)circle(x,y,11,dark?'#71ecbb62':'#0086604d');
      circle(x,y,s.sel===i?7:5,col);
      circle(x,y,s.sel===i?3:2,dark?'#132932':'#ffffff');
    }
  }
  // Keep the orientation triad behind the CAD silhouette and point markers.
  // In plan view the blue origin represents the Z axis pointing out of plane.
  const unit=ratio*(h<300||w<440 ? .82 : 1),start=[44*unit,H-44*unit];
  const colors=dark?['#ff938a','#54dfae','#73beff']:['#ba3d36','#00825c','#1260c4'];
  ctx.save();
  if(live.active||mechanism)ctx.globalCompositeOperation='destination-over';
  ctx.font='650 '+(11*unit)+'px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';
  ctx.lineJoin='round';ctx.lineCap='round';
  const outline=dark?'#16283e':'#f3f8fd';
  ctx.fillStyle=plan?colors[2]:(dark?'#c7dbed':'#4f6985');
  ctx.beginPath();ctx.arc(...start,3*unit,0,Math.PI*2);ctx.fill();
  ctx.strokeStyle=outline;ctx.lineWidth=2*unit;ctx.stroke();
  const axes=[[ca,sa*sb],[sa,-ca*sb],[0,-cb]];
  for(const [i,[dx,dy]] of axes.entries()){
    const length=Math.hypot(dx,dy);
    if(length<.12)continue;
    const nx=dx/length,ny=dy/length,k=25*unit;
    const tip=[start[0]+dx*k,start[1]+dy*k];
    const head=Math.min(5,15*length)*unit;
    const base=[tip[0]-nx*head,tip[1]-ny*head];
    const label=['XYZ'[i],tip[0]+nx*9*unit,tip[1]+ny*9*unit];
    ctx.fillStyle=colors[i];ctx.fillText(...label);
    ctx.strokeStyle=outline;ctx.lineWidth=2.6*unit;ctx.strokeText(...label);
    ctx.beginPath();ctx.moveTo(...tip);
    ctx.lineTo(base[0]-ny*head*.52,base[1]+nx*head*.52);
    ctx.lineTo(base[0]+ny*head*.52,base[1]-nx*head*.52);
    ctx.closePath();ctx.fill();
    line(start,base,colors[i],1.8*unit/ratio);
  }
  ctx.restore();
}
canvas.onpointerdown=ev=>{
  if(drag||ev.button!==0)return;
  drag=[ev.clientX,ev.clientY,az,el,ev.pointerId,ev.shiftKey||plan,panX,panY];
  canvas.setPointerCapture(ev.pointerId);
};
canvas.onpointermove=ev=>{
  if(!drag||drag[4]!==ev.pointerId||live.primary!=='model')return;
  const dx=ev.clientX-drag[0],dy=ev.clientY-drag[1];
  if(Math.hypot(dx,dy)<=4)return;
  if(drag[5]){
    panX=clamp(drag[6]+dx/canvas.clientWidth,-.47*zoom,.47*zoom);
    panY=clamp(drag[7]+dy/canvas.clientHeight,-.47*zoom,.47*zoom);
  }else{az=drag[2]-dx*.011;el=clamp(drag[3]+dy*.009,.06,1.5)}
  queuePaint();
};
canvas.onpointerup=ev=>{
  if(!drag||drag[4]!==ev.pointerId)return;
  const click=Math.hypot(ev.clientX-drag[0],ev.clientY-drag[1])<=4;
  if(click&&live.active&&live.primary!=='model'){monitor.view('model');update()}
  if(click&&E.free()&&!planning&&mode===1&&!live.active&&!invalid()&&!inspecting&&!simcam&&!closeup){
    const r=canvas.getBoundingClientRect();
    const dist=marks.map(([x,y])=>Math.hypot(x+r.left-ev.clientX,y+r.top-ev.clientY));
    if(Math.min(...dist)<19)selectTarget(dist.indexOf(Math.min(...dist)));
  }
  drag=null;update();save();
};
canvas.onpointercancel=()=>{drag=null;queuePaint()};
canvas.addEventListener('wheel',ev=>{
  if(live.primary!=='model'||!ev.deltaY||ev.ctrlKey||ev.metaKey)return;
  ev.preventDefault();
  const r=canvas.getBoundingClientRect();
  const d=ev.deltaY*(ev.deltaMode===1?16:ev.deltaMode===2?r.height:1);
  zoomAt(Math.exp(-clamp(d,-200,200)*.002),(ev.clientX-r.left)/r.width-(live.hasInset ? .415 : .5),(ev.clientY-r.top)/r.height-.51);
  clearTimeout(wheelTimer);wheelTimer=setTimeout(()=>{wheelTimer=0;update();save()},155);
  queuePaint();
},{passive:false});
new ResizeObserver(queuePaint).observe(canvas);
window.addEventListener('resize',queuePaint);
window.addEventListener('openai:set_globals',ev=>restore(ev.detail?.globals?.widgetState));
sync();
if(monitor.served){mode=2;source(true)}
else{update();restore(window.openai?.widgetState)}
})();
