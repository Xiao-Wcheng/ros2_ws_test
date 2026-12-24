// Physical controls never read simulation settings or the manual bench.
// The controller decides capability independently for every command.
window.studioReal=function(options){
  'use strict';
  const {get,put,vision,onExecuting}=options;
  const driveStop=get('drive-stop');
  const panel=get('real'),stop=get('arm-stop'),el=k=>get('r-'+k),text=(k,s)=>put('r-'+k,s);
  const directions={forward:'↑单步前进',back:'↓单步后退',left:'←单步左移',right:'→单步右移'};
  const inputs={
    distance:['前后步距','mm',500,10],bars:['横移根数','根',10,1],
    longSpeed:['纵移速度','mm/s',100,10],latSpeed:['横移速度','mm/s',100,10]
  };
  const gun={
    initialize:['初始化','已核对上次结果、机构停稳、区域清空及 M62.0 为低。'],
    trigger:['单次触发','将请求置位 M62.0 一次。已核实底盘停稳、机械臂到位、作业许可有效且人员已撤离。'],
    confirm:['确认结果','已现场核对本次绑扎结果、工具离开作业位置及 M62.0 回落。'],
    acknowledge:['核对故障','已查明故障、核对设备状态及 M62.0 为低，申请解除软件故障锁定。']
  };
  const visionJobs={single:'执行单点绑扎',auto:'启动自动作业'};
  const steps=[.1,.5,1,2,5];
  const field=([key,[label,unit,max,value]])=>`
    <div class="field"><label for="gr-r-${key}">${label}</label>
      <div class="number"><input id="gr-r-${key}" type="number" min="1" max="${max}" step="1"
        value="${value}" required aria-label="${label}，1 至 ${max} ${unit}"><small>${unit}</small></div>
      ${key.endsWith('Speed')?`<input id="gr-r-${key}-range" aria-label="${label}滑块" type="range"
          min="1" max="${max}" step="1" value="${value}">`:''}
    </div>`;
  const joint=j=>`
    <div class="axis"><b>J${j}</b>
      <button id="gr-r-minus${j}" aria-label="关节 ${j} 减小" disabled>−</button>
      <output id="gr-r-j${j}">—</output>
      <button id="gr-r-plus${j}" aria-label="关节 ${j} 增大" disabled>＋</button>
    </div>`;
  // Only static content is templated. Hardware, model and server strings use textContent.
  panel.innerHTML=`
    <div class="pane" id="gr-r-base">
      <div class="line"><h2>步距与速度</h2><span id="gr-r-plc">等待 PLC</span></div>
      <div class="dual">${Object.entries(inputs).map(field).join('')}</div>
      <div class="dual pad">
        ${Object.entries(directions).map(([k,label])=>`<button id="gr-r-${k}" disabled>
          <span>${label[0]}</span>${label.slice(1)}<small id="gr-r-${k}-setting"></small></button>`).join('')}
      </div>
      <button class="abort" id="gr-r-chassis_stop" disabled>停止底盘</button>
      <div id="gr-r-base-hint" class="fine"></div>
    </div>
    <div class="pane" id="gr-r-tie" hidden>
      <div class="line"><h2>视觉交点</h2><button id="gr-r-vision">去视觉中心识别</button></div>
      <div class="r-target">
        <strong id="gr-r-target">尚未选择交点</strong>
        <span id="gr-r-xyz">从 D435i 双目识别结果中选择未绑扎点</span>
      </div>
      <button id="gr-r-single" class="mainact" disabled>执行单点绑扎</button>
      <div class="dual">
        <button id="gr-r-auto" disabled>启动自动作业</button>
        <button id="gr-r-auto_stop" class="abort" disabled>停止自动作业</button>
      </div>
      <div id="gr-r-task-hint" class="fine"></div>
      <div class="line r-gun"><h2>绑扎枪</h2><span>M62.0　<b id="gr-r-bit">未知</b></span></div>
      <div class="dual">${Object.entries(gun).map(([key,[label]])=>
        `<button id="gr-r-${key}" disabled>${label}</button>`).join('')}</div>
      <div id="gr-r-gun-hint" class="fine"></div>
    </div>
    <div class="pane" id="gr-r-arm" hidden>
      <div class="line"><h2>六轴点动</h2>
        <label>步长 <select id="gr-r-step" aria-label="关节步长">
          ${steps.map(step=>`<option value="${step}">${step}°</option>`).join('')}
        </select></label>
      </div>
      <div class="line small"><span id="gr-r-arm-source">等待关节反馈</span><span>每次确认一步</span></div>
      ${Array.from({length:6},(_,i)=>joint(i+1)).join('')}
      <div id="gr-r-arm-hint" class="fine"></div>
    </div>
    <div id="gr-r-status" role="status"></div>
    <div id="gr-r-review" role="dialog" aria-labelledby="gr-r-title" aria-describedby="gr-r-question" hidden>
      <div>
        <small>真机操作确认</small><h2 id="gr-r-title"></h2>
        <p id="gr-r-question"></p>
        <div class="dual"><button id="gr-r-cancel">取消</button>
          <button id="gr-r-accept" disabled>确认执行</button></div>
      </div>
    </div>`;

  const now=()=>performance.now();
  let active=false,mode=-1,data=null,point=null,received=0;
  let state=null,stamp=0,review=null,message='',epoch=0,pollTimer,expiry,reader;
  let lastInfo='',changedAt='',receipt='',issued=0;
  const pending=new Set();
  const fresh=()=>state&&now()-stamp<1000;
  const usable=s=>s&&s.target==='real'&&typeof s.revision==='string'&&s.revision.length>0&&
    s.reasons&&typeof s.reasons==='object'&&typeof s.busy==='boolean'&&typeof s.message==='string';
  function sample(key,ttl){
    const v=data?.[key],lag=(now()-received)/1000;
    return data?.source==='ros2'&&v?.fresh===true&&Number.isFinite(v.age_s)&&v.age_s>=0&&
      lag+v.age_s<=ttl?v:null;
  }
  function angles(){
    const a=sample('arm',.5);
    if(a?.mode!=='hardware'||!Array.isArray(a.q)||a.q.length!==6||!a.q.every(Number.isFinite)||
      !Number.isFinite(a.status_age_s)||a.status_age_s<0||a.status_age_s+(now()-received)/1000>.5)return null;
    return a.q.map(q=>q*180/Math.PI);
  }
  function bit(){
    return fieldTrigger(data?.plc?.local===true,sample('plc',5),sample('plc_trigger',.55),sample('binding',2));
  }
  const isStop=action=>action.endsWith('_stop');
  function reason(action){
    if(!active||!fresh())return '控制状态过期或服务未连接';
    const blocked=state.reasons[action];
    if(typeof blocked!=='string')return '控制接口尚未接入';
    if(blocked)return blocked;
    if(isStop(action))return pending.has(action)?'正在请求停止':'';
    if(pending.size)return '正在等待指令应答';
    const job=Object.hasOwn(visionJobs,action);
    if(job&&!point)return '请先选择有效的现场识别点';
    if((action==='arm'||job)&&!angles())return '等待有效的六轴反馈';
    if(action!=='arm'){
      if(data?.plc?.local)return '当前 PLC 连接只提供反馈，需现场控制桥。';
      if(sample('plc',5)?.status!=='CONNECTED')return '等待 PLC 通信';
    }
    if(Object.hasOwn(gun,action)||job){
      if(!['trigger_only','hardware'].includes(sample('binding',2)?.mode))return '等待现场绑扎控制桥';
      if(bit()!==false)return '请核对 M62.0 低电平及设备状态';
    }
    return '';
  }
  function button(node,action,page){
    const why=reason(action);
    node.disabled=!!why||(!isStop(action)&&!!review)||(page!==undefined&&mode!==page);
    node.title=why;
  }
  function showHint(k,msg){
    text(k,msg);el(k).title=msg;
  }
  function display(){
    if(!active)return;
    if(review&&(reason(review.action)||review.revision!==state.revision||now()>review.until||
         (review.point&&review.point!==pointKey(point)))){
      review=null;message='条件已变化或确认超时，请重新核对。';
    }
    ['base','tie','arm'].forEach((k,i)=>el(k).hidden=mode!==i);
    const frozen=!!review||pending.size>0;
    for(const [key,[,,max]] of Object.entries(inputs)){
      const n=el(key);
      n.disabled=frozen;
      if(key.endsWith('Speed')){
        const slider=el(key+'-range');
        slider.disabled=frozen;
        slider.style.setProperty('--progress',(Number(slider.value)-1)/(max-1)*100+'%');
      }
    }
    for(const k in directions){
      const lateral=k==='left'||k==='right';
      const amount=el(lateral?'bars':'distance'),speed=el(lateral?'latSpeed':'longSpeed');
      text(k+'-setting',amount.validity.valid&&speed.validity.valid?
        amount.value+(lateral?' 根':' mm')+' · '+speed.value+' mm/s':'检查设置');
      button(el(k),'chassis',0);
    }
    text('plc',sample('plc',5)?.status==='CONNECTED'?'PLC 已连接':'PLC 未连接');
    button(el('chassis_stop'),'chassis_stop',0);
    if(driveStop){
      button(driveStop,'chassis_stop');
      driveStop.hidden=driveStop.disabled;
    }
    const executing=!!(pending.size||state?.busy);
    onExecuting?.(executing);
    if(executing)get('devices').disabled=true;
    else get('devices').disabled=get('ros').disabled;
    showHint('base-hint',reason('chassis')||'每次确认执行一步。等待实机返回本次移动结果。');
    const q=angles();
    for(let j=1;j<=6;j++){
      const output=el('j'+j);
      text('j'+j,q?q[j-1].toFixed(2)+'°':'—');
      if(q){
        const [lo,hi]=studioK.limits[j-1],v=q[j-1]*Math.PI/180;
        output.style.setProperty('--position',Math.min(100,Math.max(0,100*(v-lo)/(hi-lo)))+'%');
      }else output.style.removeProperty('--position');
      button(el('minus'+j),'arm',2);
      button(el('plus'+j),'arm',2);
    }
    el('step').disabled=frozen;
    text('arm-source',q?'实测关节角':'等待关节反馈');
    showHint('arm-hint',reason('arm')||'关节按选定角度移动一次。长按不会连续运动。');
    button(stop,'arm_stop');
    el('vision').disabled=frozen||mode!==1||!vision;
    text('target',point?(point.label||'交点 '+point.id)+' · Base':'尚未选择交点');
    text('xyz',point?xyz(point):'从 D435i 双目识别结果中选择未绑扎点');
    for(const k of [...Object.keys(gun),'single','auto','auto_stop'])button(el(k),k,1);
    const level=bit();
    el('bit').dataset.high=String(level===true);
    text('bit',level===null?'未知':level?'1 · 已置位':'0 · 低电平');
    showHint('task-hint',reason('single')||reason('auto')||'执行前核对所选目标与现场状态。');
    const phase=sample('binding',2)?.phase;
    const next=phase==='FAULT'?'acknowledge':phase==='UNCONFIRMED'?'confirm':
      sample('binding',2)?.needs_initial_check?'initialize':'trigger';
    showHint('gun-hint',reason(next)||'触发位回落后仍需人工核对绑扎结果。');
    el('review').hidden=!review;
    el('accept').disabled=!review;
    const info=message||(pending.size?'已提交请求，等待应答…':!fresh()?'正在获取实机控制状态…':
      state.message||receipt||(state.busy?'设备执行中':'发出动作前需确认，停止指令除外'));
    if(info!==lastInfo){
      lastInfo=info;
      changedAt=new Date().toTimeString().slice(0,8);
    }
    text('status',changedAt+'　'+info);
    el('status').title=info;
    el('status').dataset.error=String(!!message);
  }
  const xyz=p=>p.base_tcp_mm.map((x,i)=>'XYZ'[i]+' '+x.toFixed(1)).join('  ')+' mm';
  const pointKey=p=>p&&JSON.stringify([p.id,p.base_tcp_mm]);
  function abandon(){
    review=null;
    el('review').hidden=true;
    el('accept').disabled=true;
  }
  function ask(action,args,title,question){
    if(review||reason(action)||document.hidden)return;
    message='';
    review={action,args,revision:state.revision,until:now()+10000,
      point:Object.hasOwn(visionJobs,action)?pointKey(point):null};
    text('title',title);text('question',question);
    display();
    el('cancel').focus();
  }
  // Only GET is polled. POST is always a single explicit action, never retried.
  async function poll(){
    clearTimeout(pollTimer);
    reader?.abort();
    if(!active)return;
    const ctrl=reader=new AbortController(),at=now();
    const timer=setTimeout(()=>ctrl.abort(),950);
    try{
      const r=await fetch('/api/real',{cache:'no-store',redirect:'error',signal:ctrl.signal});
      const value=await r.json();
      if(reader!==ctrl)return;
      if(!r.ok||!usable(value))throw Error();
      state=value;stamp=at;
    }catch{
      if(reader===ctrl)state=null;
    }finally{
      clearTimeout(timer);
      if(active&&reader===ctrl){
        display();
        pollTimer=setTimeout(poll,300);
      }
    }
  }
  async function post(action,args={}){
    if(reason(action)||(!isStop(action)&&document.hidden))return;
    const seq=epoch,order=++issued,at=now(),controller=new AbortController();
    let validReply=false;
    const body={target:'real',revision:state.revision,action,operator_confirmed:true,...args};
    const timer=setTimeout(()=>controller.abort(),4500);
    abandon();message=receipt='';pending.add(action);display();
    try{
      const r=await fetch('/api/real',{method:'POST',cache:'no-store',redirect:'error',signal:controller.signal,
        headers:{'Content-Type':'application/json','X-Studio-Request':'real'},body:JSON.stringify(body)});
      const value=await r.json();
      if(seq!==epoch||order!==issued)return;
      if(!r.ok)message=value?.error||'本次请求被拒绝，请核对设备状态。';
      else if(!usable(value))throw Error();
      else{
        receipt=value.message||'请求已受理，请核对现场反馈。';
        if(now()-at<1000&&stamp<=at){
          state=value;stamp=at;validReply=true;
        }
      }
    }catch{
      if(seq===epoch&&order===issued)message='未收到有效应答，执行结果未知。请检查现场，未自动重发。';
    }finally{
      clearTimeout(timer);pending.delete(action);
      if(active){
        // Never enable the next movement on a pre-submit revision.
        if(order===issued&&!validReply&&stamp<=at)state=null;
        display();await poll();
      }
    }
  }
  function click(node,fn){
    node.onclick=e=>{if(active&&!node.disabled&&!(e.detail>1))return fn()};
  }
  for(const key in inputs){
    if(!key.endsWith('Speed')){el(key).oninput=display;continue}
    const slider=el(key+'-range'),n=el(key);
    slider.oninput=()=>{n.value=slider.value;display()};
    n.oninput=()=>{if(n.validity.valid)slider.value=n.value;display()};
  }
  for(const direction in directions)click(el(direction),()=>{
    const lateral=direction==='left'||direction==='right';
    const n=el(lateral?'bars':'distance'),rate=el(lateral?'latSpeed':'longSpeed');
    if(!n.reportValidity()||!rate.reportValidity())return;
    const amount=n.valueAsNumber,speed=rate.valueAsNumber;
    ask('chassis',{direction,amount,speed},directions[direction].slice(1),
      amount+(lateral?' 根':' mm')+' · '+speed+' mm/s。已确认底盘停稳、机械臂收妥且路径畅通。');
  });
  for(let joint=1;joint<=6;joint++)for(const sign of [-1,1]){
    click(el((sign>0?'plus':'minus')+joint),()=>{
      const delta_deg=Number(el('step').value)*sign;
      if(!steps.includes(Math.abs(delta_deg)))return;
      ask('arm',{joint,delta_deg},'J'+joint+' 关节点动',
        '单步 '+(sign>0?'+':'')+delta_deg+'°。已核对当前设备、运动方向及周边空间。');
    });
  }
  for(const [key,[title,question]] of Object.entries(gun)){
    click(el(key),()=>ask(key,{},'绑扎枪 · '+title,question));
  }
  for(const [key,title] of Object.entries(visionJobs))click(el(key),()=>{
    if(point)ask(key,{point_id:point.id},title,
      (point.label||'交点 '+point.id)+' · Base\n'+xyz(point)+'\n已核对现场、目标位姿及作业区域。');
  });
  click(el('vision'),()=>vision());
  click(el('accept'),()=>{
    display();
    if(review)return post(review.action,review.args);
  });
  click(el('cancel'),()=>{abandon();display()});
  click(el('chassis_stop'),()=>post('chassis_stop'));
  click(el('auto_stop'),()=>post('auto_stop'));
  click(stop,()=>post('arm_stop'));
  if(driveStop)click(driveStop,()=>post('chassis_stop'));
  function preventRepeat(event){
    if(event.repeat&&['Enter',' '].includes(event.key))event.preventDefault();
    if(event.key==='Escape'&&review){event.preventDefault();abandon();display()}
  }
  panel.addEventListener('keydown',preventRepeat);
  stop.addEventListener('keydown',preventRepeat);
  window.addEventListener('blur',()=>{if(review){abandon();display()}});
  window.addEventListener('pagehide',()=>update(false));
  function update(enabled,page,telemetry,selection){
    if(active!==enabled||mode!==page)abandon();
    const start=enabled&&!active;
    if(!enabled&&active){
      onExecuting?.(false);
      epoch++;clearInterval(expiry);clearTimeout(pollTimer);
      reader?.abort();reader=null;
      state=null;message=receipt=lastInfo='';stop.disabled=true;
    }
    active=enabled;mode=page;panel.hidden=!active;
    if(!active)return;
    if(data!==telemetry)received=now();
    data=telemetry;
    point=selection&&(typeof selection.id==='string'&&selection.id.length||Number.isSafeInteger(selection.id))&&
      Array.isArray(selection.base_tcp_mm)&&selection.base_tcp_mm.length===3&&
      selection.base_tcp_mm.every(Number.isFinite)?selection:null;
    display();
    if(start){
      expiry=setInterval(display,120);
      return poll();
    }
  }
  stop.disabled=true;
  return {update};
};
