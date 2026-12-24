// Display-only pose. Never write a reference or held pose into telemetry or the simulator.
function armDisplay(home) {
  const reference=home.slice(),degrees=Math.PI/180;
  let lastGood=null;
  return {
    update(sample){
      const q=sample?.q;
      const usable=sample?.fresh===true&&sample.mode==='hardware'&&Array.isArray(q)&&
        q.length===6&&Array.from(q).every((v,i)=>Number.isFinite(v)&&
          v>=-(i===5?360:178)*degrees&&v<=(i===2?145:i===5?360:178)*degrees);
      if(usable)lastGood=q.slice();
      return {kind:usable?'live':lastGood?'held':'home',q:(lastGood||reference).slice()};
    }
  };
}

// Inputs are freshness-filtered except the ownership flag. A missing reading
// never hands a private monitor session over to another source.
function fieldTrigger(local,heartbeat,sample,binding) {
  if(heartbeat&&heartbeat.status!=='CONNECTED')return null;
  if(local)return heartbeat&&typeof sample?.trigger==='boolean'?sample.trigger:null;
  if(!['observe','hardware','trigger_only'].includes(binding?.mode)||
     binding.feedback_valid!==true||typeof binding.trigger!=='boolean')return null;
  return binding.trigger;
}

// The connection dialog only manages the four preset feedback drivers.
// It never receives simulator commands or target joint positions.
function devicePanel(get,put,served){
  const panel=get('device-panel'),keys=['arm','plc','camera','scan'];
  const names={arm:'机械臂',plc:'底盘 PLC',camera:'腕部相机',scan:'激光雷达'};
  let pending=false,timer,version=0,problem='',lastRows=null;
  function display(rows,message=''){
    const errors=[message],summary=get('device-summary');
    let count=0;
    for(const key of keys){
      const row=rows?.[key],state=get('state-'+key),b=get('link-'+key);
      const external=row?.external,disconnect=row?.owned;
      const action=disconnect?'disconnect':'connect';
      const text=external?'外部管理':row?.stopping?'断开中':disconnect?'断开':'连接';
      b.dataset.action=action;
      b.disabled=!row||pending||external||row.stopping;
      b.setAttribute('aria-label',text+names[key]);
      put('link-'+key,text);
      put('addr-'+key,row?.target||'—');
      put('state-'+key,!row?'—':row.stopping?'断开中':row.ready?(external?'外部反馈':'已连接'):
        external?'无有效反馈':row.error?'连接失败':disconnect?'等待反馈':'未连接');
      state.dataset.status=row?.ready?'ready':row?.error?'error':disconnect?'wait':'';
      if(row?.ready)count++;
      if(row?.error)errors.push(names[key]+' · '+row.error);
    }
    put('device-error',errors.filter(Boolean).join('\n'));
    get('device-error').hidden=!get('device-error').textContent;
    summary.textContent=rows?count+' / 4 有效反馈 · 关闭窗口后保留连接':
      !served?'直接打开文件仅支持离线仿真':message?'Studio 服务不可用':'正在读取设备状态…';
  }
  async function sync(key,action){
    if(!panel.open||!served||pending)return;
    clearTimeout(timer);
    const id=++version, abort=new AbortController();
    const probing=key==='camera'&&action==='connect';
    const alarm=setTimeout(()=>abort.abort(),probing?23000:3000);
    const options={cache:'no-store',signal:abort.signal};
    if(key){
      pending=true;problem='';
      for(const k of keys)get('link-'+k).disabled=true;
      put('state-'+key,probing?'正在读取相机参数':action==='connect'?'正在连接':'正在断开');
      options.method='POST';
      options.headers={'Content-Type':'application/json','X-Studio-Request':'devices'};
      options.body=JSON.stringify({device:key,action});
    }
    try{
      const r=await fetch('/api/devices',options),data=await r.json();
      if(id!==version)return;
      if(!r.ok){
        if(key&&r.status===409){
          problem=names[key]+' · '+data.error;
          pending=false;display(lastRows,problem);return;
        }
        throw new Error();
      }
      if(!keys.every(k=>data[k]&&typeof data[k].ready==='boolean'))throw new Error();
      pending=false;lastRows=data;display(data,problem);
    }catch{
      if(id===version)display(null,'无法读取连接状态，请检查 目标主机上的 Studio 服务。');
    }finally{
      clearTimeout(alarm);
      if(key)pending=false;
      if(panel.open&&(id===version||key))timer=setTimeout(()=>sync(),key?150:750);
    }
  }
  for(const key of keys){
    const b=get('link-'+key);
    b.onclick=event=>{if(event.detail<2&&!b.disabled)sync(key,b.dataset.action)};
  }
  get('device-close').onclick=get('device-done').onclick=()=>panel.close();
  // A queued close event may arrive after the dialog was reopened.
  panel.onclose=()=>{if(!panel.open){version++;clearTimeout(timer)}};
  return ()=>{
    problem='';
    display(null,served?'':'请通过 http://127.0.0.1:8765/ 打开主机上的 Studio。');
    panel.showModal();
    sync();
  };
}

async function readWristJpeg(response,cam){
  if(response.headers.get('X-Frame-Seq')!==String(cam.seq)||
     response.headers.get('X-ROS-Stamp-Ns')!==(cam.stamp_ns??null)){
    throw new Error('Camera frame mismatch');
  }
  return response.blob();
}

function studioMonitor(get, put, redraw) {
  const served=['http:','https:'].includes(location.protocol)&&document.documentElement?.dataset?.offline!=='true';
  const image=get('image'), angles=[],signals=[];
  const ttl={camera:1,scan:1,pose:1,arm:.5,binding:2,plc:5,plc_trigger:.55,map:8};
  const phases={IDLE:'空闲',WAIT_BUSY:'等待响应',BUSY:'执行中',SUCCEEDED:'程序完成',FAULT:'故障',UNCONFIRMED:'待人工核验',OPERATOR_CONFIRMED:'人工已核验'};
  const sources=['机械臂','底盘定位','激光雷达','腕部彩色图','PLC 通信','绑扎状态','触发位 M62.0'];
  const visualArm=armDisplay(studioK.home);
  const state={active:false,primary:'model',mode:0,online:false,arm:null,visual:visualArm.update(null),
    pose:null,scan:null,camera:null,grid:null,range:3};
  let generation=0, timer, watchdog, last=null, stamp=0, map=null, frame=null;
  let imageBusy=false,mapBusy=false,imgURL=null,tracked=null;
  const now=()=>performance.now();
  function row(parent,key,icon){
    const el=document.createElement('div');
    const label=document.createElement('span');
    const v=document.createElement(parent==='angles'?'b':'strong');
    if(icon){
      const ns='http://www.w3.org/2000/svg',svg=document.createElementNS(ns,'svg'),use=document.createElementNS(ns,'use');
      svg.setAttribute('class','ic');svg.setAttribute('viewBox','0 0 24 24');
      svg.setAttribute('aria-hidden','true');use.setAttribute('href','#ic-'+icon);svg.append(use);label.append(svg);
    }
    label.append(key);el.className='signal';el.append(label,v);get(parent).appendChild(el);return v;
  }
  for(let i=0;i<6;i++)angles.push(row('angles','J'+(i+1)));
  const icons=['arm','aim','radar','camera','plc','tie','bit'];
  sources.forEach((title,i)=>signals.push(row('signals',title,icons[i])));
  function show(i,t,ok){
    signals[i].textContent=t;
    signals[i].className=ok?'on':'';
  }
  function hideFrame(){
    image.hidden=true;
    image.removeAttribute('src');
    delete image.dataset.seq;
    delete image.dataset.stampNs;
    if(imgURL)URL.revokeObjectURL(imgURL);
    imgURL=null;frame=null;
  }
  function fresh(key) {
    const v=last?.[key],elapsed=(now()-stamp)/1000;
    if(!v||!v.fresh||!Number.isFinite(v.age_s)||v.age_s<0||elapsed+v.age_s>ttl[key])return null;
    if(key==='arm'&&(v.mode!=='hardware'||!Number.isFinite(v.status_age_s)||v.status_age_s<0||
        v.status_age_s+elapsed>ttl.arm||!Array.isArray(v.q)||v.q.length!==6||!v.q.every(Number.isFinite)))return null;
    if(key==='pose'&&(!['map','odom'].includes(v.frame)||![v.x,v.y,v.yaw].every(Number.isFinite)))return null;
    return v;
  }
  function layout(){
    let side=0;
    for(const k of ['model','camview','mapview']){
      const view=get(k),secondary=state.active&&k!==state.primary;
      view.hidden=k!=='model'&&!state.active;
      view.classList.toggle('inset',secondary);
      view.classList.toggle('top-feed',secondary&&side++===0);
    }
    state.hasInset=false;
    get('model').parentElement.classList.toggle('live-stage',state.active);
    get('photo').hidden=get('scan').hidden=!state.active;
    get('photo').setAttribute('aria-pressed',String(state.primary==='camview'));
    get('scan').setAttribute('aria-pressed',String(state.primary==='mapview'));
  }
  function draw(){
    if(!state.active)return;
    const cam=state.camera,pose=state.pose,scan=state.scan;
    const cameraOK=cam&&frame&&!image.hidden;
    get('camempty').hidden=!!cameraOK;
    put('camempty',cam?'接收彩色图像中':'等待腕部彩色图像');
    get('mapempty').hidden=!!(scan||pose);
    put('mapempty','等待雷达扫描或定位');
    put('mapname',scan?(scan.raw?'原始扫描 · 未滤波':state.grid?'雷达 + 地图':'激光雷达'):'无扫描 · 等待数据');
    if(!get('mapview').hidden)drawRadar(get('radar'),scan,pose,state.grid,state.range,
      document.getElementById('grs2601').dataset.theme==='dark');
    const frameName=pose?pose.frame+' 系':'未定位';
    put('ylabel',frameName+' · m');put('xlabel',frameName+' · m');put('clabel','底盘朝向 · °');
    put('y',pose?pose.y.toFixed(3):'—');put('x',pose?pose.x.toFixed(3):'—');
    put('count',pose?(pose.yaw*180/Math.PI).toFixed(1):'—');
    put('caption',state.primary==='camview'?(last?.camera?.topic||'D435i · 未获取话题'):
      state.primary==='mapview'?(scan?'蓝色扫描点 · '+scan.points.length+' 点':'等待 /scan'):'三维模型 · '+(pose?pose.frame+' 定位':'底盘本体系'));
    put('tip',state.primary==='camview'?(cameraOK?frame.width+' × '+frame.height+' · #'+frame.seq:'无新帧'):
      state.primary==='mapview'?(pose?'绿色轨迹 · '+pose.frame:'仅局部坐标'):'拖动旋转 · 滚轮缩放 · Shift 拖动平移');
    redraw();
  }
  function display() {
    if(!state.active)return;
    const sample=fresh('arm'),pose=state.pose=fresh('pose'),scan=state.scan=fresh('scan'),cam=state.camera=fresh('camera');
    state.visual=visualArm.update(sample);
    const arm=state.arm=state.visual.kind==='live'?sample:null;
    const held=state.visual.kind==='held';
    layout();
    const plc=fresh('plc'),b=fresh('binding'),grid=fresh('map');
    const aged=v=>v&&({...v,age_s:v.age_s+(now()-stamp)/1000});
    state.telemetry=last?{source:'ros2',arm:aged(arm),plc:aged(plc)||{fresh:false,local:last.plc?.local},
      plc_trigger:aged(fresh('plc_trigger')),binding:aged(b),camera:aged(cam)}:null;
    state.onFeedback?.();
    const mock=b?.mode?.startsWith('mock');
    const cameraOK=cam&&frame&&now()-frame.stamp<1000;
    if(!cameraOK&&imgURL)hideFrame();
    state.grid=grid&&map&&grid.seq===map.seq&&pose?.frame===map.frame?map:null;
    const current=last?.arm;
    show(0,arm?'硬件反馈':held?'反馈中断':current?.mode==='mock'?'模拟源 · 未采用':current?.mode==='hardware'?'反馈无效或过期':'未连接',!!arm);
    show(1,pose?(pose.frame==='map'?'地图定位 · map':'里程估计 · odom'):'无定位',!!pose);
    show(2,scan?scan.points.length+' 点':'无扫描',!!scan);
    show(3,cameraOK?frame.width+' × '+frame.height:cam?'等待解码':'无图像',!!cameraOK);
    show(4,plc?({CONNECTED:'已连接',FAULT:'故障',DISCONNECTED:'断开'}[plc.status]||'未知'):'无心跳',plc?.status==='CONNECTED');
    const local=last?.plc?.local===true;
    const bit=fieldTrigger(local,plc,fresh('plc_trigger'),b),valid=bit!==null;
    const noResult=local||(b?.mode==='trigger_only'&&b.phase==='SUCCEEDED');
    const phase=b?(mock?'模拟源 · 未采用':phases[b.phase]||'未知'):'无反馈';
    show(5,noResult?'仅有触发位':phase,!noResult&&valid&&b.phase!=='FAULT');
    show(6,valid?(bit?'1 · 已置位':'0 · 低电平'):'未知',valid);
    signals[6].title=valid?(local?'来自 PLC 只读采样':'来自 ROS 绑扎反馈')+'，低电平不能证明绑扎完成':'没有有效的现场触发位读数';
    put('feedback-count',signals.filter(n=>n.classList.contains('on')).length+' / '+signals.length+' 路有效');
    angles.forEach((n,i)=>{
      n.textContent=arm?(arm.q[i]*180/Math.PI).toFixed(2)+'°':'—';
      const [min,max]=studioK.limits[i];
      n.parentElement.style.setProperty('--position',arm?(100*(arm.q[i]-min)/(max-min)).toFixed(2)+'%':'0%');
    });
    put('connection',state.online?'Studio 服务在线':'Studio 服务离线');
    get('connection').classList.toggle('on',state.online);
    const notice=!served?'当前为本地文件。请从 目标主机的 Studio 服务打开真机控制。':
      !state.online?(held?'服务中断，模型保留上次姿态。当前关节角未知。':'等待本机服务响应，模型显示 HOME 参考姿态。'):
      [scan?'仅叠加同坐标系地图。里程位置可能包含估计值。':'请检查 /scan 及雷达到底盘的坐标变换。',
       cam?'腕部视角随末端移动。触发位复位后仍需核验绑扎结果。':'等待 D435i 彩色话题，请核对驱动与话题配置。',
       arm?'六轴角度来自机械臂反馈，枪口和相机随法兰运动。':held?'反馈已中断。模型保留上次有效姿态，当前关节角未知。':'正在显示 HOME 参考姿态。收到有效六轴反馈后自动同步。'][state.mode];
    put('notice',notice);
    put('latest',state.online?'数据来自当前 ROS 域，需核实传感器与定位来源。':'控制服务未连接。');
    put('livehint',!served?'未启动 ROS 服务 · 直接打开文件仅支持离线操作':!state.online?'等待 127.0.0.1 的服务':
      '机械臂'+(arm?'同步':held?'反馈中断':'未连接')+' · 底盘'+(pose?'定位更新':'定位缺失')+' · 腕部'+(cameraOK?'图像更新':'无新图像')+' · 雷达'+(scan?'扫描更新':'无扫描'));
    put('records','现场反馈');
    draw();
  }
  async function request(path,format,timeout=850){
    const controller=new AbortController(),cancel=setTimeout(()=>controller.abort(),timeout);
    try{
      const response=await fetch(path,{method:'GET',cache:'no-store',mode:'same-origin',credentials:'omit',signal:controller.signal});
      if(!response.ok)throw new Error('No fresh data');
      return typeof format==='function'?await format(response):await response[format]();
    }finally{clearTimeout(cancel)}
  }
  async function getImage(cam,id){
    if(imageBusy||(frame?.seq===cam.seq&&frame?.stamp_ns===cam.stamp_ns))return;
    // Measure freshness from sample age at state polling, including download
    // and decode latency. A newer state must not extend this JPEG's lifetime.
    const t=stamp-cam.age_s*1000;imageBusy=true;let url;
    try{
      const jpeg=await request('/api/frame.jpg?seq='+cam.seq,r=>readWristJpeg(r,cam));
      if(id!==generation||jpeg.type!=='image/jpeg')return;
      url=URL.createObjectURL(jpeg);
      const tmp=new Image();tmp.src=url;
      await tmp.decode();
      if(id!==generation||!fresh('camera')||now()-t>=ttl.camera*1000)return;
      const old=imgURL;imgURL=url;url=null;image.src=imgURL;image.hidden=false;
      frame={...cam,stamp:t};
      image.dataset.seq=String(cam.seq);
      if(cam.stamp_ns!=null)image.dataset.stampNs=cam.stamp_ns;
      else delete image.dataset.stampNs;
      if(old)URL.revokeObjectURL(old);
      get('camempty').hidden=true;
    }catch{if(id===generation)hideFrame()}
    finally{if(url)URL.revokeObjectURL(url);if(id===generation)imageBusy=false}
  }
  async function getMap(meta,id){
    if(mapBusy||map?.seq===meta.seq)return;
    mapBusy=true;
    try{
      const value=await request('/api/map','json',3500);
      if(id===generation&&value.frame===meta.frame)map=value;
    }catch{if(id===generation)map=null}
    finally{if(id===generation)mapBusy=false}
  }
  async function poll(id) {
    if(!state.active||id!==generation||!served)return;
    const started=now();
    try{
      const data=await request('/api/state','json');
      if(id!==generation)return;
      if(data.source!=='ros2')throw new Error('Unexpected source');
      stamp=started;last=data;state.online=true;
      const cam=fresh('camera'),grid=fresh('map');
      if(cam)getImage(cam,id);
      if(grid)getMap(grid,id);
    }catch{
      if(id!==generation)return;
      state.online=false;last=null;map=null;hideFrame();
    }
    if(id===generation){
      display();
      timer=setTimeout(()=>poll(id),state.online?Math.max(15,80-(now()-started)):1100);
    }
  }
  function connect(active) {
    clearTimeout(timer);clearInterval(watchdog);generation++;
    state.telemetry=null;
    state.active=active;state.online=false;last=null;map=null;tracked=null;
    imageBusy=mapBusy=false;hideFrame();
    state.arm=state.pose=state.scan=state.camera=state.grid=null;
    state.primary='model';layout();
    if(!active)return;
    display();
    const id=generation;
    if(served){
      poll(id);
      watchdog=setInterval(()=>{
        if(id!==generation||!last)return;
        if(now()-stamp>1000){state.online=false;last=null;map=null;hideFrame()}
        if(!last||(frame&&now()-frame.stamp>=ttl.camera*1000)||
          Object.keys(ttl).some(k=>last[k]?.fresh&&!fresh(k)))display();
      },100);
    }
  }
  function view(primary) {
    if(primary!=='model'&&!state.active)return;
    state.primary=primary;layout();display();
  }
  function mode(n){
    state.mode=n;view(state.active?['mapview','camview','model'][n]:'model');
  }
  function relative(){
    const p=state.pose;
    if(!p){tracked=null;return [0,0,0]}
    if(!tracked||tracked.frame!==p.frame)tracked={frame:p.frame,x:p.x,y:p.y};
    // Let the body move through the viewport, then follow it without recenter jumps.
    const dx=p.x-tracked.x,dy=p.y-tracked.y,distance=Math.hypot(dx,dy);
    if(distance>.16){
      tracked.x=p.x-.16*dx/distance;
      tracked.y=p.y-.16*dy/distance;
    }
    return [1000*(p.x-tracked.x),1000*(p.y-tracked.y),p.yaw];
  }
  function zoom(factor) {state.range=factor===0?3:Math.min(30,Math.max(.5,state.range/factor));draw()}
  new ResizeObserver(()=>{if(state.active)draw()}).observe(get('radar'));
  return {state,served,connect,mode,view,zoom,draw,relative,devices:devicePanel(get,put,served)};
}
