'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
const source=readFileSync(join(__dirname,'../ui/vision.js'),'utf8');
const tick=()=>new Promise(resolve=>setImmediate(resolve));

// Isolate the same-page vision workflow from real cameras, transport and GPUs.
function studio(mode='sim',kind='rebarpose',callbacks={}){
  class Element{
    constructor(){
      this.children=[];this.dataset={};this.nextElementSibling={};this.style={setProperty(){}};
      this.classList={toggle(){}};this.textContent='';this.value='';
    }
    get valueAsNumber(){return Number(this.value)}
    get options(){return this.children}
    replaceChildren(){this.children=[];this.value='';this.textContent=''}
    add(node){if(!this.children.length)this.value=node.value;this.append(node)}
    append(node){this.children.push(node)}
    querySelector(){return new Element()}
    setAttribute(k,v){this[k]=v}
    toBlob(resolve){queueMicrotask(()=>resolve(new Blob(['image'],{type:'image/png'})))}
    showModal(){this.open=true}
    close(){this.open=false}
    getBoundingClientRect(){return {left:0,top:0,width:640,height:360}}
    scrollIntoView(){}
    click(){}
    getContext(){
      return new Proxy({canvas:this,measureText:()=>({width:10})},{get:(o,k)=>o[k]??(()=>{})});
    }
  }
  const elements={},host=new Element(),requests=[],saved=[];
  host.querySelector=selector=>elements[selector.slice(6)]??=new Element();
  for(const name of ['unit','reference'])host.querySelector('#gr-v-'+name);
  const png='data:image/png;base64,eA==';
  const detections=[
    {point_id:0,state:'bound',decision:'TIED'},
    {point_id:1,state:'unbound',decision:'REJECTED',reasons:['no depth']},
    {point_id:2,state:'unbound',decision:'AVAILABLE',camera_xyz_mm:[1,2,600],
     base_tcp_mm:[-600,5,14],rpy_deg:[180,0,0],rpy_rad:[Math.PI,0,0],R_B_G:[[1,0,0],[0,-1,0],[0,0,-1]]}
  ].map(d=>({...d,center:[5,10],box:[1,2,10,18],score:.9}));
  const reply={id:'builtin',mode:'stereo',tool:'G',frame:'Base',seq:42,width:1280,height:720,
    image:png,depth_image:png,depth_png:png,detections,elapsed_ms:1500,device:'cpu'};
  const files=['geometry.json','left_ir.png','rgb.png','right_ir.png'].map(name=>({name,size:4}));
  const status={active:'builtin',loaded:false,wrist:{ready:true,issues:[],reason:''},idle_timeout_s:300,models:[
    {id:'builtin',name:'Model',kind,confirmed:true,width:1280,height:720,names:['untied','tied'],conf:.5,iou:.45}
  ]};
  let poll;
  const api={
    window:{},location:{protocol:'http:'},AbortController,atob,Blob,clearTimeout,
    setTimeout:(fn,n)=>{if(n===10000||n===1500)poll=fn;return setTimeout(fn,n).unref()},
    URL:{createObjectURL(file){if(file.type?.startsWith('text/')||file.type==='application/json')saved.push(file);return file.name||''},
      revokeObjectURL(){}},
    document:{createElement(){return new Element()},addEventListener(name,handler){this[name]=handler}},
    Option:class{constructor(label,value){this.value=value}},
    Image:class{async decode(){const ir=this.src.includes('_ir');this.width=ir?640:1280;this.height=ir?480:720}},
    FileReader:class{readAsDataURL(file){this.result='data:;base64,'+btoa(file.name);this.onload()}},
    async fetch(url,options){
      if(url==='/api/frame.jpg')return {ok:false};
      if(url==='/api/vision')return {ok:true,json:async()=>structuredClone(status)};
      requests.push({url,...options});
      if(url==='/api/vision/model'){
        const {action,id}=JSON.parse(options.body);
        if(action==='activate')status.active=id;
        status.loaded=false;
        return {ok:true,json:async()=>structuredClone(status)};
      }
      status.loaded=true;
      const input=new URL(url,'http://localhost').searchParams.get('source');
      return {ok:true,json:async()=>({...reply,tool:input==='ros6'?(reply.liveTool||'Abc'):reply.tool,source:input})};
    }
  };
  runInNewContext(source,api);
  const page=api.window.studioVision(host,{notify(){},capture(){},openDevices(){},...callbacks});
  page.enter(mode);
  function choose(input){elements.source.value=input;elements.source.onchange()}
  function load(selected=files){elements.files.onchange({target:{files:selected}})}
  return {page,ui:elements,choose,load,reply,requests,saved,files,status,api,poll:()=>poll()};
}

test('manual release retains stereo results, enables export and reloads on demand',async()=>{
  const {ui,requests,saved,status,poll}=studio('ros');
  await tick();
  assert.match(ui.idle.textContent,/5 分钟.*自动释放.*自动加载/);
  assert.ok(ui.release.disabled);
  ui.once.onclick();await tick();
  assert.equal(ui.release.disabled,false);
  ui.depth.onclick();
  await ui.release.onclick();
  assert.deepEqual(JSON.parse(requests.at(-1).body),{action:'release',id:'builtin'});
  assert.equal(requests.at(-1).url,'/api/vision/model');
  assert.ok(ui.release.disabled&&!ui.csv.disabled&&!ui.json.disabled&&!ui.scale.hidden);
  assert.match(ui.meta.textContent,/未加载/);
  ui.csv.onclick();assert.equal(saved.length,1);
  ui.once.onclick();await tick();
  assert.equal(ui.release.disabled,false);
  status.loaded=false;
  await poll();
  assert.ok(ui.release.disabled&&!ui.csv.disabled);
  assert.equal(requests.length,3);
});

test('polling preserves drafts and observes other tabs without unloading a different model',async()=>{
  const {ui,status,poll,api,requests}=virtual({},'yolo');
  await tick();
  ui.conf.value='.71';ui.conf.oninput();
  status.loaded=true;
  api.document.hidden=true;await api.document.visibilitychange();
  assert.ok(ui.release.disabled);
  api.document.hidden=false;await api.document.visibilitychange();
  assert.equal(ui.release.disabled,false);
  await ui.release.onclick();
  assert.equal(ui.conf.value,'.71');
  assert.equal(ui.save.disabled,false);
  status.active='other';status.loaded=true;
  await poll();ui.release.onclick();
  assert.ok(ui.release.disabled&&!ui.reload.hidden);
  assert.equal(ui.conf.value,'.71');
  assert.equal(requests.length,1);
});

test('release is disabled while a single frame or continuous recognition is running',async()=>{
  const {ui,status,requests,page}=virtual({},'yolo');
  status.loaded=true;
  await tick();
  assert.equal(ui.release.disabled,false);
  ui.once.onclick();ui.release.onclick();
  assert.ok(ui.release.disabled);await tick();
  ui.continuous.onclick();ui.release.onclick();
  assert.ok(ui.release.disabled);
  await tick();  // Simulated frames are encoded asynchronously.
  assert.equal(requests.length,2);
  assert.ok(requests.every(r=>r.url.includes('/detect?')));
  page.leave();
});

test('scene files, Base pose, filtered CSV, raw depth and state reset',async()=>{
  const {ui,choose,load,reply,requests,saved,files}=studio();
  await tick();
  assert.deepEqual(ui.source.options.map(o=>o.value),['sim','scene','file']);
  choose('scene');
  load(files.slice(0,3));await tick();
  assert.ok(ui.once.disabled);
  assert.match(ui.info.textContent,/geometry.json/);
  load();await tick();assert.equal(ui.once.disabled,false);
  ui.once.onclick();await tick();
  assert.equal(requests.length,1);
  assert.equal(requests[0].headers['Content-Type'],'application/json');
  const body=JSON.parse(requests[0].body);
  for(const f of files)assert.equal(atob(body[f.name]),f.name);
  assert.equal(ui.count.textContent,1);
  assert.ok(ui.point.children.some(node=>node.textContent.includes('-600.000')));
  ui.rows.children[1].onclick();
  assert.equal(ui.point.children.at(-1).textContent,'位姿已筛除 · no depth');
  ui.depth.onclick();assert.equal(ui.scale.hidden,false);
  ui.csv.onclick();ui.json.onclick();
  const lines=(await saved[0].text()).split('\r\n');
  assert.equal(lines.length,2);
  assert.match(lines[1],/^2,Base,G,-600,5,14,180,0,0,/);
  const json=JSON.parse(await saved[1].text());
  assert.equal(json.detections.length,3);
  assert.equal(json.depth_png,undefined);
  assert.equal(json.depthMap,undefined);
  reply.frame='camera';
  ui.once.onclick();
  assert.ok(ui.csv.disabled&&ui.json.disabled);
  await tick();
  assert.match(ui.info.textContent,/坐标系/);
  assert.equal(ui.rows.children.length,1);
  choose('file');assert.ok(ui.depth.hidden&&ui.csv.hidden);
});

test('ROS defaults to a single no-body 6D request and discards late results on leave',async()=>{
  const {page,ui,requests}=studio('ros');
  await tick();
  assert.equal(ui.source.value,'ros6');
  assert.ok(ui.continuous.hidden&&ui.continuous.disabled);
  ui.once.onclick();page.leave();await tick();
  assert.equal(requests.length,1);
  assert.match(requests[0].url,/source=ros6/);
  assert.equal(requests[0].body,null);
  assert.ok(requests[0].signal.aborted);
  assert.equal(ui.rows.children.length,0);
});

test('a standalone detector is available offline and never offers live 2D',async()=>{
  const sim=virtual({},'yolo');
  await tick();
  assert.deepEqual(sim.ui.source.options.map(o=>o.value),['sim','file']);
  const {page,ui}=studio('ros','yolo');
  await tick();
  assert.deepEqual(ui.source.options.map(o=>o.value),['ros6']);
  assert.ok(ui.once.disabled&&ui.source.hidden&&ui.import.hidden);
  assert.match(ui.readiness.textContent,/RebarPose/);
  assert.ok(ui.depth.hidden&&ui.csv.hidden);
  page.leave();
});

const stereoBody=JSON.stringify({'rgb.png':'AQ==','left_ir.png':'Ag==','right_ir.png':'Aw==','geometry.json':'BA=='});
function virtual(callbacks={},kind='rebarpose'){
  const data=studio('sim',kind,{
    capture:()=>({image:{width:1280,height:720}}),
    simStereo:async()=>({frame:{capture:1},body:stereoBody}),
    simCalibration:()=>'虚拟相机',
    simCalibrate:()=>null,
    simExecute:()=>null,
    ...callbacks
  });
  if(kind!=='rebarpose')data.reply.mode='rgb';
  data.reply.detections[2].center=[330,240];
  return data;
}

test('sim6 submits one stereo packet and requires an explicit AVAILABLE selection with original 6D pose',async()=>{
  let current=1;
  const calls=[];
  const {ui,saved,requests,reply}=virtual({
    simStereo:async()=>({frame:{capture:current},body:stereoBody}),
    simExecute:async(frame,d)=>{calls.push([frame.capture,d.base_tcp_mm,d.R_B_G]);return '超出执行范围'}
  });
  await tick();
  assert.ok(!ui.calibration.hidden&&ui.execute.disabled);
  ui.once.onclick();current=2;await tick();
  assert.equal(ui.source.value,'sim');
  assert.ok(ui.execute.disabled&&!ui.depth.disabled&&!ui.csv.disabled);
  assert.equal(requests.length,1);
  assert.equal(requests[0].url,'/api/vision/detect?source=sim6&id=builtin');
  assert.equal(requests[0].headers['Content-Type'],'application/json');
  assert.equal(requests[0].body,stereoBody);
  assert.equal(ui.rows.children[2].children[2].textContent,'-600.00,  5.00,  14.00');
  ui.rows.children[0].onclick();ui.execute.onclick();
  assert.ok(ui.execute.disabled);
  ui.rows.children[1].onclick();ui.execute.onclick();
  assert.ok(ui.execute.disabled);assert.match(ui.point.children.at(-1).textContent,/no depth/);
  assert.equal(calls.length,0);
  ui.depth.onclick();
  ui.view.onclick({clientX:165,clientY:120});
  assert.match(ui.location.textContent,/Base.*X -600.00.*Y 5.00.*Z 14.00/);
  assert.ok(ui.point.children.some(node=>node.textContent==='180.000,  0.000,  0.000'));
  assert.ok(!ui.execute.disabled);
  ui.execute.onclick();ui.execute.onclick();ui.rows.children[2].onclick();
  assert.ok(ui.execute.disabled);
  await tick();
  assert.deepEqual(calls,[[1,[-600,5,14],reply.detections[2].R_B_G]]);
  assert.equal(ui.info.textContent,'超出执行范围');
  ui.json.onclick();
  const json=JSON.parse(await saved[0].text());
  assert.deepEqual(json.detections[2].base_tcp_mm,[-600,5,14]);
  assert.equal(json.detections[0].base_tcp_mm,undefined);
  assert.ok(!('simFrame' in json));
});

test('calibration accepts explicit units and directions, drops stale detections, and hides for other sources',async()=>{
  const calls=[];
  const {ui,choose}=virtual({simCalibrate(...args){calls.push(args);return args[0]==='bad'?'无效矩阵':null}},'rebarpose');
  await tick();ui.once.onclick();await tick();
  ui.rows.children[2].onclick();assert.ok(!ui.execute.disabled);
  ui.calibration.onclick();ui.apply.onclick();
  assert.ok(ui.handeye.open&&!calls.length);
  ui.reference.value='T_G_C';ui.unit.value='m';
  ui.matrix.value='bad';ui.apply.onclick();
  assert.ok(ui.handeye.open);assert.equal(ui.matrixInfo.textContent,'无效矩阵');
  const text='[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]';
  await ui.matrixFile.onchange({target:{files:[{name:'matrix.json',size:53,text:async()=>text}]}});
  ui.apply.onclick();
  assert.deepEqual(calls.at(-1),[text,'T_G_C','m']);
  assert.ok(!ui.handeye.open&&ui.execute.disabled&&ui.json.disabled);
  ui.calibration.onclick();ui.default.onclick();
  assert.equal(calls.at(-1)[0],'');
  choose('file');
  assert.ok(ui.target.hidden&&ui.calibration.hidden);
  choose('scene');
  assert.ok(ui.target.hidden&&ui.calibration.hidden);
});

test('invalid pose or mismatched response cannot execute and never falls back to RGB',async()=>{
  const {ui,reply,requests}=virtual();
  await tick();
  reply.mode='rgb';ui.once.onclick();await tick();
  assert.ok(ui.execute.disabled&&ui.json.disabled);
  reply.mode='stereo';
  reply.width=320;ui.once.onclick();await tick();
  assert.ok(ui.execute.disabled&&ui.json.disabled);
  assert.match(ui.info.textContent,/尺寸/);
  reply.width=1280;reply.detections[2].R_B_G=null;ui.once.onclick();await tick();
  assert.ok(ui.execute.disabled&&ui.json.disabled);
  assert.match(ui.info.textContent,/位姿数据/);
  assert.equal(requests.length,3);assert.ok(requests.every(r=>r.url.includes('source=sim6&')));
});

test('virtual RGB from a custom 2D model cannot execute or request stereo',async()=>{
  const {ui,requests}=virtual({simStereo(){throw Error('not stereo')}},'yolo');
  await tick();
  assert.match(ui.about.textContent,/二维检测.*无 6D/);
  ui.once.onclick();await tick();ui.rows.children[2].onclick();
  assert.ok(ui.target.hidden&&ui.calibration.hidden&&ui.depth.hidden&&ui.execute.disabled);
  assert.equal(requests[0].url,'/api/vision/detect?source=sim&id=builtin');
  assert.equal(requests[0].headers['Content-Type'],'image/png');
});

test('missing or cancelled stereo capture never submits a preview in place of a stereo packet',async()=>{
  const missing=virtual({simStereo:null});
  await tick();missing.ui.once.onclick();await tick();
  assert.equal(missing.requests.length,0);assert.match(missing.ui.info.textContent,/仿真双目/);
  let finish,received;
  const {ui,choose,requests}=virtual({simStereo:signal=>{received=signal;return new Promise(resolve=>{finish=resolve})}});
  await tick();ui.once.onclick();
  choose('file');assert.ok(received.aborted);
  finish({frame:{},body:stereoBody});await tick();
  assert.ok(ui.target.hidden&&ui.execute.disabled&&ui.json.disabled);
  assert.equal(requests.length,0);
});

test('leaving vision aborts pending IK and ROS mode cannot run a simulation',async()=>{
  let finish,received;
  const {ui,page}=virtual({simExecute:(frame,d,signal)=>{received=signal;return new Promise(resolve=>{finish=resolve})}});
  await tick();ui.once.onclick();await tick();
  ui.rows.children[2].onclick();const task=ui.execute.onclick();
  assert.ok(!received.aborted);
  page.enter('ros');assert.ok(received.aborted);
  finish('过期结果');await task;await tick();
  assert.ok(ui.target.hidden&&ui.calibration.hidden&&ui.execute.disabled);
  assert.notEqual(ui.info.textContent,'过期结果');
});

test('verified virtual results and explicit selection share identity with the single-point panel',async()=>{
  const frame={capture:4},published=[],selections=[],executions=[];
  let clears=0;
  const {page,ui,reply}=virtual({
    simStereo:async()=>({frame,body:stereoBody}),
    simResults:(f,list)=>published.push({f,list}),
    simSelect:d=>selections.push(d),
    simClear:()=>clears++,
    simExecute:(f,d)=>{executions.push({f,d});return '超出执行范围'}
  });
  await tick();ui.once.onclick();await tick();
  assert.equal(published.length,1);
  assert.equal(published[0].f,frame);
  assert.equal(published[0].list[2],reply.detections[2]);
  assert.match(ui.info.textContent,/单点绑扎/);
  assert.deepEqual(selections,[]);assert.deepEqual(executions,[]);
  ui.rows.children[2].onclick();
  assert.equal(selections[0],published[0].list[2]);
  ui.rows.children[2].onclick();ui.rows.children[0].onclick();ui.rows.children[1].onclick();
  assert.deepEqual(selections.slice(1),[null,null,null]);
  ui.view.onclick({clientX:165,clientY:120});
  await ui.execute.onclick();
  assert.equal(executions[0].d,selections.at(-1));
  assert.equal(executions[0].f,frame);
  assert.equal(published.length,1);
  page.leave();assert.equal(clears,0);
  await page.enterSimulation();assert.equal(clears,1);
  assert.equal(published.length,1);
});

test('stale or invalid simulation frames are cleared without sharing local or live results',async()=>{
  const events=[];
  const {page,ui,reply,choose,load,status,poll}=virtual({
    simResults:()=>events.push('publish'),simClear:()=>events.push('clear'),simSelect:()=>events.push('select')
  });
  const once=async()=>{ui.once.onclick();await tick()};
  await tick();await once();
  ui.clear.onclick();assert.deepEqual(events,['publish','clear']);
  await once();reply.frame='wrong';
  ui.once.onclick();assert.equal(events.at(-1),'clear');
  await tick();assert.deepEqual(events,['publish','clear','publish','clear']);
  reply.frame='Base';await once();ui.calibration.onclick();ui.default.onclick();
  assert.equal(events.at(-1),'clear');
  await once();ui.choose.onclick();assert.equal(events.at(-1),'clear');
  await once();choose('scene');assert.equal(events.at(-1),'clear');
  events.length=0;
  load();await tick();await once();ui.rows.children[2].onclick();
  await page.enter('ros');await once();ui.rows.children[2].onclick();
  assert.deepEqual(events,[]);
  await page.enterSimulation();await once();
  status.active='other';await poll();ui.rows.children[2].onclick();
  assert.deepEqual(events,['publish','clear']);assert.ok(ui.execute.disabled);
});

test('the single-point shortcut chooses built-in sim6 without uploading, detecting or executing',async()=>{
  const calls=[];
  const {ui,page,status,requests,choose}=virtual({simStereo:()=>calls.push('capture'),simExecute:()=>calls.push('execute')});
  await tick();
  status.models.push({...status.models[0],id:'custom',name:'My detector',kind:'yolo'});
  status.active='custom';await page.enter('sim');choose('file');page.leave();
  await page.enterSimulation();
  assert.equal(ui.source.value,'sim');assert.equal(ui.model.value,'builtin');
  assert.ok(ui.execute.disabled&&!ui.target.hidden);
  assert.equal(requests.length,1);assert.equal(requests[0].url,'/api/vision/model');
  assert.deepEqual(JSON.parse(requests[0].body),{action:'activate',id:'builtin'});
  assert.equal(status.models.length,2);
  page.leave();await page.enterSimulation();assert.equal(requests.length,1);
  status.models.shift();status.active='custom';
  page.leave();await page.enterSimulation();
  assert.match(ui.info.textContent,/RebarPose/);
  assert.equal(ui.model.value,'custom');assert.ok(ui.target.hidden&&ui.execute.disabled);
  assert.equal(requests.length,1);assert.deepEqual(calls,[]);
});

test('physical review accepts only an available wrist stereo result, never calls simulation',async()=>{
  const chosen=[];
  const {ui,status,poll,requests}=studio('ros','rebarpose',{
    realSelect:p=>chosen.push(p),simExecute:()=>assert.fail('unexpected motion')
  });
  await tick();ui.once.onclick();await tick();
  assert.equal(ui.target.hidden,false);
  for(const i of [0,1]){
    ui.rows.children[i].onclick();
    assert.ok(ui.execute.disabled);
    ui.execute.onclick();
  }
  ui.rows.children[2].onclick();
  assert.equal(ui.execute.disabled,false);
  ui.execute.onclick();
  assert.equal(chosen.length,1);
  assert.equal(chosen[0].id,'42-2');
  assert.deepEqual([...chosen[0].base_tcp_mm],[-600,5,14]);
  status.wrist={ready:false,reason:'请连接相机'};
  await poll();
  assert.ok(ui.execute.disabled);
  status.wrist={ready:true};await poll();
  assert.ok(ui.execute.disabled);
  ui.execute.onclick();
  assert.equal(chosen.length,1);
  assert.equal(requests.length,1);
});

test('unverified local hand-eye is explicit in simulation and blocks live 6D only',async()=>{
  const site={reference:'T_F_C',unit:'m',ready:false,reason:'现场标定待核验',
    matrix:[[1,0,0,.04],[0,1,0,.01],[0,0,1,.02],[0,0,0,1]]};
  const calls=[];
  const {ui,status,page,choose,requests}=virtual({simCalibrate(...args){calls.push(args)}});
  status.handeye=site;
  await tick();
  ui.calibration.onclick();
  assert.equal(ui.siteMatrix.hidden,false);
  ui.siteMatrix.onclick();
  assert.equal(calls.length,0);
  assert.deepEqual(JSON.parse(ui.matrix.value),{T_F_C:site.matrix,unit:'m'});
  ui.apply.onclick();
  assert.deepEqual(calls[0].slice(1),['T_F_C','m']);
  assert.equal(requests.length,0);
  page.enter('ros');await tick();
  assert.match(ui.about.textContent,/T_F_C.*法兰.*待核验/);
  assert.ok(ui.once.disabled&&ui.calibration.hidden);
  assert.match(ui.info.textContent,/现场标定待核验/);
  choose('ros');ui.once.onclick();await tick();
  assert.ok(ui.once.disabled);assert.equal(requests.length,0);
  page.enter('sim');delete status.handeye;await tick();
  ui.calibration.onclick();assert.ok(ui.siteMatrix.hidden);
});

function withComponents(context=virtual()){
  const {status,api}=context;
  status.revision='bundle-1';
  status.components=['two_class','single_class','local_conv','foundationstereo'].map((key,i)=>({
    key,name:key+'.onnx',label:['找交点并初判','仅找交点','绑扎状态判定','双目深度'][i],
    size:10000,max_bytes:2**31,contract:'ONNX / Float32',custom:false
  }));
  const fetch=api.fetch;
  const changes=[];
  api.fetch=async(url,options)=>{
    if(url.startsWith('/api/vision/component')){
      changes.push({url,...options});
      const params=new URL(url,'http://localhost').searchParams;
      const reset=!params.has('key');
      const key=reset?JSON.parse(options.body).key:params.get('key');
      const component=status.components.find(c=>c.key===key);
      component.custom=!reset;
      component.name=reset?key+'.onnx':params.get('name');
      status.revision='bundle-'+(1+changes.length);
      return {ok:true,json:async()=>structuredClone(status)};
    }
    if(url==='/api/vision/model'&&JSON.parse(options.body).action==='prepare'){
      changes.push({url,...options});
      status.prepared=status.loaded=true;
      return {ok:true,json:async()=>structuredClone(status)};
    }
    return fetch(url,options);
  };
  return {...context,changes};
}

test('each weight has a scoped picker and confirmed binary upload or restore',async()=>{
  const {ui,changes}=withComponents();
  await tick();
  assert.deepEqual(ui.components.children.map(b=>b.children[1].textContent),
    ['two_class.onnx','single_class.onnx','local_conv.onnx','foundationstereo.onnx']);
  ui.components.children[3].onclick();
  assert.ok(ui.weight.open&&ui.resetWeight.disabled&&ui.acceptWeight.disabled);
  assert.match(ui.weightContract.textContent,/Float32/);
  const select=file=>ui.weightFile.onchange({target:{files:[file]}});
  for(const file of [{name:'bad.pt',size:10},{name:'empty.onnx',size:0},{name:'big.onnx',size:2**31+1}]){
    select(file);
    assert.ok(ui.acceptWeight.disabled);
  }
  const file={name:'立体 & depth.onnx',size:1700000000,arrayBuffer(){throw Error('no buffering')}};
  select(file);
  assert.ok(!ui.acceptWeight.disabled&&!changes.length);
  const task=ui.acceptWeight.onclick();
  assert.ok(ui.once.disabled);
  assert.match(ui.info.textContent,/已用/);
  await task;
  assert.equal(changes[0].url,'/api/vision/component?key=foundationstereo&revision=bundle-1&name='+encodeURIComponent(file.name));
  assert.equal(changes[0].headers['Content-Type'],'application/octet-stream');
  assert.equal(changes[0].headers['X-Studio-Request'],'vision');
  assert.strictEqual(changes[0].body,file);
  assert.equal(ui.components.children[3].children[1].textContent,file.name);
  ui.components.children[3].onclick();
  assert.equal(ui.resetWeight.disabled,false);
  ui.resetWeight.onclick();ui.cancelWeight.onclick();
  assert.equal(changes.length,1);
  ui.components.children[3].onclick();ui.resetWeight.onclick();
  await ui.acceptWeight.onclick();
  assert.deepEqual(JSON.parse(changes[1].body),{action:'reset',key:'foundationstereo',revision:'bundle-2'});
  assert.equal(ui.components.children[3].children[1].textContent,'foundationstereo.onnx');
});

test('preload, timings and external revision changes invalidate virtual results and stale edits',async()=>{
  let clears=0;
  const {ui,changes,poll,requests,reply,status}=withComponents(virtual({simClear:()=>clears++}));
  await tick();
  assert.ok(!ui.prepare.hidden&&!ui.prepare.disabled);
  await ui.prepare.onclick();
  assert.deepEqual(JSON.parse(changes[0].body),{action:'prepare',id:'builtin',revision:'bundle-1'});
  assert.ok(ui.prepare.disabled&&!ui.release.disabled);
  reply.timings_ms={startup:0,detect:45,stereo:1200,geometry:35,total:1280};
  ui.once.onclick();await tick();
  assert.match(requests[0].url,/&revision=bundle-1$/);
  assert.match(ui.timing.textContent,/启动 0 ms.*检测 45 ms.*双目深度 1.20 s.*位姿 35 ms.*合计 1.28 s/);
  ui.rows.children[2].onclick();
  assert.equal(ui.execute.disabled,false);
  ui.components.children[1].onclick();
  status.revision='bundle-2';
  status.components[1].name='revision2.onnx';
  await poll();
  assert.ok(!ui.weight.open&&ui.execute.disabled&&ui.csv.disabled&&ui.timing.hidden);
  assert.equal(clears,1);
  assert.equal(ui.components.children[1].children[1].textContent,'revision2.onnx');
});

test('live weights are read-only and old inference responses cannot enable point selection',async()=>{
  const {ui,reply,changes}=withComponents(studio('ros'));
  await tick();
  assert.equal(ui.components.children.length,4);
  assert.ok(ui.components.children.every(c=>c.disabled));
  ui.components.children[0].onclick();
  assert.ok(!ui.weight.open&&!changes.length);
  reply.revision='stale';
  ui.once.onclick();await tick();
  assert.ok(ui.json.disabled&&ui.execute.disabled&&!ui.reload.hidden);
  assert.match(ui.info.textContent,/权重已变化/);
});

test('a busy 409 allows retry, a stale 409 requires a reload before recognition',async()=>{
  const {ui,api,status}=withComponents();
  await tick();
  const fetch=api.fetch;
  api.fetch=(url,options)=>url.includes('/detect?')?
    Promise.resolve({ok:false,status:409,json:async()=>({error:'请稍后重试'})}):fetch(url,options);
  ui.once.onclick();await tick();
  assert.ok(ui.reload.hidden&&!ui.once.disabled);
  status.revision='changed';
  ui.once.onclick();await tick();
  assert.ok(!ui.reload.hidden&&ui.once.disabled&&ui.execute.disabled);
  await ui.reload.onclick();
  assert.ok(ui.reload.hidden&&!ui.once.disabled);
});

test('one D435i source waits for fresh IR and arm, never POSTs an RGB preview',async()=>{
  const {ui,status,poll,requests,reply,choose}=studio('ros');
  status.wrist={ready:false,reason:'等待更新左红外图',issues:['等待更新左红外图']};
  await tick();
  assert.ok(ui.source.hidden&&!ui.camera.hidden&&ui.model.hidden&&ui.import.hidden);
  assert.deepEqual(ui.source.options.map(o=>o.value),['ros6']);
  assert.match(ui.info.textContent,/左红外/);
  ui.once.onclick();await tick();assert.equal(requests.length,0);
  status.wrist={ready:true,reason:'',issues:[]};
  await poll();assert.equal(ui.once.disabled,false);
  assert.match(ui.info.textContent,/同步采集/);
  choose('ros');ui.once.onclick();await tick();
  assert.ok(!ui.depth.disabled&&!ui.csv.disabled);
  assert.ok(requests[0].url.includes('source=ros6&'));
  assert.equal(requests[0].body,null);
  reply.liveTool='G';ui.once.onclick();await tick();
  assert.match(ui.info.textContent,/坐标系/);
  assert.ok(ui.depth.disabled&&ui.csv.disabled);
  reply.liveTool='Abc';reply.mode='rgb';ui.once.onclick();await tick();
  assert.match(ui.info.textContent,/模式/);
  assert.equal(requests.length,3);
  delete status.wrist;await poll();
  assert.ok(ui.once.disabled);
});

test('entering live vision resolves RebarPose even after an offline standalone detector',async()=>{
  const {ui,page,status,requests}=virtual({},'yolo');
  await tick();
  status.models.push({...status.models[0],id:'rebar',kind:'rebarpose'});
  await page.enter('ros');
  assert.deepEqual(JSON.parse(requests[0].body),{action:'activate',id:'rebar'});
  assert.equal(requests.length,1);
  assert.equal(ui.source.value,'ros6');
  assert.ok(ui.model.hidden&&ui.source.hidden&&ui.import.hidden&&!ui.once.disabled);
  await page.enter('sim');
  assert.ok(!ui.model.hidden&&!ui.source.hidden&&!ui.import.hidden);
});

function taughtStudio(){
  const scene=studio('ros','rebarpose',{realSelect:()=>assert.fail('unexpected selection')});
  const {status}=scene;
  status.wrist.factory='matched';
  status.wrist.taught={configured:true,ready:true,reason:'',source:'imported',revision:'v1'};
  status.handeye={ready:true,reference:'T_F_C'};
  return scene;
}

test('factory matching gates detection independently of the optional live teaching action',async()=>{
  const {page,ui,status,poll,requests}=taughtStudio();
  status.wrist.factory='pending';
  await tick();
  assert.match(ui.factory.textContent,/自动核对/);
  assert.match(ui.taught.textContent,/已导入/);
  assert.ok(!ui.teaching.hidden&&ui.once.disabled&&!ui.record.disabled);
  ui.record.onclick();
  assert.ok(ui.recordDialog.open);
  assert.match(ui.recordHint.textContent,/无需重复记录/);
  assert.equal(ui.confirmRecord.textContent,'确认覆盖');
  ui.cancelRecord.onclick();ui.confirmRecord.onclick();
  status.wrist.factory='matched';
  status.wrist.taught.ready=false;
  status.wrist.taught.reason='等待机械臂停稳';
  await poll();
  assert.match(ui.factory.textContent,/已匹配/);
  assert.ok(!ui.once.disabled&&ui.record.disabled);
  assert.match(ui.record.title,/停稳/);
  ui.record.onclick();
  assert.ok(!ui.recordDialog.open);
  status.wrist.taught.ready=true;
  await page.enter('sim');
  ui.record.onclick();
  assert.ok(ui.teaching.hidden&&ui.factory.hidden&&!ui.recordDialog.open);
  assert.equal(requests.length,0);
});

test('confirmed teaching posts only a versioned read request and discards stale results',async()=>{
  const {api,ui,status,requests}=taughtStudio();
  const fetch=api.fetch;
  api.fetch=async(url,options)=>{
    if(url!=='/api/vision/taught')return fetch(url,options);
    requests.push({url,...options});
    Object.assign(status.wrist.taught,{source:'recorded',revision:'v2'});
    return {ok:true,json:async()=>structuredClone(status)};
  };
  await tick();ui.once.onclick();await tick();
  assert.ok(!ui.execute.disabled&&!ui.csv.disabled);
  ui.record.onclick();
  assert.equal(requests.length,1);
  const task=ui.confirmRecord.onclick();
  ui.confirmRecord.onclick();
  await task;
  assert.equal(requests.length,2);
  const posted=requests[1];
  assert.equal(posted.method,'POST');
  assert.equal(posted.headers['X-Studio-Request'],'vision');
  assert.equal(posted.headers['Content-Type'],'application/json');
  assert.deepEqual(JSON.parse(posted.body),{action:'record',revision:'v1'});
  assert.match(ui.taught.textContent,/已记录/);
  assert.match(ui.info.textContent,/请重新识别/);
  assert.ok(!ui.recordDialog.open&&ui.execute.disabled&&ui.csv.disabled&&ui.json.disabled);
});

test('a changed teaching direction invalidates existing points and an open confirmation',async()=>{
  const {ui,status,poll,requests}=taughtStudio();
  await tick();ui.once.onclick();await tick();
  ui.record.onclick();
  status.wrist.taught.ready=false;
  status.wrist.taught.reason='等待停稳';
  await poll();
  assert.ok(ui.confirmRecord.disabled&&!ui.recordWarning.hidden);
  ui.confirmRecord.onclick();
  Object.assign(status.wrist.taught,{ready:true,revision:'v2',source:'recorded'});
  await poll();
  assert.ok(!ui.recordDialog.open&&ui.csv.disabled);
  ui.confirmRecord.onclick();
  assert.equal(requests.length,1);
});

test('a status outage cannot hide a teaching change made in another window',async()=>{
  const {ui,status,poll,api}=taughtStudio();
  await tick();ui.once.onclick();await tick();
  const fetch=api.fetch;
  api.fetch=async()=>{throw Error('offline')};
  await poll();
  assert.ok(ui.execute.disabled&&ui.record.disabled);
  api.fetch=fetch;
  status.wrist.taught.revision='v2';
  await poll();
  assert.ok(ui.csv.disabled&&ui.execute.disabled);
  assert.match(ui.info.textContent,/示教方向/);
});

test('a lost record response cannot leave the previous target executable',async()=>{
  const {ui,api}=taughtStudio();
  await tick();ui.once.onclick();await tick();
  assert.ok(!ui.execute.disabled);
  api.fetch=async()=>{throw Error('offline')};
  ui.record.onclick();await ui.confirmRecord.onclick();
  assert.ok(ui.csv.disabled&&ui.execute.disabled);
  assert.match(ui.info.textContent,/无法访问/);
});
