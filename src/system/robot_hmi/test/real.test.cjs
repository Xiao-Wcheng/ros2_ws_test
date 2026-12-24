// Real panel protocol with in-memory DOM, telemetry and transport doubles only.
const test=require('node:test');
const assert=require('node:assert/strict');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const {runInNewContext}=require('node:vm');
const source=['live','real'].map(k=>readFileSync(join(__dirname,'../ui/'+k+'.js'),'utf8')).join('\n');

function fixture(){
  const nodes={},requests=[],timers=new Map(),handlers={};
  const node=k=>nodes[k]??={
    dataset:{},style:{setProperty(){},removeProperty(){}},validity:{valid:true},
    get valueAsNumber(){return Number(this.value)},
    reportValidity(){return this.validity.valid},
    addEventListener(k,fn){this['on'+k]=fn},focus(){}
  };
  const ui=k=>node('r-'+k),params={distance:'10',bars:'1',longSpeed:'10',latSpeed:'10',step:'0.1'};
  for(const k in params)ui(k).value=params[k];
  const get=k=>{
    if(!['real','arm-stop','drive-stop','devices','ros'].includes(k))assert.ok(node('real').innerHTML.includes('id="gr-'+k+'"'),k);
    return node(k);
  };
  const put=(k,v)=>get(k).textContent=String(v);
  const targets=['arm','arm_stop','chassis','chassis_stop','initialize','trigger','confirm','acknowledge','single','auto','auto_stop'];
  const state={target:'real',revision:'a',busy:false,message:'就绪',reasons:Object.fromEntries(targets.map(k=>[k,'']))};
  const sample={fresh:true,age_s:0};
  const data={source:'ros2',plc:{...sample,status:'CONNECTED'},
    arm:{...sample,status_age_s:0,mode:'hardware',q:[.1,.2,.3,.4,.5,.6]},
    binding:{...sample,mode:'trigger_only',feedback_valid:true,trigger:false}};
  const window={addEventListener(k,fn){handlers[k]=fn}};
  let time=0,vision=0;
  const api={window,document:{hidden:false},AbortController,studioK:{limits:Array(6).fill([-3,3])},
    performance:{now:()=>time},setTimeout(fn,ms){timers.set(fn,ms);return fn},clearTimeout(k){timers.delete(k)},
    setInterval(fn){api.tick=fn;return fn},clearInterval(){api.tick=null},
    async fetch(path,options){
      assert.equal(path,'/api/real');
      if(options.method==='POST'){
        assert.equal(options.headers['X-Studio-Request'],'real');
        requests.push(JSON.parse(options.body));
        if(api.failure)throw Error();
        if(api.conflict)return {ok:false,json:async()=>({error:'状态已变化'})};
        if(api.hold)await api.hold;
      }
      return {ok:true,json:async()=>structuredClone(state)};
    }
  };
  runInNewContext(source,api);
  const real=window.studioReal({get,put,vision:()=>vision++});
  return {api,get,ui,handlers,data,state,requests,vision:()=>vision,
    step(ms){time+=ms;api.tick?.()},
    update:(mode,point)=>real.update(true,mode,data,point),
    close:()=>real.update(false,0,null,null),
    click:(key,detail=1)=>(key==='arm_stop'?node('arm-stop'):ui(key)).onclick({detail}),
    poll(){const fn=[...timers.keys()].find(t=>timers.get(t)===300);assert.ok(fn);return fn()}
  };
}

test('only real active controller feedback can unlock the matching controls',async()=>{
  const {get,ui,update,state,click,close,poll,requests,data}=fixture();
  state.target='bench';
  await update(2);click('plus1');click('accept');
  assert.ok(ui('plus1').disabled&&get('arm-stop').disabled);
  state.target='real';state.reasons.arm='等待运动许可';
  await poll();
  assert.equal(ui('arm-hint').textContent,'等待运动许可');
  assert.ok(ui('plus1').disabled&&!get('arm-stop').disabled);
  state.reasons.arm='';
  data.arm.mode='mock';await poll();
  assert.equal(ui('j1').textContent,'—');assert.ok(ui('plus1').disabled);
  data.arm.mode='hardware';data.arm.status_age_s=.7;update(2);
  assert.ok(ui('plus1').disabled);
  data.arm.status_age_s=0;update(2);
  assert.equal(ui('j1').textContent,'5.73°');
  close();click('plus1');click('accept');click('arm_stop');
  assert.equal(requests.length,0);
});

test('joint step needs fresh explicit confirmation, never repeated on double click or key hold',async()=>{
  const {ui,get,update,click,poll,state,requests,step}=fixture();
  await update(2);
  click('plus6',2);click('accept');assert.equal(requests.length,0);
  click('plus6');
  assert.match(ui('question').textContent,/\+0.1°/);
  state.revision='b';await poll();click('accept');assert.equal(requests.length,0);
  click('minus4');step(550);click('accept');assert.equal(requests.length,0);
  let blocked=false;
  get('real').onkeydown({key:'Enter',repeat:true,preventDefault(){blocked=true}});
  assert.equal(blocked,true);
  const fresh=fixture();
  await fresh.update(2);
  fresh.ui('step').value='0.5';
  fresh.click('minus3');const once=fresh.click('accept');fresh.click('accept');await once;
  assert.deepEqual(fresh.requests,[{target:'real',revision:'a',operator_confirmed:true,action:'arm',joint:3,delta_deg:-.5}]);
  fresh.click('plus5');await fresh.click('arm_stop');fresh.click('accept');
  assert.deepEqual(fresh.requests.map(r=>r.action),['arm','arm_stop']);
});

test('chassis fields, stale responses, stop and transport failure never auto-send',async()=>{
  const {update,click,ui,requests,step,poll,api}=fixture();
  await update(0);ui('bars').value='3';ui('latSpeed').value='23';
  click('left');click('cancel');click('accept');assert.equal(requests.length,0);
  click('right');step(1010);click('accept');assert.equal(requests.length,0);
  await poll();
  click('left');api.failure=true;await click('accept');await poll();
  assert.match(ui('status').textContent,/结果未知/);
  assert.deepEqual(requests,[{action:'chassis',target:'real',revision:'a',operator_confirmed:true,direction:'left',amount:3,speed:23}]);
  api.failure=false;await click('chassis_stop');
  assert.equal(requests[1].action,'chassis_stop');
});

test('vision controls clear stale targets and never submit client coordinates',async()=>{
  const {update,click,ui,requests,vision,handlers}=fixture();
  const p={id:'p1',label:'P01',base_tcp_mm:[21,31,41]};
  await update(1);click('vision');assert.equal(vision(),1);assert.ok(ui('single').disabled);
  update(1,p);click('single');
  update(1,{...p,base_tcp_mm:[21,31,42]});click('accept');
  click('auto');handlers.blur();click('accept');
  assert.equal(requests.length,0);
  update(1,p);click('single');await click('accept');
  assert.deepEqual(requests,[{target:'real',revision:'a',operator_confirmed:true,action:'single',point_id:'p1'}]);
});

test('gun ignores mock or missing readings; never substitutes external data when private PLC reading expires',async()=>{
  const {data,update,click,step,ui,requests}=fixture();
  data.binding.mode='mock_trigger_only';await update(1);
  assert.ok(ui('trigger').disabled);assert.equal(ui('bit').textContent,'未知');
  data.binding.mode='trigger_only';data.plc.local=true;update(1);
  assert.ok(ui('trigger').disabled);
  data.plc_trigger={trigger:true,fresh:true,age_s:0};update(1);
  assert.match(ui('bit').textContent,/^1/);assert.ok(ui('trigger').disabled);
  data.plc_trigger.trigger=false;update(1);click('trigger');step(560);click('accept');
  assert.equal(ui('bit').textContent,'未知');assert.equal(requests.length,0);
  data.plc.local=false;update(1);
  for(const k of ['initialize','trigger','confirm','acknowledge']){click(k);await click('accept')}
  assert.deepEqual(requests.map(r=>r.action),['initialize','trigger','confirm','acknowledge']);
});

test('a private or observe-only PLC session is never a write path',async()=>{
  const {data,update,click,requests,ui}=fixture();
  data.plc.local=true;
  data.plc_trigger={trigger:false,fresh:true,age_s:0};
  await update(1);assert.match(ui('bit').textContent,/^0/);
  assert.ok(ui('trigger').disabled);
  update(0);click('forward');click('accept');
  data.plc.local=false;data.binding.mode='observe';
  update(1);click('trigger');click('accept');
  assert.equal(requests.length,0);
});

test('pending step cannot double-post and cannot hold up an authorized stop',async()=>{
  const {api,click,update,requests}=fixture();
  await update(2);
  let release;
  api.hold=new Promise(resolve=>{release=resolve});
  click('plus2');
  const pending=click('accept');
  click('plus4');click('accept');
  api.hold=null;
  await click('arm_stop');
  assert.deepEqual(requests.map(r=>r.action),['arm','arm_stop']);
  release();await pending;
});
