'use strict';

const {test}=require('node:test');
const assert=require('node:assert/strict');
const {runInNewContext}=require('node:vm');
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const source=readFileSync(join(__dirname,'../ui/manual.js'),'utf8');

// DOM and transport doubles. The only permitted request is the memory bench.
function fixture(){
  const ui={},calls=[],posts=[],timers=new Set();
  const state={
    target:'bench',hardware_locked:true,blockers:['测试未接设备'],active:false,
    revision:'a',phase:'idle',remaining_ms:0,joints_deg:[0,0,0,0,0,0],
    x_index:0,y_mm:0,binding:'initial',trigger:false,events:[]
  };
  const panel={
    querySelector(sel){
      const id=sel.slice(6);
      assert.ok(this.innerHTML.includes('id="gr-m-'+id+'"'),sel+' absent from template');
      return ui[id]??={dataset:{},classList:{toggle(){}},reportValidity(){return true}};
    },
    showModal(){this.open=true},
    close(){this.open=false;this.onclose()},
    setAttribute(){},addEventListener(name,fn){this['on'+name]=fn}
  };
  const window={addEventListener(){}};
  const api={
    window,AbortController,
    document:{createElement(){return panel},getElementById(){return {append(){}}}},
    setTimeout(fn){timers.add(fn);return fn},clearTimeout(fn){timers.delete(fn)},
    async fetch(url,opts){
      calls.push(url);
      assert.equal(url,'/api/manual');
      if(opts.method==='POST'){
        assert.equal(opts.headers['X-Studio-Request'],'manual');
        const payload=JSON.parse(opts.body);
        assert.equal(payload.target,'bench');posts.push(payload);
        if(api.fail)throw new Error('connection lost');
        if(api.reject)return {ok:false,json:async()=>({error:'过期'})};
      }
      return {ok:true,json:async()=>structuredClone(state)};
    }
  };
  runInNewContext(source,api);
  return {open:window.studioManual.open,ui,posts,calls,state,panel,api,timers,
    click:(id,detail=1)=>ui[id].onclick({detail}),
    poll(){assert.equal(timers.size,1);const [fn]=timers;timers.clear();return fn()}};
}

test('manual dialog waits for an explicit bench session and rejects hardware state',async()=>{
  const {open,click,state,ui,calls,posts,poll}=fixture();
  assert.equal(calls.length,0);
  await open();
  assert.deepEqual(calls,['/api/manual']);
  assert.ok(!ui.begin.disabled&&ui.plus1.disabled&&ui.forward.disabled&&ui.initialize.disabled);
  state.active=true;
  const first=click('begin');click('begin');
  await first;
  assert.deepEqual(posts,[{target:'bench',revision:'a',action:'begin'}]);
  state.hardware_locked=false;
  await poll();
  assert.ok(ui.forward.disabled&&ui.minus6.disabled&&ui.begin.disabled&&!ui.error.hidden);
  assert.equal(posts.length,1);
});

test('one click per step with axis-specific parameters and no repeating keys',async()=>{
  const {open,click,state,ui,posts,panel}=fixture();
  state.active=true;await open();
  ui.mm.valueAsNumber=80;ui['long-speed'].valueAsNumber=20;
  ui.bars.valueAsNumber=2;ui['lat-speed'].valueAsNumber=30;
  ui.step.value='0.1';
  const first=click('left');click('right');click('minus1');await first;
  assert.equal(posts.length,1);
  await click('forward');await click('plus6');await click('minus3');
  assert.deepEqual(posts.map(({target,revision,...params})=>params),[
    {action:'chassis',direction:'left',amount:2,speed:30},
    {action:'chassis',direction:'forward',amount:80,speed:20},
    {action:'arm',joint:6,delta_deg:.1},{action:'arm',joint:3,delta_deg:-.1}
  ]);
  ui.mm.reportValidity=()=>false;
  await click('back');await click('plus6',2);
  let blocked=0;
  for(const key of ['Enter',' '])panel.onkeydown({repeat:true,key,preventDefault(){blocked++}});
  assert.equal(blocked,2);
  assert.equal(posts.length,4);
});

test('binding requires fresh, distinct human confirmations and locks moves through review',async()=>{
  const {open,click,state,ui,posts,poll}=fixture();
  state.active=true;await open();
  click('initialize');click('cancel');click('accept');
  assert.equal(posts.length,0);
  click('initialize');
  state.binding='ready';
  await click('accept');
  click('trigger');
  state.revision='b';
  await poll();click('accept');
  assert.equal(posts.length,1);
  click('trigger');
  Object.assign(state,{binding:'high',phase:'binding',trigger:true,remaining_ms:3000});
  await click('accept');
  assert.equal(ui.bit.textContent,'1');
  assert.ok(ui.stop.hidden&&ui.confirm.disabled&&ui.trigger.disabled&&ui.plus1.disabled);
  Object.assign(state,{binding:'review',phase:'idle',trigger:false,remaining_ms:0});
  await poll();
  assert.equal(ui.bit.textContent,'0');
  assert.ok(ui.trigger.disabled&&ui.minus6.disabled&&ui.back.disabled&&!ui.confirm.disabled);
  click('confirm');
  assert.equal(posts.length,2);
  state.binding='ready';
  await click('accept');
  assert.deepEqual(posts.map(p=>[p.action,p.operator_confirmed]),[
    ['initialize',true],['trigger',true],['confirm',true]
  ]);
});

test('failed submission is followed only by a status read, closing forgets pending choice',async()=>{
  const {api,open,click,state,ui,calls,posts,poll,timers}=fixture();
  state.active=true;state.binding='ready';
  await open();
  click('trigger');api.fail=true;
  await click('accept');
  assert.ok(ui.trigger.disabled&&!ui.error.hidden);
  await poll();
  assert.equal(calls.length,3);assert.equal(posts.length,1);
  click('trigger');click('close');
  assert.equal(timers.size,0);
  await open();click('accept');
  assert.ok(ui.prompt.hidden&&ui.accept.disabled);
  assert.equal(posts.length,1);
  api.fail=false;api.reject=true;ui.step.value='1';
  await click('plus1');
  assert.equal(ui.error.textContent,'过期');
  await poll();
  assert.equal(posts.length,2);
});
