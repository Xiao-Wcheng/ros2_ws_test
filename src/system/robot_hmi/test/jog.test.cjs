// node --test test/jog.test.cjs. Real offline engine and button handlers with a
// deterministic clock and DOM event doubles. No rendering, ROS or hardware.
const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {runInNewContext} = require('node:vm');

const read = name => readFileSync(join(__dirname, '..', name), 'utf8');
const studio = runInNewContext(read('resources/model.js')+'\n'+read('src/studio.js')+
                              '\n() => studioEngine(studioK)');
const controls = read('ui/controls.js');
const near = (v, target) => assert.ok(Math.abs(v-target) < 1e-8, v+' != '+target);

test('continuous motion uses rate, ignores step size, reaches each exact limit once', () => {
  for(let i=0;i<6;i++) for(const dir of [-1,1]) {
    const e=studio(), home=e.s.q.slice();
    assert.ok(e.config('armRate',25) && e.beginJog(i,dir));
    assert.ok(!e.config('armRate',100) && !e.pause() && !e.jog(i,1) && !e.beginJog(i,-dir));
    assert.ok(!e.point('once') && !e.step('left') && !e.backHome() && !e.reset());
    e.advance(.4);
    near(e.s.q[i], home[i]+dir*6*Math.PI/180);
    e.s.q.forEach((v,j)=>{if(j!==i)assert.equal(v,home[j])});
    e.advance(1e5);
    assert.equal(e.s.q[i], e.K.limits[i][dir>0?1:0]);
    assert.ok(e.free() && !e.beginJog(i,dir) && !e.endJog());
    const records=e.dump().records;
    assert.equal(records.length,1);
    assert.equal(records[0].kind,'arm.jog_hold');
    assert.equal(records[0].args.joint,i+1);
    assert.equal(records[0].args.speed_percent,25);
    near(records[0].args.delta_deg,(e.s.q[i]-home[i])*180/Math.PI);
    assert.ok(e.beginJog(i,-dir));
    e.advance(.3);
    assert.ok(e.stop() && e.free());
  }
});

test('invalid, locked and interrupted presses never auto-start or replay', () => {
  const e=studio();
  for(const args of [[-1,1],[6,1],[1.5,1],[1,'1'],[0,0],[2,NaN],[3,2]]) {
    assert.equal(e.beginJog(...args),false);
  }
  assert.ok(e.lock() && !e.beginJog(1,1) && e.lock());
  assert.ok(e.beginJog(1,1));
  e.advance(.5);
  const f=studio();
  assert.ok(f.restore(e.snapshot()));
  f.advance(3);
  assert.deepEqual(f.s.q,e.s.q);
  assert.ok(f.free() && f.beginJog(1,-1));
});

class Element {
  constructor() {
    this.children=[]; this.dataset={}; this.style={}; this.parentElement={};
    this.listeners={}; this.classList={remove(){},toggle(){}};
    this.validity={valid:true}; this.disabled=false;
  }
  setAttribute(key,value){this[key]=value}
  appendChild(el){this.children.push(el)}
  replaceChildren(){this.children=[]}
  get valueAsNumber(){return Number(this.value)}
  querySelector(name){assert.equal(name,'small');return this.small??=new Element()}
  getContext(){return null}
  addEventListener(name,fn){(this.listeners[name]??=[]).push(fn)}
  emit(name,fields={}){
    const event={preventDefault(){},target:this,...fields};
    this['on'+name]?.(event);
    for(const f of this.listeners[name]||[]) f(event);
  }
  setPointerCapture(id){this.pointer=id}
  hasPointerCapture(id){return this.pointer===id}
  releasePointerCapture(id){delete this.pointer;this.emit('lostpointercapture',{pointerId:id})}
}

function fixture(fetch){
  const e=studio(), document=new Element(), window=new Element(), elements=new Map();
  const get=id=>{
    if(!elements.has(id))elements.set(id,new Element());
    return elements.get(id);
  };
  const root=new Element();
  root.querySelector=selector=>get(selector.slice(4));
  document.getElementById=()=>root;
  document.createElement=()=>new Element();
  const state={active:false,primary:'model'};
  const monitor={state,connect(active){state.active=active},mode(){},draw(){}};
  let vision;
  window.location={protocol:'http:'};
  window.studioVision=(host,options)=>{
    vision=options;
    return {
      enterSimulation(){host.dataset.source='sim6'},
      enter(source){host.dataset.source=source},
      leave(){delete host.dataset.source}
    };
  };
  let clock=0,serial=1;
  const timers=new Map(),frames=new Map();
  runInNewContext(controls,{
    studioK:e.K,studioEngine:()=>e,studioMonitor:()=>monitor,
    cadRaster:()=>null,studioMeshes:[],window,document,AbortController,fetch,
    ResizeObserver:class{observe(){}},performance:{now:()=>clock},
    setTimeout(fn,ms){timers.set(++serial,{fn,due:clock+ms});return serial},
    clearTimeout(id){timers.delete(id)},
    requestAnimationFrame(fn){frames.set(++serial,fn);return serial},
    cancelAnimationFrame(id){frames.delete(id)},
  });
  function advance(ms){
    const end=clock+ms;
    for(const [id,t] of [...timers]){
      if(t.due>end)continue;
      timers.delete(id);clock=t.due;t.fn();
    }
    clock=end;
    const callbacks=[...frames.values()];frames.clear();
    callbacks.forEach(fn=>fn(clock));
  }
  function click(id){
    const b=get(id);
    assert.ok(!b.disabled,id+' disabled');b.emit('click',{detail:1});
  }
  click('mode2');
  const [_,minus,out,plus]=get('joints').children[0].children;
  const down=(b,id=1)=>b.emit('pointerdown',{button:0,pointerId:id,isPrimary:true});
  const up=(b,id=1)=>{
    window.emit('pointerup',{pointerId:id});
    if(!b.disabled)b.emit('click',{detail:1});
  };
  return {e,window,root,document,get,vision,plus,minus,out,advance,click,down,up};
}

test('vision cancels its current source on tab changes without commanding motion',()=>{
  const {get,click,e}=fixture(), before=e.s.q.slice();
  click('vision-tab');
  assert.equal(get('vision').dataset.source,'sim');
  click('ros');
  assert.equal(get('vision').dataset.source,'ros');
  click('mode2');
  assert.equal(get('vision').dataset.source,undefined);
  assert.equal(get('vision').hidden,true);
  assert.deepEqual(e.s.q,before);
});

test('tap is one selected step; hold, release, then reverse leaves no residual motion',()=>{
  const {e,get,plus,minus,advance,down,up}=fixture(), origin=e.s.q[0];
  get('increment').value='5°';get('increment').emit('change');
  down(plus);advance(299);up(plus);advance(200);
  near(e.s.q[0],origin+5*Math.PI/180);
  assert.equal(e.s.history.length,1);
  down(plus);advance(300);
  assert.ok(!plus.disabled && plus.hasPointerCapture(1));
  assert.ok(get('pause').disabled && !get('stop').disabled);
  advance(600);
  const atRelease=e.s.q[0];
  near(atRelease,origin+23*Math.PI/180);
  up(plus);
  assert.ok(e.free()&&!minus.disabled);
  advance(2000);
  assert.equal(e.s.q[0],atRelease);
  assert.equal(e.s.history.length,2);
  near(e.s.history[0].args.duration_s,.6);
  down(minus);advance(500);up(minus);
  near(e.s.q[0],atRelease-6*Math.PI/180);
  assert.equal(e.s.history.length,3);
  assert.equal(e.s.phase,'idle');
});

test('capture loss, pointer cancel, blur, page hide and tab changes cancel before and during a hold',()=>{
  for(const cancel of [
    h=>h.plus.emit('lostpointercapture',{pointerId:1}),
    h=>h.window.emit('pointercancel',{pointerId:1}),
    h=>h.window.emit('blur'),h=>h.window.emit('pagehide'),h=>h.plus.emit('blur'),
    h=>h.click('stop'),h=>h.window.emit('keydown',{key:'Escape'}),
    h=>{h.document.hidden=true;h.document.emit('visibilitychange')},
    h=>h.root.emit('keydown',{key:'Escape'}),h=>h.click('mode1'),h=>h.click('ros'),
  ]) for(const duration of [100,650]){
    const h=fixture();
    h.down(h.plus);h.advance(duration);
    const angle=h.e.s.q[0];
    cancel(h);
    h.up(h.plus);h.advance(1000);
    assert.ok(h.e.free());
    assert.equal(h.e.s.q[0],angle);
    assert.equal(h.e.s.history.length,duration<300?0:1);
  }
});

test('stop, wrong pointer and automatic joint limit do not leave a stuck press',()=>{
  const h=fixture();
  h.down(h.plus);h.advance(500);
  h.window.emit('pointerup',{pointerId:7});
  assert.equal(h.e.job.type,'jog');
  h.click('stop');h.up(h.plus);
  assert.ok(h.e.free() && !h.plus.disabled && !h.plus.hasPointerCapture(1));
  h.down(h.plus);h.advance(100000);
  assert.ok(h.e.free() && h.plus.disabled && !h.minus.disabled);
  h.up(h.plus);
  assert.equal(h.e.s.history.length,2);
  h.down(h.minus);h.advance(550);h.up(h.minus);
  assert.equal(h.e.s.history.length,3);
});

test('Enter/Space repeats, accessible click, and ROS-mode isolation',()=>{
  const h=fixture();
  for(const key of ['Enter',' ']){
    h.plus.emit('keydown',{key});h.advance(500);
    h.plus.emit('keydown',{key,repeat:true});h.advance(300);
    h.plus.emit('keyup',{key});
    assert.ok(h.e.free());
    near(h.e.s.history[0].args.delta_deg,15);
    h.minus.emit('keydown',{key});h.advance(10);h.minus.emit('keyup',{key});h.advance(500);
    assert.equal(h.e.s.history[0].args.delta_deg,-1);
  }
  h.plus.emit('click',{detail:0});h.advance(100);
  assert.equal(h.e.s.history.length,5);
  h.click('ros');
  const q=h.e.s.q.slice();
  h.down(h.plus);h.advance(700);h.up(h.plus);
  h.plus.emit('keydown',{key:'Enter'});h.advance(700);h.plus.emit('keyup',{key:'Enter'});
  h.plus.emit('click',{detail:0});h.advance(100);
  assert.deepEqual(h.e.s.q,q);
  assert.equal(h.e.s.history.length,5);
});

const {detections,plan}=require('./detection_fixture.cjs');

test('single-point panel preserves detection IDs, selection and pages without auto-starting',()=>{
  const {e,get,click,vision}=fixture();
  click('mode1');
  const ids=()=>get('targets').children.map(b=>b.textContent);
  assert.deepEqual(ids(),[]);
  assert.ok(get('once').disabled&&get('next').disabled);
  click('detect');
  assert.equal(get('vision').dataset.source,'sim6');
  const rows=detections(e,19);
  rows[0].point_id=0;
  rows[1].state='bound';rows[3].decision='REJECTED';rows[5].valid_depth_samples=0;
  vision.simResults(e.simSnapshot(),rows);
  vision.simSelect(rows[18]);
  click('mode1');
  assert.equal(get('achieved').textContent,'可选 16');
  assert.deepEqual(ids(),['P19']);
  assert.equal(get('targets').children[0]['aria-pressed'],'true');
  assert.equal(e.target().detection,rows[18]);
  assert.match(get('xyz').textContent,/P19 · Base/);
  assert.ok(!get('once').disabled&&!get('next').disabled);
  click('prev-page');
  assert.equal(ids().length,15);
  assert.deepEqual(ids().slice(0,4),['P00','P03','P05','P07']);
  const first=get('targets').children[0];
  first.emit('click');
  assert.equal(e.target().detection,rows[0]);
  click('rescan');
  vision.simClear();
  vision.simResults(e.simSnapshot(),[rows[1],rows[3]]);
  click('mode1');
  first.emit('click');
  assert.equal(e.target(),null);
  assert.match(get('empty-title').textContent,/本帧没有/);
  assert.ok(!e.job&&get('once').disabled&&get('next').disabled);
});

test('switching panels cancels an in-flight SDK plan and ignores a late response',async()=>{
  let resolve,request;
  const {e,get,click,vision}=fixture((path,opts)=>{
    assert.equal(path,'/api/simulation/ik');
    request=opts;
    return new Promise(done=>{resolve=done});
  });
  const rows=detections(e,2);
  click('mode1');click('detect');
  vision.simResults(e.simSnapshot(),rows);
  click('mode1');
  assert.ok(get('once').disabled&&get('next').disabled);
  get('targets').children[1].emit('click');
  const pending=get('once').onclick();
  assert.deepEqual(JSON.parse(request.body).target_mm,Array.from(rows[1].base_tcp_mm));
  assert.ok(get('next').disabled&&get('once').disabled);
  click('mode2');
  assert.ok(request.signal.aborted);
  resolve({ok:true,json:async()=>plan(e,rows[1])});
  await pending;
  assert.equal(e.job,null);
  click('ros');click('sim');click('mode1');
  assert.equal(e.target(),null);
  assert.equal(get('targets').children.length,0);
});

test('unreachable selection stays still and shows its error until the next choice',async()=>{
  const {e,get,click,vision}=fixture(async()=>({ok:true,json:async()=>({ok:false,error:'超出执行范围'})}));
  click('mode1');click('detect');
  vision.simResults(e.simSnapshot(),detections(e,2));
  click('mode1');
  get('targets').children[0].emit('click');
  await get('next').onclick();
  click('log');
  assert.equal(get('feedback').textContent,'超出执行范围');
  assert.match(get('status').textContent,/规划未通过/);
  get('targets').children[1].emit('click');
  assert.doesNotMatch(get('feedback').textContent,/超出执行范围/);
  assert.equal(e.job,null);
});
