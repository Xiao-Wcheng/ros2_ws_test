// node --test test/monitor.test.cjs. Load only the UI definitions, no DOM or network.
const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {join} = require('node:path');
const {runInNewContext} = require('node:vm');

const source = readFileSync(join(__dirname, '..', 'ui', 'live.js'), 'utf8');
const armDisplay = runInNewContext(source + '\narmDisplay');
test('wrist viewer verifies the exact ROS timestamp and sequence before decoding',async()=>{
  const read=runInNewContext(source+'\nreadWristJpeg');
  const cam={seq:13,stamp_ns:'1797936258438041234'};
  const headers=new Map([['X-Frame-Seq','13'],['X-ROS-Stamp-Ns',cam.stamp_ns]]);
  let decoded=0;
  const response={headers,blob:async()=>{decoded++;return 'image'}};
  assert.equal(await read(response,cam),'image');
  await assert.rejects(read(response,{...cam,seq:12}));
  await assert.rejects(read(response,{...cam,stamp_ns:'1797936258438041235'}));
  assert.equal(decoded,1);
});
const home = Object.freeze([0, 0, -1.57, 0, -1.57, 0]);
const pose = Object.freeze([0.15, -0.7, -1.2, 0.02, -1.1, 5.91]);
const sample = q => ({fresh: true, mode: 'hardware', q});

function expectView(view, kind, q) {
  assert.equal(view.kind, kind);
  assert.ok(Array.isArray(view.q));
  assert.deepEqual([...view.q], [...q]);
  assert.notEqual(view.q, q);
}

test('initial HOME is a drawing reference, not a hardware sample', () => {
  const initial = [...home];
  const display = armDisplay(initial);
  initial[0] = 1.4;
  const first = display.update(null);
  expectView(first, 'home', home);
  first.q[1] = 1.5;
  expectView(display.update(null), 'home', home);
  // Even a measurement exactly equal to HOME is live when received from hardware.
  expectView(display.update(sample(home)), 'live', home);
  expectView(display.update(null), 'held', home);
});

test('stale, mock and malformed readings never seed or replace measured angles', () => {
  // The reader has already checked both timestamps. An old sample may still carry q.
  const sparse = [...pose];
  delete sparse[3];
  const rejected = [
    null, {}, {mode: 'hardware', q: pose},
    {...sample(pose), fresh: false}, {...sample(pose), fresh: 'false'},
    {...sample(pose), mode: 'mock'}, {...sample(pose), mode: 'unknown'},
    sample(null), sample('123456'), sample(pose.slice(1)), sample([...pose, 1]),
    sample(sparse), ...[NaN, Infinity, -Infinity, null, '1'].map(v => sample([v, ...pose.slice(1)])),
  ];
  const display = armDisplay(home);
  for (const invalid of rejected) expectView(display.update(invalid), 'home', home);
  const known = [0.2, 0.1, -1.1, 0.15, 0.3, -5.2];
  expectView(display.update(sample(known)), 'live', known);
  for (const invalid of rejected) expectView(display.update(invalid), 'held', known);
});

test('loss holds a private copy, valid recovery replaces it, and displays are independent', () => {
  const display = armDisplay(home);
  const input = sample([...pose]);
  const live = display.update(input);
  expectView(live, 'live', input.q);
  input.q[0] = 0.7;
  live.q[1] = 0.8;
  const held = display.update(null);
  expectView(held, 'held', pose);
  held.q[2] = 0.9;
  expectView(display.update(null), 'held', pose);
  expectView(armDisplay(home).update(null), 'home', home);
  const recovered = [...pose.slice(0, 5), -6.28];
  expectView(display.update(sample(recovered)), 'live', recovered);
  expectView(display.update(null), 'held', recovered);
});

test('controller angle limits are inclusive and a full wrist turn is not wrapped', () => {
  const display = armDisplay(home);
  const rad = degrees => degrees * (Math.PI / 180);
  for (const bounds of [[178, 178, 145, 178, 178, 360], [-178, -178, -178, -178, -178, -360]]) {
    const limit = bounds.map(rad);
    expectView(display.update(sample(limit)), 'live', limit);
    for (let i = 0; i < 6; i++) {
      const invalid = limit.slice();
      invalid[i] += Math.sign(limit[i]) * 1e-5;
      expectView(display.update(sample(invalid)), 'held', limit);
    }
  }
});

test('display fallbacks never write synthetic joint feedback into a source record', () => {
  const display = armDisplay(home);
  const missing = Object.freeze({fresh: false, mode: 'hardware', q: Object.freeze([])});
  const mock = Object.freeze({...sample(home), mode: 'mock'});
  const valid = Object.freeze(sample(pose));
  expectView(display.update(missing), 'home', home);
  expectView(display.update(valid), 'live', pose);
  expectView(display.update(missing), 'held', pose);
  expectView(display.update(mock), 'held', pose);
  assert.equal(missing.fresh, false);
  assert.deepEqual(missing.q, []);
  assert.equal(mock.q, home);
  assert.equal(valid.q, pose);
});

const fieldTrigger=runInNewContext(source+'\nfieldTrigger');
test('a private PLC session cannot use another stream to fill missing trigger samples',()=>{
  const plc={status:'CONNECTED'},other={mode:'trigger_only',feedback_valid:true,trigger:false};
  assert.equal(fieldTrigger(true,plc,{trigger:true},other),true);
  assert.equal(fieldTrigger(true,plc,{trigger:false},null),false);
  assert.equal(fieldTrigger(true,plc,null,other),null);
  assert.equal(fieldTrigger(true,null,{trigger:true},other),null);
  assert.equal(fieldTrigger(true,{status:'FAULT'},{trigger:true},other),null);
  assert.equal(fieldTrigger(false,plc,{trigger:true},null),null);
});
test('external feedback must be valid, measured and boolean',()=>{
  const b={mode:'observe',feedback_valid:true,trigger:false};
  for(const mode of ['observe','hardware','trigger_only'])
    assert.equal(fieldTrigger(false,null,null,{...b,mode}),false);
  for(const change of [{mode:'mock_trigger_only'},{mode:'mock'},{mode:'unknown'},
                       {feedback_valid:false},{trigger:1},{trigger:null}])
    assert.equal(fieldTrigger(false,null,null,{...b,...change}),null);
  assert.equal(fieldTrigger(false,{status:'DISCONNECTED'},null,b),null);
});
