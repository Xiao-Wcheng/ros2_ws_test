// Run with node --test test/studio.test.cjs. No DOM, ROS, network or real clock delays.
const test = require('node:test');
const assert = require('node:assert/strict');
const { readFileSync } = require('node:fs');
const { join } = require('node:path');
const { runInNewContext } = require('node:vm');

const read = name => readFileSync(join(__dirname, '..', name), 'utf8');
const studio = runInNewContext(
  read('resources/model.js') + '\n' + read('src/studio.js') + '\n() => studioEngine(studioK)'
);
const {fixtureIK,detections,plan,capture,begin}=require('./detection_fixture.cjs');
const near = (actual, expected, tolerance = 1e-8) =>
  assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} expected near ${expected}`);

function completeStage(e, type) {
  assert.equal(e.job?.type, type);
  e.advance(e.job.T - e.job.t);
}

test('instructions annotate later actions without issuing or rewriting any command', () => {
  const e=studio();
  assert.ok(e.label('  前移一格  '));
  assert.equal(e.job,null);
  assert.ok(e.step('forward'));
  assert.equal(e.label('覆盖'),false);
  completeStage(e,'base');
  assert.ok(e.label('左移一格'));
  const f=studio();
  assert.ok(f.restore(e.snapshot()));
  assert.ok(f.step('left'));
  completeStage(f,'base');
  const data=f.dump();
  assert.equal(data.records[0].instruction,'前移一格');
  assert.equal(data.records[1].instruction,'左移一格');
  assert.equal(data.records[0].kind,'base.step');
  assert.ok(f.reset());
  assert.equal(f.instruction,'');
});

test('one press moves one segment, with independent longitudinal and lateral speed', () => {
  const e = studio();
  assert.ok(e.config('distance', 120) && e.config('longSpeed', 40));
  assert.ok(e.config('bars', 2) && e.config('latSpeed', 25));
  assert.ok(e.step('forward'));
  for (const dt of [-1, 0, Infinity, NaN]) e.advance(dt);
  assert.equal(e.s.y, 0);
  e.advance(1.5);
  near(e.s.y, 60);
  assert.ok(!e.step('forward') && !e.jog(0, 1) && !e.config('distance', 10));
  assert.ok(!e.lock() && !e.reset() && !e.select(1) && !e.point('once'));
  assert.ok(e.pause());
  e.advance(10);
  near(e.s.y, 60);
  assert.ok(e.pause());
  e.advance(1.5);
  assert.ok(e.ready());
  e.advance(100);
  assert.equal(e.s.y, 120);
  assert.ok(e.step('right'));
  e.advance(6);
  near(e.s.x, 150);
  e.advance(6);
  assert.equal(e.s.x, 300);
  assert.deepEqual([...e.s.count], [1, 1]);
  for (const dir of ['back', 'left']) {
    assert.ok(e.step(dir));
    e.advance(100);
  }
  assert.deepEqual([e.s.x, e.s.y, ...e.s.count], [0, 0, 2, 2]);
  const { records } = e.dump();
  assert.deepEqual(Array.from(records, r => r.args.dir), ['forward', 'right', 'back', 'left']);
  assert.equal(records[1].args.distance_mm, 300);
  assert.deepEqual([...records[1].before.base_mm], [0, 120]);
  assert.deepEqual([...records[1].after.base_mm], [300, 120]);
});

test('aborting a simulated segment retains partial position and cancels queued actions', () => {
  const e = studio();
  assert.ok(e.config('distance', 100) && e.config('longSpeed', 50));
  assert.ok(e.step('back'));
  e.advance(0.5);
  assert.ok(e.pause() && e.stop());
  e.advance(50);
  near(e.s.y, -25);
  assert.equal(e.s.count[0], 0);
  assert.ok(!e.s.paused && e.ready());
  begin(e);
  e.advance(e.job.T / 2);
  const q = e.s.q.slice();
  assert.ok(e.stop());
  e.advance(100);
  assert.deepEqual(e.s.q, q);
  assert.equal(e.s.pulse, 0);
  assert.ok(!e.step('left') && !e.point('fire'));
  assert.ok(e.backHome());
  completeStage(e, 'arm');
  assert.ok(e.ready());
});

test('invalid inputs and locked controls cannot start or queue an action', () => {
  const e = studio();
  const before = e.snapshot();
  for (const [key, [min, max]] of Object.entries(e.rules)) {
    for (const value of [min - 1, max + 1, NaN, Infinity, min + 0.5, String(min)]) {
      assert.equal(e.config(key, value), false);
    }
  }
  assert.ok(!e.config('__proto__', 1) && !e.step('constructor') && !e.point('unknown'));
  for (const i of [-1, 6, 0.5, NaN]) assert.ok(!e.select(i) && !e.jog(i, 1));
  for (const delta of [0, 0.2, 6, Infinity, NaN, '5']) assert.equal(e.jog(0, delta), false);
  assert.ok(!e.pause() && !e.stop() && !e.recall() && !e.check(true));
  assert.deepEqual(e.snapshot(), before);
  assert.ok(e.lock());
  assert.ok(!e.step('left') && !e.config('bars', 1) && !e.jog(2, 1) && !e.storePose());
  assert.ok(!e.select(1) && !e.point('once') && !e.reset());
  assert.ok(e.lock() && e.ready());
  assert.equal(e.dump().records.length, 0);
});

test('a single joint jog uses degrees, respects model limits, and can be taught and recalled', () => {
  const e = studio();
  const home = e.K.home.slice();
  assert.ok(e.config('armRate', 25));
  assert.ok(e.jog(5, -5));
  assert.ok(!e.jog(5, -5) && !e.storePose());
  e.advance(1 / 6); // 60 degrees/s at 25% for 1/6 s = 2.5 degrees.
  near(e.s.q[5], home[5] - Math.PI / 72);
  completeStage(e, 'arm');
  near(e.s.q[5], home[5] - Math.PI / 36);
  assert.deepEqual(e.s.q.slice(0, 5), home.slice(0, 5));
  assert.ok(!e.step('right') && !e.point('once') && e.storePose());
  const taught = e.s.q.slice();
  assert.ok(e.backHome());
  completeStage(e, 'arm');
  assert.deepEqual(e.s.q, home);
  assert.ok(e.recall());
  completeStage(e, 'arm');
  assert.deepEqual(e.s.q, taught);
  const limit = e.snapshot();
  limit.q[1] = e.K.limits[1][1];
  assert.ok(e.restore(limit));
  assert.equal(e.jog(1, 0.1), false);
  assert.equal(e.job, null);
  assert.ok(e.reset() && e.ready());
  assert.equal(e.s.cfg.armRate, 25);
  assert.equal(e.dump().records.length, 0);
  assert.equal(e.recall(), false);
});

test('test detections and lifts remain reachable on the world grid after travel', () => {
  const e = studio();
  assert.ok(e.config('distance', 75) && e.config('bars', 1));
  for (const dir of [null, 'forward', 'right', 'forward', 'left', 'back', 'back', 'back']) {
    if (dir) {
      assert.ok(e.step(dir));
      completeStage(e, 'base');
    }
    assert.equal(e.target(),null);capture(e);
    assert.equal(new Set(e.points().map(p => p.key)).size, 6);
    for (const p of e.points()) {
      near(p.x + e.s.x, p.wx);
      near(p.y + e.s.y, p.wy);
      near((p.wx - e.scene.guideX) % e.pitch, 0);
      near(p.wy % e.pitch, 0);
      for (const z of [p.z, p.z + 50, p.z + 100, p.z + 200]) {
        const q = fixtureIK(e,p.x, p.y, z);
        assert.ok(e.valid(q), `No solution for ${p.key} at ${z}`);
        const jaw = e.jaw(q);
        [p.x, p.y, z].forEach((v, i) => near(jaw[i], v, 0.001));
        near(e.mul(e.chain(q)[6], e.K.jaw)[10], -1, 1e-6);
      }
    }
  }
  assert.equal(fixtureIK(e,1e6, 1e6, 1e6), null);
});

test('alignment gates the trigger, simulated bit reset requires separate human verification', () => {
  const e = studio();
  assert.ok(!e.point('lower') && !e.point('fire') && !e.point('approach'));
  const p = begin(e,true,detections(e),3);
  assert.equal(e.s.sel,-1);
  assert.equal(e.points().length,0);
  assert.equal(e.target(),p);
  completeStage(e, 'arm');
  near(e.jaw(e.s.q)[2], p.z + e.s.cfg.lift, 0.001);
  assert.ok(!e.point('fire') && !e.select(2) && !e.step('back'));
  assert.ok(e.point('lower'));
  completeStage(e, 'arm');
  assert.equal(e.s.phase, 'aligned');
  assert.ok(e.point('fire'));
  assert.equal(e.s.pulse, 1);
  assert.ok(!e.point('fire') && !e.stop() && !e.pause() && !e.check(true));
  e.advance(2.99);
  assert.equal(e.s.pulse, 1);
  e.advance(0.01);
  assert.equal(e.s.pulse, 0);
  assert.equal(e.s.phase, 'review');
  assert.equal(e.target().result, 'open');
  assert.equal(e.dump().pending.signal_reset.M62_0, 0);
  assert.ok(!e.check(true));
  completeStage(e,'arm');
  near(e.jaw(e.s.q)[2],p.z+e.s.cfg.lift,.001);
  assert.ok(!e.reset() && !e.backHome() && !e.point('fire') && !e.check('yes'));
  assert.ok(e.lock() && !e.check(true) && e.lock());
  assert.ok(e.check(true));
  assert.ok(!e.check(true) && !e.step('forward'));
  assert.equal(e.target().result, 'done');
  completeStage(e, 'arm');
  assert.ok(e.ready() && !e.point('once'));
  const data = e.dump();
  assert.equal(data.source, 'simulation');
  assert.equal(data.camera, null);
  assert.equal(data.pending, null);
  const verified = data.records.filter(r => r.verification);
  assert.equal(verified.length, 1);
  assert.equal(verified[0].verification.by, 'operator');
  assert.equal(verified[0].verification.success, true);
  assert.deepEqual([...verified[0].args.world_mm], [p.wx, p.wy, p.z]);
  // A world point keeps its result even when its local slot changes.
  assert.ok(e.config('bars', 1) && e.step('right'));
  completeStage(e, 'base');
  const next=detections(e);
  capture(e,next);
  assert.equal(e.measured(next[2]).key,p.key);
  assert.equal(e.measured(next[2]).result,'done');
  assert.ok(!e.points().some(pt=>pt.key===p.key));
  assert.ok(!e.point('once'));
});

test('an aligned phase without a matching jaw position must not generate a pulse', () => {
  const e = studio();
  begin(e,true);
  completeStage(e, 'arm');
  assert.ok(e.point('lower'));
  completeStage(e, 'arm');
  e.s.q[0] += 0.01; // Simulate a stale joint sample despite the displayed phase.
  e.point('fire');
  assert.equal(e.s.pulse, 0);
  assert.equal(e.job, null);
  assert.equal(e.check(true), false);
  assert.equal(e.target().result, 'open');
});

test('interrupted observation lift preserves the same unverified trigger until review',()=>{
  const e=studio();
  begin(e);
  for(const type of ['arm','arm','pulse'])completeStage(e,type);
  const id=e.pending.id;
  e.advance(e.job.T/2);
  assert.ok(e.stop());
  assert.ok(!e.reset()&&!e.backHome()&&!e.point('fire')&&!e.step('left'));
  assert.equal(e.s.phase,'review');
  assert.equal(e.pending.id,id);
  assert.ok(e.observeTarget());
  completeStage(e,'arm');
  assert.equal(e.pending.id,id);
  assert.ok(e.check(true));
  e.advance(60);
  assert.equal(e.dump().records.filter(r=>r.signal_start).length,1);
});

test('a pending trigger or review restores without re-firing, a rejected point can be retried', () => {
  const e = studio();
  begin(e);
  completeStage(e, 'arm');
  completeStage(e, 'arm');
  assert.equal(e.s.pulse, 1);
  const pending = e.snapshot();
  completeStage(e, 'pulse');
  for (const snapshot of [pending, e.snapshot()]) {
    const restored = studio();
    assert.ok(restored.restore(snapshot));
    restored.advance(50);
    assert.equal(restored.job, null);
    assert.equal(restored.s.phase, 'review');
    assert.equal(restored.s.pulse, 0);
    assert.ok(!restored.point('once') && !restored.point('fire'));
    assert.ok(restored.check(false));
    restored.advance(100);
    assert.equal(restored.dump().records[0].verification.success, false);
    assert.equal(restored.target(),null);
    assert.equal(begin(restored).result,'retry');
    restored.advance(100);
    assert.equal(restored.s.phase, 'review');
    assert.ok(restored.check(true));
    restored.advance(100);
    assert.equal(restored.target(),null);
    assert.equal(restored.s.results[pending.planned.point.key], 'done');
  }
});

test('reload never resumes motion, invalid snapshots leave current state untouched', () => {
  for (const action of [e => e.step('left'), e => begin(e)]) {
    const e = studio();
    assert.ok(action(e));
    e.advance(e.job.T / 2);
    assert.ok(e.pause());
    const saved = e.snapshot();
    assert.ok(!e.restore(saved));
    const fresh = studio();
    assert.ok(fresh.restore(saved));
    fresh.advance(100);
    assert.ok(!fresh.job && !fresh.s.paused && !fresh.s.pulse);
    assert.deepEqual([fresh.s.x, fresh.s.y, ...fresh.s.q], [saved.x, saved.y, ...saved.q]);
    assert.equal(fresh.dump().pending, null);
    const current = fresh.snapshot();
    for (const patch of [{q: []}, {x: NaN}, {cfg: {}}, {sel: 6}, {phase: 'bogus'}, {count: []},
                         {count:[0,'1']}, {locked:'yes'}, {seq:'a'}]) {
      assert.equal(fresh.restore({...saved, ...patch}), false);
      assert.deepEqual(fresh.snapshot(), current);
    }
  }
});

test('vertical approach and retreat at 200 mm lift keep the jaw over each target', () => {
  const e=studio();
  assert.ok(e.config('lift',200));
  for (let i=0;i<6;i++) {
    const p=begin(e,false,[detections(e)[i]]);
    completeStage(e,'arm');
    function sample() {
      const duration=e.job.T;
      for(let j=0;j<19;j++) {
        e.advance(duration/20);
        const [x,y]=e.jaw(e.s.q);
        near(x,p.x,.01);near(y,p.y,.01);
      }
      completeStage(e,'arm');
    }
    sample();
    assert.ok(e.s.pulse);
    completeStage(e,'pulse');
    sample();
    assert.ok(e.check(true));
    completeStage(e,'arm');
    assert.ok(e.ready());
  }
  const records=e.dump().records.filter(r=>r.kind==='binding.once');
  assert.equal(records.length,6);
  for(const r of records){
    assert.equal(r.signal_start.M62_0,1);
    assert.equal(r.signal_reset.M62_0,0);
    assert.equal(r.verification.success,true);
  }
});
