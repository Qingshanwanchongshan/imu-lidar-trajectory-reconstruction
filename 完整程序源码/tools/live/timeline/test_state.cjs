const test = require('node:test');
const assert = require('node:assert/strict');
const {TimelineState, prefixAtTime} = require('./timeline_state.js');
const entries = n => Array.from({length:n}, (_,i) => ({id:i+1,t_s:i,binary_file:`history/cloud_${String(i+1).padStart(8,'0')}.bin`}));

test('empty history and follow newest as live history grows', () => {
  const state = new TimelineState();
  state.update([]);
  assert.equal(state.selected, null);
  assert.equal(state.index, -1);
  state.update(entries(3));
  assert.equal(state.follow, true);
  assert.equal(state.selected.id, 3);
  state.update(entries(4));
  assert.equal(state.selected.id, 4);
});

test('dragging freezes selection when new live entries arrive', () => {
  const state = new TimelineState();
  state.update(entries(3));
  state.selectIndex(1);
  state.update(entries(5));
  assert.equal(state.follow, false);
  assert.equal(state.selected.id, 2);
  assert.equal(state.index, 1);
  state.goLive();
  assert.equal(state.follow, true);
  assert.equal(state.selected.id, 5);
});

test('expired historical selection moves to earliest retained entry', () => {
  const state = new TimelineState();
  state.update(entries(4));
  state.selectIndex(0);
  state.update(entries(6).slice(3));
  assert.equal(state.selected.id, 4);
  assert.equal(state.follow, false);
});

test('selection clamps and stepping stays in historical mode', () => {
  const state = new TimelineState();
  state.update(entries(3));
  state.selectIndex(-100);
  assert.equal(state.index, 0);
  state.step();
  assert.equal(state.index, 1);
  state.selectIndex(100);
  assert.equal(state.index, 2);
  state.step();
  assert.equal(state.index, 2);
  assert.equal(state.follow, false);
  assert.throws(() => state.selectIndex(NaN));
});

test('invalid history is rejected without changing valid state', () => {
  const state = new TimelineState();
  state.update(entries(3));
  for (const invalid of [[{id:1,t_s:NaN}], [{id:1,t_s:1},{id:2,t_s:0}], [{id:1,t_s:0},{id:1,t_s:1}]]) {
    assert.throws(() => state.update(invalid));
    assert.equal(state.selected.id, 3);
  }
});

test('input arrays and objects are not mutated or retained by reference', () => {
  const source = entries(3);
  const state = new TimelineState();
  state.update(source);
  source[2].t_s = 999;
  assert.equal(state.selected.t_s, 2);
  assert.equal(source.length, 3);
});

test('trajectory prefix includes selected timestamp and excludes the future', () => {
  const points = [[1,2,3],[4,5,6],[7,8,9]];
  assert.deepEqual(prefixAtTime(points,[0,1,2],-1), []);
  assert.deepEqual(prefixAtTime(points,[0,1,2],1), points.slice(0,2));
  assert.deepEqual(prefixAtTime(points,[0,1,2],99), points);
  assert.deepEqual(prefixAtTime(points,[100,101,102],100), points.slice(0,1));
  assert.throws(() => prefixAtTime(points,[0,1],1));
  assert.throws(() => prefixAtTime(points,[0,2,1],1));
});
