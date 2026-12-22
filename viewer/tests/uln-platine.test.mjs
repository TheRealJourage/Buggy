import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { buildBoard, dipPin, geo, JST_PINS, JST_X } from '../uln-platine.js';

const doc = JSON.parse(readFileSync(new URL('../downloads/Box.harness', import.meta.url)));
const B = buildBoard(doc);

test('board builds without contradictions', () => {
  assert.deepEqual(B.problems, []);
});

test('DIP-16: pin 17-k sits opposite pin k', () => {
  for (let k = 1; k <= 8; k++) assert.ok(Math.abs(dipPin(k)[0] - dipPin(17 - k)[0]) < 1e-9, `${k}`);
});

test('DIP-16 seen from the component side counts counter-clockwise: pin 1 top right, pin 9 bottom left', () => {
  assert.ok(dipPin(1)[0] > dipPin(8)[0] && dipPin(1)[1] < 0);
  assert.ok(dipPin(9)[0] < dipPin(16)[0] && dipPin(9)[1] > 0);
});

test('JST housings do not overlap and stay on the 65 mm board', () => {
  const boxes = Object.keys(JST_PINS).map((n) => JST_X[n]);
  for (let i = 1; i < boxes.length; i++) assert.ok(boxes[i][0] >= boxes[i - 1][1], `${i}`);
  assert.ok(boxes[0][0] >= -32.5 && boxes.at(-1)[1] <= 32.5);
});

test('JST A/B/C carry the relay rows as fixed by the User 2026-12-21', () => {
  const t = (n) => B.jst[n].pins.map((p) => p.target?.match(/^Relais (\d\d)/)?.[1] ?? p.target);
  assert.deepEqual(t('A'), ['01', '03', '05', '07', '09', '11']);
  assert.deepEqual(t('B'), ['02', '04', '06', '08', '10', '12']);
  assert.deepEqual(t('C'), ['13', '14', '15', '16', '17', '18']);
  const o7 = B.jst.OUT7.pins;
  assert.match(o7[0].target, /^Parkmodus/);
  assert.match(o7[1].target, /^Relais 20/);
  assert.equal(o7[2].target, null);
});

test('inputs: A = CN10 odd 21-33, C IN1 = PB8', () => {
  assert.deepEqual([1, 2, 3, 4, 5, 6, 7].map((k) => B.chips.A.pins[k].cn), ['CN10-21', 'CN10-23', 'CN10-25', 'CN10-27', 'CN10-29', 'CN10-31', 'CN10-33']);
  assert.equal(B.chips.C.pins[1].mcu, 'PB8');
});

test('mirrored view flips only u', () => {
  const a = geo(false).pin('A', 1), b = geo(true).pin('A', 1);
  assert.equal(a[0], -b[0]);
  assert.equal(a[1], b[1]);
});
