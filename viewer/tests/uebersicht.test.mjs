import { test } from 'node:test';
import assert from 'node:assert/strict';
import { readdirSync, existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { dirname, join } from 'node:path';
import { ZONES, KINDS, allPages, matches, zonesOf } from '../uebersicht.js';

const dir = join(dirname(fileURLToPath(import.meta.url)), '..');

test('every viewer page is reachable from the overview', () => {
  const listed = new Set(allPages().map((p) => p.f));
  const missing = readdirSync(dir).filter((f) => f.endsWith('.html') && f !== 'uebersicht.html' && !listed.has(f));
  assert.deepEqual(missing, [], 'add new pages to uebersicht.js');
});

test('every listed page exists and has a known kind', () => {
  for (const p of allPages()) {
    assert.ok(existsSync(join(dir, p.f)), p.f);
    assert.ok(KINDS[p.k], `${p.f}: kind ${p.k}`);
  }
});

test('zone markers sit inside their region', () => {
  for (const z of ZONES) {
    const [x0, y0, z0, x1, y1, z1] = z.region;
    const [x, y, zz] = z.at;
    assert.ok(x0 <= x && x <= x1 && y0 <= y && y <= y1 && z0 <= zz && zz <= z1, z.id);
  }
});

test('filter by kind and text', () => {
  const p = { f: 'a.html', t: 'Relaisträger', d: 'Ader für Ader', k: 'kabel' };
  assert.ok(matches(p, '', ''));
  assert.ok(matches(p, 'kabel', 'ader'));
  assert.ok(!matches(p, 'bau', ''));
  assert.ok(!matches(p, '', 'motor'));
  assert.deepEqual(zonesOf('verkabelung.html'), ['box', 'motor']);
});
