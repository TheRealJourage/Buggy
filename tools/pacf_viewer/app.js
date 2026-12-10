import * as THREE from 'three';
import { OrbitControls } from '../../viewer/vendor/OrbitControls.js';

const DATA = window.PACF_DATA;
const $ = (s) => document.querySelector(s);

function decode(b64, Type) {
  const bin = atob(b64);
  const buf = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) buf[i] = bin.charCodeAt(i);
  return new Type(buf.buffer);
}

function buildGeometry(p) {
  const pos = decode(p.pos, Float32Array);
  const idx = decode(p.idx, Uint32Array);
  let g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
  g.setIndex(new THREE.BufferAttribute(idx, 1));
  g = g.toNonIndexed();
  g.computeVertexNormals();
  return g;
}

function stlBytes(p) {
  const v = decode(p.pos, Float32Array);
  const f = decode(p.idx, Uint32Array);
  const n = f.length / 3;
  const buf = new ArrayBuffer(84 + n * 50);
  const dv = new DataView(buf);
  const head = `${p.file} - PAHT-CF test coupon, mm`;
  for (let i = 0; i < Math.min(head.length, 80); i++) dv.setUint8(i, head.charCodeAt(i) & 0x7f);
  dv.setUint32(80, n, true);
  let o = 84;
  for (let t = 0; t < n; t++) {
    const a = f[3 * t] * 3, b = f[3 * t + 1] * 3, c = f[3 * t + 2] * 3;
    const ux = v[b] - v[a], uy = v[b + 1] - v[a + 1], uz = v[b + 2] - v[a + 2];
    const wx = v[c] - v[a], wy = v[c + 1] - v[a + 1], wz = v[c + 2] - v[a + 2];
    let nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
    const l = Math.hypot(nx, ny, nz) || 1;
    for (const x of [nx / l, ny / l, nz / l]) { dv.setFloat32(o, x, true); o += 4; }
    for (const k of [a, b, c]) for (let j = 0; j < 3; j++) { dv.setFloat32(o, v[k + j], true); o += 4; }
    o += 2;
  }
  return new Uint8Array(buf);
}

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
    t[i] = c >>> 0;
  }
  return t;
})();
function crc32(d) {
  let c = 0xffffffff;
  for (let i = 0; i < d.length; i++) c = CRC_TABLE[(c ^ d[i]) & 0xff] ^ (c >>> 8);
  return (c ^ 0xffffffff) >>> 0;
}

function zipStore(files) {
  const enc = new TextEncoder();
  const chunks = [], central = [];
  let offset = 0;
  for (const { name, data } of files) {
    const nm = enc.encode(name), crc = crc32(data);
    const lh = new DataView(new ArrayBuffer(30));
    lh.setUint32(0, 0x04034b50, true); lh.setUint16(4, 20, true); lh.setUint16(6, 0x0800, true); lh.setUint16(12, 33, true);
    lh.setUint32(14, crc, true); lh.setUint32(18, data.length, true); lh.setUint32(22, data.length, true);
    lh.setUint16(26, nm.length, true);
    chunks.push(new Uint8Array(lh.buffer), nm, data);
    const ch = new DataView(new ArrayBuffer(46));
    ch.setUint32(0, 0x02014b50, true); ch.setUint16(4, 20, true); ch.setUint16(6, 20, true); ch.setUint16(8, 0x0800, true); ch.setUint16(14, 33, true);
    ch.setUint32(16, crc, true); ch.setUint32(20, data.length, true); ch.setUint32(24, data.length, true);
    ch.setUint16(28, nm.length, true); ch.setUint32(42, offset, true);
    central.push(new Uint8Array(ch.buffer), nm);
    offset += 30 + nm.length + data.length;
  }
  const size = central.reduce((s, c) => s + c.length, 0);
  const end = new DataView(new ArrayBuffer(22));
  end.setUint32(0, 0x06054b50, true); end.setUint16(8, files.length, true); end.setUint16(10, files.length, true);
  end.setUint32(12, size, true); end.setUint32(16, offset, true);
  return new Blob([...chunks, ...central, new Uint8Array(end.buffer)], { type: 'application/zip' });
}

// Inside the claude.ai artifact viewer downloads go through the `downloads` capability
// (STL is not on its allowlist, so single parts are wrapped in a ZIP there).
const FRAMED = !!(window.claude && window.claude.use);
const dlCap = FRAMED ? window.claude.use('downloads').catch(() => null) : null;

function dlStatus(msg) {
  const el = document.getElementById('dlmsg');
  if (el) el.textContent = msg;
}

function saveBlob(blob, name) {
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 5000);
}

async function offer(blob, name) {
  if (!FRAMED) return saveBlob(blob, name);
  dlStatus('Download wird vorbereitet …');
  const dl = await dlCap;
  if (!dl) {
    dlStatus('Download ist in dieser Ansicht nicht verfügbar. Die HTML-Datei lokal öffnen.');
    return;
  }
  try {
    await dl.save({ filename: name, data: blob });
    dlStatus('');
  } catch (e) {
    const code = e && e.code;
    dlStatus(code === 'declined' ? '' : code === 'rate_limited'
      ? 'Bitte kurz warten und noch einmal klicken.'
      : 'Download nicht möglich (' + (code || 'Fehler') + ').');
  }
}

function downloadPart(id) {
  const p = DATA.parts.find((q) => q.id === id);
  if (FRAMED) offer(zipStore([{ name: p.file, data: stlBytes(p) }]), p.file.replace(/\.stl$/i, '') + '.zip');
  else offer(new Blob([stlBytes(p)], { type: 'model/stl' }), p.file);
}

function downloadAll() {
  offer(zipStore(DATA.parts.map((p) => ({ name: p.file, data: stlBytes(p) }))), 'PAHT-CF_Pruefkoerper_STL.zip');
}

const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();

const canvas = $('#view');
const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(35, 1, 1, 5000);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, canvas);
controls.enableDamping = true;

scene.add(new THREE.HemisphereLight(0xffffff, 0x445566, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(-150, -250, 400);
scene.add(sun);
const fill = new THREE.DirectionalLight(0xffffff, 0.5);
fill.position.set(200, 150, 100);
scene.add(fill);

const layerUniform = { value: 1.0 };
function partMaterial() {
  const m = new THREE.MeshStandardMaterial({ color: new THREE.Color(css('--part')), roughness: 0.75, metalness: 0.05 });
  m.onBeforeCompile = (sh) => {
    sh.uniforms.uLayers = layerUniform;
    sh.vertexShader = sh.vertexShader
      .replace('#include <common>', '#include <common>\nvarying float vZ;')
      .replace('#include <worldpos_vertex>', '#include <worldpos_vertex>\nvZ = (modelMatrix * vec4(transformed, 1.0)).z;');
    sh.fragmentShader = sh.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying float vZ;\nuniform float uLayers;')
      .replace('#include <color_fragment>',
        '#include <color_fragment>\nfloat s = step(0.5, fract(vZ / 1.2));\ndiffuseColor.rgb = mix(diffuseColor.rgb, diffuseColor.rgb * (0.78 + 0.44 * s), uLayers);');
  };
  return m;
}
const PART_MAT = partMaterial();

const helperMats = {
  load: new THREE.MeshBasicMaterial({ color: 0xe0452b }),
  pin: new THREE.MeshStandardMaterial({ color: 0xb8bec6, metalness: 0.6, roughness: 0.35 }),
  brass: new THREE.MeshStandardMaterial({ color: 0xc9a23a, metalness: 0.7, roughness: 0.35 }),
  jaw: new THREE.MeshStandardMaterial({ color: 0x2f6fd6, transparent: true, opacity: 0.28, depthWrite: false }),
  water: new THREE.MeshStandardMaterial({ color: 0x3aa0e8, transparent: true, opacity: 0.45, depthWrite: false }),
  wood: new THREE.MeshStandardMaterial({ color: 0xa97c50, roughness: 0.9 }),
};

const AX = { x: new THREE.Vector3(1, 0, 0), y: new THREE.Vector3(0, 1, 0), z: new THREE.Vector3(0, 0, 1) };

function cylinder(r, from, to, mat) {
  const a = new THREE.Vector3(...from), b = new THREE.Vector3(...to);
  const len = a.distanceTo(b);
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 40), mat);
  m.position.copy(a).add(b).multiplyScalar(0.5);
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
  return m;
}

function arrow(from, dir, len) {
  const g = new THREE.Group();
  const d = new THREE.Vector3(...dir).normalize();
  const a = new THREE.Vector3(...from);
  const shaft = cylinder(1.1, a.toArray(), a.clone().addScaledVector(d, len - 7).toArray(), helperMats.load);
  const head = new THREE.Mesh(new THREE.ConeGeometry(3.4, 8, 32), helperMats.load);
  head.position.copy(a).addScaledVector(d, len - 4);
  head.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d);
  g.add(shaft, head);
  return g;
}

function box(min, max, mat) {
  const s = max.map((v, i) => v - min[i]);
  const m = new THREE.Mesh(new THREE.BoxGeometry(...s), mat);
  m.position.set(...min.map((v, i) => v + s[i] / 2));
  return m;
}

function helpers(list) {
  const g = new THREE.Group();
  for (const h of list || []) {
    if (h.t === 'arrow') g.add(arrow(h.from, h.dir, h.len));
    else if (h.t === 'pin') g.add(cylinder(h.r, h.from, h.to, helperMats[h.mat || 'pin']));
    else if (h.t === 'box') g.add(box(h.min, h.max, helperMats[h.mat]));
  }
  return g;
}

const geoCache = new Map();
function partMesh(p) {
  if (!geoCache.has(p.id)) geoCache.set(p.id, buildGeometry(p));
  return new THREE.Mesh(geoCache.get(p.id), PART_MAT);
}

let content = new THREE.Group();
scene.add(content);
let bed = null;
let showHelpers = true;

function makeBed(w, d) {
  const g = new THREE.Group();
  const plate = new THREE.Mesh(new THREE.PlaneGeometry(w, d),
    new THREE.MeshStandardMaterial({ color: new THREE.Color(css('--bed')), roughness: 1 }));
  plate.position.set(w / 2 - 10, d / 2 - 10, -0.05);
  g.add(plate);
  const grid = new THREE.GridHelper(Math.max(w, d), Math.max(w, d) / 10, css('--grid-strong'), css('--grid'));
  grid.rotation.x = Math.PI / 2;
  grid.position.set(Math.max(w, d) / 2 - 10, Math.max(w, d) / 2 - 10, 0);
  grid.material.transparent = true;
  grid.material.opacity = 0.6;
  g.add(grid);
  return g;
}

function frame(obj, view = [0.55, -1, 0.7]) {
  const b = new THREE.Box3().setFromObject(obj);
  const c = b.getCenter(new THREE.Vector3());
  const r = b.getSize(new THREE.Vector3()).length() / 2;
  const vHalf = THREE.MathUtils.degToRad(camera.fov / 2);
  const hHalf = Math.atan(Math.tan(vHalf) * camera.aspect);
  const dist = r / Math.sin(Math.min(vHalf, hHalf)) * 1.05;
  const dir = new THREE.Vector3(...view).normalize();
  camera.position.copy(c).addScaledVector(dir, dist);
  controls.target.copy(c);
  camera.near = dist / 50;
  camera.far = dist * 20;
  camera.updateProjectionMatrix();
  controls.update();
}

function setBed(w, d) {
  if (bed) scene.remove(bed);
  bed = makeBed(w, d);
  scene.add(bed);
}

function showPart(p) {
  scene.remove(content);
  content = new THREE.Group();
  content.add(partMesh(p));
  const h = helpers(p.helpers);
  h.visible = showHelpers;
  h.name = 'helpers';
  content.add(h);
  scene.add(content);
  setBed(Math.max(p.size[0], 40) + 20, Math.max(p.size[1], 40) + 20);
  frame(content);
  renderInfo(p);
}

function showOverview() {
  scene.remove(content);
  content = new THREE.Group();
  let x = 0, y = 0, rowH = 0;
  const W = 300, gap = 10;
  for (const p of DATA.parts) {
    if (x + p.size[0] > W) { x = 0; y += rowH + gap; rowH = 0; }
    const m = partMesh(p);
    m.position.set(x, y, 0);
    content.add(m);
    x += p.size[0] + gap;
    rowH = Math.max(rowH, p.size[1]);
  }
  scene.add(content);
  setBed(W + 20, y + rowH + 20);
  frame(content, [0.3, -0.8, 1.2]);
  renderInfo(null);
}

function renderInfo(p) {
  const el = $('#info');
  if (!p) {
    el.innerHTML = `<h2>Alle Teile in Drucklage</h2>
      <p class="lead">Je ein Stück, nebeneinander auf dem Bett (Raster 10 mm). Das ist keine Druckanordnung, mit Abstand und Brim selbst anordnen.</p>
      <dl class="facts"><div><dt>Teile</dt><dd>${DATA.parts.length} Typen</dd></div>
      <div><dt>Je 1 Stück</dt><dd>${DATA.parts.reduce((s, q) => s + q.grams, 0).toFixed(0)} g</dd></div>
      <div><dt>Ganzer Plan</dt><dd>≈ ${DATA.planGrams} g + Brim/Spülen</dd></div></dl>
      <p class="note">Alle Teile mit <b>100 % Füllung</b> drucken. Gewichte aus dem Volumen bei ${DATA.density} g/cm³ (Datenblatt), der Slicer sagt es genau.</p>
      <button class="dl" type="button" data-dl="all">Alle ${DATA.parts.length} STLs als ZIP herunterladen</button>
      <p class="note" id="dlmsg" aria-live="polite"></p>
      <p class="note">Einzelne STL: Teil links wählen, Knopf unter der Beschreibung.</p>`;
    return;
  }
  const rows = p.facts.map(([k, v]) => `<div><dt>${k}</dt><dd>${v}</dd></div>`).join('');
  el.innerHTML = `<h2>${p.title}</h2><p class="lead">${p.purpose}</p>
    <dl class="facts">${rows}
      <div><dt>Maße</dt><dd>${p.size.map((v) => v.toFixed(1).replace('.', ',')).join(' × ')} mm</dd></div>
      <div><dt>Gewicht</dt><dd>${p.grams.toFixed(1).replace('.', ',')} g je Stück</dd></div>
      <div><dt>Anzahl</dt><dd>${p.count}</dd></div></dl>
    <button class="dl" type="button" data-dl="${p.id}">STL herunterladen${FRAMED ? ' (als ZIP)' : ''}</button>
    <p class="note" id="dlmsg" aria-live="polite"></p>
    <h3>So prüfen</h3><ol>${p.steps.map((s) => `<li>${s}</li>`).join('')}</ol>
    <p class="file">${p.file}</p>`;
}

function buildNav() {
  const nav = $('#nav');
  const all = document.createElement('button');
  all.textContent = 'Übersicht';
  all.dataset.id = 'all';
  nav.append(all);
  let group = null;
  for (const p of DATA.parts) {
    if (p.group !== group) {
      group = p.group;
      const h = document.createElement('span');
      h.className = 'grp';
      h.textContent = group;
      nav.append(h);
    }
    const b = document.createElement('button');
    b.textContent = p.short;
    b.dataset.id = p.id;
    nav.append(b);
  }
  nav.addEventListener('click', (e) => {
    const b = e.target.closest('button');
    if (!b) return;
    select(b.dataset.id);
  });
}

function select(id) {
  document.querySelectorAll('#nav button').forEach((b) => b.classList.toggle('on', b.dataset.id === id));
  const p = DATA.parts.find((q) => q.id === id);
  p ? showPart(p) : showOverview();
  try { history.replaceState(null, '', '#' + id); } catch (_) { /* file:// in some browsers */ }
}

$('#layers').addEventListener('change', (e) => { layerUniform.value = e.target.checked ? 1 : 0; });
$('#helpers').addEventListener('change', (e) => {
  showHelpers = e.target.checked;
  const h = content.getObjectByName('helpers');
  if (h) h.visible = showHelpers;
});
$('#reset').addEventListener('click', () => frame(content));
$('#info').addEventListener('click', (e) => {
  const b = e.target.closest('button[data-dl]');
  if (!b) return;
  b.dataset.dl === 'all' ? downloadAll() : downloadPart(b.dataset.dl);
});

function resize() {
  const r = canvas.parentElement.getBoundingClientRect();
  renderer.setSize(r.width, r.height, false);
  camera.aspect = r.width / r.height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(canvas.parentElement);

function applyTheme() {
  renderer.setClearColor(new THREE.Color(css('--view-bg')));
  PART_MAT.color.set(css('--part'));
  if (bed) {
    const cur = document.querySelector('#nav button.on');
    select(cur ? cur.dataset.id : 'all');
  }
}
addEventListener('hashchange', () => {
  const id = location.hash.slice(1);
  const cur = document.querySelector('#nav button.on');
  if (!cur || cur.dataset.id !== id) select(DATA.parts.some((p) => p.id === id) ? id : 'all');
});
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', applyTheme);

buildNav();
resize();
renderer.setClearColor(new THREE.Color(css('--view-bg')));
const start = location.hash.slice(1);
select(DATA.parts.some((p) => p.id === start) ? start : 'all');

renderer.setAnimationLoop(() => {
  controls.update();
  renderer.render(scene, camera);
});
