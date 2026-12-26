import * as T from '/three.js';

const $ = id => document.getElementById(id);
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
const HZ = 10;
const PLURAL = n => n === 1 ? '' : 's';
const get = async path => (await fetch(path)).json();

// Everything here is in metres: x is east, y is up, z is south.
const place = (n, e, h, v = new T.Vector3()) => v.set(e, h, -n);

const renderer = new T.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
$('scene').append(renderer.domElement);
const scene = new T.Scene();
const camera = new T.PerspectiveCamera(50, 1, 1, 20000);
const controls = new T.OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI * 0.495;
scene.add(new T.HemisphereLight(0xffffff, 0x8a9499, 2.1));
const sun = new T.DirectionalLight(0xffffff, 1.6);
sun.position.set(-600, 900, 500);
scene.add(sun);

const dark = matchMedia('(prefers-color-scheme: dark)');
const look = {};
function colours() {
  for (const k of ['sky', 'good', 'weak', 'lost', 'sat', 'accent', 'jam', 'ink', 'soft', 'line']) look[k] = new T.Color(css('--' + k));
  const d = dark.matches;
  look.ground = new T.Color(d ? '#27372f' : '#cbd6c6');
  look.wall = new T.Color(d ? '#5a6872' : '#b9bfc2');
  look.roof = new T.Color(d ? '#75848e' : '#d9dcdd');
  look.tree = new T.Color(d ? '#3f6147' : '#7fa07a');
  look.drone = new T.Color(d ? '#f3f6f7' : '#1c2a33');
  scene.background = look.sky;
}
colours();

// --- the site ---

const world = new T.Group();
scene.add(world);
let heightAt = () => 0;

function grid(g, reach) {
  const step = 2 * reach / (g.n - 1);
  return { step, at: (n, e) => {
    const r = Math.min(Math.max((n + reach) / step, 0), g.n - 1.001), c = Math.min(Math.max((e + reach) / step, 0), g.n - 1.001);
    const i = Math.floor(r), j = Math.floor(c), a = r - i, b = c - j;
    const v = (x, y) => g.v[x * g.n + y];
    return (v(i, j) * (1 - b) + v(i, j + 1) * b) * (1 - a) + (v(i + 1, j) * (1 - b) + v(i + 1, j + 1) * b) * a;
  } };
}

function build(map, reach) {
  world.clear();
  const flat = new T.MeshLambertMaterial({ color: look.ground });
  if (map?.ground) {
    const g = map.ground, G = grid(g, map.reach);
    heightAt = G.at;
    const p = new Float32Array(g.n * g.n * 3), ix = [];
    for (let i = 0; i < g.n; i++) for (let j = 0; j < g.n; j++) {
      p.set([-map.reach + j * G.step, g.v[i * g.n + j], map.reach - i * G.step], (i * g.n + j) * 3);
      if (i && j) { const a = i * g.n + j; ix.push(a, a - 1, a - g.n, a - g.n, a - 1, a - g.n - 1); }
    }
    const b = new T.BufferGeometry();
    b.setAttribute('position', new T.BufferAttribute(p, 3));
    b.setIndex(ix);
    b.computeVertexNormals();
    flat.side = T.DoubleSide;
    world.add(new T.Mesh(b, flat));
  } else {
    const m = new T.Mesh(new T.PlaneGeometry(reach * 8, reach * 8), flat);
    m.rotation.x = -Math.PI / 2;
    m.position.y = -0.05;
    world.add(m);
    const lines = new T.GridHelper(Math.ceil(reach / 50) * 200, Math.ceil(reach / 50) * 4, look.line, look.line);
    lines.material.transparent = true;
    lines.material.opacity = 0.6;
    world.add(lines);
  }
  if (map?.buildings.length) {
    const pos = [], col = [];
    const tri = (...v) => { for (const [n, e, h, c] of v) { pos.push(e, h, -n); col.push(c.r, c.g, c.b); } };
    for (const b of map.buildings) {
      const ring = b.o, k = ring.length;
      let turn = 0;
      for (let i = 0; i < k; i++) { const p = ring[i], q = ring[(i + 1) % k]; turn += p[0] * q[1] - q[0] * p[1]; }
      const o = turn > 0 ? ring : [...ring].reverse(), low = b.b - 2;
      for (let i = 0; i < k; i++) {
        const [n1, e1] = o[i], [n2, e2] = o[(i + 1) % k], w = look.wall, r = look.wall;
        tri([n1, e1, low, w], [n2, e2, b.r, r], [n2, e2, low, w]);
        tri([n1, e1, low, w], [n1, e1, b.r, r], [n2, e2, b.r, r]);
      }
      const flat2 = o.map(p => new T.Vector2(p[1], p[0]));
      for (const f of T.ShapeUtils.triangulateShape(flat2, [])) tri(...f.map(i => [o[i][0], o[i][1], b.r, look.roof]));
    }
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.BufferAttribute(new Float32Array(pos), 3));
    g.setAttribute('color', new T.BufferAttribute(new Float32Array(col), 3));
    g.computeVertexNormals();
    world.add(new T.Mesh(g, new T.MeshLambertMaterial({ vertexColors: true, side: T.DoubleSide })));
  }
  if (map?.trees) {
    const g = map.trees, step = 2 * map.reach / (g.n - 1), spots = [];
    for (let i = 0; i < g.n; i++) for (let j = 0; j < g.n; j++) if (g.v[i * g.n + j] > 2) spots.push([-map.reach + i * step, -map.reach + j * step, g.v[i * g.n + j]]);
    const every = Math.max(1, Math.ceil(spots.length / 9000));
    const some = spots.filter((_, i) => i % every === 0);
    const m = new T.InstancedMesh(new T.ConeGeometry(0.5, 1, 6), new T.MeshLambertMaterial({ color: look.tree }), some.length);
    const M = new T.Matrix4(), q = new T.Quaternion();
    some.forEach(([n, e, h], i) => {
      const w = Math.max(step * Math.sqrt(every) * 1.1, h * 0.4);
      m.setMatrixAt(i, M.compose(new T.Vector3(e, heightAt(n, e) + h / 2, -n), q, new T.Vector3(w, h, w)));
    });
    world.add(m);
  }
}

// --- drones, trails and links ---

let about, drones = [], frames = [], over = false, chosen = 0, mapData = null, reach = 200;
const actors = new T.Group();
scene.add(actors);

function model() {
  const g = new T.Group(), m = new T.MeshLambertMaterial({ color: look.drone });
  g.add(new T.Mesh(new T.BoxGeometry(0.5, 0.16, 0.7), m));
  for (const [x, z] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const arm = new T.Mesh(new T.BoxGeometry(0.75, 0.07, 0.07), m);
    arm.position.set(x * 0.32, 0, z * 0.32);
    arm.rotation.y = -Math.atan2(z, x);
    const prop = new T.Mesh(new T.CylinderGeometry(0.33, 0.33, 0.03, 18), m);
    prop.position.set(x * 0.6, 0.1, z * 0.6);
    g.add(arm, prop);
  }
  const nose = new T.Mesh(new T.ConeGeometry(0.16, 0.35, 8), new T.MeshLambertMaterial({ color: look.accent }));
  nose.rotation.x = -Math.PI / 2;
  nose.position.z = -0.5;
  g.add(nose);
  return g;
}

const TRAIL = 60 * HZ;
function tag(text) {
  const t = document.createElement('span');
  t.className = 'tag';
  t.textContent = text;
  $('tags').append(t);
  return t;
}

function setStage() {
  actors.clear();
  $('tags').replaceChildren();
  drones = [];
  for (let i = 1; i <= about.drones; i++) {
    const body = model();
    body.traverse(o => { o.userData.id = i; });
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.BufferAttribute(new Float32Array(TRAIL * 3), 3));
    const trail = new T.Line(g, new T.LineBasicMaterial({ color: look.ink, transparent: true, opacity: 0.55 }));
    trail.frustumCulled = false;
    const stem = new T.Line(new T.BufferGeometry().setAttribute('position', new T.BufferAttribute(new Float32Array(6), 3)), new T.LineBasicMaterial({ color: look.soft, transparent: true, opacity: 0.45 }));
    stem.frustumCulled = false;
    actors.add(body, trail, stem);
    drones.push({ id: i, body, trail, stem, tag: tag(i), at: new T.Vector3() });
  }
  const [gn, ge, gh] = about.ground, base = heightAt(gn, ge);
  const mast = new T.Mesh(new T.CylinderGeometry(0.6, 1.2, Math.max(gh - base, 2), 10), new T.MeshLambertMaterial({ color: look.accent }));
  place(gn, ge, (base + Math.max(gh, base + 2)) / 2, mast.position);
  actors.add(mast);
  drones.ground = { at: place(gn, ge, Math.max(gh, base + 2)), tag: tag('Ground') };
  setHunt();
}

// Lines of any thickness, whose ends move. Drawn solid, and faintly through whatever hides them.
class Lines {
  constructor(most, colour, dashed) {
    this.most = most;
    this.geometry = new T.LineSegmentsGeometry();
    this.geometry.setPositions(new Float32Array(most * 6));
    this.geometry.setColors(new Float32Array(most * 6));
    const base = { linewidth: 2.2, vertexColors: true, dashed: !!dashed, dashSize: 6, gapSize: 5 };
    this.meshes = [1, 0.3].map(opacity => {
      const m = new T.LineSegments2(this.geometry, new T.LineMaterial({ ...base, opacity, transparent: opacity < 1, depthTest: opacity === 1 }));
      m.frustumCulled = false;
      scene.add(m);
      return m;
    });
    this.meshes[0].computeLineDistances();
    this.colour = colour;
    this.begin();
  }
  begin() { this.n = 0; }
  add(A, B, colour = look[this.colour]) {
    if (this.n >= this.most) return;
    const at = this.geometry.attributes, k = this.n++ * 6;
    at.instanceStart.data.array.set([A.x, A.y, A.z, B.x, B.y, B.z], k);
    at.instanceColorStart.data.array.set([colour.r, colour.g, colour.b, colour.r, colour.g, colour.b], k);
    at.instanceDistanceStart.data.array.set([0, A.distanceTo(B)], k / 3);
  }
  end() {
    const at = this.geometry.attributes;
    for (const n of ['instanceStart', 'instanceColorStart', 'instanceDistanceStart']) at[n].data.needsUpdate = true;
    this.geometry.instanceCount = this.n;
  }
}
const links = new Lines(4000, 'good'), dead = new Lines(4000, 'lost', true), beams = new Lines(512, 'sat');
const far = new T.Vector3();

const node = id => id === 0 ? drones.ground.at : drones[id - 1]?.at;

function drawLinks(k) {
  // The last second of traffic, so that a link does not flicker between packets.
  const sum = new Map(), route = new Map();
  for (let i = Math.max(0, k - HZ + 1); i <= k; i++) {
    for (const [a, b, ok, bad] of frames[i].l) { const s = sum.get(a * 1000 + b) || [a, b, 0, 0]; s[2] += ok; s[3] += bad; sum.set(a * 1000 + b, s); }
    for (const [id, how, ms] of frames[i].r) route.set(id, [how, ms]);
  }
  for (const l of [links, dead, beams]) l.begin();
  for (const [a, b, ok, bad] of sum.values()) {
    const A = node(a), B = node(b);
    if (!A || !B) continue;
    if (ok) links.add(A, B, ok / (ok + bad) >= 0.9 ? look.good : look.weak);
    else dead.add(A, B);
  }
  const sky = skyAt(k), long = Math.max(120, reach * 0.6);
  for (const [id, [how]] of route) {
    const A = node(id);
    if (how !== 'satellite' || !A) continue;
    const dot = (sky[id] || []).find(x => x[4]);
    const az = (dot ? dot[1] : 0) * Math.PI / 180, el = (dot ? dot[2] : 90) * Math.PI / 180;
    far.set(Math.cos(el) * Math.sin(az), Math.sin(el), -Math.cos(el) * Math.cos(az)).multiplyScalar(long).add(A);
    beams.add(A, far);
  }
  for (const l of [links, dead, beams]) l.end();
  return route;
}

function skyAt(k) {
  for (let i = k; i >= Math.max(0, k - 25); i--) if (frames[i].s) return Object.fromEntries(frames[i].s);
  return {};
}

// --- the search for a jammer ---

const hunt = new T.Group();
scene.add(hunt);
const tiles = new T.InstancedMesh(new T.PlaneGeometry(1, 1).rotateX(-Math.PI / 2), new T.MeshBasicMaterial({ transparent: true, opacity: 0.55, depthWrite: false }), 1500);
tiles.frustumCulled = false;
const ring = new Lines(96, 'jam');
let shownMap = null;
function setHunt() {
  hunt.clear();
  tiles.count = 0;
  hunt.add(tiles);
  shownMap = null;
  for (const e of document.querySelectorAll('.jam')) e.hidden = !about.search;
  const known = about.jammers || [];
  $('truthbox').hidden = !known.length;
  // Without a search there is nothing to give away.
  if (!about.search) $('truth').checked = true;
  drones.jammers = known.map(([n, e, h]) => {
    const post = new T.Mesh(new T.ConeGeometry(5, 16, 4), new T.MeshLambertMaterial({ color: look.jam }));
    place(n, e, h + 8, post.position);
    hunt.add(post);
    const t = tag('Jammer');
    return { at: place(n, e, h + 16), tag: t, post };
  });
}
const jamsGps = () => (about.jammers || []).some(j => j[4] > -200);
function drawHunt(k) {
  for (const j of drones.jammers) j.post.visible = $('truth').checked;
  let m = null;
  for (let i = k; i >= Math.max(0, k - 25) && !m; i--) m = frames[i].m;
  if (!m || m === shownMap) return m;
  shownMap = m;
  const M = new T.Matrix4(), q = new T.Quaternion(), size = new T.Vector3(m.side * 0.94, 1, m.side * 0.94), c = new T.Color();
  // With no readings there is no map yet.
  tiles.count = m.n ? m.c.length : 0;
  m.c.forEach(([n, e, h, share], i) => {
    // Stand clear of sloping ground.
    const top = Math.max(h, ...[-1, 1].flatMap(a => [-1, 1].map(b => heightAt(n + a * m.side / 2, e + b * m.side / 2))));
    tiles.setMatrixAt(i, M.compose(place(n, e, top + 1.5), q, size));
    tiles.setColorAt(i, c.copy(look.ground).lerp(look.jam, 0.25 + 0.75 * Math.sqrt(share)));
  });
  tiles.instanceMatrix.needsUpdate = true;
  if (tiles.instanceColor) tiles.instanceColor.needsUpdate = true;
  const [n, e, r, p] = m.e, spots = [...Array(65).keys()].map(i => {
    const a = i / 64 * 2 * Math.PI, x = n + r * Math.cos(a), y = e + r * Math.sin(a);
    return place(x, y, heightAt(x, y) + 3);
  });
  ring.begin();
  for (let i = 0; i < 64 && m.n; i++) ring.add(spots[i], spots[i + 1]);
  ring.end();
  $('guess').hidden = false;
  const seen = about.jammers.length ? Math.min(...about.jammers.map(j => Math.hypot(j[0] - n, j[1] - e))) : 0;
  $('guess').textContent = m.n ? `Best guess: within ${r} m, sending about ${p} dBm. From ${m.n} reading${PLURAL(m.n)}.` + (m.gj && m.gj[0] > 0.9 ? ` It also jams GPS, at about ${m.gj[1]} dBm.` : '') + ($('truth').checked ? ` Really ${seen.toFixed(0)} m off.` : '') : 'No readings yet.';
  return m;
}

// --- time ---

let t = 0, playing = true, live = false, last = performance.now();
const length = () => frames.length ? frames[frames.length - 1].t : 0;
const clock = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
function index(time) {
  let lo = 0, hi = frames.length - 1;
  while (lo < hi) { const mid = (lo + hi + 1) >> 1; if (frames[mid].t <= time) lo = mid; else hi = mid - 1; }
  return lo;
}

const marks = [];
const KIND = { crashed: '--lost', near_miss: '--lost', gps_lost: '--lost', flying_on: '--good', backing_out: '--weak', heading_home: '--soft', search_over: '--lost', avoiding: '--weak', route_change: '--sat', scheduled: '--soft', warning: '--soft', autopilot: '--lost' };
function words([, n, kind, text]) {
  const who = n ? `Drone ${n}` : 'Ground station';
  if (kind === 'crashed') return `${who} crashed: ${text}`;
  if (kind === 'near_miss') return `${who} ${text}`;
  if (kind === 'gps_lost') return `${who} lost GPS`;
  if (kind === 'flying_on') return `${who} flies on: ${text}`;
  if (kind === 'backing_out') return `${who} turns back: ${text}`;
  if (kind === 'heading_home') return `${who} goes home: ${text}`;
  if (kind === 'search_over') return `${who} is landing: ${text}`;
  if (kind === 'avoiding') return `${who} gives way: ${text}`;
  if (kind === 'route_change') {
    const m = text.match(/^(\d+) to (\d+): \w+ -> (\w+)/);
    return m ? `${who} now uses ${m[3]} to reach ${m[2] === '0' ? 'the ground' : 'drone ' + m[2]}` : text;
  }
  return n || kind !== 'warning' ? `${who}: ${text}` : text;
}
function drawMarks() {
  const end = length() || 1;
  $('marks').replaceChildren(...marks.map(m => {
    const b = document.createElement('b');
    b.style.left = `${m[0] / end * 100}%`;
    b.style.background = `var(${KIND[m[2]] || KIND.warning})`;
    b.title = `${clock(m[0])}  ${words(m)}`;
    b.onclick = () => { t = Math.max(0, m[0] - 3); live = false; };
    return b;
  }));
}

const turn = new T.Euler(0, 0, 0, 'YXZ');
let shownLog = '';
function draw(k, blend) {
  const f = frames[k], g = frames[Math.min(k + 1, frames.length - 1)];
  drones.forEach((d, i) => {
    const a = f.d[i], b = g.d[i];
    if (!a) return;
    place(a[0] + (b[0] - a[0]) * blend, a[1] + (b[1] - a[1]) * blend, a[2] + (b[2] - a[2]) * blend, d.at);
    d.body.position.copy(d.at);
    turn.set(a[4] * Math.PI / 180, -a[5] * Math.PI / 180, -a[3] * Math.PI / 180);
    d.body.quaternion.setFromEuler(turn);
    // Drawn larger than life when far away, so that it can still be seen.
    d.body.scale.setScalar(Math.max(1, camera.position.distanceTo(d.at) / 55));
    const p = d.trail.geometry.attributes.position, from = Math.max(0, k - TRAIL + 2);
    let n = 0;
    for (let j = from; j <= k; j++) { const q = frames[j].d[i]; p.setXYZ(n++, q[1], q[2], -q[0]); }
    p.setXYZ(n++, d.at.x, d.at.y, d.at.z);
    p.needsUpdate = true;
    d.trail.geometry.setDrawRange(0, n);
    const s = d.stem.geometry.attributes.position;
    s.setXYZ(0, d.at.x, d.at.y, d.at.z);
    s.setXYZ(1, d.at.x, heightAt(-d.at.z, d.at.x), d.at.z);
    s.needsUpdate = true;
    const blind = drones.gps && !drones.gps[i] && a[9];
    d.tag.textContent = blind ? `${d.id} no GPS` : d.id;
    d.tag.className = 'tag' + (a[10] || blind ? ' crashed' : d.id === chosen ? ' on' : '');
  });
  const route = drawLinks(k);
  const jam = drawHunt(k);
  if (jam) { drones.noise = jam.z; drones.gps = jam.g; }
  if (chosen) details(k, route);
  const recent = marks.filter(m => m[0] <= f.t && m[0] > f.t - 6).slice(-4);
  const key = recent.map(m => m.join()).join('|');
  if (key !== shownLog) {
    shownLog = key;
    $('log').replaceChildren(...recent.map(m => {
      const li = document.createElement('li'), time = document.createElement('time');
      time.textContent = clock(m[0]);
      li.append(time, words(m));
      return li;
    }));
  }
}

const lastRoute = {};
function details(k, route) {
  const d = frames[k].d[chosen - 1], ground = heightAt(d[0], d[1]);
  if (route.has(chosen)) lastRoute[chosen] = route.get(chosen);
  const r = lastRoute[chosen];
  const rows = [
    ['State', d[10] ? 'Crashed' : d[9] ? d[8] : 'On the ground, motors off'],
    ['Above ground', `${(d[2] - ground).toFixed(1)} m`],
    ['Speed', `${d[6].toFixed(1)} m/s`],
    ['Battery', `${d[7].toFixed(1)} V`],
    ['Last packet by', r ? (r[0] === 'mesh' ? 'Mesh' : 'Satellite') : 'None yet'],
    ['Its delay', r ? `${r[1].toFixed(0)} ms` : 'None yet'],
  ];
  if (drones.noise) rows.push(['Radio noise', `${drones.noise[chosen - 1]} dBm`]);
  if (drones.gps && jamsGps()) rows.push(['GPS', drones.gps[chosen - 1] ? 'Working' : 'Jammed']);
  const dots = skyAt(k)[chosen];
  if (dots) rows.push(['Satellite', dots.find(x => x[4])?.[0] || 'None in view']);
  $('who').textContent = `Drone ${chosen}`;
  $('facts').replaceChildren(...rows.flatMap(([a, b]) => { const x = document.createElement('dt'), y = document.createElement('dd'); x.textContent = a; y.textContent = b; return [x, y]; }));
  $('dome').hidden = $('domekey').hidden = !dots;
  if (dots) dome(dots);
}

function dome(dots) {
  const c = $('dome').getContext('2d'), R = 160;
  c.clearRect(0, 0, 360, 360);
  c.save();
  c.translate(180, 180);
  c.strokeStyle = css('--line');
  c.lineWidth = 2;
  for (const r of [1, 2 / 3, 1 / 3]) { c.beginPath(); c.arc(0, 0, R * r, 0, 7); c.stroke(); }
  c.fillStyle = css('--soft');
  c.font = '24px system-ui';
  c.textAlign = 'center';
  c.fillText('N', 0, -R + 26);
  for (const [, az, el, hidden, used] of dots) {
    const r = R * (90 - el) / 90, a = az * Math.PI / 180, x = r * Math.sin(a), y = -r * Math.cos(a);
    c.beginPath();
    c.arc(x, y, used ? 11 : 7, 0, 7);
    c.strokeStyle = c.fillStyle = used ? css('--sat') : css('--soft');
    c.lineWidth = 3;
    if (hidden) c.stroke(); else c.fill();
  }
  c.restore();
}

const spot = new T.Vector3();
function tags() {
  const w = innerWidth, h = innerHeight;
  for (const d of [...drones, drones.ground, ...(drones.jammers || [])]) {
    spot.copy(d.at).project(camera);
    const out = spot.z > 1 || Math.abs(spot.x) > 1.05 || Math.abs(spot.y) > 1.05;
    d.tag.hidden = out || (d.post && !d.post.visible);
    if (!out) d.tag.style.transform = `translate(${((spot.x + 1) / 2 * w).toFixed(1)}px, ${((1 - spot.y) / 2 * h - 14).toFixed(1)}px) translate(-50%, -100%)`;
  }
}

function pick(id) {
  chosen = id;
  $('info').hidden = !id;
}

let count = 0, since = performance.now();
window.fps = 0;
function loop(now) {
  requestAnimationFrame(loop);
  const dt = Math.min((now - last) / 1000, 0.25);
  last = now;
  count++;
  if (now - since > 1000) { window.fps = count * 1000 / (now - since); count = 0; since = now; }
  if (frames.length > 1) {
    const end = length();
    if (live && !over) t += Math.max(0, end - 0.3 - t) * Math.min(1, dt * 4) + 0;
    else if (playing) t = Math.min(end, t + dt * Number($('speed').value));
    t = Math.min(Math.max(t, frames[0].t), end);
    const k = index(t), next = frames[Math.min(k + 1, frames.length - 1)];
    const gap = next.t - frames[k].t;
    draw(k, gap > 0 ? Math.min(1, (t - frames[k].t) / gap) : 0);
    if (document.activeElement !== $('slide') || !sliding) $('slide').value = t;
    $('clock').title = `${Math.round(window.fps)} pictures a second`;
    $('clock').textContent = `${clock(t)} / ${clock(end)}`;
  }
  controls.update();
  renderer.render(scene, camera);
  if (drones.length) tags();
}

// --- controls ---

let sliding = false;
$('slide').oninput = e => { t = Number(e.target.value); live = false; press(); };
$('slide').onpointerdown = () => { sliding = true; };
addEventListener('pointerup', () => { sliding = false; });
function press() {
  $('play').textContent = playing ? 'Pause' : 'Play';
  $('live').setAttribute('aria-pressed', live && !over);
  $('live').hidden = over;
}
$('play').onclick = () => {
  live = false;
  if (t >= length() - 0.05) { t = 0; playing = true; } else playing = !playing;
  press();
};
$('live').onclick = () => { live = !live; playing = true; press(); };
$('truth').onchange = () => { shownMap = null; };
$('close').onclick = () => pick(0);
addEventListener('keydown', e => {
  if (e.target.matches('input, select, button')) return;
  if (e.key === ' ') { e.preventDefault(); $('play').click(); }
  if (e.key === 'Escape') pick(0);
  const n = Number(e.key);
  if (n >= 1 && n <= drones.length) pick(n);
});
let down = null;
renderer.domElement.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
renderer.domElement.addEventListener('pointerup', e => {
  if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
  // The nearest drone on screen, which is easier to hit than its small body.
  let best = [30, 0];
  for (const d of drones) {
    spot.copy(d.at).project(camera);
    if (spot.z > 1) continue;
    const gap = Math.hypot((spot.x + 1) / 2 * innerWidth - e.clientX, (1 - spot.y) / 2 * innerHeight - e.clientY);
    if (gap < best[0]) best = [gap, d.id];
  }
  pick(best[1]);
});
function size() {
  camera.aspect = innerWidth / innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(innerWidth, innerHeight);
}
addEventListener('resize', size);
size();

// --- data ---

function frameView() {
  // Look at all the places the drones have started from, and the ground station.
  const d = frames[0].d, all = [...d.map(p => [p[0], p[1]]), about.ground];
  for (const f of [frames[frames.length >> 1], frames[frames.length - 1]]) all.push(...f.d.map(p => [p[0], p[1]]));
  const mid = [0, 1].map(i => (Math.min(...all.map(p => p[i])) + Math.max(...all.map(p => p[i]))) / 2);
  const wide = Math.max(60, ...all.map(p => Math.hypot(p[0] - mid[0], p[1] - mid[1])));
  place(mid[0], mid[1], heightAt(...mid) + 15, controls.target);
  camera.position.copy(controls.target).add(new T.Vector3(wide * 0.5, wide * 1.15, wide * 1.7));
  camera.far = Math.max(8000, reach * 10);
  camera.updateProjectionMatrix();
}

dark.addEventListener('change', () => { colours(); if (about) { build(mapData, reach); setStage(); } });

async function start() {
  while (!(about = await get('/about').catch(() => null))) await new Promise(r => setTimeout(r, 400));
  mapData = await get('/map');
  $('name').textContent = about.name;
  document.title = `${about.name} - DroneMesh`;
  $('satkey').hidden = !about.satellites;
  live = true;
  let framed = 0;
  for (;;) {
    let r;
    try { r = await get(`/frames?from=${frames.length}`); } catch { $('sub').textContent = 'The simulator has stopped. You can still look back.'; if (!over) { over = true; press(); } return; }
    if (r.frames.length) {
      let fresh = false;
      for (const f of r.frames) { frames.push(f); if (f.x) { marks.push(...f.x); fresh = true; } }
      if (!framed) { reach = mapData?.reach || 200; for (const p of frames[frames.length - 1].d) reach = Math.max(reach, Math.abs(p[0]) * 1.3, Math.abs(p[1]) * 1.3); build(mapData, reach); setStage(); requestAnimationFrame(loop); }
      if (framed < 3 || (r.over && framed < 4 && frames.length >= r.total)) { if (chosen === 0) frameView(); framed = r.over && frames.length >= r.total ? 4 : framed + 1; }
      $('slide').max = length();
      if (fresh || !over) drawMarks();
      $('wait').hidden = true;
    }
    if (r.over && frames.length >= r.total && !over) {
      over = true;
      if (live && t < 1) live = false;
      press();
    }
    const many = `${about.drones} drone${about.drones > 1 ? 's' : ''}, seed ${about.seed}`;
    $('sub').textContent = over ? `${many}. Finished.` : `${many}. Running.`;
    if (over) return;
    await new Promise(x => setTimeout(x, r.frames.length >= 600 ? 0 : 200));
  }
}
press();
start();
