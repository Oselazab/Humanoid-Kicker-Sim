/* Slides with one live 3D scene behind them. Every movement is a replay of a recorded simulation
   (demo/tools/record.py) or computed here from the leg formulas. No server, no internet.
   ?still=1 stops the clock; tests and the PDF then call demo.seek(slide, seconds). ?auto=1 loops. */
(() => {
'use strict';
const T = THREE, W = 1920, H = 1080, RAD = Math.PI / 180;
const opt = new URLSearchParams(location.search), STILL = opt.has('still'), AUTO = opt.has('auto');
const $ = s => document.querySelector(s), $$ = s => [...document.querySelectorAll(s)];
const clamp = (v, a, b) => Math.min(b, Math.max(a, v)), mix = (a, b, t) => a + (b - a) * t;
const ease = t => { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); };
const C = { ball: 0xe3e829, red: 0xd8402f, ink: 0x10231a };
const FIELD = { L: 2.362, W: 1.143, goal: 0.28 }, L1 = 85, L2 = 85;
const raw = s => { const b = atob(s), u = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i); return u.buffer; };
const i16 = s => new Int16Array(raw(s));

/* ---------- recorded runs ---------- */
const JOINTS = RUNS.kick.joints, LINKS = RUNS.kick.links, BALL = 11;
class Run {
  constructor(d) {
    Object.assign(this, { fps: d.fps, n: d.n, dur: (d.n - 1) / d.fps, pos: i16(d.pos), quat: i16(d.quat), tilt: i16(d.tilt), q: i16(d.q) });
  }
  at(t) { const f = clamp(t * this.fps, 0, this.n - 1), i = Math.min(this.n - 2, f | 0); return [i, f - i]; }
  p(link, t, out = new T.Vector3()) {
    const [i, s] = this.at(t), a = (i * 12 + link) * 3, b = a + 36, P = this.pos;
    return out.set(mix(P[a], P[b], s), mix(P[a + 1], P[b + 1], s), mix(P[a + 2], P[b + 2], s)).multiplyScalar(1e-4);
  }
  r(link, t, out = new T.Quaternion()) {
    const [i, s] = this.at(t), a = (i * 12 + link) * 4, b = a + 48, Q = this.quat;
    const g = k => new T.Quaternion(Q[k + 1], Q[k + 2], Q[k + 3], Q[k]).normalize();
    return out.copy(g(a)).slerp(g(b), s);
  }
  tiltAt(t) { const [i, s] = this.at(t); return mix(this.tilt[i], this.tilt[i + 1], s) / 100; }
}
const runs = { kick: new Run(RUNS.kick), show: new Run(RUNS.show), match: new Run(RUNS.match) };

/* ---------- numbers in the text come from the same data ---------- */
const M = MATCHES.matches, won = M.filter(m => m.result === 'goal').length, kb = t => runs.kick.p(BALL, t);
const num = {
  goals: won, matches: M.length, looks: MATCHES.error.looks.toLocaleString('en'),
  kicksUp: RUNS.robust.variants.filter(v => v.ok).length, up200: RUNS.robust.mass.find(m => m.extra_g === 200).up,
  kickSpeed: RUNS.kick.ball_speed.toFixed(1), kickRoll: kb(0).distanceTo(kb(99)).toFixed(1),
  kickTilt: (Math.max(...runs.kick.tilt) / 100).toFixed(0),
  ballErr: MATCHES.error.ball_mm.median.toFixed(0), robotErr: MATCHES.error.robot_mm.median.toFixed(0),
};
$$('[data-v]').forEach(e => { e.textContent = num[e.dataset.v]; });
if (window.TEAM && TEAM.length) $('#team').textContent = TEAM.join(', ');

/* ---------- 3D scene ---------- */
const canvas = $('#gl'); let gl = null;
try { gl = new T.WebGLRenderer({ canvas, antialias: true, alpha: true, preserveDrawingBuffer: STILL }); }
catch (e) { document.body.classList.add('no3d'); }
const scene = new T.Scene(), cam = new T.PerspectiveCamera(30, W / H, 0.05, 30); cam.up.set(0, 0, 1);
const robot = {}, ball = new T.Mesh(new T.SphereGeometry(0.0325, 40, 24), new T.MeshStandardMaterial({ color: 0xd9ec3a, roughness: 0.75 }));
const field = new T.Group(), rig = new T.Group(), sun = new T.DirectionalLight(0xffffff, 2.3), pitch = new T.Group();
const mats = {
  metal: new T.MeshStandardMaterial({ color: 0xcdd3d4, metalness: 0.55, roughness: 0.42, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }),
  servo: new T.MeshStandardMaterial({ color: 0x20262b, metalness: 0.1, roughness: 0.5, polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1 }),
  horn: new T.MeshStandardMaterial({ color: 0xf2f2ee, roughness: 0.6 }),
};
const edge = new T.LineBasicMaterial({ color: C.ink, transparent: true, opacity: 0.55 });
const hipServo = mats.servo.clone();
const tex = src => { const t = new T.TextureLoader().load(src); t.colorSpace = T.SRGBColorSpace; t.anisotropy = 8; return t; };
const plane = (w, h, mat, x, y, z) => { const m = new T.Mesh(new T.PlaneGeometry(w, h), mat); m.position.set(x, y, z); return m; };
let rings = [];

function build() {
  gl.shadowMap.enabled = true; gl.shadowMap.type = T.PCFShadowMap; gl.toneMapping = T.ACESFilmicToneMapping; gl.toneMappingExposure = 1.05;
  scene.environment = new T.PMREMGenerator(gl).fromScene(new T.RoomEnvironment(), 0.04).texture;
  scene.environmentRotation.set(Math.PI / 2, 0, 0); scene.environmentIntensity = 0.55;
  sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.002;
  scene.add(sun, sun.target);

  for (const [name, parts] of Object.entries(ROBOT.links)) {
    const g = robot[name] = new T.Group(); scene.add(g);
    for (const [kind, d] of Object.entries(parts)) {
      const v = Float32Array.from(i16(d.v), x => x * ROBOT.step), at = new T.BufferAttribute(v, 3), all = new Uint16Array(raw(d.f)), part = [[], []];
      for (let i = 0; i < all.length; i += 3) part[name === 'torso' && kind === 'servo' && v[all[i] * 3 + 1] < 0 && v[all[i] * 3 + 2] < .05 ? 1 : 0].push(all[i], all[i + 1], all[i + 2]);
      part.forEach((index, right) => {            // the right hip servo gets its own colour
        if (!index.length) return;
        const geo = new T.BufferGeometry(); geo.setAttribute('position', at); geo.setIndex(index);
        const m = new T.Mesh(T.toCreasedNormals(geo, 32 * RAD), right ? hipServo : mats[kind]); m.castShadow = m.receiveShadow = true;
        g.add(m, new T.LineSegments(new T.EdgesGeometry(geo, 32), edge));
      });
    }
  }
  const pack = new T.Mesh(new T.BoxGeometry(0.022, 0.042, 0.078), new T.MeshStandardMaterial({ color: 0x2b63b8, roughness: 0.5 }));
  pack.position.set(0.019, -0.025, 0.067); pack.castShadow = true;
  const tag = plane(0.08, 0.08, new T.MeshStandardMaterial({ map: tex(ROBOT.images.m10), roughness: 0.9, side: T.DoubleSide }), 0.019, 0, 0.192);
  tag.rotation.z = -Math.PI / 2; robot.torso.add(pack, tag);
  ball.castShadow = true; scene.add(ball);

  // one ring per joint, on the parent link
  const ringMat = new T.MeshBasicMaterial({ color: C.ball }), ring = new T.TorusGeometry(0.019, 0.0022, 10, 48);
  for (const [l, p] of [['torso', [0, .051, 0]], ['torso', [0, -.051, 0]], ['thigh_l', [0, 0, -.085]], ['thigh_r', [0, 0, -.085]], ['shin_l', [0, 0, -.085]], ['shin_r', [0, 0, -.085]],
    ['torso', [.009, .097, .141]], ['torso', [.009, -.097, .141]], ['upper_arm_l', [0, .038, -.0854]], ['upper_arm_r', [0, -.038, -.0854]]]) {
    const m = new T.Mesh(ring, ringMat); m.rotation.x = Math.PI / 2; m.position.set(...p); m.position.y += Math.sign(p[1] || (l.endsWith('_l') ? 1 : -1)) * 0.03;
    robot[l].add(m); rings.push(m);
  }

  // field
  const mat = plane(FIELD.L, FIELD.W, new T.MeshStandardMaterial({ map: tex(ROBOT.images.mat), color: 0x9aa39a, roughness: 1, envMapIntensity: .5 }), FIELD.L / 2, FIELD.W / 2, 0); mat.receiveShadow = true; field.add(mat);
  const wall = new T.MeshStandardMaterial({ color: 0xf4f6f1, roughness: 0.8 }), box = (sx, sy, sz, x, y, z, m = wall) => { const b = new T.Mesh(new T.BoxGeometry(sx, sy, sz), m); b.position.set(x, y, z); b.receiveShadow = b.castShadow = true; field.add(b); return b; };
  const see = new T.MeshStandardMaterial({ color: 0xf4f6f1, transparent: true, opacity: 0.16, depthWrite: false });
  box(FIELD.L + 0.04, 0.02, 0.2, FIELD.L / 2, FIELD.W + 0.01, 0.1); box(0.02, FIELD.W, 0.2, -0.01, FIELD.W / 2, 0.1); box(0.02, FIELD.W, 0.2, FIELD.L + 0.01, FIELD.W / 2, 0.1);
  box(FIELD.L + 0.04, 0.02, 0.2, FIELD.L / 2, -0.01, 0.1, see).castShadow = false;
  box(0.004, FIELD.goal * 2, 0.2, FIELD.L - 0.002, FIELD.W / 2, 0.1, new T.MeshStandardMaterial({ color: C.ball, roughness: 0.8 }));
  [[.12, .11], [2.242, .11], [2.242, 1.033], [.12, 1.033]].forEach((p, i) => field.add(plane(.12, .12, new T.MeshStandardMaterial({ map: tex(ROBOT.images['m' + i]), roughness: 0.9 }), ...p, 0.001)));
  scene.add(field);

  // overhead camera with its view, and the laptop
  const dark = new T.MeshStandardMaterial({ color: 0x1b2024, roughness: 0.5 }), eye = new T.Vector3(1.181, .5715, 2), cb = new T.Mesh(new T.BoxGeometry(.13, .05, .05), dark); cb.position.copy(eye);
  const hx = 2 * Math.tan(37.9 / 2 * RAD) * 16 / 9, hy = 2 * Math.tan(37.9 / 2 * RAD), cs = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => new T.Vector3(eye.x + a * hx, eye.y + b * hy, 0.003)), v = [];
  cs.forEach((c, i) => v.push(eye, c, c, cs[(i + 1) % 4]));
  rig.add(cb, new T.LineSegments(new T.BufferGeometry().setFromPoints(v), new T.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.6 })));
  const base = new T.Mesh(new T.BoxGeometry(.36, .25, .018), dark), lid = new T.Mesh(new T.BoxGeometry(.36, .012, .24), dark), scr = plane(.33, .205, new T.MeshBasicMaterial({ map: tex(ROBOT.images.mat) }), 0, -.0075, 0);
  base.position.set(.4, -.5, .01); lid.position.set(.4, -.36, .13); lid.rotation.x = -.18; scr.rotation.x = Math.PI / 2; lid.add(scr); rig.add(base, lid);
  scene.add(rig);

  const chalk = new T.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.5 });
  const floor = plane(12, 12, new T.ShadowMaterial({ opacity: 0.3 }), 0, 0, 0); floor.receiveShadow = true; scene.add(floor); floor.name = 'floor';
  const circ = new T.Mesh(new T.RingGeometry(.292, .3, 128), chalk); circ.position.z = .0005; pitch.add(circ); scene.add(pitch);
}

/* poses */
const Yq = a => new T.Quaternion(0, Math.sin(a / 2), 0, Math.cos(a / 2));
const TREE = [['thigh', 'torso', [0, .051, 0], 0], ['shin', 'thigh', [0, 0, -.085], 2], ['foot', 'shin', [0, 0, -.085], 4], ['upper_arm', 'torso', [.00891, .09664, .141], 6], ['forearm', 'upper_arm', [.00003, .0384, -.08535], 8]];
function pose(q, base, spread = 0) {           // q: 10 joint angles in rad, base: torso position
  const w = { torso: [new T.Vector3(...base), 0] };
  for (const [name, up, o, j] of TREE) for (const s of [0, 1]) {
    const [p, a] = w[name === 'thigh' || name === 'upper_arm' ? 'torso' : up + (s ? '_r' : '_l')], sg = s ? -1 : 1;
    const v = new T.Vector3(o[0], o[1] * sg, o[2]).applyQuaternion(Yq(a)); w[name + (s ? '_r' : '_l')] = [p.clone().add(v), a + (q[j + s] || 0)];
  }
  const out = { thigh: [0, .05, -.02], shin: [0, .05, -.05], foot: [.0, .05, -.085], upper_arm: [0, .06, .01], forearm: [0, .075, -.03] };
  for (const [n, [p, a]] of Object.entries(w)) {
    const o = out[n.replace(/_[lr]$/, '')], g = robot[n]; if (!g) continue;
    g.position.copy(p); g.quaternion.copy(Yq(a));
    if (o) g.position.add(new T.Vector3(o[0], o[1] * (n.endsWith('_r') ? -1 : 1), o[2]).multiplyScalar(spread));
  }
}
function play(run, t, dx = 0, dy = 0) {
  if (!gl) return;
  LINKS.forEach((n, i) => { const g = i === BALL ? ball : robot[n]; run.p(i, t, g.position); g.position.x += dx; g.position.y += dy; run.r(i, t, g.quaternion); });
}

/* camera: position, target, field of view, shift of the picture centre in px */
const view = { pos: new T.Vector3(1, -1, .5), tgt: new T.Vector3(), fov: 30, sx: 0, sy: 0 }, orbit = { yaw: 0, pitch: 0 };
let snap = true;
function look(pos, tgt, fov, sx = 0, sy = 0, rate = 5, dt = 0) {
  const k = snap || STILL ? 1 : 1 - Math.exp(-rate * dt);
  view.pos.lerp(new T.Vector3(...pos), k); view.tgt.lerp(new T.Vector3(...tgt), k); view.fov = mix(view.fov, fov, k); view.sx = mix(view.sx, sx, k); view.sy = mix(view.sy, sy, k);
}
function show(o = {}) {                        // what is visible on this slide
  if (!gl) return;
  field.visible = rig.visible = pitch.visible = false; rings.forEach(r => { r.visible = !!o.rings; });
  ball.visible = !!o.ball; field.visible = !!o.field; rig.visible = !!o.rig; pitch.visible = !!o.pitch;
  scene.getObjectByName('floor').visible = o.floor !== false; hipServo.color.set(0x20262b); trails.forEach(t => { t.line.visible = !!o.trails; }); dots.forEach(d => { d.visible = false; });
  Object.values(robot).forEach(g => { g.visible = true; });
}
function light(x, y, z = 0, r = .9) {
  sun.target.position.set(x, y, z); sun.position.set(x - .8, y - 1.1, z + 2.4); const c = sun.shadow.camera;
  if (c.right !== r) { c.left = c.bottom = -r; c.right = c.top = r; c.near = .5; c.far = 6; c.updateProjectionMatrix(); }
}
function render() {
  const o = view.pos.clone().sub(view.tgt), r = o.length(); let yaw = Math.atan2(o.y, o.x) + orbit.yaw, p = clamp(Math.asin(o.z / r) + orbit.pitch, .02, 1.45);
  cam.position.set(Math.cos(yaw) * Math.cos(p), Math.sin(yaw) * Math.cos(p), Math.sin(p)).multiplyScalar(r).add(view.tgt); cam.lookAt(view.tgt);
  cam.fov = view.fov; cam.setViewOffset(W, H, -view.sx, -view.sy, W, H); gl.render(scene, cam);
}
const project = p => { cam.updateMatrixWorld(); const v = new T.Vector3(...p).project(cam); return [(v.x + 1) * W / 2, (1 - v.y) * H / 2]; };

/* flat lines on the mat and moving dots */
const trails = [], dots = [];
function trail(run, link, color, width, z) {
  const pts = []; for (let i = 0; i < run.n; i += 3) { const p = run.p(link, i / run.fps); pts.push(p.x, p.y); }
  const v = []; for (let i = 0; i < pts.length - 2; i += 2) {
    let dx = pts[i + 2] - pts[i], dy = pts[i + 3] - pts[i + 1], l = Math.hypot(dx, dy) || 1, nx = -dy / l * width, ny = dx / l * width, a = [pts[i], pts[i + 1]], b = [pts[i + 2], pts[i + 3]];
    v.push(a[0] - nx, a[1] - ny, z, b[0] - nx, b[1] - ny, z, b[0] + nx, b[1] + ny, z, a[0] - nx, a[1] - ny, z, b[0] + nx, b[1] + ny, z, a[0] + nx, a[1] + ny, z);
  }
  const g = new T.BufferGeometry(); g.setAttribute('position', new T.Float32BufferAttribute(v, 3));
  const line = new T.Mesh(g, new T.MeshBasicMaterial({ color, side: T.DoubleSide, transparent: true, opacity: .85 })); line.frustumCulled = false; scene.add(line);
  trails.push({ line, set: t => g.setDrawRange(0, Math.max(0, Math.floor(t * run.fps / 3)) * 6) });
}
if (gl) {
  build(); trail(runs.match, 0, 0xffffff, .004, .002); trail(runs.match, BALL, C.ball, .006, .0025);
  for (let i = 0; i < 5; i++) { const d = new T.Mesh(new T.SphereGeometry(.018, 16, 12), new T.MeshBasicMaterial({ color: C.ball })); scene.add(d); dots.push(d); }
} else canvas.classList.add('off');

/* ---------- small SVG helpers ---------- */
const svg = (tag, a = {}, text) => { const e = document.createElementNS('http://www.w3.org/2000/svg', tag); for (const k in a) e.setAttribute(k, a[k]); if (text != null) e.textContent = text; return e; };
const add = (p, ...a) => p.appendChild(svg(...a));
const INK = '#10231a', MUTE = '#4d6156', GREEN = '#17633a', YEL = '#e3e829', RED = '#c6362b';
const only = (sel, i) => $$(sel + ' > li').forEach((e, k) => e.classList.toggle('on', k === i));

/* ---------- slides ---------- */
const S = {};
S.title = {
  gl: true, init() { show({ ball: true, pitch: true }); },
  tick(t, dt) {
    const r = runs.show, k = t % (r.dur + 1.2); play(r, k); const p = robot_(r, k); pitchAt(.62, -.05); light(p.x, p.y, .2);
    look([p.x + 1.25, p.y - 1.02, .52], [p.x + .02, p.y, .165], 25, 400, 10, 6, dt);
  },
};
const robot_ = (r, t) => r.p(0, t), pitchAt = (x, y) => pitch.position.set(x, y, 0);
S.task = {};

/* 3: one planning cycle, from the recorded match */
const cmds = RUNS.match.cmds, NAMES = { WALK: 'Walk', STEP: 'Small step', TURN_L: 'Turn left', TURN_R: 'Turn right', NUDGE_L: 'Small turn left', NUDGE_R: 'Small turn right', KICK: 'Kick', CELEBRATE: 'Celebrate', READY: 'Get ready' };
const WALK_CM = { 2: 9, 4: 15, 6: 22 }, TURN = { 1: 55, 2: 109, 3: 161 };
const say = ([, c, n]) => NAMES[c] + (c === 'WALK' ? ` ${WALK_CM[n]} cm` : c.startsWith('TURN') ? ` ${TURN[n]}°` : c.startsWith('NUDGE') ? ' 12°' : '');
const loopIdx = [cmds.findIndex(c => c[1] === 'WALK'), cmds.findIndex(c => c[1] === 'KICK')];
S.loop = {
  gl: true, init() { show({ ball: true, field: true, rig: true }); this.lab = ['Camera', 'Laptop', 'Robot'].map(s => { const e = document.createElement('span'); e.textContent = s; $('#labels').append(e); return e; }); },
  tick(t, dt) {
    const step = 1.7, move = 3.4, cyc = step * 4 + move, n = Math.floor(t / cyc) % loopIdx.length, u = t % cyc, i = Math.min(4, Math.floor(u / step)), c = cmds[loopIdx[n]], end = (cmds[loopIdx[n] + 1] || [runs.match.dur])[0];
    const at = i < 4 ? c[0] : mix(c[0], end, clamp((u - 4 * step) / (move - .5), 0, 1)); play(runs.match, at); only('#loopSteps', i);
    const cmdEl = $('#loopCmd'), txt = i >= 2 ? say(c) : ''; if (cmdEl.dataset.t !== txt) { cmdEl.dataset.t = txt; cmdEl.innerHTML = txt && `This move: <b>${txt}</b>`; }
    const R = runs.match.p(0, at), eye = [1.181, .5715, 2], lap = [.4, -.42, .16], B = runs.match.p(BALL, at);
    const go = (a, b, lift) => dots.forEach((d, k) => { const s = ((u % step) / step * 1.35 - k * .07); d.visible = s > 0 && s < 1; d.position.set(mix(a[0], b[0], s), mix(a[1], b[1], s), mix(a[2], b[2], s) + lift * 4 * s * (1 - s)); });
    dots.forEach(d => { d.visible = false; });
    if (i === 0) go([(R.x + B.x) / 2, (R.y + B.y) / 2, .05], eye, 0); if (i === 1) go(eye, lap, .05); if (i === 3) go(lap, [R.x, R.y, .33], .35);
    light(1.18, .5, 0, 1.7); look([2.1, -4.6, 2.3], [1.18, .3, .84], 33.5, 330, 10, 5, dt);
    this.after = () => { [[eye[0], eye[1], 2.13], [.4, -.5, -.14], [R.x, R.y, .5]].forEach((p, k) => { const [x, y] = project(p); this.lab[k].style.left = x + 'px'; this.lab[k].style.top = y + 'px'; }); };
  },
};

S.body = {
  gl: true, init() { show({ rings: true }); },
  tick(t, dt) {
    const u = t % 12, s = ease((u - 1.2) / 1.6) * (1 - ease((u - 7.5) / 1.6)), q = Array(10).fill(0), z = .195 + .125 * s; rings.forEach(r => { r.visible = s < .02; });
    if (u > 9.3) { const w = Math.sin((u - 9.3) / 2.7 * Math.PI) ** 2 * .5; q[0] = q[1] = -w; q[2] = q[3] = 2 * w; q[4] = q[5] = -w; q[6] = -w * 1.6; q[7] = w * 1.6; q[8] = q[9] = -w; }
    pose(q, [0, 0, z - (1 - Math.cos(q[0])) * .17], s); light(0, 0, .2, .7); const a = -.62 + Math.sin(t * .22) * .35;
    look([1.75 * Math.cos(a), 1.75 * Math.sin(a), .62], [0, 0, .2 + .05 * s], 20.5 + 2.6 * s, 420, 20, 5, dt);
  },
};

/* 5: leg inverse kinematics, same formulas and signs as firmware/humanoid_servo_zero/leg_ik.h */
function ik(x, z) {
  let r = Math.hypot(x, z); const max = 169.9, min = 45; if (r > max) { x *= max / r; z *= max / r; } else if (r < min) { x *= min / (r || 1); z *= min / (r || 1); }
  const c = clamp((x * x + z * z - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1, 1), q2 = Math.acos(c), q1 = Math.atan2(-x, -z) - Math.atan2(L2 * Math.sin(q2), L1 + L2 * Math.cos(q2));
  return { x, z, q1, q2 };
}
const ikS = { x: 60, z: -130, drag: false, held: -99 };
{
  const s = $('#ikSvg'), k = 2.75, X = x => 330 + x * k, Y = z => 130 - z * k; Object.assign(ikS, { k, X, Y });
  add(s, 'path', { d: `M${X(-120)} ${Y(-120.4)}A${170 * k} ${170 * k} 0 0 0 ${X(120)} ${Y(-120.4)}`, fill: 'none', stroke: MUTE, 'stroke-width': 2, 'stroke-dasharray': '4 10' });
  const p20 = [X(170 * Math.sin(20 * RAD)), Y(-170 * Math.cos(20 * RAD))]; add(s, 'line', { x1: X(0), y1: Y(0), x2: p20[0], y2: p20[1], stroke: RED, 'stroke-width': 3, 'stroke-dasharray': '10 8' });
  add(s, 'text', { x: p20[0] + 14, y: p20[1] + 46, 'font-size': 26, fill: RED, 'text-anchor': 'start' }, 'thigh limit today, 20°');
  ikS.trail = add(s, 'polyline', { fill: 'none', stroke: '#9fb0a4', 'stroke-width': 4 });
  ikS.thigh = add(s, 'line', { stroke: GREEN, 'stroke-width': 26, 'stroke-linecap': 'round' }); ikS.shin = add(s, 'line', { stroke: INK, 'stroke-width': 26, 'stroke-linecap': 'round' });
  ikS.hip = add(s, 'circle', { cx: X(0), cy: Y(0), r: 21, fill: '#fff', stroke: INK, 'stroke-width': 6 }); ikS.knee = add(s, 'circle', { r: 15, fill: '#fff', stroke: INK, 'stroke-width': 5 });
  ikS.foot = add(s, 'circle', { r: 30, fill: YEL, stroke: INK, 'stroke-width': 5, style: 'cursor:grab' });
  add(s, 'text', { x: X(0) - 36, y: Y(0) - 32, 'font-size': 30, 'font-weight': 600, fill: INK }, 'Hip'); ikS.kt = add(s, 'text', { 'font-size': 30, 'font-weight': 600, fill: INK }, 'Knee');
  const to = e => { const r = s.getBoundingClientRect(), f = 700 / r.width; ikS.x = ((e.clientX - r.left) * f - 330) / k; ikS.z = Math.min(-8, (130 - (e.clientY - r.top) * f) / k); ikS.held = time; ikS.hist = []; };
  s.addEventListener('pointerdown', e => { ikS.drag = true; s.setPointerCapture(e.pointerId); to(e); }); s.addEventListener('pointermove', e => ikS.drag && to(e)); s.addEventListener('pointerup', () => { ikS.drag = false; ikS.held = time; });
}
S.ik = {
  gl: true, init() { show({ floor: false }); ikS.hist = []; ikS.held = -99; },
  tick(t, dt) {
    if (!ikS.drag && t - ikS.held > 6) { const a = t * 1.1; ikS.x = 34 + 62 * Math.cos(a); ikS.z = -128 + 24 * Math.sin(a) - 8; }
    const r = ik(ikS.x, ikS.z), { X, Y } = ikS, kx = -L1 * Math.sin(r.q1), kz = -L1 * Math.cos(r.q1), set = (e, a) => { for (const n in a) e.setAttribute(n, a[n]); };
    set(ikS.thigh, { x1: X(0), y1: Y(0), x2: X(kx), y2: Y(kz) }); set(ikS.shin, { x1: X(kx), y1: Y(kz), x2: X(r.x), y2: Y(r.z) }); set(ikS.knee, { cx: X(kx), cy: Y(kz) }); set(ikS.foot, { cx: X(r.x), cy: Y(r.z) }); set(ikS.kt, { x: X(kx) + 32, y: Y(kz) });
    ikS.hist.push(`${X(r.x).toFixed(1)},${Y(r.z).toFixed(1)}`); if (ikS.hist.length > 340) ikS.hist.shift(); ikS.trail.setAttribute('points', ikS.hist.join(' '));
    const h = r.q1 / RAD, hit = h < -20; ikS.thigh.style.stroke = hit ? RED : GREEN; hipServo.color.set(hit ? C.red : 0x20262b);
    $('#ikNums').innerHTML = `<small>foot</small>${r.x.toFixed(0).replace('-', '−')}, ${r.z.toFixed(0).replace('-', '−')} mm<br><small>hip q₁</small>${h.toFixed(1).replace('-', '−')}°<br><small>knee q₂</small>${(r.q2 / RAD).toFixed(1)}°`;
    $('#ikMsg').textContent = hit ? 'The formula has a solution, but the built hip would touch its servo here.' : 'Inside today\'s hip range.'; $('#ikMsg').style.color = hit ? RED : '';
    const q = Array(10).fill(0); q[1] = r.q1; q[3] = r.q2; q[5] = clamp(-(r.q1 + r.q2), -.58, .58); pose(q, [0, 0, .195]); light(0, 0, .2, .7);
    look([.35, -1.9, .32], [.03, 0, .175], 17.5, 650, 40, 5, dt);
  },
};

/* 6: the kick, slowed down around the strike */
const KT = { a: 1.3, s: 1.7, l: 1.97, d: 2.19 };   // s: leg starts forward, l: ball gone (it leaves the foot at 1.84 s)
const segs = [[0, .9, 1], [.9, 1.3, .5], [1.3, 2.45, .16], [2.45, 3.68, .8]];   // from, to, speed
const slow = u => { for (const [a, b, v] of segs) { const d = (b - a) / v; if (u < d) return [a + u * v, v]; u -= d; } return [3.68, 0]; };
const slowLen = segs.reduce((s, [a, b, v]) => s + (b - a) / v, 0) + 1.5;
{
  const s = $('#tiltSvg'), X = t => 60 + t / 3.68 * 690, Y = v => 215 - v / 24 * 180, r = runs.kick; ikS.TX = X;
  [0, 10, 20].forEach(v => { add(s, 'line', { x1: 60, x2: 750, y1: Y(v), y2: Y(v), stroke: '#fff', opacity: .35, 'stroke-width': 2 }); add(s, 'text', { x: 48, y: Y(v) + 9, fill: '#fff', 'font-size': 25, 'text-anchor': 'end' }, v + '°'); });
  add(s, 'text', { x: 60, y: 252, fill: '#fff', 'font-size': 25 }, 'Body tilt over the 3.7 s move');
  add(s, 'rect', { x: X(KT.a), y: 25, width: X(KT.d) - X(KT.a), height: 190, fill: '#fff', opacity: .12 });
  add(s, 'polyline', { fill: 'none', stroke: '#fff', 'stroke-width': 4, points: Array.from({ length: r.n }, (_, i) => `${X(i / r.fps).toFixed(1)},${Y(r.tilt[i] / 100).toFixed(1)}`).join(' ') });
  S.kickDot = add(s, 'circle', { r: 11, fill: YEL, stroke: INK, 'stroke-width': 3 }); S.kickY = Y;
}
S.kick = {
  gl: true, init() { show({ ball: true, pitch: true }); pitchAt(.115, 0); },
  tick(t, dt) {
    const [k, v] = slow(t % slowLen); play(runs.kick, k); light(.1, 0, .2);
    only('#kickPhases', k < KT.a ? 0 : k < KT.s ? 1 : k < KT.l ? 2 : 3); $('#kickRate').textContent = v === .16 ? 'slowed to about one sixth' : v ? 'near real speed' : 'end of the move';
    S.kickDot.setAttribute('cx', ikS.TX(k)); S.kickDot.setAttribute('cy', S.kickY(runs.kick.tiltAt(k)));
    const z = ease((k - 1.2) / .4) * (1 - ease((k - 2.4) / .8)); look([.55 + .15 * z, -1.75 + .35 * z, .42 - .1 * z], [.1, 0, .17 - .03 * z], 22, 420, 30, 5, dt);
  },
};

/* 7: varied kicks */
{
  const s = $('#trailSvg'), V = [...RUNS.robust.variants].sort((a, b) => b.ok - a.ok), X = x => 70 + x * 335, Y = y => 330 - y * 335;
  add(s, 'text', { x: 0, y: 30, 'font-size': 32, 'font-weight': 600, fill: INK }, 'Where the ball goes, seen from above');
  for (let m = 0; m <= 2.5; m += .5) { add(s, 'line', { x1: X(m), x2: X(m), y1: 70, y2: 580, stroke: '#cfd8d0', 'stroke-width': 2 }); add(s, 'text', { x: X(m), y: 618, 'font-size': 26, fill: MUTE, 'text-anchor': 'middle' }, m + ' m'); }
  S.vt = V.map(v => ({ v, l: add(s, 'polyline', { fill: 'none', stroke: v.ok ? GREEN : RED, 'stroke-width': v.ok ? 3 : 7, opacity: v.ok ? .55 : 1 }), c: add(s, 'circle', { r: 8, fill: v.ok ? YEL : RED, stroke: v.ok ? INK : RED, 'stroke-width': 2 }) }));
  add(s, 'rect', { x: X(-.03), y: Y(.09), width: 28, height: 60, rx: 6, fill: INK }); add(s, 'text', { x: 14, y: 400, 'font-size': 26, fill: INK }, 'Robot');
  S.fell = add(s, 'text', { x: 470, y: 555, 'font-size': 30, 'font-weight': 600, fill: RED }, 'Red: the robot fell'); S.vp = p => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`;
  const m = $('#massSvg'), D = RUNS.robust.mass; add(m, 'text', { x: 0, y: 30, 'font-size': 32, 'font-weight': 600, fill: INK }, 'Kicks that stay up, of 64');
  S.bars = D.map((d, i) => { const x = 10 + i * 155, h = d.up / 64 * 440; add(m, 'text', { x: x + 60, y: 618, 'font-size': 28, fill: INK, 'text-anchor': 'middle' }, i ? `+${d.extra_g} g` : 'as tuned'); const r = add(m, 'rect', { x, width: 120, fill: i ? MUTE : GREEN }), tx = add(m, 'text', { x: x + 60, 'font-size': 44, 'font-weight': 600, fill: INK, 'text-anchor': 'middle' }, d.up); return { r, tx, h }; });
  add(m, 'line', { x1: 0, x2: 620, y1: 575, y2: 575, stroke: INK, 'stroke-width': 3 });
}
S.robust = { tick(t) {
  S.vt.forEach(({ v, l, c }, i) => { const k = clamp((t - i * .03) / 2.2, 0, 1), n = Math.max(1, Math.round(k * (v.ball.length - 1))); l.setAttribute('points', v.ball.slice(0, n + 1).map(S.vp).join(' ')); const [x, y] = S.vp(v.ball[n]).split(','); c.setAttribute('cx', x); c.setAttribute('cy', y); });
  S.fell.style.opacity = t > 3 ? 1 : 0; S.bars.forEach(({ r, tx, h }, i) => { const k = ease((t - 1.5 - i * .35) / .7); r.setAttribute('height', h * k); r.setAttribute('y', 575 - h * k); tx.setAttribute('y', 560 - h * k); tx.style.opacity = k; });
} };

/* 8: what the camera sees */
{
  const s = $('#camSvg'), v = RUNS.match.view, g = [0, 1, 2].map(() => add(s, 'g', {})), st = { fill: 'none', stroke: YEL, 'stroke-width': 7 }, tx = { fill: '#fff', 'font-size': 40, 'font-weight': 600, stroke: INK, 'stroke-width': 9, 'paint-order': 'stroke' };
  const c = [0, 1, 2, 3].map(i => v.corners[i]); add(g[0], 'polygon', { ...st, 'stroke-width': 4, 'stroke-dasharray': '18 12', points: c.join(' ') }); c.forEach((p, i) => { add(g[0], 'rect', { ...st, x: p[0] - 58, y: p[1] - 58, width: 116, height: 116 }); add(g[0], 'text', { ...tx, x: p[0] + (i === 0 || i === 3 ? 74 : -74), y: p[1] + 14, 'text-anchor': i === 0 || i === 3 ? 'start' : 'end' }, 'corner ' + i); });
  const L = RUNS.match.look[v.index], [rx, ry] = v.robot, [nx, ny] = v.nose, cm = m => (m * 100).toFixed(0); add(g[1], 'circle', { ...st, cx: rx, cy: ry, r: 62 }); add(g[1], 'line', { ...st, x1: rx, y1: ry, x2: nx, y2: ny });
  const lab = (p, y, a) => add(p, 'text', { ...tx, x: a[0], y }, a[1]); lab(g[1], ry + 170, [rx - 380, `robot ${cm(L.robot[0])}, ${cm(L.robot[1])} cm, heading ${(L.robot[2] / RAD).toFixed(0).replace('-', '−')}°`]);
  add(g[2], 'circle', { ...st, cx: v.ball[0], cy: v.ball[1], r: 50 }); lab(g[2], v.ball[1] + 118, [v.ball[0] - 100, `ball ${cm(L.ball[0])}, ${cm(L.ball[1])} cm`]); S.camG = g;
}
S.vision = { tick(t) { const i = t < 1 ? -1 : t < 3.5 ? 0 : t < 6 ? 1 : 2; S.camG.forEach((g, k) => { g.style.opacity = i >= k ? 1 : 0; }); only('#camSteps', i); if (t > 8.5) $$('#camSteps li').forEach(e => e.classList.add('on')); } };

/* 9: the whole match */
const looks = RUNS.match.look, STATE = { APPROACH: 0, ALIGN: 1, KICKED: 2, DONE: 3 };
S.match = {
  gl: true, init() { show({ ball: true, field: true, trails: true }); },
  tick(t, dt) {
    const v = 2, k = Math.min(t % (runs.match.dur / v + 4) * v, runs.match.dur); play(runs.match, k); trails.forEach(x => x.set(k));
    let i = cmds.findIndex(c => c[0] > k); i = (i < 0 ? cmds.length : i) - 1; const l = looks.filter(x => x.t <= k + .05).pop(); only('#states', l ? STATE[l.state] : -1);
    if (this.i !== i) { this.i = i; $('#cmdLog').replaceChildren(...cmds.slice(Math.max(0, i - 4), i + 1).map(c => { const e = document.createElement('li'); e.textContent = say(c); return e; })); }
    $('#matchRate').textContent = `Played at ${v} times real speed`; light(1.18, .55, 0, 1.6); const a = -1.42 + t * .012, p = robot_(runs.match, k);
    look([1.2 + 2.95 * Math.cos(a), .5 + 2.95 * Math.sin(a), 1.75], [mix(1.18, p.x, .1), .5, .06], 33.5, 235, 10, 5, dt);
  },
};

/* 10: all matches */
{
  const s = $('#gridSvg'), cw = 1728 / 12, w = 132, k = w / FIELD.L, h = FIELD.W * k, col = { goal: GREEN, 'out of moves': '#8b978e', fell: RED, 'own goal': RED };
  const kind = r => r.startsWith('fell') ? 'fell' : r; S.cells = M.map((m, i) => {
    const g = add(s, 'g', { transform: `translate(${(i % 12) * cw},${Math.floor(i / 12) * 130})` }), P = i16(m.path), a = [], b = [], r = kind(m.result); add(g, 'rect', { width: w, height: h, fill: col[r] });
    for (let j = 0; j < P.length; j += 4) { a.push(`${(clamp(P[j] / 1000, 0, FIELD.L) * k).toFixed(1)},${(h - P[j + 1] / 1000 * k).toFixed(1)}`); b.push(`${(clamp(P[j + 2] / 1000, 0, FIELD.L) * k).toFixed(1)},${(h - P[j + 3] / 1000 * k).toFixed(1)}`); }
    add(g, 'polyline', { points: a.join(' '), fill: 'none', stroke: '#fff', 'stroke-width': 2.2 }); add(g, 'polyline', { points: b.join(' '), fill: 'none', stroke: YEL, 'stroke-width': 3.4 }); const e = b[b.length - 1].split(','); add(g, 'circle', { cx: e[0], cy: e[1], r: 5, fill: YEL, stroke: INK, 'stroke-width': 1 });
    add(g, 'text', { x: 0, y: h + 27, 'font-size': 22, fill: r === 'goal' ? MUTE : INK, 'font-weight': r === 'goal' ? 400 : 600 }, { goal: `${m.moves} moves`, 'out of moves': 'no goal', fell: 'fell', 'own goal': 'own goal' }[r]); return g;
  });
  const n = r => M.filter(m => kind(m.result) === r).length; $('#gridLegend').innerHTML = `<i style="background:${GREEN}"></i><b>${n('goal')}</b> goals <i style="background:#8b978e"></i><b>${n('out of moves')}</b> ran out of moves <i style="background:${RED}"></i><b>${n('fell')}</b> falls and <b>${n('own goal')}</b> own goal`;
}
S.many = { tick(t) { S.cells.forEach((g, i) => { g.style.opacity = t > .25 + i * .045 ? 1 : 0; }); } };

/* ROS 2 graph */
{
  const s = $('#rosSvg'), N = { cam: [0, 60, 'Webcam', 'or simulated camera', 1], per: [395, 60, 'perception', 'finds robot and ball'], beh: [880, 60, 'behavior', 'chooses the move'], ik: [880, 470, 'leg_ik', 'leg angles for the strike'], mot: [1355, 60, 'motion_control', 'talks to the ESP32'], sim: [1355, 470, 'mujoco_sim', 'replaces robot and camera'], viz: [395, 470, 'field_viz', 'draws the field for RViz'] }, w = 373, h = 150;
  const E = [['M260 135H395', ''], ['M768 110H880', ''], ['M1253 110H1355', '/robot_command'], ['M1355 165H1253', '/move_status'], ['M1000 210V470', '/kick_target'], ['M1130 470V210', '/leg_ik/joint_angles'], ['M580 210V470', '']];
  S.ed = E.map(([d, l]) => { add(s, 'path', { d, stroke: '#fff', 'stroke-width': 3, fill: 'none', opacity: .7 }); const p = svg('path', { d }); const m = d.match(/[\d.]+/g).map(Number), v = d.includes('V'), x = m[0], y = m[1], e = m[2], up = e < (v ? y : x); add(s, 'path', { d: v ? `M${x - 10} ${e + (up ? 16 : -16)}L${x} ${e}L${x + 10} ${e + (up ? 16 : -16)}` : `M${e + (up ? 16 : -16)} ${y - 10}L${e} ${y}L${e + (up ? 16 : -16)} ${y + 10}`, stroke: '#fff', 'stroke-width': 3, fill: 'none' }); return { p, dot: add(s, 'circle', { r: 11, fill: YEL }), len: p.getTotalLength() }; });
  const tx = (x, y, t, o = {}) => add(s, 'text', { x, y, fill: '#fff', 'font-size': 26, ...o }, t);
  tx(985, 345, '/kick_target', { 'text-anchor': 'end' }); tx(1148, 345, '/leg_ik/joint_angles'); tx(824, 30, '/robot_pose  /ball_position  /goal_position', { 'text-anchor': 'middle' }); tx(600, 345, '/ball_position');
  tx(1304, 30, '/robot_command, /move_status', { 'text-anchor': 'start', x: 1190 });
  for (const [x, y, a, b, ext] of Object.values(N)) { const ww = ext ? 260 : w; add(s, 'rect', { x, y, width: ww, height: h, fill: ext ? 'none' : '#f4f6f1', stroke: '#fff', 'stroke-width': 3 }); add(s, 'text', { x: x + 24, y: y + 66, 'font-size': 38, 'font-weight': 600, fill: ext ? '#fff' : INK }, a); add(s, 'text', { x: x + 24, y: y + 112, 'font-size': 25, fill: ext ? '#fff' : MUTE }, b); }
}
S.ros = { tick(t) { const order = [0, 1, 4, 5, 2, 3], u = t % (order.length * .9), j = Math.floor(u / .9); S.ed.forEach((e, i) => { const on = order[j] === i || (i === 6 && j === 1), k = ease((u % .9) / .75); e.dot.style.opacity = on ? 1 : 0; if (on) { const p = e.p.getPointAtLength(e.len * k); e.dot.setAttribute('cx', p.x); e.dot.setAttribute('cy', p.y); } }); } };

/* board. Boxes in percent of the picture */
const SPOT = [[0, 0, 32, 28.5], [0, 28, 24, 72], [36, 35, 20, 48], [62, 28, 14, 33], [31, 4.5, 68, 82], [61.5, 65, 5, 21]];
S.board = { tick(t) { const n = 7, i = Math.floor(t / 3) % n, back = i === 6, s = $('#spot').style; only('#boardSteps', i); $('#boardFlip').classList.toggle('back', back); s.opacity = back ? 0 : 1; const b = SPOT[Math.min(i, 5)]; s.left = b[0] + '%'; s.top = b[1] + '%'; s.width = b[2] + '%'; s.height = b[3] + '%'; } };
S.firmware = {};

/* measured feedback of one servo; a clip or photo of the robot replaces the chart when there is one */
{
  const s = $('#wiperSvg'), D = [[0, 2115], [45, 1890], [90, 1540], [135, 1190], [180, 818]], X = a => 120 + a / 180 * 690, Y = v => 520 - (v - 600) / 1700 * 440;
  add(s, 'text', { x: 0, y: 30, 'font-size': 32, 'font-weight': 600, fill: INK }, 'The added wire reports the real servo angle');
  [800, 1200, 1600, 2000].forEach(v => { add(s, 'line', { x1: 110, x2: 830, y1: Y(v), y2: Y(v), stroke: '#cfd8d0', 'stroke-width': 2 }); add(s, 'text', { x: 96, y: Y(v) + 9, 'font-size': 26, fill: MUTE, 'text-anchor': 'end' }, v); });
  add(s, 'text', { x: 0, y: 76, 'font-size': 26, fill: MUTE }, 'Feedback, mV'); add(s, 'polyline', { fill: 'none', stroke: GREEN, 'stroke-width': 5, points: D.map(d => `${X(d[0])},${Y(d[1])}`).join(' ') });
  D.forEach(([a, v]) => { add(s, 'circle', { cx: X(a), cy: Y(v), r: 12, fill: YEL, stroke: INK, 'stroke-width': 4 }); add(s, 'text', { x: X(a) + (a === 180 ? -24 : 18), y: Y(v) + (a === 180 ? 42 : -22), 'font-size': 30, 'font-weight': 600, fill: INK, 'text-anchor': a === 180 ? 'end' : 'start' }, v); add(s, 'text', { x: X(a), y: 566, 'font-size': 26, fill: MUTE, 'text-anchor': 'middle' }, a + '°'); });
  add(s, 'text', { x: 465, y: 606, 'font-size': 26, fill: MUTE, 'text-anchor': 'middle' }, 'Commanded servo angle');
  const use = el => { $('#realMedia').replaceChildren(el); $('#realSrc').textContent = 'Recorded on the real robot'; };
  const im = new Image(); im.onload = () => { if (!$('#realMedia video')) use(im); }; im.src = 'media/real_robot.jpg'; im.alt = 'The real robot';
  const vd = document.createElement('video'); Object.assign(vd, { muted: true, loop: true, controls: true, playsInline: true, src: 'media/real_robot.mp4' }); vd.onloadeddata = () => { use(vd); vd.play().catch(() => {}); };
}
S.real = {};

S.limits = {
  gl: true, init() { show({ floor: false }); },
  tick(t, dt) {
    const u = t % 8, a = u < 3 ? mix(0, 20, ease(u / 2.4)) : u < 5.8 ? mix(20, 67, ease((u - 3.4) / 1.6)) : mix(67, 0, ease((u - 6.6) / 1.2)), hit = a > 20.2, q = Array(10).fill(0); q[1] = -a * RAD; q[3] = .25 * ease(a / 40);
    hipServo.color.set(hit ? C.red : 0x20262b); pose(q, [0, 0, .195]); light(0, 0, .2, .7); $('#hipRead').textContent = `Hip forward ${a.toFixed(0)}°: ${hit ? 'parts collide' : a > 19.4 ? 'contact' : 'free'}`; $('#hipRead').style.color = hit ? '#ffb4a8' : '';
    look([.45, -1.6, .36], [.05, 0, .17], 17.5, 480, -40, 5, dt);
  },
};
S.next = {
  gl: true, init() { show({ ball: true }); },
  tick(t, dt) { const r = runs.show, k = 5.6 + t % (r.dur - 5.6 + 1.5), p = robot_(r, k); play(r, k); light(p.x, p.y, .2); look([p.x + 1.3, p.y - .95, .5], [p.x, p.y, .19], 25, 430, 20, 6, dt); },
};

/* block diagram: information white, energy yellow, motion dashed */
{
  const s = $('#sysSvg'), w = 373, tx = (x, y, t, o = {}) => add(s, 'text', { x, y, fill: '#fff', 'font-size': 26, ...o }, t);
  const B = [[0, 40, 'Camera', 'sees the whole field'], [445, 40, 'Laptop', 'finds ball, picks a move'], [900, 40, 'ESP32', 'plays the move'], [1355, 40, 'Servo driver', '12 pulse outputs'],
    [0, 315, 'Body and ball', '10 joints, 1.98 kg'], [1355, 315, '10 servos', 'own position control'], [900, 270, 'Angle feedback', 'fourth wire of each servo'],
    [0, 590, 'Battery', '3-cell LiPo, 11.1 V'], [445, 590, 'Protection', 'fuse, reversed plug'], [900, 590, 'Two converters', '5.8 V, left and right side']];
  const E = [['M373 110H445', 0], ['M818 110H900', 0], ['M1273 110H1355', 0], ['M1541 180V315', 0], ['M1355 335H1273', 0], ['M1086 270V180', 0], ['M1355 432H373', 2], ['M186 315V180', 0], ['M373 660H445', 1], ['M818 660H900', 1], ['M1273 660H1541V455', 1]];
  S.sys = E.map(([d, k]) => {
    const col = k === 1 ? YEL : '#fff', p = add(s, 'path', { d, fill: 'none', stroke: col, 'stroke-width': k === 1 ? 8 : 4, 'stroke-dasharray': k === 2 ? '14 10' : 'none' }), len = p.getTotalLength(), e = p.getPointAtLength(len), f = p.getPointAtLength(len - 20), nx = (e.y - f.y) / 20 * 12, ny = (e.x - f.x) / 20 * 12;
    add(s, 'path', { d: `M${e.x} ${e.y}L${f.x + nx} ${f.y - ny}L${f.x - nx} ${f.y + ny}Z`, fill: col });
    return { p, len, dot: add(s, 'circle', { r: 11, fill: k === 1 ? '#fff' : YEL }) };
  });
  B.forEach(([x, y, a, b]) => { add(s, 'rect', { x, y, width: w, height: 140, fill: '#f4f6f1' }); tx(x + 22, y + 62, a, { 'font-size': 38, 'font-weight': 600, fill: INK }); tx(x + 22, y + 106, b, { fill: MUTE, 'font-size': 25 }); });
  tx(859, 22, 'Wi-Fi: one move', { 'text-anchor': 'middle' }); tx(1523, 255, 'pulses', { 'text-anchor': 'end' }); tx(1104, 233, 'real angle'); tx(204, 255, 'picture'); tx(640, 416, 'torque and motion', { 'text-anchor': 'middle' }); tx(1523, 530, '5.8 V', { 'text-anchor': 'end' });
}
S.system = { tick(t) { const order = [0, 1, 2, 3, 6, 7], u = t % 7.2, j = Math.floor(u / 1.2), k = ease((u % 1.2) / 1.05); S.sys.forEach((e, i) => { const power = i > 7, on = power || order[j] === i || (j === 4 && (i === 4 || i === 5)); e.dot.style.opacity = on ? 1 : 0; if (on) { const p = e.p.getPointAtLength(e.len * (power ? (t * .7 + i * .3) % 1 : k)); e.dot.setAttribute('cx', p.x); e.dot.setAttribute('cy', p.y); } }); } };
S.choices = {};

/* bars that grow in; numbers from mujoco/tools/sizing.py */
const grow = (bars, t) => bars.forEach(({ r, v, y0, h }, i) => { const k = ease((t - .15 - i * .1) / .6); r.setAttribute('height', h * k); r.setAttribute('y', y0 - h * k); v.setAttribute('y', y0 - h * k + (h > 90 ? 40 : -10)); v.style.opacity = k; });
{
  const s = $('#torqueSvg'), Y0 = 560, K = 420, use = [['Standing', '#9db3a5'], ['Walking', GREEN], ['Kicking', YEL]], D = [['Hip', .13, .93, 1.08], ['Knee', .17, 1.08, 1.01], ['Ankle', .19, 1.08, .94]];
  use.forEach(([n, c], i) => { add(s, 'rect', { x: i * 210, y: 6, width: 28, height: 28, fill: c, stroke: INK, 'stroke-width': 2 }); add(s, 'text', { x: 40 + i * 210, y: 30, 'font-size': 28, fill: INK }, n); });
  S.torque = D.flatMap(([n, ...v], g) => { const x = 20 + g * 315; add(s, 'text', { x: x + 135, y: 608, 'font-size': 34, 'font-weight': 600, fill: INK, 'text-anchor': 'middle' }, n); return v.map((a, i) => ({ y0: Y0, h: a * K, r: add(s, 'rect', { x: x + i * 92, width: 86, fill: use[i][1], stroke: INK, 'stroke-width': 2 }), v: add(s, 'text', { x: x + i * 92 + 43, 'font-size': 30, 'font-weight': 600, fill: i === 1 ? '#fff' : INK, 'text-anchor': 'middle' }, a.toFixed(2)) })); });
  add(s, 'line', { x1: 0, x2: 960, y1: Y0, y2: Y0, stroke: INK, 'stroke-width': 3 }); add(s, 'text', { x: 0, y: 645, 'font-size': 26, fill: MUTE }, 'Peak torque, N·m'); add(s, 'text', { x: 960, y: 645, 'font-size': 26, fill: RED, 'font-weight': 600, 'text-anchor': 'end' }, 'Red line: stall torque, 1.08 N·m'); add(s, 'line', { x1: 0, x2: 960, y1: Y0 - 1.079 * K, y2: Y0 - 1.079 * K, stroke: RED, 'stroke-width': 4, 'stroke-dasharray': '12 8' });
}
S.sizing = { tick(t) { grow(S.torque, t); } };
{
  const s = $('#ampSvg'), Y0 = 560, K = 40, D = [['Standing', 1.1], ['Kick, peak', 5.0], ['Walk, peak', 5.6], ['5 servos', 12.5]];
  S.amps = D.map(([n, a], i) => { const x = 40 + i * 190; add(s, 'text', { x: x + 70, y: 602, 'font-size': 28, 'font-weight': 600, fill: INK, 'text-anchor': 'middle' }, n); return { y0: Y0, h: a * K, r: add(s, 'rect', { x, width: 140, fill: i === 3 ? RED : GREEN }), v: add(s, 'text', { x: x + 70, 'font-size': 38, 'font-weight': 600, fill: i ? '#fff' : INK, 'text-anchor': 'middle' }, a.toFixed(1)) }; });
  add(s, 'text', { x: 680, y: 636, 'font-size': 28, 'font-weight': 600, fill: INK, 'text-anchor': 'middle' }, 'blocked'); add(s, 'line', { x1: 0, x2: 1000, y1: Y0, y2: Y0, stroke: INK, 'stroke-width': 3 }); add(s, 'text', { x: 0, y: 28, 'font-size': 28, fill: MUTE }, 'Current of one body side, A');
  [[8, 'Converter 8 A'], [6, 'Bare track 6 A']].forEach(([a, n]) => { add(s, 'line', { x1: 0, x2: 790, y1: Y0 - a * K, y2: Y0 - a * K, stroke: INK, 'stroke-width': 3, 'stroke-dasharray': '12 8' }); add(s, 'text', { x: 804, y: Y0 - a * K + 9, 'font-size': 27, 'font-weight': 600, fill: INK }, n); });
}
S.power = { tick(t) { grow(S.amps, t); } };
{
  const s = $('#chainSvg'), D = [['Servo wire', '0.4 to 3.65 V'], ['Divider', '22 kΩ and 100 kΩ, × 0.82'], ['Filter and clamp', '88 Hz, never above 3.6 V'], ['Multiplexer', '6 joints on one input'], ['ESP32 ADC', '12 inputs in 6 ms']], w = 300, gap = 57;
  S.chain = D.map(([a, b], i) => { const x = i * (w + gap); if (i) { add(s, 'line', { x1: x - gap, x2: x - 14, y1: 85, y2: 85, stroke: INK, 'stroke-width': 4 }); add(s, 'path', { d: `M${x} 85L${x - 18} 74V96Z`, fill: INK }); } const r = add(s, 'rect', { x: x + 2, y: 15, width: w - 4, height: 140, fill: '#fff', stroke: INK, 'stroke-width': 3 }); add(s, 'text', { x: x + 18, y: 76, 'font-size': 36, 'font-weight': 600, fill: INK }, a); add(s, 'text', { x: x + 18, y: 122, 'font-size': 23, fill: MUTE }, b); return r; });
  // error of a loaded potentiometer, in degrees: V = 1.75 V at 90 degrees on a 5 V supply, 15.63 mV per degree, 5 kOhm
  const g = $('#loadSvg'), X = a => 70 + a / 180 * 800, Y = e => 410 - e / 20 * 340, err = (a, load) => { const v = 1.75 + .01563 * (a - 90), x = v / 5, src = 5 * x * (1 - x); return v * src / (src + load) / .01563; }, P = load => Array.from({ length: 61 }, (_, i) => `${X(i * 3)},${Y(err(i * 3, load)).toFixed(1)}`).join(' ');
  [0, 5, 10, 15, 20].forEach(e => { add(g, 'line', { x1: 70, x2: 870, y1: Y(e), y2: Y(e), stroke: e ? '#cfd8d0' : INK, 'stroke-width': e ? 2 : 3 }); add(g, 'text', { x: 58, y: Y(e) + 9, 'font-size': 26, fill: MUTE, 'text-anchor': 'end' }, e + '°'); });
  [0, 90, 180].forEach(a => add(g, 'text', { x: X(a), y: 446, 'font-size': 26, fill: MUTE, 'text-anchor': 'middle' }, a + '°')); add(g, 'text', { x: 470, y: 476, 'font-size': 26, fill: MUTE, 'text-anchor': 'middle' }, 'Servo angle'); add(g, 'text', { x: 0, y: 28, 'font-size': 28, fill: MUTE }, 'Angle error from the load');
  add(g, 'polyline', { points: P(12.2), fill: 'none', stroke: RED, 'stroke-width': 6 }); add(g, 'polyline', { points: P(122), fill: 'none', stroke: GREEN, 'stroke-width': 6 });
  add(g, 'text', { x: X(74), y: Y(err(90, 12.2)) - 44, 'font-size': 28, 'font-weight': 600, fill: RED, 'text-anchor': 'end' }, 'First design, 2.2 and 10 kΩ'); add(g, 'text', { x: X(96), y: Y(1) - 26, 'font-size': 28, 'font-weight': 600, fill: GREEN }, 'Fitted, 22 and 100 kΩ');
}
S.sense = { tick(t) { S.chain.forEach((r, i) => r.setAttribute('fill', Math.floor(t / .7) % 7 === i ? YEL : '#fff')); } };
{
  const s = $('#costSvg'), D = [['Power and board', 3780, 1580], ['Mechanics', 3700, 3700], ['Servos and brackets', 3345, 2120], ['Camera and field', 2350, 650], ['Wiring and reserve', 1750, 1750], ['Control and sensors', 1357, 22]], K = 590 / 3780;
  [['To buy', GREEN], ['Owned', '#b9cabf']].forEach(([n, c], i) => { add(s, 'rect', { x: 330 + i * 170, y: 6, width: 28, height: 28, fill: c }); add(s, 'text', { x: 370 + i * 170, y: 30, 'font-size': 28, fill: INK }, n); });
  S.costs = D.map(([n, all, buy], i) => { const y = 70 + i * 98; add(s, 'text', { x: 310, y: y + 46, 'font-size': 31, 'font-weight': 600, fill: INK, 'text-anchor': 'end' }, n); return { all: all * K, buy: buy * K, o: add(s, 'rect', { x: 330, y, height: 66, fill: '#b9cabf' }), b: add(s, 'rect', { x: 330, y, height: 66, fill: GREEN }), v: add(s, 'text', { x: 330 + all * K + 16, y: y + 46, 'font-size': 32, 'font-weight': 600, fill: INK }, all.toLocaleString('en')) }; });
}
S.cost = { tick(t) { S.costs.forEach((c, i) => { const k = ease((t - .1 - i * .1) / .7); c.o.setAttribute('width', c.all * k); c.b.setAttribute('width', c.buy * k); c.v.style.opacity = k; }); } };

/* ---------- running the show ---------- */
const slides = $$('.slide'), ids = slides.map(s => s.dataset.id), N = window.NOTES || {};
let cur = -1, time = 0, last = 0, popup = null; const began = Date.now(); let clock0 = began;
function go(i, replay) {
  i = clamp(i, 0, slides.length - 1); if (i === cur && !replay) return; const prev = S[ids[cur]], was = prev && prev.gl;
  slides.forEach((s, k) => s.classList.toggle('now', k === i)); cur = i; time = 0; orbit.yaw = orbit.pitch = 0; $('#labels').replaceChildren();
  document.body.classList.toggle('paper', slides[i].classList.contains('paper')); $('#page').textContent = `${i + 1} / ${slides.length}`;
  const s = S[ids[i]]; canvas.classList.toggle('off', !s.gl || !gl); snap = true; if (s.gl && gl) s.init(); s.i = null;
  if (location.hash !== '#' + (i + 1)) history.replaceState(null, '', '#' + (i + 1)); notes(); frame(0);
}
function frame(dt) {
  const s = S[ids[cur]]; if (s.tick && (gl || !s.gl)) s.tick(time, dt);
  if (s.gl && gl) { render(); if (s.after) s.after(); } snap = false;
}
function loop(now) { const dt = Math.min(.1, (now - last) / 1000 || 0); last = now; time += dt; frame(dt); if (AUTO && time > 20) go((cur + 1) % slides.length); requestAnimationFrame(loop); }
function fit() {
  const k = Math.min(innerWidth / W, innerHeight / H), st = $('#stage').style; st.transform = `scale(${k}) translate(-50%,-50%)`;
  if (gl) { gl.setPixelRatio(clamp(k * devicePixelRatio, .5, 2)); gl.setSize(W, H, false); } if (cur >= 0) frame(0);
}
const lines = n => (n ? n.say.map(p => `<p>${p}</p>`).join('') + (n.do ? `<p style="color:#e3e829">${n.do}</p>` : '') : '');
function notes() {
  const n = N[ids[cur]]; $('#notes').innerHTML = lines(n); if (!popup || popup.closed) return;
  const d = popup.document, nx = slides[cur + 1]; d.getElementById('n').innerHTML = lines(n); d.getElementById('p').textContent = `Slide ${cur + 1} of ${slides.length}${n ? ', about ' + n.time : ''}`; d.getElementById('h').textContent = head(slides[cur]); d.getElementById('x').textContent = nx ? 'Next: ' + head(nx) : 'Last slide';
}
const head = s => (s.querySelector('h1,h2').innerText || s.querySelector('h1,h2').textContent).replace(/\s+/g, ' ').trim();
function presenter() {
  popup = window.open('', 'presenter', 'width=900,height=720'); if (!popup) { $('#notes').hidden = false; return; }
  const d = popup.document; d.open(); d.write('<!doctype html><title>Presenter</title><style>body{font:26px/1.4 system-ui;margin:0;padding:28px 36px;background:#10231a;color:#fff}h1{font-size:34px;line-height:1.15;margin:8px 0 18px}p{margin:0 0 14px}#c{font-size:56px;font-weight:600;font-variant-numeric:tabular-nums}#x{opacity:.8;margin-top:24px}button{font:inherit;padding:8px 22px;margin-right:10px}</style><div id="p"></div><h1 id="h"></h1><div id="n"></div><div id="x"></div><p id="c"></p><button id="b">Back</button><button id="f">Next</button><button id="z">Restart clock</button>'); d.close();
  d.getElementById('b').onclick = () => go(cur - 1); d.getElementById('f').onclick = () => go(cur + 1); d.getElementById('z').onclick = () => { clock0 = Date.now(); }; d.addEventListener('keydown', key); clock0 = Date.now(); notes();
}
setInterval(() => { if (popup && !popup.closed) { const s = Math.floor((Date.now() - clock0) / 1000), c = popup.document.getElementById('c'); if (c) c.textContent = `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`; } }, 500);
function key(e) {
  if (e.ctrlKey || e.metaKey || e.altKey) return; const k = e.key.toLowerCase(), act = {
    arrowright: () => go(cur + 1), arrowdown: () => go(cur + 1), pagedown: () => go(cur + 1), ' ': () => go(cur + 1), arrowleft: () => go(cur - 1), arrowup: () => go(cur - 1), pageup: () => go(cur - 1), home: () => go(0), end: () => go(99),
    f: () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen(), n: () => { $('#notes').hidden = !$('#notes').hidden; }, h: () => { $('#help').hidden = !$('#help').hidden; }, p: presenter, r: () => go(cur, true) }[k];
  if (act) { e.preventDefault(); act(); }
}
addEventListener('keydown', key); addEventListener('resize', fit); addEventListener('hashchange', () => go((parseInt(location.hash.slice(1)) || 1) - 1));
$('#prev').onclick = e => { go(cur - 1); e.currentTarget.blur(); }; $('#next').onclick = e => { go(cur + 1); e.currentTarget.blur(); };
let grab = null; canvas.addEventListener('pointerdown', e => { grab = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
canvas.addEventListener('pointermove', e => { if (!grab) return; orbit.yaw -= (e.clientX - grab[0]) * .006; orbit.pitch += (e.clientY - grab[1]) * .005; grab = [e.clientX, e.clientY]; }); canvas.addEventListener('pointerup', () => { grab = null; });
if (STILL) document.documentElement.classList.add('still');
fit(); go((parseInt(location.hash.slice(1)) || 1) - 1);
window.demo = { ids, count: slides.length, seek(i, t, from = 0) { if (i !== cur) go(i); time = from; time = t; frame(0); }, state: () => ({ cur, time }), webgl: !!gl };
if (!STILL) requestAnimationFrame(n => { last = n; loop(n); });
})();
