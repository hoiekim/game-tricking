'use strict';
// The page of the motion editor. It draws what the local program measured in the game's own
// simulation, turns drags into offsets, and asks for a new run after every change. This file holds
// what all motions share, and the ones that repeat with every stride. Those that happen once are
// in play.js, and the check for regressions is in check.js.

const $ = (id) => document.getElementById(id);
const COLORS = {
  rec: { near: '#1e46aa', far: '#96afe1', mid: '#3c5aa0' },
  now: { near: '#d75f14', far: '#f5b978', mid: '#aa501e' },
};
const VIEWS = { side: 0, front: -Math.PI / 2, back: Math.PI / 2 };
// How each joint of our figure is edited when it is dragged.
const GRIPS = {
  head: ['head_pitch'], neck: ['trunk_lean'], hips: ['hip_height'], back_1: ['back_mid', 'back_low'], back_2: ['back_mid', 'back_top'],
  elbow: ['shoulder_swing'], wrist: ['elbow_bend'], ankle: ['foot_forward', 'foot_height'], toe: ['foot_pitch'],
};
const NUMBER_LABELS = {
  contact_time: 'Time each foot stays down', step_rate: 'Steps per second', landing_ahead: 'Landing spot, ahead of the hip',
  step_width: 'Distance between the feet, sideways',
  turn_lean: 'Lean into the turn', turn_rate: 'How quickly it turns',
};
const TURNING = ['turn_lean', 'turn_rate'];
// Headings over the curves.
const PARTS = [
  ['Hips and back', /^(hip|hips|trunk|back|chest|pelvis|bend|side|twist)_?/], ['Head', /^(head|nod|look)/],
  ['Arms', /^(shoulder|elbow|[lr]_(arm|elbow|wrist))/], ['Legs', /^(foot|[lr]_(thigh|knee|ankle))/],
];

let setup, J, SLOTS;
let motion;                     // what is on screen, from the program's list
let gait;                       // name of the gait on screen, if it is one
const gaits = {};               // per gait: base, recording, edits, result, resultEdits
const sets = {};                // everything with edits: the gaits and the single moves
let version = '', savedText = '';
let channel = 'foot_height';
let playing = true, speed = 1, clock = 0;       // clock: seconds since both figures' left landing
let yaw = 0, pitch = 0;
let undo = [], redo = [];

// ---------------------------------------------------------------- edits & curves

const channelOf = (name) => setup.channels.find((c) => c.name === name);
const slotsOf = (c) => (c.sides === 'limb' ? SLOTS : SLOTS / 2);
const clampLimit = (v) => +Math.max(-setup.limit, Math.min(setup.limit, v)).toFixed(1) || 0;
const formatX = (x) => {
  const r2 = Math.round(x * 100) / 100;
  if (Math.abs(x - r2) < 1e-4) return r2.toFixed(2);
  const s = x.toFixed(4).replace(/0+$/, '');
  return s.endsWith('.') ? s + '00' : s;
};
const makeGridCurve = (n, step) => ({
  mode: 'smooth',
  explicit: false,
  points: Array.from({ length: n }, (_, i) => ({ x: +(i * step).toFixed(4), y: 0 })),
});
const emptyGaitCurve = (c) => makeGridCurve(slotsOf(c), 1 / SLOTS);
const emptyMoveCurve = (m) => makeGridCurve(m.slots, m.step);
const emptyEdits = () => ({
  curves: Object.fromEntries(setup.channels.map((c) => [c.name, emptyGaitCurve(c)])),
  numbers: Object.fromEntries(setup.numbers.map((n) => [n.name, 0])),
});
const emptyMove = (m) => ({
  curves: Object.fromEntries(m.joints.map((j) => [j, emptyMoveCurve(m)])),
  numbers: Object.fromEntries(m.efforts.map((e) => [e, 0])),
});
const isCurveEdited = (curve) => !!curve && (curve.explicit || curve.mode !== 'smooth' || curve.points.some((p) => p.y !== 0));
const clone = (x) => JSON.parse(JSON.stringify(x));

function sortDedupPoints(points) {
  points.sort((a, b) => a.x - b.x);
  const out = [];
  for (const p of points) {
    if (out.length && Math.abs(out[out.length - 1].x - p.x) < 1e-4) out[out.length - 1] = p;
    else out.push(p);
  }
  return out;
}

function setCurvePoint(curve, x, y) {
  const hit = curve.points.find((p) => Math.abs(p.x - x) < 1e-4);
  if (hit) { hit.x = x; hit.y = y; }
  else { curve.points.push({ x, y }); curve.points = sortDedupPoints(curve.points); }
}

function evalSegment(mode, p0, p1, p2, p3, x) {
  const dt = Math.max(1e-6, p2.x - p1.x);
  const u = Math.max(0, Math.min(1, (x - p1.x) / dt));
  if (mode === 'step') return x >= p2.x ? p2.y : p1.y;
  if (mode === 'linear') return p1.y + (p2.y - p1.y) * u;
  if (mode === 'ease') { const s = u * u * (3 - 2 * u); return p1.y + (p2.y - p1.y) * s; }
  const m1 = p1.x - p0.x > 1e-5 ? (p2.y - p0.y) / (p2.x - p0.x) : 0.5 * (p2.y - p1.y) / dt;
  const m2 = p3.x - p2.x > 1e-5 ? (p3.y - p1.y) / (p3.x - p1.x) : 0.5 * (p2.y - p1.y) / dt;
  const u2 = u * u, u3 = u2 * u;
  return (2 * u3 - 3 * u2 + 1) * p1.y + (u3 - 2 * u2 + u) * (m1 * dt) + (-2 * u3 + 3 * u2) * p2.y + (u3 - u2) * (m2 * dt);
}

function evalSegments(pts, x) {
  for (let i = 0; i + 1 < pts.length; i += 2) {
    const a = pts[i], b = pts[i + 1];
    if (x >= a.x && x <= b.x) {
      const dt = Math.max(1e-6, b.x - a.x);
      const u = Math.max(0, Math.min(1, (x - a.x) / dt));
      return a.y + (b.y - a.y) * u;
    }
  }
  return 0;
}

function evalOpenCurve(curve, time, slots, step) {
  const pts = curve.points;
  if (!pts.length) return 0;
  if (!curve.explicit) {
    if (slots === 1) return pts[0].y;
    const x = Math.max(0, time / step), i = Math.floor(x), u = x - i;
    const at = (s) => (s >= 0 && s < pts.length ? pts[s].y : 0);
    const v = (d) => at(Math.max(1, i + d) - 1);
    const [a, b, c, d] = [v(0), v(1), v(2), v(3)];
    if (curve.mode === 'step') return b;
    if (curve.mode === 'linear') return b + (c - b) * u;
    if (curve.mode === 'segments') return i % 2 === 0 ? b + (c - b) * u : 0;
    if (curve.mode === 'ease') return b + (c - b) * (u * u * (3 - 2 * u));
    return b + 0.5 * u * (c - a + u * (2 * a - 5 * b + 4 * c - d + u * (3 * (b - c) + d - a)));
  }
  if (curve.mode === 'segments') return evalSegments(pts, time);
  if (pts.length === 1) return pts[0].y;
  if (time <= pts[0].x) return pts[0].y;
  const last = pts.length - 1;
  if (time >= pts[last].x) return pts[last].y;
  let i = 0;
  while (i < last - 1 && pts[i + 1].x <= time) i++;
  return evalSegment(curve.mode, i > 0 ? pts[i - 1] : pts[0], pts[i], pts[i + 1], i + 2 <= last ? pts[i + 2] : pts[last], time);
}

function evalPeriodicCurve(curve, phase, sides) {
  const pts = curve.points;
  if (!pts.length) return 0;
  phase = ((phase % 1) + 1) % 1;
  if (!curve.explicit) {
    const half = SLOTS / 2, grid = new Array(SLOTS).fill(0);
    for (const p of pts) {
      const s = Math.round(p.x * SLOTS);
      if (sides === 'limb' && s >= 0 && s < SLOTS) grid[s] = p.y;
      else if (sides === 'step' && s >= 0 && s < half) grid[s] = grid[s + half] = p.y;
      else if (sides === 'mirror' && s >= 0 && s < half) { grid[s] = p.y; grid[s + half] = -p.y; }
    }
    const x = phase * SLOTS, i = Math.floor(x) % SLOTS, u = x - Math.floor(x);
    const v = (d) => grid[(i + SLOTS + d - 1) % SLOTS];
    const [a, b, c, d] = [v(0), v(1), v(2), v(3)];
    if (curve.mode === 'step') return b;
    if (curve.mode === 'linear') return b + (c - b) * u;
    if (curve.mode === 'segments') return i % 2 === 0 ? b + (c - b) * u : 0;
    if (curve.mode === 'ease') return b + (c - b) * (u * u * (3 - 2 * u));
    return b + 0.5 * u * (c - a + u * (2 * a - 5 * b + 4 * c - d + u * (3 * (b - c) + d - a)));
  }
  if (curve.mode === 'segments') {
    for (let i = 0; i + 1 < pts.length; i += 2) {
      const a = pts[i], b = pts[i + 1];
      if (phase >= a.x && phase <= b.x) {
        const dt = Math.max(1e-6, b.x - a.x);
        const u = Math.max(0, Math.min(1, (phase - a.x) / dt));
        return a.y + (b.y - a.y) * u;
      }
      if (sides === 'step' || sides === 'mirror') {
        const sign = sides === 'mirror' ? -1 : 1;
        const ax = a.x + 0.5, bx = b.x + 0.5;
        if (phase >= ax && phase <= bx) {
          const dt = Math.max(1e-6, bx - ax);
          const u = Math.max(0, Math.min(1, (phase - ax) / dt));
          return sign * (a.y + (b.y - a.y) * u);
        }
      }
    }
    return 0;
  }
  const full = pts.slice();
  if (sides === 'step') for (const p of pts) full.push({ x: p.x + 0.5, y: p.y });
  else if (sides === 'mirror') for (const p of pts) full.push({ x: p.x + 0.5, y: -p.y });
  const n = full.length;
  if (n === 1) return full[0].y;
  let seg, xEval;
  if (phase < full[0].x) { seg = n - 1; xEval = phase + 1; }
  else {
    seg = 0;
    while (seg < n - 1 && full[seg + 1].x <= phase) seg++;
    xEval = phase;
  }
  const get = (k) => {
    const wrap = Math.floor(k / n), idx = ((k % n) + n) % n;
    return { x: full[idx].x + wrap, y: full[idx].y };
  };
  return evalSegment(curve.mode, get(seg - 1), get(seg), get(seg + 1), get(seg + 2), xEval);
}

function readEdits(text) {
  const all = Object.fromEntries([...setup.gaits.map((g) => [g.name, emptyEdits()]), ...setup.moves.map((m) => [m.name, emptyMove(m)])]);
  for (const line of text.split('\n')) {
    const f = line.trim().split(',').map((s) => s.trim());
    if (!f[0] || f[0].startsWith('#')) continue;
    if (f[0] === 'curve' && all[f[1]] && all[f[1]].curves[f[2]]) {
      all[f[1]].curves[f[2]] = { mode: f[3], explicit: true, points: [] };
    } else if (f[0] === 'key' && all[f[1]] && all[f[1]].curves[f[2]]) {
      const curve = all[f[1]].curves[f[2]], x = +f[3], y = +f[4];
      if (!curve.explicit && Math.abs(x * SLOTS - Math.round(x * SLOTS)) > 0.01) curve.explicit = true;
      setCurvePoint(curve, x, y);
    } else if (f[0] === 'joint' && all[f[1]] && all[f[1]].curves[f[2]]) {
      const m = setup.moves.find((z) => z.name === f[1]), curve = all[f[1]].curves[f[2]], x = +f[3], y = +f[4];
      const slot = Math.round(x / m.step);
      if (!curve.explicit && (Math.abs(x / m.step - slot) > 0.01 || slot < 0 || slot >= m.slots)) curve.explicit = true;
      setCurvePoint(curve, x, y);
    } else if (f[0] === 'number' && all[f[1]]) {
      all[f[1]].numbers[f[2]] = +f[3];
    }
  }
  for (const k in all) for (const c in all[k].curves) all[k].curves[c].points = sortDedupPoints(all[k].curves[c].points);
  return all;
}

function writeEdits(all = currentEdits()) {
  const out = [];
  for (const g of setup.gaits) {
    const e = all[g.name];
    for (const n of setup.numbers) if (e.numbers[n.name]) out.push(`number,${g.name},${n.name},${e.numbers[n.name]}`);
    for (const c of setup.channels) {
      const curve = e.curves[c.name];
      if (curve.explicit) {
        out.push(`curve,${g.name},${c.name},${curve.mode}`);
        for (const p of curve.points) out.push(`key,${g.name},${c.name},${formatX(p.x)},${p.y}`);
      } else {
        for (const p of curve.points) if (p.y) out.push(`key,${g.name},${c.name},${formatX(p.x)},${p.y}`);
      }
    }
  }
  for (const m of setup.moves) {
    const e = all[m.name];
    for (const n of m.efforts) if (e.numbers[n]) out.push(`number,${m.name},${n},${e.numbers[n]}`);
    for (const j of m.joints) {
      const curve = e.curves[j];
      if (curve.explicit) {
        out.push(`curve,${m.name},${j},${curve.mode}`);
        for (const p of curve.points) out.push(`joint,${m.name},${j},${formatX(p.x)},${p.y}`);
      } else {
        for (const p of curve.points) if (p.y) out.push(`joint,${m.name},${j},${formatX(p.x)},${p.y}`);
      }
    }
  }
  return out.join('\n') + '\n';
}

const unsaved = () => writeEdits(currentEdits()) !== writeEdits(readEdits(savedText));
const currentEdits = () => Object.fromEntries(Object.entries(sets).map(([k, g]) => [k, g.edits]));
const snapshot = () => JSON.stringify(currentEdits());

function remember(before) {
  if (before === snapshot()) return;
  undo.push(before);
  if (undo.length > 200) undo.shift();
  redo = [];
}

function restore(from, to) {
  if (!from.length) return;
  to.push(snapshot());
  const all = JSON.parse(from.pop());
  for (const k in all) sets[k].edits = all[k];
  selectedPoint = null;
  changed(true);
}

/** Value of a gait edit curve at phase `p`. */
const editAtPhase = (edits, c, p) => evalPeriodicCurve(edits.curves[c.name], p, c.sides);

/** Adds `delta` at point index `idx` of a gait curve as it was in `start`, taking neighbours along. */
function bendPoint(c, startCurve, idx, delta, spread = +$('spread').value) {
  const out = clone(startCurve), n = out.points.length;
  if (!n) return;
  const reach = out.mode === 'segments' ? 0 : Math.min(spread, Math.floor((n - 1) / 2));
  for (let k = -reach; k <= reach; k++) {
    let at = idx + k, sign = 1;
    if (c.sides === 'limb') at = ((at % n) + n) % n;
    else {
      if (at < 0 || at >= n) {
        const wraps = Math.floor(at / n);
        at = ((at % n) + n) % n;
        if (c.sides === 'mirror' && Math.abs(wraps) % 2 === 1) sign = -1;
      }
    }
    const base = startCurve.points[at].y;
    out.points[at].y = clampLimit(base + sign * delta * 0.5 * (1 + Math.cos((Math.PI * k) / (reach + 1))));
  }
  gaits[gait].edits.curves[c.name] = out;
}

// ---------------------------------------------------------------- measuring

const DEG = 180 / Math.PI;
const mean = (v) => v.reduce((a, b) => a + b, 0) / v.length;
const at = (cycle, i, name) => cycle.joints[i][J[name]];
// Angle in the side view of the line a -> b from straight up (or down): + = towards the front.
const tilt = (a, b) => Math.atan2(b[2] - a[2], b[1] - a[1]) * DEG;
const swing = (a, b) => Math.atan2(b[2] - a[2], a[1] - b[1]) * DEG;

function flatPitch(cycle, s) {
  // The foot's pitch while it is flat on the floor (the first half of its time down).
  const n = cycle.joints.length, down = (cycle.ground_time / cycle.cycle_time) * n, v = [];
  for (let k = Math.ceil(0.25 * down); k <= 0.5 * down; k++) v.push(pitchOf(cycle, (k + (s === 'r_' ? n / 2 : 0)) % n, s));
  return v.length ? mean(v) : 0;
}
function pitchOf(cycle, i, s) {
  const a = at(cycle, i, s + 'ankle'), t = at(cycle, i, s + 'toe');
  return Math.atan2(t[1] - a[1], t[2] - a[2]) * DEG;
}

const MEASURES = {
  hip_height: (c, i) => 50 * (at(c, i, 'l_hip')[1] + at(c, i, 'r_hip')[1]),
  trunk_lean: (c, i) => tilt(at(c, i, 'hips'), at(c, i, 'neck')),
  back_low: (c, i) => tilt(at(c, i, 'hips'), at(c, i, 'back_1')),
  back_mid: (c, i) => tilt(at(c, i, 'back_1'), at(c, i, 'back_2')),
  back_top: (c, i) => tilt(at(c, i, 'back_2'), at(c, i, 'neck')),
  head_pitch: (c, i) => tilt(at(c, i, 'neck'), at(c, i, 'head')),
  chest_turn: (c, i) => { const l = at(c, i, 'l_shoulder'), r = at(c, i, 'r_shoulder'); return Math.atan2(r[2] - l[2], r[0] - l[0]) * DEG; },
  pelvis_turn: (c, i) => { const l = at(c, i, 'l_hip'), r = at(c, i, 'r_hip'); return Math.atan2(r[2] - l[2], r[0] - l[0]) * DEG; },
  shoulder_swing: (c, i, s) => swing(at(c, i, s + 'shoulder'), at(c, i, s + 'elbow')),
  shoulder_out: (c, i, s) => { const a = at(c, i, s + 'shoulder'), b = at(c, i, s + 'elbow'); return Math.atan2((s === 'r_' ? 1 : -1) * (b[0] - a[0]), a[1] - b[1]) * DEG; },
  elbow_bend: (c, i, s) => {
    const [a, b, d] = ['shoulder', 'elbow', 'wrist'].map((k) => at(c, i, s + k));
    const u = [0, 1, 2].map((k) => b[k] - a[k]), v = [0, 1, 2].map((k) => d[k] - b[k]);
    return Math.acos(Math.max(-1, Math.min(1, (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / (Math.hypot(...u) * Math.hypot(...v))))) * DEG;
  },
  foot_forward: (c, i, s) => 100 * (at(c, i, s + 'ankle')[2] - at(c, i, s + 'hip')[2]),
  foot_height: (c, i, s) => 100 * at(c, i, s + 'ankle')[1],
  foot_pitch: (c, i, s, flat) => pitchOf(c, i, s) - flat[s],
};

/** A channel's value over the whole cycle, evened out over both sides as the edits are. */
function curve(cycle, c, scale = 1) {
  const n = cycle.joints.length, f = MEASURES[c.name];
  const flat = c.name === 'foot_pitch' ? { l_: flatPitch(cycle, 'l_'), r_: flatPitch(cycle, 'r_') } : null;
  const k = c.unit === 'cm' ? scale : 1;
  const one = (i, s) => k * f(cycle, i % n, s, flat);
  return cycle.joints.map((_, i) => {
    const other = i + n / 2;
    if (c.sides === 'limb') return 0.5 * (one(i, 'l_') + one(other, 'r_'));
    return c.sides === 'mirror' ? 0.5 * (one(i) - one(other)) : 0.5 * (one(i) + one(other));
  });
}

/** Recordings are scaled to our leg length. */
const recScale = (g) => (g.recording.cycle ? g.result.leg / g.recording.cycle.leg : 1);
const duty = (cycle) => cycle.ground_time / cycle.cycle_time;
const smooth = (u) => { u = Math.max(0, Math.min(1, u)); return u * u * (3 - 2 * u); };
/** Share of a swinging foot's edit that applies (as in src/motion_edits.rs). */
function swingWindow(p, d) {
  const s = ((((p % 1) + 1) % 1) - d) / (1 - d);
  return s <= 0 ? 0 : smooth(s / 0.12) * (1 - smooth((s - 0.88) / 0.12));
}
const isFoot = (c) => c.name.startsWith('foot_');

/** How far a curve is from the recorded one on average, or null. */
function gapOf(g, cycle, c) {
  if (!g.recording.cycle) return null;
  const a = curve(cycle, c), b = curve(g.recording.cycle, c, recScale(g));
  return mean(a.map((v, i) => Math.abs(v - b[i])));
}

function figureGap(g, cycle) {
  if (!g.recording.cycle) return null;
  const k = recScale(g);
  return 100 * mean(cycle.joints.map((f, i) => mean(f.map((p, j) => {
    const q = g.recording.cycle.joints[i][j];
    return Math.hypot(p[0] - k * q[0], p[1] - k * q[1], p[2] - k * q[2]);
  }))));
}

// ---------------------------------------------------------------- talking to the program

async function call(path, body, headers = {}) {
  const r = await fetch(path, body === undefined ? {} : { method: 'POST', body, headers: { 'X-Motion-Editor': '1', ...headers } });
  const data = await r.json();
  if (!r.ok) throw Object.assign(new Error(data.error), { status: r.status });
  return data;
}

let running = false;
async function preview() {
  if (!motion.cycle) return previewPlay();
  if (running) return;
  running = true;
  try {
    for (;;) {
      const name = [gait, ...Object.keys(gaits)].find((k) => JSON.stringify(gaits[k].edits) !== gaits[k].tried);
      if (!name) break;
      const g = gaits[name], edits = clone(g.edits);
      g.tried = JSON.stringify(edits);
      try {
        g.result = await call(`/api/preview?gait=${name}`, writeEdits());
        g.resultEdits = edits;
        g.failed = '';
      } catch (e) {
        g.failed = e.message;
      }
      refresh();
    }
  } finally {
    running = false;
  }
}

async function save() {
  $('save').disabled = true;
  try {
    const s = await call('/api/save', writeEdits(), { 'X-Started-From': version });
    adopt(s);
    notice('');
  } catch (e) {
    if (e.status === 409) {
      notice(`${e.message} Your edits here aren't saved.`, [
        ['Load the file', () => load(true)],
        ['Overwrite it with mine', async () => { version = (await call('/api/saved')).version; save(); }],
      ]);
    } else notice(`Not saved: ${e.message}`);
  }
  refresh();
}

function adopt(s) { version = s.version; savedText = s.text; showDiff(s); }

async function load(force) {
  const s = await call('/api/saved');
  if (!force && s.version === version) return showDiff(s);
  if (!force && unsaved()) {
    return notice(`${setup.file} changed on disk, and you have unsaved edits here.`, [
      ['Load the file', () => load(true)], ['Keep mine for now', () => notice('')],
    ]);
  }
  const before = snapshot();
  adopt(s);
  const all = readEdits(s.text);
  for (const k in all) sets[k].edits = all[k];
  remember(before);
  notice('');
  changed(true);
}

function notice(text, actions = []) {
  const box = $('notice');
  box.hidden = !text;
  box.replaceChildren(text, ...actions.map(([label, act]) => {
    const b = document.createElement('button');
    b.textContent = label;
    b.onclick = act;
    return b;
  }));
}

// ---------------------------------------------------------------- the figures

const wrap = (p) => ((p % 1) + 1) % 1;
function pose(cycle, p) {
  const n = cycle.joints.length, x = wrap(p) * n, i = Math.floor(x) % n, u = x - Math.floor(x);
  const a = cycle.joints[i], b = cycle.joints[(i + 1) % n];
  return a.map((q, j) => q.map((v, k) => v + (b[j][k] - v) * u));
}

function fit(canvas) {
  const r = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * r) || canvas.height !== Math.round(h * r)) {
    canvas.width = Math.round(w * r);
    canvas.height = Math.round(h * r);
  }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(r, 0, 0, r, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return [ctx, w, h];
}

const layout = { ppm: 200, floor: 400, pane: 0, wide: 0 };
/** [right, up, forward] to screen x, y and nearness, for the pane's centre `cx`. */
function project(p, cx, k) {
  const x = (p[2] * Math.cos(yaw) + p[0] * Math.sin(yaw)) * k;
  const near = (p[0] * Math.cos(yaw) - p[2] * Math.sin(yaw)) * k;
  const y = p[1] * k;
  return [cx + x * layout.ppm, layout.floor - (y * Math.cos(pitch) - near * Math.sin(pitch)) * layout.ppm, near];
}

function drawFigure(ctx, joints, contact, cx, k, col, width) {
  const p = joints.map((q) => project(q, cx, k));
  const line = (names, color) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.beginPath();
    names.forEach((n, i) => ctx[i ? 'lineTo' : 'moveTo'](p[J[n]][0], p[J[n]][1]));
    ctx.stroke();
  };
  const side = (s, color, down) => {
    line(['hip', 'knee', 'ankle', 'toe'].map((n) => s + n), color);
    line(['back_2', ...['shoulder', 'elbow', 'wrist'].map((n) => s + n)], color);
    if (down) {
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(p[J[s + 'toe']][0], p[J[s + 'toe']][1], width * 0.95, 0, 7);
      ctx.fill();
    }
  };
  const trunk = () => {
    line(['l_hip', 'hips', 'r_hip'], col.mid);
    line(['hips', 'back_1', 'back_2', 'neck', 'head'], col.mid);
    const [a, b] = [joints[J.neck], joints[J.head]], l = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) || 1;
    const top = project(b.map((v, i) => v + ((v - a[i]) / l) * (0.1 / k)), cx, k);
    ctx.beginPath();
    ctx.arc(top[0], top[1], 0.11 * layout.ppm, 0, 7);
    ctx.stroke();
  };
  const rightNear = p[J.r_hip][2] >= p[J.l_hip][2];
  const right = () => side('r_', col.near, contact[1]), left = () => side('l_', col.far, contact[0]);
  (rightNear ? left : right)();
  trunk();
  (rightNear ? right : left)();
  return p;
}

function drawFloor(ctx, x0, x1, metres) {
  const y = layout.floor + 4;
  ctx.strokeStyle = '#77736a';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(x0, y);
  ctx.lineTo(x1, y);
  ctx.stroke();
  // Marks every half metre pass by at running speed (seen from the side).
  if (Math.abs(Math.cos(yaw)) < 0.2) return;
  ctx.strokeStyle = '#a5a093';
  const step = 0.5 * layout.ppm * Math.cos(yaw);
  const off = (((-metres * layout.ppm * Math.cos(yaw)) % step) + step) % step;
  ctx.save();
  ctx.beginPath();
  ctx.rect(x0, y, x1 - x0, 20);
  ctx.clip();
  ctx.beginPath();
  for (let x = x0 + off; x < x1 + 12; x += Math.abs(step)) { ctx.moveTo(x, y); ctx.lineTo(x - 9, y + 12); }
  ctx.stroke();
  ctx.restore();
}

let gripsAt = [], grabbed = null, hovered = null;

function drawStage() {
  if (!motion.cycle) return drawPlay();
  const [ctx, w, h] = fit($('stage'));
  const g = gaits[gait], ours = g.result, rec = g.recording.cycle;
  layout.floor = h - 34;
  layout.pane = w / 3;
  layout.ppm = Math.min((h - 90) / 1.95, layout.pane / 1.75);
  const pOurs = clock / ours.cycle_time, pRec = playing && rec ? clock / rec.cycle_time : pOurs;
  const k = recScale(g);
  const title = (i, text, color) => {
    ctx.fillStyle = color;
    ctx.font = '600 15px system-ui, sans-serif';
    ctx.fillText(text, i * layout.pane + 4, 18);
    if (i) { ctx.fillStyle = '#d3cec2'; ctx.fillRect(i * layout.pane - 12, 4, 1, h - 10); }
  };
  const centre = (i) => (i + 0.46) * layout.pane;
  const floor = (i, metres) => drawFloor(ctx, i * layout.pane, (i + 1) * layout.pane - 24, metres);
  const downAt = (c, p) => c.contact[Math.floor(wrap(p) * c.contact.length)];

  title(0, rec ? `Recorded runner, ${rec.speed.toFixed(1)} m/s` : 'Recorded runner', COLORS.rec.near);
  title(1, `Our character, ${ours.speed.toFixed(1)} m/s`, COLORS.now.near);
  title(2, 'Both, lined up at every landing', '#3a362d');
  if (rec) {
    floor(0, pRec * rec.cycle_time * rec.speed * k);
    drawFigure(ctx, pose(rec, pRec), downAt(rec, pRec), centre(0), k, COLORS.rec, 5);
  }
  floor(1, pOurs * ours.cycle_time * ours.speed);
  const shown = drawFigure(ctx, pose(ours, pOurs), downAt(ours, pOurs), centre(1), 1, COLORS.now, 5);
  floor(2, pOurs * ours.cycle_time * ours.speed);
  if (rec) drawFigure(ctx, pose(rec, pOurs), downAt(rec, pOurs), centre(2), k, COLORS.rec, 4.5);
  drawFigure(ctx, pose(ours, pOurs), downAt(ours, pOurs), centre(2), 1, COLORS.now, 3);

  gripsAt = setup.joints.map((name, j) => ({ name, x: shown[j][0], y: shown[j][1] })).filter((q) => GRIPS[q.name.replace(/^[lr]_/, '')]);
  const active = grabbed || hovered;
  for (const q of gripsAt) {
    const hot = active && active.name === q.name;
    if (!hot && (playing || Math.cos(yaw) < 0.8)) continue;
    ctx.beginPath();
    ctx.arc(q.x, q.y, hot ? 8 : 5, 0, 7);
    ctx.fillStyle = hot ? '#fff' : '#eeebe4';
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = COLORS.now.near;
    ctx.stroke();
  }
}

let hintUntil = 0;
const defaultHint = () => (motion.cycle ? DEFAULT_HINT : playHint());
const DEFAULT_HINT = 'Drag a joint of our character to edit it at this moment, on both sides alike. Drag beside it to turn the view.';

function gripUnder(e) {
  const r = $('stage').getBoundingClientRect(), x = e.clientX - r.left, y = e.clientY - r.top;
  const near = gripsAt.map((q) => ({ q, d: Math.hypot(q.x - x, q.y - y) })).sort((a, b) => a.d - b.d)[0];
  return near && near.d < 16 ? near.q : null;
}

function gaitPointForPhase(curve, c, p) {
  const maxX = c.sides === 'limb' ? 1 : 0.5;
  const wrapped = wrap(p);
  const sign = c.sides === 'mirror' && wrapped >= 0.5 ? -1 : 1;
  const x = wrapped >= maxX ? wrapped - 0.5 : wrapped;
  let best = -1, bestD = Infinity;
  curve.points.forEach((pt, i) => {
    const raw = Math.abs(pt.x - x);
    const d = Math.min(raw, maxX - raw);
    if (d < bestD) { bestD = d; best = i; }
  });
  return { x, sign, index: best, dist: bestD };
}

function startStage(e) {
  if (!motion.cycle) return startPlayStage(e);
  const q = gripUnder(e);
  $('stage').setPointerCapture(e.pointerId);
  if (!q) { grabbed = { turn: true, x: e.clientX, y: e.clientY, yaw, pitch }; return; }
  if (Math.cos(yaw) < 0.8) { $('hint').textContent = 'Go back to the side view to drag a joint.'; return; }
  setPlaying(false);
  const g = gaits[gait], p = wrap(clock / g.result.cycle_time);
  const kind = q.name.replace(/^[lr]_/, ''), right = q.name.startsWith('r_');
  const primary = GRIPS[kind][GRIPS[kind].length - 1], pc = channelOf(primary);
  const pCurve = g.edits.curves[primary];
  const limbP = wrap(p + (right ? 0.5 : 0));
  const hit = gaitPointForPhase(pCurve, pc, limbP);
  const usePhase = hit.index >= 0 && hit.dist < 0.035 ? wrap(hit.x + (right ? 0.5 : 0) + (limbP >= 0.5 && pc.sides !== 'limb' ? 0.5 : 0)) : p;
  clock = usePhase * g.result.cycle_time;
  const share = swingWindow(wrap(usePhase + (right ? 0.5 : 0)), duty(g.result));
  select(primary);
  if ((kind === 'ankle' || kind === 'toe') && share < 0.1) {
    $('hint').textContent = 'This foot is on the ground here, so it stays put. Move to a moment when it swings, or change the landing on the right.';
    hintUntil = performance.now() + 4000;
    return refresh();
  }
  const before = snapshot();
  const limbAt = wrap(usePhase + (right ? 0.5 : 0));
  const indices = {};
  for (const name of GRIPS[kind]) {
    const ch = channelOf(name), cv = g.edits.curves[name], near = gaitPointForPhase(cv, ch, limbAt);
    if (near.index >= 0 && near.dist < 0.035) {
      indices[name] = { index: near.index, sign: near.sign };
    } else {
      cv.explicit = true;
      const curY = evalPeriodicCurve(cv, limbAt, ch.sides) * near.sign;
      setCurvePoint(cv, +near.x.toFixed(4), clampLimit(curY));
      const idx = cv.points.findIndex((pt) => Math.abs(pt.x - near.x) < 1e-3);
      indices[name] = { index: Math.max(0, idx), sign: near.sign };
    }
  }
  selectedPoint = { kind: 'gait', index: indices[primary].index };
  grabbed = {
    name: q.name, kind, indices, share, before, x: e.clientX, y: e.clientY,
    joints: pose(g.result, usePhase), start: clone(g.edits.curves),
  };
  refresh();
}

function moveStage(e) {
  if (grabbed && !motion.cycle) return movePlayStage(e);
  if (!grabbed) {
    const q = gripUnder(e);
    if ((q && q.name) !== (hovered && hovered.name)) { hovered = q; draw(); }
    $('stage').style.cursor = q ? 'grab' : 'default';
    if (q) $('hint').textContent = `Drag to change: ${gripChannels(q).map((c) => partOf(c).label.toLowerCase()).join('; ')}`;
    else if (performance.now() > hintUntil) $('hint').textContent = defaultHint();
    return;
  }
  const dx = e.clientX - grabbed.x, dy = e.clientY - grabbed.y;
  if (grabbed.turn) {
    yaw = grabbed.yaw + dx * 0.01;
    pitch = Math.max(-0.2, Math.min(1.2, grabbed.pitch + dy * 0.006));
    showViews();
    return draw();
  }
  const fwd = dx / layout.ppm / Math.cos(yaw), up = -dy / layout.ppm;
  const s = grabbed.name.slice(0, 2), J0 = (n) => grabbed.joints[J[n]];
  const moved = (n) => { const q = J0(n); return [q[0], q[1] + up, q[2] + fwd]; };
  const turned = (angle, from, n) => { const d = angle(J0(from), moved(n)) - angle(J0(from), J0(n)); return ((d + 540) % 360) - 180; };
  const followed = (angle, n, to) => { const d = angle(moved(n), J0(to)) - angle(J0(n), J0(to)); return ((d + 540) % 360) - 180; };
  const set = (name, delta) => {
    const info = grabbed.indices[name];
    bendPoint(channelOf(name), grabbed.start[name], info.index, info.sign * delta);
  };
  switch (grabbed.kind) {
    case 'hips': set('hip_height', 100 * up); break;
    case 'neck': set('trunk_lean', turned(tilt, 'hips', 'neck')); break;
    // The back curves between the hips and the neck, which stay about where they are.
    case 'back_1': set('back_low', turned(tilt, 'hips', 'back_1')); set('back_mid', followed(tilt, 'back_1', 'back_2')); break;
    case 'back_2': set('back_mid', turned(tilt, 'back_1', 'back_2')); set('back_top', followed(tilt, 'back_2', 'neck')); break;
    case 'head': set('head_pitch', turned(tilt, 'neck', 'head')); break;
    case 'elbow': set('shoulder_swing', turned(swing, s + 'shoulder', s + 'elbow')); break;
    case 'wrist': set('elbow_bend', turned(swing, s + 'elbow', s + 'wrist')); break;
    case 'ankle':
      set('foot_forward', (100 * fwd) / grabbed.share);
      set('foot_height', (100 * up) / grabbed.share);
      break;
    case 'toe': set('foot_pitch', turned(swing, s + 'ankle', s + 'toe') / grabbed.share); break;
  }
  changed();
}

function endStage() {
  const done = grabbed;
  grabbed = null;
  if (done && !done.turn) {
    remember(done.before);
    refresh();
    if (!motion.cycle) reach(done);
  }
  draw();
}

// ---------------------------------------------------------------- the curve

let plotMap = null, bending = null, hoverSlot = null, selectedPoint = null;

/** Our curve now: what the game showed, plus what has been dragged since. */
function nowCurve(g, c) {
  const n = g.result.joints.length, v = curve(g.result, c), d = duty(g.result);
  return v.map((x, i) => {
    const p = i / n;
    const diff = editAtPhase(g.edits, c, p) - editAtPhase(g.resultEdits, c, p);
    return x + diff * (isFoot(c) ? swingWindow(p, d) : 1);
  });
}

function sampleSeries(v, p) {
  const n = v.length, f = wrap(p) * n, i = Math.floor(f) % n, u = f - Math.floor(f);
  return v[i] * (1 - u) + v[(i + 1) % n] * u;
}

/** Visible control dots on a gait curve across [0, 1). */
function gaitDots(g, c) {
  const cv = g.edits.curves[c.name], d = duty(g.result), out = [];
  cv.points.forEach((pt, index) => {
    const copies = c.sides === 'limb' ? [[pt.x, 1, 0]] : [[pt.x, 1, 0], [pt.x + 0.5, c.sides === 'mirror' ? -1 : 1, 1]];
    for (const [x, sign, copy] of copies) {
      if (isFoot(c) && swingWindow(x, d) < 0.1 && !cv.explicit) continue;
      out.push({ x, y: sign * pt.y, index, sign, copy });
    }
  });
  return out;
}

function nearestGaitDot(e) {
  if (!plotMap || !plotMap.dots) return null;
  const r = $('plot').getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
  let best = null, bestD = 14;
  for (const dot of plotMap.dots) {
    const d = Math.hypot(dot.px - mx, dot.py - my);
    if (d < bestD) { bestD = d; best = dot; }
  }
  return best;
}

function drawPlot() {
  if (!motion.cycle) return drawPlayPlot();
  const g = gaits[gait], c = channelOf(channel), [ctx, w, h] = fit($('plot'));
  const cv = g.edits.curves[c.name], isSeg = cv.mode === 'segments';
  const base = curve(g.base, c), now = nowCurve(g, c), d = duty(g.result);
  const rec = g.recording.cycle ? curve(g.recording.cycle, c, recScale(g)) : null;
  const rawDots = gaitDots(g, c).map((dot) => {
    const share = isFoot(c) ? swingWindow(dot.x, d) : 1;
    const val = isSeg ? sampleSeries(base, dot.x) + share * dot.y : sampleSeries(now, dot.x);
    const unpaired = isSeg && cv.points.length % 2 === 1 && dot.index === cv.points.length - 1;
    return { ...dot, val, unpaired };
  });
  const all = [...base, ...now, ...(rec || []), ...(isSeg ? rawDots.map((q) => q.val) : [])];
  if (!bending) {
    let lo = Math.min(...all), hi = Math.max(...all);
    const pad = Math.max(0.12 * (hi - lo), 4);
    plotMap = { lo: lo - pad, hi: hi + pad };
  }
  const { lo, hi } = plotMap, L = 44, B = 24, W = w - L - 8, H = h - B - 6;
  const X = (p) => L + p * W, Y = (v) => 6 + ((hi - v) / (hi - lo)) * H;

  // When this side's foot is down (for the body: the left foot, then the right one).
  ctx.fillStyle = '#e2ddd1';
  const spans = c.sides === 'limb' ? [[0, d]] : [[0, d], [0.5, 0.5 + d]];
  for (const [a, b] of spans) ctx.fillRect(X(a), 6, X(Math.min(b, 1)) - X(a), H);
  ctx.fillStyle = '#6a655a';
  ctx.font = '12px system-ui, sans-serif';
  ctx.textAlign = 'left';
  ctx.fillText(c.sides === 'limb' ? 'foot on this side down' : 'left foot down', X(0) + 6, 20);
  if (c.sides !== 'limb') ctx.fillText('right foot down', X(0.5) + 6, 20);

  const step = [1, 2, 5, 10, 20, 50, 100].find((s) => (hi - lo) / s <= 7) || 100;
  ctx.textAlign = 'right';
  ctx.lineWidth = 1;
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
    ctx.strokeStyle = v === 0 ? '#aaa496' : '#dcd7ca';
    ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(L + W, Y(v)); ctx.stroke();
    ctx.fillText(`${v}${c.unit === 'deg' ? '°' : ' cm'}`, L - 6, Y(v) + 4);
  }
  ctx.textAlign = 'center';
  for (let p = 0; p <= 1.001; p += 0.25) ctx.fillText(p === 0 || p === 1 ? 'lands' : `${Math.round(p * 100)}%`, Math.min(X(p), w - 18), h - 6);

  const line = (v, color, width, dash = []) => {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i <= v.length; i++) ctx[i ? 'lineTo' : 'moveTo'](X(i / v.length), Y(v[i % v.length]));
    ctx.stroke(); ctx.setLineDash([]);
  };
  // The edit is the band between the motion without edits and the motion now.
  ctx.fillStyle = 'rgba(215, 95, 20, .13)';
  ctx.beginPath();
  for (let i = 0; i <= base.length; i++) ctx.lineTo(X(i / base.length), Y(base[i % base.length]));
  for (let i = base.length; i >= 0; i--) ctx.lineTo(X(i / base.length), Y(now[i % base.length]));
  ctx.fill();
  if (rec) line(rec, COLORS.rec.near, 2.5);
  line(base, '#8a8478', 1.5, [5, 4]);
  line(now, isSeg ? 'rgba(215, 95, 20, 0.35)' : COLORS.now.near, isSeg ? 2 : 2.5);

  const dots = rawDots.map((dot) => ({ ...dot, px: X(dot.x), py: Y(dot.val) }));
  if (isSeg) {
    ctx.strokeStyle = COLORS.now.near;
    ctx.lineWidth = 2.8;
    for (let k = 0; k + 1 < cv.points.length; k += 2) {
      for (const copy of [0, 1]) {
        const a = dots.find((q) => q.index === k && q.copy === copy);
        const b = dots.find((q) => q.index === k + 1 && q.copy === copy);
        if (a && b) {
          ctx.beginPath();
          ctx.moveTo(a.px, a.py);
          ctx.lineTo(b.px, b.py);
          ctx.stroke();
        }
      }
    }
  }

  const play = wrap(clock / g.result.cycle_time);
  ctx.strokeStyle = '#232019'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(X(play), 6); ctx.lineTo(X(play), 6 + H); ctx.stroke();

  Object.assign(plotMap, { L, W, H, n: now.length, dots, base, now, rec });

  const sel = selectedPoint && selectedPoint.kind === 'gait' ? selectedPoint.index : null;
  const hot = bending ? bending.dot : hoverSlot;
  for (const dot of dots) {
    const isSel = sel === dot.index;
    const isHot = hot && hot.index === dot.index && Math.abs(hot.x - dot.x) < 1e-3;
    ctx.beginPath();
    ctx.arc(dot.px, dot.py, isHot ? 7 : isSel ? 6 : 4.5, 0, 7);
    ctx.fillStyle = dot.unpaired ? '#f8f6f1' : (dot.y ? COLORS.now.near : '#f8f6f1');
    ctx.fill();
    ctx.strokeStyle = isSel ? '#232019' : COLORS.now.near;
    ctx.lineWidth = isSel ? 2.5 : 2;
    if (dot.unpaired) ctx.setLineDash([3, 2]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  const active = hot || (sel !== null ? dots.find((q) => q.index === sel) : null);
  const u = c.unit === 'deg' ? '°' : ' cm', f = (v) => v.toFixed(1) + u;
  if (!active) {
    $('readout').textContent = isSeg
      ? 'Linear segments (pairs): double-click to place pairs (p0→p1, gap, p2→p3) · Shift+drag to move in phase · Right-click or Delete to remove.'
      : 'Drag a point up/down · Shift+drag to move in phase · Double-click to add · Right-click or Delete to remove.';
  } else {
    const bVal = sampleSeries(base, active.x), nVal = sampleSeries(now, active.x);
    const rVal = rec ? sampleSeries(rec, active.x) : null;
    const extra = active.unpaired ? ' (unpaired start — add one more point to complete segment)' : '';
    $('readout').textContent = `At ${(active.x * 100).toFixed(1)}% of the stride: without edits ${f(bVal)}, ` +
      `edit ${active.y > 0 ? '+' : ''}${f(active.y)}, now ${f(nVal)}` + (rVal !== null ? `, recorded ${f(rVal)}` : '') + extra;
  }
  showPointBar();
}

function startPlot(e) {
  if (e.button === 2) return;
  if (!motion.cycle) return startPlayPlot(e);
  const dot = nearestGaitDot(e);
  if (!dot) {
    selectedPoint = null;
    draw();
    return;
  }
  $('plot').setPointerCapture(e.pointerId);
  setPlaying(false);
  const c = channelOf(channel), g = gaits[gait];
  const share = isFoot(c) ? swingWindow(dot.x, duty(g.result)) : 1;
  if (isFoot(c) && share < 0.1) {
    $('hint').textContent = 'This foot is on the ground here, so it stays put.';
    hintUntil = performance.now() + 3000;
    selectedPoint = { kind: 'gait', index: dot.index };
    draw();
    return;
  }
  clock = dot.x * g.result.cycle_time;
  selectedPoint = { kind: 'gait', index: dot.index };
  const origPt = g.edits.curves[channel].points[dot.index];
  bending = {
    dot, x: e.clientX, y: e.clientY, shift: e.shiftKey,
    origIndex: dot.index, origX: origPt.x, origY: origPt.y,
    before: snapshot(), start: clone(g.edits.curves[channel]), share,
  };
  draw();
}

function movePlot(e) {
  if (!motion.cycle) return movePlayPlot(e);
  if (!bending) {
    const dot = nearestGaitDot(e);
    $('plot').style.cursor = dot ? (e.shiftKey ? 'move' : 'ns-resize') : 'crosshair';
    const changedHover = (dot && `${dot.index}:${dot.x}`) !== (hoverSlot && `${hoverSlot.index}:${hoverSlot.x}`);
    if (changedHover) { hoverSlot = dot; draw(); }
    return;
  }
  const c = channelOf(channel), g = gaits[gait];
  const deltaY = ((bending.y - e.clientY) / plotMap.H) * (plotMap.hi - plotMap.lo);
  if (bending.shift || e.shiftKey) {
    const out = clone(bending.start);
    out.explicit = true;
    const maxX = c.sides === 'limb' ? 0.998 : 0.498;
    const dxPhase = (e.clientX - bending.x) / plotMap.W;
    const newX = +Math.max(0, Math.min(maxX, bending.origX + dxPhase)).toFixed(4);
    const newY = clampLimit(bending.origY + (bending.dot.sign * deltaY) / bending.share);
    out.points[bending.origIndex] = { x: newX, y: newY };
    out.points = sortDedupPoints(out.points);
    const newIdx = out.points.findIndex((p) => Math.abs(p.x - newX) < 1e-4);
    g.edits.curves[channel] = out;
    if (newIdx >= 0) {
      selectedPoint = { kind: 'gait', index: newIdx };
      bending.dot = { ...bending.dot, index: newIdx, x: newX + (bending.dot.x >= 0.5 && c.sides !== 'limb' ? 0.5 : 0), y: bending.dot.sign * newY };
      clock = bending.dot.x * g.result.cycle_time;
    }
  } else {
    bendPoint(c, bending.start, bending.origIndex, (bending.dot.sign * deltaY) / bending.share);
  }
  changed();
}

function endPlot() {
  const done = bending;
  bending = null;
  if (done) remember(done.before);
  refresh();
  if (done && !motion.cycle && !done.movedX) reach(done);
}

function addGaitPointAt(phase, targetVal) {
  const g = gaits[gait], c = channelOf(channel), d = duty(g.result);
  const p = wrap(phase);
  const share = isFoot(c) ? swingWindow(p, d) : 1;
  if (isFoot(c) && share < 0.1) {
    $('hint').textContent = 'This foot is on the ground here — add a point while the foot is swinging.';
    hintUntil = performance.now() + 3500;
    return;
  }
  const maxX = c.sides === 'limb' ? 1 : 0.5;
  const sign = c.sides === 'mirror' && p >= 0.5 ? -1 : 1;
  const x = +Math.min(maxX - 0.002, p >= maxX ? p - 0.5 : p).toFixed(4);
  const before = snapshot();
  const cv = g.edits.curves[channel];
  const baseVal = sampleSeries(plotMap.base, p);
  const curOffset = evalPeriodicCurve(cv, p, c.sides);
  const offset = targetVal === null ? curOffset : (targetVal - baseVal) / share;
  cv.explicit = true;
  setCurvePoint(cv, x, clampLimit(sign * offset));
  const idx = cv.points.findIndex((pt) => Math.abs(pt.x - x) < 1e-3);
  selectedPoint = idx >= 0 ? { kind: 'gait', index: idx } : null;
  clock = p * g.result.cycle_time;
  remember(before);
  changed(true);
}

function removeGaitPoint(index) {
  const g = gaits[gait], cv = g.edits.curves[channel];
  if (index < 0 || index >= cv.points.length) return;
  const before = snapshot();
  cv.explicit = true;
  cv.points.splice(index, 1);
  selectedPoint = cv.points.length ? { kind: 'gait', index: Math.min(index, cv.points.length - 1) } : null;
  hoverSlot = null;
  remember(before);
  changed(true);
}

function dblClickPlot(e) {
  if (!motion.cycle) return dblClickPlayPlot(e);
  if (!plotMap) return;
  const r = $('plot').getBoundingClientRect();
  const p = (e.clientX - r.left - plotMap.L) / plotMap.W;
  const val = plotMap.hi - ((e.clientY - r.top - 6) / plotMap.H) * (plotMap.hi - plotMap.lo);
  if (p < 0 || p > 1) return;
  setPlaying(false);
  addGaitPointAt(p, val);
}

function contextPlot(e) {
  e.preventDefault();
  if (!motion.cycle) return contextPlayPlot(e);
  const dot = nearestGaitDot(e);
  if (dot) removeGaitPoint(dot.index);
}

function setFormula(mode) {
  if (!motion.cycle) return setPlayFormula(mode);
  const before = snapshot(), cv = gaits[gait].edits.curves[channel];
  if (mode === 'segments' && !cv.explicit && cv.points.every((p) => p.y === 0)) {
    cv.points = [];
    selectedPoint = null;
  }
  cv.mode = mode;
  if (mode !== 'smooth') cv.explicit = true;
  remember(before);
  changed(true);
}

function showPointBar() {
  if (!motion.cycle) return showPlayPointBar();
  const g = gaits[gait], c = channelOf(channel), cv = g.edits.curves[channel];
  $('formula').value = cv.mode;
  const idx = selectedPoint && selectedPoint.kind === 'gait' ? selectedPoint.index : null;
  const pt = idx !== null && idx < cv.points.length ? cv.points[idx] : null;
  $('remove-point').disabled = !pt;
  $('zero-point').disabled = !pt || pt.y === 0;
  $('pt-x').disabled = !pt;
  $('pt-y').disabled = !pt;
  $('pt-x-unit').textContent = '%';
  $('pt-y-unit').textContent = c.unit === 'deg' ? '°' : ' cm';
  if (pt) {
    if (document.activeElement !== $('pt-x')) $('pt-x').value = +(pt.x * 100).toFixed(2);
    if (document.activeElement !== $('pt-y')) $('pt-y').value = pt.y;
  } else {
    $('pt-x').value = '';
    $('pt-y').value = '';
  }
}

function applyPointInput(which) {
  if (!motion.cycle) return applyPlayPointInput(which);
  const idx = selectedPoint && selectedPoint.kind === 'gait' ? selectedPoint.index : null;
  const g = gaits[gait], c = channelOf(channel), cv = g.edits.curves[channel];
  if (idx === null || idx >= cv.points.length) return;
  const before = snapshot();
  if (which === 'x') {
    const raw = parseFloat($('pt-x').value);
    if (!Number.isFinite(raw)) return;
    const maxX = c.sides === 'limb' ? 0.998 : 0.498;
    const nx = +Math.max(0, Math.min(maxX, raw / 100)).toFixed(4);
    cv.explicit = true;
    cv.points[idx].x = nx;
    cv.points = sortDedupPoints(cv.points);
    const nIdx = cv.points.findIndex((p) => Math.abs(p.x - nx) < 1e-4);
    selectedPoint = nIdx >= 0 ? { kind: 'gait', index: nIdx } : null;
    clock = nx * g.result.cycle_time;
  } else {
    const raw = parseFloat($('pt-y').value);
    if (!Number.isFinite(raw)) return;
    cv.points[idx].y = clampLimit(raw);
  }
  remember(before);
  changed(true);
}

function copyRecording() {
  const g = gaits[gait], c = channelOf(channel), before = snapshot();
  const now = curve(g.result, c), rec = curve(g.recording.cycle, c, recScale(g)), d = duty(g.result);
  let cv = g.edits.curves[c.name];
  if (!cv.points.length) cv = g.edits.curves[c.name] = emptyGaitCurve(c);
  for (const pt of cv.points) {
    const w = isFoot(c) ? swingWindow(pt.x, d) : 1;
    if (w < 0.3) continue;
    const cur = sampleSeries(now, pt.x), target = sampleSeries(rec, pt.x);
    pt.y = clampLimit(editAtPhase(g.resultEdits, c, pt.x) + (target - cur) / w);
  }
  remember(before);
  changed(true);
}

// ---------------------------------------------------------------- the panels

function row(tag, ...cells) {
  const tr = document.createElement('tr');
  for (const c of cells) { const td = document.createElement(tag); td.textContent = c; tr.append(td); }
  return tr;
}

function showStats() {
  const g = gaits[gait], rec = g.recording.cycle, k = recScale(g);
  const up = (c, s) => 100 * s * (Math.max(...c.joints.map((f) => Math.max(f[J.l_ankle][1], f[J.r_ankle][1]))));
  const bob = (c, s) => { const y = c.joints.map((f) => f[J.hips][1]); return 100 * s * (Math.max(...y) - Math.min(...y)); };
  // Each foot's place beside the middle of the hips while it is down.
  const width = (c, s) => 100 * s * (c.joints[9][J.l_ankle][0] * -1 + c.joints[c.joints.length / 2 + 9][J.r_ankle][0]);
  const round = (c) => mean(c.joints.map((_, i) => MEASURES.back_top(c, i) - MEASURES.back_low(c, i)));
  const lean = (c) => mean(c.joints.map((_, i) => MEASURES.trunk_lean(c, i)));
  const rows = [
    ['Speed', (c) => `${c.speed.toFixed(1)} m/s`],
    ['On the ground, per step', (c) => `${c.ground_time.toFixed(2)} s`],
    ['In the air, per step', (c) => `${c.air_time.toFixed(2)} s`],
    ['Steps per second', (c) => (2 / c.cycle_time).toFixed(2)],
    ['Trunk lean', (c) => `${lean(c).toFixed(0)}°`],
    ['Back rounds forward by', (c) => `${round(c).toFixed(0)}°`],
    ['Highest ankle lift', (c, s) => `${up(c, s).toFixed(0)} cm`],
    ['Hip rise and fall', (c, s) => `${bob(c, s).toFixed(0)} cm`],
    ['Between the feet, sideways', (c, s) => `${width(c, s).toFixed(0)} cm`],
  ];
  const t = $('stats'), head = document.createElement('thead'), body = document.createElement('tbody');
  head.append(row('th', '', 'Recorded', 'Without edits', 'With edits'));
  for (const [label, f] of rows) body.append(row('td', label, rec ? f(rec, k) : '-', f(g.base, 1), f(g.result, 1)));
  if (rec) body.append(row('td', 'Joints off by, on average', '', `${figureGap(g, g.base).toFixed(1)} cm`, `${figureGap(g, g.result).toFixed(1)} cm`));
  t.replaceChildren(head, body);
}

function showEdits() {
  const g = gaits[gait], box = $('edits'), items = [];
  const item = (title, detail, how, buttons) => {
    const div = document.createElement('div'), text = document.createElement('div'), small = document.createElement('small');
    div.className = 'edit';
    small.textContent = detail;
    small.className = how;
    text.append(title, small);
    div.append(text, ...buttons.map(([label, act]) => { const b = document.createElement('button'); b.textContent = label; b.onclick = act; return b; }));
    items.push(div);
  };
  const clear = (act) => () => { const before = snapshot(); act(); remember(before); changed(true); };
  for (const n of setup.numbers) {
    const v = g.edits.numbers[n.name];
    if (v) item(NUMBER_LABELS[n.name], `${v > 0 ? '+' : ''}${v} ${n.unit}`, '', [['Clear', clear(() => { g.edits.numbers[n.name] = 0; })]]);
  }
  for (const c of setup.channels) {
    const cv = g.edits.curves[c.name];
    if (!isCurveEdited(cv)) continue;
    const vals = cv.points.map((p) => p.y).filter(Boolean);
    const u = c.unit === 'deg' ? '°' : ' cm';
    const most = vals.length ? vals.reduce((a, b) => (Math.abs(b) > Math.abs(a) ? b : a)) : 0;
    const modeTag = cv.mode !== 'smooth' ? `, ${cv.mode}` : '';
    let detail = cv.explicit
      ? `${cv.points.length} point${cv.points.length === 1 ? '' : 's'}${modeTag}` + (most ? `, up to ${most > 0 ? '+' : ''}${most}${u}` : '')
      : `${vals.length} point${vals.length > 1 ? 's' : ''}, up to ${most > 0 ? '+' : ''}${most}${u}`;
    let how = '';
    const a = gapOf(g, g.base, c), b = gapOf(g, g.result, c);
    if (a !== null) {
      how = b > a + 0.15 ? 'worse' : 'better';
      detail += `. Off the recording by ${b.toFixed(1)}${u}, ${a.toFixed(1)}${u} without it` + (how === 'worse' ? ': clear it if the code has caught up' : '');
    }
    item(c.label, detail, how, [['Show', () => { select(c.name); refresh(); }], ['Clear', clear(() => { g.edits.curves[c.name] = emptyGaitCurve(c); selectedPoint = null; })]]);
  }
  if (items.length > 1) {
    const b = document.createElement('button');
    b.textContent = `Clear all ${gait} edits`;
    b.onclick = clear(() => { g.edits = emptyEdits(); selectedPoint = null; });
    items.push(b);
  }
  if (!items.length) items.push('None: the motion is what the code makes it.');
  box.replaceChildren(...items);
}

function showDiff({ diff, kept_files: kept }) {
  const box = $('diff');
  const lines = diff.split('\n').filter((l) => /^[+-](?![+-])/.test(l));
  const scenes = [...new Set(kept.map((f) => f.replace(/^.*\/|\.\w+$/g, '')))];
  const approved = scenes.length ? [`\nAlso commit motion_guard/baseline/, the versions kept for: ${scenes.join(', ')}`] : [];
  $('diff-title').textContent = lines.length ? `Not committed yet: ${lines.length} line${lines.length > 1 ? 's' : ''}` : 'Not committed yet';
  box.replaceChildren(...(lines.length ? lines.map((l) => {
    const s = document.createElement('span');
    s.className = l[0] === '+' ? 'add' : 'del';
    s.textContent = l + '\n';
    return s;
  }) : [`Nothing: ${setup.file} is as last committed.`]), ...approved);
}

/** The sliders for this motion: [set, number, its words]. */
function slidersHere() {
  if (motion.gait) return setup.numbers.filter((n) => TURNING.includes(n.name) === !motion.cycle).map((n) => [motion.gait, n, NUMBER_LABELS[n.name]]);
  return motion.moves.flatMap((m) => moveOf(m).efforts.map((e) => { const n = setup.efforts.find((x) => x.name === e); return [m, n, n.label]; }));
}

let slidersFor = '';
function showNumbers() {
  const box = $('numbers'), sliders = slidersHere();
  $('numbers-box').hidden = !sliders.length;
  const hasFlipTiming = sliders.some(([, n]) => n.name === 'flip_angle');
  $('numbers-title').textContent = motion.cycle ? 'Timing and landing' : motion.gait ? 'Taking the turn' : hasFlipTiming ? 'Push and timing' : sliders.some(([, n]) => n.name === 'push_strength') ? 'Push' : sliders.some(([, n]) => n.name === 'hand_height') ? 'Hands on the wall' : 'Timing';
  const which = `${motion.id} ${motion.moves}`;
  if (slidersFor !== which) {
    slidersFor = which;
    box.replaceChildren(...sliders.map(([set, n, words]) => {
      const label = document.createElement('label'), out = document.createElement('output'), input = document.createElement('input');
      Object.assign(input, { type: 'range', min: -n.limit, max: n.limit, step: { cm: 0.5, '%': 1, 's': 0.005, deg: 5 }[n.unit] || 0.005, id: `n-${n.name}` });
      out.id = `v-${n.name}`;
      let before = null;
      input.oninput = () => { before ??= snapshot(); sets[set].edits.numbers[n.name] = +input.value; changed(); };
      input.onchange = () => { if (before) remember(before); before = null; refresh(); };
      label.append(words, out, input);
      return label;
    }));
  }
  for (const [set, n] of sliders) {
    const v = sets[set].edits.numbers[n.name], g = gaits[gait];
    $(`n-${n.name}`).value = v;
    const cartTotal = set === 'cart-full' && {
      flip_angle: `${Math.min(290, Math.max(90, 140 + v)).toFixed(0)} deg`,
      rebound_window: `${Math.min(0.5, Math.max(0, 0.15 + v)).toFixed(2)} s`,
      flip_carry: `${Math.min(95, Math.max(20, 60 + v)).toFixed(0)}%`,
    }[n.name];
    const total = (motion.cycle && { contact_time: `${g.result.ground_time.toFixed(2)} s`, step_rate: (2 / g.result.cycle_time).toFixed(2) }[n.name]) || cartTotal;
    $(`v-${n.name}`).textContent = `${v > 0 ? '+' : ''}${v}${n.unit === '%' ? '%' : ` ${n.unit}`}` + (total ? ` (now ${total})` : '');
  }
}

/** The list of curves under headings, `item` making each button. */
function underHeadings(list, item) {
  return PARTS.flatMap(([title, those]) => {
    const here = list.filter((c) => those.test(c.name));
    if (!here.length) return [];
    const h = document.createElement('h3');
    h.textContent = title;
    return [h, ...here.map(item)];
  });
}

function showChannels() {
  const g = gaits[gait];
  $('channels').replaceChildren(...underHeadings(setup.channels, (c) => {
    const b = document.createElement('button'), name = document.createElement('span'), gap = document.createElement('span');
    b.setAttribute('role', 'option');
    b.setAttribute('aria-selected', c.name === channel);
    name.textContent = c.label;
    if (isCurveEdited(g.edits.curves[c.name])) name.className = 'edited';
    const v = gapOf(g, g.result, c);
    gap.className = 'gap';
    gap.textContent = v === null ? '' : `off ${v.toFixed(0)}${c.unit === 'deg' ? '°' : ' cm'}`;
    b.append(name, gap);
    b.onclick = () => { select(c.name); refresh(); };
    return b;
  }));
  const c = channelOf(channel), r = g.recording;
  $('plot-title').textContent = `${c.label} (+ is ${c.plus})`;
  $('copy').hidden = !r.cycle;
  $('copy').disabled = !r.may_copy;
  $('copy').textContent = 'Copy the recorded curve';
  $('copy').title = r.may_copy ? 'Set this curve so that ours follows the recorded one.'
    : "This recording's licence doesn't allow changed copies, so its curve can't be put into the game's files.";
}

function showMissing() {
  const r = gaits[gait].recording, box = $('missing');
  box.hidden = !!r.cycle;
  if (r.cycle) return;
  if (r.none) { box.textContent = 'There is no recording of a walk here to compare with.'; return; }
  const why = document.createElement('div'), list = document.createElement('ol'), pick = document.createElement('input');
  why.textContent = r.error ? `Can't read ${r.file}: ${r.error}` : "This recording isn't in the repository, because its licence doesn't allow that. To compare with it:";
  const link = document.createElement('a');
  Object.assign(link, { href: r.page, textContent: 'its page', target: '_blank', rel: 'noopener noreferrer' });
  const first = document.createElement('li'), second = document.createElement('li');
  first.append('Download the dataset from ', link, ' and unpack it.');
  second.append(`Choose ${r.file} here. It is copied to ${r.folder}/, which git ignores.`);
  list.append(first, second);
  Object.assign(pick, { type: 'file', accept: '.bvh' });
  pick.setAttribute('aria-label', `Choose ${r.file}`);
  pick.onchange = async () => {
    const name = gait;
    try {
      gaits[name].recording = await call(`/api/recording?gait=${name}`, await pick.files[0].text());
      notice('');
      refresh();
    } catch (e) { notice(`Can't use that file: ${e.message}`); }
  };
  box.replaceChildren(why, list, pick);
}

function showViews() {
  if (!motion.cycle) return showPlayViews();
  for (const b of $('views').children) b.setAttribute('aria-pressed', Math.abs(yaw - VIEWS[b.dataset.view]) < 0.01 && pitch === 0);
}

function select(name) { channel = name; hoverSlot = null; selectedPoint = null; }

function draw() {
  if (!setup || $('editor').hidden) return;
  if (!motion.cycle) {
    const t = Math.max(0, clock);
    $('scrub').value = t / lengthOf();
    $('moment').textContent = `${t.toFixed(2)} s of ${lengthOf().toFixed(1)} s`;
    drawStage();
    return drawPlot();
  }
  const g = gaits[gait], p = wrap(clock / g.result.cycle_time);
  $('scrub').value = p;
  $('moment').textContent = `${Math.round(p * 100)}% of the stride, ${(p * g.result.cycle_time).toFixed(2)} s`;
  drawStage();
  drawPlot();
}

function refresh() {
  const g = motion.cycle ? gaits[gait] : plays[motion.id], dirty = unsaved();
  showMotions();
  for (const b of $('speeds').children) b.setAttribute('aria-pressed', +b.dataset.speed === speed);
  $('save').disabled = !dirty;
  $('undo').disabled = !undo.length;
  $('redo').disabled = !redo.length;
  $('state').textContent = g && g.failed ? `The game can't run this: ${g.failed}` : dirty ? 'Unsaved edits' : 'Saved';
  $('spread-value').textContent = $('spread').value;
  $('alike-box').hidden = $('all-stats').hidden = motion.cycle;
  $('copy').hidden = true;
  $('about').textContent = motion.note;
  $('about').hidden = !motion.note;
  $('stats-title').textContent = motion.cycle ? 'Against the recording' : 'Without and with edits';
  $('credit').textContent = motion.cycle && g.recording.cycle ? `Recording: ${g.recording.credit}. Shown at our character's leg length.` : '';
  showViews();
  showNumbers();
  if (motion.cycle) {
    $('curves').hidden = false;
    $('key-rec').hidden = !g.recording.cycle;
    showMissing();
    showChannels();
    showStats();
    showEdits();
  } else showPlay();
  showCheckState();
  draw();
}

/** After an edit: draw it at once, then let the game run it. */
function changed(all) {
  if (all) refresh(); else { showNumbers(); draw(); $('state').textContent = 'Unsaved edits'; showCheckState(); }
  preview();
}

function setPlaying(on) {
  if (on === playing) return;
  // Continue from the moment on screen.
  playing = on;
  if (motion.cycle) clock = wrap(clock / gaits[gait].result.cycle_time) * gaits[gait].result.cycle_time;
  $('play').textContent = on ? 'Pause' : 'Play';
}

function setMotion(id) {
  const next = setup.list.find((m) => m.id === id) || setup.list.find((m) => m.cycle);
  const p = motion && motion.cycle ? wrap(clock / gaits[gait].result.cycle_time) : 0;
  motion = next;
  [hovered, grabbed, bending, hoverSlot, selectedPoint] = [null, null, null, null, null];
  history.replaceState(null, '', `#${motion.id}`);
  $('hint').textContent = defaultHint();
  if (motion.cycle) {
    gait = motion.gait;
    if (!setup.channels.some((c) => c.name === channel)) channel = 'foot_height';
    clock = p * gaits[gait].result.cycle_time;
    refresh();
  } else openPlay();
  preview();
}

/** Every motion of the game, in the order and the groups of the motion guard's list. */
function showMotions() {
  const used = (name) => {
    const e = sets[name].edits;
    return Object.values(e.curves).some(isCurveEdited) || Object.values(e.numbers).some(Boolean);
  };
  const turned = (g) => TURNING.some((n) => gaits[g].edits.numbers[n]);
  const items = [];
  let group = '';
  for (const m of setup.list) {
    if (m.group !== group) items.push(Object.assign(document.createElement('h3'), { textContent: group = m.group }));
    const b = document.createElement('button'), name = document.createElement('span');
    name.className = 'name';
    name.textContent = m.title;
    b.append(name);
    if (!m.gait && !m.moves.length) b.append(Object.assign(document.createElement('small'), { textContent: 'watch' }));
    b.className = (m.cycle ? used(m.gait) : (m.gait && turned(m.gait)) || m.moves.some(used)) ? 'edited' : '';
    b.setAttribute('aria-current', m === motion);
    b.onclick = () => setMotion(m.id);
    items.push(b);
  }
  const at = $('motions').scrollTop;
  $('motions').replaceChildren(...items);
  $('motions').scrollTop = at;
  $('motion-title').textContent = motion.title;
}

let last = 0;
function tick(now) {
  const dt = Math.min(0.1, (now - last) / 1000);
  last = now;
  if (playing && motion && (motion.cycle || playNow())) { clock += dt * speed; draw(); }
  requestAnimationFrame(tick);
}

function wire() {
  $('play').onclick = () => { setPlaying(!playing); draw(); };
  for (const b of $('speeds').children) b.onclick = () => { speed = +b.dataset.speed; refresh(); };
  for (const b of $('views').children) b.onclick = () => { if (motion.cycle) { yaw = VIEWS[b.dataset.view]; pitch = 0; } else lookFrom(b.dataset.view); refresh(); };
  $('scrub').oninput = () => { const p = +$('scrub').value; setPlaying(false); if (!motion.cycle) { clock = p * lengthOf(); return draw(); } clock = Math.min(p, 0.9999) * gaits[gait].result.cycle_time; draw(); };
  $('spread').oninput = () => { $('spread-value').textContent = $('spread').value; };
  $('formula').onchange = () => setFormula($('formula').value);
  $('add-point').onclick = () => {
    setPlaying(false);
    if (!motion.cycle) return addPlayPointAt(clock, null);
    addGaitPointAt(wrap(clock / gaits[gait].result.cycle_time), null);
  };
  $('remove-point').onclick = () => {
    if (!motion.cycle) return removeSelectedPlayPoint();
    if (selectedPoint && selectedPoint.kind === 'gait') removeGaitPoint(selectedPoint.index);
  };
  $('zero-point').onclick = () => {
    $('pt-y').value = '0';
    applyPointInput('y');
  };
  $('pt-x').onchange = () => applyPointInput('x');
  $('pt-y').onchange = () => applyPointInput('y');
  $('save').onclick = save;
  $('undo').onclick = () => restore(undo, redo);
  $('redo').onclick = () => restore(redo, undo);
  $('copy').onclick = copyRecording;
  $('clear-channel').onclick = () => {
    if (!motion.cycle) return clearPlayChannel();
    const before = snapshot();
    gaits[gait].edits.curves[channel] = emptyGaitCurve(channelOf(channel));
    selectedPoint = null;
    remember(before);
    changed(true);
  };
  const stage = $('stage'), plot = $('plot');
  stage.onpointerdown = startStage; stage.onpointermove = moveStage; stage.onpointerup = stage.onpointercancel = endStage;
  stage.onpointerleave = () => { if (hovered && !grabbed) { hovered = null; draw(); } };
  plot.onpointerdown = startPlot; plot.onpointermove = movePlot; plot.onpointerup = plot.onpointercancel = endPlot;
  plot.ondblclick = dblClickPlot;
  plot.oncontextmenu = contextPlot;
  plot.onpointerleave = () => { if (!bending && hoverSlot !== null) { hoverSlot = null; draw(); } };
  window.onresize = draw;
  window.onfocus = () => load(false).catch(() => notice("The editor's program has stopped. Start it again with: cargo motion-editor"));
  window.onbeforeunload = (e) => { if (unsaved()) e.preventDefault(); };
  window.onkeydown = (e) => {
    const cmd = e.ctrlKey || e.metaKey, key = e.key.toLowerCase();
    // Typing in a field, or looking at the results of a check.
    if (e.target.matches('#approve input') || (!cmd && $('editor').hidden)) return;
    const typing = /INPUT|SELECT|TEXTAREA/.test(e.target.tagName);
    if (cmd && key === 's') { e.preventDefault(); if (unsaved()) save(); }
    else if (cmd && key === 'z') { e.preventDefault(); if (e.shiftKey) restore(redo, undo); else restore(undo, redo); }
    else if (key === ' ' && !/BUTTON|INPUT|SELECT|SUMMARY/.test(e.target.tagName)) { e.preventDefault(); $('play').click(); }
    else if ((key === 'delete' || key === 'backspace') && !typing && selectedPoint) {
      e.preventDefault();
      if (!motion.cycle) removeSelectedPlayPoint();
      else if (selectedPoint.kind === 'gait') removeGaitPoint(selectedPoint.index);
    }
    else if ((key === 'arrowleft' || key === 'arrowright') && !typing) {
      e.preventDefault();
      setPlaying(false);
      if (!motion.cycle) return stepPlay(key === 'arrowright' ? 1 : -1);
      const T = gaits[gait].result.cycle_time, s = Math.round(wrap(clock / T) * SLOTS) + (key === 'arrowright' ? 1 : -1);
      clock = wrap(s / SLOTS) * T;
      draw();
    }
  };
}

(async () => {
  try {
    const s = await call('/api/setup');
    setup = s;
    SLOTS = s.slots;
    J = Object.fromEntries(s.joints.map((n, i) => [n, i]));
    $('formula').replaceChildren(...(s.curve_modes || []).map((m) => Object.assign(document.createElement('option'), { value: m.name, textContent: m.label })));
    const all = readEdits(s.saved.text);
    for (const g of s.gaits) {
      gaits[g.name] = sets[g.name] = { base: g.base, recording: g.recording, edits: all[g.name], result: g.base, resultEdits: emptyEdits(), tried: JSON.stringify(emptyEdits()), failed: '' };
    }
    for (const m of s.moves) sets[m.name] = { edits: all[m.name] };
    adopt(s.saved);
    wire();
    if ($('studio').hidden && $('check').hidden) $('editor').hidden = false;
    wireCheck();
    setMotion(location.hash.slice(1) || 'sprint');
    requestAnimationFrame(tick);
  } catch (e) {
    $('state').textContent = '';
    notice(`The editor can't start: ${e.message}`);
    throw e;
  }
})();
