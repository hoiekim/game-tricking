'use strict';
// Motions that happen once: setting off, turns, jumps, vaults, tricks, and falls to watch. The
// program plays a scene of the motion guard with the edits on screen; here it is drawn without and
// with them, and a drag or a curve point shifts what a joint aims for at that moment.

const plays = {};               // per scene: base, result, resultEdits, tried, failed
let playYaw = 0, playDown = 0;  // from where the scene is watched (deg)
const BEFORE = { near: '#5f5a4f', far: '#b3ada0', mid: '#837d70' };

// Bones by their place in the program's list.
const BONE = { hips: 0, chest: 2, neck: 3, head: 4 };
const LIMB = {
  l: { shoulder: 6, elbow: 7, wrist: 8, hip: 13, knee: 14, ankle: 15, toe: 16 },
  r: { shoulder: 10, elbow: 11, wrist: 12, hip: 17, knee: 18, ankle: 19, toe: 20 },
};
// Bones whose axes come with every frame.
const TURNED = { hips: 0, chest: 1, head: 2, l_arm: 3, r_arm: 4, l_thigh: 5, r_thigh: 6 };

// What a drag of a joint changes, and how: the point it turns about, the axis (bone, x or z, sign).
const TURNS = {
  bend: ['hips', 'hips', 0, -1], side_lean: ['hips', 'hips', 1, -1], nod: ['neck', 'chest', 0, -1],
  l_arm: ['l_shoulder', 'chest', 0, 1], r_arm: ['r_shoulder', 'chest', 0, 1],
  // (These swing towards the side the bone's x axis points to, -1 for the left.)
  l_arm_out: ['l_shoulder', 'chest', null, -1], r_arm_out: ['r_shoulder', 'chest', null, 1],
  l_elbow: ['l_elbow', 'l_arm', 0, 1], r_elbow: ['r_elbow', 'r_arm', 0, 1],
  l_thigh: ['l_hip', 'hips', 0, 1], r_thigh: ['r_hip', 'hips', 0, 1],
  l_thigh_out: ['l_hip', 'hips', null, -1], r_thigh_out: ['r_hip', 'hips', null, 1],
  l_knee: ['l_knee', 'l_thigh', 0, -1], r_knee: ['r_knee', 'r_thigh', 0, -1],
};
const PLAY_GRIPS = {
  head: ['nod'], neck: ['bend', 'side_lean'], hips: ['hips_height'],
  l_elbow: ['l_arm', 'l_arm_out'], r_elbow: ['r_arm', 'r_arm_out'], l_wrist: ['l_elbow'], r_wrist: ['r_elbow'],
  l_knee: ['l_thigh', 'l_thigh_out'], r_knee: ['r_thigh', 'r_thigh_out'], l_ankle: ['l_knee'], r_ankle: ['r_knee'],
};
// Moves in which both sides usually do the same.
const EVEN = ['drop', 'land', 'jump-standing', 'front-flip', 'back-flip', 'push-midair', 'wall-kick-flip'];

const moveOf = (name) => setup.moves.find((m) => m.name === name);
const partOf = (name) => setup.channels.find((c) => c.name === name) || setup.move_joints.find((j) => j.name === name);
const gripChannels = (q) => (motion.cycle ? GRIPS[q.name.replace(/^[lr]_/, '')] : PLAY_GRIPS[q.name].filter((c) => hasNow(c)));
// The joints of all moves on screen, in the program's order, and whether the move under way has one.
const editable = () => setup.move_joints.map((j) => j.name).filter((c) => motion.moves.some((m) => moveOf(m).joints.includes(c)));
const hasNow = (name, at = slotNear(clock)) => !!at && moveOf(at.move).joints.includes(name);
const playNow = () => plays[motion.id];
const lengthOf = () => (playNow() ? playNow().result.frames.length / 60 : 1);
const playHint = () => (motion.moves.length ? 'Drag a joint of the orange figure to change where it aims at this moment. Drag beside it to turn the view.' : 'Drag to turn the view.');

const boneOf = (name) => (name in BONE ? BONE[name] : LIMB[name[0]][name.slice(2)]);
const point = (f, bone) => [f.j[3 * bone] / 1000, f.j[3 * bone + 1] / 1000, f.j[3 * bone + 2] / 1000];
const axis = (f, bone, z) => { const i = 6 * TURNED[bone] + 3 * z; return [f.a[i], f.a[i + 1], f.a[i + 2]]; };
const dot3 = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const less = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];

// ---------------------------------------------------------------- the game

let playRunning = false;
async function previewPlay() {
  if (playRunning) return;
  playRunning = true;
  try {
    while (!motion.cycle) {
      const id = motion.id, text = writeEdits(), all = clone(currentEdits());
      if (plays[id] && plays[id].tried === text) break;
      try {
        const base = plays[id] ? plays[id].base : await call(`/api/play?scene=${id}`, '');
        const result = await call(`/api/play?scene=${id}`, text);
        plays[id] = { base, result, resultEdits: all, tried: text, failed: '' };
        // Edits to the fall can make the body lie differently, and then another recording plays.
        const up = result.frames.find((f) => f.move && f.move[0].startsWith('getup-'));
        if (up && motion.id === id && motion.moves[0].startsWith('getup-')) motion.moves = [up.move[0]];
      } catch (e) {
        if (!plays[id]) { notice(`Can't play this: ${e.message}`); return; }
        Object.assign(plays[id], { tried: text, failed: e.message });
      }
      if (motion.id === id) refresh();
    }
  } finally {
    playRunning = false;
  }
}

function openPlay() {
  const at = { side: 90 };
  [playYaw, playDown] = [plays[motion.id] ? plays[motion.id].result.view[0] : at.side, 0];
  $('alike').checked = motion.moves.some((m) => EVEN.includes(m));
  if (motion.moves.length && !editable().includes(channel)) channel = 'bend';
  clock = -1;
  refresh();
}

// ---------------------------------------------------------------- moments

/**
 * When each of this scene's moves runs: its name and from when to when it shows (s), with the time
 * in the move at the first and every later frame. A get up's time is that of its recording, which
 * the game plays slower at first.
 */
function windows(result) {
  const out = [];
  result.frames.forEach((f, i) => {
    const [name, time, weight, mirrored] = f.move || [];
    if (!motion.moves.includes(name) || weight <= 0) return;
    const last = out[out.length - 1];
    if (last && last.name === name && i / 60 - last.to < 0.03) { last.to = i / 60; last.times.push(time); }
    else if (!out.some((w) => w.name === name)) out.push({ name, mirrored, from: i / 60, to: i / 60, times: [time] });
  });
  return out;
}

/** Which point of a move's curves, as a fraction, belongs to scene time `t`. */
function pointAt(w, t) {
  const m = moveOf(w.name), v = w.times, x = Math.max(0, Math.min(v.length - 1, (t - w.from) * 60)), i = Math.min(Math.floor(x), v.length - 2);
  return m.slots === 1 ? 0 : (v.length < 2 ? v[0] : v[i] + (v[i + 1] - v[i]) * (x - i)) / m.step;
}

/** Scene time of point `i` of a move's curves, or null when the move doesn't get there. */
function timeOf(w, i) {
  const m = moveOf(w.name), v = w.times, at = i * m.step;
  if (m.slots === 1) return (w.from + w.to) / 2;
  if (at < v[0] - 0.02 || at > v[v.length - 1]) return null;
  const k = v.findIndex((x) => x >= at);
  return w.from + (k < 1 ? 0 : k - (v[k] - at) / (v[k] - v[k - 1] || 1)) / 60;
}

/** A recording may play mirrored: then what is left here is right in the file, and turns count the other way. */
function kept(move, name) {
  const p = playNow(), w = p && windows(p.result).find((x) => x.name === move);
  if (!w || !w.mirrored) return [name, 1];
  if (/^[lr]_/.test(name)) return [(name[0] === 'l' ? 'r' : 'l') + name.slice(1), 1];
  return [name, /^(side_lean|twist|look)$/.test(name) ? -1 : 1];
}

/** The curve point at or next to time `t`: its move, its slot and its time. */
function slotNear(t) {
  const w = windows(playNow().result).find((x) => t >= x.from - 0.03 && t <= x.to + 0.03);
  if (!w) return null;
  const near = Math.round(pointAt(w, t)), last = moveOf(w.name).slots - 1;
  const slot = [near, near + 1, near - 1].find((i) => i >= 0 && i <= last && timeOf(w, i) !== null);
  return slot === undefined ? null : { move: w.name, slot, t: timeOf(w, slot) };
}

/** Whether an edit does anything there: in the air nothing holds the hips at a height. */
const works = (name, t) => name !== 'hips_height' || !frameAt(playNow().result, t).air;

const frameAt = (r, t) => r.frames[Math.max(0, Math.min(r.frames.length - 1, Math.round(t * 60)))];

/** Adds `delta` to a joint's curve as it was in `start`, taking neighbours, and the other side, along. */
function playBend(start, at, name, delta) {
  const reach = +$('spread').value, set = sets[at.move].edits;
  const both = $('alike').checked && /^[lr]_/.test(name) ? [name, (name[0] === 'l' ? 'r' : 'l') + name.slice(1)] : [name];
  for (const c of both) {
    const [name, sign] = kept(at.move, c), out = start[at.move].curves[name].slice();
    for (let k = -reach; k <= reach; k++) {
      const i = at.slot + k;
      if (i < 0 || i >= out.length) continue;
      const v = out[i] + sign * delta * 0.5 * (1 + Math.cos((Math.PI * k) / (reach + 1)));
      out[i] = +Math.max(-setup.limit, Math.min(setup.limit, v)).toFixed(1) || 0;
    }
    set.curves[name] = out;
  }
}

/** What the joints of a drag showed when it began, to tell where they are wanted. */
const valuesAt = (names, t) => names.map((c) => jointValue(frameAt(playNow().result, t), c));

/**
 * Muscles need time, so a joint often stops short of a new aim. Once a drag ends, this moves the
 * aim on until the joint shows about what was dragged, or gets no nearer.
 */
let reaching = 0;
async function reach({ start, at, names, by, was }) {
  const mine = ++reaching, id = motion.id;
  let best = null;
  for (let k = 0; k < 6; k++) {
    while (plays[id].tried !== writeEdits() || playRunning) await new Promise((done) => setTimeout(done, 20));
    // Somebody went on editing, or elsewhere.
    if (mine !== reaching || motion.id !== id || grabbed || bending) return;
    const now = valuesAt(names, at.t), miss = names.map((c, i) => ((was[i] + by[i] - now[i] + 540) % 360) - 180);
    // Which way forward an arm points means less the farther it points to the side.
    names.forEach((c, i) => { const o = names.indexOf(`${c}_out`); if (o >= 0) miss[i] *= Math.cos((now[o] * Math.PI) / 180); });
    const off = Math.max(...miss.map(Math.abs));
    if (best && off > 0.85 * best.off) {
      names.forEach((c, i) => playBend(start, at, c, best.aim[i]));
      changed(true);
      if (best.off > 8) {
        $('hint').textContent = 'It gets no nearer here: the joint is at its limit, or has no time to get there. Try an earlier moment or more points beside it.';
        hintUntil = performance.now() + 6000;
      }
      return;
    }
    const aim = best ? best.next : by;
    best = { off, aim, next: aim.map((v, i) => Math.max(-setup.limit, Math.min(setup.limit, v + 1.2 * miss[i]))) };
    if (off < 2) return;
    names.forEach((c, i) => playBend(start, at, c, best.next[i]));
    changed();
  }
}

function stepPlay(by) {
  if (!playNow()) return;
  const at = slotNear(clock), w = at && windows(playNow().result).find((x) => x.name === at.move);
  const next = w && timeOf(w, at.slot + by);
  clock = Math.max(0, Math.min(lengthOf() - 1 / 60, next ?? clock + by * 0.05));
  draw();
}

// ---------------------------------------------------------------- the figures

/** World to screen for a figure whose hips are over `c`, in a pane centred on `cx`. */
function look(c, cx, t) {
  const v = playNow().result.view, a = (playYaw + v[3] * t) * Math.PI / 180, d = playDown * Math.PI / 180;
  const right = [Math.cos(a), 0, -Math.sin(a)], toward = [Math.sin(a), 0, Math.cos(a)];
  const flat = (p) => {
    const q = [p[0] - c[0], p[1], p[2] - c[2]], near = dot3(q, toward);
    return [cx + dot3(q, right) * layout.ppm, layout.floor - (q[1] * Math.cos(d) - near * Math.sin(d)) * layout.ppm, near * Math.cos(d) + q[1] * Math.sin(d)];
  };
  // How a small move in the world shows on the screen (px).
  flat.move = (m) => [dot3(m, right) * layout.ppm, -(m[1] * Math.cos(d) - dot3(m, toward) * Math.sin(d)) * layout.ppm];
  return flat;
}

function drawBody(ctx, f, at, col, width) {
  const p = (bone) => at(point(f, bone));
  const line = (bones, color) => {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = ctx.lineCap = 'round';
    ctx.beginPath();
    bones.forEach((b, i) => { const q = p(b); ctx[i ? 'lineTo' : 'moveTo'](q[0], q[1]); });
    ctx.stroke();
  };
  const side = (s, color) => {
    const b = LIMB[s];
    line([2, b.shoulder, b.elbow, b.wrist], color);
    line([b.hip, b.knee, b.ankle, b.toe], color);
    if (f.down[s === 'l' ? 0 : 1]) {
      const q = p(b.toe);
      ctx.fillStyle = color; ctx.beginPath(); ctx.arc(q[0], q[1], width * 0.95, 0, 7); ctx.fill();
    }
  };
  const nearer = p(17)[2] >= p(13)[2];
  if (nearer) side('l', col.far); else side('r', col.near);
  line([13, 0, 17], col.mid);
  line([0, 1, 2, 3, 4], col.mid);
  const [n, h] = [point(f, 3), point(f, 4)], l = Math.hypot(...less(h, n)) || 1;
  const top = at(h.map((v, i) => v + ((v - n[i]) / l) * 0.1));
  ctx.beginPath(); ctx.arc(top[0], top[1], 0.11 * layout.ppm, 0, 7); ctx.stroke();
  if (nearer) side('r', col.near); else side('l', col.far);
}

function drawGround(ctx, at, c, blocks) {
  const line = (a, b) => { const [p, q] = [at(a), at(b)]; ctx.beginPath(); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); ctx.stroke(); };
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#c4beb1';
  const [x, z] = [Math.round(c[0]), Math.round(c[2])];
  for (let k = -4; k <= 4; k++) { line([x + k, 0, z - 4], [x + k, 0, z + 4]); line([x - 4, 0, z + k], [x + 4, 0, z + k]); }
  if (playDown < 3) {
    // Seen from the floor's height, its lines fall into one: short marks show the way instead.
    ctx.strokeStyle = '#77736a';
    for (let k = -8; k <= 8; k++) { const q = at(Math.abs(at([c[0] + 1, 0, c[2]])[0] - at(c)[0]) > 0.7 * layout.ppm ? [x + k / 2, 0, c[2]] : [c[0], 0, z + k / 2]); ctx.beginPath(); ctx.moveTo(q[0], q[1] + 2); ctx.lineTo(q[0] - 7, q[1] + 12); ctx.stroke(); }
  }
  ctx.strokeStyle = '#77736a';
  for (const b of blocks) {
    const corner = (i) => [b[3 * i] / 1000, b[3 * i + 1] / 1000, b[3 * i + 2] / 1000];
    for (let i = 0; i < 8; i++) for (const bit of [1, 2, 4]) if (!(i & bit)) line(corner(i), corner(i | bit));
  }
}

function drawPlay() {
  const [ctx, w, h] = fit($('stage')), p = playNow();
  gripsAt = [];
  ctx.font = '600 15px system-ui, sans-serif';
  if (!p) { ctx.fillStyle = '#6a655a'; ctx.fillText('Playing it ...', 4, 18); return; }
  if (clock < 0) { clock = p.result.focus[0]; [playYaw, playDown] = p.result.view; showPlayViews(); }
  if (clock >= lengthOf()) clock = 0;
  const { base, result } = p, [b, f] = [frameAt(base, clock), frameAt(result, clock)];
  layout.pane = w / 3;
  layout.ppm = Math.min((h - 80) / result.view[2], layout.pane / Math.min(2.3, result.view[2]));
  layout.floor = h - 34 - 0.5 * layout.ppm * Math.sin(playDown * Math.PI / 180);
  const hips = (x) => point(x, 0);
  const pane = (i, text, color, bodies) => {
    ctx.save();
    ctx.beginPath(); ctx.rect(i * layout.pane, 26, layout.pane - 14, h - 26); ctx.clip();
    const at = look(hips(bodies[0][0]), (i + 0.48) * layout.pane, clock);
    drawGround(ctx, at, hips(bodies[0][0]), result.blocks);
    for (const [frame, col, width] of bodies) drawBody(ctx, frame, look(hips(frame), (i + 0.48) * layout.pane, clock), col, width);
    ctx.restore();
    ctx.fillStyle = color; ctx.fillText(text, i * layout.pane + 4, 18);
    if (i) { ctx.fillStyle = '#d3cec2'; ctx.fillRect(i * layout.pane - 12, 4, 1, h - 10); }
    return at;
  };
  pane(0, 'Without edits', BEFORE.near, [[b, BEFORE, 5]]);
  const at = pane(1, 'With your edits', COLORS.now.near, [[f, COLORS.now, 5]]);
  pane(2, 'Both, hips over the same spot', '#3a362d', [[b, BEFORE, 4], [f, COLORS.now, 3]]);

  if (!slotNear(clock)) return;
  gripsAt = Object.keys(PLAY_GRIPS).filter((n) => PLAY_GRIPS[n].some((c) => hasNow(c)))
    .map((name) => { const q = at(point(f, boneOf(name))); return { name, x: q[0], y: q[1] }; });
  const active = grabbed || hovered;
  for (const q of gripsAt) {
    const hot = active && active.name === q.name;
    if (!hot && playing) continue;
    ctx.beginPath(); ctx.arc(q.x, q.y, hot ? 8 : 5, 0, 7);
    ctx.fillStyle = hot ? '#fff' : '#eeebe4'; ctx.fill();
    ctx.lineWidth = 2; ctx.strokeStyle = COLORS.now.near; ctx.stroke();
  }
}

function startPlayStage(e) {
  if (!playNow()) return;
  $('stage').setPointerCapture(e.pointerId);
  const q = gripUnder(e);
  if (!q) { grabbed = { turn: true, x: e.clientX, y: e.clientY, yaw: playYaw, down: playDown }; return; }
  setPlaying(false);
  const at = slotNear(clock);
  const multi = moveOf(at.move).slots > 1;
  if (multi) clock = at.t;
  const targetAt = multi ? at : { ...at, t: clock };
  let names = gripChannels(q);
  if (!works(names[0], clock)) {
    $('hint').textContent = 'In the air nothing holds the hips at a height. Change how hard the legs push, or the hips before the jump.';
    hintUntil = performance.now() + 4000;
    return draw();
  }
  // Where one degree of each turn takes this joint on the screen.
  const f = frameAt(playNow().result, clock), flat = look(point(f, 0), 0, clock), here = point(f, boneOf(q.name));
  let ways = names.map((c) => {
    if (c === 'hips_height') return flat.move([0, 0.01, 0]);
    const [about, bone, z, sign] = TURNS[c], arm = less(here, point(f, boneOf(about)));
    const turning = z === null ? cross3(arm, axis(f, bone, 0)) : axis(f, bone, z), size = Math.hypot(...turning) || 1;
    return flat.move(cross3(turning, arm).map((v) => (v * sign * Math.PI) / 180 / size));
  });
  // A turn that hardly shows from here would have to be huge to follow the pointer: leave it out.
  const seen = ways.map((v) => Math.hypot(...v)), show = (_, i) => seen[i] > 0.4 * Math.max(...seen);
  ways = ways.filter(show);
  names = names.filter(show);
  select(names[0]);
  reaching++;
  grabbed = { name: q.name, names, ways, at: targetAt, by: [0, 0], was: valuesAt(names, targetAt.t), x: e.clientX, y: e.clientY, before: snapshot(), start: clone(currentEdits()) };
  refresh();
}

function movePlayStage(e) {
  const dx = e.clientX - grabbed.x, dy = e.clientY - grabbed.y;
  if (grabbed.turn) {
    playYaw = grabbed.yaw - dx * 0.5;
    playDown = Math.max(0, Math.min(80, grabbed.down + dy * 0.3));
    showPlayViews();
    return draw();
  }
  // The turns that bring the joint nearest to the pointer, none of them larger than it needs.
  const [a, b] = [grabbed.ways[0], grabbed.ways[1] || [0, 0]], ease = 0.02;
  const aa = a[0] * a[0] + a[1] * a[1], bb = b[0] * b[0] + b[1] * b[1], ab = a[0] * b[0] + a[1] * b[1], soft = ease * (aa + bb) + 1e-6;
  const [u, v] = [a[0] * dx + a[1] * dy, b[0] * dx + b[1] * dy], det = (aa + soft) * (bb + soft) - ab * ab;
  // (An arm or leg goes no farther away from the body than straight out.)
  const by = grabbed.by = [(u * (bb + soft) - v * ab) / det, (v * (aa + soft) - u * ab) / det].map((x, i) => (/_out$/.test(grabbed.names[i]) ? Math.max(-80 - grabbed.was[i], Math.min(80 - grabbed.was[i], x)) : x));
  grabbed.names.forEach((name, i) => playBend(grabbed.start, grabbed.at, name, by[i]));
  changed();
}

// ---------------------------------------------------------------- the curves

/** Angle (deg) or height (cm) of a joint in a frame, + the way its edit counts. */
function jointValue(f, name) {
  const up = (b) => cross3(axis(f, b, 1), axis(f, b, 0));
  const minus = (v) => v.map((x) => -x);
  if (name === 'hips_height') return 100 * point(f, 0)[1];
  if (/^(bend|side_lean|twist)$/.test(name)) {
    const u = up('chest'), side = axis(f, 'chest', 0);
    if (name === 'bend') return Math.atan2(-dot3(u, axis(f, 'hips', 1)), dot3(u, up('hips'))) * DEG;
    if (name === 'side_lean') return Math.asin(Math.max(-1, Math.min(1, dot3(u, axis(f, 'hips', 0))))) * DEG;
    return Math.atan2(-dot3(side, axis(f, 'hips', 1)), dot3(side, axis(f, 'hips', 0))) * DEG;
  }
  if (name === 'nod') { const u = up('head'); return Math.atan2(-dot3(u, axis(f, 'chest', 1)), dot3(u, up('chest'))) * DEG; }
  if (name === 'look') { const x = axis(f, 'head', 0); return Math.atan2(-dot3(x, axis(f, 'chest', 1)), dot3(x, axis(f, 'chest', 0))) * DEG; }
  const s = name[0], b = LIMB[s], out = s === 'l' ? -1 : 1, part = name.slice(2);
  const bone = (from, to) => { const d = less(point(f, to), point(f, from)), l = Math.hypot(...d) || 1; return d.map((v) => v / l); };
  const from = (d, body) => (part.endsWith('_out')
    ? Math.asin(Math.max(-1, Math.min(1, out * dot3(d, axis(f, body, 0))))) * DEG
    : Math.atan2(-dot3(d, axis(f, body, 1)), dot3(d, minus(up(body)))) * DEG);
  if (part.startsWith('arm')) return from(bone(b.shoulder, b.elbow), 'chest');
  if (part.startsWith('thigh')) return from(bone(b.hip, b.knee), 'hips');
  const [p, q] = part === 'elbow' ? [bone(b.shoulder, b.elbow), bone(b.elbow, b.wrist)] : [bone(b.hip, b.knee), bone(b.knee, b.ankle)];
  return Math.acos(Math.max(-1, Math.min(1, dot3(p, q)))) * DEG;
}

/** A joint over the whole scene, without jumps from 180 to -180. */
function playCurve(r, name) {
  let last = null;
  return r.frames.map((f) => {
    let v = jointValue(f, name);
    if (last !== null && name !== 'hips_height') v += 360 * Math.round((last - v) / 360);
    return (last = v);
  });
}

function drawPlayPlot() {
  const p = playNow();
  if (!p || !motion.moves.length) return;
  const [ctx, w, h] = fit($('plot')), j = partOf(channel), n = p.result.frames.length, length = n / 60;
  const base = playCurve(p.base, channel), result = playCurve(p.result, channel), wins = windows(p.result);
  const editAtSlot = (all, move, i) => { const [name, sign] = kept(move, channel); return sign * (all[move].curves[name] || [])[i] || 0; };
  // Until the game has played the newest drag, show where the joint would aim.
  const now = result.map((v, i) => {
    const t = i / 60, win = wins.find((x) => t >= x.from && t <= x.to);
    if (!win) return v;
    const x = pointAt(win, t), lo = Math.floor(x), u = x - lo;
    const diff = (k) => editAtSlot(currentEdits(), win.name, k) - editAtSlot(p.resultEdits, win.name, k);
    return v + diff(lo) * (1 - u) + diff(lo + 1) * u;
  });
  if (!bending) {
    // (After an impact arms and legs can turn right round, which would flatten the part to edit.)
    const near = (_, i) => wins.some((x) => i / 60 > x.from - 0.1 && i / 60 < x.to + 0.2);
    const seen = [...base.filter(near), ...now.filter(near)], all = seen.length ? seen : [...base, ...now], lo = Math.min(...all), hi = Math.max(...all), pad = Math.max(0.12 * (hi - lo), 6);
    plotMap = { lo: lo - pad, hi: hi + pad };
  }
  const { lo, hi } = plotMap, L = 48, W = w - L - 8, H = h - 30;
  const X = (t) => L + (t / length) * W, Y = (v) => 6 + ((hi - v) / (hi - lo)) * H;
  Object.assign(plotMap, { L, W, H, length });

  ctx.font = '12px system-ui, sans-serif';
  ctx.textAlign = 'left';
  // Where the edits of this motion apply, and when nothing touches the ground.
  ctx.fillStyle = '#e2ddd1';
  for (const x of wins) ctx.fillRect(X(x.from), 6, X(x.to) - X(x.from), H);
  let from = null;
  p.result.frames.forEach((f, i) => {
    if (f.air && from === null) from = i;
    if (from !== null && (!f.air || i === n - 1)) {
      if (i - from > 6) {
        ctx.fillStyle = 'rgba(30, 70, 170, .09)'; ctx.fillRect(X(from / 60), 6, X(i / 60) - X(from / 60), H);
        ctx.fillStyle = '#6a655a'; ctx.fillText('in the air', X(from / 60) + 5, H);
      }
      from = null;
    }
  });
  ctx.fillStyle = '#6a655a';
  for (const x of wins) if (X(x.to) - X(x.from) > ctx.measureText(moveOf(x.name).label).width) ctx.fillText(moveOf(x.name).label, X(x.from) + 5, 20);

  const step = [5, 10, 20, 45, 90, 180].find((s) => (hi - lo) / s <= 7) || 360;
  ctx.textAlign = 'right';
  ctx.lineWidth = 1;
  for (let v = Math.ceil(lo / step) * step; v <= hi; v += step) {
    ctx.strokeStyle = v === 0 ? '#aaa496' : '#dcd7ca';
    ctx.beginPath(); ctx.moveTo(L, Y(v)); ctx.lineTo(L + W, Y(v)); ctx.stroke();
    ctx.fillText(`${v}${j.unit === 'deg' ? '°' : ' cm'}`, L - 6, Y(v) + 4);
  }
  ctx.textAlign = 'center';
  for (let t = 0; t <= length; t += 0.5) ctx.fillText(`${t} s`, Math.max(X(t), L + 8), h - 6);
  const line = (v, color, width, dash = []) => {
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
    ctx.save(); ctx.beginPath(); ctx.rect(L, 6, W, H); ctx.clip();
    ctx.beginPath(); v.forEach((y, i) => ctx[i ? 'lineTo' : 'moveTo'](X(i / 60), Y(y))); ctx.stroke(); ctx.restore(); ctx.setLineDash([]);
  };
  line(base, '#8a8478', 1.5, [5, 4]);
  line(now, COLORS.now.near, 2.5);
  ctx.strokeStyle = '#232019'; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(X(clock), 6); ctx.lineTo(X(clock), 6 + H); ctx.stroke();

  const hot = bending ? bending.at : hoverSlot;
  for (const x of wins) {
    for (let i = 0; i < (moveOf(x.name).joints.includes(channel) ? moveOf(x.name).slots : 0); i++) {
      const t = timeOf(x, i);
      if (t === null || t < x.from - 0.01 || t > x.to || !works(channel, t)) continue;
      const big = hot && hot.move === x.name && hot.slot === i;
      ctx.beginPath(); ctx.arc(X(t), Y(now[Math.min(n - 1, Math.round(t * 60))]), big ? 7 : 4, 0, 7);
      ctx.fillStyle = editAtSlot(currentEdits(), x.name, i) ? COLORS.now.near : '#f8f6f1';
      ctx.fill(); ctx.strokeStyle = COLORS.now.near; ctx.lineWidth = 2; ctx.stroke();
    }
  }
  if (!hot) { $('readout').textContent = 'Drag a point up or down.'; return; }
  const u = j.unit === 'deg' ? '°' : ' cm', v = editAtSlot(currentEdits(), hot.move, hot.slot), i = Math.min(n - 1, Math.round(hot.t * 60));
  $('readout').textContent = `At ${hot.t.toFixed(2)} s: without edits ${base[i].toFixed(0)}${u}, aim shifted by ${v > 0 ? '+' : ''}${v}${u}, now ${now[i].toFixed(0)}${u}`;
}

const plotTime = (e) => ((e.clientX - $('plot').getBoundingClientRect().left - plotMap.L) / plotMap.W) * plotMap.length;

function startPlayPlot(e) {
  const at = playNow() && plotMap && slotNear(plotTime(e));
  if (!at || !hasNow(channel, at) || !works(channel, at.t)) return;
  $('plot').setPointerCapture(e.pointerId);
  setPlaying(false);
  if (moveOf(at.move).slots > 1) clock = at.t;
  reaching++;
  bending = { at, names: [channel], by: [0], was: valuesAt([channel], at.t), y: e.clientY, before: snapshot(), start: clone(currentEdits()) };
  draw();
}

function movePlayPlot(e) {
  if (!bending) {
    const at = playNow() && plotMap && plotMap.length ? slotNear(plotTime(e)) : null;
    if (JSON.stringify(at) !== JSON.stringify(hoverSlot)) { hoverSlot = at; draw(); }
    return;
  }
  bending.by = [((bending.y - e.clientY) / plotMap.H) * (plotMap.hi - plotMap.lo)];
  playBend(bending.start, bending.at, channel, bending.by[0]);
  changed();
}

function clearPlayChannel() {
  const before = snapshot();
  for (const m of motion.moves) (sets[m].edits.curves[kept(m, channel)[0]] || []).fill(0);
  remember(before);
  changed(true);
}

// ---------------------------------------------------------------- the panels

const PLAY_VIEWS = { side: 90, front: 180, back: 0 };
function lookFrom(name) { [playYaw, playDown] = [PLAY_VIEWS[name], 0]; }
function showPlayViews() {
  for (const b of $('views').children) b.setAttribute('aria-pressed', Math.abs(playYaw - PLAY_VIEWS[b.dataset.view]) < 1 && playDown < 1);
}

function showPlay() {
  const p = playNow(), any = motion.moves.length > 0;
  $('missing').hidden = true;
  $('curves').hidden = !any;
  $('key-rec').hidden = true;
  if (any) {
    const list = editable().map(partOf), j = partOf(channel);
    $('channels').replaceChildren(...underHeadings(list, (c) => {
      const name = make('span', { textContent: c.label }), b = make('button', { onclick: () => { select(c.name); refresh(); } }, name);
      b.setAttribute('role', 'option');
      b.setAttribute('aria-selected', c.name === channel);
      if (motion.moves.some((m) => (sets[m].edits.curves[kept(m, c.name)[0]] || []).some(Boolean))) name.className = 'edited';
      return b;
    }));
    $('plot-title').textContent = `${j.label} (+ is ${j.plus})`;
  }
  if (p) {
    const show = ([key, , unit, decimals, v]) => (/^(fell|recognised)$/.test(key) ? (v > 0.5 ? 'yes' : 'no') : `${v.toFixed(decimals)}${unit && unit !== '°' ? ' ' : ''}${unit}`);
    const rows = p.result.numbers.map((n) => {
      const was = p.base.numbers.find((x) => x[0] === n[0]);
      return [n[1], was ? show(was) : '', show(n)];
    });
    const table = (list) => [make('thead', {}, row('th', '', 'Without', 'With')), make('tbody', {}, ...list.map((r) => row('td', ...r)))];
    const changed = rows.filter((r) => r[1] !== r[2]), all = $('all-stats').open;
    $('stats').replaceChildren(...(changed.length ? table(changed) : [make('caption', { textContent: 'No number differs.' })]));
    $('all-stats').replaceChildren(make('summary', { textContent: 'All numbers' }), make('table', {}, ...table(rows)));
    $('all-stats').open = all;
  }
  showPlayEdits();
}

function showPlayEdits() {
  const items = [];
  const clear = (act) => () => { const before = snapshot(); act(); remember(before); changed(true); };
  const item = (title, detail, ...buttons) => {
    const text = make('div', {}, title, make('small', { textContent: detail }));
    items.push(make('div', { className: 'edit' }, text, ...buttons.map(([textContent, onclick]) => make('button', { textContent, onclick }))));
  };
  for (const [set, n, words] of slidersHere()) {
    const v = sets[set].edits.numbers[n.name];
    if (v) item(words, `${v > 0 ? '+' : ''}${v} ${n.unit}`, ['Clear', clear(() => { sets[set].edits.numbers[n.name] = 0; })]);
  }
  for (const m of motion.moves) {
    for (const name of moveOf(m).joints) {
      const [stored, sign] = kept(m, name), curve = sets[m].edits.curves[stored], v = curve.filter(Boolean).map((x) => sign * x);
      if (!v.length) continue;
      const j = partOf(name), most = v.reduce((a, b) => (Math.abs(b) > Math.abs(a) ? b : a));
      const words = motion.moves.length > 1 ? `${moveOf(m).label}: ${j.label.toLowerCase()}` : j.label;
      item(words, `${many(v.length, 'point')}, up to ${most > 0 ? '+' : ''}${most}${j.unit === 'deg' ? '°' : ' cm'}`,
        ['Show', () => { select(name); refresh(); }], ['Clear', clear(() => { curve.fill(0); })]);
    }
  }
  if (items.length > 1) items.push(make('button', { textContent: 'Clear all of these', onclick: clear(() => {
    for (const m of motion.moves) sets[m].edits = emptyMove(moveOf(m));
    if (motion.gait) for (const n of TURNING) sets[motion.gait].edits.numbers[n] = 0;
  }) }));
  $('edits').replaceChildren(...(items.length ? items : ['None: the motion is what the code makes it.']));
}
