'use strict';
// Trick Studio: author, simulate, auto-tune, and save data-driven physics trick programs
// (`assets/tricks/*.trick`) inside the motion editor.

(() => {
  const PHASE_COLORS = ['#1e46aa', '#cc5512', '#2c6b3a', '#8c3b8e', '#9a6b00', '#1c7a7a'];
  const EXIT_KINDS = [
    { name: 'time', label: 'After time (s)', hasHeight: false },
    { name: 'airborne_or', label: 'When airborne (or max s)', hasHeight: false },
    { name: 'grounded_or', label: 'When feet land (or max s)', hasHeight: false },
    { name: 'hand_down_or', label: 'When hands touch (or max s)', hasHeight: false },
    { name: 'inverted_or', label: 'When inverted (or max s)', hasHeight: false },
    { name: 'upright_or', label: 'When upright & falling (or max s)', hasHeight: false },
    { name: 'apex_or', label: 'At jump apex (or max s)', hasHeight: false },
    { name: 'height_below', label: 'Descending below height (m)', hasHeight: true },
  ];
  const PUSH_FIELDS = [
    { key: 'up', label: 'Up velocity', unit: 'm/s', min: -2, max: 6.4, step: 0.05 },
    { key: 'fwd', label: 'Forward velocity', unit: 'm/s', min: -4, max: 6.2, step: 0.05 },
    { key: 'side', label: 'Sideways velocity', unit: 'm/s', min: -4.5, max: 4.5, step: 0.05 },
    { key: 'flip', label: 'Flip spin (+fwd / -back)', unit: 'rad/s', min: -10.5, max: 10.5, step: 0.05 },
    { key: 'twist', label: 'Twist spin (+left)', unit: 'rad/s', min: -9.5, max: 9.5, step: 0.05 },
    { key: 'roll', label: 'Roll / aerial spin', unit: 'rad/s', min: -10.5, max: 10.5, step: 0.05 },
    { key: 'duration', label: 'Contact drive window', unit: 's', min: 0.03, max: 0.14, step: 0.005 },
  ];

  const DEFAULT_CUSTOM_ARENA = { dist: 2.9, height: 0.85, depth: 0.75, width: 2.0 };

  let schema = null;
  let prog = null;
  let sim = null;
  let selectedPhase = 0;
  let selectedCurveJoint = 'r_thigh';
  let mirrorLR = true;
  let playing = true;
  let speed = 1;
  let clock = 0;
  let lastTs = 0;
  let camYaw = 52;
  let camDown = 14;
  let orbitDrag = null;
  let dirty = false;
  let simTimer = null;
  let simSeq = 0;

  const phaseColor = (i) => PHASE_COLORS[i % PHASE_COLORS.length];

  function parseArena(tok) {
    const s = (tok || 'flat').trim();
    if (s.startsWith('custom:')) {
      const p = s.split(':');
      return {
        kind: 'custom',
        dist: Math.max(0.5, Math.min(12, +(p[1] || DEFAULT_CUSTOM_ARENA.dist))),
        height: Math.max(0.15, Math.min(4.5, +(p[2] || DEFAULT_CUSTOM_ARENA.height))),
        depth: Math.max(0.06, Math.min(4.0, +(p[3] || DEFAULT_CUSTOM_ARENA.depth))),
        width: Math.max(0.2, Math.min(10.0, +(p[4] || DEFAULT_CUSTOM_ARENA.width))),
      };
    }
    return { kind: s || 'flat', ...DEFAULT_CUSTOM_ARENA };
  }

  function formatArena(ar) {
    if (!ar || ar.kind !== 'custom') return (ar && ar.kind) || 'flat';
    return `custom:${(+ar.dist).toFixed(2)}:${(+ar.height).toFixed(2)}:${(+ar.depth).toFixed(2)}:${(+ar.width).toFixed(2)}`;
  }

  function defaultPhase(name = 'phase_1') {
    return {
      name,
      exit: { kind: 'time', height: 0.6, max: 0.25 },
      contact: 'none',
      stiffness: 1.0,
      blend: 0.08,
      blend_mode: 'ease',
      yaw_turn: 0.0,
      pelvis_h: null,
      push: null,
      pose: {},
      curves: {},
    };
  }

  // ---------------------------------------------------------------- .trick parse / serialize

  function parseExit(token) {
    const p = token.split(':');
    if (p[0] === 'height_below') {
      return { kind: 'height_below', height: +(p[1] || 0.6), max: +(p[2] || 0.6) };
    }
    return { kind: p[0] || 'time', height: 0.6, max: +(p[1] || 0.25) };
  }

  function formatExit(ex) {
    if (ex.kind === 'height_below') return `height_below:${ex.height.toFixed(2)}:${ex.max.toFixed(2)}`;
    return `${ex.kind}:${ex.max.toFixed(2)}`;
  }

  function parseTrick(text) {
    const out = {
      id: 'custom_trick',
      title: 'Custom Trick',
      description: '',
      approach: { kind: 'jog', duration: 0.85, arena: parseArena('flat'), chain_from: 'none' },
      trigger: { key: 'none', from: 'run', min_speed: 1.0, combo_from: 'none' },
      phases: [],
    };
    for (const raw of text.split('\n')) {
      const line = raw.trim();
      if (!line || line.startsWith('#')) continue;
      const comma = line.indexOf(',');
      if (comma < 0) continue;
      const tag = line.slice(0, comma).trim();
      const rest = line.slice(comma + 1).trim();
      if (tag === 'id') out.id = rest;
      else if (tag === 'title') out.title = rest;
      else if (tag === 'description') out.description = rest;
      else if (tag === 'approach') {
        const parts = rest.split(',').map((s) => s.trim());
        out.approach = {
          kind: parts[0] || 'jog',
          duration: +(parts[1] || 0.85),
          arena: parseArena(parts[2] || 'flat'),
          chain_from: parts[3] && parts[3] !== 'none' ? parts[3] : 'none',
        };
      } else if (tag === 'chain') {
        out.approach.chain_from = rest && rest !== 'none' ? rest : 'none';
      } else if (tag === 'trigger') {
        for (const kv of rest.split(',').map((s) => s.trim())) {
          const eq = kv.indexOf('=');
          if (eq < 0) continue;
          const k = kv.slice(0, eq).trim(), v = kv.slice(eq + 1).trim();
          if (k === 'key') out.trigger.key = v || 'none';
          else if (k === 'from') out.trigger.from = v || 'run';
          else if (k === 'min_speed') out.trigger.min_speed = Math.max(0, Math.min(6.5, +v || 0));
          else if (k === 'combo_from') out.trigger.combo_from = v || 'none';
        }
      } else if (tag === 'phase') {
        const parts = rest.split(',').map((s) => s.trim());
        const ph = defaultPhase(parts[0] || 'phase');
        for (const kv of parts.slice(1)) {
          const eq = kv.indexOf('=');
          if (eq < 0) continue;
          const k = kv.slice(0, eq).trim(), v = kv.slice(eq + 1).trim();
          if (k === 'until') ph.exit = parseExit(v);
          else if (k === 'contact') ph.contact = v;
          else if (k === 'stiffness') ph.stiffness = +v;
          else if (k === 'blend') ph.blend = +v;
          else if (k === 'blend_mode') ph.blend_mode = v;
          else if (k === 'yaw_turn') ph.yaw_turn = Math.max(-180, Math.min(180, +v || 0));
          else if (k === 'pelvis_h') ph.pelvis_h = +v;
        }
        out.phases.push(ph);
      } else if (tag === 'push' && out.phases.length) {
        const p = { up: 4.8, fwd: 1.8, side: 0, flip: 0, twist: 0, roll: 0, duration: 0.08 };
        for (const kv of rest.split(',').map((s) => s.trim())) {
          const eq = kv.indexOf('=');
          if (eq < 0) continue;
          p[kv.slice(0, eq).trim()] = +kv.slice(eq + 1).trim();
        }
        out.phases[out.phases.length - 1].push = p;
      } else if (tag === 'pose' && out.phases.length) {
        const pose = out.phases[out.phases.length - 1].pose;
        for (const kv of rest.split(',').map((s) => s.trim())) {
          const eq = kv.indexOf('=');
          if (eq < 0) continue;
          pose[kv.slice(0, eq).trim()] = +kv.slice(eq + 1).trim();
        }
      } else if (tag === 'curve' && out.phases.length) {
        const parts = rest.split(',').map((s) => s.trim());
        const j = parts[0], mode = parts[1] || 'linear';
        if (j) {
          const curves = out.phases[out.phases.length - 1].curves;
          curves[j] = curves[j] || { mode, points: [] };
          curves[j].mode = mode;
        }
      } else if (tag === 'key' && out.phases.length) {
        const parts = rest.split(',').map((s) => s.trim());
        const j = parts[0], u = +parts[1], deg = +parts[2];
        if (j && !Number.isNaN(u) && !Number.isNaN(deg)) {
          const curves = out.phases[out.phases.length - 1].curves;
          curves[j] = curves[j] || { mode: 'linear', points: [] };
          curves[j].points.push([Math.max(0, Math.min(1, u)), deg]);
          curves[j].points.sort((a, b) => a[0] - b[0]);
        }
      }
    }
    if (!out.phases.length) out.phases.push(defaultPhase('phase_1'));
    return out;
  }

  function serializeTrick(p) {
    const lines = [
      '# Physics trick program',
      `id,${p.id.trim().toLowerCase().replace(/[^a-z0-9_-]/g, '_') || 'custom_trick'}`,
      `title,${(p.title || p.id).replace(/\n/g, ' ')}`,
    ];
    if (p.description && p.description.trim()) lines.push(`description,${p.description.trim().replace(/\n/g, ' ')}`);
    const arenaTok = formatArena(p.approach.arena);
    const chainSuffix = p.approach.chain_from && p.approach.chain_from !== 'none' ? `,${p.approach.chain_from}` : '';
    lines.push(`approach,${p.approach.kind},${(+p.approach.duration).toFixed(2)},${arenaTok}${chainSuffix}`);

    const tr = p.trigger || { key: 'none', from: 'run', min_speed: 1.0, combo_from: 'none' };
    if (tr.key !== 'none' || tr.combo_from !== 'none') {
      const tp = [];
      if (tr.key && tr.key !== 'none') tp.push(`key=${tr.key}`);
      tp.push(`from=${tr.from || 'run'}`);
      tp.push(`min_speed=${(+tr.min_speed || 0).toFixed(2)}`);
      if (tr.combo_from && tr.combo_from !== 'none') tp.push(`combo_from=${tr.combo_from}`);
      lines.push(`trigger,${tp.join(',')}`);
    }

    const joints = (schema ? schema.joints : []).map((j) => j.name);
    for (const ph of p.phases) {
      let head = `\nphase,${(ph.name || 'phase').replace(/[,\n]/g, ' ')},until=${formatExit(ph.exit)},contact=${ph.contact},stiffness=${(+ph.stiffness).toFixed(2)},blend=${(+ph.blend).toFixed(2)}`;
      if (ph.blend_mode && ph.blend_mode !== 'ease') head += `,blend_mode=${ph.blend_mode}`;
      if (Math.abs(+ph.yaw_turn || 0) > 0.1) head += `,yaw_turn=${(+ph.yaw_turn).toFixed(1)}`;
      if (ph.pelvis_h !== null && ph.pelvis_h !== undefined && !Number.isNaN(+ph.pelvis_h)) {
        head += `,pelvis_h=${(+ph.pelvis_h).toFixed(2)}`;
      }
      lines.push(head);
      if (ph.push) {
        const u = ph.push;
        lines.push(`  push,up=${(+u.up).toFixed(2)},fwd=${(+u.fwd).toFixed(2)},side=${(+u.side).toFixed(2)},flip=${(+u.flip).toFixed(2)},twist=${(+u.twist).toFixed(2)},roll=${(+u.roll).toFixed(2)},duration=${(+u.duration).toFixed(3)}`);
      }
      const entries = joints.filter((n) => Math.abs(+(ph.pose[n] || 0)) > 0.05).map((n) => `${n}=${(+(ph.pose[n] || 0)).toFixed(1)}`);
      if (entries.length) lines.push(`  pose,${entries.join(',')}`);
      const curves = ph.curves || {};
      const curveKeys = joints.length ? joints.filter((n) => curves[n] && curves[n].points && curves[n].points.length) : Object.keys(curves);
      for (const jn of curveKeys) {
        const c = curves[jn];
        if (!c || !c.points || !c.points.length) continue;
        lines.push(`  curve,${jn},${c.mode || 'linear'}`);
        const pts = [...c.points].sort((a, b) => a[0] - b[0]);
        for (const [u, deg] of pts) {
          lines.push(`  key,${jn},${(+u).toFixed(3)},${(+deg).toFixed(1)}`);
        }
      }
    }
    return lines.join('\n') + '\n';
  }

  // ---------------------------------------------------------------- API & simulation

  async function api(url, bodyText) {
    const r = await fetch(url, bodyText === undefined ? {} : {
      method: 'POST',
      headers: { 'Content-Type': 'text/plain; charset=utf-8', 'X-Motion-Editor': '1' },
      body: bodyText,
    });
    const data = await r.json();
    if (!r.ok) throw new Error(data.error || r.statusText);
    return data;
  }

  function scheduleSim(immediate = false) {
    dirty = true;
    updateSourceAndButtons();
    clearTimeout(simTimer);
    simTimer = setTimeout(runSim, immediate ? 0 : 90);
  }

  async function runSim() {
    if (!prog) return;
    const seq = ++simSeq;
    const text = serializeTrick(prog);
    $('studio-status').textContent = 'Simulating in Rapier...';
    try {
      const res = await api('/api/tricks/play', text);
      if (seq !== simSeq) return;
      sim = res;
      if (clock >= simLength()) clock = 0;
      $('studio-status').textContent = dirty ? 'Unsaved draft — simulated live' : 'Saved & verified';
      renderMetrics();
      renderTimeline();
      drawStudio();
    } catch (e) {
      if (seq !== simSeq) return;
      $('studio-status').textContent = `Error: ${e.message}`;
    }
  }

  async function runAutoTune() {
    if (!prog) return;
    const btn = $('studio-autotune');
    btn.disabled = true;
    $('studio-status').textContent = 'Running physics search (~1-2s)...';
    try {
      const beforeM = sim ? sim.metrics : null;
      const res = await api('/api/tricks/autotune', serializeTrick(prog));
      prog = parseTrick(res.text);
      sim = res;
      dirty = true;
      selectedPhase = Math.min(selectedPhase, prog.phases.length - 1);
      const afterM = res.metrics;
      const summary = afterM.landed_on_feet
        ? `Tuned! Landed cleanly (${Math.round(Math.abs(afterM.total_flip_deg))}° flip, ${Math.round(Math.abs(afterM.total_roll_deg))}° roll, apex ${afterM.apex_height.toFixed(2)} m)`
        : `Search finished (best torso_up=${afterM.final_torso_up.toFixed(2)}). Try adjusting poses or contact.`;
      $('studio-status').textContent = beforeM && !beforeM.landed_on_feet && afterM.landed_on_feet ? `Fixed landing! ${summary}` : summary;
      renderAll();
    } catch (e) {
      $('studio-status').textContent = `Auto-tune failed: ${e.message}`;
    } finally {
      btn.disabled = false;
    }
  }

  async function saveTrick() {
    if (!prog) return;
    $('studio-status').textContent = 'Saving .trick file...';
    try {
      const text = serializeTrick(prog);
      schema = await api('/api/tricks/save', text);
      dirty = false;
      renderList();
      updateSourceAndButtons();
      $('studio-status').textContent = `Saved assets/tricks/${prog.id}.trick`;
    } catch (e) {
      $('studio-status').textContent = `Save failed: ${e.message}`;
    }
  }

  async function deleteTrick() {
    if (!prog) return;
    if (!confirm(`Delete assets/tricks/${prog.id}.trick?`)) return;
    try {
      schema = await api('/api/tricks/delete', prog.id);
      dirty = false;
      if (schema.tricks.length) selectTrick(schema.tricks[0].id);
      else createNewTrick();
    } catch (e) {
      $('studio-status').textContent = `Delete failed: ${e.message}`;
    }
  }

  function selectTrick(id) {
    const found = schema.tricks.find((t) => t.id === id);
    if (!found) return;
    prog = parseTrick(found.text);
    selectedPhase = 0;
    clock = 0;
    dirty = false;
    renderAll();
    runSim();
  }

  function createNewTrick() {
    const used = new Set((schema ? schema.tricks : []).map((t) => t.id));
    let n = 1, id = 'custom_trick';
    while (used.has(id)) id = `custom_trick_${++n}`;
    prog = parseTrick(schema.template);
    prog.id = id;
    prog.title = `Custom Trick ${n > 1 ? n : ''}`.trim();
    selectedPhase = 1;
    clock = 0;
    dirty = true;
    renderAll();
    runSim();
  }

  function cloneCurrentTrick() {
    if (!prog) return;
    const used = new Set((schema ? schema.tricks : []).map((t) => t.id));
    let n = 2, id = `${prog.id}_copy`;
    while (used.has(id)) id = `${prog.id}_${n++}`;
    prog = parseTrick(serializeTrick(prog));
    prog.id = id;
    prog.title = `${prog.title} (Copy)`;
    dirty = true;
    renderAll();
    runSim();
  }

  // ---------------------------------------------------------------- UI rendering

  const simLength = () => (sim && sim.frames.length ? sim.frames.length / 60 : 1);

  function renderAll() {
    renderList();
    renderMeta();
    renderPhaseTabs();
    renderPhaseEditor();
    renderMetrics();
    renderTimeline();
    updateSourceAndButtons();
    drawStudio();
  }

  function renderList() {
    const list = $('studio-list');
    if (!schema) return;
    const btns = schema.tricks.map((t) => {
      const b = document.createElement('button');
      const cur = prog && prog.id === t.id;
      b.setAttribute('aria-current', cur);
      b.innerHTML = `<strong>${escapeHtml(t.title)}</strong><small>${escapeHtml(t.id)}.trick</small>`;
      b.onclick = () => selectTrick(t.id);
      return b;
    });
    if (prog && !schema.tricks.some((t) => t.id === prog.id)) {
      const b = document.createElement('button');
      b.setAttribute('aria-current', 'true');
      b.innerHTML = `<strong>● ${escapeHtml(prog.title || prog.id)}</strong><small>${escapeHtml(prog.id)}.trick (unsaved)</small>`;
      btns.unshift(b);
    }
    list.replaceChildren(...btns);
  }

  function populateComboSelects() {
    if (!schema) return;
    const trickOpts = schema.tricks.map((t) => [t.id, `${t.title} (${t.id})`]);
    const chainOpts = [['none', 'None (standard approach)'], ...trickOpts];
    $('studio-chain').replaceChildren(...chainOpts.map(([v, label]) => Object.assign(document.createElement('option'), { value: v, textContent: label })));

    const comboOpts = [
      ['none', 'No combo filter'],
      ['any', 'Any trick / cartwheel'],
      ['cartwheel', 'Cartwheel'],
      ...trickOpts,
    ];
    $('studio-trig-combo').replaceChildren(...comboOpts.map(([v, label]) => Object.assign(document.createElement('option'), { value: v, textContent: label })));
  }

  function renderMeta() {
    if (!prog) return;
    populateComboSelects();
    $('studio-id').value = prog.id;
    $('studio-title').value = prog.title;
    $('studio-desc').value = prog.description;
    $('studio-approach').value = prog.approach.kind;
    $('studio-approach-dur').value = prog.approach.duration;
    const ar = prog.approach.arena || parseArena('flat');
    $('studio-arena').value = ar.kind;
    const isCustom = ar.kind === 'custom';
    $('studio-arena-custom').hidden = !isCustom;
    $('studio-obs-dist').value = (+ar.dist).toFixed(2);
    $('studio-obs-height').value = (+ar.height).toFixed(2);
    $('studio-obs-depth').value = (+ar.depth).toFixed(2);
    $('studio-obs-width').value = (+ar.width).toFixed(2);
    $('studio-chain').value = prog.approach.chain_from || 'none';

    const tr = prog.trigger || { key: 'none', from: 'run', min_speed: 1.0, combo_from: 'none' };
    $('studio-trig-key').value = tr.key || 'none';
    $('studio-trig-from').value = tr.from || 'run';
    $('studio-trig-speed').value = (+tr.min_speed || 0).toFixed(1);
    $('studio-trig-combo').value = tr.combo_from || 'none';

    $('motion-title').textContent = `Trick Studio · ${prog.title}`;
  }

  function updateSourceAndButtons() {
    if (!prog) return;
    $('studio-source').value = serializeTrick(prog);
    $('studio-save').textContent = dirty ? 'Save .trick *' : 'Save .trick';
  }

  function renderPhaseTabs() {
    const box = $('studio-phase-tabs');
    if (!prog) return;
    selectedPhase = Math.max(0, Math.min(prog.phases.length - 1, selectedPhase));
    const tabs = prog.phases.map((ph, i) => {
      const b = document.createElement('button');
      b.setAttribute('role', 'tab');
      b.setAttribute('aria-selected', i === selectedPhase);
      const dot = document.createElement('span');
      dot.className = 'phase-dot';
      dot.style.background = phaseColor(i);
      b.append(dot, `${i + 1}. ${ph.name}`);
      b.onclick = () => { selectedPhase = i; renderPhaseTabs(); renderPhaseEditor(); };
      return b;
    });
    box.replaceChildren(...tabs);
    $('studio-del-phase').disabled = prog.phases.length <= 1;
    $('studio-move-left').disabled = selectedPhase === 0;
    $('studio-move-right').disabled = selectedPhase >= prog.phases.length - 1;
  }

  function evalPhaseCurve(curve, u) {
    if (!curve || !curve.points || !curve.points.length) return null;
    const pts = [...curve.points].sort((a, b) => a[0] - b[0]);
    const n = pts.length;
    if (curve.mode === 'segments') {
      for (let i = 0; i + 1 < n; i += 2) {
        const [x0, y0] = pts[i], [x1, y1] = pts[i + 1];
        if (u >= x0 && u <= x1) {
          const span = x1 - x0;
          if (span < 1e-6) return y0;
          return y0 + (y1 - y0) * ((u - x0) / span);
        }
      }
      return null; // gap
    }
    if (n === 1 || u <= pts[0][0]) return pts[0][1];
    if (u >= pts[n - 1][0]) return pts[n - 1][1];
    let i = 0;
    while (i + 1 < n && pts[i + 1][0] < u) i++;
    const [x0, y0] = pts[i], [x1, y1] = pts[i + 1];
    const h = Math.max(1e-6, x1 - x0);
    const t = Math.max(0, Math.min(1, (u - x0) / h));
    if (curve.mode === 'step') return y0;
    if (curve.mode === 'linear') return y0 + (y1 - y0) * t;
    if (curve.mode === 'ease') {
      const s = t * t * (3 - 2 * t);
      return y0 + (y1 - y0) * s;
    }
    // Monotone cubic Hermite ('smooth') matching Rust eval_open
    const slope = (k) => {
      if (k === 0) return (pts[1][1] - pts[0][1]) / Math.max(1e-6, pts[1][0] - pts[0][0]);
      if (k === n - 1) return (pts[n - 1][1] - pts[n - 2][1]) / Math.max(1e-6, pts[n - 1][0] - pts[n - 2][0]);
      const d0 = (pts[k][1] - pts[k - 1][1]) / Math.max(1e-6, pts[k][0] - pts[k - 1][0]);
      const d1 = (pts[k + 1][1] - pts[k][1]) / Math.max(1e-6, pts[k + 1][0] - pts[k][0]);
      return d0 * d1 <= 0 ? 0 : (2 * d0 * d1) / (d0 + d1);
    };
    const m0 = slope(i), m1 = slope(i + 1);
    const t2 = t * t, t3 = t2 * t;
    return (2 * t3 - 3 * t2 + 1) * y0 + (t3 - 2 * t2 + t) * h * m0 + (-2 * t3 + 3 * t2) * y1 + (t3 - t2) * h * m1;
  }

  function buildPhaseCurveCard(ph) {
    const card = document.createElement('div');
    card.className = 'studio-card';
    card.innerHTML = '<h3>In-phase joint curves (time-varying over phase u &isin; [0%, 100%])</h3>';
    ph.curves = ph.curves || {};

    // Default to a joint that already has a curve in this phase, if the current selection doesn't.
    const existing = Object.keys(ph.curves).filter((k) => ph.curves[k] && ph.curves[k].points && ph.curves[k].points.length);
    if (existing.length && (!ph.curves[selectedCurveJoint] || !ph.curves[selectedCurveJoint].points || !ph.curves[selectedCurveJoint].points.length)) {
      selectedCurveJoint = existing[0];
    } else if (!schema.joints.some((j) => j.name === selectedCurveJoint)) {
      selectedCurveJoint = schema.joints[0].name;
    }

    const bar = document.createElement('div');
    bar.className = 'studio-curve-bar';

    const jLbl = document.createElement('label');
    jLbl.textContent = 'Joint ';
    const jSel = document.createElement('select');
    jSel.id = 'studio-curve-joint';
    for (const j of schema.joints) {
      const has = ph.curves[j.name] && ph.curves[j.name].points && ph.curves[j.name].points.length > 0;
      const opt = document.createElement('option');
      opt.value = j.name;
      opt.textContent = `${has ? '● ' : ''}${j.label} (${j.name})`;
      jSel.append(opt);
    }
    jSel.value = selectedCurveJoint;
    jLbl.append(jSel);

    const mLbl = document.createElement('label');
    mLbl.textContent = 'Formula ';
    const mSel = document.createElement('select');
    mSel.id = 'studio-curve-mode';
    for (const cm of schema.curve_modes || [{ name: 'linear', label: 'Straight lines' }]) {
      mSel.append(Object.assign(document.createElement('option'), { value: cm.name, textContent: cm.label }));
    }
    mLbl.append(mSel);

    const addBtn = document.createElement('button');
    addBtn.id = 'studio-curve-add';
    addBtn.textContent = '+ Add point';
    const clearBtn = document.createElement('button');
    clearBtn.id = 'studio-curve-clear';
    clearBtn.textContent = 'Clear curve';

    bar.append(jLbl, mLbl, addBtn, clearBtn);
    card.append(bar);

    const canvas = document.createElement('canvas');
    canvas.id = 'studio-curve-canvas';
    card.append(canvas);

    const hint = document.createElement('p');
    hint.className = 'studio-curve-hint';
    card.append(hint);

    const getJointMeta = () => schema.joints.find((j) => j.name === selectedCurveJoint) || { name: selectedCurveJoint, label: selectedCurveJoint, min: -90, max: 135 };
    const getCurve = () => ph.curves[selectedCurveJoint] || null;
    const ensureCurve = () => {
      if (!ph.curves[selectedCurveJoint]) {
        ph.curves[selectedCurveJoint] = { mode: mSel.value || 'linear', points: [] };
      }
      return ph.curves[selectedCurveJoint];
    };

    const syncControls = () => {
      const c = getCurve();
      mSel.value = (c && c.mode) || 'linear';
      clearBtn.disabled = !(c && c.points && c.points.length);
      for (const opt of jSel.options) {
        const j = schema.joints.find((x) => x.name === opt.value);
        const has = ph.curves[opt.value] && ph.curves[opt.value].points && ph.curves[opt.value].points.length > 0;
        if (j) opt.textContent = `${has ? '● ' : ''}${j.label} (${j.name})`;
      }
    };

    const PAD = { l: 42, r: 16, t: 14, b: 24 };
    const layout = () => {
      const w = canvas.clientWidth || 520, h = canvas.clientHeight || 170;
      const jm = getJointMeta();
      const c = getCurve();
      const isSeg = c && c.mode === 'segments';
      const yMin = isSeg ? -120 : jm.min;
      const yMax = isSeg ? 120 : jm.max;
      const xOf = (u) => PAD.l + u * (w - PAD.l - PAD.r);
      const yOf = (deg) => PAD.t + ((yMax - deg) / Math.max(1, yMax - yMin)) * (h - PAD.t - PAD.b);
      const uOf = (px) => Math.max(0, Math.min(1, (px - PAD.l) / Math.max(1, w - PAD.l - PAD.r)));
      const degOf = (py) => Math.max(yMin, Math.min(yMax, yMax - ((py - PAD.t) / Math.max(1, h - PAD.t - PAD.b)) * (yMax - yMin)));
      return { w, h, jm, yMin, yMax, isSeg, xOf, yOf, uOf, degOf };
    };

    let dragIdx = -1;

    const drawCurve = () => {
      const { w, h, jm, yMin, yMax, isSeg, xOf, yOf } = layout();
      const dpr = Math.min(2, devicePixelRatio || 1);
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(h * dpr);
      }
      const ctx = canvas.getContext('2d');
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);

      // Grid lines
      ctx.strokeStyle = '#d3cec2';
      ctx.lineWidth = 1;
      ctx.fillStyle = '#6a655a';
      ctx.font = '11px system-ui, sans-serif';
      for (let k = 0; k <= 4; k++) {
        const u = k / 4, x = xOf(u);
        ctx.beginPath(); ctx.moveTo(x, PAD.t); ctx.lineTo(x, h - PAD.b); ctx.stroke();
        ctx.fillText(`${Math.round(u * 100)}%`, x - 10, h - 7);
      }
      const yTicks = [yMin, 0, yMax].filter((v, i, a) => v >= yMin && v <= yMax && a.indexOf(v) === i);
      for (const yv of yTicks) {
        const y = yOf(yv);
        ctx.beginPath(); ctx.moveTo(PAD.l, y); ctx.lineTo(w - PAD.r, y); ctx.stroke();
        ctx.fillText(`${Math.round(yv)}°`, 4, y + 4);
      }

      // Base static pose dashed reference line
      const baseDeg = +(ph.pose[jm.name] || 0);
      if (!isSeg) {
        ctx.save();
        ctx.setLineDash([5, 4]);
        ctx.strokeStyle = '#8a8478';
        ctx.lineWidth = 1.5;
        const by = yOf(baseDeg);
        ctx.beginPath(); ctx.moveTo(PAD.l, by); ctx.lineTo(w - PAD.r, by); ctx.stroke();
        ctx.restore();
      }

      const c = getCurve();
      if (c && c.points && c.points.length) {
        ctx.strokeStyle = '#cc5512';
        ctx.lineWidth = 2.5;
        const pts = [...c.points].sort((a, b) => a[0] - b[0]);
        if (c.mode === 'segments') {
          for (let i = 0; i + 1 < pts.length; i += 2) {
            ctx.beginPath();
            ctx.moveTo(xOf(pts[i][0]), yOf(pts[i][1]));
            ctx.lineTo(xOf(pts[i + 1][0]), yOf(pts[i + 1][1]));
            ctx.stroke();
          }
        } else {
          ctx.beginPath();
          const steps = 120;
          for (let s = 0; s <= steps; s++) {
            const u = s / steps;
            const val = evalPhaseCurve(c, u);
            if (val === null) continue;
            const px = xOf(u), py = yOf(val);
            if (s === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
          }
          ctx.stroke();
        }
        for (let i = 0; i < c.points.length; i++) {
          const [u, deg] = c.points[i];
          ctx.fillStyle = i === dragIdx ? '#1e46aa' : '#cc5512';
          ctx.beginPath();
          ctx.arc(xOf(u), yOf(deg), 5.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.strokeStyle = '#f8f6f1';
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }
        hint.textContent = isSeg
          ? `Linear segments (pairs): ${c.points.length} pts (offsets layered onto base ${baseDeg.toFixed(0)}°). Double-click to add, drag to move, right-click to delete.`
          : `${c.points.length} keyframes on ${jm.label} (base pose ${baseDeg.toFixed(0)}°). Double-click to add, drag to move, right-click to delete.`;
      } else {
        hint.textContent = `No curve on ${jm.label} (holding static base pose ${baseDeg.toFixed(0)}°). Click "+ Add point" or double-click canvas to animate within this phase.`;
      }
    };

    jSel.onchange = () => { selectedCurveJoint = jSel.value; syncControls(); drawCurve(); };
    mSel.onchange = () => {
      const c = getCurve();
      if (c) { c.mode = mSel.value; scheduleSim(); }
      drawCurve();
    };
    addBtn.onclick = () => {
      const jm = getJointMeta();
      const c = ensureCurve();
      const base = +(ph.pose[jm.name] || 0);
      if (!c.points.length) {
        const startVal = c.mode === 'segments' ? 0 : base;
        const midVal = c.mode === 'segments' ? 25 : Math.min(jm.max, base + 30);
        c.points.push([0.0, startVal], [0.5, midVal], [1.0, startVal]);
      } else {
        c.points.push([0.5, c.mode === 'segments' ? 0 : base]);
        c.points.sort((a, b) => a[0] - b[0]);
      }
      syncControls(); drawCurve(); scheduleSim();
    };
    clearBtn.onclick = () => {
      delete ph.curves[selectedCurveJoint];
      syncControls(); drawCurve(); scheduleSim();
    };

    const hitPoint = (e) => {
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left, py = e.clientY - rect.top;
      const { xOf, yOf } = layout();
      const c = getCurve();
      if (!c) return { idx: -1, px, py };
      let best = -1, bestD = 14;
      c.points.forEach(([u, deg], i) => {
        const d = Math.hypot(xOf(u) - px, yOf(deg) - py);
        if (d < bestD) { bestD = d; best = i; }
      });
      return { idx: best, px, py };
    };

    canvas.onpointerdown = (e) => {
      if (e.button === 2) return;
      const { idx } = hitPoint(e);
      if (idx >= 0) {
        dragIdx = idx;
        canvas.setPointerCapture(e.pointerId);
        drawCurve();
      }
    };
    canvas.onpointermove = (e) => {
      if (dragIdx < 0) return;
      const rect = canvas.getBoundingClientRect();
      const { uOf, degOf } = layout();
      const c = getCurve();
      if (!c || !c.points[dragIdx]) return;
      c.points[dragIdx] = [+uOf(e.clientX - rect.left).toFixed(3), Math.round(degOf(e.clientY - rect.top))];
      drawCurve();
      scheduleSim();
    };
    canvas.onpointerup = canvas.onpointercancel = () => {
      if (dragIdx >= 0) {
        const c = getCurve();
        if (c) c.points.sort((a, b) => a[0] - b[0]);
        dragIdx = -1;
        drawCurve();
        scheduleSim();
      }
    };
    canvas.ondblclick = (e) => {
      const rect = canvas.getBoundingClientRect();
      const { uOf, degOf } = layout();
      const c = ensureCurve();
      c.points.push([+uOf(e.clientX - rect.left).toFixed(3), Math.round(degOf(e.clientY - rect.top))]);
      c.points.sort((a, b) => a[0] - b[0]);
      syncControls(); drawCurve(); scheduleSim();
    };
    canvas.oncontextmenu = (e) => {
      e.preventDefault();
      const { idx } = hitPoint(e);
      const c = getCurve();
      if (c && idx >= 0) {
        c.points.splice(idx, 1);
        if (!c.points.length) delete ph.curves[selectedCurveJoint];
        syncControls(); drawCurve(); scheduleSim();
      }
    };

    syncControls();
    requestAnimationFrame(drawCurve);
    return card;
  }

  function renderPhaseEditor() {
    const root = $('studio-phase-editor');
    if (!prog || !schema) return;
    const ph = prog.phases[selectedPhase];
    root.replaceChildren();

    const contactInfo = schema.contacts.find((c) => c.name === ph.contact) || { allows_push: false };

    // Card 1: Timing, Contact, Stiffness, Blend Mode, Contact Yaw Turn
    const c1 = document.createElement('div');
    c1.className = 'studio-card';
    c1.innerHTML = '<h3>Phase mechanics &amp; surface contact</h3>';
    const g1 = document.createElement('div');
    g1.className = 'studio-grid';

    g1.append(
      fieldInput('Phase name', 'text', ph.name, {}, (v) => { ph.name = v.replace(/[,\n]/g, ' ') || 'phase'; renderPhaseTabs(); scheduleSim(); }),
      fieldSelect('Exit condition', EXIT_KINDS.map((e) => [e.name, e.label]), ph.exit.kind, (v) => { ph.exit.kind = v; renderPhaseEditor(); scheduleSim(); }),
      fieldInput(ph.exit.kind === 'time' ? 'Duration (s)' : 'Max time (s)', 'number', ph.exit.max, { min: 0.02, max: 2.5, step: 0.02 }, (v) => { ph.exit.max = Math.max(0.02, Math.min(2.5, +v || 0.2)); scheduleSim(); }),
    );
    if (ph.exit.kind === 'height_below') {
      g1.append(fieldInput('Height below (m)', 'number', ph.exit.height, { min: 0.1, max: 3.0, step: 0.05 }, (v) => { ph.exit.height = Math.max(0.1, Math.min(3.0, +v || 0.6)); scheduleSim(); }));
    }
    const blendModes = [['ease', 'Smoothstep (ease)'], ['linear', 'Linear'], ['step', 'Instant (step)']];
    g1.append(
      fieldSelect('Contact anchor', schema.contacts.map((c) => [c.name, c.label]), ph.contact, (v) => { ph.contact = v; renderPhaseEditor(); scheduleSim(); }),
      fieldSlider('Muscle stiffness', ph.stiffness, 0.4, 1.8, 0.05, 'x', (v) => { ph.stiffness = v; scheduleSim(); }),
      fieldSlider('Pose blend time', ph.blend, 0.02, 0.35, 0.01, 's', (v) => { ph.blend = v; scheduleSim(); }),
      fieldSelect('Blend curve', blendModes, ph.blend_mode || 'ease', (v) => { ph.blend_mode = v; scheduleSim(); }),
      fieldSlider('Contact yaw turn (+L)', ph.yaw_turn || 0, -180, 180, 5, '°', (v) => { ph.yaw_turn = v; scheduleSim(); }, !contactInfo.allows_push),
      fieldSlider('Grounded hip height (0 = auto)', ph.pelvis_h === null ? 0 : ph.pelvis_h, 0, 1.02, 0.02, 'm', (v) => { ph.pelvis_h = v < 0.42 ? null : v; scheduleSim(); }),
    );
    c1.append(g1);
    root.append(c1);

    // Card 2: Physics-honest Contact Push / Takeoff Drive
    const c2 = document.createElement('div');
    c2.className = 'studio-card';
    const head2 = document.createElement('div');
    head2.className = 'studio-pose-head';
    head2.innerHTML = '<h3>Takeoff push &amp; angular momentum</h3>';
    const toggleLbl = document.createElement('label');
    const toggle = document.createElement('input');
    toggle.type = 'checkbox';
    toggle.checked = !!ph.push;
    toggle.onchange = () => {
      ph.push = toggle.checked ? { up: 5.0, fwd: 1.8, side: 0, flip: 6.0, twist: 0, roll: 0, duration: 0.085 } : null;
      renderPhaseEditor();
      scheduleSim(true);
    };
    toggleLbl.append(toggle, ' Enable takeoff push in this phase');
    head2.append(toggleLbl);
    c2.append(head2);

    if (!contactInfo.allows_push) {
      const note = document.createElement('p');
      note.className = 'studio-honesty';
      note.textContent = 'Midair phase (Contact = Air): Rapier strictly conserves angular momentum and ignores external pushes or yaw turns. Switch Contact to a foot, hand, or wall to author a takeoff impulse or pivot turn.';
      c2.append(note);
    }
    if (ph.push) {
      const g2 = document.createElement('div');
      g2.className = 'studio-grid';
      for (const f of PUSH_FIELDS) {
        g2.append(fieldSlider(f.label, ph.push[f.key], f.min, f.max, f.step, f.unit, (v) => {
          ph.push[f.key] = v;
          scheduleSim();
        }, !contactInfo.allows_push));
      }
      c2.append(g2);
    }
    root.append(c2);

    // Card 3: In-phase joint curves (time-varying trajectories inside this phase)
    root.append(buildPhaseCurveCard(ph));

    // Card 4: Complete 26-DOF Anatomical Pose Targets (22 physics DOFs + 4 visual wrist/ankle DOFs)
    const c3 = document.createElement('div');
    c3.className = 'studio-card';
    const head3 = document.createElement('div');
    head3.className = 'studio-pose-head';
    head3.innerHTML = `<h3>Target body pose (${schema.joints.length} anatomical DOFs)</h3>`;
    const mirLbl = document.createElement('label');
    const mirChk = document.createElement('input');
    mirChk.type = 'checkbox';
    mirChk.checked = mirrorLR;
    mirChk.onchange = () => { mirrorLR = mirChk.checked; };
    mirLbl.append(mirChk, ' Mirror Left ↔ Right');
    head3.append(mirLbl);
    c3.append(head3);

    const groupsWrap = document.createElement('div');
    groupsWrap.className = 'studio-pose-groups';
    const groupNames = ['Core & Head', 'Arms & Wrists', 'Legs & Ankles'];
    const sliderRefs = {};
    for (const gName of groupNames) {
      const gBox = document.createElement('div');
      gBox.className = 'studio-pose-group';
      gBox.innerHTML = `<h4>${gName}</h4>`;
      for (const j of schema.joints.filter((x) => x.group === gName)) {
        const val = +(ph.pose[j.name] || 0);
        const row = fieldSlider(j.label, val, j.min, j.max, 1, '°', (v) => {
          ph.pose[j.name] = v;
          if (mirrorLR && /^[lr]_/.test(j.name)) {
            const other = (j.name[0] === 'l' ? 'r' : 'l') + j.name.slice(1);
            ph.pose[other] = v;
            if (sliderRefs[other]) {
              sliderRefs[other].input.value = v;
              sliderRefs[other].out.textContent = `${v.toFixed(0)}°`;
            }
          }
          scheduleSim();
        });
        sliderRefs[j.name] = { input: row.querySelector('input'), out: row.querySelector('output') };
        gBox.append(row);
      }
      groupsWrap.append(gBox);
    }
    c3.append(groupsWrap);
    root.append(c3);
  }

  function renderMetrics() {
    if (!sim) return;
    const m = sim.metrics;
    const verdict = $('studio-verdict');
    verdict.className = `badge ${m.landed_on_feet ? 'SAME' : 'BROKEN'}`;
    verdict.textContent = m.landed_on_feet ? 'LANDED CLEANLY' : (m.fell ? 'FELL' : 'UNSTABLE');

    const flags = [];
    if (!m.hand_touched) flags.push(['No hands touched', 'good']);
    else flags.push(['Hands touched', '']);
    if (m.push_blocked_count > 0) flags.push([`${m.push_blocked_count} midair push blocked`, 'bad']);
    $('studio-flags').replaceChildren(...flags.map(([text, cls]) => {
      const s = document.createElement('span');
      s.className = `studio-pill ${cls}`;
      s.textContent = text;
      return s;
    }));

    const rows = [
      ['Apex height', `${m.apex_height.toFixed(2)} m`],
      ['Air time', `${m.air_time.toFixed(2)} s`],
      ['Flip rotation', `${m.total_flip_deg.toFixed(0)}°`],
      ['Roll / aerial', `${m.total_roll_deg.toFixed(0)}°`],
      ['Twist rotation', `${m.total_twist_deg.toFixed(0)}°`],
      ['Min head clearance', `${m.min_head_clearance.toFixed(2)} m`],
      ['Landing uprightness', `${(m.final_torso_up * 100).toFixed(0)}%`],
    ];
    $('studio-metrics').innerHTML = rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
  }

  function renderTimeline() {
    const bar = $('studio-timeline');
    if (!sim || !sim.frames.length) return;
    const total = sim.frames.length;
    const segs = [];
    let cur = { pi: sim.frames[0].pi, pn: sim.frames[0].pn, start: 0, len: 1 };
    for (let i = 1; i < total; i++) {
      const f = sim.frames[i];
      if (f.pi === cur.pi) cur.len++;
      else { segs.push(cur); cur = { pi: f.pi, pn: f.pn, start: i, len: 1 }; }
    }
    segs.push(cur);
    bar.replaceChildren(...segs.map((s) => {
      const el = document.createElement('div');
      el.className = 'seg';
      el.style.width = `${(s.len / total) * 100}%`;
      el.style.background = s.pi === null ? '#c7c1b4' : phaseColor(s.pi);
      el.title = s.pn ? `${s.pn} (${(s.len / 60).toFixed(2)} s)` : `approach / settle (${(s.len / 60).toFixed(2)} s)`;
      el.onclick = () => {
        playing = false;
        $('studio-play').textContent = 'Play';
        clock = (s.start + s.len * 0.3) / 60;
        if (s.pi !== null) { selectedPhase = s.pi; renderPhaseTabs(); renderPhaseEditor(); }
        drawStudio();
      };
      return el;
    }));
  }

  // ---------------------------------------------------------------- 3D canvas rendering

  function drawStudio() {
    const canvas = $('studio-stage');
    if (!canvas || $('studio').hidden) return;
    const dpr = Math.min(2, devicePixelRatio || 1);
    const w = canvas.clientWidth || 640, h = canvas.clientHeight || 420;
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    if (!sim || !sim.frames.length) {
      ctx.fillStyle = '#6a655a';
      ctx.font = '14px system-ui, sans-serif';
      ctx.fillText('Simulating trick in Rapier...', 20, 36);
      return;
    }

    const totalS = simLength();
    const t = Math.max(0, Math.min(totalS - 1 / 60, clock));
    const idx = Math.min(sim.frames.length - 1, Math.floor(t * 60));
    const f = sim.frames[idx];
    $('studio-scrub').value = t / totalS;
    $('studio-moment').textContent = `${t.toFixed(2)} s / ${totalS.toFixed(2)} s`;
    $('studio-phase-overlay').textContent = f.pn
      ? `Phase ${f.pi + 1}: ${f.pn} · ${prog.phases[f.pi] ? prog.phases[f.pi].contact : ''}`
      : (t < sim.metrics.trick_start_s ? `Approach (${prog.approach.kind})` : 'Landing & recovery');

    const ppm = Math.min(w, h) * 0.31;
    const cx = w * 0.5, floorY = h * 0.80;
    const a = (camYaw * Math.PI) / 180, d = (camDown * Math.PI) / 180;
    const right = [Math.cos(a), 0, -Math.sin(a)];
    const toward = [Math.sin(a), 0, Math.cos(a)];
    const center = [f.p[0] / 1000, 0, f.p[2] / 1000];
    const proj = (pt) => {
      const q = [pt[0] - center[0], pt[1], pt[2] - center[2]];
      const near = q[0] * toward[0] + q[2] * toward[2];
      return [
        cx + (q[0] * right[0] + q[2] * right[2]) * ppm,
        floorY - (q[1] * Math.cos(d) - near * Math.sin(d)) * ppm,
        near * Math.cos(d) + q[1] * Math.sin(d),
      ];
    };

    // Floor grid
    ctx.strokeStyle = '#d3cec2';
    ctx.lineWidth = 1;
    const gx = Math.round(center[0]), gz = Math.round(center[2]);
    for (let k = -5; k <= 5; k++) {
      line3(ctx, proj([gx + k, 0, gz - 5]), proj([gx + k, 0, gz + 5]));
      line3(ctx, proj([gx - 5, 0, gz + k]), proj([gx + 5, 0, gz + k]));
    }

    // Arena obstacle blocks (Wall / Crate)
    const EDGES = [[0,1],[2,3],[4,5],[6,7],[0,2],[1,3],[4,6],[5,7],[0,4],[1,5],[2,6],[3,7]];
    ctx.strokeStyle = '#6a655a';
    ctx.lineWidth = 1.5;
    for (const b of sim.blocks || []) {
      const c = (i) => proj([b[3 * i] / 1000, b[3 * i + 1] / 1000, b[3 * i + 2] / 1000]);
      for (const [u, v] of EDGES) line3(ctx, c(u), c(v));
    }

    // Ballistic pelvis trajectory colored by phase
    ctx.lineWidth = 2.2;
    for (let i = 1; i < sim.frames.length; i++) {
      const prev = sim.frames[i - 1], cur = sim.frames[i];
      ctx.strokeStyle = cur.pi === null ? 'rgba(138, 132, 120, 0.45)' : phaseColor(cur.pi);
      line3(ctx, proj([prev.p[0] / 1000, prev.p[1] / 1000, prev.p[2] / 1000]), proj([cur.p[0] / 1000, cur.p[1] / 1000, cur.p[2] / 1000]));
    }

    // Takeoff launch velocity ray arrow
    if (sim.launch) {
      const [lx, ly, lz, vx, vy, vz] = sim.launch;
      const p0 = proj([lx, ly, lz]);
      const p1 = proj([lx + vx * 0.16, ly + vy * 0.16, lz + vz * 0.16]);
      ctx.strokeStyle = '#2c6b3a';
      ctx.lineWidth = 2.5;
      line3(ctx, p0, p1);
      ctx.fillStyle = '#2c6b3a';
      ctx.beginPath();
      ctx.arc(p1[0], p1[1], 4, 0, Math.PI * 2);
      ctx.fill();
    }

    // Articulated 21-bone skeleton (matching play.js bone order)
    const jp = (b) => proj([f.j[3 * b] / 1000, f.j[3 * b + 1] / 1000, f.j[3 * b + 2] / 1000]);
    const drawChain = (bones, color, lw) => {
      ctx.strokeStyle = color; ctx.lineWidth = lw; ctx.lineCap = ctx.lineJoin = 'round';
      ctx.beginPath();
      bones.forEach((b, i) => { const q = jp(b); ctx[i ? 'lineTo' : 'moveTo'](q[0], q[1]); });
      ctx.stroke();
    };
    const drawSide = (left, color) => {
      const arm = left ? [2, 6, 7, 8] : [2, 10, 11, 12];
      const leg = left ? [13, 14, 15, 16] : [17, 18, 19, 20];
      drawChain(arm, color, 4.5);
      drawChain(leg, color, 5.2);
      if (f.down[left ? 0 : 1]) {
        const toe = jp(left ? 16 : 20);
        ctx.fillStyle = color; ctx.beginPath(); ctx.arc(toe[0], toe[1], 4.5, 0, Math.PI * 2); ctx.fill();
      }
    };
    const rNearer = jp(17)[2] >= jp(13)[2];
    const col = { near: '#cc5512', far: '#e6a56e', mid: '#8f3f13' };
    if (rNearer) drawSide(true, col.far); else drawSide(false, col.near);
    drawChain([13, 0, 17], col.mid, 5);
    drawChain([0, 1, 2, 3, 4], col.mid, 5.5);
    // Head circle
    const n3 = [f.j[9] / 1000, f.j[10] / 1000, f.j[11] / 1000];
    const h3 = [f.j[12] / 1000, f.j[13] / 1000, f.j[14] / 1000];
    const dlen = Math.hypot(h3[0] - n3[0], h3[1] - n3[1], h3[2] - n3[2]) || 1;
    const hTop = proj([h3[0] + ((h3[0] - n3[0]) / dlen) * 0.1, h3[1] + ((h3[1] - n3[1]) / dlen) * 0.1, h3[2] + ((h3[2] - n3[2]) / dlen) * 0.1]);
    ctx.strokeStyle = col.mid; ctx.lineWidth = 4;
    ctx.beginPath(); ctx.arc(hTop[0], hTop[1], 0.11 * ppm, 0, Math.PI * 2); ctx.stroke();
    if (rNearer) drawSide(false, col.near); else drawSide(true, col.far);
  }

  function line3(ctx, a, b) {
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  }

  // ---------------------------------------------------------------- DOM helpers

  function escapeHtml(s) {
    return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  }

  function fieldInput(label, type, val, attrs, onChange) {
    const wrap = document.createElement('label');
    wrap.className = 'studio-field';
    wrap.textContent = label;
    const inp = document.createElement('input');
    inp.type = type;
    inp.value = val;
    Object.assign(inp, attrs);
    inp.oninput = () => onChange(inp.value);
    wrap.append(inp);
    return wrap;
  }

  function fieldSelect(label, options, val, onChange) {
    const wrap = document.createElement('label');
    wrap.className = 'studio-field';
    wrap.textContent = label;
    const sel = document.createElement('select');
    for (const [value, text] of options) {
      sel.append(Object.assign(document.createElement('option'), { value, textContent: text }));
    }
    sel.value = val;
    sel.onchange = () => onChange(sel.value);
    wrap.append(sel);
    return wrap;
  }

  function fieldSlider(label, val, min, max, step, unit, onChange, disabled = false) {
    const wrap = document.createElement('label');
    wrap.className = 'studio-slider';
    const title = document.createElement('span');
    title.textContent = label;
    const out = document.createElement('output');
    const fmt = (x) => (step >= 1 ? `${Math.round(x)}${unit}` : `${(+x).toFixed(step < 0.01 ? 3 : 2)} ${unit}`);
    out.textContent = fmt(val);
    const inp = document.createElement('input');
    inp.type = 'range';
    inp.min = min; inp.max = max; inp.step = step; inp.value = val;
    inp.disabled = disabled;
    inp.oninput = () => { out.textContent = fmt(+inp.value); onChange(+inp.value); };
    wrap.append(title, out, inp);
    return wrap;
  }

  // ---------------------------------------------------------------- view switching & wiring

  function openStudio(open) {
    $('studio').hidden = !open;
    $('editor').hidden = open;
    $('check').hidden = true;
    $('back').hidden = !open;
    $('show-studio').hidden = open;
    $('show-check').hidden = open;
    $('undo').hidden = open;
    $('redo').hidden = open;
    $('save').hidden = open;
    if (open) {
      $('motion-title').hidden = false;
      scrollTo(0, 0);
      loadStudio();
    } else {
      refresh();
    }
  }

  async function loadStudio() {
    if (!schema) {
      schema = await api('/api/tricks');
      $('studio-approach').replaceChildren(...schema.approaches.map((a) => Object.assign(document.createElement('option'), { value: a, textContent: a })));
      $('studio-arena').replaceChildren(...schema.arenas.map((a) => Object.assign(document.createElement('option'), { value: a, textContent: a })));
      $('studio-trig-from').replaceChildren(...(schema.trigger_froms || []).map((t) => Object.assign(document.createElement('option'), { value: t.name, textContent: t.label })));
      if (schema.tricks.length) selectTrick(schema.tricks[0].id);
      else createNewTrick();
    } else {
      renderAll();
    }
  }

  function wireStudio() {
    $('show-studio').addEventListener('click', () => openStudio(true));
    $('back').addEventListener('click', () => {
      if (!$('studio').hidden) openStudio(false);
    });
    $('studio-new').onclick = createNewTrick;
    $('studio-clone').onclick = cloneCurrentTrick;
    $('studio-delete').onclick = deleteTrick;
    $('studio-autotune').onclick = runAutoTune;
    $('studio-save').onclick = saveTrick;
    $('studio-play').onclick = () => { playing = !playing; $('studio-play').textContent = playing ? 'Pause' : 'Play'; };
    for (const b of $('studio-speeds').children) {
      b.onclick = () => {
        speed = +b.dataset.speed;
        for (const o of $('studio-speeds').children) o.setAttribute('aria-pressed', o === b);
      };
    }
    const VIEW_PRESETS = { side: [90, 8], threeq: [52, 14], front: [0, 10], back: [180, 10] };
    for (const b of $('studio-views').children) {
      b.onclick = () => {
        [camYaw, camDown] = VIEW_PRESETS[b.dataset.view] || [52, 14];
        for (const o of $('studio-views').children) o.setAttribute('aria-pressed', o === b);
        drawStudio();
      };
    }
    $('studio-scrub').oninput = () => {
      playing = false;
      $('studio-play').textContent = 'Play';
      clock = +$('studio-scrub').value * simLength();
      drawStudio();
    };
    $('studio-add-phase').onclick = () => {
      if (!prog) return;
      prog.phases.push(defaultPhase(`phase_${prog.phases.length + 1}`));
      selectedPhase = prog.phases.length - 1;
      renderPhaseTabs(); renderPhaseEditor(); scheduleSim(true);
    };
    $('studio-dup-phase').onclick = () => {
      if (!prog) return;
      const copy = JSON.parse(JSON.stringify(prog.phases[selectedPhase]));
      copy.name = `${copy.name}_2`;
      prog.phases.splice(selectedPhase + 1, 0, copy);
      selectedPhase++;
      renderPhaseTabs(); renderPhaseEditor(); scheduleSim(true);
    };
    $('studio-move-left').onclick = () => {
      if (!prog || selectedPhase <= 0) return;
      const tmp = prog.phases[selectedPhase - 1];
      prog.phases[selectedPhase - 1] = prog.phases[selectedPhase];
      prog.phases[selectedPhase] = tmp;
      selectedPhase--;
      renderPhaseTabs(); renderPhaseEditor(); scheduleSim(true);
    };
    $('studio-move-right').onclick = () => {
      if (!prog || selectedPhase >= prog.phases.length - 1) return;
      const tmp = prog.phases[selectedPhase + 1];
      prog.phases[selectedPhase + 1] = prog.phases[selectedPhase];
      prog.phases[selectedPhase] = tmp;
      selectedPhase++;
      renderPhaseTabs(); renderPhaseEditor(); scheduleSim(true);
    };
    $('studio-del-phase').onclick = () => {
      if (!prog || prog.phases.length <= 1) return;
      prog.phases.splice(selectedPhase, 1);
      selectedPhase = Math.max(0, selectedPhase - 1);
      renderPhaseTabs(); renderPhaseEditor(); scheduleSim(true);
    };

    $('studio-id').oninput = () => { prog.id = $('studio-id').value; renderList(); scheduleSim(); };
    $('studio-title').oninput = () => { prog.title = $('studio-title').value; renderList(); $('motion-title').textContent = `Trick Studio · ${prog.title}`; scheduleSim(); };
    $('studio-desc').oninput = () => { prog.description = $('studio-desc').value; scheduleSim(); };
    $('studio-approach').onchange = () => { prog.approach.kind = $('studio-approach').value; scheduleSim(true); };
    $('studio-approach-dur').onchange = () => { prog.approach.duration = Math.max(0.1, Math.min(3, +$('studio-approach-dur').value || 0.85)); scheduleSim(true); };
    $('studio-arena').onchange = () => {
      const kind = $('studio-arena').value;
      prog.approach.arena = { ...(prog.approach.arena || DEFAULT_CUSTOM_ARENA), kind };
      $('studio-arena-custom').hidden = kind !== 'custom';
      scheduleSim(true);
    };
    const wireObs = (elId, key, lo, hi) => {
      $(elId).onchange = () => {
        prog.approach.arena = { ...(prog.approach.arena || DEFAULT_CUSTOM_ARENA), kind: 'custom' };
        prog.approach.arena[key] = Math.max(lo, Math.min(hi, +$(elId).value || DEFAULT_CUSTOM_ARENA[key]));
        scheduleSim(true);
      };
    };
    wireObs('studio-obs-dist', 'dist', 0.5, 12);
    wireObs('studio-obs-height', 'height', 0.15, 4.5);
    wireObs('studio-obs-depth', 'depth', 0.06, 4.0);
    wireObs('studio-obs-width', 'width', 0.2, 10.0);
    $('studio-chain').onchange = () => {
      prog.approach.chain_from = $('studio-chain').value || 'none';
      scheduleSim(true);
    };

    const ensureTrig = () => {
      prog.trigger = prog.trigger || { key: 'none', from: 'run', min_speed: 1.0, combo_from: 'none' };
      return prog.trigger;
    };
    $('studio-trig-key').onchange = () => { ensureTrig().key = $('studio-trig-key').value; dirty = true; updateSourceAndButtons(); };
    $('studio-trig-from').onchange = () => { ensureTrig().from = $('studio-trig-from').value; dirty = true; updateSourceAndButtons(); };
    $('studio-trig-speed').onchange = () => { ensureTrig().min_speed = Math.max(0, Math.min(6.5, +$('studio-trig-speed').value || 0)); dirty = true; updateSourceAndButtons(); };
    $('studio-trig-combo').onchange = () => { ensureTrig().combo_from = $('studio-trig-combo').value; dirty = true; updateSourceAndButtons(); };

    $('studio-apply-source').onclick = () => {
      try {
        prog = parseTrick($('studio-source').value);
        selectedPhase = Math.min(selectedPhase, prog.phases.length - 1);
        renderAll();
        scheduleSim(true);
      } catch (e) {
        $('studio-status').textContent = `Parse error: ${e.message}`;
      }
    };

    const stg = $('studio-stage');
    stg.onpointerdown = (e) => { stg.setPointerCapture(e.pointerId); orbitDrag = { x: e.clientX, y: e.clientY, yaw: camYaw, down: camDown }; };
    stg.onpointermove = (e) => {
      if (!orbitDrag) return;
      camYaw = orbitDrag.yaw - (e.clientX - orbitDrag.x) * 0.5;
      camDown = Math.max(0, Math.min(75, orbitDrag.down + (e.clientY - orbitDrag.y) * 0.35));
      drawStudio();
    };
    stg.onpointerup = stg.onpointercancel = () => { orbitDrag = null; };

    function loop(ts) {
      const dt = Math.min(0.1, (ts - lastTs) / 1000);
      lastTs = ts;
      if (!$('studio').hidden && playing && sim && sim.frames.length) {
        clock = (clock + dt * speed) % simLength();
        drawStudio();
      }
      requestAnimationFrame(loop);
    }
    requestAnimationFrame(loop);
  }

  window.addEventListener('load', () => {
    wireStudio();
    if (location.hash === '#studio') openStudio(true);
  });
})();
