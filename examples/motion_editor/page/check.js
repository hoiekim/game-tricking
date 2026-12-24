'use strict';
// "Check for regressions": the results of the motion guard for the edits on screen, with a video
// of each scene that moves differently, and the approval of changes that are meant.

let check = { number: 0, stage: 'none', edits: '', error: '', no_game: '', no_video: '', pictures: {}, report: null };
let drawnFor = '';              // the check whose scenes are on the page
const meant = new Set();        // scenes ticked for approval
const ready = [];               // per scene: draws its video when that changes

const MEANING = {
  BROKEN: 'It breaks a limit that the version before keeps.',
  CHANGED: 'It moves differently, within its limits.',
  NEW: 'There is nothing to compare it with yet.',
  'KNOWN FAULT': 'It breaks a limit, as it did before.',
  SAME: 'It moves as before.',
};

const make = (tag, props = {}, ...children) => {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
};
const many = (n, one, more = `${one}s`) => `${n} ${n === 1 ? one : more}`;
const checking = () => check.stage === 'numbers' || check.stage === 'videos';
const differs = (s) => s.result === 'BROKEN' || s.result === 'CHANGED';
/** Whether the check on the page is about other edits than the ones on screen. */
const outdated = () => writeEdits(readEdits(check.edits)) !== writeEdits();

// ---------------------------------------------------------------- running

let asking = null;
async function poll() {
  clearTimeout(asking);
  try {
    check = await call('/api/check');
    showCheck();
  } catch (e) {
    $('check-title').textContent = "The editor's program has stopped. Start it again with: cargo motion-editor";
    return;
  }
  if (checking()) asking = setTimeout(poll, 700);
}

async function startCheck() {
  meant.clear();
  $('check-title').textContent = 'Checking every movement';
  $('check-about').textContent = '';
  try {
    check = await call('/api/check', writeEdits());
    notice('');
  } catch (e) {
    check = { ...check, number: -1, stage: 'failed', error: e.message, report: null };
  }
  showCheck();
  if (checking()) poll();
}

function openCheck(open) {
  $('check').hidden = !open;
  $('editor').hidden = open;
  $('motion-title').hidden = open;
  $('back').hidden = !open;
  $('show-check').hidden = open;
  if (!open) return refresh();
  scrollTo(0, 0);
  if (!checking() && (check.stage !== 'done' || outdated())) startCheck(); else showCheck();
}

// ---------------------------------------------------------------- showing

function numbersOf(s) {
  const unit = (n) => (n.unit === '°' ? '°' : n.unit && ` ${n.unit}`);
  const word = (n, v) => (v === null ? '' : /^(fell|recognised)$/.test(n.key) ? (v > 0.5 ? 'yes' : 'no') : +v.toFixed(Math.abs(v) < 1 ? 2 : 1) + unit(n));
  const t = make('table');
  t.append(make('thead', {}, row('th', '', 'Before', 'Now', 'Limit')));
  const body = make('tbody');
  for (const n of s.numbers) {
    const tr = row('td', n.name, word(n, n.approved), word(n, n.now), n.limit || '');
    tr.className = n.breaks_limit ? 'breaks' : n.changed ? 'changed' : '';
    body.append(tr);
  }
  t.append(body);
  return make('details', {}, make('summary', { textContent: 'All numbers' }), t);
}

/** The place of a scene's video, which fills in as the guard gets there. */
function pictureOf(s) {
  const box = make('div'), at = `/check/${check.number}/${s.id}`;
  let shown = '';
  const update = () => {
    const now = check.pictures[s.id];
    if (now === shown) return;
    shown = now;
    const wait = (text) => make('div', { className: 'wait', textContent: text });
    if (now === 'video') {
      const v = make('video', { controls: true, loop: true, muted: true, playsInline: true, preload: 'metadata', src: `${at}.mp4` });
      box.replaceChildren(v);
      // It plays while it can be seen.
      new IntersectionObserver(([e]) => { if (e.isIntersecting) v.play().catch(() => {}); else v.pause(); }, { threshold: 0.5 }).observe(v);
    } else if (now === 'sheet') {
      box.replaceChildren(make('a', { href: `${at}.png`, target: '_blank' }, make('img', { src: `${at}.png`, alt: `${s.title}: the same eight moments before and now` })));
    } else if (now === 'waiting') box.replaceChildren(wait('Its video comes after the one being made.'));
    else if (now === 'making') box.replaceChildren(wait('Making its video ...'));
    else if (now === 'failed') box.replaceChildren(wait('Its video failed.'));
    else box.replaceChildren(...(differs(s) ? [make('button', { textContent: 'Make its video', onclick: () => askVideo(s.id) })] : []));
  };
  ready.push(update);
  update();
  return box;
}

async function askVideo(id) {
  try { check = await call('/api/check/video', id); poll(); } catch (e) { notice(e.message); }
}

const badge = (s) => make('span', { className: `badge ${s.result}`, textContent: s.result, title: MEANING[s.result] });

function cardOf(s) {
  const tick = make('input', { type: 'checkbox', id: `meant-${s.id}` });
  tick.onchange = () => { if (tick.checked) meant.add(s.id); else meant.delete(s.id); showApprove(); };
  return make('article', { className: 'scene', id: `scene-${s.id}` },
    make('header', {}, make('h3', { textContent: s.title }), badge(s)),
    pictureOf(s),
    make('ul', {}, ...s.reasons.slice(0, 4).map((r) => make('li', { textContent: r }))),
    make('p', {}, make('b', { textContent: 'It should be: ' }), s.wanted),
    make('p', { className: 'small', textContent: `Blue is before, orange is now${/^(jog|sprint)$/.test(s.id) ? ', green is the recorded runner where there is one' : ''}. ${s.compared_with}` }),
    numbersOf(s),
    make('label', { className: 'meant' }, tick, 'I watched it, and this change is meant'));
}

function lineOf(s) {
  const more = make('div', { className: 'shown', hidden: true });
  const b = make('button', { textContent: 'Show' });
  b.onclick = () => {
    more.hidden = !more.hidden;
    b.textContent = more.hidden ? 'Show' : 'Hide';
    if (!more.children.length) {
      const why = s.reasons.map((r) => make('li', { textContent: r }));
      more.append(pictureOf(s), ...(why.length ? [make('ul', {}, ...why)] : []), make('p', {}, make('b', { textContent: 'It should be: ' }), s.wanted),
        make('p', { className: 'small', textContent: s.compared_with }), numbersOf(s));
      if (check.pictures[s.id] === 'none') askVideo(s.id);
    }
  };
  return make('div', { className: 'line' }, make('div', {}, badge(s), make('span', { className: 'name', textContent: s.title }), b), more);
}

function showCheck() {
  const scenes = check.report ? check.report.scenes : [];
  const now = `${check.number} ${check.report ? 'done' : 'under way'}`;
  if (drawnFor !== now) {
    drawnFor = now;
    ready.length = 0;
    const worst = [...scenes].sort((a, b) => (b.result === 'BROKEN') - (a.result === 'BROKEN'));
    $('check-cards').replaceChildren(...worst.filter(differs).map(cardOf));
    const rest = [];
    let group = '';
    for (const s of scenes.filter((x) => !differs(x))) {
      if (s.group !== group) rest.push(make('h3', { textContent: group = s.group }));
      rest.push(lineOf(s));
    }
    $('check-rest').replaceChildren(...rest);
  }
  ready.forEach((update) => update());
  $('check-credit').textContent = scenes.length ? `Recorded jog: ${setup.gaits.find((g) => g.name === 'jog').recording.credit}.` : '';

  const changed = scenes.filter(differs), broken = changed.filter((s) => s.result === 'BROKEN').length;
  $('check-title').textContent = check.stage === 'failed' ? "The check didn't run"
    : !check.report ? (check.stage === 'numbers' ? 'Checking every movement' : 'Not checked')
      : !changed.length ? `Nothing changed: all ${scenes.length} movements are as before`
        : `${changed.length} of ${scenes.length} movements changed` + (broken ? `, and ${many(broken, 'breaks', 'break')} a limit` : '');
  const left = Object.values(check.pictures), making = left.filter((p) => p === 'waiting' || p === 'making').length;
  $('check-again').hidden = checking();
  $('check-stop').hidden = !checking();
  showCheckState();

  const notes = [];
  if (check.error) notes.push(check.stage === 'failed' ? check.error : `A video failed. ${check.error}`);
  if (check.no_video) notes.push('No videos, only still pictures: ffmpeg is missing or doesn\'t start. Install it (on a Mac: brew install ffmpeg), then check again. The numbers are complete without it.');
  if (check.no_game) notes.push('The videos show the stick figures only, because the game\'s own graphics didn\'t start here: that needs a graphics driver for Vulkan, Metal or DirectX. The numbers are complete without it.');
  $('check-notes').replaceChildren(...notes.map((t) => make('p', { textContent: t })));
  $('check-stop').textContent = check.stage === 'numbers' ? 'Stop' : `Stop making videos (${making} left)`;
  showApprove();
}

/** The lines that depend on the edits on screen, too. */
function showCheckState() {
  if (!check.report && check.stage !== 'numbers') {
    $('check-about').textContent = '';
    $('show-check').textContent = 'Check for regressions';
    return;
  }
  const old = outdated(), saved = !unsaved();
  $('check-about').textContent = old ? 'You changed the edits since this check. Check again to see them.'
    : saved ? 'This is about your saved edits.' : "This is about the edits on screen, which aren't saved yet.";
  if (!$('check').hidden) showApprove();
  const n = check.report ? check.report.scenes.filter(differs).length : 0;
  $('show-check').textContent = old || !check.report ? 'Check for regressions' : n ? `Check: ${n} changed` : 'Check: nothing changed';
}

function showApprove() {
  const n = meant.size, limits = check.report ? check.report.scenes.filter((s) => meant.has(s.id) && s.result === 'BROKEN').length : 0;
  $('approve').hidden = !n;
  if (!n) return;
  const why = outdated() ? 'You changed the edits since this check. Check again first.'
      : unsaved() ? 'Save your edits first, so that what you approve is what you commit.' : '';
  $('approve-go').textContent = `Approve ${many(n, 'movement')}`;
  $('approve-go').disabled = !!why;
  $('approve-why').textContent = why || 'Writes their new versions to motion_guard/baseline/, under your name. Commit them together with your edits.'
    + (limits ? ` ${many(limits, 'of them breaks', 'of them break')} a limit and will be listed as a known fault, unless you also change the limit in motion_guard/requirements.md.` : '');
}

async function approve(e) {
  e.preventDefault();
  const by = $('approve-by').value.trim(), ids = [...meant];
  try { localStorage.setItem('approve-by', by); } catch { /* It is asked again next time. */ }
  $('approve-go').disabled = true;
  try {
    adopt(await call('/api/check/approve', [by, $('approve-note').value.trim(), ids.join(' ')].join('\n')));
  } catch (err) {
    showApprove();
    return notice(`Not approved: ${err.message}`);
  }
  $('approve-note').value = '';
  await startCheck();
  notice(`Approved by ${by}: ${ids.join(', ')}. Commit motion_guard/baseline/ together with your edits.`);
}

function wireCheck() {
  $('show-check').onclick = () => openCheck(true);
  $('back').onclick = () => openCheck(false);
  $('check-again').onclick = startCheck;
  $('check-stop').onclick = async () => { check = await call('/api/check/stop', ''); showCheck(); };
  $('approve').onsubmit = approve;
  try { $('approve-by').value = localStorage.getItem('approve-by') || ''; } catch { /* Asked each time. */ }
  poll();
}
