// Copyright 2026 3VN Systems
// SPDX-License-Identifier: Apache-2.0
// The chess app's page: setup, play, records. Everything it shows comes from
// /api/state (polled) and the records the arm wrote; every button posts to the
// app, which runs chess_mover and passes its questions here.
'use strict';

const $ = (sel, root = document) => root.querySelector(sel);
const el = (tag, attrs = {}, ...kids) => {
  const node = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (v === null || v === undefined || v === false) continue;
    if (k === 'class') node.className = v;
    else if (k === 'text') node.textContent = v;
    else if (k.startsWith('on')) node.addEventListener(k.slice(2), v);
    else node.setAttribute(k, v === true ? '' : v);
  }
  for (const kid of kids.flat()) {
    if (kid === null || kid === undefined || kid === false) continue;
    node.append(kid instanceof Node ? kid : document.createTextNode(String(kid)));
  }
  return node;
};

const GLYPH = { k: '♚', q: '♛', r: '♜', b: '♝', n: '♞', p: '♟' };
const NAME = { k: 'king', q: 'queen', r: 'rook', b: 'bishop', n: 'knight', p: 'pawn' };
const FILES = 'abcdefgh';

const ui = {
  view: 'setup', state: null, setup: null, step: null, records: null, picked: null,
  wasBusy: false, lastSetupFetch: 0, error: null, editingPieces: false, cameraOn: false,
};

// ------------------------------------------------------------------ talking to the app

async function get(path) {
  const r = await fetch(path, { cache: 'no-store' });
  if (!r.ok) throw new Error((await r.json().catch(() => ({}))).error || r.statusText);
  return r.json();
}

async function post(path, body = {}) {
  const r = await fetch(path, {
    method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Chess-App': '1' },
    body: JSON.stringify(body),
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.error || r.statusText);
  return data;
}

async function act(path, body, after) {
  try {
    const out = await post(path, body);
    ui.error = null;
    if (after) after(out);
    await refresh();
    if (ui.view === 'setup') await loadSetup(true);
    return out;
  } catch (err) {
    say(err.message);
    return null;
  }
}

function say(text) {
  ui.error = text;
  let box = $('#toast');
  if (!box) { box = el('div', { id: 'toast', class: 'toast' }); document.body.append(box); }
  box.textContent = text;
  box.hidden = !text;
  clearTimeout(say.t);
  if (text) say.t = setTimeout(() => { box.hidden = true; }, 9000);
}

// ------------------------------------------------------------------ the bar: arm, camera, run, Stop, Rest

function renderBar(s) {
  $('#fake-banner').hidden = s.mode !== 'fake';
  const arm = Object.assign({}, s.arm || {});
  if (s.busy && s.job) {
    // While a run holds the arm: its torque as the run's own words last said it.
    const out = s.job.output || [];
    const on = out.map((l) => /torque on, holding/.test(l)).lastIndexOf(true);
    const off = out.map((l) => /^\s*torque off/.test(l)).lastIndexOf(true);
    arm.state = on > off ? 'holding' : arm.state;
    arm.by = s.job.title;
  }
  const armWords = {
    'held upright': 'holding itself upright', holding: 'holding (motors on)', limp: 'limp',
    unknown: 'not known yet',
  }[arm.state] || arm.state;
  chip('#chip-arm', arm.port ? armWords : (arm.ports && arm.ports.length > 1 ? 'several serial devices' : 'servo board not found'),
    arm.port ? (arm.state === 'limp' ? 'ok' : arm.state === 'unknown' ? 'idle' : 'warn') : 'bad',
    arm.port ? `${arm.port}${arm.since ? ` · since ${arm.since.slice(11, 16)} (${arm.by})` : ''}` : 'Plug the arm\'s USB cable into this Mac and switch its power on.');
  const c = s.camera || {};
  const busyCam = s.busy && ['board', 'look', 'move', 'first_look'].includes(s.job && s.job.name);
  chip('#chip-camera', busyCam ? `${c.wrist} · in use by the run` : c.open ? `${c.number} · live` : `${c.wrist} · closed`,
    busyCam || c.open ? 'ok' : 'idle', c.error || `wrist camera number ${c.wrist}`);
  const job = s.job;
  let runText = 'nothing running', runTone = 'idle';
  if (s.busy) { runText = job.question ? `${job.title}: waiting for you` : job.title; runTone = job.question ? 'warn' : 'ok'; }
  else if (s.last) { runText = s.last.ok ? `${s.last.title}: done` : `${s.last.title}: did not finish`; runTone = s.last.ok ? 'idle' : 'bad'; }
  chip('#chip-run', runText, runTone, runText);
  $('#btn-stop').disabled = !s.busy;
  $('#btn-rest').textContent = s.busy ? 'Rest (stops first)' : 'Rest';
}

function chip(sel, value, tone, title) {
  const node = $(sel);
  $('.value', node).textContent = value;
  node.dataset.tone = tone;
  node.title = title || value;
}

// ------------------------------------------------------------------ the arm's questions

const NOTES = {
  go: 'Hand on the power switch. The arm moves at most 0.5 rad/s; keep the space around it clear.',
  release: 'Hold the arm up with one hand first: limp, it falls, and the jaw lets go of anything in it.',
  step: 'The next phase of the move. Stop here leaves the arm holding where it is.',
  confirm: '',
  measure: 'No click in the picture window: type what a ruler says, or skip.',
};

function renderQuestion(s) {
  const job = s.job;
  const q = s.busy && job && job.question;
  const box = $('#question');
  box.hidden = !q;
  if (!q) { box.dataset.id = ''; return; }
  if (box.dataset.id === String(q.id)) return;
  box.dataset.id = String(q.id);
  box.dataset.kind = q.kind;
  $('#q-run').textContent = job.title;
  $('#q-text').textContent = q.text;
  $('#q-note').textContent = NOTES[q.kind] || '';
  const buttons = $('#q-buttons');
  buttons.replaceChildren();
  const form = $('#q-form');
  form.hidden = !!q.buttons;
  if (q.buttons) {
    for (const b of q.buttons) {
      buttons.append(el('button', { class: b.style, onclick: () => answer(b.answer, q.id) }, b.label));
    }
  } else {
    $('#q-input').value = '';
    setTimeout(() => $('#q-input').focus(), 0);
  }
}

function answer(text, id) {
  $('#question').hidden = true;
  act('/api/answer', { text, id });
}

$('#q-form').addEventListener('submit', (e) => {
  e.preventDefault();
  answer($('#q-input').value, Number($('#question').dataset.id));
});
$('#q-skip').addEventListener('click', () => answer('', Number($('#question').dataset.id)));
$('#btn-stop').addEventListener('click', () => act('/api/stop'));
$('#btn-rest').addEventListener('click', () => act('/api/rest'));

// ------------------------------------------------------------------ the run's progress

function renderRun(s) {
  const panel = $('#run-panel');
  const job = s.job;
  if (!job) { panel.hidden = true; return; }
  panel.hidden = false;
  $('#run-title').textContent = job.title;
  $('#run-state').textContent = s.busy ? (job.question ? 'waiting for you' : 'running') :
    (s.last && s.last.ok ? 'done' : 'ended');
  $('#run-state').dataset.tone = s.busy ? 'ok' : (s.last && s.last.ok ? 'idle' : 'bad');
  const res = $('#run-result');
  res.replaceChildren();
  if (!s.busy && s.last && s.last.name === job.name) {
    if (s.last.problem) res.append(el('p', { class: 'problem' }, s.last.problem));
    else res.append(el('p', { class: 'fine' }, 'Finished.'));
  }
  const showAll = $('#show-output').checked;
  const lines = showAll || !(job.log && job.log.length) ? job.output : job.log;
  const pre = $('#run-log');
  const atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 20;
  const text = (lines || []).join('\n');
  if (pre.textContent !== text) {
    pre.textContent = text;
    if (atEnd) pre.scrollTop = pre.scrollHeight;
  }
}

// ------------------------------------------------------------------ a board drawn

// The squares from the seat of the side `bottom` (w: rank 1 at the bottom). The arm's
// edge from where white sits, seen from the arm: far puts the arm behind black.
function armEdge(whiteSits, bottom) {
  const fromWhite = { far: 'top', near: 'bottom', left: 'right', right: 'left' }[whiteSits] || 'top';
  if (bottom === 'w') return fromWhite;
  return { top: 'bottom', bottom: 'top', left: 'right', right: 'left' }[fromWhite];
}

function drawBoard({ board, bottom = 'w', refused = [], last = null, picked = null, targets = [],
  onSquare = null, whiteSits = 'far', small = false, tilt = null, check = null }) {
  const grid = el('div', { class: `board${small ? ' small' : ''}` });
  const ranks = bottom === 'w' ? [7, 6, 5, 4, 3, 2, 1, 0] : [0, 1, 2, 3, 4, 5, 6, 7];
  const files = bottom === 'w' ? [0, 1, 2, 3, 4, 5, 6, 7] : [7, 6, 5, 4, 3, 2, 1, 0];
  const refusedSet = new Set(refused);
  const lastSet = new Set(last ? [last.slice(0, 2), last.slice(2, 4)] : []);
  for (const r of ranks) {
    for (const f of files) {
      const name = FILES[f] + (r + 1);
      const piece = board[name];
      const sq = el('div', {
        class: ['sq', (f + r) % 2 === 0 ? 'dark' : 'light', refusedSet.has(name) && 'refused',
          lastSet.has(name) && 'last', picked === name && 'picked', targets.includes(name) && 'target',
          check === name && 'check', onSquare && 'clickable'].filter(Boolean).join(' '),
        'data-square': name,
        title: refusedSet.has(name) ? `${name}: out of the arm's reach` : name,
        onclick: onSquare ? () => onSquare(name) : null,
      });
      if (piece) {
        sq.append(el('span', { class: `piece ${piece === piece.toUpperCase() ? 'white' : 'black'}`,
          title: `${piece === piece.toUpperCase() ? 'white' : 'black'} ${NAME[piece.toLowerCase()]} on ${name}` },
        GLYPH[piece.toLowerCase()]));
      } else if (tilt && tilt[name] !== undefined && tilt[name] !== null && tilt[name] !== 'x') {
        sq.append(el('span', { class: `tilt${typeof tilt[name] === 'number' ? '' : ' why'}` },
          typeof tilt[name] === 'number' ? `${tilt[name]}°` : tilt[name]));
      }
      if (f === files[0]) sq.append(el('span', { class: 'coord rank' }, r + 1));
      if (r === ranks[7]) sq.append(el('span', { class: 'coord file' }, FILES[f]));
      grid.append(sq);
    }
  }
  const edge = armEdge(whiteSits, bottom);
  return el('div', { class: `board-frame arm-${edge}${small ? ' small' : ''}` },
    el('div', { class: 'arm-tag' }, 'the arm'), grid);
}

// ------------------------------------------------------------------ setup

const STEP_ICON = { done: '✓', todo: '', warn: '!', fail: '✕' };

async function loadSetup(force = false) {
  if (!force && Date.now() - ui.lastSetupFetch < 4000) return;
  ui.lastSetupFetch = Date.now();
  try {
    const data = await get('/api/setup');
    const s = ui.state || {};
    // Drawn again only when something it shows changed: a new <img> would restart the live picture.
    const sig = JSON.stringify([data, s.busy, s.camera && s.camera.open, s.settings && s.settings.kinds]);
    ui.setup = data;
    if (sig === ui.setupSig && !force) return;
    ui.setupSig = sig;
    renderSetup();
  } catch (err) { say(err.message); }
}

function renderSetup() {
  const data = ui.setup;
  if (!data) return;
  const list = $('#steps');
  list.replaceChildren();
  if (!ui.step) {
    const firstOpen = data.steps.find((s) => s.state !== 'done');
    ui.step = (firstOpen || data.steps[0]).id;
  }
  data.steps.forEach((s, i) => {
    list.append(el('li', {
      class: `step ${s.state}${ui.step === s.id ? ' current' : ''}`,
      onclick: () => { ui.step = s.id; ui.editingPieces = false; renderSetup(); },
    }, el('span', { class: 'num' }, STEP_ICON[s.state] || String(i + 1)),
    el('span', { class: 'step-text' }, el('strong', {}, s.title), el('small', {}, s.summary))));
  });
  const step = data.steps.find((s) => s.id === ui.step);
  const detail = $('#step-detail');
  if (ui.editingPieces && step.id === 'pieces' && detail.querySelector('textarea')) return;
  const parts = (STEP_VIEW[step.id] || (() => []))(step, data);
  detail.replaceChildren(...parts.flat(2).filter((p) => p !== null && p !== undefined && p !== false));
}

function busy() { return ui.state && ui.state.busy; }

function runButton(label, kind, extra = {}, cls = 'primary') {
  return el('button', { class: cls, disabled: busy(), onclick: () => act('/api/run', { kind, ...extra }) }, label);
}

function stateLine(step) {
  return el('p', { class: `state-line ${step.state}` }, step.summary);
}

function shotGrid(shots, label, cls = '') {
  if (!shots || !shots.length) return null;
  return el('div', {}, el('h4', {}, label), el('div', { class: `shots ${cls}` },
    shots.map((s, i) => el('figure', {},
      s.url ? el('a', { href: s.url, target: '_blank' }, el('img', { src: s.url, alt: s.image, loading: 'lazy' }))
        : el('div', { class: 'missing' }, 'picture not on this computer'),
      el('figcaption', {}, `${cls === 'left-out' ? 'left out · ' : ''}${(s.image || '').split('/').pop() || `shot ${i}`}`)))));
}

const STEP_VIEW = {
  camera(step) {
    const s = ui.state || {};
    const cam = s.camera || {};
    const choose = el('select', { id: 'cam-number' },
      ['0', '1', '2', '3'].map((n) => el('option', { value: n, selected: String(step.number) === n }, `camera ${n}`)));
    const live = cam.open
      ? el('img', { class: 'live', src: `/api/camera/stream?t=${Date.now()}`, alt: 'the wrist camera, live' })
      : el('div', { class: 'live placeholder' }, cam.blocked || 'The camera is closed.');
    const check = step.check;
    return [
      el('h2', {}, '1 · Camera check'),
      el('p', {}, 'The wrist camera on the arm\'s jaw sees the board. Open it here to check its picture: the board, '
        + 'or your hand under the jaw, should come into view. On this Mac the wrist camera is number 0; '
        + 'number 1 is the FaceTime camera.'),
      stateLine(step),
      el('div', { class: 'row' }, choose,
        el('button', { class: 'primary', disabled: busy(),
          onclick: () => act('/api/camera/open', { number: $('#cam-number').value }, (out) => {
            if (!out.ok) say(out.error);
          }) }, cam.open ? 'Open again' : 'Open the camera'),
        cam.open ? el('button', { class: 'quiet', onclick: () => act('/api/camera/close') }, 'Close it') : null),
      live,
      check && check.ok ? el('p', { class: 'muted' }, `Camera ${check.number}: ${check.size}, checked ${check.at.replace('T', ' ')}. `
        + (step.board_camera !== null && step.board_camera !== undefined && String(step.board_camera) !== String(check.number)
          ? `The board was measured with camera ${step.board_camera}: moves will use ${check.number} now.` : '')) : null,
      step.names && step.names.length ? el('p', { class: 'muted' }, `Cameras this Mac lists: ${step.names.join(', ')}.`) : null,
    ];
  },

  board(step) {
    const rec = step.record;
    const white = el('select', { id: 'white-sits' }, ['far', 'near', 'left', 'right'].map((w) =>
      el('option', { value: w, selected: (ui.setup.steps[0].white_sits || 'far') === w }, `white sits ${w}`)));
    return [
      el('h2', {}, '2 · Measure the board'),
      el('ol', { class: 'howto' },
        el('li', {}, 'Take every piece off the board.'),
        el('li', {}, 'The arm must be limp (motors off). If it holds itself up, press Rest and let it down into your hand.'),
        el('li', {}, 'Press Measure. A window opens on the Mac with the camera\'s live view.'),
        el('li', {}, 'Hold the arm about 30 cm above the board\'s middle, the camera looking down, so it sees the WHOLE board. '
          + 'Hold it still: each still moment with all 49 inner corners in view is one shot. Move a little between shots.'),
        el('li', {}, 'Say which side white sits on, seen from the arm looking out over the board.')),
      stateLine(step),
      el('div', { class: 'row' }, white, runButton('Measure', 'board', {}, 'primary'),
        el('span', { class: 'muted' }, 'or press Q in the camera window to stop')),
      rec ? el('dl', { class: 'facts' },
        fact('Measured', rec.when), fact('White sits', rec.white_sits), fact('Camera', rec.camera),
        fact('Known to', `about ${rec.known_to_mm} mm`), fact('Each shot from the mean', rec.apart_mm ? `${rec.apart_mm.join(', ')} mm` : '–'),
        fact('Tilt', `${rec.tilt_deg}°`), fact('a1', rec.a1_dark === false ? 'LIGHT: wrong side?' : 'dark, as it should be'),
        fact('Middle', `${rec.centre_mm[0]} mm out, ${rec.centre_mm[1]} mm across, from the arm's base`)) : null,
      rec ? shotGrid(rec.shots, 'The shots used') : null,
      rec ? shotGrid(rec.left_out, 'Shots left out (their grid of corners came out a square off)', 'left-out') : null,
      step.rejected ? el('div', { class: 'rejected' },
        el('h4', {}, `The try at ${step.rejected.when} was not used`),
        el('p', { class: 'problem' }, step.rejected.why.join('; ')),
        shotGrid(step.rejected.shots, 'Its shots')) : null,
    ];
  },

  reach(step, data) {
    const rec = step.record;
    return [
      el('h2', {}, '3 · Reach map'),
      el('p', {}, 'For every square, a grip is planned at the lowest and the highest grip of the pieces, the jaw leaning up to 30°. '
        + 'Squares it cannot work are refused: the arm will not be asked to move a piece there. Nothing moves; it takes a few minutes.'),
      stateLine(step),
      el('div', { class: 'row' }, runButton(rec ? 'Work it out again' : 'Work out the reach map', 'reach')),
      rec ? el('div', { class: 'split' },
        drawBoard({ board: {}, refused: step.refused, tilt: rec.tilt, small: true,
          bottom: data.game.arm_side === 'b' ? 'w' : 'b', whiteSits: data.game.white_sits }),
        el('div', {},
          el('p', {}, 'Hatched: refused, the arm is not asked to work there. The number on a square is how far the jaw '
            + 'leans from straight down there; N marks a square refused only because a knight could not be gripped on it '
            + '(the mover then refuses every piece there).'),
          el('dl', { class: 'facts' }, fact('Made', rec.when), fact('For the board', rec.board || '–'),
            fact('Captured pieces go to', rec.capture_spot_mm ? `x ${rec.capture_spot_mm[0]}, y ${rec.capture_spot_mm[1]} mm` : 'nowhere in reach')))) : null,
    ];
  },

  pieces(step) {
    const view = [el('h2', {}, '4 · Piece sizes'),
      el('p', {}, `Each piece type's sizes, in mm, from ${step.file}. The arm plans every grip from them: where the jaws close, `
        + 'how wide the piece is there, and what its neighbours leave room for.'), stateLine(step)];
    if (ui.editingPieces) {
      const area = el('textarea', { id: 'pieces-text', spellcheck: 'false' });
      area.value = step.text || '';
      const problem = el('p', { class: 'problem', id: 'pieces-problem', hidden: true });
      view.push(area, problem, el('div', { class: 'row' },
        el('button', { class: 'primary', onclick: async () => {
          try {
            await post('/api/pieces', { text: $('#pieces-text').value });
            ui.editingPieces = false;
            say('Saved. If the sizes changed, run the reach map again.');
            await loadSetup(true);
          } catch (err) { problem.hidden = false; problem.textContent = err.message; }
        } }, 'Save'),
        el('button', { class: 'quiet', onclick: () => { ui.editingPieces = false; renderSetup(); } }, 'Cancel')));
      return view;
    }
    const cols = [['piece', 'Piece'], ['height_mm', 'Height'], ['base_mm', 'Base'], ['base_height_mm', 'Base tall'],
      ['body_mm', 'Body'], ['grip_height_mm', 'Grip at'], ['grip_width_mm', 'Grip width'], ['close_along', 'Jaws close along']];
    view.push(el('table', { class: 'sizes' },
      el('thead', {}, el('tr', {}, cols.map(([, t]) => el('th', {}, t)))),
      el('tbody', {}, (step.table || []).map((row) => el('tr', {}, cols.map(([k]) => el('td', {}, row[k] ?? '–')))))),
    el('p', { class: 'muted' }, `Board ${step.board_thickness_mm ?? '?'} mm thick.`),
    el('button', { class: 'quiet', disabled: busy(), onclick: () => { ui.editingPieces = true; renderSetup(); } }, 'Edit the file'));
    return view;
  },

  place(step, data) {
    const s = ui.state || {};
    const kinds = (s.settings && s.settings.kinds) || [];
    return [
      el('h2', {}, '5 · Place the pieces'),
      el('p', {}, 'Set the pieces up on the real board as shown, from your seat. The game uses only the pieces the arm handles today; '
        + 'change that under Play, Game settings.'),
      stateLine(step),
      ...step.warnings.map((w) => el('p', { class: 'warn-line' }, w)),
      el('div', { class: 'split' },
        drawBoard({ board: data.game.board, refused: data.game.refused, small: true,
          bottom: data.game.arm_side === 'b' ? 'w' : 'b', whiteSits: data.game.white_sits }),
        el('div', {},
          el('dl', { class: 'facts' }, fact('Pieces in the game', kinds.map((k) => NAME[k] + 's').join(', ')),
            fact('The arm plays', data.game.arm_side === 'b' ? 'black' : 'white'),
            fact('White sits', `${data.game.white_sits} side, seen from the arm`)),
          el('p', { class: 'muted' }, 'FEN: ', el('code', {}, data.game.fen)))),
    ];
  },

  look(step, data) {
    const last = step.last;
    return [
      el('h2', {}, '6 · First look'),
      el('p', {}, 'With the pieces set up, the arm comes up out of its rest to where the wrist camera sees the whole board, '
        + 'finds it, and goes to its upright rest, where it holds itself. It moves no piece. This first look is what later '
        + 'moves are compared with: each move looks again first, in case the board was nudged.'),
      stateLine(step),
      el('div', { class: 'row' }, runButton(step.state === 'done' ? 'Look again' : 'Look at the board', 'first_look')),
      last ? el('div', { class: 'split wide' },
        last.url ? el('a', { href: last.url, target: '_blank' }, el('img', { class: 'picture', src: last.url, alt: 'what the camera saw' }))
          : el('div', { class: 'picture placeholder' }, 'no picture'),
        el('dl', { class: 'facts' }, fact('When', last.when), fact('Outcome', last.outcome || '–'),
          fact('Found', last.how || '–'), fact('Corners', last.corners ?? '–'),
          fact('Fit', last.rms_mm !== undefined ? `${last.rms_mm} mm rms` : '–'),
          fact('Since it was measured', last.since_measured_mm !== undefined ? `${last.since_measured_mm} mm` : '–'),
          fact('The arm took', last.cycle_s !== undefined ? `${last.cycle_s} s` : '–'))) : null,
      el('p', { class: 'muted' }, 'Then: ', el('a', { href: '#play' }, 'play')),
    ];
  },
};

function fact(term, value) {
  return [el('dt', {}, term), el('dd', {}, value === null || value === undefined ? '–' : String(value))];
}

// ------------------------------------------------------------------ records

async function loadRecords() {
  try {
    ui.records = await get('/api/records');
    renderRecords();
  } catch (err) { say(err.message); }
}

function tile(label, value, note) {
  return el('div', { class: 'tile' }, el('span', { class: 'tile-value' }, value), el('span', { class: 'tile-label' }, label),
    note ? el('span', { class: 'tile-note' }, note) : null);
}

function renderRecords() {
  const data = ui.records;
  if (!data) return;
  const sm = data.summary;
  $('#records-summary').replaceChildren(
    tile('moves asked of the arm', sm.tried, `${sm.records - sm.tried} more planned only`),
    tile('made', sm.done, sm.tried ? `${Math.round((100 * sm.done) / sm.tried)}% of those asked` : ''),
    tile('seconds a move, on average', sm.cycle_s_mean ?? '–', sm.cycle_s_best ? `best ${sm.cycle_s_best} s` : ''),
    tile('mm from the square\'s centre, on average', sm.landing_mm_mean ?? '–',
      sm.landings ? `worst ${sm.landing_mm_worst} mm of ${sm.landings} measured; under ${sm.landing_mm_needed} mm needed beside other pieces` : 'no landing measured yet'),
  );
  const body = $('#records-body');
  body.replaceChildren();
  for (const t of data.trials) {
    const landing = t.landed.length ? t.landed.map((l) => `${l.off_centre_mm ?? '?'} mm`).join(', ') : '–';
    const detail = el('tr', { class: 'detail-row', hidden: true }, el('td', { colspan: 6 }, recordDetail(t)));
    body.append(el('tr', { class: t.done ? 'done' : t.planned_only ? 'planned' : 'stopped' },
      el('td', {}, t.when || ''), el('td', {}, el('code', {}, t.move || '')),
      el('td', {}, t.outcome_words), el('td', {}, t.cycle_s ? `${t.cycle_s} s` : t.stopped_after_s ? `stopped after ${t.stopped_after_s} s` : '–'),
      el('td', {}, landing),
      el('td', {}, el('button', { class: 'tiny quiet', onclick: (e) => {
        detail.hidden = !detail.hidden; e.target.textContent = detail.hidden ? 'Details' : 'Hide';
      } }, 'Details'))), detail);
  }
  if (!data.trials.length) body.append(el('tr', {}, el('td', { colspan: 6, class: 'muted' }, 'No moves recorded yet.')));
}

function recordDetail(t) {
  return el('div', { class: 'record-detail' },
    el('div', {},
      el('h4', {}, t.replanned ? 'The plan (made again from the look)' : 'The plan'),
      t.plan.length ? el('ul', {}, t.plan.map((p) => el('li', {},
        `${p.piece} ${p.from} → ${p.to}: jaw ${p.pick_tilt_deg}° from straight down, closing ${p.line}; `
        + `nothing nearer than ${p.clear_mm === null ? 'any piece' : `${p.clear_mm} mm`}`))) : el('p', { class: 'muted' }, 'no plan kept'),
      t.steps.length ? el('h4', {}, 'What happened') : null,
      t.steps.length ? el('ul', {}, t.steps.map((s) => el('li', {},
        `${s.piece} ${s.from} → ${s.to}: the jaw stopped at ${s.jaw_closed_deg ?? '?'}° (the piece's width says ${s.jaw_expected_deg ?? '?'}°)`
        + `${s.hold_load !== null && s.hold_load !== undefined ? `, held at ${Math.round(100 * s.hold_load)}% of the jaw's strength` : ''}`
        + `${s.placed ? '; put down' : '; not put down'}`))) : null,
      el('p', {}, el('strong', {}, 'Outcome: '), t.outcome || 'planned only'),
      t.note ? el('p', { class: 'muted' }, t.note) : null,
      el('p', { class: 'muted' }, `Record: ${t.path}; board ${t.board}`)),
    el('div', { class: 'pictures' },
      t.look ? el('figure', {}, t.look.url ? el('img', { src: t.look.url, alt: 'the look before the move', loading: 'lazy' }) : null,
        el('figcaption', {}, `The look: ${t.look.how || ''}${t.look.first ? ' (the first: the reference)' : `, the board ${t.look.moved_mm} mm from the last look`}`)) : null,
      ...t.landed.map((l) => el('figure', {}, l.url ? el('img', { src: l.url, alt: `landing on ${l.square}`, loading: 'lazy' }) : null,
        el('figcaption', {}, `Landed on ${l.square}: ${l.off_centre_mm} mm from the centre`
          + `${l.offset_mm ? ` (${l.offset_mm.files > 0 ? '+' : ''}${l.offset_mm.files} toward h, ${l.offset_mm.ranks > 0 ? '+' : ''}${l.offset_mm.ranks} toward 8)` : ''}; ${l.by || ''}`)))));
}

// ------------------------------------------------------------------ play

function renderPlay() {
  const s = ui.state;
  if (!s) return;
  const g = s.game;
  $('#board-wrap').replaceChildren(drawBoard({ board: g.board, refused: g.refused, last: g.last_move,
    bottom: g.human_side, whiteSits: g.white_sits }));
  $('#fen').textContent = g.fen;
}

// ------------------------------------------------------------------ the loop

function showView() {
  const view = (location.hash || '#setup').slice(1);
  ui.view = ['setup', 'play', 'records'].includes(view) ? view : 'setup';
  for (const v of ['setup', 'play', 'records']) $(`#view-${v}`).hidden = v !== ui.view;
  document.querySelectorAll('nav a').forEach((a) => a.classList.toggle('active', a.dataset.view === ui.view));
  if (ui.view === 'setup') loadSetup(true);
  if (ui.view === 'records') loadRecords();
  if (ui.view === 'play') renderPlay();
}

async function refresh() {
  let s;
  try { s = await get('/api/state'); } catch (err) { chip('#chip-run', 'the app is not answering', 'bad'); return; }
  const ended = ui.wasBusy && !s.busy;
  const cameraChanged = ui.state && ui.state.camera && s.camera.open !== ui.state.camera.open;
  ui.state = s;
  ui.wasBusy = s.busy;
  renderBar(s);
  renderQuestion(s);
  renderRun(s);
  if (ui.view === 'setup') {
    if (ended || cameraChanged) await loadSetup(true); else loadSetup();
  }
  if (ui.view === 'play') renderPlay();
  if (ui.view === 'records' && ended) loadRecords();
}

window.addEventListener('hashchange', showView);
$('#show-output').addEventListener('change', () => ui.state && renderRun(ui.state));
showView();
refresh();
setInterval(refresh, 700);
