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
  wasBusy: false, lastSetupFetch: 0, error: null, editingPieces: false, cameraOn: false, stopLost: false,
  waitsSince: 0, closed: false,
  landing: {},                 // the play page's pictures of where pieces landed (renderLandings)
  opened: new Set(),           // the records whose details are open
};

// ------------------------------------------------------------------ talking to the app

// One request at a time for each thing asked: a newer one calls off the one before, which then gives null. The state
// used to be asked for every 0.7 s whether or not the last answer had come: on a busy computer those requests took
// all six of the browser's connections to the app, and Stop waited behind them (2026-12-31).
const asking = {};

// The app said no, and why. Any other error in a request means that nothing was heard from it.
async function refusal(r) {
  const { error } = await r.json().catch(() => ({}));
  return Object.assign(new Error(error || r.statusText), { refused: true });
}

async function get(path) {
  if (asking[path]) asking[path].abort();
  const mine = new AbortController();
  asking[path] = mine;
  try {
    // The header: this is the page that asks, with Stop on it. Without one open, Auto gives no go.
    const r = await fetch(path, { cache: 'no-store', signal: mine.signal, headers: { 'X-Chess-App': '1' } });
    if (!r.ok) throw await refusal(r);
    return await r.json();
  } catch (err) {
    if (mine.signal.aborted) return null;
    throw err;
  } finally {
    if (asking[path] === mine) delete asking[path];
  }
}

async function post(path, body = {}) {
  const r = await fetch(path, {
    method: 'POST',
    // The arm this page shows: the app refuses the button if it is connected to another one by now.
    headers: { 'Content-Type': 'application/json', 'X-Chess-App': '1', ...(ui.state ? { 'X-Chess-Arm': ui.state.mode } : {}) },
    body: JSON.stringify(body),
  });
  if (!r.ok) throw await refusal(r);
  return r.json().catch(() => ({}));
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

// The arms the page can be connected to, by the app's name for each: how the page's title calls them.
const ARMS = { fake: 'Test', lab: 'Lab', real: 'Real arm' };

// The arm drawn in the 3D lab: nothing is real there, and no hand is needed (server.py, LabApp).
const inLab = (s) => Boolean(s) && s.mode === 'lab';

// Which arm the page is connected to, on every view, and the change to another.
function renderConnection(s) {
  const port = s.arm.port;
  const box = $('#connection');
  box.hidden = false;
  box.dataset.mode = s.mode;
  box.title = `Its game and records: ${s.data}`;
  $('#connection-words').textContent = {
    fake: 'Test: a pretend arm and camera. Nothing real moves, and it has its own board, game and records.',
    lab: 'Lab: the arm drawn in the 3D lab makes the moves. Nothing real moves, and it has its own game and records.',
    real: port ? `Real arm on ${port}: what you start here moves it.`
      : 'Real arm chosen, but its servo board was not found: plug in its USB cable and switch its power on.',
  }[s.mode];
  document.title = `${ARMS[s.mode]} · Chess with the arm · 3VN Robotics`;
  // The lab's arm has no setup, no camera and no need to be let down.
  for (const sel of ['nav [data-view="setup"]', '#btn-rest', '#chip-arm', '#chip-camera']) $(sel).hidden = inLab(s);
  if (inLab(s) && ui.view === 'setup') { location.hash = '#play'; showView(); }
  for (const mode of Object.keys(ARMS)) {
    const b = $(`#connect-${mode}`);
    const on = mode === s.mode;
    b.setAttribute('aria-pressed', String(on));
    b.disabled = s.busy && !on;
    b.title = b.disabled ? 'A run is going: wait for it to end, or press Stop, to change the arm' : '';
  }
}

function connect(mode) {
  const s = ui.state;
  if (!s || s.mode === mode) return;
  const ask = mode === 'real'
    ? 'Connect to the real arm? Nothing moves by connecting. After that, the moves and setup steps you start move the real arm: keep clear of it, with its power switch in reach.'
    : s.leaving && `${s.leaving}\n\nChange to another arm anyway?`;
  if (ask && !window.confirm(ask)) return;
  act('/api/connect', { mode, anyway: Boolean(s.leaving) });     // refresh() then loads the page afresh
}

function renderBar(s) {
  renderConnection(s);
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
    'held upright': 'holding itself upright', 'waiting over the board': 'waiting over the board (motors on)', holding: 'holding (motors on)', limp: 'limp',
    unknown: 'not known yet',
  }[arm.state] || arm.state;
  const held = s.game && s.game.held;
  chip('#chip-arm', arm.port ? (held ? `${armWords} · the ${held.piece} in its jaw` : armWords) : (arm.ports && arm.ports.length > 1 ? 'several serial devices' : 'servo board not found'),
    arm.port ? (arm.state === 'limp' ? 'ok' : arm.state === 'unknown' ? 'idle' : 'warn') : 'bad',
    arm.port ? `${arm.port}${arm.since ? ` · since ${arm.since.slice(11, 16)} (${arm.by})` : ''}` : 'Plug the arm\'s USB cable into this Mac and switch its power on.');
  const c = s.camera || {};
  const busyCam = s.busy && ['board', 'look', 'move', 'first_look', 'reset'].includes(s.job && s.job.name);
  chip('#chip-camera', busyCam ? `${c.wrist} · in use by the run` : c.open ? `${c.number} · live` : `${c.wrist} · closed`,
    busyCam || c.open ? 'ok' : 'idle', c.error || `wrist camera number ${c.wrist}`);
  const run = s.busy ? s.job : s.last;
  const [stands, runTone] = runStands(s);
  const runText = !run ? stands : stands === 'running' ? run.title : `${run.title}: ${stands}`;
  chip('#chip-run', runText, runTone, runText);
  $('#btn-stop').disabled = !s.busy;
  const lettingDown = s.busy && s.job.name === 'rest';
  $('#btn-rest').textContent = lettingDown ? 'Letting it down…' : s.busy ? 'Rest (stops first)' : 'Rest';
  $('#btn-rest').disabled = lettingDown;
  renderSilence();
}

const SILENT = 3000;            // ms without an answer, and the page says so

// An app that does not answer for a while (a busy computer), or at all: what the page shows may be old, and a run may
// have begun since, so Stop can be pressed.
function renderSilence() {
  const waits = ui.waitsSince ? Date.now() - ui.waitsSince : 0;
  const words = ui.closed ? 'the app is not answering' : waits > SILENT ? `no answer for ${Math.floor(waits / 1000)} s` : null;
  if (!words) return;
  chip('#chip-run', words, 'bad', 'What this page shows may be out of date. Stop can still be pressed.');
  $('#btn-stop').disabled = false;
}

// How the run stands, in words and a colour: the same in the header and on the run's card.
function runStands(s) {
  if (s.busy && s.job.stopping) return lateStop(s) ? ['did not stop', 'bad'] : ['stopping…', 'warn'];
  if (s.busy) return autoGoes(s) ? ['about to move', 'warn'] : openQuestion(s) ? ['waiting for you', 'warn'] : ['running', 'ok'];
  if (!s.last) return ['nothing running', 'idle'];
  if (s.last.ok) return ['done', 'idle'];
  return s.last.stopped ? ['stopped', 'idle'] : ['did not finish', 'bad'];
}

function chip(sel, value, tone, title) {
  const node = $(sel);
  $('.value', node).textContent = value;
  node.dataset.tone = tone;
  node.title = title || value;
}

// ------------------------------------------------------------------ a Stop that did not work

// What to do, and why. The first three by where the run stands (jobs.py, Job._stopping).
const NOT_STOPPED = {
  moving: ['Switch the arm\'s power off now.',
    'Stop was pressed and the run goes on: the arm may still be moving. Without power it goes limp and drops, so keep your hands out from under it.'],
  waiting: ['Answer the question below: that stops it.',
    'The run did not take the Stop, and waits there. If the arm moves again after your answer, switch its power off.'],
  still: ['This run goes on, but it does not move the arm.',
    'Leave the arm\'s power as it is. If the run does not end soon, close the app (Ctrl-C in its Terminal window) and start it again.'],
  lost: ['If the arm is moving, switch its power off now.',
    'The app did not answer, so Stop may not have reached it: press it again. Without power the arm goes limp and drops, so keep your hands out from under it.'],
  lab: ['The arm in the lab did not stop.',
    'Nothing real moves. Press Stop again, or wait for the move to end.'],
};

// Where a run stands that has not taken its Stop in time, or null.
function lateStop(s) {
  const stands = s && s.busy && s.job && s.job.stopping;
  return stands && stands !== 'sent' ? stands : null;
}

function renderNotStopped(s) {
  const missed = lateStop(s) || (ui.stopLost ? 'lost' : null);
  const late = missed && inLab(s) ? 'lab' : missed;
  $('#not-stopped').hidden = !late;
  const [what, why] = late ? NOT_STOPPED[late] || NOT_STOPPED.moving : ['', ''];
  if ($('#ns-what').textContent === what) return;
  $('#ns-what').textContent = what;
  $('#ns-why').textContent = why;
}

// The app by its other name on this computer: to a browser another address, with connections of its own.
const OTHER_NAME = `http://${location.hostname === 'localhost' ? '127.0.0.1' : 'localhost'}:${location.port}`;

// Stop, or Rest during a run. A browser opens at most six connections to one address, for all its tabs together, and
// the lab loading in another tab takes them all. So each press is sent twice, once by the app's other name, where
// nothing else goes; the app counts the two as one. Neither is called off when it is late: it still has to arrive.
// And an app that does not answer must not leave the page looking normal.
async function stop(path) {
  const press = `${Date.now()} ${Math.random()}`;
  const lost = (is) => { ui.stopLost = is; renderNotStopped(ui.state); };
  const late = setTimeout(() => lost(true), SILENT);
  // No header of the app's own here, or the browser would first ask the app for leave to send it.
  const other = fetch(OTHER_NAME + path, { method: 'POST', body: JSON.stringify({ press, arm: ui.state && ui.state.mode }) })
    .then(async (r) => { if (!r.ok) throw await refusal(r); });
  const sent = [post(path, { press }), other];
  // A Rest it refused: the other copy is then answered as if all were well.
  for (const one of sent) one.catch((err) => { if (err.refused) say(err.message); });
  try {
    await Promise.any(sent);
    lost(false);
  } catch (err) {
    lost(true);
  }
  clearTimeout(late);
  refresh();
}

// ------------------------------------------------------------------ the arm's questions

const NOTES = {
  by_hand: 'Look at the real jaw and piece. Each press moves the arm by the step chosen, at most 15 mm in all, and '
    + 'the arm aims its next moves near here by what you change. If the jaw would still hit something, press Stop here.',
  go: 'Hand on the power switch. The arm moves at most 0.5 rad/s; keep the space around it clear.',
  lab_go: 'The drawn arm makes it in the lab, in its own tab. You can give the go there too, and watch it from the start.',
  release: 'Hold the arm up with one hand first: limp, it falls, and the jaw lets go of anything in it.',
  step: 'The next phase of the move. Stop here leaves the arm holding where it is.',
  confirm: '',
  click: 'The ring is as wide as that is there: click again until it lies round it (the arrow keys move it a little), '
    + 'then save. The green lines are the square\'s edges.',
  jaw: 'Measuring the board: the wrist camera is found by the gripper\'s two fingers in its picture, and the white one '
    + 'swings out of view when the jaw is wide open.',
  fingers: 'Measuring the board: hold the arm up where the light reaches the fingers, the jaw nearly closed.',
  white: 'The board\'s shades leave two sides; the pieces were to say which, and did not. Seen from the arm, looking out over the board.',
  landing: 'The click was on another square than the one the move put the piece on.',
};

// The question waiting for you, or null: one answered here is not, though the app may still show it.
function openQuestion(s) {
  const job = s.busy && s.job;
  return job && job.question && ui.answered !== `${job.started}:${job.question.id}` ? job.question : null;
}

// The go that Auto is about to give by itself, or null.
function autoGoes(s) {
  const q = openQuestion(s);
  return q && q.auto_s != null ? q : null;
}

// No question now, but one you wait for, or an answer still on its way: what to expect, said where the buttons
// come. With nothing there, Rest and Stop were pressed again, which called off what they were pressed for.
function comingUp(s) {
  const job = s.busy && s.job;
  if (!job || lateStop(s)) return null;
  if (job.question) return [`Sending your answer: ${ui.answer}`, 'Nothing more to press. It can take a few seconds when this computer is busy.'];
  const said = (words) => (job.output || []).some((l) => l.includes(words));
  if (said('release torque')) return null;
  if (job.stopped && inLab(s)) return ['Stopping', 'The arm and the pieces go back to where they were.'];
  if (job.stopped) return ['Stopping', 'If the arm\'s motors are on, the button that lets it go comes here in a few seconds. Until then the arm holds where it is.'];
  if (job.name !== 'rest') return null;
  return said('Type go') ? ['The arm goes up off the board first', 'The button that lets it go comes here once the arm has stopped.']
    : ['Reaching the arm', 'Its question comes here in a few seconds. The arm stays up until you answer: hold it with one hand.'];
}

function renderQuestion(s) {
  const job = s.job;
  const q = openQuestion(s);
  const box = $('#question');
  const coming = q ? null : comingUp(s);
  const goes = autoGoes(s);
  box.hidden = !q && !coming;
  $('#q-tag').textContent = goes ? 'About to move' : 'The arm asks';
  if (!q) {
    box.dataset.id = '';
    box.dataset.key = '';
    box.dataset.kind = 'coming';
    if (coming) {
      $('#q-run').textContent = job.title;
      [$('#q-text').textContent, $('#q-note').textContent] = coming;
      $('#q-buttons').replaceChildren();
      $('#q-pad').replaceChildren();
      $('#q-form').hidden = true;
    }
    return;
  }
  if (goes) {
    $('#q-text').textContent = `Hands off the board: the arm moves in ${Math.max(1, Math.ceil(q.auto_s))} s`;
  }
  // Each run numbers its questions from 1: the run's start tells two runs' questions apart.
  const key = [job.started, q.id, Boolean(goes), s.auto].join(':');
  if (box.dataset.key === key) return;
  box.dataset.key = key;
  box.dataset.id = String(q.id);
  box.dataset.kind = q.kind;
  $('#q-run').textContent = s.auto && !goes ? `${job.title} · Auto leaves this one to you` : job.title;
  const buttons = $('#q-buttons');
  buttons.replaceChildren();
  if (goes) {
    $('#q-note').textContent = 'Auto is on. If it should not move, press Stop.';
    $('#q-pad').replaceChildren();
    $('#q-form').hidden = true;
    buttons.append(el('button', { class: 'danger', onclick: () => stop('/api/stop') }, 'Stop'));
    return;
  }
  $('#q-text').textContent = q.text;
  $('#q-note').textContent = (NOTES[q.kind] || '').replace(', and the arm aims its next moves near here by what you change',
    (said) => (s.reset ? '' : said)); // the aim reads a game's records only
  const form = $('#q-form');
  form.hidden = !!q.buttons;
  $('#q-pad').replaceChildren(...(q.pad ? handPad(s, q) : q.picture ? clickPicture(q, buttons) : []));
  if (q.buttons) {
    for (const b of q.buttons) {
      buttons.append(el('button', { class: b.style, onclick: () => answer(b.answer, q.id, b.label) }, b.label));
    }
    // Planned, and nothing has moved yet: the go, and before it whether a taken piece's spot is clear.
    if (['move', 'reset'].includes(job.name) && (q.kind === 'go' || q.text.includes('is that spot clear'))) {
      buttons.append(labLink('See the move in the lab first'));
    }
    if (q.kind === 'lab_go') buttons.append(labLink('Go to the lab'));
  } else {
    $('#q-input').value = '';
    setTimeout(() => $('#q-input').focus(), 0);
  }
}

// The 3D lab, always in the same tab: there it plays the move the arm has planned (lab/board.js).
function labLink(words) {
  return el('a', { href: '/lab', target: 'chess-lab', title: 'The planned move in the 3D lab, in its own tab. Nothing real moves' }, words);
}

// The ways to move the arm by hand, laid out as the page's board is: its bottom is your side.
function handPad(s, q) {
  const white = !s.game || s.game.human_side !== 'b';
  const cross = white ? { 8: 'n', h: 'e', a: 'w', 1: 's' } : { 1: 'n', a: 'e', h: 'w', 8: 's' };
  const arrow = { n: '↑', e: '→', w: '←', s: '↓' };
  const words = { up: 'Raise', down: 'Lower' };
  const mm = () => ui.handStep || 1;
  const go = (way) => {
    const label = `${words[way] || `toward ${way}`}, ${mm()} mm`;
    answer(`${way} ${mm()}`, q.id, label);
  };
  const button = (way) => el('button', { class: `quiet way ${cross[way] || ''}`, onclick: () => go(way) },
    cross[way] ? `${arrow[cross[way]]} ${way}` : words[way] || way);
  const on = q.pad.filter((way) => cross[way]);
  const sizes = el('div', { class: 'row tight sizes' }, el('span', { class: 'field' }, 'Step'), [0.5, 1, 2, 5].map((n) => el('label', {},
    el('input', { type: 'radio', name: 'hand-step', checked: mm() === n, onchange: () => { ui.handStep = n; } }), `${n} mm`)));
  return [el('div', { class: 'cross' }, on.map(button)),
    el('div', { class: 'others' }, sizes, el('div', { class: 'row tight' }, q.pad.filter((way) => !cross[way]).map(button)))];
}

// The picture the arm took of a piece from straight above, to click its middle in. Rings go where you click: as wide
// as what you click is there and, dashed, as its foot, where that then is ({ across_px, from_click }, landings.py).
// Another click or the arrow keys put them right. Each time `onPut` is told where, in the picture's own pixels, the
// middle of its first one 0 0, and whether it is only what was `offered`. Nothing is sent from here.
function clickOn(src, rings, onPut, offered = null) {
  const drawn = rings.map((_, i) => el('span', { class: i ? 'ring foot' : 'ring', hidden: true }));
  let at = null;
  const put = (x, y, only = false) => {
    const [w, h] = [img.naturalWidth, img.naturalHeight];
    at = [Math.min(Math.max(x, 0), w - 1), Math.min(Math.max(y, 0), h - 1)];
    rings.forEach(({ across_px: wide, from_click: [[a, b, c], [d, e, f]] }, i) => {
      drawn[i].style.left = `${(100 * (a * at[0] + b * at[1] + c + 0.5)) / w}%`;
      drawn[i].style.top = `${(100 * (d * at[0] + e * at[1] + f + 0.5)) / h}%`;
      drawn[i].style.width = `${(100 * wide) / w}%`;
      drawn[i].hidden = false;
    });
    onPut(at, only);
  };
  const img = el('img', { src, alt: 'the piece, seen from straight above', draggable: 'false',
    onload: () => { if (offered && !at) put(...offered, true); } });
  const step = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] };
  return el('div', { class: 'click-on', tabindex: '0', onclick: (e) => {
    const r = img.getBoundingClientRect();
    if (img.naturalWidth) {
      put(((e.clientX - r.left) / r.width) * img.naturalWidth - 0.5, ((e.clientY - r.top) / r.height) * img.naturalHeight - 0.5);
    }
  }, onkeydown: (e) => {
    if (!step[e.key] || !at) return;
    e.preventDefault();
    put(at[0] + step[e.key][0], at[1] + step[e.key][1]);
  } }, img, drawn);
}

// The same as the arm's own question: nothing is sent before Save.
function clickPicture(q, buttons) {
  let at = null;
  const save = el('button', { class: 'primary', disabled: true, onclick: () => {
    const text = at.map((n) => n.toFixed(1)).join(' ');
    answer(text, q.id, `its middle at ${text}`);
  } }, 'Save: this is its middle');
  buttons.append(save);
  return [clickOn(q.picture, [{ across_px: q.wide, from_click: [[1, 0, 0], [0, 1, 0]] }], (put) => { at = put; save.disabled = false; })];
}

async function answer(text, id, label) {
  const job = ui.state && ui.state.job;
  const mine = job ? `${job.started}:${id}` : null;
  ui.answered = mine;
  ui.answer = label || text || 'skip';
  if (ui.state) drawQuestion(ui.state);
  // Not taken: the question is still open, so its buttons come back.
  if (!await act('/api/answer', { text, id }) && ui.answered === mine) {
    ui.answered = null;
    if (ui.state) drawQuestion(ui.state);
  }
}

function drawQuestion(s) {
  renderBar(s);
  renderQuestion(s);
  if (ui.view === 'play') renderPlay();
}

$('#q-form').addEventListener('submit', (e) => {
  e.preventDefault();
  answer($('#q-input').value, Number($('#question').dataset.id));
});
$('#q-skip').addEventListener('click', () => answer('', Number($('#question').dataset.id)));
$('#btn-stop').addEventListener('click', () => stop('/api/stop'));
$('#btn-rest').addEventListener('click', () => (busy() ? stop('/api/rest') : act('/api/rest')));

// ------------------------------------------------------------------ Auto

// The app presses the arm's buttons for you (jobs.py, Auto): the switch, what it asks of you, and on every view that
// it is on.
function renderAuto(s) {
  $('#auto').checked = s.auto;
  $('#auto-card').dataset.on = String(s.auto);
  $('#chip-auto').hidden = !s.auto;
  $('#auto-words').textContent = inLab(s)
    ? (s.auto ? 'On: the arm makes its moves without waiting for your go. Stop switches Auto off.' : 'Off: the arm waits for your go before each move.')
    : s.auto && s.reset ? 'On: the arm makes one carry after another without asking, except what it cannot judge itself. Keep the board '
      + 'and the table round it clear. Stop or Rest switches Auto off.'
    : s.auto ? 'On: once you click your move, the arm makes its own without asking, except what it cannot judge itself. So move your '
      + 'piece on the board first, take your hand away, then click. Keep the table round the arm clear. Stop or Rest switches Auto off.'
    : `Off: the arm asks before it moves${s.settings.step ? ', and at each step on the way' : ''}.`;
}

$('#auto').addEventListener('change', (e) => act('/api/auto', { on: e.target.checked }));

// ------------------------------------------------------------------ the run's progress

function renderRun(s) {
  const panel = $('#run-panel');
  const job = s.job;
  if (!job) { panel.hidden = true; return; }
  panel.hidden = false;
  $('#run-title').textContent = job.title;
  const outcome = !s.busy && s.last && s.last.name === job.name ? s.last : null;
  const [stands, tone] = s.busy || outcome ? runStands(s) : ['ended', 'idle'];
  $('#run-state').textContent = stands;
  $('#run-state').dataset.tone = tone;
  const res = $('#run-result');
  res.replaceChildren();
  if (outcome) {
    if (outcome.problem) res.append(el('p', { class: outcome.stopped ? 'state-line' : 'problem' }, outcome.problem));
    else res.append(el('p', { class: 'fine' }, 'Finished.'));
  }
  if (inLab(s)) res.append(el('p', { class: 'muted' }, 'The same program moves a real arm, so some of its words are for whoever stands at one.'));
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
  onSquare = null, whiteSits = 'far', small = false, tilt = null, check = null, plan = [], moved = [] }) {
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
          check === name && 'check', plan.includes(name) && 'plan', onSquare && 'clickable'].filter(Boolean).join(' '),
        'data-square': name,
        title: refusedSet.has(name) ? `${name}: out of the arm's reach` : name,
        onclick: onSquare ? () => onSquare(name) : null,
      });
      if (piece) {
        const gone = moved.find((st) => st.from === name);
        sq.append(el('span', { class: `piece ${piece === piece.toUpperCase() ? 'white' : 'black'}${gone ? ' moved' : ''}`,
          title: `${piece === piece.toUpperCase() ? 'white' : 'black'} ${NAME[piece.toLowerCase()]} on ${name}`
            + `${gone ? `: already ${gone.to === 'off the board' ? gone.to : `on ${gone.to}`}` : ''}` },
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
  if (!force && (asking['/api/setup'] || Date.now() - ui.lastSetupFetch < 4000)) return;
  ui.lastSetupFetch = Date.now();
  try {
    const data = await get('/api/setup');
    if (!data) return;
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
  if (!ui.step) {
    const firstOpen = data.steps.find((s) => s.state !== 'done');
    ui.step = (firstOpen || data.steps[0]).id;
  }
  // Buttons, so that the keyboard reaches them; drawn again, the one in focus keeps it.
  const focused = list.contains(document.activeElement) ? document.activeElement.dataset.step : null;
  list.replaceChildren(...data.steps.map((s, i) => el('li', {}, el('button', {
    class: `step ${s.state}${ui.step === s.id ? ' current' : ''}`, 'data-step': s.id,
    'aria-current': ui.step === s.id ? 'step' : null,
    onclick: () => { ui.step = s.id; ui.editingPieces = false; renderSetup(); },
  }, el('span', { class: 'num' }, STEP_ICON[s.state] || String(i + 1)),
  el('span', { class: 'step-text' }, el('strong', {}, s.title), el('small', {}, s.summary))))));
  if (focused) $(`[data-step="${focused}"]`, list).focus({ preventScroll: true });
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
    const chosen = (ui.state && ui.state.settings && ui.state.settings.white_sits) || '';
    const white = el('select', { id: 'white-sits' },
      el('option', { value: '', selected: !chosen }, 'white: found by the pieces'),
      ['far', 'near', 'left', 'right'].map((w) => el('option', { value: w, selected: chosen === w }, `white sits ${w}`)));
    return [
      el('h2', {}, '2 · Measure the board'),
      el('ol', { class: 'howto' },
        el('li', {}, 'Take every piece off the board.'),
        el('li', {}, 'The arm must be limp (motors off). If it holds itself up, press Rest and let it down into your hand.'),
        el('li', {}, 'Press Measure. A window opens on the Mac with the camera\'s live view. Keep the jaw nearly closed: '
          + 'the camera is checked by the gripper\'s fingers in its picture.'),
        el('li', {}, 'Hold the arm about 30 cm above the board\'s middle, the camera looking down, so it sees the WHOLE board. '
          + 'Hold it still: each still moment with all 49 inner corners in view is one shot. Move a little between shots.'),
        el('li', {}, 'Then, unless you said where white sits, set the pieces up as for the game (step 5 shows them) and hold '
          + 'the arm over the board once more: the lighter army is white.')),
      stateLine(step),
      el('div', { class: 'row' }, white,
        el('button', { class: 'primary', disabled: busy(),
          onclick: () => act('/api/run', { kind: 'board', white: $('#white-sits').value || null }) }, 'Measure'),
        el('span', { class: 'muted' }, 'or press Q in the camera window to stop')),
      rec ? el('dl', { class: 'facts' },
        fact('Measured', rec.when), fact('White sits', rec.white_by ? `${rec.white_sits} (${rec.white_by})` : rec.white_sits),
        fact('Camera', rec.camera_by ? `${rec.camera} (found by ${rec.camera_by})` : rec.camera),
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
        + 'finds it, and waits there, holding itself. It moves no piece. This first look is what later '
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
    const all = await get('/api/records');
    if (!all) return;
    ui.records = all;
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
    const landing = [...t.landed.map((l) => `${l.off_centre_mm ?? '?'} mm`), ...(t.steps.some((s) => s.to_click) ? ['not clicked yet'] : [])];
    const open = ui.opened.has(t.file);
    const detail = el('tr', { class: 'detail-row', hidden: !open }, el('td', { colspan: 6 }, recordDetail(t)));
    body.append(el('tr', { class: t.done ? 'done' : t.planned_only ? 'planned' : 'stopped' },
      el('td', {}, t.when || ''), el('td', {}, el('code', {}, t.move || '')),
      el('td', {}, t.outcome_words), el('td', {}, t.cycle_s ? `${t.cycle_s} s` : t.stopped_after_s ? `stopped after ${t.stopped_after_s} s` : '–'),
      el('td', {}, landing.join(', ') || '–'),
      el('td', {}, el('button', { class: 'tiny quiet', onclick: (e) => {
        detail.hidden = !detail.hidden; e.target.textContent = detail.hidden ? 'Details' : 'Hide';
        if (detail.hidden) ui.opened.delete(t.file); else ui.opened.add(t.file);
      } }, open ? 'Hide' : 'Details'))), detail);
  }
  if (!data.trials.length) body.append(el('tr', {}, el('td', { colspan: 6, class: 'muted' }, 'No moves recorded yet.')));
}

function recordDetail(t) {
  return el('div', { class: 'record-detail' },
    el('div', {},
      el('h4', {}, t.replanned ? 'The plan (made again from the look)' : 'The plan'),
      t.plan.length ? el('ul', {}, t.plan.map((p) => el('li', {},
        `${p.piece} ${p.from} → ${p.to}: jaw ${p.pick_tilt_deg}° from straight down, closing ${p.line}; `
        + `nothing nearer than ${p.clear_mm === null ? 'any piece' : `${p.clear_mm} mm`}`
        + (p.place_line && p.place_line !== p.line ? `; put down closing ${p.place_line}` : '')
        + (p.carry_turn_deg === null || p.carry_turn_deg === undefined ? ''
          : `; the wrist turns ${Math.round(p.carry_turn_deg)}° while carrying it`
            + (p.carry_turn_deg > 90 ? ' (more than the 90° the mover now allows)' : ''))))) : el('p', { class: 'muted' }, 'no plan kept'),
      t.steps.length ? el('h4', {}, 'What happened') : null,
      t.steps.length ? el('ul', {}, t.steps.map((s) => el('li', {},
        `${s.piece} ${s.from} → ${s.to}: the jaw stopped at ${s.jaw_closed_deg ?? '?'}° (the piece's width says ${s.jaw_expected_deg ?? '?'}°)`
        + `${s.hold_load !== null && s.hold_load !== undefined ? `, held at ${Math.round(100 * s.hold_load)}% of the jaw's strength` : ''}`
        + `${s.placed ? '; put down' : `; not put down${s.stage ? `: it stopped while ${s.stage}` : ''}`}`
        + `${s.tries > 1 ? ` (went down at it ${s.tries} times)` : ''}`))) : null,
      t.done_before.length ? el('p', { class: 'muted' }, `Went on from a try before it: the piece from ${t.done_before.join(' and ')} was moved already.`) : null,
      el('p', {}, el('strong', {}, 'Outcome: '), t.outcome || 'planned only'),
      t.note ? el('p', { class: 'muted' }, t.note) : null,
      el('p', { class: 'muted' }, `Record: ${t.path}; board ${t.board}`)),
    el('div', { class: 'pictures' },
      t.look ? el('figure', {}, t.look.url ? el('img', { src: t.look.url, alt: 'the look before the move', loading: 'lazy' }) : null,
        el('figcaption', {}, `The look: ${t.look.how || ''}${t.look.first ? ' (the first: the reference)' : `, the board ${t.look.moved_mm} mm from the last look`}`)) : null,
      ...t.landed.map((l) => el('figure', {}, l.url ? el('img', { src: l.url, alt: `landing on ${l.square}`, loading: 'lazy' }) : null,
        el('figcaption', {}, `Landed on ${l.square}: ${l.off_centre_mm} mm from the centre${toward(l)}; ${l.by || ''}`))),
      ...t.steps.filter((s) => s.to_click).map((s) => toClick(s))));
}

// How far off its square's middle a piece landed, and which way.
function toward(l) {
  const signed = (mm) => `${mm > 0 ? '+' : ''}${mm}`;
  return l.offset_mm ? ` (${signed(l.offset_mm.files)} toward h, ${signed(l.offset_mm.ranks)} toward 8)` : '';
}

// In a record: a picture of a piece the arm put down that nobody has clicked yet, asked for when you want it.
function toClick(s) {
  const box = el('div', { class: 'to-click' });
  const begin = async () => {
    try {
      const ld = await get(`/api/landing?picture=${encodeURIComponent(s.to_click)}`);
      if (ld) box.replaceChildren(...landingForm(ld, () => loadRecords()));
    } catch (err) { say(err.message); }
  };
  box.append(el('p', {}, `Where the ${s.piece} landed on ${s.to} is not measured yet: the arm took a picture of it.`),
    el('button', { class: 'quiet', onclick: begin }, 'Click it in the picture'));
  return box;
}

// ------------------------------------------------------------------ where a piece landed

// A picture a move took of a piece it put down (server.py, landing): what to click, the picture, its buttons. You may
// answer it while the arm moves, so nothing here opens a window over the page: Stop stays in reach. `done` is told
// what it came to (null: skipped).
function landingForm(ld, done) {
  let at = null, elsewhere = false;
  const warn = el('p', { class: 'warn-line', hidden: true });
  // As long in each case: the buttons under it must not move as you go from the picture to them.
  const ring = el('span', {}, ld.offer ? `The ring is where its ${ld.offer.by} was found. If that is not its middle, click it. `
    : 'Click it, and a ring shows where. If that is not its middle, click again. ');
  const send = (answer) => act('/api/landing', { picture: ld.picture, ...answer }, ({ landed }) => {
    if (!landed || !landed.on) { done(landed); return; }
    elsewhere = true;
    warn.hidden = false;
    warn.textContent = `That is on ${landed.on}, ${Math.round(landed.off_centre_mm)} mm from the middle of ${ld.square}. `
      + `Is it the ${ld.piece} the arm put down? If not, click that one.`;
    save.textContent = `Yes, that is the ${ld.piece}`;
  });
  const save = el('button', { class: 'primary', disabled: true,
    onclick: () => send({ click: at, ...(elsewhere ? { anyway: true } : {}) }) }, 'Save: this is its middle');
  const onPut = (put, offered) => {
    at = put;
    elsewhere = false;
    warn.hidden = true;
    if (!offered) ring.textContent = 'The ring is where you clicked. If that is not its middle, click again. ';
    save.disabled = false;
    save.textContent = offered ? 'Yes, that is its middle' : 'Save: this is its middle';
  };
  return [
    el('p', {}, el('strong', {}, `The ${ld.piece} on ${ld.square}: click the middle of its ${ld.where}.`),
      ld.piece === 'knight' ? ' Not its head, which leans over one side.' : ''),
    clickOn(ld.url, ld.rings, onPut, ld.offer && ld.offer.at_px),
    el('p', { class: 'muted' }, ring, `The ring is as wide as its ${ld.where}${ld.rings.length > 1 ? ', the dashed one as its foot' : ''}; the arrow keys move `
      + `${ld.rings.length > 1 ? 'them' : 'it'} a little. Green: the edges of ${ld.square}.`),
    warn,
    el('div', { class: 'row' }, save, el('button', { class: 'quiet', onclick: () => send({ skip: true }) }, 'Skip')),
  ];
}

// The pictures of this game's pieces that wait for your click, the newest first. The one shown stays until you have
// answered it, your rings with it: another that comes meanwhile would take its place under your finger.
function renderLandings(s) {
  const card = $('#landing-card');
  const waiting = s.landings || [];
  const now = ui.landing;
  const show = now.again || waiting.find((l) => now.form && l.picture === now.form.of) || waiting[0] || null;
  const sig = JSON.stringify([show && show.picture, Boolean(now.again), waiting.length, now.last]);
  if (now.sig === sig) return;
  now.sig = sig;
  if (!show) now.form = null;
  else if (!now.form || now.form.of !== show.picture) {
    const answered = (landed) => {
      Object.assign(now, { again: null, form: null, last: landed ? { ...landed, of: show } : now.again ? now.last : null });
      ui.state.landings = ui.state.landings.filter((l) => l.picture !== show.picture);     // as the app has it now, and will say
      renderLandings(ui.state);
    };
    now.form = { of: show.picture, nodes: landingForm(show, answered) };
  }
  const { last } = now;
  const more = waiting.filter((l) => l !== show).length;
  card.hidden = !show && !last;
  card.replaceChildren(
    el('h3', {}, 'Where it landed'),
    ...(last ? [el('p', { class: last.off_centre_mm <= 4 ? 'fine' : 'warn-line' },
      `The ${last.of.piece} on ${last.of.square}: ${last.off_centre_mm} mm from the middle${toward(last)}. `,
      now.again ? null : el('button', { class: 'tiny quiet', onclick: () => { now.again = last.of; renderLandings(ui.state); } }, 'Click it again'))] : []),
    ...(show ? now.form.nodes : []),
    ...(more ? [el('p', { class: 'muted' }, `${more} more ${more === 1 ? 'picture waits' : 'pictures wait'} after this one.`)] : []),
  );
}

// ------------------------------------------------------------------ play

const SIDE = { w: 'white', b: 'black' };
const BY = { you: 'you', arm: 'the arm', 'hand (for the arm)': 'by hand, for the arm' };

// The same <img> each time a picture is drawn again: a new one would flicker.
function picture(url, alt, cls = 'picture') {
  ui.imgs = ui.imgs || {};
  if (!ui.imgs[url]) ui.imgs[url] = el('img', { class: cls, src: url, alt });
  return el('a', { href: url, target: '_blank', title: 'open it full size' }, ui.imgs[url]);
}

function cap(text) { return text ? text[0].toUpperCase() + text.slice(1) : text; }

function kingSquare(board, side) {
  const king = side === 'w' ? 'K' : 'k';
  return Object.keys(board).find((sq) => board[sq] === king) || null;
}

function onPlaySquare(square) {
  const s = ui.state;
  const g = s.game;
  if (s.busy || g.status || g.needs) return;
  const mine = (piece) => piece && (piece === piece.toUpperCase() ? 'w' : 'b') === g.turn;
  if (ui.picked) {
    const options = (g.legal[ui.picked] || []).filter((to) => to.slice(0, 2) === square);
    if (options.length > 1) { ui.promo = { from: ui.picked, to: square, options }; renderPlay(true); return; }
    if (options.length === 1) { playMove(ui.picked + options[0]); return; }
    if (square === ui.picked || !mine(g.board[square])) { ui.picked = null; ui.promo = null; renderPlay(true); return; }
  }
  if (mine(g.board[square]) && (g.legal[square] || []).length) { ui.picked = square; ui.promo = null; }
  else if (mine(g.board[square])) say(`The ${NAME[g.board[square].toLowerCase()]} on ${square} has no legal move.`);
  renderPlay(true);
}

function playMove(move) {
  const g = ui.state.game;
  ui.picked = null; ui.promo = null;
  if (g.arm_turn) {
    // Your choice of the arm's move: it makes it if it can.
    ui.choosing = false;
    act('/api/game/arm/set', { move });
  } else {
    act('/api/game/move', { move });
  }
  renderPlay(true);
}

function renderPlay(force = false) {
  const s = ui.state;
  if (!s) return;
  const g = s.game;
  const job = s.job;
  const sig = JSON.stringify([g, s.busy, job && [job.name, job.question && job.question.id, job.stopping, (job.log || []).length,
    (job.output || []).length], s.auto, s.reset, s.job_look, s.last, s.arm, s.landings, ui.landing.last, ui.picked, ui.promo, ui.choosing, ui.answered]);
  if (!force && sig === ui.playSig) return;
  ui.playSig = sig;
  if (!g.arm_turn) ui.choosing = false;

  if (g.needs || s.reset) { ui.choosing = false; ui.picked = null; ui.promo = null; }

  const yourTurn = !g.status && !s.reset && !s.busy && !g.needs && g.turn === g.human_side;
  const pickable = yourTurn || (ui.choosing && g.arm_turn && !s.busy);
  const pending = g.pending && g.pending.uci && g.arm_turn ? g.pending.uci : null;
  $('#board-wrap').replaceChildren(...(s.reset ? [resetBoard(s)] : [drawBoard({
    board: g.board, refused: g.refused, last: g.last_move, bottom: g.human_side, whiteSits: g.white_sits,
    picked: ui.picked, targets: ui.picked ? [...new Set((g.legal[ui.picked] || []).map((t) => t.slice(0, 2)))] : [],
    onSquare: pickable ? onPlaySquare : null, check: g.in_check ? kingSquare(g.board, g.turn) : null,
    plan: pending && !ui.choosing ? [pending.slice(0, 2), pending.slice(2, 4)] : [],
    moved: (g.steps || []).filter((st) => st.done),
  }), ...(ui.promo ? [promoPicker(g)] : [])]));
  $('.fen').hidden = Boolean(s.reset);
  $('#fen').textContent = g.fen;
  renderTurn(s);
  renderLandings(s);
  renderArmCard(s);
  renderMoves(g);
  renderPlaySettings(s);
  $('#btn-undo').disabled = s.busy || !g.moves.length || Boolean(s.reset);
  $('#btn-new').disabled = s.busy || Boolean(s.reset);
  $('#btn-reset').disabled = s.busy || Boolean(s.reset);
}

function promoPicker(g) {
  const white = g.turn === 'w';
  return el('div', { class: 'promo-row' }, el('span', {}, `The pawn on ${ui.promo.to} becomes:`),
    el('div', { class: 'promo' }, ['q', 'r', 'b', 'n'].filter((k) => ui.promo.options.some((o) => o[2] === k)).map((k) =>
      el('button', { class: 'quiet', title: NAME[k], onclick: () => playMove(ui.promo.from + ui.promo.to + k) },
        el('span', { class: `piece ${white ? 'white' : 'black'}` }, GLYPH[k])))),
    el('button', { class: 'tiny quiet', onclick: () => { ui.promo = null; ui.picked = null; renderPlay(true); } }, 'Cancel'));
}

function renderTurn(s) {
  const g = s.game;
  const job = s.job;
  const card = $('#turn-card');
  const parts = [];
  if (s.reset) {
    parts.push(...resetCard(s));
    if (!s.busy && !g.held && s.arm.state === 'holding') parts.push(...leftHolding(s));
    card.replaceChildren(...parts);
    return;
  }
  const you = SIDE[g.human_side];
  if (g.status) {
    const winner = g.status.result === '1-0' ? 'w' : g.status.result === '0-1' ? 'b' : null;
    parts.push(el('p', { class: 'eyebrow' }, 'Game over'),
      el('p', { class: 'big' }, winner ? (winner === g.human_side ? 'You win' : 'The arm wins') : 'A draw'),
      el('p', {}, `${g.status.result}: ${g.status.why}.`),
      el('p', {}, inLab(s) ? 'The arm can put the pieces back where they start.'
        : 'The arm can put the pieces back where they start, those beside the board too. It first works out which ones.'),
      el('div', { class: 'row' }, el('button', { class: 'primary', disabled: s.busy, onclick: startReset }, 'Reset the board'),
        el('button', { class: 'quiet', disabled: s.busy, onclick: newGame }, 'New game')));
    if (s.last && s.last.name === 'reset_plan' && !s.last.ok) {
      parts.push(el('p', { class: s.last.stopped ? 'state-line' : 'problem' }, s.last.problem));
    }
  } else if (s.busy && job && job.name === 'move') {
    parts.push(el('p', { class: 'eyebrow' }, `The arm's move · ${SIDE[g.arm_side]}`),
      el('p', { class: 'big' }, `The arm is making ${(g.pending && g.pending.san) || job.meta.move}`),
      el('p', {}, openQuestion(s) && !autoGoes(s) ? 'It is waiting for you: answer its question at the top of the page.'
        : job.question && !autoGoes(s) ? 'Your answer is on its way to it.'
        : lateStop(s) ? 'Stop did not work: what to do is at the top of the page.'
        : inLab(s) ? labMoves(s)
        : 'Keep your hands clear of the board until it has stopped and it is your turn. Stop (top right) holds it where it is.'));
  } else if (s.busy) {
    parts.push(el('p', { class: 'eyebrow' }, 'Wait'),
      el('p', { class: 'big' }, job.title),
      el('p', {}, 'The game goes on when this run has ended.'));
  } else if (g.needs && !g.held) {
    parts.push(...setupFirst(g));
  } else if (!g.arm_turn) {
    parts.push(el('p', { class: 'eyebrow' }, `Your move · ${you}`),
      el('p', { class: 'big' }, g.in_check ? 'Your move: you are in check' : 'Your move'),
      el('p', {}, ui.picked
        ? `The ${NAME[g.board[ui.picked].toLowerCase()]} on ${ui.picked}: click where it goes (the dots), or click it again to put it back.`
        : inLab(s) ? 'Click it here: the piece, then its square. The arm then works out its answer and makes it in the lab.'
        : 'Make your move on the real board, then click it here: the piece, then its square. The arm then works out its answer and makes it.'));
    if (s.last && s.last.name === 'move' && !s.last.arm_move && s.last.problem) {
      parts.push(el('p', { class: 'problem' }, s.last.problem));
    }
  } else {
    parts.push(...armTurn(s));
  }
  if (!s.busy && !g.status && !g.held && s.arm.state === 'holding') parts.push(...leftHolding(s));
  card.replaceChildren(...parts);
}

// The lab's arm at its move: first it works the way out, then it goes, over there.
function labMoves(s) {
  if (!(s.job.output || []).some((l) => l.includes('torque on, holding'))) return `It works out its way. That takes a few seconds, then it ${s.auto ? 'goes' : 'asks for your go'}.`;
  return ['It moves in the lab. Stop (top right) calls the move off: the arm and the pieces go back to where they were. ',
    labLink('Watch it in the lab')];
}

// Stopped and not let go: the arm holds itself where it stopped, often low over the board. Its next move can
// start from there; not if it said it has to be let down first (its words name Rest), or to measure the board.
function leftHolding(s) {
  const last = s.last || {};
  const must = (s.game.needs && s.game.needs.step === 'board') || /\bRest\b/.test(`${last.problem} ${(last.arm_move || {}).words}`);
  return [el('p', { class: 'warn-line' }, `The arm holds itself where it stopped. ${must
    ? 'Let it down and fold it to its rest beside the board before it moves again.'
    : 'It can start its next move from there: over the board it goes straight up first. Or let it down and fold it to its rest beside the board.'}`
    + ' Do not switch its power off: it would drop.'),
    el('div', { class: 'row' }, el('button', { class: must ? 'primary' : 'quiet', onclick: () => act('/api/rest') }, 'Let the arm down'))];
}

// What the arm cannot play without, asked for before your move instead of found out by its first one.
function setupFirst(g) {
  const reach = g.needs.step === 'reach';
  return [el('p', { class: 'eyebrow' }, g.moves.length ? 'Before the game goes on' : 'Before you play'),
    el('p', { class: 'big' }, reach ? 'The arm needs its reach map' : 'The arm needs to know where the board is'),
    el('p', {}, g.needs.words),
    el('div', { class: 'row' }, reach ? runButton('Work out the reach map', 'reach')
      : el('button', { class: 'primary', onclick: () => { ui.step = g.needs.step; location.hash = '#setup'; } }, 'Measure the board'))];
}

function reachWords(g) {
  const n = g.refused.length;
  if (g.needs) return 'Which squares it can reach is not worked out yet.';
  return n ? `${n} square${n === 1 ? ' is' : 's are'} out of its reach (hatched).` : 'Every square is in its reach.';
}

function armTurn(s) {
  const g = s.game;
  const p = g.pending || {};
  const out = [el('p', { class: 'eyebrow' }, `The arm's move · ${SIDE[g.arm_side]}`)];
  const tried = s.last && s.last.arm_move && s.last.arm_move.move === p.uci && !s.last.arm_move.ok ? s.last.arm_move : null;
  const notStarted = s.last && s.last.name === 'move' && !s.last.arm_move && s.last.problem;
  if (ui.choosing) {
    out.push(el('p', { class: 'big' }, 'Choose the arm\'s move'),
      el('p', {}, `Click one of the arm's (${SIDE[g.arm_side]}) pieces, then where it goes. Hatched squares are out of the arm's reach: `
        + `a move there is ${inLab(s) ? 'made without the arm' : 'yours to make by hand'}.`),
      el('div', { class: 'row' }, el('button', { class: 'quiet', onclick: () => { ui.choosing = false; ui.picked = null; renderPlay(true); } }, 'Cancel')));
    return out;
  }
  if (!p.uci) {
    out.push(el('p', { class: 'big' }, 'The arm cannot move'),
      el('p', { class: 'warn-line' }, p.why || 'No move chosen.'),
      el('div', { class: 'row' }, el('button', { class: 'primary', onclick: () => { ui.choosing = true; ui.picked = null; renderPlay(true); } },
        'Choose its move')));
    return out;
  }
  if (g.held) return out.concat(heldTurn(g.held, p, g.steps));
  const piece = g.board[p.uci.slice(0, 2)];
  out.push(el('p', { class: 'big' }, `${p.san}`),
    el('p', {}, `${cap(NAME[piece.toLowerCase()])} ${p.uci.slice(0, 2)} → ${p.uci.slice(2, 4)}`, el('span', { class: 'muted' }, ` · ${p.how}`)));
  if (p.cannot) {
    out.push(el('p', { class: 'warn-line' }, `The arm cannot make it: ${p.cannot}. ${inLab(s) ? 'Make it without the arm, or choose another.'
      : 'Make it on the real board, then press "I made it by hand".'}`));
  }
  if (p.note) out.push(el('p', { class: 'warn-line' }, p.note));
  const refusedPlan = tried && /No safe way|cannot (put|pick) the|cannot reach that grip|out of the arm's reach/.test(tried.words || '');
  const steps = g.steps || [];
  const made = steps.filter((st) => st.done);
  const next = steps.find((st) => !st.done);
  if (tried && inLab(s) && s.last.stopped) out.push(el('p', { class: 'state-line' }, tried.words));
  else if (tried) out.push(el('p', { class: 'problem' }, `Its last try did not finish: ${tried.words}`));
  else if (notStarted) out.push(el('p', { class: 'problem' }, s.last.problem));
  // In the lab a move not finished has moved nothing: no piece to put back, or to go on from.
  if (steps.length > 1 && !inLab(s) && (tried || p.note || made.length)) out.push(stepList(steps, p));
  if (tried && refusedPlan) {
    out.push(el('p', { class: 'muted' }, 'The mover\'s own checks refused this move from here: '
      + (made.length ? 'finish it by hand.' : `choose another, or make it ${inLab(s) ? 'without the arm' : 'by hand'}.`)));
  } else if (tried && tried.unseen) {
    out.push(el('p', { class: 'muted' }, made.length && next
      ? `This time it stopped at the look, before it touched a piece: leave the pieces as they are. Try again goes on with the ${next.piece} on ${next.from}.`
      : 'It stopped at the look, before it touched a piece: there is nothing to put back. The moves made before it stand.'));
  } else if ((tried || made.length) && next && !inLab(s)) {
    out.push(el('p', { class: 'muted' }, `${steps.length === 1 && p.stopped_at ? `It stopped while ${p.stopped_at.stage}. ` : ''}`
      + `Try again ${made.length ? 'goes on with' : 'starts with'} the ${next.piece} on ${next.from}: see that it stands in the middle of ${next.from} first.`));
  }
  out.push(el('div', { class: 'row' },
    p.cannot ? null : el('button', { class: refusedPlan ? 'quiet' : 'primary', onclick: () => act('/api/game/arm/go') },
      tried || notStarted || p.note ? 'Try again' : 'Make it'),
    el('button', { class: 'quiet', onclick: () => act('/api/game/arm/by-hand', { move: p.uci },
      () => say(inLab(s) ? `${p.san} is made, without the arm. Your move.` : `${p.san} recorded as made by hand. Your move.`)) },
    inLab(s) ? 'Make it without the arm' : 'I made it by hand'),
    el('button', { class: (refusedPlan || p.cannot) && !made.length ? 'primary' : 'quiet', disabled: made.length > 0,
      title: made.length ? `Half made: finish it, or put the ${made[0].piece} back on ${made[0].from} first` : null,
      onclick: () => { ui.choosing = true; ui.picked = null; renderPlay(true); } }, 'Choose another')));
  if (s.settings.plan_only) {
    out.push(el('p', { class: 'muted' }, 'Plan only is on (Game settings): the arm plans and checks the move, and moves nothing. ',
      labLink('The lab plays it')));
  }
  return out;
}

// A move of more than one piece (a capture, castling), stopped part way: which are moved already, by the
// arm or by you, and where it stopped. Try again goes on from there.
function stepList(steps, p) {
  const left = steps.filter((st) => !st.done).length;
  const mark = (st, done) => () => act('/api/game/arm/step', { square: st.from, done });
  return el('ol', { class: 'howto pieces-moved' }, steps.map((st) => el('li', { class: st.done ? 'done' : '' },
    `${cap(st.piece)} ${st.from} → ${st.to}`,
    st.done ? el('strong', {}, ' done') : null,
    !st.done && p.stopped_at && p.stopped_at.from === st.from ? el('span', { class: 'muted' }, ` stopped while ${p.stopped_at.stage}`) : null,
    st.done ? el('button', { class: 'tiny quiet', disabled: busy(), title: `You put the ${st.piece} back on ${st.from}: the arm moves it again`,
      onclick: mark(st, false) }, 'I put it back')
      : left > 1 ? el('button', { class: 'tiny quiet', disabled: busy(), title: `The ${st.piece} from ${st.from} is ${st.to === 'off the board' ? st.to : `on ${st.to}`} already: the arm leaves it`,
        onclick: mark(st, true) }, 'It is done') : null)));
}

// A stopped move left the piece in the jaw: a new try would go to pick it up where it was, so first
// the arm lets go of it into your hand (the mover cannot yet go on with a piece in its jaw).
function heldTurn(h, p, steps) {
  const more = (steps || []).find((st) => !st.done && st.from !== h.from);
  const there = h.to === 'off the board' ? 'beside the board' : `on ${h.to}`;
  return [
    el('p', { class: 'big' }, p.san || h.move),
    el('p', {}, `${cap(h.piece)} ${h.from} → ${h.to}`),
    el('p', { class: 'problem' }, `The arm holds the ${h.piece} from ${h.from} in its jaw. It stopped on its way to ${h.to}: ${h.why}`),
    el('ol', { class: 'howto' },
      el('li', {}, `Hold the arm up with one hand and the ${h.piece} with the other.`),
      el('li', {}, 'Press Let it go, then "I am holding it": the jaw opens and the arm goes limp.'),
      el('li', {}, more ? `Put the ${h.piece} ${there} and press "It is done" beside it, or put it back on ${h.from}. Then press Try again.`
        : `Put the ${h.piece} ${there} and press "I made it by hand", or back on ${h.from} and press Try again.`)),
    el('div', { class: 'row' },
      el('button', { class: 'primary', disabled: busy(), onclick: () => act('/api/rest') }, 'Let it go'),
      el('button', { class: 'quiet', disabled: busy(), onclick: () => {
        if (confirm(`Only if the jaw has already let go of the ${h.piece} (for example from the Terminal). The app then takes it that the jaw is empty.`)) {
          act('/api/game/held/clear');
        }
      } }, 'The jaw is empty now')),
    el('p', { class: 'muted' }, `The arm cannot go on with the ${h.piece} already in its jaw: a new try picks it up again on ${h.from}.`),
  ];
}

// ------------------------------------------------------------------ the board reset (reset_flow.py)

const many = (n, one) => `${n} ${one}${n === 1 ? '' : 's'}`;
const pieceName = (letter) => `${letter === letter.toUpperCase() ? 'white' : 'black'} ${NAME[letter.toLowerCase()]}`;
const standsAt = (at) => (at.startsWith('spot') ? at : `on ${at}`);
const minutes = (sec) => (sec < 90 ? 'about a minute' : `about ${Math.round(sec / 60)} minutes`);

function startReset() {
  const s = ui.state;
  ui.resetFirst = {};
  if (!s.game.status && s.game.moves.length
    && !window.confirm('This game is not over. Reset the board all the same? Once the arm has moved a piece, the game cannot go on.')) return;
  act('/api/reset/start');
}

// The board as the reset has it, and the pieces beside it, on the side and level with the row where they stand.
function resetBoard(s) {
  const r = s.reset;
  const g = s.game;
  const frame = drawBoard({ board: r.position, bottom: g.human_side, whiteSits: g.white_sits,
    plan: r.now ? [r.now.from, r.now.to] : r.ask ? [r.ask.from, r.ask.to] : [] });
  const board = $('.board', frame);
  const white = g.human_side !== 'b';
  for (const sp of r.beside || []) {
    const out = (sp.file < 0 ? -sp.file : sp.file - 7) > 4 ? 2 : 1;          // the line near the board, or the one behind it
    const left = (sp.file < 0) === white;
    const from = (r.now || r.ask || {}).from === sp.spot;
    board.append(el('span', { class: `beside${sp.there ? '' : ' empty'}${from ? ' plan' : ''}`, title: `${sp.spot}: ${pieceName(sp.letter)}, ${sp.words}`,
      style: `top:${((white ? 7 - sp.rank : sp.rank) + 0.5) * 12.5}%;left:${left ? -out * 12 : 100 + out * 12}%` },
    el('span', { class: `piece ${sp.letter === sp.letter.toUpperCase() ? 'white' : 'black'}` }, GLYPH[sp.letter.toLowerCase()]),
    el('small', {}, sp.spot.replace('spot ', ''))));
  }
  return el('div', { class: 'reset-board' }, frame);
}

function resetCard(s) {
  const r = s.reset;
  const button = (words, path, body, cls = 'quiet') => el('button', { class: cls, disabled: s.busy, onclick: () => act(path, body) }, words);
  const head = (big) => [el('p', { class: 'eyebrow' }, 'Reset the board'), el('p', { class: 'big' }, big)];
  const arms = r.todo.filter((c) => !c.aside).length;
  const made = r.made.filter((c) => c.by === 'arm').length;
  const progress = () => el('progress', { max: made + r.todo.length, value: made, 'aria-label': `${made} of ${made + r.todo.length} carries made` });
  const autoWords = inLab(s) ? null : el('p', { class: 'muted' }, s.auto
    ? 'Auto is on: the arm makes one carry after another, and asks only what it cannot judge itself.'
    : 'Auto is off: the arm asks before each carry. Switch it on below, and the arm makes them one after another.');
  if (r.stage === 'planning') {
    return [...head('Working out what the arm can put back'),
      el('p', {}, `This takes 5 to 10 minutes, and nothing moves.${r.found ? ` Found so far: a way for ${many(r.found, 'carry').replace('carrys', 'carries')}.` : ''}`)];
  }
  if (r.stage === 'setup') {
    const empty = (r.beside || []).filter((sp) => !sp.there).map((sp) => sp.spot);
    const now = r.todo.filter((c) => !c.aside && !empty.includes(c.from)).length;
    const hand = inLab(s) ? [] : r.first || [];
    const more = inLab(s) ? 0 : r.todo.filter((c) => !c.aside && empty.includes(c.from)).length;
    const yours = r.pieces - r.at_home - now - more - (r.first || []).length;
    const firstDone = hand.every((c) => ui.resetFirst && ui.resetFirst[c.from + c.to]);
    return [...head(`The arm can put back ${many(now, 'piece')}`),
      el('p', {}, `${r.at_home} of ${r.pieces} stand where they start already. The arm needs ${minutes(r.seconds)} for the others it can bring, `
        + `and ${yours ? `${yours} ${yours === 1 ? 'is' : 'are'} left to you at the end` : 'none is left to you'}.`
        + `${more ? ` It can bring ${more} more, if you set ${more === 1 ? 'it' : 'them'} on the spots below.` : ''}`),
      hand.length ? firstList(s, hand) : null,
      r.beside.length && !inLab(s) ? spotList(s) : null,
      leftList(r, 'Left to you, at the end'), autoWords,
      el('div', { class: 'row' }, el('button', { class: 'primary', disabled: s.busy || !now || !firstDone,
        title: firstDone ? null : 'Move the pieces named first, and tick them', onclick: () => act('/api/reset/go', { first: true }) }, 'Start the reset'),
        button('No reset', '/api/reset/call-off'))].filter(Boolean);
  }
  if (r.stage === 'going') {
    const c = r.now;
    return [...head(c ? `The ${pieceName(c.letter)} to ${c.to}` : 'The next carry'),
      progress(),
      el('p', {}, `Carry ${made + 1} of ${made + r.todo.length}, ${minutes(r.seconds)} left.${c && c.aside ? ' It stands there only for now, and goes on later.' : ''}`),
      el('p', {}, openQuestion(s) && !autoGoes(s) ? 'The arm is waiting for you: answer its question at the top of the page.'
        : inLab(s) ? 'It moves in the lab. Stop (top right) calls this carry off.'
        : 'Keep your hands clear, and put no piece on the board yourself before the arm is done: it would not know of it. Stop (top right) holds it where it is.')];
  }
  if (r.stage === 'paused') {
    const note = r.note && el('p', { class: r.note.startsWith('Stopped') ? 'state-line' : 'problem' }, r.note);
    const held = s.game.held;
    if (held) {
      return [...head(`The arm holds the ${held.piece}`), note,
        el('p', {}, `Hold the arm up with one hand and the ${held.piece} with the other. Press Let it go, then "I am holding it". After that, say where you put it.`),
        el('div', { class: 'row' }, el('button', { class: 'primary', disabled: s.busy, onclick: () => act('/api/rest') }, 'Let it go'),
          button('The jaw is empty now', '/api/game/held/clear'))].filter(Boolean);
    }
    if (r.ask) {
      const a = r.ask;
      return [...head(`Where is the ${pieceName(a.letter)} now?`), note,
        el('p', {}, `The arm was bringing it from ${a.from} to ${a.to}. Stand it in the middle of one of them, then say which.`),
        el('div', { class: 'row' }, button(cap(standsAt(a.to)), '/api/reset/where', { at: 'to' }, 'primary'),
          button(cap(standsAt(a.from)), '/api/reset/where', { at: 'from' }),
          button('I took it away', '/api/reset/where', { at: 'away' }))].filter(Boolean);
    }
    return [...head('Paused'), progress(), note,
      el('p', {}, `${made ? `${many(made, 'piece')} moved. ` : ''}${many(arms, 'piece')} to go, ${minutes(r.seconds)}.`), autoWords,
      el('div', { class: 'row' }, button('Go on', '/api/reset/go', {}, 'primary'),
        made ? button('Leave the rest to me', '/api/reset/end') : button('No reset', '/api/reset/call-off'))].filter(Boolean);
  }
  const all = !r.left.length && !r.loose.length;
  const off = r.loose.filter((at) => r.extra.includes(r.position[at]));
  return [...head(all ? 'Every piece is back' : 'The rest is yours'),
    el('p', {}, made ? `The arm made ${many(made, 'carry').replace('carrys', 'carries')}.` : 'The arm has moved nothing.'),
    r.note ? el('p', { class: 'warn-line' }, r.note) : null,
    leftList(r, 'Put these on their squares', true),
    off.length ? el('p', {}, `Not needed at the start: take the ${off.map((at) => `${pieceName(r.position[at])} on ${at}`).join(', ')} off the board.`) : null,
    el('p', {}, 'Look over the whole board. When every piece stands in the middle of its starting square, begin.'),
    el('div', { class: 'row' }, button('The board stands: new game', '/api/reset/finish', {}, 'primary'),
      r.left.length ? button('Let the arm try the rest again', '/api/reset/again') : null,
      made ? null : button('No reset', '/api/reset/call-off')),
    r.left.length ? el('p', { class: 'muted' }, 'Try again only before you move a piece yourself: the arm counts on the board as it is drawn here.') : null].filter(Boolean);
}

// What stands too close together for the jaws: yours to move before the arm starts.
function firstList(s, hand) {
  return el('div', { class: 'spots' }, el('h4', {}, 'Move these yourself first'),
    el('p', { class: 'muted' }, 'They stand too close together for the jaws to go down round any of them.'),
    hand.map((c) => el('label', { class: 'check' },
      el('input', { type: 'checkbox', checked: Boolean(ui.resetFirst && ui.resetFirst[c.from + c.to]), disabled: s.busy,
        onchange: (e) => { ui.resetFirst = { ...ui.resetFirst, [c.from + c.to]: e.target.checked }; renderPlay(true); } }),
      el('span', {}, `${cap(pieceName(c.letter))} from ${c.from} to ${c.to}`))));
}

// The pieces beside the board: where the arm put them, and where you may set the ones you took.
function spotList(s) {
  const r = s.reset;
  const row = (sp) => el('label', { class: 'check' },
    el('input', { type: 'checkbox', checked: sp.there, disabled: s.busy, onchange: (e) => act('/api/reset/spot', { spot: sp.spot, there: e.target.checked }) }),
    el('span', {}, `${cap(pieceName(sp.letter))} on ${sp.spot}`, el('small', {}, sp.words)));
  const arm = r.beside.filter((sp) => sp.by === 'arm');
  const you = r.beside.filter((sp) => sp.by !== 'arm');
  return el('div', { class: 'spots' },
    arm.length ? [el('h4', {}, 'The arm put these beside the board'), el('p', { class: 'muted' }, 'Untick any that was moved since.'), ...arm.map(row)] : null,
    you.length ? [el('h4', {}, 'Pieces you took'), el('p', { class: 'muted' },
      'Set each on its spot and tick it, if the arm is to bring it. Measure to the middle of its foot: the jaw stops over it and lets you correct it.'), ...you.map(row)] : null);
}

// What the arm leaves to you, a square and the reason each; `open`: shown at once.
function leftList(r, title, open = false) {
  if (!r.left.length) return null;
  return el('details', { class: 'left-list', open }, el('summary', {}, `${title} (${r.left.length})`),
    el('ul', {}, r.left.map((e) => el('li', { title: e.why || null }, el('strong', {}, `${e.square}: ${pieceName(e.letter)}`), el('small', {}, e.short)))));
}

function logTail(job, n = 5) {
  const lines = (job.log && job.log.length ? job.log : job.output || []).filter((l) => l.trim() && !l.startsWith('>>>'));
  return lines.slice(-n);
}

function renderArmCard(s) {
  const g = s.game;
  const job = s.job;
  const card = $('#arm-card');
  const parts = [];
  const running = s.busy && job && ['move', 'look', 'reset', 'reset_plan'].includes(job.name);
  card.hidden = Boolean(s.reset) && !running;
  if (card.hidden) return;
  if (running && job.name === 'reset_plan') {
    card.replaceChildren(el('h3', {}, 'What it works out'), el('pre', { class: 'tail' }, logTail(job).join('\n')));
    return;
  }
  if (running && job.name !== 'look') {
    parts.push(el('h3', {}, 'Live'), el('pre', { class: 'tail' }, logTail(job).join('\n')));
    if (!inLab(s)) parts.push(s.job_look ? el('figure', { class: 'look' }, picture(s.job_look, 'what the look saw'),
      el('figcaption', {}, 'The look before the grip: the board as the wrist camera found it (the dots: the corners it found).'))
      : el('p', { class: 'muted' }, s.settings.look ? 'The look\'s picture shows here once the arm has looked at the board.'
        : 'Look before each move is off (Game settings).'));
    card.replaceChildren(...parts);
    return;
  }
  if (running) {
    parts.push(el('h3', {}, 'Measuring the landing'),
      el('p', {}, `The arm goes over ${job.meta.square} by itself, takes a picture from straight above and goes back `
        + 'to where it waits. Then you click the middle of the piece in the picture.'),
      el('pre', { class: 'tail' }, logTail(job).join('\n')));
    card.replaceChildren(...parts);
    return;
  }
  const result = s.last && s.last.arm_move;
  const last = g.arm_last;
  if (result && result.ok && last && last.uci === result.move) {
    parts.push(el('h3', {}, `The arm made ${result.san}`),
      el('p', { class: 'fine' }, `Done: the ${NAME[(g.board[result.move.slice(2, 4)] || 'p').toLowerCase()]} stands on ${result.move.slice(2, 4)}.`
        + `${result.promotion ? ` ${result.promotion}` : ''}`));
    if (result.after) parts.push(el('p', { class: 'warn-line' }, `The move is made, but the arm did not get back to where it waits: ${result.after}`));
  } else if (result && !result.ok && !(g.arm_turn && g.pending && g.pending.uci === result.move)) {
    parts.push(el('h3', {}, `The arm's ${result.move}`), el('p', { class: 'problem' }, result.words));
    if (result.unseen) parts.push(unseenFigure(result.unseen));
    if (result.look && result.look.url) parts.push(lookFigure(result.look));
    card.replaceChildren(...parts);
    return;
  } else if (result && !result.ok && result.unseen) {        // not the last move's look, which found it
    parts.push(el('h3', {}, 'Its last try'), unseenFigure(result.unseen));
    card.replaceChildren(...parts);
    return;
  } else if (result && !result.ok && result.look && result.look.url) {
    parts.push(el('h3', {}, 'Its last try'), lookFigure(result.look));
    card.replaceChildren(...parts);
    return;
  } else if (last) {
    parts.push(el('h3', {}, `The arm's last move: ${last.san}`));
  } else {
    parts.push(el('h3', {}, 'The arm'),
      el('p', { class: 'muted' }, g.moves.length ? 'It has not moved a piece in this game.' : 'It has not moved yet in this game.'),
      el('p', { class: 'muted' }, `Its pieces: ${g.kinds.map((k) => `${NAME[k]}s`).join(', ')}. ${reachWords(g)}`));
    card.replaceChildren(...parts);
    return;
  }
  const t = last.trial;
  if (t) {
    parts.push(el('dl', { class: 'facts' }, fact('Took', !t.cycle_s ? '–' : inLab(s) ? `${t.cycle_s} s at the real arm's own speed`
      : `${t.cycle_s} s, from its start to waiting again`),
      inLab(s) ? null : fact('The look', t.look ? (t.look.first ? `${t.look.how} (the first look: the reference)`
        : `${t.look.how}; the board ${t.look.moved_mm} mm from the last look`) : 'none'),
      fact('Record', t.path)));
    if (t.look && t.look.url) parts.push(lookFigure(t.look));
    for (const l of t.landed) {
      parts.push(el('p', { class: l.off_centre_mm <= 4 ? 'fine' : 'warn-line' },
        `Landed ${l.off_centre_mm ?? '?'} mm from the centre of ${l.square}${toward(l)}`
        + `${l.off_centre_mm > 4 ? ': more than the 4 mm it needs beside other pieces' : ''}.`));
      if (l.url) parts.push(el('figure', { class: 'look' }, picture(l.url, `landing on ${l.square}`), el('figcaption', {}, `${l.square}: ${l.by || ''}`)));
    }
  }
  const to = last.uci.slice(2, 4);
  const stands = g.board[to] && (g.board[to] === g.board[to].toUpperCase()) === (g.arm_side === 'w');    // not taken since
  if (stands && !inLab(s) && g.moves.length - last.ply <= 2) {
    const missed = s.last && s.last.name === 'look' && !s.last.ok && s.last.meta.square === to && s.last;
    if (missed) parts.push(el('p', { class: missed.stopped ? 'state-line' : 'problem' }, missed.problem));
    const pictured = t && t.steps.some((st) => st.to_click && st.to === to);       // its picture waits for your click
    parts.push(el('div', { class: 'row' },
      el('button', { class: pictured || (t && t.landed.length) ? 'quiet' : 'primary', disabled: s.busy || !t || !t.done,
        title: t && t.done ? '' : 'Only a move the arm finished has a landing to measure',
        onclick: () => act('/api/game/landing', { square: to }) },
      t && t.landed.length ? 'Measure it again' : pictured ? 'Take another picture' : `Measure the landing on ${to}`),
      el('span', { class: 'muted' }, 'how far the piece is from its square\'s centre, before you touch it: the arm goes over it '
        + 'and takes a picture, you click the piece')));
  }
  card.replaceChildren(...parts);
}

function unseenFigure(url) {
  return el('figure', { class: 'look' }, picture(url, 'the look that did not find the board'),
    el('figcaption', {}, 'What the wrist camera saw when it could not find the board.'));
}

function lookFigure(look) {
  return el('figure', { class: 'look' }, picture(look.url, 'what the look saw'),
    el('figcaption', {}, `The look before the grip: ${look.how || ''}${look.first ? '' : look.moved_mm !== undefined ? `, the board ${look.moved_mm} mm from the last look` : ''}.`));
}

function renderMoves(g) {
  const list = $('#move-list');
  const parts = (g.start || '').split(' ');
  let number = Number(parts[5] || 1);
  let white = (parts[1] || 'w') === 'w';
  const items = [];
  let row = null;
  for (const m of g.moves) {
    if (white || !row) {
      row = el('li', { value: number });
      if (!white) row.append(el('span', { class: 'san' }, '…'));
      items.push(row);
    }
    row.append(el('span', { class: `san by-${m.by === 'arm' ? 'arm' : m.by === 'you' ? 'you' : 'hand'}`, title: `${m.uci}, ${BY[m.by] || m.by}` },
      m.san, el('small', { class: 'by' }, m.by === 'arm' ? ' arm' : m.by === 'you' ? '' : ' hand')));
    if (!white) number += 1;
    white = !white;
  }
  list.replaceChildren(...items);
  if (!items.length) list.replaceChildren(el('li', { class: 'muted none' }, 'No moves yet.'));
}

function newGame() {
  if (ui.state.game.moves.length && !window.confirm('Start a new game? The moves so far are dropped.')) return;
  const form = ui.newGame || {};
  act('/api/game/new', form, () => {
    ui.picked = null; ui.choosing = false; ui.landing = {};
    say(inLab(ui.state) ? 'New game.' : 'New game: set the pieces up as shown.');
  });
}

function renderPlaySettings(s, force = false) {
  const box = $('#settings');
  const g = s.game;
  const st = s.settings;
  ui.newGame = ui.newGame || { kinds: [...st.kinds], arm_side: st.arm_side };
  const sig = JSON.stringify([st, g.opponent_note, g.stockfish, s.busy, s.auto, ui.newGame]);
  if (!force && (sig === ui.settingsSig || box.contains(document.activeElement))) return;
  ui.settingsSig = sig;
  const set = (changes) => act('/api/settings', changes);
  const check = (key, label, note) => el('label', { class: 'check' },
    el('input', { type: 'checkbox', checked: !!st[key], onchange: (e) => set({ [key]: e.target.checked }) }),
    el('span', {}, label, note ? el('small', {}, note) : null));
  const ng = ui.newGame;
  const kindBox = (k) => el('label', {}, el('input', { type: 'checkbox', checked: ng.kinds.includes(k), disabled: k === 'k',
    onchange: (e) => { ng.kinds = e.target.checked ? [...ng.kinds, k] : ng.kinds.filter((x) => x !== k); renderPlaySettings(s, true); } }),
  `${NAME[k]}s`);
  const changed = JSON.stringify([...ng.kinds].sort()) !== JSON.stringify([...st.kinds].sort()) || ng.arm_side !== st.arm_side;
  box.replaceChildren(
    el('h4', {}, 'The arm\'s moves'),
    el('div', { class: 'settings-grid' },
      el('span', { class: 'field' }, 'Chosen by'),
      el('div', { class: 'row tight' },
        el('select', { onchange: (e) => set({ opponent: e.target.value }) },
          el('option', { value: 'stockfish', selected: st.opponent === 'stockfish' }, 'Stockfish, the chess engine'),
          el('option', { value: 'random', selected: st.opponent === 'random' }, 'random legal moves'),
          el('option', { value: 'lichess', disabled: true }, 'a friend on Lichess (later)')),
        st.opponent === 'stockfish' ? el('label', {}, 'level ', el('input', { type: 'number', min: 0, max: 20, value: st.level, class: 'num',
          onchange: (e) => set({ level: Number(e.target.value) }) })) : null),
      el('p', { class: g.stockfish || st.opponent !== 'stockfish' ? 'muted' : 'warn-line' },
        g.stockfish ? `${g.opponent_note}. Level 0 is the weakest, 20 the strongest; only the moves the arm can make are looked at.` : g.opponent_note),
      ...(inLab(s) ? [el('span', { class: 'field' }, 'It moves'),
        el('div', { class: 'row tight' }, el('select', { 'aria-label': 'How fast the arm moves', onchange: (e) => set({ times: Number(e.target.value) }) },
          [1, 2, 4].map((n) => el('option', { value: n, selected: st.times === n }, `${n === 1 ? '' : `${n} times `}as fast as the real arm`))))] : [])),
    ...(inLab(s) ? [] : [
      check('step', 'Ask before each phase of a move', s.auto ? 'Auto is on: nothing waits for you' : 'to the grip, the lift, the put-down: each waits for Go on'),
      check('correct', 'Let me correct the arm', s.auto ? 'Auto is on: it asks only where it could not bring its jaw over the piece'
        : 'over each piece it always asks; with this on, also down at it, before it grips and lets go'),
      check('look', 'Look for the board before each move', 'in case it was nudged since the last look'),
      check('measure', 'Take a picture of each piece it puts down', st.look ? 'on its way back, from straight above: click '
        + 'the piece in it when you like, and the arm aims by where it landed' : 'only with the look before each move on')]),
    el('label', { class: 'check' }, el('input', { type: 'checkbox', checked: st.wait === 'board',
      onchange: (e) => set({ wait: e.target.checked ? 'board' : 'upright' }) }),
    el('span', {}, 'Wait over the board between moves', el('small', {}, 'quicker; off: it folds itself upright, clear of the board'))),
    ...(inLab(s) ? [] : [check('plan_only', 'Plan only', 'the arm plans and checks each move, and moves nothing')]),
    el('h4', {}, 'The next new game'),
    el('div', { class: 'settings-grid' },
      el('span', { class: 'field' }, 'The arm plays'),
      el('div', { class: 'row tight' }, ['b', 'w'].map((side) => el('label', {},
        el('input', { type: 'radio', name: 'arm-side', checked: ng.arm_side === side,
          onchange: () => { ng.arm_side = side; renderPlaySettings(s, true); } }), SIDE[side]))),
      el('span', { class: 'field' }, 'Pieces'),
      el('div', {}, el('div', { class: 'kinds' }, ['p', 'n', 'b', 'r', 'q', 'k'].map(kindBox)),
        el('div', { class: 'row tight' },
          el('button', { class: 'tiny quiet', title: 'What the arm handles today', onclick: () => { ng.kinds = ['p', 'k']; renderPlaySettings(s, true); } }, 'Pawns and kings'),
          el('button', { class: 'tiny quiet', onclick: () => { ng.kinds = ['p', 'n', 'b', 'r', 'q', 'k']; renderPlaySettings(s, true); } }, 'All')))),
    el('div', { class: 'row' }, el('button', { class: changed ? 'primary' : 'quiet', disabled: s.busy, onclick: newGame },
      changed ? 'Start a new game with these' : 'New game'),
    el('span', { class: 'muted' }, 'The pieces start on their usual squares.')),
  );
}

$('#btn-undo').addEventListener('click', () => act('/api/game/undo', {}, (out) => {
  ui.picked = null; ui.choosing = false;
  say(`Taken back: ${out.taken_back.join(', ')}.${inLab(ui.state) ? '' : ' Put the pieces back on the real board too.'}`);
}));
$('#btn-new').addEventListener('click', newGame);
$('#btn-reset').addEventListener('click', startReset);
for (const mode of Object.keys(ARMS)) $(`#connect-${mode}`).addEventListener('click', () => connect(mode));
$('#copy-fen').addEventListener('click', async () => {
  try { await navigator.clipboard.writeText(ui.state.game.fen); say('FEN copied.'); } catch (err) { say('Could not copy: select it by hand.'); }
});

// ------------------------------------------------------------------ the loop

function showView() {
  const view = (location.hash || '#setup').slice(1);
  ui.view = ['setup', 'play', 'records'].includes(view) ? view : 'setup';
  for (const v of ['setup', 'play', 'records']) $(`#view-${v}`).hidden = v !== ui.view;
  document.querySelectorAll('nav a').forEach((a) => {
    if (a.dataset.view === ui.view) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current');
  });
  if (ui.view === 'setup') loadSetup(true);
  if (ui.view === 'records') loadRecords();
  if (ui.view === 'play') renderPlay();
}

async function refresh() {
  ui.waitsSince = ui.waitsSince || Date.now();
  let s;
  try { s = await get('/api/state'); } catch (err) { ui.closed = true; ui.waitsSince = 0; renderSilence(); return; }
  if (!s) return;                             // asked again since: the answer to that is the one to show
  ui.closed = false;
  ui.waitsSince = 0;
  // The other arm, chosen here or in another window: another game, board and records.
  if (ui.state && ui.state.mode !== s.mode) { location.reload(); return; }
  const ended = ui.wasBusy && !s.busy;
  const cameraChanged = ui.state && ui.state.camera && s.camera.open !== ui.state.camera.open;
  ui.state = s;
  ui.wasBusy = s.busy;
  if (!s.busy || s.job.stopped) ui.stopLost = false;       // over, or a Stop did reach the app
  renderBar(s);
  renderNotStopped(s);
  renderQuestion(s);
  renderAuto(s);
  renderRun(s);
  if (ui.view === 'setup') {
    if (ended || cameraChanged) await loadSetup(true); else loadSetup();
  }
  if (ui.view === 'play') renderPlay();
  if (ui.view === 'records' && ended) loadRecords();
}

window.name = 'chess-app';      // the lab's way back to this tab (lab/board.js)
window.addEventListener('hashchange', showView);
$('#show-output').addEventListener('change', () => ui.state && renderRun(ui.state));
showView();
refresh();
setInterval(() => {
  if (!asking['/api/state']) refresh();
  renderSilence();
}, 700);
