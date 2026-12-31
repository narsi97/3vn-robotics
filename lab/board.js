// Copyright 2026 3VN Systems
// SPDX-License-Identifier: Apache-2.0
//
// The real chess board and its pieces, drawn in the Lab page's scene where
// the arm's wrist camera last found them. lab.js loads this only for
// lab.html?board=real, which the chess app opens (skills/chess/app/server.py,
// /lab): the board comes from that app, on this computer, and the public
// site has none.
//
// Drawn, not simulated: the arm passes through the pieces, and each stands
// at the middle of its square, as the game has it, not as a camera saw it.
//
// Before the arm makes a move, the app gives the plan with the board, as the
// mover handed it out (chess_mover.hand_out); it is played here, with the
// drawn arm and pieces. The real arm's go stays on the chess page.
//
// With the app set to its Lab (server.py, LabApp) no other arm is behind the
// drawn one: it makes the game's moves itself, in step with the mover's
// pretend arm, and there is a go and a Stop here too.

const FROM = '/api/lab/board';
const EVERY_MS = 2000, LAB_MS = 500;      // the lab's own arm is asked for more often: to set off with the go
const NAMES = { p: 'pawn', r: 'rook', n: 'knight', b: 'bishop', q: 'queen', k: 'king' };
const LIGHT = 0xe9d3a6, DARK = 0x7a4a2b, WOOD = 0x4a2c1a, INLAY = 0xd9bd8a;
const hex = (c) => `#${c.toString(16).padStart(6, '0')}`;
const cap = (text) => text[0].toUpperCase() + text.slice(1);

// The board's top as one picture: a1 at the bottom left, files to the
// right, ranks up; the squares, and in the border their letters and numbers.
function topPicture(THREE, square, border) {
  const px = 1024, side = 8 * square + 2 * border;
  const at = (m) => (m / side) * px;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = px;
  const g = canvas.getContext('2d');
  g.fillStyle = hex(WOOD);
  g.fillRect(0, 0, px, px);
  const inlay = at(0.2 * 0.0254);
  g.fillStyle = hex(INLAY);
  g.fillRect(at(border) - inlay, at(border) - inlay, at(8 * square) + 2 * inlay, at(8 * square) + 2 * inlay);
  g.font = `600 ${Math.round(at(border) * 0.42)}px system-ui, sans-serif`;
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  for (let f = 0; f < 8; f += 1) {
    for (let r = 0; r < 8; r += 1) {
      g.fillStyle = hex((f + r) % 2 ? LIGHT : DARK);      // a1 is dark
      g.fillRect(at(border + f * square), at(border + (7 - r) * square), at(square) + 0.5, at(square) + 0.5);
    }
    const middle = at(border + (f + 0.5) * square), edge = at(border * 0.42);
    g.fillStyle = hex(INLAY);
    for (const near of [edge, px - edge]) {
      g.fillText('abcdefgh'[f], middle, near);
      g.fillText(String(8 - f), near, middle);
    }
  }
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

// A piece, standing on z = 0: its measured foot and body, and a top that
// says which it is, all inside its measured height.
function pieceOf(THREE, p, materials) {
  const kind = p.letter.toLowerCase();
  const group = new THREE.Group();
  const material = p.letter === kind ? materials.black : materials.white;
  const add = (geometry, z, turn = 0) => {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.z = z;
    mesh.rotation.x = turn;
    mesh.castShadow = mesh.receiveShadow = true;
    group.add(mesh);
    return mesh;
  };
  // three.js's cylinders and cones stand along y: turned onto z.
  const round = (low, high, z0, z1) => add(new THREE.CylinderGeometry(high, low, z1 - z0, 32),
                                           (z0 + z1) / 2, Math.PI / 2);
  const h = p.height, foot = p.base_height, wide = p.base / 2, body = p.body / 2;
  round(wide, wide, 0, foot * 0.45);
  round(wide, Math.min(wide, body), foot * 0.45, foot);
  if (kind === 'n') {
    // Its head is long along the file and thin across it: the side the jaws close on.
    const head = add(new THREE.BoxGeometry(p.grip, p.body, h - foot), (h + foot) / 2);
    head.rotation.x = 0;
  } else if (kind === 'r') {
    round(body, body, foot, h);
  } else {
    const ball = Math.min(body, (h - foot) / 2);
    const cross = kind === 'k' ? h * 0.12 : 0;
    const top = h - cross;
    round(body, body * 0.7, foot, top - ball);
    if (kind === 'b') round(body, body * 0.1, top - ball, top);
    else add(new THREE.SphereGeometry(ball, 24, 16), top - ball);
    if (kind === 'q') round(body * 0.6, body, top - ball * 1.2, top - ball * 0.4);
    if (cross) {
      add(new THREE.BoxGeometry(body * 0.3, body * 0.3, cross), h - cross / 2);
      add(new THREE.BoxGeometry(body * 0.9, body * 0.3, cross * 0.3), h - cross * 0.45);
    }
  }
  group.name = `${p.letter === kind ? 'black' : 'white'} ${NAMES[kind]} ${p.square || 'off the board'}`;
  return group;
}

// ------------------------------------------------------------ the planned move

/** How long the plan takes from end to end, in seconds, as fast as the arm makes it. */
export const planSeconds = (plan) => plan.legs.reduce((sum, leg) => sum + leg.s + plan.settle_s, 0);

/**
 * The plan `s` seconds in: every joint's angle `q`, the number `n` of the leg it is on, and `f`, how much
 * of that leg is behind it. A leg is a straight line from pose to pose, eased in and out as
 * so101_bus.Bus.move drives it, then a moment still.
 */
export function planAt(plan, s) {
  let n = 0, from = plan.start;
  while (n < plan.legs.length - 1 && s >= plan.legs[n].s + plan.settle_s) {
    s -= plan.legs[n].s + plan.settle_s;
    from = plan.legs[n].to;
    n += 1;
  }
  const { to, s: takes } = plan.legs[n];
  const x = Math.min(1, Math.max(0, s / takes)), f = x * x * (3 - 2 * x);
  const q = {};
  for (const joint of Object.keys(to)) q[joint] = from[joint] + (to[joint] - from[joint]) * f;
  return { q, n, f };
}

/**
 * Where the piece of the plan's step `k` is then: 'before' (where it stood), 'held', or 'after' (where it
 * goes). `gap`, held: how far it still is from the fixed jaw; the moving one, closing, meets it
 * halfway and pushes it there.
 */
export function pieceAt(plan, k, { n, f }) {
  const grip = plan.legs.findIndex((leg) => leg.grip === k), free = plan.legs.findIndex((leg) => leg.let_go === k);
  if (n < grip) return { is: 'before' };
  if (n >= free) return { is: 'after' };
  return { is: 'held', gap: n > grip ? 0 : plan.steps[k].gap * Math.min(1, 2 * (1 - f)) };
}

/**
 * Where the drawn arm is to be, in seconds into the plan, to go in step with an arm that is `due` there by
 * now: from `at` on, `passed` seconds of the plan since. Late, it goes half as fast again until it is level;
 * far behind (its page was out of sight, or opened half way), it is put there.
 */
export const inStep = (at, due, passed) => (Math.abs(due - at) > 4 ? due
  : Math.max(at, Math.min(due, at + 1.5 * passed)));

// The part of the panel that plays a plan. `drive(q, take)` puts the drawn arm at joint angles; false:
// something else moves it, and it was not asked to `take` it. `pieces` are the drawn ones, in the board's
// frame `group`. `press(path, body)` is a button of the lab's own arm.
const PLAYER = '<div data-plan hidden><p data-plan-says role="status"></p>' +
  '<div class="poses"><button class="chip" data-plan-play>Play</button>' +
  '<span class="poses" role="group" aria-label="How fast" data-plan-pace>' +
  [1, 2, 4].map((times) => `<button class="chip" data-plan-speed="${times}">${times}×</button>`).join('') +
  '</span><button class="chip" data-plan-stop hidden>Stop</button><span data-plan-leg></span></div>' +
  '<input type="range" min="0" step="any" aria-label="Where in the move" data-plan-at></div>';

function plannedMove({ THREE, tool, group, pieces, panel, changed, drive, press }) {
  const part = panel.querySelector('[data-plan]');
  const find = (name) => panel.querySelector(`[data-plan-${name}]`);
  const says = find('says'), button = find('play'), halt = find('stop'), where = find('at'), leg = find('leg');
  const pace = find('pace'), speeds = [...panel.querySelectorAll('[data-plan-speed]')];
  let plan = null, total = 0, at = 0, times = 2, playing = false, last = 0, next = 0;
  // The lab's own arm: the plan is no preview but the move itself, which goes with the go, by the clock.
  let own = false;
  const going = () => own && plan.state === 'going';
  const due = () => (Date.now() / 1000 - plan.went) * plan.times;
  const toBoard = new THREE.Matrix4();
  const point = new THREE.Vector3();

  function paint() {
    button.textContent = own ? (going() ? 'Making it…' : 'Make the move')
      : playing ? 'Pause' : at >= total ? 'Play again' : 'Play';
    button.classList.toggle('go', own);
    button.disabled = going();
    halt.hidden = !going();
    pace.hidden = going();
    where.hidden = own;
    for (const b of speeds) b.setAttribute('aria-pressed', String(Number(b.dataset.planSpeed) === times));
    const now = own && !going() ? '' : plan.legs[planAt(plan, at).n].say;
    if (leg.textContent !== now) leg.textContent = now;
    where.value = at;
    where.setAttribute('aria-valuetext', now);
  }

  // Each piece the plan moves, where it is by then: in the jaw it hangs upright from the grip point.
  function put(then) {
    toBoard.copy(group.matrixWorld).invert();
    plan.steps.forEach((step, k) => {
      const piece = pieces.children.find((mesh) => mesh.userData.square === step.from);
      if (!piece) return;
      const { is, gap } = pieceAt(plan, k, then);
      if (is === 'before') {
        piece.position.copy(piece.userData.stood);
      } else if (is === 'after') {
        piece.position.copy(point.fromArray(step.stands).applyMatrix4(group.matrix.clone().invert()));
      } else {
        point.fromArray(step.held).setX(step.held[0] - gap).applyMatrix4(tool.matrixWorld).applyMatrix4(toBoard);
        piece.position.copy(point).setZ(point.z - step.foot);
      }
    });
  }

  function show(take = false) {
    const then = planAt(plan, at);
    if (!drive(then.q, take)) return false;
    put(then);
    paint();
    changed();
    return true;
  }

  // Something else moved the arm (a key, a slider, a pose): it goes first, and the move starts over. Not
  // the lab's own: the move is the game's, and takes the arm back.
  function taken() {
    if (!plan || own || (!playing && at === 0)) return;
    playing = false;
    at = 0;
    put(planAt(plan, 0));
    paint();
    changed();
  }

  function tick(now) {
    if (!playing) return;
    const passed = Math.max(0, now - last) / 1000;
    // Out of sight the page draws nothing, and the move waits.
    at = Math.min(total, own ? inStep(at, due(), passed * times) : at + Math.min(0.1, passed) * times);
    last = now;
    if (at >= total) playing = false;
    if (!show(own)) taken();
    else if (playing) next = requestAnimationFrame(tick);
  }
  function play() {
    if (at >= total) at = 0;
    playing = true;
    last = performance.now();
    show(true);
    cancelAnimationFrame(next);      // one waits already after a quick pause, or when another move comes
    next = requestAnimationFrame(tick);
  }
  button.addEventListener('click', async () => {
    if (own) {
      button.disabled = true;                          // one go
      await press('/api/lab/go', { at: plan.at });
      if (plan) paint();
    } else if (playing) { playing = false; paint(); } else play();
  });
  halt.addEventListener('click', async () => {
    halt.disabled = true;
    await press('/api/stop');
    halt.disabled = false;
  });
  for (const b of speeds) {
    b.addEventListener('click', () => {
      const n = Number(b.dataset.planSpeed);
      if (own) press('/api/settings', { times: n }); else { times = n; paint(); }
    });
  }
  where.addEventListener('input', () => {
    playing = false;
    at = Number(where.value);
    show(true);
  });

  const STATE = {
    asked: (arm) => (own ? [`${arm} waits for your go. It takes ${Math.round(total / times)} s.`]
      : [`${arm} waits for your go on the `, chessPage(), '.']),
    going: (arm) => [`${arm} is making it now.`],
    only: () => ['Planned only, as set on the ', chessPage(), '.'],
  };
  // Over, called off, or nobody there to say so: each piece back where it stood.
  function gone() {
    if (plan) put(planAt(plan, 0));
    plan = null;
    playing = false;
    part.hidden = true;
  }

  // The app's plan, or none; the pieces were just drawn afresh. `fast`: so many times the lab's own arm is to go.
  function given(is, mode, fast) {
    if (!is) { gone(); return; }
    const before = plan, played = at >= total;
    plan = is;
    own = mode === 'lab';
    if (own) times = plan.times || fast;
    total = planSeconds(plan);
    where.max = total;
    part.hidden = false;
    const moves = plan.steps.map((step) =>
      `${NAMES[step.piece.toLowerCase()]} ${step.from} ${step.to ? `to ${step.to}` : 'off the board'}`);
    const arm = mode === 'fake' ? 'The pretend arm' : 'The arm';
    says.replaceChildren(`${cap(moves.join(', then '))}. `, ...STATE[plan.state](arm),
      plan.after_look ? ' Planned again where its look found the board.' : '');
    if (own) {
      if (!before || before.at !== plan.at || !going()) { playing = false; at = 0; }
      if (going() && at < total) play(); else show(true);
      return;
    }
    if (before && (before.at === plan.at || (plan.after_look && before.move === plan.move))) {
      at = played ? total : Math.min(at, total);    // the same move: on from where it was
      if (playing || at > 0) show(); else paint();
      return;
    }
    // Another move: played as it comes, unless the arm is at it already or motion is not wanted.
    at = 0;
    playing = false;
    if (plan.state === 'going' || matchMedia('(prefers-reduced-motion: reduce)').matches) show(true);
    else play();
  }
  return { given, gone, taken };
}

// Back to the chess page, in the tab it is in (its window.name, app.js).
function chessPage() {
  return Object.assign(document.createElement('a'), { href: '/#play', target: 'chess-app', textContent: 'chess page' });
}

/**
 * Draw the board in `base` (the arm's base link, a THREE.Group) and keep it
 * as the chess app says; play the arm's planned move with `tool`, its tool
 * frame. `column` takes the panel, `close()` puts it away; `changed()` asks
 * for a new frame, `seen(points)` for a view that takes them in; `pose(q)`
 * sends the drawn arm to joint angles, `drive(q, take)` puts it there
 * (plannedMove). The real arm is never moved from here: this only reads,
 * and its buttons are for the arm drawn here (press).
 * Returns `taken()`, to be called when anything else moved the drawn arm.
 */
export function realBoard({ THREE, base, tool, column, close, changed, seen, pose, drive }) {
  const panel = document.createElement('section');
  panel.className = 'panel';
  panel.id = 'p-board';
  panel.setAttribute('aria-labelledby', 'h-board');
  panel.innerHTML = '<header><h2 id="h-board">The real board</h2>' +
    `<button class="x" aria-label="Close" data-board-close>&times;</button></header><div class="body">${PLAYER}` +
    '<p data-board-says role="status">Asking the chess app…</p>' +
    '<p data-board-look hidden><button class="chip">Pose the arm as in the last look</button></p>' +
    '<div data-board-notes hidden><p class="labnote">Only the drawn arm moves here, never the real one.</p>' +
    '<details><summary>What the picture leaves out</summary><p class="labnote">The move is the arm\'s own plan, and ' +
    '1× its own speed. The real arm also stops to look, and its camera then puts each grip right by a few mm. The ' +
    'drawn arm passes through the pieces, and each stands at the middle of its square, as the game has it.</p>' +
    '</details></div></div>';
  column.prepend(panel);
  panel.querySelector('[data-board-close]').addEventListener('click', close);
  const heading = panel.querySelector('#h-board');
  const says = panel.querySelector('[data-board-says]');
  const notes = panel.querySelector('[data-board-notes]');
  const look = panel.querySelector('[data-board-look]');

  const group = new THREE.Group();
  group.name = 'the real board';
  group.matrixAutoUpdate = false;
  base.add(group);
  const wood = new THREE.MeshStandardMaterial({ color: WOOD, roughness: 0.7 });
  const materials = {
    white: new THREE.MeshStandardMaterial({ color: 0xe8cf9c, roughness: 0.5 }),
    black: new THREE.MeshStandardMaterial({ color: 0x2b1d16, roughness: 0.5 }),
  };
  let block = null, blockIs = '', shown = '', lookQ = null, drawn = false, lab = false;
  const pieces = new THREE.Group();
  group.add(pieces);
  const planned = plannedMove({ THREE, tool, group, pieces, panel, changed, drive, press });
  const vec = (a) => new THREE.Vector3(...a);

  function draw(is) {
    const b = is.board;
    // The group's own frame: x along the files (a to h), y along the ranks
    // (1 to 8), z up, from the middle of the board's top.
    group.matrix.makeBasis(vec(b.file_axis), vec(b.rank_axis), vec(b.up)).setPosition(vec(b.centre));
    group.matrixWorldNeedsUpdate = true;
    const size = JSON.stringify([b.square, b.border, b.thickness]);
    if (size !== blockIs) {
      if (block) {
        group.remove(block);
        block.geometry.dispose();
        block.material[4].map.dispose();
        block.material[4].dispose();
      }
      const side = 8 * b.square + 2 * b.border;
      const top = new THREE.MeshStandardMaterial({ map: topPicture(THREE, b.square, b.border), roughness: 0.6 });
      // A box's sides in order: +x -x +y -y +z -z. The picture is on +z, its u along x, its v along y.
      block = new THREE.Mesh(new THREE.BoxGeometry(side, side, b.thickness), [wood, wood, wood, wood, top, wood]);
      block.position.z = -b.thickness / 2;
      block.castShadow = block.receiveShadow = true;
      group.add(block);
      blockIs = size;
    }
    for (const p of [...pieces.children]) {
      pieces.remove(p);
      p.traverse((m) => { if (m.geometry) m.geometry.dispose(); });
    }
    base.updateMatrixWorld(true);
    // The board's corners, and what stands beside it, or is to be put there.
    const half = 4 * b.square + b.border;
    const beside = [...is.pieces.filter((p) => !p.square).map((p) => p.at),
                    ...(is.plan ? is.plan.steps : []).filter((step) => !step.to).map((step) => step.stands)];
    const corners = [[-1, -1], [-1, 1], [1, -1], [1, 1]].map(([x, y]) => vec([x * half, y * half, 0]));
    seen([...corners.map((at) => at.applyMatrix4(group.matrixWorld)),
          ...beside.map((at) => vec(at).applyMatrix4(base.matrixWorld))]);
    const toBoard = group.matrix.clone().invert();
    for (const p of is.pieces) {
      const mesh = pieceOf(THREE, p, materials);
      mesh.position.copy(vec(p.at).applyMatrix4(toBoard));
      mesh.userData = { square: p.square, stood: mesh.position.clone() };
      pieces.add(mesh);
    }
    lookQ = Object.keys(is.look_q || {}).length ? is.look_q : null;
    look.hidden = !lookQ || !!is.plan || lab;
    notes.hidden = false;
    drawn = true;
  }

  function words(is) {
    if (lab) {
      return is.plan ? '' : {
        you: ['Your move, on the ', chessPage(), '.'],
        works: ['The arm is working out its move.'],
        arm: ['The arm\'s move waits for you on the ', chessPage(), '.'],
        over: [`${is.over} The next game starts on the `, chessPage(), '.'],
      }[is.turn];
    }
    const at = (is.seen.at || '').replace('T', ' ');
    const n = is.pieces.filter((p) => p.square).length, taken = is.pieces.length - n;
    return `${is.mode === 'fake' ? 'The pretend arm\'s board. ' : ''}` +
      `Where the wrist camera ${is.seen.by_look ? 'last found' : 'measured'} it${at ? `, ${at}` : ''}` +
      `${is.seen.rms_mm ? `, its corners fitting to ${is.seen.rms_mm} mm` : ''}. ` +
      `${n} ${n === 1 ? 'piece' : 'pieces'}${taken ? `, and ${taken} taken beside it` : ''}.` +
      `${is.busy && !is.plan ? ' The arm is at work: a piece it is moving is drawn where the game last had it.' : ''}` +
      `${is.held ? ' A stopped move left a piece in the real jaw; it is drawn where the game last had it.' : ''}`;
  }

  let asking = null, timer = 0;
  function ask() {
    clearTimeout(timer);
    asking ??= asked().then(() => {
      asking = null;
      timer = setTimeout(ask, lab ? LAB_MS : EVERY_MS);
    });
    return asking;
  }

  async function asked() {
    try {
      const res = await fetch(FROM, { cache: 'no-store' });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const text = await res.text();
      if (text !== shown) {
        const is = JSON.parse(text);
        lab = is.mode === 'lab';
        heading.textContent = lab ? 'The board' : 'The real board';
        group.visible = !is.problem;
        if (is.problem) {
          says.textContent = is.problem;
          notes.hidden = look.hidden = true;
        } else {
          draw(is);
          says.replaceChildren(...[words(is)].flat());
        }
        planned.given(is.plan || null, is.mode, is.times);
        if (is.arm_q && !is.plan) drive(is.arm_q, true);        // where its last move left it
        shown = text;
        changed();
      }
    } catch (e) {
      // Kept as it was last, and said so: a board gone from the picture would look taken off the table.
      shown = '';
      lab = false;
      planned.gone();
      changed();
      says.textContent = drawn ? 'The chess app does not answer: this is the board as it last said.'
        : 'The chess app does not answer. Start it with "make chess-app" and open its Lab link.';
      console.warn('the real board:', e);
    }
  }

  // A button of the lab's own arm. The app takes it only while that is the arm it is set to.
  async function press(path, body = {}) {
    let problem = '';
    try {
      const res = await fetch(path, {
        method: 'POST', body: JSON.stringify(body),
        headers: { 'Content-Type': 'application/json', 'X-Chess-App': '1', 'X-Chess-Arm': 'lab' },
      });
      if (!res.ok) problem = (await res.json()).error;
    } catch (e) {
      problem = 'The chess app did not answer.';
    }
    await asking;                     // that answer may be from before
    await ask();
    if (problem) says.textContent = problem;
  }

  look.addEventListener('click', () => { if (lookQ) pose(lookQ); });
  ask();
  return planned.taken;
}
