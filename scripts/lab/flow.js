// Copyright 2026 3VN Systems
// SPDX-License-Identifier: Apache-2.0
//
// The build-up panel on flow.html: how a vision-language-action model
// produces one action, then that action followed down to the servo bus.
//
// The steps are NOT in this file. They are the page's own list
// (<ol class="flow-list">, written by scripts/build_flow.py from
// course/flow.yaml), which is also the whole page without JavaScript; this
// script walks it, so the two cannot say different things. Each item names
// its picture in data-picture, and what each picture is made from is that
// list's one-line description, which is also its caption here.
//
// Data comes only from lab.flowApi (lab.js): joint targets and angles, the
// profile's servo calibration, the SYNC WRITE packet, and the sorting
// policy's next plan. It reads, it never drives the arm. Page text is set
// with textContent only; the canvas is drawn, not parsed.
//
// What is real and what is not is the step's tag, and the drawings keep
// to it: only `real` pictures draw the lab's own numbers as themselves.
// The refinement (step 8) runs NO model: it draws the straight line
// A^tau = tau*A + (1 - tau)*eps from seeded noise to the scripted plan,
// the path a perfectly trained model's velocity field would trace. The
// facts about pi0 are from section IV of arXiv 2410.24164 (flow.yaml).

const lab = document.getElementById('lab');
const panel = document.getElementById('flow-panel');
const items = [...document.querySelectorAll('.flow-list .flow-item')];

const CHUNK = 50;           // actions per chunk (the paper's H)
const REFINE = 10;          // Euler steps of 0.1, from tau = 0 to 1
const ROWS = 6;             // joints, including the gripper
const reduced = window.matchMedia('(prefers-reduced-motion: reduce)');
const ANIMATED = new Set(['rewind', 'controller', 'servo']);
const LIVE = new Set(['targets', 'state']);        // redrawn while shown: the arm may move
const DOM_PICTURES = new Set(['counts', 'packet']);

if (lab && panel && items.length) start();

function start() {
  const steps = items.map((li) => {
    const say = li.querySelector('.flow-say');
    const link = li.querySelector('.flow-cite a');
    return {
      li,
      say: say.firstChild.nodeValue.replace(/\s*you get\s*$/, ''),
      get: say.querySelector('b').textContent,
      tag: li.querySelector('.flow-tag').textContent,
      picture: li.dataset.picture,
      about: li.querySelector('.flow-pic').textContent,
      cite: link ? {
        text: link.textContent,
        href: link.href,
        section: li.querySelector('.flow-cite').textContent.replace(/^.*?section\s*/, '').replace(/\.$/, ''),
      } : null,
    };
  });

  let api = lab.flowApi || null;
  let at = 0;
  let plan = null;          // the chunk, fetched on entering step 1; null when there is none
  let refineAt = 0;         // 0..REFINE
  let timer = 0;            // the refinement's steps
  let poll = 0;             // the live pictures' redraw
  let raf = 0;              // the animation in progress
  let progress = 1;         // 0..1 through the step's own animation

  // ---- helpers
  function el(tag, cls) {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    return e;
  }
  function button(label, cls) {
    const b = el('button', cls);
    b.type = 'button';
    b.textContent = label;
    return b;
  }
  function clear(node) { while (node.firstChild) node.removeChild(node.firstChild); }
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  const deg = (r) => `${((r * 180) / Math.PI).toFixed(1)}°`;
  const short = (n) => n.replace('shoulder_', '').replace('_flex', '').replace('wrist_', '').replace('gripper', 'grip');
  const easeOut = (t) => 1 - (1 - t) ** 3;
  // Seeded, so the grey strip and the noise are the same on every visit:
  // they are drawings of an idea, not measurements.
  function rng(seed) {
    let a = seed >>> 0;
    return () => {
      a = (a + 0x6d2b79f5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  function gaussians(seed, n) {
    const r = rng(seed);
    return Array.from({ length: n }, () => {
      const u = Math.max(r(), 1e-9);
      return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * r());
    });
  }
  const NOISE = gaussians(0x3d7a1, ROWS * CHUNK);                 // [joint * CHUNK + slot]
  const PROJECTION = gaussians(0x51ced, ROWS * 16).map((v) => v / Math.sqrt(ROWS));
  const BIAS = gaussians(0x7b1a5, 16).map((v) => v * 0.4);
  // The refinement's path, tau = 0 the noise, tau = 1 the plan. The same
  // formula as build_flow.path_at, which scripts/test_flow.py checks.
  const along = (a, e, tau) => tau * a + (1 - tau) * e;

  // ---- the panel's own DOM
  const bar = el('div', 'flow-bar');
  const back = button('Back');
  const next = button('Next', 'primary');
  const rewind = button('Rewind');
  rewind.title = 'Rewind: play the chunk back to its first action, one target angle per joint';
  const pos = el('span', 'flow-pos');
  bar.append(back, next, rewind, pos);
  const sentence = el('p', 'flow-sentence');
  const meta = el('p', 'flow-meta');
  const nolab = el('p', 'flow-nolab');
  const extra = el('div', 'flow-extra');
  const figure = el('figure', 'flow-fig');
  const canvas = document.createElement('canvas');
  canvas.setAttribute('role', 'img');
  const table = el('div', 'flow-dom');
  const caption = el('figcaption');
  const announce = el('div', 'vh');
  announce.setAttribute('aria-live', 'polite');
  figure.append(canvas, table, caption);
  panel.append(bar, sentence, meta, nolab, extra, figure, announce);
  panel.hidden = false;

  const ctx = canvas.getContext('2d');
  let W = 320;
  let H = 200;
  let C = null;
  function fit() {
    const w = Math.max(240, Math.floor(figure.clientWidth || 320));
    const h = Math.round(Math.min(440, Math.max(250, w * 0.62)));
    const dpr = window.devicePixelRatio || 1;
    if (w === W && h === H && canvas.width === Math.round(w * dpr)) return;
    W = w;
    H = h;
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
    canvas.style.height = `${h}px`;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
  }

  // The site's colours, read each time so a theme change shows at once.
  function colours() {
    const s = getComputedStyle(document.body);
    const g = (n) => s.getPropertyValue(n).trim();
    const m = /^#([0-9a-f]{6})$/i.exec(g('--bg'));
    const dark = m ? parseInt(m[1].slice(0, 2), 16) < 128 : false;
    const hue = (h) => `hsl(${h} 62% ${dark ? 68 : 36}%)`;
    return {
      ink: g('--ink'), dim: g('--dim'), violet: g('--violet'), line: g('--line'),
      sunken: g('--sunken'), good: g('--good'), dark,
      joint: [210, 28, 150, 275, 175, 330].map(hue),
    };
  }
  const DASH = [[], [6, 3], [2, 3], [9, 3, 2, 3], [], [4, 2]];
  const SANS = 'ui-sans-serif, system-ui, sans-serif';
  const MONO = 'ui-monospace, Menlo, Consolas, monospace';

  function put(s, x, y, o = {}) {
    ctx.font = `${o.weight || 'normal'} ${o.size || 12}px ${o.mono ? MONO : SANS}`;
    ctx.fillStyle = o.color || C.ink;
    ctx.textAlign = o.align || 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(s, x, y);
  }
  function wrapText(s, x, y, width, size, color) {
    ctx.font = `${size}px ${SANS}`;
    let line = '';
    let yy = y;
    for (const word of s.split(' ')) {
      const test = line ? `${line} ${word}` : word;
      if (ctx.measureText(test).width > width && line) {
        put(line, x, yy, { size, color });
        line = word;
        yy += size * 1.4;
      } else {
        line = test;
      }
    }
    if (line) put(line, x, yy, { size, color });
  }
  function rule(x0, y0, x1, y1, color, w = 1, dash = []) {
    ctx.strokeStyle = color;
    ctx.lineWidth = w;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(x0, y0);
    ctx.lineTo(x1, y1);
    ctx.stroke();
    ctx.setLineDash([]);
  }
  const names = () => (api ? api.joints() : []);
  const waiting = () => wrapText('Waiting for the simulation above to load.', 16, H / 2 - 10, W - 32, 13.5, C.dim);
  function noPlan() {
    wrapText('There is no plan to read right now: every block is already where the prompt says, or one is out of the arm’s reach. Press Reset in the scene above, then go Back to the first step and Next again.',
             16, H / 2 - 36, W - 32, 13.5, C.dim);
  }

  // ---- the plot the chunk pictures share: six lines over the actions
  const planBox = () => ({ x: 44, y: 16, w: Math.max(120, W - 44 - 66), h: H - 16 - 30 });
  const planSeries = () => names().map((_, j) => plan.map((p) => p[j]));
  function span(series) {
    let lo = Infinity;
    let hi = -Infinity;
    for (const s of series) for (const v of s) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    const pad = (hi - lo) * 0.08 || 0.1;
    return [lo - pad, hi + pad];
  }
  function plot(series, [lo, hi], box, opt = {}) {
    const { x, y, w, h } = box;
    const sy = (v) => y + h - ((v - lo) / (hi - lo || 1)) * h;
    ctx.fillStyle = C.sunken;
    ctx.fillRect(x, y, w, h);
    if (lo < 0 && hi > 0) rule(x, sy(0), x + w, sy(0), C.line, 1, [3, 3]);
    series.forEach((s, j) => {
      ctx.strokeStyle = C.joint[j];
      ctx.lineWidth = 1.8;
      ctx.setLineDash(DASH[j]);
      ctx.beginPath();
      s.forEach((v, i) => {
        const px = x + (i / (CHUNK - 1)) * w;
        if (i === 0) ctx.moveTo(px, sy(v)); else ctx.lineTo(px, sy(v));
      });
      ctx.stroke();
      ctx.setLineDash([]);
      if (opt.labels) {
        put(short(names()[j] || ''), x + w + 6, clamp(sy(s[s.length - 1]) + (j - 2.5) * 1.5, y + 6, y + h - 6),
            { size: 11, color: C.joint[j] });
      }
    });
    if (opt.axes !== false) {
      put(hi.toFixed(1), x - 5, y + 6, { size: 10.5, align: 'right', color: C.dim, mono: true });
      put(lo.toFixed(1), x - 5, y + h - 6, { size: 10.5, align: 'right', color: C.dim, mono: true });
      put('rad', x - 5, y + h / 2, { size: 10.5, align: 'right', color: C.dim, mono: true });
      put('action 1', x, y + h + 14, { size: 11, color: C.dim });
      put(`action ${CHUNK}`, x + w, y + h + 14, { size: 11, color: C.dim, align: 'right' });
    }
  }

  // Rows of "name, a track, the value": the targets, and the first action.
  function rowsOf(rows, title, left = 12) {
    const x0 = left + 96;
    const w = Math.max(80, W - x0 - 84);
    const top = 26;
    const lane = (H - top - 12) / rows.length;
    put(title, left, 12, { size: 11.5, color: C.dim });
    put('−180°', x0, 12, { size: 10.5, color: C.dim, mono: true });
    put('+180°', x0 + w, 12, { size: 10.5, color: C.dim, mono: true, align: 'right' });
    rows.forEach(([name, v], j) => {
      const y = top + lane * j + lane / 2;
      put(name.replace('_', ' '), left, y, { size: 12, color: C.joint[j] });
      rule(x0, y, x0 + w, y, C.line, 3);
      rule(x0 + w / 2, y - 6, x0 + w / 2, y + 6, C.dim);
      ctx.fillStyle = C.joint[j];
      ctx.beginPath();
      ctx.arc(x0 + w * (0.5 + clamp(v / (2 * Math.PI), -0.5, 0.5)), y, 6, 0, 2 * Math.PI);
      ctx.fill();
      put(deg(v), x0 + w + 10, y, { size: 12, mono: true });
    });
  }

  // The first action: the chunk's first row, or, with no plan, the targets now.
  function firstAction() {
    if (!api) return null;
    if (plan && plan.length) return Object.fromEntries(names().map((n, j) => [n, plan[0][j]]));
    return api.targets();
  }
  function countOf(cal, n, rad) {
    const sv = cal.servos[n];
    const per = (2 * Math.PI) / cal.counts_per_turn;
    return clamp(Math.round(sv.zero_count + (sv.direction * rad) / per), 0, cal.counts_per_turn - 1);
  }

  // ---- the pictures: each draws the canvas, or fills `table`
  const PICTURES = {
    targets() {
      if (!api) return waiting();
      const t = api.targets();
      return rowsOf(names().map((n) => [n, t[n]]), 'target angle');
    },
    chunk() {
      if (!api) return waiting();
      if (!plan) return noPlan();
      const s = planSeries();
      return plot(s, span(s), planBox(), { labels: true });
    },
    state() {
      if (!api) return waiting();
      const a = api.angles();
      const n = names();
      const x0 = 34;
      const w = W - x0 - 10;
      const h = H - 54;
      const mid = 18 + h / 2;
      rule(x0, mid, x0 + w, mid, C.line);
      put('+', 14, 24, { color: C.dim, size: 14 });
      put('−', 14, 18 + h - 6, { color: C.dim, size: 14 });
      const slot = w / n.length;
      n.forEach((name, j) => {
        const v = clamp(a[name] / Math.PI, -1, 1) * (h / 2);
        const cx = x0 + slot * (j + 0.5);
        ctx.fillStyle = C.joint[j];
        ctx.fillRect(cx - slot * 0.28, v >= 0 ? mid - v : mid, slot * 0.56, Math.max(1.5, Math.abs(v)));
        put(deg(a[name]), cx, v >= 0 ? mid - v - 9 : mid - v + 11, { size: 10.5, align: 'center', mono: true });
        put(short(name), cx, H - 16, { size: 11, align: 'center', color: C.dim });
      });
      put('signed angle, −180° to +180°', x0, H - 34, { size: 10.5, color: C.dim });
    },
    projection() {
      if (!api) return waiting();
      const a = api.angles();
      const n = names();
      const bx = 18;
      const bw = Math.min(190, W * 0.55);
      const base = H - 40;
      const top = 24;
      const mid = (base + top) / 2;
      const slot = bw / n.length;
      const tops = [];
      n.forEach((name, j) => {
        const v = clamp(a[name] / Math.PI, -1, 1);
        const h = Math.abs(v) * (base - top) * 0.5;
        const cx = bx + slot * (j + 0.5);
        ctx.fillStyle = C.joint[j];
        ctx.fillRect(cx - slot * 0.3, v >= 0 ? mid - h : mid, slot * 0.6, Math.max(1.5, h));
        tops.push(cx);
        put(short(name), cx, base + 16, { size: 10.5, align: 'center', color: C.dim });
      });
      put('state', bx + bw / 2, 10, { size: 11, align: 'center', color: C.dim });
      const cells = 16;
      const sx = bx + bw + 40;
      const sw = Math.max(60, W - sx - 12);
      const cw = sw / cells;
      const sy = mid - 12;
      // Weights and a bias, both seeded: with the arm at home every angle
      // is zero, and without a bias every cell would be the same grey.
      const vals = Array.from({ length: cells }, (_, k) =>
        n.reduce((t, name, j) => t + PROJECTION[j * cells + k] * a[name], BIAS[k]));
      const big = Math.max(...vals.map(Math.abs), 1e-6);
      ctx.strokeStyle = C.dim;
      ctx.lineWidth = 0.8;
      n.forEach((name, j) => {
        for (let k = 0; k < cells; k += 1) {
          ctx.globalAlpha = Math.min(0.55, Math.abs(PROJECTION[j * cells + k]) * 0.5);
          ctx.beginPath();
          ctx.moveTo(tops[j], mid);
          ctx.lineTo(sx + cw * (k + 0.5), sy + 12);
          ctx.stroke();
        }
      });
      ctx.globalAlpha = 1;
      vals.forEach((v, k) => {
        const g = Math.round(128 + (v / big) * 100 * (C.dark ? 1 : -1));
        ctx.fillStyle = `rgb(${g},${g},${g})`;
        ctx.fillRect(sx + cw * k + 0.5, sy, cw - 1, 24);
      });
      put('state token', sx + sw / 2, sy - 12, { size: 11, align: 'center', color: C.dim });
      put('one vector', sx + sw / 2, sy + 40, { size: 11, align: 'center', color: C.dim });
    },
    experts() {
      const bigW = Math.max(120, W * 0.52);
      const smallW = bigW / 10;       // widths in proportion: about 3B to about 300M
      const top = 30;
      const h = H - 80;
      const x1 = 24;
      const x2 = x1 + bigW + 28;
      ctx.fillStyle = C.sunken;
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = C.dim;
      ctx.fillRect(x1, top, bigW, h);
      ctx.strokeRect(x1, top, bigW, h);
      ctx.strokeStyle = C.violet;
      ctx.fillRect(x2, top, smallW, h);
      ctx.strokeRect(x2, top, smallW, h);
      put('about 3B', x1 + bigW / 2, top + h / 2 - 8, { size: 16, align: 'center', weight: 'bold' });
      put('vision-language model', x1 + bigW / 2, top + h / 2 + 12, { size: 12, align: 'center', color: C.dim });
      put('about 300M', x2 + smallW / 2, top + h + 16, { size: 12, align: 'center', color: C.violet, weight: 'bold' });
      put('action expert', x2 + smallW / 2, top + h + 32, { size: 12, align: 'center', color: C.dim });
      ctx.fillStyle = C.dim;
      ctx.fillRect(x2 + smallW + 22, top + h / 2 - 6, 22, 12);
      rule(x2 + smallW + 22, top + h / 2, x2 + smallW + 2, top + h / 2, C.dim, 1.5);
      put('state token', x2 + smallW + 22, top + h / 2 - 16, { size: 11, color: C.dim });
      put('widths in proportion', x1, H - 8, { size: 11, color: C.dim });
    },
    noise() {
      const x = 44;
      const w = W - x - 12;
      const y = 22;
      const h = H - 70;
      const cw = w / CHUNK;
      const ch = h / ROWS;
      for (let j = 0; j < ROWS; j += 1) {
        for (let i = 0; i < CHUNK; i += 1) {
          const v = clamp(NOISE[j * CHUNK + i] / 2.5, -1, 1);
          ctx.globalAlpha = 0.18 + 0.82 * Math.abs(v);
          ctx.fillStyle = v >= 0 ? C.violet : C.good;
          ctx.fillRect(x + i * cw + 0.3, y + j * ch + 0.3, Math.max(1, cw - 0.6), ch - 0.6);
        }
      }
      ctx.globalAlpha = 1;
      for (let j = 0; j < ROWS; j += 1) {
        put(short(names()[j] || `joint ${j + 1}`), x - 5, y + j * ch + ch / 2, { size: 10.5, align: 'right', color: C.dim });
      }
      put('slot 1', x, y + h + 13, { size: 11, color: C.dim });
      put(`slot ${CHUNK}`, x + w, y + h + 13, { size: 11, color: C.dim, align: 'right' });
      put('one slot per future action, each filled with noise', x, H - 10, { size: 11, color: C.dim });
    },
    attention() {
      const sx = 14;
      const sw = W - 28;
      const sy = H * 0.52;
      const cw = sw / CHUNK;
      ctx.fillStyle = C.violet;
      for (let i = 0; i < CHUNK; i += 1) {
        ctx.globalAlpha = 0.25 + 0.5 * Math.abs(clamp(NOISE[i] / 2.5, -1, 1));
        ctx.fillRect(sx + i * cw + 0.3, sy, Math.max(1, cw - 0.6), 18);
      }
      // Arcs between slots: they read each other, in both directions.
      ctx.strokeStyle = C.violet;
      ctx.globalAlpha = 0.5;
      ctx.lineWidth = 1;
      for (const [a, b] of [[3, 20], [10, 40], [25, 46], [7, 33], [15, 28], [1, 44]]) {
        const xa = sx + cw * (a + 0.5);
        const xb = sx + cw * (b + 0.5);
        const dy = sy + 18 + (xb - xa) * 0.28;
        ctx.beginPath();
        ctx.moveTo(xa, sy + 18);
        ctx.bezierCurveTo(xa, dy, xb, dy, xb, sy + 18);
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
      const prompt = document.querySelector('.sort-prompt q');
      const text = prompt && prompt.textContent ? `“${prompt.textContent.slice(0, 22)}…”` : 'the instruction';
      const bw = Math.min(sw * 0.3, 120);
      for (const [label, f] of [['camera picture', 0.17], [text, 0.5], ['state token', 0.83]]) {
        const cx = sx + sw * f;
        ctx.fillStyle = C.sunken;
        ctx.strokeStyle = C.dim;
        ctx.lineWidth = 1.2;
        ctx.fillRect(cx - bw / 2, 12, bw, 24);
        ctx.strokeRect(cx - bw / 2, 12, bw, 24);
        put(label, cx, 24, { size: 10.5, align: 'center' });
        ctx.globalAlpha = 0.35;
        for (let i = 0; i < CHUNK; i += 3) {
          rule(cx, 36, sx + cw * (i + 0.5), sy, C.dim);
        }
        ctx.globalAlpha = 1;
      }
      put('the slots read each other, in both directions', W / 2, H - 12, { size: 11.5, align: 'center', color: C.dim });
    },
    refine() {
      if (!api) return waiting();
      if (!plan) return noPlan();
      const A = planSeries();
      const tau = refineAt / REFINE;
      const cur = A.map((s, j) => s.map((a, i) => along(a, NOISE[j * CHUNK + i], tau)));
      const noise = A.map((_, j) => NOISE.slice(j * CHUNK, (j + 1) * CHUNK));
      const box = planBox();
      box.h -= 26;
      plot(cur, span(A.concat(noise)), box, { labels: true });
      const y = box.y + box.h + 34;
      for (let k = 1; k <= REFINE; k += 1) {
        ctx.beginPath();
        ctx.arc(box.x + ((k - 0.5) / REFINE) * box.w, y, 5, 0, 2 * Math.PI);
        ctx.strokeStyle = C.violet;
        ctx.fillStyle = C.violet;
        ctx.lineWidth = 1.4;
        if (k <= refineAt) ctx.fill();
        ctx.stroke();
      }
      put(`τ=${tau.toFixed(1)}`, 4, y, { size: 11, mono: true, color: C.violet });
    },
    rewind() {
      const a = firstAction();
      if (!a) return waiting();
      if (plan && progress < 1) {
        const s = planSeries();
        const box = planBox();
        box.w = Math.max(8, box.w * (1 - progress));   // the chunk squeezed toward its first action
        ctx.globalAlpha = 1 - progress * 0.6;
        plot(s, span(s), box, { axes: false });
      }
      ctx.globalAlpha = Math.max(0.15, progress);
      rowsOf(names().map((n) => [n, a[n]]), 'first action');
      ctx.globalAlpha = 1;
      put('↺ rewind', W - 12, 12, { size: 12, color: C.violet, align: 'right', weight: 'bold' });
    },
    controller() {
      const a = firstAction();
      if (!a) return waiting();
      const hz = Number(panel.dataset.hz) || 0;
      if (!hz) return wrapText('This build has no controller rate to draw.', 16, H / 2, W - 32, 13.5, C.dim);
      const from = api.angles();
      const n = names();
      const top = 28;
      const lane = (H - top - 10) / n.length;
      const x0 = 84;
      const w = W - x0 - 12;
      const ticks = hz + 1;                       // one second, drawn
      put(`${hz} Hz: a tick every ${(1000 / hz).toFixed(0)} ms, over one second`, 6, 12, { size: 11.5, color: C.dim });
      const quintic = (t) => 10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5;   // at rest at both ends
      n.forEach((name, j) => {
        const y0 = top + lane * j;
        const lo = from[name];
        const d = a[name] - lo;
        const ly = (v) => (Math.abs(d) < 1e-6 ? y0 + lane / 2
          : y0 + lane - 4 - ((v - Math.min(lo, a[name])) / Math.abs(d)) * (lane - 8));
        rule(x0, y0 + lane - 1, x0 + w, y0 + lane - 1, C.line);
        put(short(name), 6, y0 + lane / 2 - 6, { size: 11, color: C.joint[j] });
        const one = (r) => ((r * 180) / Math.PI).toFixed(1);
        put(`${one(lo)}→${one(a[name])}°`, 6, y0 + lane / 2 + 7, { size: 9.5, color: C.dim, mono: true });
        ctx.fillStyle = C.joint[j];
        for (let k = 0; k < ticks; k += 1) {
          const t = k / (ticks - 1);
          if (t > progress + 1e-9) break;
          ctx.beginPath();
          ctx.arc(x0 + t * w, ly(lo + d * quintic(t)), 1.7, 0, 2 * Math.PI);
          ctx.fill();
        }
      });
      rule(x0 + progress * w, top, x0 + progress * w, H - 10, C.violet, 1.2, [3, 3]);
    },
    servo() {
      const a = firstAction();
      if (!a) return waiting();
      const cal = api.calibration();
      const from = api.angles();
      const n = names().filter((name) => cal.servos[name]);
      if (!n.length) return wrapText('This robot’s profile names no bus servos.', 16, H / 2, W - 32, 13.5, C.dim);
      // The joint that moves most, so the needle has somewhere to go.
      const name = n.reduce((best, k) => (Math.abs(a[k] - from[k]) > Math.abs(a[best] - from[best]) ? k : best), n[0]);
      const N = cal.counts_per_turn;
      const c0 = countOf(cal, name, from[name]);
      const c1 = countOf(cal, name, a[name]);
      const cur = c0 + (c1 - c0) * easeOut(progress);
      const R = Math.min(W * 0.26, H * 0.34);
      const cx = R + 30;
      const cy = H / 2;
      const ang = (c) => -Math.PI / 2 + (2 * Math.PI * c) / N;
      const polar = (c, r) => [cx + Math.cos(ang(c)) * r, cy + Math.sin(ang(c)) * r];
      ctx.strokeStyle = C.dim;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(cx, cy, R, 0, 2 * Math.PI);
      ctx.stroke();
      for (let c = 0; c < N; c += 64) {
        const major = c % 1024 === 0;
        const [x1, y1] = polar(c, R - (major ? 10 : 5));
        const [x2, y2] = polar(c, R);
        rule(x1, y1, x2, y2, C.dim, major ? 1.6 : 1);
        if (major) {
          const [tx, ty] = polar(c, R + 15);
          put(String(c), tx, ty, { size: 10.5, align: 'center', color: C.dim, mono: true });
        }
      }
      const [gx, gy] = polar(c1, R - 2);
      ctx.fillStyle = C.violet;
      ctx.beginPath();
      ctx.arc(gx, gy, 5, 0, 2 * Math.PI);
      ctx.fill();
      const [nx, ny] = polar(cur, R - 8);
      rule(cx, cy, nx, ny, C.ink, 2.4);
      ctx.fillStyle = C.ink;
      ctx.beginPath();
      ctx.arc(cx, cy, 4, 0, 2 * Math.PI);
      ctx.fill();
      const tx = cx + R + 40;
      put(`${short(name)} servo`, tx, cy - 54, { size: 13, weight: 'bold' });
      put(`now ${Math.round(cur)}`, tx, cy - 32, { size: 12, mono: true });
      put(`goal ${c1}`, tx, cy - 14, { size: 12, mono: true, color: C.violet });
      wrapText(`${N} counts to a turn, ${(360 / N).toFixed(3)}° each. The servo compares its encoder with the goal and drives its motor until they match.`,
               tx, cy + 10, Math.max(80, W - tx - 8), 11.5, C.dim);
    },
    counts() {
      const a = firstAction();
      if (!a) return (table.textContent = 'Waiting for the simulation above to load.');
      const cal = api.calibration();
      const formula = el('p', 'flow-formula');
      formula.textContent = `count = zero + direction × angle ÷ (2π ÷ ${cal.counts_per_turn}), kept from 0 to ${cal.counts_per_turn - 1}. Zero and direction are the profile’s, and assumed: no arm has been measured.`;
      const t = el('table', 'flow-counts');
      const row = (cells, tag) => {
        const tr = el('tr');
        for (const c of cells) {
          const cell = el(tag || 'td');
          if (c instanceof Node) cell.append(c); else cell.textContent = c;
          tr.append(cell);
        }
        t.append(tr);
      };
      row(['joint', 'angle', 'zero', 'direction', 'count', ''], 'th');
      names().forEach((name, j) => {
        if (!cal.servos[name]) return;
        const sv = cal.servos[name];
        const count = countOf(cal, name, a[name]);
        const track = el('span', 'flow-track');
        const fill = el('i');
        fill.style.width = `${(100 * count) / (cal.counts_per_turn - 1)}%`;
        fill.style.background = C.joint[j];
        track.append(fill);
        row([name.replace('_', ' '), `${a[name].toFixed(3)} rad`, String(sv.zero_count),
             sv.direction > 0 ? '+1' : '−1', String(count), track]);
      });
      clear(table);
      table.append(formula, t);
    },
    packet() {
      const a = firstAction();
      clear(table);
      if (!a) return (table.textContent = 'Waiting for the simulation above to load.');
      const hex = api.packetFor(a);
      if (!/^[0-9A-F]{2}( [0-9A-F]{2})*$/.test(hex)) return (table.textContent = hex);
      const bytes = hex.split(' ');
      const row = el('p', 'flow-bytes');
      row.setAttribute('role', 'img');
      row.setAttribute('aria-label', `SYNC WRITE packet, ${bytes.length} bytes: ${hex}`);
      const head = ['header', 'header', 'id', 'length', 'inst', 'reg', 'reglen'];
      const used = new Set();
      bytes.forEach((b, i) => {
        let field = head[i];
        if (!field) field = i === bytes.length - 1 ? 'sum' : ['sid', 'lo', 'hi'][(i - head.length) % 3];
        used.add(field);
        const s = el('span', `byte f-${field}`);
        s.textContent = b;
        row.append(s);
      });
      const key = el('p', 'flow-legend');
      const LABELS = { header: 'header FF FF', id: 'broadcast id', length: 'length', inst: 'SYNC WRITE',
                       reg: 'register 42', reglen: 'bytes per servo', sid: 'servo id',
                       lo: 'count, low byte', hi: 'count, high byte', sum: 'checksum' };
      for (const f of Object.keys(LABELS)) {
        if (!used.has(f)) continue;
        const k = el('span', `byte f-${f}`);
        k.textContent = LABELS[f];
        key.append(k);
      }
      table.append(row, key);
    },
  };

  function draw() {
    C = colours();
    const step = steps[at];
    ctx.clearRect(0, 0, W, H);
    const dom = DOM_PICTURES.has(step.picture);
    canvas.hidden = dom;
    table.hidden = !dom;
    PICTURES[step.picture]();
    canvas.setAttribute('aria-label', `${step.about} ${labelFor(step)}`.trim());
  }
  // What a reader of the canvas would otherwise miss: the numbers drawn.
  function labelFor(step) {
    if (!api) return '';
    const spoken = (v) => names().map((n) => `${n.replace('_', ' ')} ${deg(v[n])}`).join(', ') + '.';
    if (step.picture === 'targets') return spoken(api.targets());
    if (step.picture === 'state') return spoken(api.angles());
    if (step.picture === 'rewind' && firstAction()) return `First action: ${spoken(firstAction())}`;
    if (step.picture === 'refine') return `Step ${refineAt} of ${REFINE}, tau ${(refineAt / REFINE).toFixed(1)}.`;
    return '';
  }

  // ---- motion
  function stopMotion() {
    clearInterval(timer);
    clearInterval(poll);
    cancelAnimationFrame(raf);
    timer = 0;
    poll = 0;
    raf = 0;
  }
  function play(ms) {
    if (reduced.matches) return;       // the finished picture, no motion
    const t0 = performance.now();
    const frame = (now) => {
      progress = clamp((now - t0) / ms, 0, 1);
      draw();
      if (progress < 1) raf = requestAnimationFrame(frame);
    };
    progress = 0;
    raf = requestAnimationFrame(frame);
  }
  let slider = null;
  let readout = null;
  function syncSlider() {
    if (!slider) return;
    slider.value = String(refineAt);
    readout.textContent = `τ = ${(refineAt / REFINE).toFixed(1)}, step ${refineAt} of ${REFINE}`;
  }
  function playRefine() {
    clearInterval(timer);
    timer = 0;
    refineAt = reduced.matches ? REFINE : 0;
    syncSlider();
    draw();
    if (reduced.matches) return;
    timer = setInterval(() => {
      refineAt += 1;
      syncSlider();
      draw();
      if (refineAt >= REFINE) { clearInterval(timer); timer = 0; }
    }, 520);
  }
  function buildExtra(step) {
    clear(extra);
    slider = null;
    if (step.picture !== 'refine') return;
    // A slider as well as the animation: a step at a time, by keyboard, and
    // the only way to move through it with reduced motion on.
    const label = el('label');
    label.append('Refinement step ');
    slider = document.createElement('input');
    slider.type = 'range';
    slider.min = '0';
    slider.max = String(REFINE);
    slider.step = '1';
    slider.addEventListener('input', () => {
      clearInterval(timer);
      timer = 0;
      refineAt = Number(slider.value);
      syncSlider();
      draw();
    });
    label.append(slider);
    readout = el('span', 'flow-pos');
    const again = button('Play again');
    again.addEventListener('click', playRefine);
    extra.append(label, readout, again);
  }

  // ---- showing a step
  function fetchPlan() {
    plan = null;
    if (!api) return;
    try { plan = api.plan(CHUNK); } catch (e) { plan = null; }
  }
  function show(i, announced = true) {
    stopMotion();
    at = clamp(i, 0, steps.length - 1);
    const step = steps[at];
    if (at === 0 || (api && !plan)) fetchPlan();
    sentence.textContent = '';
    const term = document.createElement('b');
    term.textContent = step.get;
    sentence.append(`${step.say} you get `, term, '.');
    meta.textContent = '';
    const tag = el('span', `flow-tag tag-${step.tag}`);
    tag.textContent = step.tag;
    meta.append(tag);
    if (step.cite) {
      const link = document.createElement('a');
      link.href = step.cite.href;
      link.textContent = step.cite.text;
      const cite = el('span', 'flow-cite');
      cite.append('Source: ', link, `, section ${step.cite.section}.`);
      meta.append(cite);
    }
    caption.textContent = step.about;
    pos.textContent = `Step ${at + 1} of ${steps.length}`;
    back.disabled = at === 0;
    next.disabled = at === steps.length - 1;
    nolab.textContent = api ? '' :
      'These pictures draw from the simulation above. It loads as you reach it; if this browser cannot run it, the list below says what each would show.';
    steps.forEach((s, k) => s.li.classList.toggle('now', k === at));
    buildExtra(step);
    if (api) api.highlight(LIVE.has(step.picture) ? api.joints() : []);
    progress = 1;
    if (step.picture === 'refine') playRefine();
    else if (ANIMATED.has(step.picture) && !reduced.matches) { play({ rewind: 1400, controller: 2200, servo: 1600 }[step.picture]); draw(); }
    else draw();
    if (LIVE.has(step.picture)) poll = setInterval(() => { if (!document.hidden) draw(); }, 150);
    if (announced) announce.textContent = `Step ${at + 1} of ${steps.length}: ${step.say} you get ${step.get}. ${step.tag}.`;
  }

  const rewindAt = steps.findIndex((s) => s.picture === 'rewind');
  back.addEventListener('click', () => show(at - 1));
  next.addEventListener('click', () => show(at + 1));
  rewind.addEventListener('click', () => show(rewindAt));
  rewind.hidden = rewindAt < 0;
  panel.addEventListener('keydown', (e) => {
    if (e.target instanceof HTMLInputElement || e.altKey || e.ctrlKey || e.metaKey) return;
    if (e.key === 'ArrowRight' && !next.disabled) { e.preventDefault(); show(at + 1); }
    if (e.key === 'ArrowLeft' && !back.disabled) { e.preventDefault(); show(at - 1); }
  });

  // The lab loads as it is reached; until it has, the pictures wait.
  lab.addEventListener('3vn-lab-ready', (e) => {
    api = e.detail.api;
    fetchPlan();
    show(at, false);
  });
  new MutationObserver(() => draw()).observe(document.documentElement, { attributes: true });
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => draw());
  if ('ResizeObserver' in window) new ResizeObserver(fit).observe(figure);
  else window.addEventListener('resize', fit);
  window.addEventListener('pagehide', () => { stopMotion(); if (api) api.highlight([]); });

  fit();
  show(0, false);
}
