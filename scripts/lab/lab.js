// 3VN Robotics course site: the browser lab.
//
// The SO-101 in a page: upstream's meshes on upstream's joints, limits
// and poses from the profile, moved on the keys of `make drive`. It is
// written into the site by scripts/build_lab.py, which also writes
// lab.json, everything this file knows about the robot. Nothing about
// the robot is typed here: no joint name, no limit, no pose.
//
// KINEMATIC, not physical. Each joint moves towards its last target at
// no more than its derated speed limit, the way a position-controlled
// servo does when nothing is in its way. No gravity, no inertia, no
// contact force; touching the bench is reported, not resisted. That is
// what Gazebo is for, on your own machine.
//
// The CSP is `script-src 'self'`: this file and three.js are served
// beside the page, and nothing here evaluates a string as code.

// three.js is imported when main() runs, not statically: a static import
// that fails takes this whole module down with it, before anything can
// say so, and the reader is left with a blank view.
let THREE;
let OrbitControls;

const $ = (sel, el = document) => el.querySelector(sel);
const $$ = (sel, el = document) => Array.from(el.querySelectorAll(sel));
const HERE = new URL('./', import.meta.url);
const lab = $('#lab');
lab.classList.add('js');
// A phone or tablet has room for one panel. Close the other now, before
// the downloads, or the loading line and any error sit under two panels.
if (window.matchMedia('(max-width: 899px)').matches) {
  const extra = document.getElementById(
    new URLSearchParams(location.search).get('task') ? 'p-joints' : 'p-tasks');
  if (extra) extra.hidden = true;
}

const deg = (r) => (r * 180) / Math.PI;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const fmt = (v, n = 3) => (v >= 0 ? '+' : '') + v.toFixed(n);
// Text from lab.json that goes into innerHTML: lesson titles are prose.
const escHTML = (t) => String(t).replace(/[&<>"]/g,
  (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

main().catch((error) => {
  console.error(error);
  lab.dataset.state = 'error';
  $('#lab-progress-text').textContent =
    'The lab could not start: ' + (error && error.message ? error.message : error);
});

async function main() {
  const progress = $('#lab-progress');
  try {
    THREE = await import('./three/three.module.min.js');
    ({ OrbitControls } = await import('./three/OrbitControls.js'));
  } catch (e) {
    throw new Error(`three.js did not load (${e && e.message ? e.message : e}).`);
  }
  const response = await fetch(new URL('lab.json', HERE));
  if (!response.ok) throw new Error('lab.json: HTTP ' + response.status);
  const model = await response.json();

  // ------------------------------------------------------------ the view
  const host = $('#lab-view');
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true,
                                         powerPreference: 'high-performance' });
  } catch (e) {
    throw new Error('this browser has no WebGL, which a 3D view needs.');
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.NeutralToneMapping;
  host.appendChild(renderer.domElement);
  const canvas = renderer.domElement;
  canvas.tabIndex = 0;
  canvas.setAttribute('role', 'application');
  canvas.setAttribute('aria-describedby', 'lab-status');
  canvas.setAttribute('aria-label', `3D view of the ${model.name}. Keys: 1 to ` +
    `${model.arm.joints.length} select a joint, comma and full stop jog it, ` +
    `[ and ] open and close the jaw, minus and plus change the step, h homes.`);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 20);
  camera.up.set(0, 0, 1);  // ROS: z is up, and the robot is drawn in ROS's frame
  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = true;
  controls.dampingFactor = 0.12;
  controls.minDistance = 0.15;
  controls.maxDistance = 3;
  controls.maxPolarAngle = Math.PI * 0.495;  // stay above the bench

  const hemi = new THREE.HemisphereLight(0xffffff, 0x8a7f6a, 1.4);
  hemi.position.set(0, 0, 1);
  scene.add(hemi);
  const key = new THREE.DirectionalLight(0xffffff, 2.4);
  key.position.set(0.7, -0.5, 1.3);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.camera.left = key.shadow.camera.bottom = -0.5;
  key.shadow.camera.right = key.shadow.camera.top = 0.5;
  key.shadow.camera.near = 0.1;
  key.shadow.camera.far = 4;
  key.shadow.bias = -0.0004;
  key.shadow.normalBias = 0.002;
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xffffff, 0.7);
  fill.position.set(-0.8, 0.6, 0.5);
  scene.add(fill);

  // The bench: a shadow catcher and a grid of 5 cm squares, a metre wide.
  const bench = new THREE.Mesh(new THREE.PlaneGeometry(4, 4),
                               new THREE.ShadowMaterial({ opacity: 0.22 }));
  bench.receiveShadow = true;
  scene.add(bench);
  let grid = null;
  const axes = new THREE.AxesHelper(0.06);
  axes.material.depthTest = false;
  axes.renderOrder = 2;

  function theme() {
    const css = getComputedStyle(document.documentElement);
    const colour = (name) => new THREE.Color(css.getPropertyValue(name).trim() || '#888');
    const bg = colour('--bg');
    const dark = bg.r + bg.g + bg.b < 1.2;
    if (grid) { scene.remove(grid); grid.geometry.dispose(); grid.material.dispose(); }
    grid = new THREE.GridHelper(1, 20, colour('--accent'), colour('--line'));
    grid.rotation.x = Math.PI / 2;
    grid.material.transparent = true;
    grid.material.opacity = dark ? 0.55 : 0.8;
    grid.position.z = 0.0005;
    scene.add(grid);
    scene.fog = new THREE.Fog(bg, 1.4, 3.2);
    bench.material.opacity = dark ? 0.4 : 0.18;
    hemi.intensity = dark ? 1.1 : 1.4;
    onTheme();
    dirty = true;
  }
  let dirty = true;
  let onTheme = () => {};  // set once the joint rings exist
  new MutationObserver(theme).observe(document.documentElement,
                                      { attributes: true, attributeFilter: ['data-theme'] });
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', theme);
  theme();

  function resize() {
    const w = host.clientWidth || 1;
    const h = host.clientHeight || 1;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    // On a phone the panels are a sheet over the bottom half, so the
    // picture is shifted up to keep the arm in the half that shows.
    if (phone()) camera.setViewOffset(w, h, 0, Math.round(h * 0.2), w, h);
    else camera.clearViewOffset();
    camera.updateProjectionMatrix();
    if (framed) framed();
    dirty = true;
  }
  // The one-sheet layout, to the width where the site's header folds.
  const phone = () => window.matchMedia('(max-width: 899px)').matches;
  let framed = null;
  new ResizeObserver(resize).observe(host);
  resize();

  // ---------------------------------------------------------- the meshes
  const names = Object.keys(model.meshes);
  const geometries = {};
  let loaded = 0;
  await Promise.all(names.map(async (name) => {
    const res = await fetch(new URL(model.meshes[name], HERE));
    if (!res.ok) throw new Error(`${model.meshes[name]}: HTTP ${res.status}`);
    geometries[name] = unpack(await res.arrayBuffer(), name);
    loaded += 1;
    progress.style.width = `${Math.round((100 * loaded) / names.length)}%`;
  }));

  // ------------------------------------------------------ the robot tree
  // Every link a group in its own frame; every joint two groups, the
  // fixed origin and the motion about the axis, so q is one rotation.
  const robot = new THREE.Group();
  scene.add(robot);
  const links = {};
  const linkMeshes = {};
  for (const name of Object.keys(model.links)) {
    links[name] = new THREE.Group();
    links[name].name = name;
    linkMeshes[name] = [];
  }
  const rpy = (r) => new THREE.Euler(r[0], r[1], r[2], 'ZYX');  // URDF: fixed-axis X, Y, Z
  for (const [name, link] of Object.entries(model.links)) {
    for (const visual of link.visuals) {
      const servo = /sts3215/.test(visual.material) || visual.rgba[0] < 0.3;
      const material = new THREE.MeshStandardMaterial({
        color: new THREE.Color().setRGB(visual.rgba[0], visual.rgba[1], visual.rgba[2],
                                        THREE.SRGBColorSpace),
        roughness: servo ? 0.42 : 0.62, metalness: servo ? 0.15 : 0.0,
      });
      const mesh = new THREE.Mesh(geometries[visual.mesh], material);
      mesh.position.fromArray(visual.xyz);
      mesh.rotation.copy(rpy(visual.rpy));
      mesh.scale.fromArray(visual.scale);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      links[name].add(mesh);
      linkMeshes[name].push(mesh);
    }
  }
  const J = {};
  const frames = [];
  for (const joint of model.joints) {
    const origin = new THREE.Group();
    origin.position.fromArray(joint.xyz);
    origin.rotation.copy(rpy(joint.rpy));
    const motion = new THREE.Group();
    origin.add(motion);
    motion.add(links[joint.child]);
    links[joint.parent].add(origin);
    if (joint.type === 'revolute' || joint.type === 'continuous') {
      const axisV = new THREE.Vector3().fromArray(joint.axis).normalize();
      // The ring: drawn round the joint's axis in its fixed frame, with an
      // arrowhead the way positive turns (right-hand rule), so "which way
      // does positive go" can be answered by looking, before moving.
      const ring = axisRing(axisV);
      origin.add(ring);
      J[joint.name] = { ...joint, motion, ring, q: 0, v: 0, axisV };
      const frame = axes.clone();
      motion.add(frame);
      frames.push(frame);
    }
  }
  const tool = links[model.arm.tool_frame];
  const toolAxes = new THREE.AxesHelper(0.035);
  toolAxes.material.depthTest = false;
  toolAxes.renderOrder = 2;
  tool.add(toolAxes);
  frames.push(toolAxes);
  for (const f of frames) f.visible = false;
  robot.add(links[model.root]);

  const ARM = model.arm.joints;
  const GRIP = model.gripper.joint;
  const ALL = [...ARM, GRIP];
  for (const name of ALL) {
    if (!J[name]) throw new Error(`lab.json names joint ${name}, which the description lacks`);
  }

  function pose() {
    for (const name of ALL) {
      const j = J[name];
      j.motion.quaternion.setFromAxisAngle(j.axisV, j.q);
    }
    robot.updateMatrixWorld(true);
  }
  pose();

  // Points on each moving link, to tell when it is into the bench. A
  // link already touching it at home is clamped to it and is skipped.
  const samples = {};
  const scratch = new THREE.Vector3();
  for (const [name, meshes] of Object.entries(linkMeshes)) {
    const pts = [];
    for (const mesh of meshes) {
      mesh.updateMatrix();
      const pos = mesh.geometry.attributes.position;
      const stride = Math.max(1, Math.floor(pos.count / 500));
      for (let i = 0; i < pos.count; i += stride) {
        pts.push(scratch.fromBufferAttribute(pos, i).applyMatrix4(mesh.matrix).clone());
      }
    }
    if (!pts.length) continue;
    const low = lowest(links[name], pts);
    if (low > 0.004) samples[name] = pts;
  }
  function lowest(link, pts) {
    let low = Infinity;
    const m = link.matrixWorld;
    for (const p of pts) low = Math.min(low, scratch.copy(p).applyMatrix4(m).z);
    return low;
  }

  // Frame the arm: from in front and to its right, far enough back that
  // the whole of it fits the narrower of the view's two angles, so a
  // phone held upright sees all of it too.
  const sphere = new THREE.Box3().setFromObject(robot).getBoundingSphere(new THREE.Sphere());
  const from = new THREE.Vector3(0.8, -1.05, 0.55).normalize();
  let moved = false;
  function resetView() {
    const vfov = THREE.MathUtils.degToRad(camera.fov);
    const hfov = 2 * Math.atan(Math.tan(vfov / 2) * camera.aspect);
    const distance = (sphere.radius * 1.1) / Math.sin(Math.min(vfov, hfov) / 2);
    controls.target.set(sphere.center.x, sphere.center.y, sphere.center.z * 0.9);
    camera.position.copy(controls.target).addScaledVector(from, distance);
    controls.update();
    moved = false;
    dirty = true;
  }
  // Until the reader moves the camera, a resize reframes it.
  framed = () => { if (!moved) resetView(); };
  controls.addEventListener('start', () => { moved = true; });
  resetView();
  controls.addEventListener('change', () => { dirty = true; });

  // ------------------------------------------------------- the controller
  // Two controllers, like the real stack: the arm's trajectory controller
  // and the gripper's. A new goal is spliced onto the joint as it is now,
  // its position AND its velocity, the way the trajectory controller
  // splices a new trajectory onto the current state: so a held key or a
  // dragged slider keeps the arm moving instead of restarting it from rest
  // at every event. Each segment is a quintic that ends at rest on the
  // goal, made long enough that no joint passes its speed limit.
  const teleop = model.teleop;
  const ctl = { arm: null, gripper: null };
  const target = Object.fromEntries(ARM.map((n) => [n, 0]));
  let gripTarget = model.gripper.closed;
  let player = null;
  let cue = null;  // a recording waiting for the arm to reach its first sample

  // On s in 0..1: H rises 0 -> 1 from rest to rest; G starts at slope 1
  // and ends at 0, at rest, carrying the starting velocity in.
  const H = (x) => x * x * x * (10 - 15 * x + 6 * x * x);
  const dH = (x) => 30 * x * x * (1 - x) * (1 - x);
  const G = (x) => x - 6 * x ** 3 + 8 * x ** 4 - 3 * x ** 5;
  const dG = (x) => 1 - 18 * x * x + 32 * x ** 3 - 15 * x ** 4;
  // [position, velocity] of one joint of a segment at time `now`.
  function segmentAt(c, name, now) {
    const x = c.dur > 0 ? clamp((now - c.t0) / 1000 / c.dur, 0, 1) : 1;
    const d = c.to[name] - c.from[name];
    const v0 = c.v0[name];
    return [c.from[name] + d * H(x) + v0 * c.dur * G(x),
            c.dur > 0 ? (d * dH(x)) / c.dur + v0 * dG(x) : 0];
  }
  function command(group, goal, seconds) {
    const replaying = player;
    player = null;
    cue = null;
    const now = performance.now();
    const old = ctl[group];
    const to = {};
    for (const [name, value] of Object.entries(goal)) to[name] = clamp(value, J[name].lower, J[name].upper);
    // The goal it already has (a key held at a limit): let that move run.
    if (old && Object.keys(to).every((n) => n in old.to && Math.abs(to[n] - old.to[n]) < 1e-9)) return;
    const from = {}, v0 = {};
    let dur = Math.max(seconds, 1e-3);
    for (const name of Object.keys(to)) {
      const j = J[name];
      // Where the active segment has got to NOW, not where the last frame
      // drew it: a slider fires once a frame, just after the frame's time,
      // and starting from the drawn position would lose that motion every
      // frame and leave the arm standing still for the whole drag.
      const at = old && name in old.to ? segmentAt(old, name, now)
                                       : [j.q, replaying ? j.v : 0];
      from[name] = clamp(at[0], j.lower, j.upper);
      v0[name] = clamp(at[1], -j.velocity, j.velocity);
      // A quintic from rest to rest peaks at 1.875x its average speed.
      dur = Math.max(dur, (1.875 * Math.abs(to[name] - from[name])) / j.velocity);
    }
    const seg = { from, to, v0, t0: now, dur };
    // With a starting velocity the peak can sit anywhere: sample it, and
    // stretch the segment until every joint is under its limit.
    for (let tries = 0; tries < 12; tries += 1) {
      let worst = 0;
      for (const name of Object.keys(to)) {
        for (let k = 0; k <= 32; k += 1) {
          const v = segmentAt(seg, name, now + (k / 32) * seg.dur * 1000)[1];
          worst = Math.max(worst, Math.abs(v) / J[name].velocity);
        }
      }
      if (worst <= 1.001) break;
      seg.dur *= Math.min(2, worst);
    }
    ctl[group] = seg;
  }
  function stepControllers(now) {
    for (const group of ['arm', 'gripper']) {
      const c = ctl[group];
      if (!c) continue;
      // Clamped: carried speed can overshoot a goal on a limit, and a
      // joint cannot pass its hard stop.
      for (const name of Object.keys(c.to)) {
        J[name].q = clamp(segmentAt(c, name, now)[0], J[name].lower, J[name].upper);
      }
      if (now - c.t0 >= c.dur * 1000) ctl[group] = null;
    }
    if (cue && !ctl.arm && !ctl.gripper) {
      player = { rec: cue, t0: now - cue[0].t * 1000, i: 0 };
      cue = null;
    }
    if (player) {
      const t = (now - player.t0) / 1000;
      const rec = player.rec;
      while (player.i < rec.length - 1 && rec[player.i + 1].t <= t) player.i += 1;
      const a = rec[player.i];
      const b = rec[Math.min(player.i + 1, rec.length - 1)];
      const f = b.t > a.t ? clamp((t - a.t) / (b.t - a.t), 0, 1) : 1;
      ALL.forEach((name, k) => { J[name].q = a.q[k] + (b.q[k] - a.q[k]) * f; });
      // The replay is what is being commanded now: a jog, a slider or a
      // jaw key that interrupts it starts from here, not from before it.
      ARM.forEach((name) => { target[name] = J[name].q; });
      gripTarget = J[GRIP].q;
      if (t >= rec[rec.length - 1].t) {
        player = null;
        say('replay finished');
      }
    }
  }

  // ----------------------------------------------------------- the teleop
  // The keys of `make drive`, and its rules: a jog adds to the last
  // target, not to where the arm is; it clamps at the limit and says so;
  // the jaw moves in quarters between closed and open, not between its
  // limits; a drive key on an arm with no base says there is none.
  let selected = 0;
  let speed = teleop.speed;
  let message = '';
  // What has happened, and when: a task's `did` must happen while it is
  // the current task (or in the second before the tick that ends the last).
  const events = new Map();

  function say(text) { message = text; status(); }
  function jog(direction) {
    const name = ARM[selected];
    const j = J[name];
    const wanted = target[name] + teleop.jog_steps[speed] * direction;
    const clamped = clamp(wanted, j.lower, j.upper);
    if (clamped !== wanted) message = `${name} at its limit`;
    target[name] = clamped;
    command('arm', { ...target }, teleop.jog_seconds);
    events.set('jog', performance.now());
  }
  function goHome() {
    ARM.forEach((n) => { target[n] = 0; });
    command('arm', { ...target }, teleop.home_seconds);
    message = 'homing';
    events.set('home', performance.now());
  }
  function jaw(direction) {
    const lo = Math.min(model.gripper.open, model.gripper.closed);
    const hi = Math.max(model.gripper.open, model.gripper.closed);
    const next = clamp(gripTarget + (direction * (hi - lo)) / 4, lo, hi);
    // The slider can take the jaw past `open` (or below `closed`); from
    // there `[` must not close it, nor `]` open it.
    if ((next - gripTarget) * direction <= 0) {
      message = direction > 0 ? 'jaw open: its keys stop at the profile\'s open'
                              : 'jaw closed';
      return;
    }
    gripTarget = next;
    command('gripper', { [GRIP]: gripTarget }, teleop.jog_seconds);
  }
  function goPose(name) {
    model.poses[name].forEach((v, k) => { target[ARM[k]] = v; });
    command('arm', { ...target }, 1.0);
    message = `to ${name}`;
    // The pose button that sends the arm where `h` does homes it too: a
    // reader on a touch screen has no `h` key.
    if (model.poses[name].every((v) => v === 0)) events.set('home', performance.now());
  }

  const DRIVE = new Set(['w', 'a', 's', 'd']);
  window.addEventListener('keydown', (event) => {
    // A shortcut (Cmd, or Ctrl on its own) is the browser's, and so is Alt
    // with a letter or a digit (Alt+D, Alt+F, Linux's Alt+1..8). AltGr
    // (Ctrl and Alt together) and macOS's Option type other characters,
    // such as [ and ] on many layouts: those are ours.
    if (event.metaKey || (event.ctrlKey && !event.altKey)) return;
    if (event.altKey && (event.key.length !== 1 || /^[a-z0-9]$/i.test(event.key))) return;
    const el = event.target;
    if (el && (el.isContentEditable || /^(TEXTAREA|SELECT)$/.test(el.tagName) ||
               (el.tagName === 'INPUT' && el.type !== 'range'))) return;
    const k = event.key;
    let used = true;
    const was = { selected, speed };
    message = '';
    if (k >= '1' && k <= '9') {
      const n = Number(k) - 1;
      if (n < ARM.length) selected = n;
      else message = `no joint ${k}: this arm has ${ARM.length}`;
    // Not Tab: `make drive` uses it for the next joint, but in a page it
    // moves focus, and taking it would trap a keyboard user in the view.
    } else if (k === ',' || k === '<') jog(-1);
    else if (k === '.' || k === '>') jog(+1);
    else if (k === '[') jaw(+1);
    else if (k === ']') jaw(-1);
    else if (k === '-' || k === '_') speed = Math.max(0, speed - 1);
    else if (k === '+' || k === '=') speed = Math.min(teleop.jog_steps.length - 1, speed + 1);
    else if (k === 'h' || k === 'H') goHome();
    else if (DRIVE.has(k.toLowerCase())) {
      message = 'no base on this robot: nothing listens on /base_controller/cmd_vel';
      events.set('no-base', performance.now());
    } else if (k === 'f' || k === 'F') setFrames(!framesOn);
    else if (k === 'v' || k === 'V') resetView();
    else used = false;
    if (used) {
      event.preventDefault();
      highlight();
      status();
      // The status line is not a live region, so say what a key changed.
      if (selected !== was.selected) {
        announce(`${ARM[selected]}, ${deg(target[ARM[selected]]).toFixed(0)} degrees`);
      }
      if (speed !== was.speed) {
        announce(`step ${speed + 1} of ${teleop.jog_steps.length}, ` +
                 `${deg(teleop.jog_steps[speed]).toFixed(1)} degrees a jog`);
      }
    }
  });
  canvas.addEventListener('pointerdown', () => canvas.focus());

  // ------------------------------------------------------------ the panels
  const rows = {};
  for (const tr of $$('.joints tr[data-joint]')) {
    const name = tr.dataset.joint;
    const input = $('input', tr);
    input.disabled = false;
    rows[name] = { tr, input, deg: $('.deg', tr) };
    input.addEventListener('input', () => {
      const value = Number(input.value);
      if (name === GRIP) {
        gripTarget = value;
        command('gripper', { [GRIP]: value }, 0.1);
      } else {
        target[name] = value;
        command('arm', { ...target }, 0.1);
      }
      input.dataset.held = '1';
    });
    input.addEventListener('change', () => { delete input.dataset.held; });
    $('td', tr).addEventListener('click', () => {
      const n = ARM.indexOf(name);
      if (n >= 0) { selected = n; highlight(); status(); }
    });
    tr.addEventListener('pointerenter', () => highlight(name));
    tr.addEventListener('pointerleave', () => highlight(null));
  }
  for (const button of $$('[data-pose]')) {
    button.disabled = false;
    button.addEventListener('click', () => { goPose(button.dataset.pose); status(); });
  }

  // The selected joint (or the one under the pointer in the table) shows
  // its ring, so a key's effect is visible before it is pressed; a link
  // in the bench glows red.
  const accent = () => new THREE.Color(getComputedStyle(document.documentElement)
                                         .getPropertyValue('--accent').trim() || '#8ab4ff');
  let hovered = null;
  let touching = new Set();
  function highlight(hover) {
    if (hover !== undefined) hovered = hover;
    const lit = hovered || ARM[selected];
    const glow = accent();
    for (const name of ALL) {
      J[name].ring.visible = name === lit;
      for (const m of J[name].ring.children) m.material.color.copy(glow);
    }
    for (const [name, meshes] of Object.entries(linkMeshes)) {
      const hot = touching.has(name);
      for (const mesh of meshes) {
        mesh.material.emissive.setRGB(hot ? 1 : 0, hot ? 0.1 : 0, hot ? 0.05 : 0);
        mesh.material.emissiveIntensity = hot ? 0.55 : 0;
      }
    }
    for (const [name, row] of Object.entries(rows)) {
      row.tr.classList.toggle('sel', name === ARM[selected]);
    }
    dirty = true;
  }
  highlight();
  onTheme = () => highlight();

  function toggle(id, on) {
    const panel = document.getElementById(id);
    if (!panel) return;
    panel.hidden = on === undefined ? !panel.hidden : !on;
    // A phone has room for one panel at a time: opening one closes the rest.
    if (!panel.hidden && phone()) {
      for (const other of $$('.panel[id]')) if (other !== panel && !other.hidden) toggle(other.id, false);
    }
    for (const b of $$(`[data-toggle="${id}"]`)) b.setAttribute('aria-pressed', String(!panel.hidden));
    if (id === 'p-inspect' && !panel.hidden) inspect(true);
  }
  for (const b of $$('[data-toggle]')) b.addEventListener('click', () => toggle(b.dataset.toggle));
  for (const b of $$('[data-close]')) b.addEventListener('click', () => toggle(b.dataset.close, false));
  // A phone has room for one panel: start with the task, or the joints.
  if (phone()) {
    toggle(new URLSearchParams(location.search).get('task') ? 'p-joints' : 'p-tasks', false);
  }

  let framesOn = false;
  const framesButton = $('[data-frames]');
  function setFrames(on) {
    framesOn = on;
    for (const f of frames) f.visible = on;
    framesButton.setAttribute('aria-pressed', String(on));
    dirty = true;
  }
  framesButton.addEventListener('click', () => setFrames(!framesOn));
  $('[data-reset]').addEventListener('click', resetView);

  // Record and replay: the arm's setpoints, sampled as they happen. The
  // germ of a dataset, which Tier 6 records from the real arm.
  let recording = null;
  let recorded = null;
  const recButton = $('[data-record]');
  const playButton = $('[data-replay]');
  recButton.addEventListener('click', () => {
    if (recording) {
      recorded = recording.length > 1 ? recording : null;
      const seconds = recorded ? recorded[recorded.length - 1].t : 0;
      recording = null;
      recButton.setAttribute('aria-pressed', 'false');
      playButton.disabled = !recorded;
      if (recorded) events.set('record', performance.now());
      say(recorded ? `recorded ${seconds.toFixed(1)} s, ${recorded.length} samples` : 'nothing recorded');
    } else {
      recording = [];
      recording.t0 = performance.now();
      recButton.setAttribute('aria-pressed', 'true');
      say('recording: move the arm, then press Record again');
    }
  });
  playButton.addEventListener('click', () => {
    if (!recorded) return;
    // Drive to where the recording starts, at the speed limit, rather
    // than jump there: the real arm could not jump either.
    const first = recorded[0].q;
    ARM.forEach((n, k) => { target[n] = first[k]; });
    gripTarget = first[ALL.indexOf(GRIP)];
    command('arm', { ...target }, 0.5);
    command('gripper', { [GRIP]: gripTarget }, 0.5);
    cue = recorded;
    events.set('replay', performance.now());
    say('replaying: to the start first');
  });

  // ----------------------------------------------------------- inspector
  let pane = 'states';
  for (const b of $$('.itabs [data-pane]')) {
    b.addEventListener('click', () => {
      pane = b.dataset.pane;
      for (const o of $$('.itabs [data-pane]')) o.setAttribute('aria-pressed', String(o === b));
      inspect(true);
    });
  }
  const ipane = $('#ipane');
  const inote = $('#ipane-note');
  const started = performance.now();
  let lastPacket = [];

  function toolInBase() {
    const base = links[model.arm.base_frame].matrixWorld;
    const m = new THREE.Matrix4().copy(base).invert().multiply(tool.matrixWorld);
    const p = new THREE.Vector3();
    const q = new THREE.Quaternion();
    m.decompose(p, q, new THREE.Vector3());
    const e = new THREE.Euler().setFromQuaternion(q, 'ZYX');
    return { p, q, rpy: [e.x, e.y, e.z] };
  }

  const span = (cls, text) => `<span class="${cls}">${text}</span>`;
  function inspect(force) {
    if (!force && $('#p-inspect').hidden) return;
    const t = (performance.now() - started) / 1000;
    if (pane === 'states') {
      const sec = Math.floor(t);
      const lines = [
        span('k', 'header:'), `  ${span('k', 'stamp:')}`,
        `    ${span('k', 'sec:')} ${span('n', sec)}`,
        `    ${span('k', 'nanosec:')} ${span('n', Math.floor((t - sec) * 1e9))}`,
        `  ${span('k', 'frame_id:')} ''`, span('k', 'name:'),
        ...ALL.map((n) => `- ${n}`), span('k', 'position:'),
        ...ALL.map((n) => `- ${span('n', J[n].q.toFixed(4))}`), span('k', 'velocity:'),
        ...ALL.map((n) => `- ${span('n', J[n].v.toFixed(4))}`),
        `${span('k', 'effort:')} []`, span('c', '---'),
      ];
      ipane.innerHTML = lines.join('\n');
      inote.innerHTML = 'What <code>ros2 topic echo /joint_states</code> prints. ' +
        'Radians and rad/s. <code>effort</code> is empty: a kinematic arm pushes on nothing.';
    } else if (pane === 'tf') {
      const { p, q, rpy: r } = toolInBase();
      const v = (a, n = 3) => '[' + a.map((x) => span('n', x.toFixed(n))).join(', ') + ']';
      ipane.innerHTML = [
        span('c', `$ ros2 run tf2_ros tf2_echo ${model.arm.base_frame} ${model.arm.tool_frame}`),
        `At time ${t.toFixed(3)}`,
        `- ${span('k', 'Translation:')} ${v([p.x, p.y, p.z])}`,
        `- ${span('k', 'Rotation:')} in Quaternion ${v([q.x, q.y, q.z, q.w])}`,
        `- ${span('k', 'Rotation:')} in RPY (radian) ${v(r)}`,
        `- ${span('k', 'Rotation:')} in RPY (degree) ${v(r.map(deg))}`,
      ].join('\n');
      inote.innerHTML = `Where the tool frame, <code>${model.arm.tool_frame}</code>, is ` +
        `in <code>${model.arm.base_frame}</code>: metres, x forward, z up. Turn on ` +
        `Frames to see it, and every joint's own axes.`;
    } else {
      // What FeetechSystemInterface would put on the bus this cycle: one
      // SYNC WRITE of every goal, built exactly as feetech_protocol.hpp
      // builds it, from the profile's ids, zero counts and directions.
      const servos = ALL.filter((n) => model.servos[n]);
      const per = (2 * Math.PI) / model.counts_per_turn;
      const goals = servos.map((n) => {
        const s = model.servos[n];
        const exact = s.zero_count + (s.direction * J[n].q) / per;
        return { name: n, id: s.id, count: clamp(Math.round(exact), 0, model.counts_per_turn - 1) };
      });
      const params = [42, 2];
      for (const g of goals) params.push(g.id, g.count & 0xff, g.count >> 8);
      const packet = [0xff, 0xff, 0xfe, params.length + 2, 0x83, ...params];
      let sum = 0;
      for (let i = 2; i < packet.length; i += 1) sum += packet[i];
      packet.push(~sum & 0xff);
      const cls = (i) => {
        if (i < 2) return 'b0';
        if (i < 5) return 'b1';
        if (i < 7) return 'b2';
        if (i === packet.length - 1) return 'b4';
        return (i - 7) % 3 === 0 ? 'b1' : 'b3';
      };
      const hex = packet.map((b, i) => {
        const text = b.toString(16).toUpperCase().padStart(2, '0');
        const hot = lastPacket.length === packet.length && lastPacket[i] !== b ? ' hot' : '';
        return `<span class="${cls(i)}${hot}">${text}</span>`;
      });
      lastPacket = packet;
      const rowsOut = goals.map((g) =>
        ` ${span('n', String(g.id).padStart(2))}  ${g.name.padEnd(14)} ${span('n', fmt(J[g.name].q))}  ` +
        `${span('n', String(g.count).padStart(4))}`);
      const wrapAt = 13;
      const lines = [];
      for (let i = 0; i < hex.length; i += wrapAt) lines.push(hex.slice(i, i + wrapAt).join(' '));
      ipane.innerHTML = [
        span('c', 'id  joint          rad     goal (counts)'), ...rowsOut, '',
        span('c', `SYNC WRITE goal position: reg 42, 2 bytes, ${goals.length} servos, ${packet.length} bytes`),
        ...lines,
      ].join('\n');
      inote.innerHTML = '<span style="color:var(--violet)">id, length, instruction</span> &middot; ' +
        '<span style="color:var(--teal)">register, width</span> &middot; ' +
        '<span style="color:var(--warn)">goal, low byte first</span> &middot; ' +
        '<span style="color:var(--bad)">checksum</span>. ' +
        `What <code>FeetechSystemInterface</code> sends every 20 ms, counts from the ` +
        `profile's <code>zero_count</code> and <code>direction</code>. Move one joint: ` +
        `only its two bytes, and the checksum, change.`;
    }
  }

  // ---------------------------------------------------------- status line
  const statusEl = $('#lab-status');
  const announcer = $('#lab-announce');
  let shown = '';
  let heard = '';
  // A screen reader hears messages, a contact and finished tasks, once
  // each: not the status line, which changes with every key.
  let pending = [];
  function announce(text) {
    if (!announcer || !text) return;
    // Several in one frame (a task finished by a contact, say) are read
    // together; written one after another, only the last would be heard.
    if (!pending.length) {
      announcer.textContent = '';
      requestAnimationFrame(() => { announcer.textContent = pending.join('. '); pending = []; });
    }
    pending.push(text);
  }
  function status() {
    const name = ARM[selected];
    const jogDeg = deg(teleop.jog_steps[speed]).toFixed(1);
    const angle = deg(target[name]);
    const bench = touching.size ? `into the bench: ${[...touching].join(', ')}` : '';
    let note = message ? `  <span class="${/limit|no base|no joint|jaw/.test(message) ? 'warn' : ''}">${message}</span>` : '';
    if (bench) note += `  <span class="bad">${bench}</span>`;
    const html = `speed ${speed + 1}/${teleop.jog_steps.length} (jog ${jogDeg} deg)  |  ` +
      `<b>${name}</b> ${angle >= 0 ? '+' : ''}${angle.toFixed(1)} deg${note}`;
    if (html !== shown) { statusEl.innerHTML = html; shown = html; }
    const spoken = [message, bench].filter(Boolean).join('. ');
    if (spoken !== heard) { if (spoken) announce(spoken); heard = spoken; }
  }
  status();

  // ---------------------------------------------------------------- tasks
  const tasks = model.tasks || {};
  const want = new URLSearchParams(location.search).get('task');
  const lesson = want && tasks[want] ? tasks[want] : null;
  const storeKey = (id) => `3vn-lab:${id}`;
  const store = (() => {
    try { localStorage.setItem('3vn-probe', '1'); localStorage.removeItem('3vn-probe'); return localStorage; }
    catch (e) { return null; }
  })();
  // Saved progress, keeping only indices the lesson still has: a lesson
  // whose task list shrank must not count tasks that are gone.
  const doneOf = (id) => {
    const total = tasks[id] ? tasks[id].tasks.length : 0;
    try {
      const saved = JSON.parse((store && store.getItem(storeKey(id))) || '[]');
      return new Set(saved.filter((i) => Number.isInteger(i) && i >= 0 && i < total));
    } catch (e) { return new Set(); }
  };
  let done = lesson ? doneOf(want) : new Set();
  const body = $('#tasks-body');

  function renderTasks() {
    if (!lesson) {
      // The list of lessons. Without a script each links to its lesson,
      // where the tasks are written out; with one, to the lab with them.
      for (const li of $$('.lessons li', body)) {
        const a = $('a', li);
        const id = a.dataset.task;
        a.href = `lab.html?task=${encodeURIComponent(id)}`;
        const n = doneOf(id).size;
        const total = tasks[id] ? tasks[id].tasks.length : 0;
        const sub = $('span', li);
        if (n && sub && !sub.dataset.base) sub.dataset.base = sub.textContent;
        if (n && sub) sub.textContent = `${sub.dataset.base} · ${n === total ? 'all done' : `${n} done`}`;
      }
      return;
    }
    const ids = Object.keys(tasks);
    const next = ids[ids.indexOf(want) + 1];
    const first = lesson.tasks.findIndex((_, i) => !done.has(i));
    body.innerHTML =
      `<p class="taskhead"><a href="${lesson.href}">${escHTML(lesson.title)}</a></p>` +
      `<p class="sub" style="margin:0 0 8px">${escHTML(lesson.stage)} &middot; ` +
      `<a href="${lesson.href}">back to the lesson</a></p>` + lesson.brief +
      `<div class="meter2"><span style="width:${(100 * done.size) / lesson.tasks.length}%"></span></div>` +
      `<p class="sub" style="margin:0">${done.size} of ${lesson.tasks.length} done</p>` +
      '<ol class="tasklist">' + lesson.tasks.map((task, i) =>
        `<li class="${done.has(i) ? 'done' : i === first ? 'now' : ''}">${task.do}` +
        (task.hint && i === first ? `<span class="hint">${task.hint}</span>` : '') + '</li>').join('') +
      '</ol>' +
      (done.size === lesson.tasks.length
        ? `<div class="done-banner"><b>All done.</b> <a href="${lesson.href}">Back to the lesson</a>` +
          (next ? `, or on to <a href="lab.html?task=${next}">${escHTML(tasks[next].title)}</a>` : '') + '.</div>'
        : '') +
      `<p class="sub"><a href="lab.html">Every lesson with tasks</a>` +
      (done.size ? ' &middot; <a href="#" data-reset-tasks>start again</a>' : '') + '</p>';
    const reset = $('[data-reset-tasks]', body);
    if (reset) {
      reset.addEventListener('click', (e) => {
        e.preventDefault();
        done = new Set();
        events.clear();
        if (store) store.removeItem(storeKey(want));
        renderTasks();
      });
    }
  }
  if (lesson) {
    $('#h-tasks').textContent = 'Lab task';
    document.title = `${lesson.title} · Lab`;
  }
  renderTasks();

  function holds(check) {
    if (check.joint) {
      const j = J[check.joint];
      if ('at' in check && Math.abs(j.q - (check.at === 'upper' ? j.upper : j.lower)) > 0.01) return false;
      if ('above' in check && !(j.q > check.above)) return false;
      if ('below' in check && !(j.q < check.below)) return false;
    }
    if (check.pose) {
      const p = model.poses[check.pose];
      if (ctl.arm || player) return false;
      if (!ARM.every((n, k) => Math.abs(J[n].q - p[k]) < 0.02)) return false;
    }
    if (check.tool) {
      const { p } = toolInBase();
      for (const [k, v] of Object.entries(check.tool)) {
        const value = p[k[0]];
        if (k.endsWith('_above') ? !(value > v) : !(value < v)) return false;
      }
    }
    if (check.contact && !touching.size) return false;
    if ('step' in check && speed + 1 !== check.step) return false;
    if (check.view === 'frames' && !framesOn) return false;
    if (check.view && check.view !== 'frames' &&
        ($('#p-inspect').hidden || pane !== check.view)) return false;
    if (check.did && !events.has(check.did)) return false;
    return true;
  }
  // In order: only the current task is checked. Checked all at once, a
  // later task whose state happens to hold (the arm starts at home, say)
  // would tick before the student had done the ones before it.
  function checkTasks() {
    if (!lesson) return;
    const i = lesson.tasks.findIndex((_, k) => !done.has(k));
    if (i < 0 || !holds(lesson.tasks[i].check)) return;
    done.add(i);
    // The next task's `did` has to happen during it. Keep the last second:
    // a key pressed just before this tick (h while the arm settles on a
    // limit) belongs to the next task, not to the one that just ended.
    const now = performance.now();
    for (const [name, at] of events) if (now - at > 1000) events.delete(name);
    if (store) store.setItem(storeKey(want), JSON.stringify([...done]));
    renderTasks();
    announce(done.size === lesson.tasks.length
      ? `All ${lesson.tasks.length} tasks done.`
      : `Task ${i + 1} done. ${done.size} of ${lesson.tasks.length}.`);
  }

  // ------------------------------------------------------------- the loop
  lab.dataset.state = 'ready';
  let last = performance.now();
  let slow = 0;
  let movedSinceTick = false;  // so the tick after a move ends still sees it
  const before = {};
  function frame(now) {
    const dt = Math.max(1e-3, (now - last) / 1000);
    last = now;
    for (const n of ALL) before[n] = J[n].q;
    stepControllers(now);
    let moving = false;
    for (const n of ALL) {
      J[n].v = (J[n].q - before[n]) / dt;
      if (J[n].q !== before[n]) moving = true;
    }
    if (moving) {
      movedSinceTick = true;
      pose();
      dirty = true;
      if (recording) {
        recording.push({ t: (now - recording.t0) / 1000, q: ALL.map((n) => J[n].q) });
      }
    }
    if (controls.update()) dirty = true;

    slow += dt;
    if (slow > 0.1) {  // ten times a second is plenty for numbers and checks
      slow = 0;
      const now_touching = new Set();
      for (const [name, pts] of Object.entries(samples)) {
        if (lowest(links[name], pts) < -0.001) now_touching.add(name);
      }
      const changed = now_touching.size !== touching.size ||
                      [...now_touching].some((n) => !touching.has(n));
      if (changed) { touching = now_touching; highlight(); status(); }
      for (const [name, row] of Object.entries(rows)) {
        const j = J[name];
        const atLimit = Math.abs(j.q - j.lower) < 0.01 || Math.abs(j.q - j.upper) < 0.01;
        row.deg.textContent = `${deg(j.q) >= 0 ? '+' : ''}${deg(j.q).toFixed(1)}°`;
        row.deg.classList.toggle('lim', atLimit);
        if (!row.input.dataset.held) {
          row.input.value = name === GRIP ? gripTarget : target[name];
        }
      }
      if (movedSinceTick || pane === 'states') inspect(false);
      checkTasks();
      if (movedSinceTick) status();
      movedSinceTick = false;
    }
    if (dirty) {
      renderer.render(scene, camera);
      dirty = false;
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}

// Read one packed mesh (see pack_stl in build_lab.py). Positions are
// 16-bit steps across the part's bounding box; normals are computed here,
// creased at 30 degrees so a printed part keeps its edges and a servo
// horn stays round.
function unpack(buffer, name) {
  const view = new DataView(buffer);
  const magic = String.fromCharCode(...new Uint8Array(buffer, 0, 4));
  if (magic !== '3VNM' || view.getUint32(4, true) !== 1) {
    throw new Error(`${name}: not a packed mesh this lab can read`);
  }
  const vertices = view.getUint32(8, true);
  const indices = view.getUint32(12, true);
  const low = [0, 1, 2].map((i) => view.getFloat32(16 + 4 * i, true));
  const step = [0, 1, 2].map((i) => view.getFloat32(28 + 4 * i, true));
  const q = new Uint16Array(buffer, 40, vertices * 3);
  const positions = new Float32Array(vertices * 3);
  for (let i = 0; i < positions.length; i += 1) positions[i] = low[i % 3] + q[i] * step[i % 3];
  let offset = 40 + vertices * 6;
  offset = (offset + 3) & ~3;
  const index = vertices > 65535 ? new Uint32Array(buffer, offset, indices)
                                 : new Uint16Array(buffer, offset, indices);
  const [flat, normals] = creasedNormals(positions, index, Math.PI / 6);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(flat, 3));
  geometry.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

// Per-corner normals: each corner of a face averages the faces round its
// vertex that are within `crease` of the face's own, weighted by area.
//
// three.js has this as toCreasedNormals, and on these meshes it took 50 s
// (measured, in Node): CAD exports fan dozens of thin triangles round one
// vertex, and its string-keyed hashing does not survive that. This is the
// same arithmetic over typed arrays and a vertex-to-face index: 0.4 s.
function creasedNormals(positions, index, crease) {
  const faces = index.length / 3;
  const verts = positions.length / 3;
  const weighted = new Float32Array(faces * 3);  // cross product: area-weighted
  const unit = new Float32Array(faces * 3);
  for (let f = 0; f < faces; f += 1) {
    const a = 3 * index[3 * f], b = 3 * index[3 * f + 1], c = 3 * index[3 * f + 2];
    const ux = positions[b] - positions[a], uy = positions[b + 1] - positions[a + 1];
    const uz = positions[b + 2] - positions[a + 2];
    const vx = positions[c] - positions[a], vy = positions[c + 1] - positions[a + 1];
    const vz = positions[c + 2] - positions[a + 2];
    const x = uy * vz - uz * vy, y = uz * vx - ux * vz, z = ux * vy - uy * vx;
    const l = Math.hypot(x, y, z) || 1;
    weighted.set([x, y, z], 3 * f);
    unit.set([x / l, y / l, z / l], 3 * f);
  }
  // Which faces touch each vertex, as offsets into one flat array.
  const start = new Uint32Array(verts + 1);
  for (let i = 0; i < index.length; i += 1) start[index[i] + 1] += 1;
  for (let v = 0; v < verts; v += 1) start[v + 1] += start[v];
  const fill = start.slice(0, verts);
  const around = new Uint32Array(index.length);
  for (let i = 0; i < index.length; i += 1) around[fill[index[i]]++] = (i / 3) | 0;

  const cos = Math.cos(crease);
  const outP = new Float32Array(faces * 9);
  const outN = new Float32Array(faces * 9);
  for (let f = 0; f < faces; f += 1) {
    const fx = unit[3 * f], fy = unit[3 * f + 1], fz = unit[3 * f + 2];
    for (let k = 0; k < 3; k += 1) {
      const v = index[3 * f + k];
      const o = 9 * f + 3 * k;
      let x = 0, y = 0, z = 0;
      for (let s = start[v]; s < start[v + 1]; s += 1) {
        const g = 3 * around[s];
        if (fx * unit[g] + fy * unit[g + 1] + fz * unit[g + 2] >= cos) {
          x += weighted[g]; y += weighted[g + 1]; z += weighted[g + 2];
        }
      }
      const l = Math.hypot(x, y, z) || 1;
      outN[o] = x / l; outN[o + 1] = y / l; outN[o + 2] = z / l;
      outP[o] = positions[3 * v]; outP[o + 1] = positions[3 * v + 1]; outP[o + 2] = positions[3 * v + 2];
    }
  }
  return [outP, outN];
}

// A joint's ring: most of a circle round its axis, and an arrowhead at the
// end pointing the way a positive angle turns. Drawn over the meshes.
function axisRing(axis, radius = 0.032) {
  const group = new THREE.Group();
  const arc = Math.PI * 1.6;
  const material = () => new THREE.MeshBasicMaterial({ depthTest: false, transparent: true,
                                                       opacity: 0.95 });
  const torus = new THREE.Mesh(new THREE.TorusGeometry(radius, 0.0016, 8, 64, arc), material());
  const head = new THREE.Mesh(new THREE.ConeGeometry(0.0055, 0.014, 16), material());
  head.position.set(radius * Math.cos(arc), radius * Math.sin(arc), 0);
  head.rotation.z = arc;  // the cone points along +y; turn it onto the tangent
  group.add(torus, head);
  for (const m of group.children) m.renderOrder = 3;
  group.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), axis);
  group.visible = false;
  return group;
}
