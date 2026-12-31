// 3VN Robotics course site: the browser lab.
//
// The course's robot in a page (the SO-101 today): its upstream meshes on
// its joints, limits
// and poses from the profile, moved on the keys of `make drive`. It is
// written into the site by lab/build_lab.py, which also writes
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
// The version the page loaded this file with (lab.js?v=...). Everything
// else in lab/ is fetched with it too, so a cached week-old copy of any
// one file is never mixed with a new page.
const V = new URL(import.meta.url).search;
// Every control that cannot be used yet says why, in one way: greyed (the
// stylesheet's :disabled) and its tooltip starting "Locked:". `why` is the
// reason or falsy; `ok` is the tooltip when it can be used.
function gate(node, why, ok = '') {
  if (!node) return;
  node.disabled = !!why;
  node.title = why ? `Locked: ${why}` : ok;
}
const lab = $('#lab');
lab.classList.add('js');
// The front page: a card per stage under the simulation, each swapping in
// that stage's finished scene from its <template>. The scene is fixed for
// the life of this module, so a swap loads a fresh copy of it (the same
// file under a new #fragment: a new module, the same cached download);
// the old copy sees its block leave the page and stops (frame()).
const cards = $$('.stage-card[data-stage]');
if (cards.length && !window.__labStageCards) {
  window.__labStageCards = true;
  let copies = 0;
  for (const card of cards) {
    card.addEventListener('click', () => {
      const template = document.getElementById(`scene-${card.dataset.stage}`);
      const holder = document.getElementById('stage-sim');
      if (!template || !holder || card.getAttribute('aria-pressed') === 'true') return;
      for (const c of cards) c.setAttribute('aria-pressed', String(c === card));
      holder.replaceChildren(template.content.cloneNode(true));
      import(`${import.meta.url.split('#')[0]}#${++copies}`).catch((e) => console.error(e));
    });
  }
}
// In a lesson the lab is one block in the page (`inline`), with that
// lesson's scene: the features its stage has reached. On the Lab page it
// is the whole page, with every feature. Either way the page says which.
const INLINE = lab.classList.contains('inline');
const SCENE = new Set((lab.dataset.scene || '').split(' ').filter(Boolean));
const has = (feature) => SCENE.has(feature);
// A phone or tablet has room for one panel. Close the other now, before
// the downloads, or the loading line and any error sit under two panels.
if (!INLINE && window.matchMedia('(max-width: 899px)').matches) {
  const extra = document.getElementById(
    new URLSearchParams(location.search).get('task') ? 'p-joints' : 'p-tasks');
  if (extra) extra.hidden = true;
}

// No Web Serial on a narrow screen (a phone, or Safari or Firefox): the
// Arm and Leader panels could only say so, so the Hardware menu leaves
// them out. On a computer they stay, to say which browser to use.
if (!INLINE && !('serial' in navigator) && window.matchMedia('(max-width: 899px)').matches) {
  for (const id of ['p-arm', 'p-leader']) {
    const b = document.querySelector(`[data-toggle="${id}"]`);
    if (b) b.hidden = true;
  }
}
// The real board (board.js), in the page the chess app opens: that app has
// the real arm and its cameras, so the panels that would take them go. Its
// own panel takes the tasks' place, whose cube would stand in the board.
const REAL_BOARD = !INLINE && new URLSearchParams(location.search).get('board') === 'real';
if (REAL_BOARD) {
  for (const id of ['p-tasks', 'p-arm', 'p-leader', 'p-webcam', 'p-record']) {
    for (const b of document.querySelectorAll(`[data-toggle="${id}"]`)) b.hidden = true;
  }
  for (const b of document.querySelectorAll('[data-toggle="p-board"]')) b.hidden = false;
  for (const id of ['p-tasks', 'p-joints']) document.getElementById(id)?.setAttribute('hidden', '');
}
// A menu in the tool bar with nothing left in it goes too.
for (const pop of document.querySelectorAll('.lab-dock .dock-pop')) {
  if (![...pop.querySelectorAll('button')].some((b) => !b.hidden)) {
    const opener = document.querySelector(`[popovertarget="${pop.id}"]`);
    if (opener) opener.hidden = true;
  }
}

const deg = (r) => (r * 180) / Math.PI;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const fmt = (v, n = 3) => (v >= 0 ? '+' : '') + v.toFixed(n);
// Text from lab.json that goes into innerHTML: lesson titles are prose.
const escHTML = (t) => String(t).replace(/[&<>"]/g,
  (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

function start() {
  main().catch((error) => {
    console.error(error);
    lab.dataset.state = 'error';
    $('#lab-progress-text').textContent =
      'The simulation could not start: ' + (error && error.message ? error.message : error);
  });
}
// In a lesson, nothing heavy is fetched until the block is nearly on
// screen: a reader who never scrolls that far downloads only this file.
if (INLINE && 'IntersectionObserver' in window) {
  const seen = new IntersectionObserver((entries) => {
    if (entries.some((e) => e.isIntersecting)) { seen.disconnect(); start(); }
  }, { rootMargin: '400px 0px' });
  seen.observe(lab);
} else {
  start();
}

async function main() {
  const progress = $('#lab-progress');
  if (INLINE) {
    lab.dataset.state = 'loading';
    $('#lab-progress-text').textContent = 'Loading the simulation…';
  }
  try {
    THREE = await import(`./three/three.module.min.js${V}`);
    ({ OrbitControls } = await import(`./three/OrbitControls.js${V}`));
  } catch (e) {
    throw new Error(`three.js did not load (${e && e.message ? e.message : e}).`);
  }
  const response = await fetch(new URL(`lab.json${V}`, HERE));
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
  // In a lesson the view is inert until it is clicked or focused: the
  // wheel scrolls the page and a finger pans it, and the keys type as
  // usual, until the reader means to drive. Clicking outside lets go.
  let active = !INLINE;
  controls.enabled = active;
  const activate = () => {
    if (active) return;
    active = true;
    controls.enabled = true;
    lab.classList.add('active');
  };
  const deactivate = () => {
    if (!INLINE || !active) return;
    active = false;
    controls.enabled = false;
    lab.classList.remove('active');
  };
  if (INLINE) {
    canvas.addEventListener('pointerdown', activate);
    canvas.addEventListener('focus', activate);
    document.addEventListener('pointerdown', (e) => { if (!lab.contains(e.target)) deactivate(); });
    lab.addEventListener('focusout', (e) => { if (!lab.contains(e.relatedTarget)) deactivate(); });
  }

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
    // The real board's one panel is at the left: the picture is centred beside it.
    if (phone() && !INLINE) camera.setViewOffset(w, h, 0, Math.round(h * 0.2), w, h);
    else if (REAL_BOARD) camera.setViewOffset(w, h, -Math.round(Math.min(170, w * 0.14)), 0, w, h);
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
    const res = await fetch(new URL(`${model.meshes[name]}${V}`, HERE));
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
  // Whether the frames are drawn. In game mode the eye on the floor card
  // decides, along with the card itself; outside it, F does.
  let framesOn = false;
  let game = false;
  let cardShown = true;
  // The floor card shows the controller's map instead of the keys while a
  // controller is the last thing used; it shows outside game mode too.
  let padCard = false;
  const framesShown = () => has('frames') && (game ? cardShown : framesOn);
  function showFrames() {
    for (const f of frames) f.visible = framesShown();
    dirty = true;
  }
  // The reach volume (Show > Reach): whether it is drawn, and whether the
  // limits have changed since it was last built.
  let reachOn = false;
  let reachStale = true;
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
  // Everything placed around the arm -- the cube, the camera, the key
  // guide, the gizmo, the game's speeds -- is sized from the robot itself:
  // REACH, how far the tool is from the base at home, and FORWARD, which
  // way it points there. Nothing is in SO-101 metres, so another arm's
  // description and profile get a world that fits it. SCALE is that reach
  // against the SO-101's 0.39 m, for sizes tuned by eye on it.
  const homeTool = links[model.arm.tool_frame].getWorldPosition(new THREE.Vector3());
  const homeBase = links[model.arm.base_frame].getWorldPosition(new THREE.Vector3());
  const REACH = Math.max(0.05, Math.hypot(homeTool.x - homeBase.x, homeTool.y - homeBase.y,
                                          homeTool.z - homeBase.z));
  const SCALE = REACH / 0.39;
  const FORWARD = new THREE.Vector2(homeTool.x - homeBase.x, homeTool.y - homeBase.y);
  if (FORWARD.lengthSq() < 1e-8) FORWARD.set(1, 0);
  FORWARD.normalize();
  const LEFT = new THREE.Vector2(-FORWARD.y, FORWARD.x);
  // What a robot's profile may say about its lab (all optional):
  // start_pose, the pose game mode starts from; direct_joints, the arm
  // joints the Q/E and A/D keys turn directly rather than through the solve.
  const LAB = model.lab || {};
  let moved = false;
  function resetView() {
    const vfov = THREE.MathUtils.degToRad(camera.fov);
    const hfov = 2 * Math.atan(Math.tan(vfov / 2) * camera.aspect);
    // The real board has to show whole above a phone's sheet: in the upper three fifths (resize).
    const above = REAL_BOARD && phone() ? 2 * Math.atan(Math.tan(vfov / 2) * 0.6) : vfov;
    const distance = (sphere.radius * 1.1) / Math.sin(Math.min(above, hfov) / 2);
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
  // ------------------------------------------------------ fitted parts
  // Parts fitted to the real arm that its description does not have: the
  // SO-101's table clamp. lab.json gives each one's shapes (outlines
  // raised between two heights, in its parent link) and where it stops
  // the joints beside it, which build_lab.py worked out from the meshes
  // and checked against the real arm's measured stops. While a part is
  // on, those stops are the joints' limits; taken off, the description's
  // limits are back. What is below the bench top is drawn faint: the
  // bench is a floor here, where the real one is a table with an edge.
  // Added after the view is framed, so the frame stays the arm's.
  const fullRange = Object.fromEntries(Object.keys(J).map((n) => [n, [J[n].lower, J[n].upper]]));
  const fitted = {};
  // A fitted part that is a mesh in place of one of the description's:
  // the wrist camera mount, upstream's one-piece replacement for the
  // gripper's body. Drawn where the mesh it replaces is (build_lab.py
  // checked the two share a frame), with the camera board on its plate,
  // and the camera itself (wristCam) looking out of the lens. On, the
  // replaced mesh is hidden and the bench feels the mount instead.
  let wristCam = null;
  let wristInset = null;     // its picture in the view: set up with the overhead's, below
  let wristViewOn = false;
  function fitMesh(part) {
    const link = links[part.parent];
    const old = linkMeshes[part.parent].find((m) => m.geometry === geometries[part.replaces]);
    const geometry = geometries[part.mesh];
    if (!old || !geometry) return null;
    const group = new THREE.Group();
    // Grey, as the clamp is: a part fitted to the arm, not one of its own.
    const solid = new THREE.MeshStandardMaterial({ color: 0x8b94a3, roughness: 0.7, metalness: 0 });
    const mount = new THREE.Mesh(geometry, solid);
    mount.position.copy(old.position);
    mount.quaternion.copy(old.quaternion);
    mount.scale.setScalar(part.scale);
    mount.castShadow = mount.receiveShadow = true;
    group.add(mount);
    // The mount's own frame, in metres: where the board and the camera go.
    const rig = new THREE.Group();
    rig.position.copy(old.position);
    rig.quaternion.copy(old.quaternion);
    group.add(rig);
    link.add(group);
    const cam = part.camera;
    if (cam) {
      const look = new THREE.Vector3().fromArray(cam.look).normalize();
      const at = new THREE.Vector3().fromArray(cam.xyz);
      // The board (32 x 32 x 1.6 mm) on the plate, and its lens up to
      // where the camera sees from: drawn so the arm looks like the real
      // one, behind the camera's near plane so its picture is clear.
      const up = new THREE.Vector3().fromArray(cam.up);
      const back = look.clone().negate();
      const y = up.clone().addScaledVector(back, -up.dot(back)).normalize();
      const x = new THREE.Vector3().crossVectors(y, back);
      const turn = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, back));
      const dark = new THREE.MeshStandardMaterial({ color: 0x1f2a24, roughness: 0.5, metalness: 0.1 });
      const board = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.032, 0.0016), dark);
      board.position.copy(at).addScaledVector(look, -0.0092);
      board.quaternion.copy(turn);
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.005, 0.0084, 20),
                                  new THREE.MeshStandardMaterial({ color: 0x111111, roughness: 0.3, metalness: 0.3 }));
      lens.position.copy(at).addScaledVector(look, -0.0042);
      lens.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), look);
      for (const m of [board, lens]) { m.castShadow = true; rig.add(m); }
      // A three.js camera looks along its own -Z with +Y up: `back` and `y`.
      const aspect = cam.width / cam.height;
      const vfov = 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(cam.hfov_deg) / 2) / aspect);
      wristCam = new THREE.PerspectiveCamera(THREE.MathUtils.radToDeg(vfov), aspect, 0.005, 1.7 * REACH);
      wristCam.position.copy(at);
      wristCam.quaternion.copy(turn);
      rig.add(wristCam);
    }
    // The bench's sample points for the link, with the mount on and off.
    const without = samples[part.parent];
    let withMount = null;
    if (without) {
      mount.updateMatrix();
      const pos = geometry.attributes.position;
      const stride = Math.max(1, Math.floor(pos.count / 1500));
      withMount = [];
      for (const m of linkMeshes[part.parent]) {
        if (m === old) continue;
        m.updateMatrix();
        const mp = m.geometry.attributes.position;
        const st = Math.max(1, Math.floor(mp.count / 500));
        for (let i = 0; i < mp.count; i += st) withMount.push(new THREE.Vector3().fromBufferAttribute(mp, i).applyMatrix4(m.matrix));
      }
      for (let i = 0; i < pos.count; i += stride) withMount.push(new THREE.Vector3().fromBufferAttribute(pos, i).applyMatrix4(mount.matrix));
    }
    const onChange = (on) => {
      old.visible = !on;
      if (without) samples[part.parent] = on ? withMount : without;
      if (wristInset) setWristView(wristViewOn);
      // On or off, it keeps the arm out of a different set of poses.
      reachStale = true;
      if (reachOn) buildReach();
    };
    return { part, group, solid, on: true, pending: false, onChange, mount, rig };
  }
  for (const [name, part] of Object.entries(model.fitted || {})) {
    if (!has(name) || !links[part.parent]) continue;
    if (part.mesh) {
      const f = fitMesh(part);
      if (f) { fitted[name] = f; f.onChange(true); }
      continue;
    }
    const group = new THREE.Group();
    group.position.fromArray(part.xyz);
    group.rotation.z = part.yaw;
    links[part.parent].add(group);
    robot.updateMatrixWorld(true);
    const floor = -group.getWorldPosition(new THREE.Vector3()).z;  // the bench, in the part's frame
    const solid = new THREE.MeshStandardMaterial({ color: 0x8b94a3, roughness: 0.8, metalness: 0 });
    const faint = new THREE.MeshStandardMaterial({ color: 0x8b94a3, roughness: 0.8, metalness: 0,
                                                   transparent: true, opacity: 0.22, depthWrite: false });
    const edge = new THREE.LineBasicMaterial({ color: 0x2a2f37, transparent: true, opacity: 0.55 });
    for (const shape of part.shapes) {
      const outline = new THREE.Shape(shape.outline.map(([x, y]) => new THREE.Vector2(x, y)));
      const [z0, z1] = shape.z;
      for (const [lo, hi, material] of [[Math.max(z0, floor), z1, solid], [z0, Math.min(z1, floor), faint]]) {
        if (hi - lo < 1e-4) continue;
        const geometry = new THREE.ExtrudeGeometry(outline, { depth: hi - lo, bevelEnabled: false });
        const mesh = new THREE.Mesh(geometry, material);
        mesh.position.z = lo;
        mesh.castShadow = mesh.receiveShadow = material === solid;
        group.add(mesh);
        if (material === solid) {
          const lines = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 30), edge);
          lines.position.z = lo;
          group.add(lines);
        }
      }
    }
    fitted[name] = { part, group, solid, on: true, pending: false };
  }

  // ------------------------------------------------------- keep clear
  // A fitted part that must keep clear of the arm it is on: the wrist
  // camera mount, whose bracket a folded arm drives into its own
  // shoulder (the stock gripper is clear there). The profile's
  // `keep_clear:` names the links (`of`) and the clearance; the part's
  // link and every link after it are the moving side. As in
  // arm/keep_clear.py, which policy_arm.py uses on the real arm:
  // each link in `of` is a grid of cells, a clearance on a side, marking
  // its surface, grown by one cell; the moving side is points no farther
  // apart than half a cell. A point in a marked cell is within reach.
  // A move that raises how many are is refused (frame(), below), so a
  // pose already in contact can still be left.
  const keepClear = (() => {
    const entry = Object.entries(fitted).find(([, f]) => f.part.keep_clear && f.mount);
    if (!entry) return null;
    const [, f] = entry;
    const rule = f.part.keep_clear;
    const cell = rule.clearance;
    const half = cell / 2;
    if (!rule.of.every((n) => links[n])) return null;
    // Every triangle of a geometry, placed by `matrix`, split n x n by its
    // longest edge; `put(x, y, z)` takes each point.
    const a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
    function spread(geometry, matrix, step, put) {
      const pos = geometry.attributes.position;
      const index = geometry.index;
      const count = index ? index.count : pos.count;
      for (let t = 0; t + 2 < count; t += 3) {
        a.fromBufferAttribute(pos, index ? index.getX(t) : t).applyMatrix4(matrix);
        b.fromBufferAttribute(pos, index ? index.getX(t + 1) : t + 1).applyMatrix4(matrix);
        c.fromBufferAttribute(pos, index ? index.getX(t + 2) : t + 2).applyMatrix4(matrix);
        const n = Math.max(1, Math.ceil(Math.max(a.distanceTo(b), b.distanceTo(c), c.distanceTo(a)) / step));
        const bx = b.x - a.x, by = b.y - a.y, bz = b.z - a.z;
        const cx = c.x - a.x, cy = c.y - a.y, cz = c.z - a.z;
        for (let i = 0; i <= n; i++) {
          for (let j = 0; j <= n - i; j++) {
            const s = i / n, u = j / n;
            put(a.x + s * bx + u * cx, a.y + s * by + u * cy, a.z + s * bz + u * cz);
          }
        }
      }
    }
    const meshesOf = (name) => linkMeshes[name]
      .filter((m) => !(name === f.part.parent && m.geometry === geometries[f.part.replaces]))
      .map((m) => { m.updateMatrix(); return [m.geometry, m.matrix]; });
    // The moving side, in each link's own frame.
    const movers = [];
    const order = [f.part.parent];
    for (let k = 0; k < order.length; k++) {
      for (const j of model.joints) if (j.parent === order[k] && !order.includes(j.child)) order.push(j.child);
    }
    function buildMover(name) {
      const seen = new Set();
      const pts = [];
      const put = (x, y, z) => {
        const key = (Math.floor(x / half) + 2048) * 16777216 + (Math.floor(y / half) + 2048) * 4096 +
                    (Math.floor(z / half) + 2048);
        if (seen.has(key)) return;
        seen.add(key);
        pts.push(x, y, z);
      };
      const parts = meshesOf(name);
      if (name === f.part.parent) {
        f.mount.updateMatrix();
        parts.push([f.mount.geometry, f.mount.matrix]);
      }
      for (const [g, m] of parts) spread(g, m, half, put);
      // The camera board and its lens, where fitMesh() draws them.
      if (name === f.part.parent && f.part.camera) {
        const cam = f.part.camera;
        f.rig.updateMatrix();
        const at = new THREE.Vector3().fromArray(cam.xyz);
        const look = new THREE.Vector3().fromArray(cam.look).normalize();
        const up = new THREE.Vector3().fromArray(cam.up).addScaledVector(look, -new THREE.Vector3().fromArray(cam.up).dot(look)).normalize();
        const side = new THREE.Vector3().crossVectors(up, look.clone().negate());
        const p = new THREE.Vector3();
        const add = () => { p.applyMatrix4(f.rig.matrix); put(p.x, p.y, p.z); };
        for (const depth of [-0.01, -0.0084]) {
          for (let i = 0; i <= 32; i++) {
            for (let k = 0; k <= 32; k++) {
              p.copy(at).addScaledVector(side, -0.016 + i * 0.001).addScaledVector(up, -0.016 + k * 0.001)
                .addScaledVector(look, depth);
              add();
            }
          }
        }
        for (let i = 0; i <= 8; i++) {
          const t = -0.0084 + (i * 0.0084) / 8;
          const r = 0.005 + ((0.0045 - 0.005) * (t + 0.0084)) / 0.0084;
          for (let k = 0; k < 16; k++) {
            const turn = (2 * Math.PI * k) / 16;
            p.copy(at).addScaledVector(look, t).addScaledVector(side, r * Math.cos(turn)).addScaledVector(up, r * Math.sin(turn));
            add();
          }
        }
      }
      if (!pts.length) return;
      // Every 128th point too, for the reach's thousands of poses: it is
      // only drawn, and a contact is hundreds of points.
      const coarse = [];
      for (let i = 0; i < pts.length; i += 384) coarse.push(pts[i], pts[i + 1], pts[i + 2]);
      // A sphere round them all, to pass over a link it is nowhere near.
      const mid = [0, 0, 0];
      for (let i = 0; i < pts.length; i += 3) for (let k = 0; k < 3; k++) mid[k] += pts[i + k] / (pts.length / 3);
      let radius = 0;
      for (let i = 0; i < pts.length; i += 3) {
        radius = Math.max(radius, Math.hypot(pts[i] - mid[0], pts[i + 1] - mid[1], pts[i + 2] - mid[2]));
      }
      movers.push({ link: links[name], pts: Float32Array.from(pts), coarse: Float32Array.from(coarse), mid, radius });
    }
    // The links to keep clear of: a box of cells each, marked, grown by one.
    const grids = [];
    function buildGrid(name) {
      const parts = meshesOf(name);
      const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
      for (const [g, m] of parts) {
        const pos = g.attributes.position;
        for (let i = 0; i < pos.count; i++) {
          a.fromBufferAttribute(pos, i).applyMatrix4(m);
          lo[0] = Math.min(lo[0], a.x); lo[1] = Math.min(lo[1], a.y); lo[2] = Math.min(lo[2], a.z);
          hi[0] = Math.max(hi[0], a.x); hi[1] = Math.max(hi[1], a.y); hi[2] = Math.max(hi[2], a.z);
        }
      }
      const o = lo.map((v) => Math.floor(v / cell) - 2);
      const n = hi.map((v, k) => Math.floor(v / cell) - o[k] + 3);
      const marked = new Uint8Array(n[0] * n[1] * n[2]);
      const put = (x, y, z) => {
        marked[((Math.floor(x / cell) - o[0]) * n[1] + (Math.floor(y / cell) - o[1])) * n[2] + (Math.floor(z / cell) - o[2])] = 1;
      };
      for (const [g, m] of parts) spread(g, m, half, put);
      const bits = new Uint8Array(marked.length);
      for (let x = 0; x < n[0]; x++) {
        for (let y = 0; y < n[1]; y++) {
          for (let z = 0; z < n[2]; z++) {
            if (!marked[(x * n[1] + y) * n[2] + z]) continue;
            for (let dx = -1; dx <= 1; dx++) {
              for (let dy = -1; dy <= 1; dy++) {
                for (let dz = -1; dz <= 1; dz++) {
                  const X = x + dx, Y = y + dy, Z = z + dz;
                  if (X >= 0 && Y >= 0 && Z >= 0 && X < n[0] && Y < n[1] && Z < n[2]) bits[(X * n[1] + Y) * n[2] + Z] = 1;
                }
              }
            }
          }
        }
      }
      grids.push({ name, link: links[name], o, n, bits });
    }
    const into = new THREE.Matrix4();
    const rel = new THREE.Matrix4();
    // {link in `of`: points within reach} with the links as they are drawn
    // now (their world matrices up to date); `coarse` for the reach.
    function touching(coarse) {
      const out = {};
      for (const g of grids) {
        into.copy(g.link.matrixWorld).invert();
        let count = 0;
        for (const m of movers) {
          const e = rel.multiplyMatrices(into, m.link.matrixWorld).elements;
          const [mx, my, mz] = m.mid;
          const cx = (e[0] * mx + e[4] * my + e[8] * mz + e[12]) / cell;
          const cy = (e[1] * mx + e[5] * my + e[9] * mz + e[13]) / cell;
          const cz = (e[2] * mx + e[6] * my + e[10] * mz + e[14]) / cell;
          const r = m.radius / cell + 1;
          if (cx + r < g.o[0] || cx - r > g.o[0] + g.n[0] || cy + r < g.o[1] || cy - r > g.o[1] + g.n[1] ||
              cz + r < g.o[2] || cz - r > g.o[2] + g.n[2]) continue;
          const p = coarse ? m.coarse : m.pts;
          for (let i = 0; i < p.length; i += 3) {
            const x = Math.floor((e[0] * p[i] + e[4] * p[i + 1] + e[8] * p[i + 2] + e[12]) / cell) - g.o[0];
            if (x < 0 || x >= g.n[0]) continue;
            const y = Math.floor((e[1] * p[i] + e[5] * p[i + 1] + e[9] * p[i + 2] + e[13]) / cell) - g.o[1];
            if (y < 0 || y >= g.n[1]) continue;
            const z = Math.floor((e[2] * p[i] + e[6] * p[i + 1] + e[10] * p[i + 2] + e[14]) / cell) - g.o[2];
            if (z < 0 || z >= g.n[2]) continue;
            if (g.bits[(x * g.n[1] + y) * g.n[2] + z]) count++;
          }
        }
        if (count) out[g.name] = count;
      }
      return out;
    }
    // The same at a pose ({joint: q}, the rest where they are drawn); the
    // arm is drawn back as it was.
    // Only the links it reads brought up to date (and their parents):
    // cheaper than the whole arm, for the reach's thousands of poses.
    function refresh() {
      for (const m of movers) m.link.updateWorldMatrix(true, false);
      for (const g of grids) g.link.updateWorldMatrix(true, false);
    }
    function touchingAt(q) {
      for (const [n, v] of Object.entries(q)) if (J[n]) J[n].motion.quaternion.setFromAxisAngle(J[n].axisV, v);
      refresh();
      const out = touching(false);
      pose();
      return out;
    }
    const count = (t) => Object.values(t).reduce((s, v) => s + v, 0);
    const kc = { f, touching, touchingAt, refresh, count, hits: 0, against: [], at: 0, ready: false };
    // Built a link at a time, each in a task of its own (most of a second,
    // all told, on a laptop), so the page is drawn and answers between
    // them; the rule holds from when the last link is done, long before
    // an arm can be connected and armed.
    const steps = [...order.map((n) => () => buildMover(n)), ...rule.of.map((n) => () => buildGrid(n))];
    const next = () => {
      const step = steps.shift();
      if (step) { step(); setTimeout(next, 0); return; }
      kc.ready = true;
      reachStale = true;
      if (reachOn) buildReach();
      dirty = true;
    };
    setTimeout(next, 0);
    return kc;
  })();
  // 'upper_arm_link' -> 'upper arm'.
  const plainLink = (name) => name.replace(/_link$/, '').replace(/_/g, ' ');
  const keepClearOn = () => !!(keepClear && keepClear.ready && keepClear.f.on);
  // Your own limits, set in the Joints panel: an arm joint's range made
  // narrower still, say short of where it touches the clamp. Radians,
  // either end may be null; kept in this browser, per profile. A limit set
  // with the joint outside it waits until the joint has been turned back.
  const MINE_KEY = `3vn-lab:limits:${model.profile}`;
  let mine = {};
  try { mine = JSON.parse(localStorage.getItem(MINE_KEY) || '{}') || {}; } catch (e) { mine = {}; }
  mine = Object.fromEntries(Object.entries(mine)
    .filter(([n, v]) => ARM.includes(n) && Array.isArray(v) && v.length === 2)
    .map(([n, v]) => [n, v.map((x) => (Number.isFinite(x) ? x : null))]));
  const mineWaiting = new Set();
  // Each joint's limits: the description's, narrowed by every part that is
  // on, then by yours.
  function fitLimits() {
    for (const [n, [lo, hi]] of Object.entries(fullRange)) { J[n].lower = lo; J[n].upper = hi; }
    for (const f of Object.values(fitted)) {
      if (!f.on) continue;
      for (const [n, [lo, hi]] of Object.entries(f.part.stops || {})) {
        if (!J[n]) continue;
        J[n].lower = Math.max(J[n].lower, lo);
        J[n].upper = Math.min(J[n].upper, hi);
      }
    }
    for (const [n, [lo, hi]] of Object.entries(mine)) {
      if (!J[n] || mineWaiting.has(n)) continue;
      if (lo !== null) J[n].lower = Math.min(Math.max(J[n].lower, lo), J[n].upper);
      if (hi !== null) J[n].upper = Math.max(Math.min(J[n].upper, hi), J[n].lower);
    }
    // New limits, a new reach.
    reachStale = true;
    if (reachOn) buildReach();
  }
  // Whether this end of a joint's range is your limit.
  const mineAt = (n, end) => {
    const at = mine[n] ? mine[n][end === 'upper' ? 1 : 0] : null;
    return at !== null && !mineWaiting.has(n) && Math.abs(J[n][end] - at) < 1e-9;
  };
  fitLimits();
  // The part, if any, that makes this end of a joint's range: its title.
  function stopper(n, end) {
    for (const f of Object.values(fitted)) {
      const stop = f.on && (f.part.stops || {})[n];
      if (!stop) continue;
      const at = end === 'upper' ? stop[1] : stop[0];
      if (Math.abs(at - fullRange[n][end === 'upper' ? 1 : 0]) > 1e-6 && Math.abs(at - J[n][end]) < 1e-9 && !mineAt(n, end)) {
        return f.part.title.toLowerCase();
      }
    }
    return '';
  }
  const limitNote = (n, end) => (mineAt(n, end) ? `${n} at your limit`
    : stopper(n, end) ? `${n} against the ${stopper(n, end)}` : `${n} at its limit`);

  // ------------------------------------------------------- the reach
  // Where the tool can go, drawn as glass round the arm: worked out from
  // the joints' limits as they are now (the description's, a fitted
  // part's, yours), so taking the clamp off widens it.
  //
  // The first arm joint turns the rest of the arm about an upright axis,
  // so the volume is one side-on outline swept through that joint's range.
  // The outline: with the first joint at zero, every other arm joint is
  // stepped through its range and the tool's point kept, in the plane of
  // the arm (s along the arm's forward, h up the first joint's axis), if
  // it is above the bench. Seen from the second joint's axis, each
  // direction's nearest and farthest points make the outline.
  let reachMesh = null;
  function reachOutline() {
    const pan = J[ARM[0]];
    const rest = ARM.slice(1);
    const tool = links[model.arm.tool_frame];
    const panAt = pan.motion.getWorldPosition(new THREE.Vector3());
    const up = pan.axisV.clone().applyQuaternion(pan.motion.parent.getWorldQuaternion(new THREE.Quaternion())).normalize();
    // The arm's forward at home, square to that axis.
    const fwd = new THREE.Vector3(FORWARD.x, FORWARD.y, 0);
    fwd.addScaledVector(up, -fwd.dot(up)).normalize();
    pan.motion.quaternion.identity();
    // Steps per joint: finer for the joints that move the tool most; a
    // last joint that only turns the jaw (wrist roll) needs few.
    const steps = rest.map((n, k) => (k === rest.length - 1 && rest.length > 2 ? 4 : 16));
    const pts = [];
    const p = new THREE.Vector3();
    const walk = (k) => {
      if (k === rest.length) {
        tool.updateWorldMatrix(true, false);
        tool.getWorldPosition(p);
        if (p.z < 0) return;
        // Not where a part that keeps clear (the wrist camera mount) would
        // be into the arm: the reach it leaves is the reach.
        if (keepClearOn()) {
          keepClear.refresh();
          if (keepClear.count(keepClear.touching(true))) return;
        }
        p.sub(panAt);
        pts.push([p.dot(fwd), p.dot(up)]);
        return;
      }
      const j = J[rest[k]];
      for (let i = 0; i < steps[k]; i++) {
        const q = j.lower + ((j.upper - j.lower) * i) / (steps[k] - 1);
        j.motion.quaternion.setFromAxisAngle(j.axisV, q);
        walk(k + 1);
      }
    };
    walk(0);
    pose();   // the arm back where it was
    if (pts.length < 3) return null;
    // Round the second joint's origin, in the same plane.
    const o = J[rest[0]].motion.getWorldPosition(new THREE.Vector3()).sub(panAt);
    const oc = [o.dot(fwd), o.dot(up)];
    const BINS = 120;
    const near = new Array(BINS).fill(Infinity);
    const far = new Array(BINS).fill(-Infinity);
    const nearAt = [], farAt = [];
    for (const [s, h] of pts) {
      const a = Math.atan2(h - oc[1], s - oc[0]);
      const b = Math.min(BINS - 1, Math.floor(((a + Math.PI) / (2 * Math.PI)) * BINS));
      const d = Math.hypot(s - oc[0], h - oc[1]);
      if (d < near[b]) { near[b] = d; nearAt[b] = [s, h]; }
      if (d > far[b]) { far[b] = d; farAt[b] = [s, h]; }
    }
    // Start after the widest run of empty directions, so the outline goes
    // round the reachable sector in one sweep.
    let best = -1, bestLen = -1;
    for (let b = 0; b < BINS; b++) {
      if (far[b] > -Infinity) continue;
      let len = 0;
      while (len < BINS && far[(b + len) % BINS] === -Infinity) len++;
      if (len > bestLen) { bestLen = len; best = b; }
    }
    const first = best < 0 ? 0 : (best + bestLen) % BINS;
    const order = [];
    for (let i = 0; i < BINS; i++) {
      const b = (first + i) % BINS;
      if (far[b] > -Infinity) order.push(b);
    }
    const outer = order.map((b) => farAt[b]);
    // A hole round the joint only if the tool cannot come near it.
    const inner = order.map((b) => nearAt[b]).reverse();
    // (All the way round, the outline is the outer edge alone.)
    const hole = near.every((d, b) => far[b] === -Infinity || d > 0.15 * REACH);
    const ring = best < 0 ? outer : hole ? outer.concat(inner) : outer.concat([oc]);
    return { ring, panAt, up, fwd };
  }
  function buildReach() {
    if (reachMesh) {
      scene.remove(reachMesh);
      reachMesh.traverse((m) => { if (m.geometry) m.geometry.dispose(); if (m.material) m.material.dispose(); });
      reachMesh = null;
    }
    reachStale = false;
    const shape = reachOutline();
    if (!shape) return;
    const { ring, panAt, up, fwd } = shape;
    const pan = J[ARM[0]];
    const lo = pan.lower, hi = pan.upper;
    const whole = hi - lo >= 2 * Math.PI - 1e-3;
    const M = Math.max(8, Math.ceil(((hi - lo) / (2 * Math.PI)) * 96));
    const N = ring.length;
    const pos = [];
    const at = (theta, [s, h]) => {
      const d = fwd.clone().applyAxisAngle(up, theta);
      return panAt.clone().addScaledVector(d, s).addScaledVector(up, h);
    };
    for (let k = 0; k <= M; k++) {
      const theta = lo + ((hi - lo) * k) / M;
      for (const pt of ring) pos.push(...at(theta, pt).toArray());
    }
    const index = [];
    for (let k = 0; k < M; k++) {
      for (let i = 0; i < N; i++) {
        const a = k * N + i, b = k * N + ((i + 1) % N), c = a + N, d = b + N;
        index.push(a, b, d, a, d, c);
      }
    }
    // The two flat ends, where the first joint stops.
    if (!whole) {
      const tris = THREE.ShapeUtils.triangulateShape(ring.map(([s, h]) => new THREE.Vector2(s, h)), []);
      for (const [k, flip] of [[0, true], [M, false]]) {
        for (const [a, b, c] of tris) {
          if (flip) index.push(k * N + a, k * N + c, k * N + b);
          else index.push(k * N + a, k * N + b, k * N + c);
        }
      }
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    geometry.setIndex(index);
    geometry.computeVertexNormals();
    const colour = accentColour();
    const glass = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({
      color: colour, transparent: true, opacity: 0.13, roughness: 0.15, metalness: 0,
      side: THREE.DoubleSide, depthWrite: false }));
    // Its rim, faintly, so the shape reads where the glass is edge-on.
    const rim = new THREE.LineSegments(new THREE.EdgesGeometry(geometry, 35),
      new THREE.LineBasicMaterial({ color: colour, transparent: true, opacity: 0.28, depthWrite: false }));
    reachMesh = new THREE.Group();
    reachMesh.add(glass, rim);
    reachMesh.renderOrder = 3;
    reachMesh.visible = reachOn;
    scene.add(reachMesh);
    dirty = true;
  }
  function setReach(on) {
    reachOn = on;
    if (on && (reachStale || !reachMesh)) buildReach();
    if (reachMesh) reachMesh.visible = on;
    for (const b of $$('[data-reach]')) b.setAttribute('aria-pressed', String(on));
    dirty = true;
  }
  for (const b of $$('[data-reach]')) b.addEventListener('click', () => setReach(!reachOn));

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
  // The sorting scene's scripted policy, while it runs; a goal it sends
  // is marked, so any other goal (a key, a slider, the leader) stops it.
  let policy = null;
  let policyDriving = false;
  let takeBack = () => {};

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
    dbgDrop();
    if (policy && !policyDriving) takeBack();
    const replaying = player;
    player = null;
    cue = null;
    const now = performance.now();
    const old = ctl[group];
    const to = {};
    for (const [name, value] of Object.entries(goal)) to[name] = clamp(value, J[name].lower, J[name].upper);
    // The arm's target is what was commanded, not what was asked for. A
    // slider's range is the description's, and a fitted part (the clamp)
    // stops the joint short of it: dragged past the stop, the target stays
    // on the stop, so the slider shows it and the next jog back moves.
    if (group === 'arm') for (const name of Object.keys(to)) if (name in target) target[name] = to[name];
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
      // Inside the limits as they are now: a recording made with the clamp
      // off does not pass through it once it is back on.
      ALL.forEach((name, k) => { J[name].q = clamp(a.q[k] + (b.q[k] - a.q[k]) * f, J[name].lower, J[name].upper); });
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
  let walk = null;              // the debugger: {stops, at, held}
  let pauseOnActions = false;   // hold each action until it is stepped through
  let selected = 0;
  let speed = teleop.speed;
  let message = '';
  // What has happened, and when: a task's `did` must happen while it is
  // the current task (or in the second before the tick that ends the last).
  const events = new Map();

  function say(text) { message = text; status(); }
  function jog(direction, n = selected) {
    if (dbgBusy()) return;
    selected = n;
    const name = ARM[selected];
    const j = J[name];
    const before = target[name];
    const wanted = target[name] + teleop.jog_steps[speed] * direction;
    const clamped = clamp(wanted, j.lower, j.upper);
    if (clamped !== wanted) message = limitNote(name, wanted > j.upper ? 'upper' : 'lower');
    const goal = { ...target, [name]: clamped };
    act('jog', { joint: name, from: before.toFixed(3), step: (teleop.jog_steps[speed] * direction).toFixed(3),
                 wanted: wanted.toFixed(3), target: clamped.toFixed(3),
                 clamped: clamped !== wanted ? `, clamped to its limit, ${clamped.toFixed(3)}` : '',
                 seconds: teleop.jog_seconds, positions: ARM.map((n2) => goal[n2].toFixed(3)).join(', ') },
        goal, () => {
          target[name] = clamped;
          command('arm', { ...target }, teleop.jog_seconds);
          events.set('jog', performance.now());
        });
  }
  function goHome() {
    if (dbgBusy()) return;
    const goal = { ...target };
    ARM.forEach((n) => { goal[n] = 0; });
    message = 'homing';
    act('home', { seconds: teleop.home_seconds, positions: ARM.map(() => '0.000').join(', ') },
        goal, () => {
          ARM.forEach((n) => { target[n] = 0; });
          command('arm', { ...target }, teleop.home_seconds);
          events.set('home', performance.now());
        });
  }
  function jaw(direction) {
    if (dbgBusy()) return;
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
    act('jaw', { from: gripTarget.toFixed(3), target: next.toFixed(3) },
        { ...target, [GRIP]: next }, () => {
          gripTarget = next;
          command('gripper', { [GRIP]: gripTarget }, teleop.jog_seconds);
        });
  }
  function goPose(name, quiet = false) {
    if (!quiet && dbgBusy()) return;
    const goal = { ...target };
    model.poses[name].forEach((v, k) => { goal[ARM[k]] = v; });
    message = `to ${name}`;
    const send = () => {
      model.poses[name].forEach((v, k) => { target[ARM[k]] = v; });
      command('arm', { ...target }, 1.0);
      // The pose button that sends the arm where `h` does homes it too: a
      // reader on a touch screen has no `h` key.
      if (model.poses[name].every((v) => v === 0)) events.set('home', performance.now());
    };
    if (quiet) send();
    else act('pose', { pose: name, seconds: 1.0, positions: model.poses[name].map((v) => v.toFixed(3)).join(', ') }, goal, send);
  }

  const DRIVE = new Set(['w', 'a', 's', 'd']);
  window.addEventListener('keydown', (event) => {
    // A shortcut (Cmd, or Ctrl on its own) is the browser's, and so is Alt
    // with a letter or a digit (Alt+D, Alt+F, Linux's Alt+1..8). AltGr
    // (Ctrl and Alt together) and macOS's Option type other characters,
    // such as [ and ] on many layouts: those are ours.
    if (event.metaKey || (event.ctrlKey && !event.altKey)) return;
    if (event.altKey && (event.key.length !== 1 || /^[a-z0-9]$/i.test(event.key))) return;
    if (INLINE && !active) return;
    const el = event.target;
    if (el && (el.isContentEditable || /^(TEXTAREA|SELECT)$/.test(el.tagName) ||
               (el.tagName === 'INPUT' && el.type !== 'range'))) return;
    if (has('teleop') && event.code === 'KeyG' && !event.repeat) {
      event.preventDefault();
      setGame(!game);
      return;
    }
    if (game && event.code === 'KeyK' && !event.repeat) {
      event.preventDefault();
      setCard(!cardShown);
      return;
    }
    // Space and the arrows on a focused button, link, tab or slider are
    // that control's: pressing it, or moving the slider.
    const control = el && el.closest && el.closest('button, a, summary, input, select, [role="tab"], [role="slider"]');
    if (game && !(control && (event.code === 'Space' || event.code.startsWith('Arrow'))) && gameKey(event, true)) return;
    const drive = has('teleop');
    const k = event.key;
    let used = true;
    const was = { selected, speed };
    message = '';
    if (drive && k >= '1' && k <= '9') {
      const n = Number(k) - 1;
      if (n < ARM.length) selected = n;
      else message = `no joint ${k}: this arm has ${ARM.length}`;
    // Not Tab: `make drive` uses it for the next joint, but in a page it
    // moves focus, and taking it would trap a keyboard user in the view.
    } else if (drive && (k === ',' || k === '<')) jog(-1);
    else if (drive && (k === '.' || k === '>')) jog(+1);
    else if (drive && k === '[') jaw(+1);
    else if (drive && k === ']') jaw(-1);
    else if (drive && (k === '-' || k === '_')) { speed = Math.max(0, speed - 1); showStep(); }
    else if (drive && (k === '+' || k === '=')) { speed = Math.min(teleop.jog_steps.length - 1, speed + 1); showStep(); }
    else if ((drive || has('sliders')) && (k === 'h' || k === 'H')) goHome();
    else if (drive && DRIVE.has(k.toLowerCase())) noBase();
    else if (has('frames') && (k === 'f' || k === 'F')) setFrames(!framesShown());
    else if (k === 'v' || k === 'V') resetView();
    else used = false;
    if (used) {
      event.preventDefault();
      after(was);
    }
  });
  window.addEventListener('keyup', (event) => { if (game) gameKey(event, false); });

  // ------------------------------------------------------------ game mode
  // The other way to drive, like a crane game: hold keys and the TOOL
  // moves through space, along the base frame's axes -- X forward, Y left,
  // Z up (REP-103, the frames lesson) -- shown by arrows riding the jaw.
  // The joints follow by differential inverse kinematics: each frame, how
  // far the tool moves for a small turn of the shoulder, lift and elbow
  // (the Jacobian), solved by damped least squares for the turns that move
  // it the way the keys ask. A small, local solve; the course's own solver,
  // solve() in kinematics.py, is the "Solve the arm" lesson. Q/E tilt and
  // A/D roll the wrist.
  // It is velocity control, so letting go, or leaving the window, brakes.
  // (game itself is declared with the frames, which it also decides.)
  const held = new Map();      // event.code -> [axis, direction]
  const toolV = { x: 0, y: 0, z: 0 };
  const wristV = [0, 0];
  let boost = false;
  let gameNote = '';
  const GAME_KEYS = {
    ArrowUp: ['x', 1], ArrowDown: ['x', -1], ArrowLeft: ['y', 1], ArrowRight: ['y', -1],
    KeyW: ['z', 1], KeyS: ['z', -1],
    KeyQ: ['w0', 1], KeyE: ['w0', -1], KeyA: ['w1', -1], KeyD: ['w1', 1],
  };
  const hud = $('#game-hud');
  const gameButton = $('[data-game]');

  // The gizmo: three arrows at the tool, along the base frame's axes,
  // labelled with their keys, and a line dropped to the bench with a ring
  // where the tool is over.
  const gizmo = new THREE.Group();
  gizmo.visible = false;
  scene.add(gizmo);
  // Each axis's tag: its keys, or, while a controller is in use, the
  // stick and the way to push it (a stick drawn as a ring with L or R).
  function label(text, colour, stickText) {
    const c = document.createElement('canvas');
    c.width = 256; c.height = 72;
    const g = c.getContext('2d');
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    const draw = (pad) => {
      g.clearRect(0, 0, c.width, c.height);
      g.fillStyle = 'rgba(10, 16, 28, 0.78)';
      g.beginPath();
      g.roundRect(2, 2, 252, 68, 16);
      g.fill();
      g.fillStyle = colour;
      g.strokeStyle = colour;
      g.textAlign = 'center';
      g.textBaseline = 'middle';
      if (pad) {
        const [side, rest] = stickText;
        g.lineWidth = 4;
        g.beginPath();
        g.arc(48, 37, 25, 0, 2 * Math.PI);
        g.stroke();
        g.font = '700 30px ui-monospace, Menlo, monospace';
        g.fillText(side, 48, 39);
        g.font = '600 40px ui-monospace, Menlo, monospace';
        g.fillText(rest, 160, 38);
      } else {
        g.font = '600 40px ui-monospace, Menlo, monospace';
        g.fillText(text, 128, 38);
      }
      tex.needsUpdate = true;
    };
    draw(false);
    const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }));
    sprite.scale.set(0.085 * SCALE, 0.024 * SCALE, 1);
    sprite.renderOrder = 5;
    sprite.userData.draw = draw;
    return sprite;
  }
  const axisTags = [];
  let axisTagsPad = false;
  function markAxisTags(pad) {
    if (pad === axisTagsPad) return;
    axisTagsPad = pad;
    for (const t of axisTags) t.userData.draw(pad);
    dirty = true;
  }
  for (const [dir, colour, css, text, stickText] of [
    [[1, 0, 0], 0xff5a52, '#ff7a72', '↑ X+  ↓', ['L', '↕ X+']],
    [[0, 1, 0], 0x46d17a, '#5fe08e', '← Y+  →', ['L', '↔ Y+']],
    [[0, 0, 1], 0x4f8cff, '#7aa8ff', 'W Z+  S', ['R', '↕ Z+']],
  ]) {
    const v = new THREE.Vector3(...dir);
    const arrow = new THREE.ArrowHelper(v, new THREE.Vector3(), 0.095 * SCALE, colour,
                                        0.022 * SCALE, 0.014 * SCALE);
    for (const m of [arrow.line.material, arrow.cone.material]) { m.depthTest = false; m.transparent = true; }
    arrow.line.renderOrder = arrow.cone.renderOrder = 4;
    gizmo.add(arrow);
    const tag = label(text, css, stickText);
    axisTags.push(tag);
    tag.position.copy(v.clone().multiplyScalar(0.14 * SCALE));
    gizmo.add(tag);
  }
  const drop = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
                              new THREE.LineDashedMaterial({ color: 0x8ab4ff, dashSize: 0.008, gapSize: 0.006,
                                                             transparent: true, opacity: 0.8 }));
  const ring = new THREE.Mesh(new THREE.RingGeometry(0.009 * SCALE, 0.012 * SCALE, 32),
                              new THREE.MeshBasicMaterial({ color: 0x8ab4ff, transparent: true, opacity: 0.85 }));
  scene.add(drop, ring);
  drop.visible = ring.visible = false;
  const toolWorld = () => tool.getWorldPosition(new THREE.Vector3());
  function placeGizmo() {
    const p = toolWorld();
    gizmo.position.copy(p);
    drop.geometry.setFromPoints([p, new THREE.Vector3(p.x, p.y, 0.001)]);
    drop.computeLineDistances();
    ring.position.set(p.x, p.y, 0.0012);
  }

  function setGame(on) {
    game = on && has('teleop');
    if (!game) for (const k of Object.keys(padWant)) padWant[k] = 0;
    if (game && policy) takeBack();
    held.clear();
    boost = false;
    toolV.x = toolV.y = toolV.z = 0;
    wristV[0] = wristV[1] = 0;
    gizmo.visible = drop.visible = ring.visible = game;
    floorCard.visible = game || padCard;
    showFrames();
    if (game) placeGizmo();
    // Home is the arm at full stretch, where the tool cannot go straight
    // up or out: start from the profile's `ready` pose, inside the
    // workspace with room every way, when the arm is still at home.
    const start = LAB.start_pose || 'ready';
    if (game && model.poses[start] && ARM.every((n) => Math.abs(J[n].q) < 1e-3)) goPose(start, true);
    if (hud) hud.hidden = !game;
    if (gameButton) gameButton.setAttribute('aria-pressed', String(game));
    markKeys();
    dirty = true;
    say(game ? 'game mode: the arrows and W S move the gripper along X, Y and Z'
             : 'make drive keys');
  }
  if (gameButton) gameButton.addEventListener('click', () => { setGame(!game); canvas.focus(); });
  // Open or fold the key guide, and with it the frames: the eye at its top
  // right, or K. Folded, only its top strip is left, with the eye to open
  // it again, so it can always be found.
  function setCard(on) {
    cardShown = on;
    markKeys();
    showFrames();
    saveCard();
    say(on ? 'key guide and frames shown' : 'key guide and frames hidden');
  }
  // Frames on or off: outside game mode they are F's alone; in it, the
  // eye's, so F there opens or folds the card too.
  function setFrames(on) {
    if (game) { setCard(on); return; }
    framesOn = on;
    showFrames();
  }
  // Where on the card a ray hit it: the eye, the rest of the card, or
  // nowhere (the empty floor under a folded card). In the card's canvas
  // pixels, as drawCard() lays it out.
  const CARD_STRIP = 124;
  // Folded, the card is only a block at its top right: a joystick, the
  // grip and the eye. This is where that block starts.
  const CARD_MINI = 716;
  const CARD_EYE = { x: 900, y: 22, w: 100, h: 82 };
  function cardSpot(hit) {
    if (!hit || hit.object !== floorCard || !hit.uv) return null;
    const x = hit.uv.x * card.width;
    const y = (1 - hit.uv.y) * card.height;
    if (x >= CARD_EYE.x && x <= CARD_EYE.x + CARD_EYE.w && y >= CARD_EYE.y && y <= CARD_EYE.y + CARD_EYE.h) return 'eye';
    if (!cardShown && (y > CARD_STRIP || x < CARD_MINI)) return null;
    return 'card';
  }
  // Drag it across the bench by its grip, or anywhere on it: it slides on
  // the floor, turning to face the camera as it goes so it stays readable.
  // Grabbing it does not turn the view; anywhere else still does.
  const ray = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const benchPlane = new THREE.Plane(new THREE.Vector3(0, 0, 1), -0.0015);
  let dragging = null;
  const hitAt = (e) => {
    const r = canvas.getBoundingClientRect();
    pointer.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(pointer, camera);
  };
  const faceCamera = () => {
    const dx = camera.position.x - floorCard.position.x;
    const dy = camera.position.y - floorCard.position.y;
    floorCard.rotation.z = Math.atan2(dy, dx) + Math.PI / 2;
  };
  host.addEventListener('pointerdown', (e) => {
    if (!floorCard.visible || e.button !== 0) return;
    hitAt(e);
    // The arm's solid parts hide the card; its frames, thin lines the
    // ray counts from well off, do not.
    const hit = ray.intersectObjects([robot, floorCard], true)
      .find((h) => h.object === floorCard || (h.object.isMesh && h.object.visible));
    const spot = cardSpot(hit);
    if (!spot) return;
    // Ours, not the orbit's: stop it reaching the canvas's listeners.
    e.stopPropagation();
    e.preventDefault();
    activate();
    canvas.focus();
    if (spot === 'eye') { setCard(!cardShown); return; }
    const at = ray.ray.intersectPlane(benchPlane, new THREE.Vector3()) || hit.point;
    dragging = { id: e.pointerId, dx: floorCard.position.x - at.x, dy: floorCard.position.y - at.y };
    canvas.setPointerCapture(e.pointerId);
    canvas.style.cursor = 'grabbing';
  }, true);
  canvas.addEventListener('pointermove', (e) => {
    hitAt(e);
    if (dragging && e.pointerId === dragging.id) {
      const at = ray.ray.intersectPlane(benchPlane, new THREE.Vector3());
      if (at) {
        floorCard.position.set(at.x + dragging.dx, at.y + dragging.dy, CARD_Z);
        keepCard();
        faceCamera();
        dirty = true;
      }
      return;
    }
    const spot = floorCard.visible ? cardSpot(ray.intersectObject(floorCard)[0]) : null;
    canvas.style.cursor = spot === 'eye' ? 'pointer' : spot ? 'grab' : '';
  });
  const endDrag = (e) => {
    if (!dragging || e.pointerId !== dragging.id) return;
    dragging = null;
    canvas.style.cursor = '';
    saveCard();
  };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);
  // A key the game owns, pressed or released: true if it was the game's.
  let spaceHeld = false;
  function gameKey(event, down) {
    const code = event.code;
    if (code === 'ShiftLeft' || code === 'ShiftRight') { boost = down; markKeys(); return true; }
    if (code === 'Space') {
      // A key-up only if its key-down was ours: browsers press a focused
      // button on Space's key-up, and that must still work.
      if (!down) {
        if (spaceHeld) event.preventDefault();
        spaceHeld = false;
        return true;
      }
      event.preventDefault();
      spaceHeld = true;
      if (!event.repeat) {
        const open = Math.abs(gripTarget - model.gripper.open) > 1e-3;
        gripTarget = open ? model.gripper.open : model.gripper.closed;
        command('gripper', { [GRIP]: gripTarget }, teleop.jog_seconds);
        say(open ? 'jaw open' : 'jaw closed');
      }
      return true;
    }
    const map = GAME_KEYS[code];
    if (!map) return false;
    if (!down) {
      if (held.has(code)) event.preventDefault();
      held.delete(code);
      markKeys();
      return true;
    }
    event.preventDefault();
    if (event.repeat || held.has(code)) return true;
    if (padCard) { padCard = false; floorCard.visible = game; }
    dbgDrop();   // game mode moves the joints itself, past command()
    held.set(code, map);
    player = null;
    cue = null;
    message = '';
    markKeys();
    return true;
  }
  const KEY_CODES = { '↑': 'ArrowUp', '↓': 'ArrowDown', '←': 'ArrowLeft', '→': 'ArrowRight',
                      Shift: 'Shift', Space: 'Space' };
  // The controls card stands on the bench behind the arm, tilted up, turned
  // to read from the first view: the keys, or a controller, drawn on it and
  // lighting as they are held. (The keys' words are in the page for a
  // screen reader too: #game-hud.)
  const card = document.createElement('canvas');
  card.width = 1024;
  card.height = 560;
  const cardTex = new THREE.CanvasTexture(card);
  cardTex.colorSpace = THREE.SRGBColorSpace;
  cardTex.anisotropy = 8;
  // Tilted up 45° toward the reader, like a music stand, its lower edge on
  // the bench: easier to read than lying flat. Turned about Z (to face the
  // camera) after the tilt, so the order is ZXY.
  const CARD_TILT = Math.PI / 4;
  const CARD_Z = 0.0015 + 0.082 * SCALE * Math.sin(CARD_TILT);
  const floorCard = new THREE.Mesh(
    new THREE.PlaneGeometry(0.3 * SCALE, 0.164 * SCALE),
    new THREE.MeshBasicMaterial({ map: cardTex, transparent: true, depthWrite: false, toneMapped: false }));
  {
    // Turned so its text runs left to right across the first view, and
    // placed behind the arm and to its left in that view, like a board at
    // the back of the bench: out of the way of the jaw and the arrows.
    const fx = -from.x;
    const fy = -from.y;
    const angle = Math.atan2(-fx, fy);
    const toward = new THREE.Vector2(from.x, from.y).normalize();
    const right = new THREE.Vector2(fy, -fx).normalize();
    floorCard.rotation.order = 'ZXY';
    floorCard.rotation.x = CARD_TILT;
    floorCard.rotation.z = angle;
    floorCard.position.set(homeBase.x + (-0.12 * toward.x - 0.2 * right.x) * SCALE,
                           homeBase.y + (-0.12 * toward.y - 0.2 * right.y) * SCALE, CARD_Z);
  }
  // Where the reader put it, and whether they hid it, kept for next time.
  const CARD_KEY = `3vn-lab:keycard:${model.profile}`;
  // (cardShown is declared with the frames: the eye shows both.)
  try {
    const saved = JSON.parse(localStorage.getItem(CARD_KEY) || 'null');
    if (saved) {
      cardShown = saved.shown !== false;
      if (Number.isFinite(saved.x) && Number.isFinite(saved.y)) floorCard.position.set(saved.x, saved.y, CARD_Z);
      if (Number.isFinite(saved.r)) floorCard.rotation.z = saved.r;
    }
  } catch (e) { /* storage off: defaults */ }
  // Never so far out that the fog hides it and it cannot be found again.
  const keepCard = () => {
    const dx = floorCard.position.x - homeBase.x;
    const dy = floorCard.position.y - homeBase.y;
    const far = Math.hypot(dx, dy);
    const most = 1.5 * REACH;
    if (far > most) floorCard.position.set(homeBase.x + (dx * most) / far, homeBase.y + (dy * most) / far, CARD_Z);
  };
  keepCard();
  const saveCard = () => {
    try {
      localStorage.setItem(CARD_KEY, JSON.stringify({ shown: cardShown, x: floorCard.position.x,
                                                      y: floorCard.position.y, r: floorCard.rotation.z }));
    } catch (e) { /* storage off */ }
  };
  floorCard.renderOrder = 1;
  floorCard.visible = false;
  scene.add(floorCard);
  function drawCard(on = new Set(), pad = null) {
    const css = getComputedStyle(document.documentElement);
    const v = (n) => css.getPropertyValue(n).trim();
    const g = card.getContext('2d');
    const mono = 'ui-monospace, "SF Mono", Menlo, Consolas, monospace';
    g.clearRect(0, 0, card.width, card.height);
    g.fillStyle = v('--panel') || '#131b2d';
    g.globalAlpha = 0.86;
    g.beginPath();
    // Folded, only the block at the top right is left.
    if (cardShown) g.roundRect(8, 8, card.width - 16, card.height - 16, 36);
    else g.roundRect(CARD_MINI, 8, card.width - 8 - CARD_MINI, CARD_STRIP - 16, 32);
    g.fill();
    g.globalAlpha = 1;
    g.lineWidth = 4;
    g.strokeStyle = v('--accent') || '#8ab4ff';
    g.stroke();
    g.fillStyle = v('--accent') || '#8ab4ff';
    g.font = `700 34px ${mono}`;
    g.textAlign = 'left';
    g.textBaseline = 'middle';
    if (cardShown) {
      g.fillText(pad ? `CONTROLLER · ${padMode()} mode` : 'CONTROLS · keys move the gripper', 44, 60);
      g.fillStyle = v('--dim') || '#9ba6bc';
      g.font = `500 24px ${mono}`;
      g.fillText(pad ? 'push to move · let go to stop' : 'hold to move · let go to stop', 44, 100);
    } else {
      // A joystick, to say what the block is: a base, a stick, a ball.
      const jx = 772;
      g.strokeStyle = g.fillStyle;
      g.lineWidth = 5;
      g.lineCap = 'round';
      g.beginPath();
      g.ellipse(jx, 88, 30, 10, 0, 0, 2 * Math.PI);
      g.stroke();
      g.beginPath();
      g.moveTo(jx, 84);
      g.lineTo(jx + 8, 50);
      g.stroke();
      g.beginPath();
      g.arc(jx + 9, 40, 13, 0, 2 * Math.PI);
      g.fill();
      g.lineCap = 'butt';
    }
    // Top right: the grip, six dots to drag it by, and the eye, open while
    // the keys and the frames show, struck through while they are hidden.
    g.fillStyle = v('--dim') || '#9ba6bc';
    for (const dx of [0, 16]) for (const dy of [-16, 0, 16]) {
      g.beginPath();
      g.arc(846 + dx, 63 + dy, 5.5, 0, 2 * Math.PI);
      g.fill();
    }
    {
      const { x, y, w, h } = CARD_EYE;
      const cx = x + w / 2, cy = y + h / 2;
      g.fillStyle = v('--sunken') || '#0a101c';
      g.strokeStyle = v('--line') || '#26324b';
      g.lineWidth = 3;
      g.beginPath();
      g.roundRect(x, y, w, h, 14);
      g.fill();
      g.stroke();
      g.strokeStyle = cardShown ? (v('--accent') || '#8ab4ff') : (v('--dim') || '#9ba6bc');
      g.lineWidth = 5;
      g.beginPath();
      g.moveTo(cx - 32, cy);
      g.quadraticCurveTo(cx, cy - 32, cx + 32, cy);
      g.quadraticCurveTo(cx, cy + 32, cx - 32, cy);
      g.stroke();
      g.beginPath();
      g.arc(cx, cy, 9, 0, 2 * Math.PI);
      g.stroke();
      if (!cardShown) {
        g.beginPath();
        g.moveTo(cx - 26, cy + 22);
        g.lineTo(cx + 26, cy - 22);
        g.stroke();
      }
    }
    if (!cardShown) {
      cardTex.needsUpdate = true;
      dirty = true;
      return;
    }
    if (pad) {
      drawPadBody(g, v, mono, pad);
      cardTex.needsUpdate = true;
      dirty = true;
      return;
    }
    const key = (x, y, w, label, code, colour) => {
      const lit = on.has(code);
      g.fillStyle = lit ? (colour || v('--accent')) : (v('--sunken') || '#0a101c');
      g.strokeStyle = colour || v('--line') || '#26324b';
      g.lineWidth = lit ? 5 : 3;
      g.beginPath();
      g.roundRect(x, y, w, 70, 12);
      g.fill();
      g.stroke();
      g.fillStyle = lit ? (v('--bg') || '#0d1322') : (v('--ink') || '#e8ecf4');
      g.font = `700 ${label.length > 2 ? 24 : 34}px ${mono}`;
      g.textAlign = 'center';
      g.fillText(label, x + w / 2, y + 37);
    };
    const note = (x, y, text, colour) => {
      g.fillStyle = colour || v('--dim') || '#9ba6bc';
      g.font = `600 26px ${mono}`;
      g.textAlign = 'left';
      g.fillText(text, x, y);
    };
    const X = '#ff6b62';
    const Y = '#3fcf75';
    const Z = '#5b8fff';
    // The arrow keys: X and Y.
    key(150, 150, 76, '↑', 'ArrowUp', X);
    key(64, 230, 76, '←', 'ArrowLeft', Y);
    key(150, 230, 76, '↓', 'ArrowDown', X);
    key(236, 230, 76, '→', 'ArrowRight', Y);
    note(240, 186, 'X fwd / back', X);
    note(56, 340, 'Y left / right', Y);
    // W and S: Z.
    key(380, 150, 76, 'W', 'KeyW', Z);
    key(380, 230, 76, 'S', 'KeyS', Z);
    note(470, 186, 'Z up', Z);
    note(470, 266, 'Z down', Z);
    // The wrist and the rest.
    key(620, 150, 70, 'Q', 'KeyQ');
    key(698, 150, 70, 'E', 'KeyE');
    note(782, 186, 'tilt');
    key(620, 230, 70, 'A', 'KeyA');
    key(698, 230, 70, 'D', 'KeyD');
    note(782, 266, 'roll');
    key(64, 400, 250, 'Space', 'Space');
    note(328, 436, 'grip');
    key(420, 400, 130, 'Shift', 'Shift');
    note(562, 436, 'fast');
    key(660, 400, 70, 'H', 'KeyH');
    note(742, 436, 'home');
    note(64, 508, 'G  back to make drive · K or the eye: hide · drag to move');
    cardTex.needsUpdate = true;
    dirty = true;
  }
  // The controller's half of the card: two sticks, their dots where the
  // sticks are, what each axis does in this mode, and the buttons, lit
  // while pressed.
  function drawPadBody(g, v, mono, p) {
    const X = '#ff6b62';
    const Y = '#3fcf75';
    const Z = '#5b8fff';
    const tip = padMode() === 'tip';
    const ax = (i) => clamp(p.axes[i] || 0, -1, 1);
    const val = (i) => (p.buttons[i] ? p.buttons[i].value : 0);
    const down = (i) => !!(p.buttons[i] && p.buttons[i].pressed);
    const text = (x, y, t, colour, size = 22, align = 'center') => {
      g.fillStyle = colour || v('--dim') || '#9ba6bc';
      g.font = `600 ${size}px ${mono}`;
      g.textAlign = align;
      g.fillText(t, x, y);
    };
    const stick = (cx, cy, x, y, name, lines) => {
      const r = 74;
      g.strokeStyle = v('--line') || '#26324b';
      g.lineWidth = 3;
      g.fillStyle = v('--sunken') || '#0a101c';
      g.beginPath();
      g.arc(cx, cy, r, 0, 2 * Math.PI);
      g.fill();
      g.stroke();
      g.beginPath();
      g.moveTo(cx - r + 12, cy); g.lineTo(cx + r - 12, cy);
      g.moveTo(cx, cy - r + 12); g.lineTo(cx, cy + r - 12);
      g.stroke();
      const lit = Math.hypot(x, y) > PAD.dead;
      g.fillStyle = lit ? (v('--accent') || '#8ab4ff') : (v('--dim') || '#9ba6bc');
      g.beginPath();
      g.arc(cx + x * (r - 18), cy + y * (r - 18), 16, 0, 2 * Math.PI);
      g.fill();
      text(cx, cy - r - 18, name, v('--ink') || '#e8ecf4', 22);
      lines.forEach(([t, c], k) => text(cx, cy + r + 34 + 34 * k, t, c));
    };
    stick(175, 262, ax(0), ax(1), 'LEFT STICK',
          tip ? [['↕ X fwd / back', X], ['↔ Y left / right', Y]] : [['↕ elbow out / in'], ['↔ swing the base']]);
    stick(455, 262, ax(2), ax(3), 'RIGHT STICK',
          tip ? [['↕ Z up / down', Z], ['↔ tilt the wrist']] : [['↕ shoulder up / down'], ['↔ curl the wrist']]);
    // The buttons, in the face buttons' own colours.
    const chip = (x, y, w, label, lit, colour, fill) => {
      g.fillStyle = v('--sunken') || '#0a101c';
      g.strokeStyle = colour || v('--line') || '#26324b';
      g.lineWidth = lit ? 5 : 3;
      g.beginPath();
      g.roundRect(x, y, w, 44, 10);
      g.fill();
      if (fill > 0 || lit) {
        g.save();
        g.clip();
        g.fillStyle = colour || v('--accent') || '#8ab4ff';
        g.fillRect(x, y, w * (fill > 0 ? fill : 1), 44);
        g.restore();
      }
      g.stroke();
      text(x + w / 2, y + 23, label, lit || fill > 0.5 ? (v('--bg') || '#0d1322') : (v('--ink') || '#e8ecf4'), 22);
    };
    const rows = [
      [[['L1', BTN.l1], ['R1', BTN.r1]], 'roll the wrist'],
      [[['L2', BTN.l2, true], ['R2', BTN.r2, true]], 'open / close jaw'],
      [[['△', BTN.triangle, false, '#3fcf75']], tip ? 'excavator mode' : 'tip mode'],
      [[['□', BTN.square, false, '#e86fc4']], 'hold: faster'],
      [[['○', BTN.circle, false, '#ff6b62']], 'hold the real arm'],
      [[['✕', BTN.cross, false, '#5b8fff']], 'record on / off'],
    ];
    rows.forEach(([chips, what], k) => {
      const y = 138 + 56 * k;
      chips.forEach(([label, i, analog, colour], j) => {
        const w = chips.length > 1 ? 56 : 116;
        chip(626 + j * 60, y, w, label, down(i) && !analog, colour, analog ? val(i) : 0);
      });
      text(758, y + 23, what, null, 22, 'left');
    });
    text(64, 508, 'Options: start pose · K or the eye: hide · drag to move', null, 24, 'left');
  }
  // What the card last showed for the controller, to draw it only on a change.
  let padCardSeen = '';
  function markPadCard(p, force) {
    markAxisTags(padCard);
    if (!p || !padCard || !floorCard.visible) return;
    const seen = [padMode(), cardShown, ...p.axes.map((a) => Math.round(a * 20)),
      ...p.buttons.map((b) => Math.round(b.value * 10))].join(',');
    if (!force && seen === padCardSeen) return;
    padCardSeen = seen;
    drawCard(new Set(), p);
  }
  function markKeys() {
    markAxisTags(padCard);
    const on = new Set(held.keys());
    if (boost) on.add('Shift');
    if (padCard && padNow) markPadCard(padNow, true);
    else if (game) drawCard(on);
    if (!hud) return;
    for (const k of $$('kbd', hud)) {
      const label = k.textContent;
      k.classList.toggle('on', on.has(KEY_CODES[label] || `Key${label}`));
    }
  }

  // Leaving the window lets go of every key, as it does of a held button.
  const releaseAll = () => { held.clear(); boost = false; markKeys(); };
  window.addEventListener('blur', releaseAll);
  document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll(); });

  // Damped least squares, dq = J^T (J J^T + l^2 I)^-1 v. J is 3 x n for
  // n joints, so J J^T is 3 x 3 whatever the arm, and dq has n entries.
  function dls(Jm, v, lambda) {
    const n = Jm[0].length;
    const dot = (a, b) => { let t = 0; for (let k = 0; k < n; k += 1) t += a[k] * b[k]; return t; };
    const A = [0, 1, 2].map((r) => [0, 1, 2].map((c) =>
      dot(Jm[r], Jm[c]) + (r === c ? lambda * lambda : 0)));
    const det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1])
              - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0])
              + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
    if (Math.abs(det) < 1e-18) return new Array(n).fill(0);
    const inv = [
      [A[1][1] * A[2][2] - A[1][2] * A[2][1], A[0][2] * A[2][1] - A[0][1] * A[2][2], A[0][1] * A[1][2] - A[0][2] * A[1][1]],
      [A[1][2] * A[2][0] - A[1][0] * A[2][2], A[0][0] * A[2][2] - A[0][2] * A[2][0], A[0][2] * A[1][0] - A[0][0] * A[1][2]],
      [A[1][0] * A[2][1] - A[1][1] * A[2][0], A[0][1] * A[2][0] - A[0][0] * A[2][1], A[0][0] * A[1][1] - A[0][1] * A[1][0]],
    ].map((row) => row.map((x) => x / det));
    const y = [0, 1, 2].map((r) => inv[r][0] * v[0] + inv[r][1] * v[1] + inv[r][2] * v[2]);
    return Array.from({ length: n }, (_, c) => Jm[0][c] * y[0] + Jm[1][c] * y[1] + Jm[2][c] * y[2]);
  }
  const approach = (v, goal, dt, accel, brake) => {
    const rate = Math.abs(goal) > Math.abs(v) && Math.sign(goal) === Math.sign(v || goal) ? accel : brake;
    const d = goal - v;
    return v + Math.sign(d) * Math.min(Math.abs(d), rate * dt);
  };
  // One step: the tool's velocity eases towards what the keys ask (8 cm/s,
  // 18 with Shift), the arm joints solve for it, each held to its speed
  // limit, and a joint on a limit stops the tool going that way.
  // In steps of at most 1/60 s, re-solving each time: the Jacobian holds
  // only nearby, so one long step on a slow frame would cut the corner of
  // the arc and the tool would drift off its axis.
  // The wrist keys turn these joints directly: the profile's
  // lab.direct_joints, or by default the last two arm joints on an arm of
  // five or more (pitch and roll), the last one on an arm of four. Every
  // other arm joint joins the solve, however many there are.
  const DIRECT = (LAB.direct_joints || (ARM.length >= 5 ? ARM.slice(-2) : ARM.length === 4 ? ARM.slice(-1) : []))
    .filter((n) => ARM.includes(n));
  const SOLVE = ARM.filter((n) => !DIRECT.includes(n));
  // ------------------------------------------------------------ a gamepad
  // A PlayStation controller, or any the browser maps as "standard", read
  // every frame. Two ways to drive; Triangle switches:
  //   excavator: each stick axis turns one joint, as an excavator's levers
  //     do. Left stick: swing the base, and the elbow (the stick) out and
  //     in. Right stick: the shoulder (the boom) up and down, and curl the
  //     wrist (the bucket). L1 / R1 roll the wrist.
  //   tip: game mode, the sticks for the arrows and W / S: the jaw's tip
  //     moves straight along X, Y and Z.
  // In both, R2 closes the jaw and L2 opens it, as far as they are
  // pressed; Square held is Shift (faster); Circle holds the real arm, as
  // Esc does; Cross starts and stops the recorder (an episode too,
  // when the real arm is armed); Options sends the arm to its start pose.
  // Velocity control, as the keys are: let go and it stops. A browser
  // shows a controller to the page only after one of its buttons is
  // pressed with the page in front.
  const PAD = { dead: 0.12, jaw: 1.2 };   // stick dead zone; rad/s of the jaw at a full trigger
  const BTN = { cross: 0, circle: 1, square: 2, triangle: 3, l1: 4, r1: 5, l2: 6, r2: 7, options: 9 };
  let padIndex = null;
  let padNow = null;
  // Tip mode is game mode itself, so the two can never disagree: the Game
  // button, G and Triangle all switch it.
  const padMode = () => (game ? 'tip' : 'excavator');
  let padPrev = [];
  let padBoost = false;
  let padMoving = false;
  let padSigns = null;
  const padAt = {};            // joint -> the end it is pressing on
  const padWant = { x: 0, y: 0, z: 0, w0: 0, w1: 0 };
  // The Arm panel fills these: hold the real arm, start or stop an
  // episode, and the speed the real arm can follow at (none unarmed).
  const padHooks = { hold: null, record: null, speed: () => Infinity };
  const padSpeed = () => padHooks.speed();
  // Tip speed is set in metres, so it is scaled down by how much slower
  // than the sim the real arm follows.
  const padCap = () => Math.min(1, padSpeed() / 1.0);
  // Past the dead zone, squared: fine control near the middle, full speed
  // at the edge.
  const stick = (v) => (Math.abs(v) < PAD.dead ? 0
    : Math.sign(v) * ((Math.abs(v) - PAD.dead) / (1 - PAD.dead)) ** 2);
  const btn = (p, i) => (p.buttons[i] ? p.buttons[i].value : 0);
  function rumble(strong, weak, ms) {
    const a = padNow && padNow.vibrationActuator;
    if (a && a.playEffect) a.playEffect('dual-rumble', { duration: ms, strongMagnitude: strong, weakMagnitude: weak }).catch(() => {});
  }
  // Which way each lever turns its joint, measured on the sim at the start
  // pose: right swings the tip right, the boom up raises it, the stick
  // forward reaches out. So the levers feel the same on an arm whose
  // joints turn the other way.
  function excavatorSigns() {
    const keep = ALL.map((n) => J[n].q);
    const start = model.poses[LAB.start_pose || 'ready'];
    if (start) start.forEach((v, k) => { J[ARM[k]].q = v; });
    pose();
    const p0 = toolWorld();
    const out = new THREE.Vector3(p0.x, p0.y, 0).normalize();
    const nudge = (n) => {
      const q = J[n].q;
      J[n].q = q + 1e-3;
      pose();
      const d = toolWorld().sub(p0);
      J[n].q = q;
      return d;
    };
    const signs = {};
    if (ARM[0]) signs[ARM[0]] = nudge(ARM[0]).y > 0 ? -1 : 1;
    if (ARM[1]) signs[ARM[1]] = nudge(ARM[1]).z > 0 ? 1 : -1;
    if (ARM[2]) signs[ARM[2]] = nudge(ARM[2]).dot(out) > 0 ? 1 : -1;
    ALL.forEach((n, k) => { J[n].q = keep[k]; });
    pose();
    return signs;
  }
  function padLimit(n, end) {
    if (padAt[n] === end) return;
    padAt[n] = end;
    rumble(0.6, 0.3, 140);
    gameNote = `${n} at its ${end} limit`;
    say(gameNote);
  }
  // Turn `n` at `rate` (a share of its speed, signed) for dt; true if it moved.
  function padTurn(n, rate, dt) {
    if (!rate) { delete padAt[n]; return false; }
    const j = J[n];
    const want = j.q + rate * Math.min(j.velocity, padSpeed()) * dt;
    const next = clamp(want, j.lower, j.upper);
    if (next !== want) padLimit(n, want > j.upper ? 'upper' : 'lower');
    else delete padAt[n];
    if (next === j.q) return false;
    j.q = next;
    target[n] = next;
    return true;
  }
  function padJaw(p, dt) {
    const close = btn(p, BTN.r2) - btn(p, BTN.l2);
    if (Math.abs(close) < 0.05) return false;
    const { open, closed } = model.gripper;
    const j = J[GRIP];
    const want = j.q + Math.sign(closed - open) * close * Math.min(PAD.jaw, padSpeed()) * dt;
    const next = clamp(want, Math.max(j.lower, Math.min(open, closed)), Math.min(j.upper, Math.max(open, closed)));
    if (next === j.q) return false;
    j.q = next;
    gripTarget = next;
    ctl.gripper = null;
    return true;
  }
  function padSwitch() {
    for (const k of Object.keys(padWant)) padWant[k] = 0;
    if (!game && SOLVE.length < 2) return;
    setGame(!game);
    rumble(0.2, 0.5, 80);
    say(padMode() === 'tip' ? 'controller: tip mode, the sticks move the jaw\'s tip along X, Y and Z'
                          : 'controller: excavator mode, each stick axis turns one joint');
    paintPadPanel(true);
  }
  // The Hardware menu's Controller panel: whether one is connected, its
  // mode, the sticks and triggers as the page reads them, and the map.
  const padBody = $('#pad-body');
  let padPainted = 0;
  const PAD_MAP = [
    ['Left stick', 'swing the base; elbow out and in', 'tip forward, back, left, right'],
    ['Right stick', 'shoulder up and down; curl the wrist', 'tip up and down; tilt the wrist'],
    ['L1 / R1', 'roll the wrist', 'roll the wrist'],
    ['R2 / L2', 'close / open the jaw, as far as pressed', 'the same'],
    ['Triangle', 'switch to tip mode', 'switch to excavator mode'],
    ['Square, held', 'faster', 'faster'],
    ['Circle', 'hold the real arm (as Esc)', 'the same'],
    ['Cross', 'start / stop recording (an episode when armed)', 'the same'],
    ['Options', 'back to the start pose', 'the same'],
  ];
  function paintPadPanel(force) {
    if (!padBody) return;
    const now = performance.now();
    if (!force && now - padPainted < 100) return;
    padPainted = now;
    if (!padBody.dataset.built) {
      padBody.dataset.built = '1';
      padBody.innerHTML =
        '<p id="pad-state" class="sub" aria-live="polite"></p>' +
        '<p><button type="button" class="chip" id="pad-mode"></button></p>' +
        '<div class="pad-live" id="pad-live" hidden>' +
        '<div class="pad-stick"><i id="pad-l"></i></div><div class="pad-stick"><i id="pad-r"></i></div>' +
        '<div class="pad-trig"><span>L2</span><b><i id="pad-l2"></i></b><span>R2</span><b><i id="pad-r2"></i></b></div>' +
        '<p class="sub" id="pad-btns"></p></div>' +
        '<table class="pad-map"><thead><tr><th></th><th>excavator</th><th>tip</th></tr></thead><tbody>' +
        PAD_MAP.map(([c, e, t]) => `<tr><th>${c}</th><td>${e}</td><td>${t}</td></tr>`).join('') +
        '</tbody></table>' +
        '<p class="sub">A joint at its limit rumbles once. With the real arm armed, the sticks ' +
        'are capped at its slow speed.</p>';
      $('#pad-mode').addEventListener('click', () => padSwitch());
    }
    const p = padIndex !== null && navigator.getGamepads ? navigator.getGamepads()[padIndex] : null;
    const name = p ? p.id.replace(/\s*\(.*$/, '') : '';
    $('#pad-state').textContent = p
      ? `${name || 'A controller'} connected${p.mapping === 'standard' ? '' : ' (not a standard layout: its sticks may be elsewhere)'}. Mode: ${padMode()}.`
      : 'No controller yet. Plug one in, or pair it over Bluetooth, then press any button on it: the browser only shows a controller to a page after a press.';
    $('#pad-mode').textContent = padMode() === 'tip' ? 'Switch to excavator mode' : 'Switch to tip mode';
    $('#pad-live').hidden = !p;
    if (!p) return;
    const ax = (i) => clamp(p.axes[i] || 0, -1, 1);
    const dot = (el, x, y) => { el.style.left = `${50 + 42 * x}%`; el.style.top = `${50 + 42 * y}%`; };
    dot($('#pad-l'), ax(0), ax(1));
    dot($('#pad-r'), ax(2), ax(3));
    const val = (i) => (p.buttons[i] ? p.buttons[i].value : 0);
    $('#pad-l2').style.width = `${Math.round(100 * val(BTN.l2))}%`;
    $('#pad-r2').style.width = `${Math.round(100 * val(BTN.r2))}%`;
    const names = { [BTN.cross]: 'Cross', [BTN.circle]: 'Circle', [BTN.square]: 'Square', [BTN.triangle]: 'Triangle',
      [BTN.l1]: 'L1', [BTN.r1]: 'R1', [BTN.options]: 'Options' };
    const down = Object.entries(names).filter(([i]) => p.buttons[i] && p.buttons[i].pressed).map(([, n]) => n);
    $('#pad-btns').textContent = down.length ? `Pressed: ${down.join(', ')}` : 'Pressed: none';
  }
  paintPadPanel(true);

  function stepPad(dt) {
    if (!has('teleop') || padIndex === null || !navigator.getGamepads) return;
    const p = navigator.getGamepads()[padIndex];
    if (!p || !p.connected) return;
    padNow = p;
    paintPadPanel(false);
    // Touched: the floor card turns to the controller's map.
    const touched = p.axes.some((a) => Math.abs(a) > PAD.dead) || p.buttons.some((b) => b.pressed || b.value > 0.1);
    if (touched && !padCard) { padCard = true; floorCard.visible = true; showFrames(); }
    markPadCard(p, false);
    const pressed = p.buttons.map((b) => b.pressed);
    const was = padPrev;
    const edge = (i) => pressed[i] && !was[i];
    padPrev = pressed;
    if (edge(BTN.circle) && padHooks.hold) { padHooks.hold('Circle on the controller'); rumble(1, 1, 250); }
    if (edge(BTN.cross) && padHooks.record) padHooks.record();
    if (edge(BTN.triangle)) padSwitch();
    if (edge(BTN.options)) goPose(LAB.start_pose || 'ready');
    padBoost = pressed[BTN.square];
    const lx = stick(p.axes[0] || 0), ly = -stick(p.axes[1] || 0);
    const rx = stick(p.axes[2] || 0), ry = -stick(p.axes[3] || 0);
    const roll = btn(p, BTN.r1) - btn(p, BTN.l1);
    const share = padBoost ? 1 : 0.5;
    let moved = padJaw(p, dt);
    if (padMode() === 'tip') {
      // Forward and left on the left stick, up on the right; the wrist on
      // the right stick across and the bumpers. gameStep does the rest.
      padWant.x = ly; padWant.y = -lx; padWant.z = ry; padWant.w0 = rx; padWant.w1 = roll;
      moved = moved || !!(ly || lx || ry || rx || roll);
    } else {
      if (!padSigns) padSigns = excavatorSigns();
      const levers = [[ARM[0], lx * (padSigns[ARM[0]] || 1)], [ARM[2], ly * (padSigns[ARM[2]] || 1)],
                      [ARM[1], ry * (padSigns[ARM[1]] || 1)], [ARM[3], rx], [ARM[4], roll]];
      for (const [n, rate] of levers) if (n && padTurn(n, rate * share, dt)) moved = true;
    }
    if (moved && !padMoving) {
      // As a key does: the controller takes the arm from whatever had it.
      dbgDrop();
      if (policy) takeBack();
      player = null;
      cue = null;
      message = '';
    }
    padMoving = moved;
    if (moved && padMode() === 'excavator') {
      if (ctl.arm) for (const n of ARM) target[n] = J[n].q;
      ctl.arm = null;
      events.set('jog', performance.now());
      pose();
    }
  }
  window.addEventListener('gamepadconnected', (e) => {
    if (padIndex !== null) return;
    padIndex = e.gamepad.index;
    padPrev = e.gamepad.buttons.map((b) => b.pressed);
    // A controller starts as an excavator: the Lab page's free play starts
    // in game mode for the keys.
    if (game) setGame(false);
    padNow = e.gamepad;
    padCard = true;
    floorCard.visible = true;
    showFrames();
    markPadCard(e.gamepad, true);
    const name = e.gamepad.id.replace(/\s*\(.*$/, '') || 'a controller';
    say(`${name} connected: excavator mode, Triangle switches to moving the tip` +
        (e.gamepad.mapping === 'standard' ? '' : '. Not a standard layout: its sticks and buttons may be elsewhere'));
    paintPadPanel(true);
  });
  window.addEventListener('gamepaddisconnected', (e) => {
    if (e.gamepad.index !== padIndex) return;
    padIndex = null;
    padNow = null;
    padMoving = false;
    padCard = false;
    floorCard.visible = game;
    showFrames();
    markKeys();
    for (const k of Object.keys(padWant)) padWant[k] = 0;
    if (padHooks.hold) padHooks.hold('the controller disconnected');
    say('the controller disconnected: the arm stops where it is');
    paintPadPanel(true);
  });

  function stepGame(dt) {
    if (!game || SOLVE.length < 2) return;
    const n = Math.min(20, Math.ceil(dt * 60));
    for (let i = 0; i < n; i += 1) gameStep(dt / n);
  }
  function gameStep(dt) {
    const want = { x: 0, y: 0, z: 0 };
    const wristWant = [0, 0];
    for (const [axis, dir] of held.values()) {
      if (axis[0] === 'w') wristWant[Number(axis[1])] += dir;
      else want[axis] += dir;
    }
    // A controller's sticks add to the keys, and say how far: half a stick
    // is half the speed.
    for (const a of ['x', 'y', 'z']) want[a] += padWant[a];
    wristWant[0] += padWant.w0;
    wristWant[1] += padWant.w1;
    const fast = boost || padBoost;
    const speed = (fast ? 0.18 : 0.08) * SCALE * padCap();
    for (const a of ['x', 'y', 'z']) toolV[a] = approach(toolV[a], clamp(want[a], -1, 1) * speed, dt, 0.7, 1.8);
    let moved = false;
    if (toolV.x || toolV.y || toolV.z) {
      // The Jacobian of the tool's position in every joint of the solve:
      // 3 rows, one column a joint, however many joints the arm has.
      const h = 1e-3;
      const p0 = toolWorld();
      const cols = SOLVE.map((name) => {
        const j = J[name];
        const q0 = j.q;
        j.q = q0 + h;
        pose();
        const pk = toolWorld().sub(p0).divideScalar(h);
        j.q = q0;
        return pk;
      });
      pose();
      const Jm = ['x', 'y', 'z'].map((a) => cols.map((c) => c[a]));
      const dq = dls(Jm, [toolV.x, toolV.y, toolV.z], 0.02 * SCALE);
      // Held to every joint's speed limit, scaled together so the tool
      // keeps its direction.
      const over = Math.max(1, ...dq.map((v, k) => Math.abs(v) / J[SOLVE[k]].velocity));
      // All or nothing: moving the others while one is held at its limit
      // would carry the tool off its axis.
      const next = dq.map((v, k) => J[SOLVE[k]].q + (v / over) * dt);
      const blocked = next.some((q, k) => q < J[SOLVE[k]].lower || q > J[SOLVE[k]].upper);
      if (!blocked) {
        next.forEach((q, k) => { J[SOLVE[k]].q = q; target[SOLVE[k]] = q; });
      }
      if (blocked) {
        // Name the joint: "a joint" leaves the reader guessing which one to
        // move off its limit (with the wrist keys, or another direction).
        const k = next.findIndex((q, i) => q < J[SOLVE[i]].lower || q > J[SOLVE[i]].upper);
        const j = J[SOLVE[k]];
        const end = next[k] > j.upper ? j.upper : j.lower;
        const by = stopper(SOLVE[k], next[k] > j.upper ? 'upper' : 'lower');
        gameNote = `${SOLVE[k]} is ${by ? `against the ${by}` : 'on its limit'} (${fmt(end * 180 / Math.PI, 0)}°): the tool can go no further that way`;
        toolV.x = toolV.y = toolV.z = 0;
      } else {
        gameNote = '';
      }
      moved = true;
    }
    for (let w = 0; w < DIRECT.length && w < 2; w += 1) {
      const name = DIRECT[w];
      const j = J[name];
      wristV[w] = approach(wristV[w], clamp(wristWant[w], -1, 1) *
                           Math.min(j.velocity * (fast ? 1 : 0.45), padSpeed()), dt, 6, 14);
      if (!wristV[w]) continue;
      const next = clamp(j.q + wristV[w] * dt, j.lower, j.upper);
      if (next !== j.q + wristV[w] * dt) {
        gameNote = `${name} at its limit, ${fmt(wristV[w] > 0 ? j.upper : j.lower, 2)} rad (the description's)`;
        wristV[w] = 0;
      }
      j.q = next;
      target[name] = next;
      moved = true;
    }
    if (moved) {
      if (ctl.arm) for (const n of ARM) target[n] = J[n].q;
      ctl.arm = null;
      events.set('jog', performance.now());
      pose();  // the next substep solves from where the arm now is
    }
  }

  // After a key or a button: redraw, and say what changed, since the
  // status line is not a live region.
  function after(was) {
    highlight();
    status();
    if (selected !== was.selected) {
      announce(`${ARM[selected]}, ${deg(target[ARM[selected]]).toFixed(0)} degrees`);
    }
    if (speed !== was.speed) {
      announce(`step ${speed + 1} of ${teleop.jog_steps.length}, ` +
               `${deg(teleop.jog_steps[speed]).toFixed(1)} degrees a jog`);
    }
  }
  function noBase() {
    message = 'no base on this robot: nothing listens on /base_controller/cmd_vel';
    events.set('no-base', performance.now());
  }
  canvas.addEventListener('pointerdown', () => canvas.focus());

  // ------------------------------------------------------------ the panels
  // The on-screen teleop. Each button does what its key does, through
  // the same functions, and repeats while held, as a held key does: one
  // step at once, then one every REPEAT_EVERY ms after REPEAT_AFTER.
  const REPEAT_AFTER = 350;
  const REPEAT_EVERY = 90;
  function press(fn) {
    return () => {
      const was = { selected, speed };
      message = '';
      fn();
      after(was);
    };
  }
  // Every running hold, so leaving the window stops them all: the mouse-up
  // may land in another tab or app, and a held key stops repeating there too.
  const heldButtons = new Set();
  const stopAll = () => { for (const stop of [...heldButtons]) stop(); };
  window.addEventListener('blur', stopAll);
  document.addEventListener('visibilitychange', () => { if (document.hidden) stopAll(); });
  function holdable(button, act) {
    button.disabled = false;
    let timer = null;
    const stop = () => { clearTimeout(timer); clearInterval(timer); timer = null; heldButtons.delete(stop); };
    const tick = () => { if (document.hidden || !document.hasFocus()) stop(); else act(); };
    button.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      e.preventDefault();  // no text selection, no focus jump, no long-press menu
      if (button.setPointerCapture) button.setPointerCapture(e.pointerId);
      stop();
      act();
      heldButtons.add(stop);
      timer = setTimeout(() => { timer = setInterval(tick, REPEAT_EVERY); }, REPEAT_AFTER);
    });
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(type, stop);
    }
    button.addEventListener('contextmenu', (e) => e.preventDefault());
    // Enter or Space on a focused button is a click with no pointer: one step.
    button.addEventListener('click', (e) => { if (e.detail === 0) act(); });
  }
  const stepOut = $('#lab-step');
  const showStep = () => {
    if (stepOut) {
      stepOut.textContent = `${speed + 1} of ${teleop.jog_steps.length} · ` +
                            `${deg(teleop.jog_steps[speed]).toFixed(1)}°`;
    }
  };
  for (const b of $$('[data-speed]')) {
    const d = Number(b.dataset.speed);
    holdable(b, press(() => {
      speed = clamp(speed + d, 0, teleop.jog_steps.length - 1);
      showStep();
    }));
  }
  for (const b of $$('[data-base]')) holdable(b, press(noBase));
  showStep();

  const rows = {};
  for (const el of $$('.jrow[data-joint]')) {
    const name = el.dataset.joint;
    const input = $('input', el);
    input.disabled = false;
    rows[name] = { el, input, deg: $('.deg', el) };
    for (const b of $$('[data-jog]', el)) {
      const d = Number(b.dataset.jog);
      holdable(b, press(() => {
        if (name === GRIP) jaw(d);
        else jog(d, ARM.indexOf(name));
      }));
    }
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
    const pick = $('[data-select]', el);
    if (pick) {
      pick.disabled = false;
      pick.addEventListener('click', press(() => { selected = Number(pick.dataset.select); }));
    }
    el.addEventListener('pointerenter', () => highlight(name));
    el.addEventListener('pointerleave', () => highlight(null));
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
  // Joints the build-up page (flow.js, through flowApi.highlight) has lit.
  // While any are, they, not the selected joint, show their rings.
  const flowLit = new Set();
  function highlight(hover) {
    if (hover !== undefined) hovered = hover;
    const lit = hovered || ARM[selected];
    const glow = accent();
    for (const name of ALL) {
      J[name].ring.visible = (flowLit.size ? flowLit.has(name) : name === lit) &&
        (has('teleop') || has('sliders'));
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
      row.el.classList.toggle('sel', name === ARM[selected]);
      const pick = $('[data-select]', row.el);
      if (pick) pick.setAttribute('aria-pressed', String(name === ARM[selected]));
    }
    dirty = true;
  }
  highlight();
  onTheme = () => { highlight(); if (game) markKeys(); };  // the floor card too

  // The Real camera panel's stop, set up below: closing the panel turns
  // the camera off, so its light never stays on behind a hidden panel.
  let stopWebcam = () => {};
  function toggle(id, on) {
    const panel = document.getElementById(id);
    if (!panel) return;
    panel.hidden = on === undefined ? !panel.hidden : !on;
    if (id === 'p-webcam' && panel.hidden) stopWebcam();
    // A phone has room for one panel at a time: opening one closes the rest.
    // In a lesson the task list is the exception: it stays above whichever
    // tool is open, since the tasks are what the tools are for, and goes
    // only when its own button closes it.
    if (!panel.hidden && (phone() || INLINE) && !(INLINE && id === 'p-tasks')) {
      for (const other of $$('.panel[id]')) {
        if (other !== panel && !other.hidden && !(INLINE && other.id === 'p-tasks')) toggle(other.id, false);
      }
    }
    for (const b of $$(`[data-toggle="${id}"]`)) b.setAttribute('aria-pressed', String(!panel.hidden));
    markMenus();
    if (id === 'p-inspect' && !panel.hidden) inspect(true);
    if (id === 'p-code' && !panel.hidden) {
      renderCode();
      for (const b of $$('[data-toggle="p-code"]')) b.classList.remove('fresh');
    }
  }
  for (const b of $$('[data-toggle]')) b.addEventListener('click', () => toggle(b.dataset.toggle));
  for (const b of $$('[data-close]')) b.addEventListener('click', () => toggle(b.dataset.close, false));

  // The tool bar's menus (Show, Hardware). Each is a popover its button
  // opens; here it is placed above that button, or below it when there is
  // no room above, and kept inside the window. A switch in it leaves it
  // open, to flip another; opening a panel or resetting the view closes it.
  for (const pop of $$('.lab-dock .dock-pop')) {
    const opener = $(`[popovertarget="${pop.id}"]`);
    if (!opener || typeof pop.showPopover !== 'function') continue;
    const place = () => {
      const r = opener.getBoundingClientRect();
      const w = pop.offsetWidth, h = pop.offsetHeight;
      const left = clamp(r.left + r.width / 2 - w / 2, 8, window.innerWidth - w - 8);
      const top = r.top - h - 8 >= 8 ? r.top - h - 8 : r.bottom + 8;
      pop.style.left = `${left}px`;
      pop.style.top = `${top}px`;
    };
    pop.addEventListener('toggle', (e) => {
      const open = e.newState === 'open';
      opener.setAttribute('aria-expanded', String(open));
      if (open) place();
    });
    pop.addEventListener('click', (e) => {
      const b = e.target.closest('button');
      if (b && (b.dataset.toggle || 'reset' in b.dataset)) pop.hidePopover();
    });
    // The page or the window moving would leave it behind: close it.
    const shut = () => { if (pop.matches(':popover-open')) pop.hidePopover(); };
    window.addEventListener('resize', shut);
    window.addEventListener('scroll', shut, { passive: true });
  }
  // A menu with an open panel behind it is marked, so the panel can be
  // found again from the bar.
  function markMenus() {
    for (const pop of $$('.lab-dock .dock-pop')) {
      const opener = $(`[popovertarget="${pop.id}"]`);
      if (opener) opener.classList.toggle('on', !!pop.querySelector('[data-toggle][aria-pressed="true"]'));
    }
  }

  // ------------------------------------------------------------ the layout
  // The panels start in two columns at the sides. A column's inner edge
  // sets its width, a panel's bottom edge its height, and its outer
  // bottom corner both. A panel dragged by its title bar comes out of its
  // column and floats wherever it is dropped, sized by its right and
  // bottom edges and its corner; the button in its title bar (or a
  // double-click on it) puts it back. A double-click on a grip gives
  // that size back. Arrow keys move a focused grip. What a person sets is
  // kept in this browser for next time. Not on a phone, where the panels
  // are one sheet over the bottom of the view, nor in a lesson, where the
  // scene is a figure in the page.
  if (!INLINE) {
    const SIZE_KEY = '3vn-lab:layout';
    let sizes = {};
    try { sizes = JSON.parse(localStorage.getItem(SIZE_KEY) || '{}') || {}; } catch (e) { sizes = {}; }
    if (!sizes.float || typeof sizes.float !== 'object') sizes.float = {};
    const keep = () => { try { localStorage.setItem(SIZE_KEY, JSON.stringify(sizes)); } catch (e) { /* off */ } };
    const narrow = () => window.matchMedia('(max-width: 899px)').matches;
    const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
    const COL_MIN = 240;
    const PANEL_MIN = 90;
    const FLOAT_W = 340;
    const FLOAT_H = 360;
    const FLOAT_MAX_H = 520;
    const layer = document.createElement('div');
    layer.className = 'lab-float';
    lab.appendChild(layer);
    const room = () => layer.getBoundingClientRect();
    const colMax = () => Math.max(COL_MIN, Math.min(760, room().width * 0.48));
    // The renderer's canvas is sized by the stage, not the panels, but
    // the inset camera and the status line sit between them: redraw.
    const relayout = () => { dirty = true; window.dispatchEvent(new Event('resize')); };

    // Where each panel lives when it is not floating: its column, and its
    // place in it.
    const homes = new Map();
    $$('.lab-col .panel[id]').forEach((panel, i) => homes.set(panel, { col: panel.parentElement, i }));
    const floating = (panel) => panel.parentElement === layer;
    let top = 1;
    const raise = (panel) => { panel.style.zIndex = String(++top); };

    // A floating panel's box, kept inside the view: its title bar can
    // always be reached. Only what is drawn is clamped, not what is kept,
    // so a window made smaller and then larger again gets its layout back.
    function fit(f) {
      const r = room();
      const w = clamp(f.w, COL_MIN, Math.max(COL_MIN, r.width - 8));
      const h = clamp(f.h, PANEL_MIN, Math.max(PANEL_MIN, r.height - 8));
      return { x: clamp(f.x, 0, Math.max(0, r.width - w)), y: clamp(f.y, 0, Math.max(0, r.height - h)), w, h };
    }
    // A set height is the most a panel takes, never more than its
    // content needs: a short panel stays short, with no empty space under
    // it, and grows again (up to that height) when its content does.
    function draw(panel) {
      const b = fit(sizes.float[panel.id]);
      Object.assign(panel.style, { left: `${b.x}px`, top: `${b.y}px`, width: `${b.w}px`, height: '',
                                   maxHeight: `${b.h}px`, flex: '' });
    }
    // How tall a panel would be with nothing cut off: its title bar and
    // the whole of its body.
    const natural = (panel) => [...panel.children]
      .filter((c) => !c.classList.contains('panel-grip'))
      .reduce((sum, c) => sum + (c.classList.contains('body') ? c.scrollHeight : c.offsetHeight), 2);

    function apply() {
      for (const [panel, home] of homes) {
        const f = sizes.float[panel.id];
        const want = !narrow() && f && [f.x, f.y, f.w, f.h].every(Number.isFinite);
        if (want) {
          if (!floating(panel)) { layer.appendChild(panel); raise(panel); }
          draw(panel);
        } else if (floating(panel)) {
          const next = [...homes].find(([p, h]) => h.col === home.col && h.i > home.i && p.parentElement === home.col);
          home.col.insertBefore(panel, next ? next[0] : null);
          Object.assign(panel.style, { left: '', top: '', width: '', height: '', maxHeight: '', zIndex: '' });
        }
      }
      for (const col of $$('.lab-col')) {
        const side = col.classList.contains('left') ? 'left' : 'right';
        const w = sizes[`col-${side}`];
        col.style.width = !narrow() && Number.isFinite(w) ? `${clamp(w, COL_MIN, colMax())}px` : '';
        const panels = $$('.panel[id]', col);
        const isSet = (p) => !narrow() && Number.isFinite(sizes[`panel-${p.id}`]);
        const any = panels.some(isSet);
        for (const panel of panels) {
          // A set height is a cap, as for a floating panel: the panel takes
          // what its content needs, up to it. A column too short for every
          // panel still shrinks them, rather than pushing the last ones off
          // the bottom of the view; beside a set one, the others give up
          // their room first (the larger shrink), so making one panel
          // taller takes the room from them, not from it.
          panel.style.flex = isSet(panel) ? '0 1 auto' : any ? '0 100 auto' : '';
          panel.style.maxHeight = isSet(panel) ? `${Math.max(PANEL_MIN, sizes[`panel-${panel.id}`])}px` : '';
        }
      }
    }

    // A drag: `begin(e)` reads where things start (or says no with
    // false), `move(state, dx, dy)` follows the pointer, and `end(state)`
    // tidies up. `slop` pixels of travel first, so a click stays a click.
    function drag(el, look, { begin, move, end = () => {}, slop = 0 }) {
      el.addEventListener('pointerdown', (e) => {
        if (e.button !== 0 || narrow()) return;
        const state = begin(e);
        if (state === false) return;
        e.preventDefault();
        try { el.setPointerCapture(e.pointerId); } catch (err) { /* a pointer already gone */ }
        const x0 = e.clientX;
        const y0 = e.clientY;
        let going = slop === 0;
        const follow = (ev) => {
          if (ev.pointerId !== e.pointerId) return;
          const dx = ev.clientX - x0;
          const dy = ev.clientY - y0;
          if (!going && Math.hypot(dx, dy) < slop) return;
          going = true;
          el.classList.add('dragging');
          document.body.classList.add(look);
          move(state, dx, dy);
        };
        // On the window, not the element: a panel pulled out of its column
        // moves in the page, which ends the element's pointer capture.
        const up = (ev) => {
          if (ev.pointerId !== e.pointerId) return;
          window.removeEventListener('pointermove', follow);
          window.removeEventListener('pointerup', up);
          window.removeEventListener('pointercancel', up);
          el.classList.remove('dragging');
          document.body.classList.remove(look);
          if (going) { end(state); keep(); relayout(); }
        };
        window.addEventListener('pointermove', follow);
        window.addEventListener('pointerup', up);
        window.addEventListener('pointercancel', up);
      });
    }

    // A size grip: dragged, double-clicked to reset, or moved with the
    // arrow keys (Shift for bigger steps) on the axes it has.
    function grip(el, axes, label, { begin, set, reset }) {
      el.setAttribute('role', 'separator');
      if (axes !== 'xy') el.setAttribute('aria-orientation', axes === 'x' ? 'vertical' : 'horizontal');
      el.setAttribute('aria-label', label);
      el.title = `${label}: drag, or double-click to reset`;
      el.tabIndex = 0;
      const look = { x: 'resizing-x', y: 'resizing-y' }[axes]
        || (el.classList.contains('sw') ? 'resizing-sw' : 'resizing-se');
      drag(el, look, { begin, move: set });
      el.addEventListener('dblclick', () => { reset(); keep(); apply(); relayout(); });
      el.addEventListener('keydown', (e) => {
        const step = e.shiftKey ? 60 : 20;
        const x = axes.includes('x') ? { ArrowLeft: -1, ArrowRight: 1 }[e.key] || 0 : 0;
        const y = axes.includes('y') ? { ArrowUp: -1, ArrowDown: 1 }[e.key] || 0 : 0;
        if (!x && !y) return;
        e.preventDefault();
        e.stopPropagation();   // the lab's own keys (arrows jog the arm) stay out of it
        set(begin(), x * step, y * step);
        keep();
        relayout();
      });
    }

    for (const col of $$('.lab-col')) {
      const side = col.classList.contains('left') ? 'left' : 'right';
      // The right column grows as its left edge is dragged left.
      const sign = side === 'left' ? 1 : -1;
      const g = document.createElement('div');
      g.className = `col-grip ${side}`;
      col.appendChild(g);
      grip(g, 'x', `Width of the ${side} panels`, {
        begin: () => col.getBoundingClientRect().width,
        set: (w0, dx) => { sizes[`col-${side}`] = Math.round(clamp(w0 + sign * dx, COL_MIN, colMax())); apply(); },
        reset: () => { delete sizes[`col-${side}`]; },
      });
    }

    for (const [panel, home] of homes) {
      const name = ((panel.querySelector('header h2, header h3') || {}).textContent || panel.id).trim();
      const side = home.col.classList.contains('left') ? 'left' : 'right';
      const sign = side === 'left' ? 1 : -1;
      const begin = () => ({
        float: floating(panel),
        box: panel.getBoundingClientRect(),
        col: home.col.getBoundingClientRect(),
        f: { ...(sizes.float[panel.id] || {}) },
      });
      // Each grip sizes a floating panel's own box, or, in a column, the
      // panel's height and (a corner) the column's width.
      const set = (axes) => (s, dx, dy) => {
        if (s.float) {
          const f = sizes.float[panel.id];
          if (axes.includes('x')) f.w = Math.round(fit({ ...s.f, w: s.box.width + dx }).w);
          if (axes.includes('y')) {
            f.h = Math.round(Math.min(natural(panel), fit({ ...s.f, h: s.box.height + dy }).h));
          }
          draw(panel);
          return;
        }
        if (axes.includes('y')) {
          sizes[`panel-${panel.id}`] = Math.round(clamp(s.box.height + dy, PANEL_MIN,
                                                        Math.min(s.col.height, natural(panel))));
        }
        if (axes.includes('x')) {
          sizes[`col-${side}`] = Math.round(clamp(s.col.width + sign * dx, COL_MIN, colMax()));
        }
        apply();
      };
      const reset = (axes) => () => {
        if (floating(panel)) {
          const f = sizes.float[panel.id];
          if (axes.includes('x')) f.w = FLOAT_W;
          if (axes.includes('y')) f.h = FLOAT_H;
          return;
        }
        if (axes.includes('y')) delete sizes[`panel-${panel.id}`];
        if (axes.includes('x')) delete sizes[`col-${side}`];
      };
      for (const [cls, axes, what] of [['s', 'y', 'Height'], ['e', 'x', 'Width'],
                                       ['se', 'xy', 'Size'], ['sw', 'xy', 'Size']]) {
        const g = document.createElement('div');
        g.className = `panel-grip ${cls}`;
        panel.appendChild(g);
        grip(g, axes, `${what} of ${name}`, { begin, set: set(axes), reset: reset(axes) });
      }

      // The title bar: drag it to float the panel, or to move it.
      const header = panel.querySelector(':scope > header');
      if (!header) continue;
      header.title = 'Drag to move this panel anywhere';
      const dock = document.createElement('button');
      dock.className = 'dock';
      dock.type = 'button';
      dock.setAttribute('aria-label', `Put ${name} back in the side bar`);
      dock.title = 'Put back in the side bar';
      dock.innerHTML = '<svg viewBox="0 0 24 24" aria-hidden="true"><rect x="4" y="4" width="16" height="16" rx="2"/>'
        + `<path d="${side === 'left' ? 'M9 4v16' : 'M15 4v16'}"/></svg>`;
      const x = header.querySelector('.x');
      header.insertBefore(dock, x || null);
      const putBack = () => { delete sizes.float[panel.id]; apply(); keep(); relayout(); };
      dock.addEventListener('click', putBack);
      header.addEventListener('dblclick', (e) => { if (floating(panel) && !e.target.closest('button')) putBack(); });
      panel.addEventListener('pointerdown', () => { if (floating(panel)) raise(panel); });
      drag(header, 'moving', {
        slop: 4,
        begin: (e) => {
          if (e.target.closest('button, a, input, select')) return false;
          const r = room();
          const b = panel.getBoundingClientRect();
          return { r, b, was: floating(panel) };
        },
        move: (s, dx, dy) => {
          if (!floating(panel)) {
            // Out of the column at the width it had there; a panel that
            // filled the column's height comes out shorter, so it does not
            // cover the view top to bottom (its bottom edge makes it taller).
            sizes.float[panel.id] = { x: s.b.left - s.r.left, y: s.b.top - s.r.top,
                                      w: Math.round(s.b.width), h: Math.round(Math.min(s.b.height, FLOAT_MAX_H)) };
            apply();
          }
          const f = sizes.float[panel.id];
          const b = fit({ ...f, x: s.b.left - s.r.left + dx, y: s.b.top - s.r.top + dy });
          f.x = Math.round(b.x);
          f.y = Math.round(b.y);
          draw(panel);
        },
      });
    }
    apply();
    window.matchMedia('(max-width: 899px)').addEventListener('change', apply);
    // A smaller window keeps every floating panel inside it.
    window.addEventListener('resize', () => { for (const panel of homes.keys()) if (floating(panel)) draw(panel); });

    // The tool bar folds to one button, so it stops covering the arm.
    const fold = $('[data-fold]');
    if (fold) {
      const bar = fold.closest('.lab-dock');
      const setFold = (on) => {
        bar.classList.toggle('folded', on);
        lab.classList.toggle('dock-folded', on);
        fold.setAttribute('aria-expanded', String(!on));
        const words = on ? 'Show the tool bar' : 'Hide the tool bar';
        fold.setAttribute('aria-label', words);
        fold.title = words;
      };
      setFold(sizes.folded === true);
      fold.addEventListener('click', () => {
        sizes.folded = !bar.classList.contains('folded');
        setFold(sizes.folded);
        keep();
        relayout();
      });
    }
  }

  // ------------------------------------------------------------ a real camera
  // Whatever camera the student has -- the laptop's own, a phone (an
  // iPhone appears here through Continuity Camera), a USB webcam -- shown
  // in the page, beside the sim's overhead camera. The picture never
  // leaves the page: nothing is sent, stored or recorded. Getting frames
  // into ROS is the host tools' job (make camera-send), because a page
  // cannot reach the container. 640 x 480 is asked for because it is what
  // the profile's camera and its calibration are sized for.
  const webcamBody = $('#webcam-body');
  if (webcamBody) {
    const ok = !!(navigator.mediaDevices && navigator.mediaDevices.getUserMedia) && window.isSecureContext;
    webcamBody.innerHTML =
      '<p class="sub">Your laptop\'s camera, a phone\'s, or a USB webcam: whatever you have. The picture ' +
      'stays in this page; nothing is sent or recorded.</p>' +
      (ok ? '' : '<p class="sub">This browser cannot open a camera here: it needs a current browser, over HTTPS ' +
        'or on localhost.</p>') +
      '<div class="arm-buttons"><select id="cam-pick" aria-label="Which camera"></select>' +
      `<button class="chip" id="cam-start"${ok ? '' : ' disabled'}>Start</button>` +
      '<button class="chip" id="cam-stop" hidden>Stop</button></div>' +
      '<video id="cam-video" class="webcam" playsinline muted hidden></video>' +
      '<p class="sub" id="cam-state" role="status"></p>';
    const q = (id) => webcamBody.querySelector(`#${id}`);
    const pick = q('cam-pick');
    const video = q('cam-video');
    let stream = null;
    let starting = 0;          // which start is current: a later one wins
    const tell = (text) => { q('cam-state').textContent = text; };
    // Labels are empty until the person has allowed a camera once, so
    // the list starts as "Camera 1, 2..." and gains names after Start.
    async function list() {
      if (!ok || !navigator.mediaDevices.enumerateDevices) return;
      const keep = pick.value;
      const cams = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput');
      pick.innerHTML = cams.length
        ? cams.map((d, i) => `<option value="${escHTML(d.deviceId)}">${escHTML(d.label || `Camera ${i + 1}`)}</option>`).join('')
        : '<option value="">No camera found</option>';
      if (cams.some((d) => d.deviceId === keep)) pick.value = keep;
    }
    function paintCam() {
      q('cam-start').hidden = !!stream;
      q('cam-stop').hidden = !stream;
      video.hidden = !stream;
    }
    stopWebcam = () => {
      starting += 1;           // a start still waiting on the browser is dropped
      if (stream) for (const track of stream.getTracks()) track.stop();
      stream = null;
      video.srcObject = null;
      paintCam();
    };
    async function start() {
      const mine = ++starting;
      if (stream) { for (const track of stream.getTracks()) track.stop(); stream = null; }
      tell('Asking for the camera…');
      try {
        const got = await navigator.mediaDevices.getUserMedia({
          audio: false,
          video: { ...(pick.value ? { deviceId: { exact: pick.value } } : {}),
                   width: { ideal: 640 }, height: { ideal: 480 } },
        });
        // Stopped, closed or restarted while the browser was asking.
        if (mine !== starting) { for (const track of got.getTracks()) track.stop(); return; }
        stream = got;
        video.srcObject = stream;
        await video.play().catch(() => {});
        const track = stream.getVideoTracks()[0];
        const s = track ? track.getSettings() : {};
        await list();
        if (s.deviceId) pick.value = s.deviceId;
        tell(`${track ? track.label : 'Camera'} · ${s.width || '?'} x ${s.height || '?'}` +
             (s.width && s.height && (s.width !== 640 || s.height !== 480)
               ? '. Not 640 x 480: a calibration made at 640 x 480 does not apply to this picture.' : ''));
        if (track) track.addEventListener('ended', () => { if (stream === got) { stopWebcam(); tell('The camera went away.'); } });
      } catch (error) {
        if (mine !== starting) return;
        const why = {
          NotAllowedError: 'The browser was not allowed the camera. Allow it from the camera icon in the address ' +
            'bar; on a Mac the browser itself also needs System Settings, Privacy & Security, Camera.',
          NotFoundError: 'No camera found. Plug one in, or turn on the phone\'s camera link, then Start.',
          NotReadableError: 'The camera is there but would not start: another app may be holding it.',
          OverconstrainedError: 'That camera is gone. Pick another.',
        }[error && error.name];
        tell(why || `The camera did not start: ${error && error.message ? error.message : error}`);
      } finally {
        if (mine === starting) paintCam();
      }
    }
    q('cam-start').addEventListener('click', start);
    q('cam-stop').addEventListener('click', () => { stopWebcam(); tell('Stopped.'); });
    pick.addEventListener('change', () => { if (stream) start(); });
    if (ok && navigator.mediaDevices.addEventListener) navigator.mediaDevices.addEventListener('devicechange', list);
    // Leaving the page turns it off; the panel's close button does too.
    window.addEventListener('pagehide', () => stopWebcam());
    list();
    paintCam();
  }
  // A phone has room for one panel: start with the task, or the joints.
  if (phone() && !INLINE) {
    toggle(new URLSearchParams(location.search).get('task') ? 'p-joints' : 'p-tasks', false);
  }

  $('[data-reset]').addEventListener('click', resetView);
  // A fitted part on or off (its button in the tool bar). Taken off, its
  // joints have their whole range back. Put back with a joint turned past
  // where it stops, the joint is first turned back to the stop: the part
  // goes on once nothing is where it would be.
  function setFitted(name, on, quiet = false) {
    const f = fitted[name];
    if (!f) return;
    f.pending = false;
    if (on) {
      const goal = {};
      for (const [n, [lo, hi]] of Object.entries(f.part.stops || {})) {
        if (ARM.includes(n) && (target[n] < lo || target[n] > hi || J[n].q < lo || J[n].q > hi)) {
          goal[n] = clamp(target[n], lo + 0.005, hi - 0.005);
        }
      }
      if (Object.keys(goal).length) {
        Object.assign(target, goal);
        command('arm', { ...target }, teleop.jog_seconds);
        f.pending = true;
        if (!quiet) say(`turning ${Object.keys(goal).join(', ')} back inside the ${f.part.title.toLowerCase()}`);
      }
    }
    f.on = on && !f.pending;
    f.group.visible = f.on;
    if (f.onChange) f.onChange(f.on);
    fitLimits();
    for (const b of $$(`button[data-fitted="${name}"]`)) b.setAttribute('aria-pressed', String(on));
    for (const el of $$(`.rng.fit[data-fitted="${name}"]`)) el.classList.toggle('off', !on);
    if (!quiet && !f.pending) say(on ? `${f.part.title.toLowerCase()} on` : `${f.part.title.toLowerCase()} off: the whole range`);
    dirty = true;
  }
  // The pending part goes on once its joints are inside its stops.
  function settleFitted() {
    for (const [name, f] of Object.entries(fitted)) {
      if (!f.pending) continue;
      const clear = Object.entries(f.part.stops || {}).every(([n, [lo, hi]]) => !J[n] || (J[n].q >= lo && J[n].q <= hi));
      if (clear) { setFitted(name, true, true); say(`${f.part.title.toLowerCase()} on`); }
    }
  }
  for (const b of $$('button[data-fitted]')) {
    const name = b.dataset.fitted;
    if (!fitted[name]) { b.hidden = true; continue; }
    b.addEventListener('click', () => setFitted(name, !(fitted[name].on || fitted[name].pending)));
  }
  // Your limits: set, cleared, and the editor under each arm joint's row
  // (the Joints panel's `limits` chip shows it). Everything that moves the
  // arm clamps to J's limits, so the sliders, the keys, Game mode and the
  // real arm following the sim all stay inside them.
  const angle = (v) => `${v >= 0 ? '+' : '−'}${Math.abs(deg(v)).toFixed(1)}°`;
  const mineText = (n) => {
    const [lo, hi] = mine[n] || [null, null];
    return `yours: ${lo === null ? 'none' : angle(lo)} … ${hi === null ? 'none' : angle(hi)}` +
      (mineWaiting.has(n) ? ' (turning back inside)' : '');
  };
  const saveMine = () => { try { localStorage.setItem(MINE_KEY, JSON.stringify(mine)); } catch (e) { /* off */ } };
  function showMine(n) {
    const row = $(`.jrow[data-joint="${n}"]`);
    if (!row) return;
    const text = $('.rng.mine', row);
    if (text) { text.hidden = !mine[n]; text.textContent = mine[n] ? mineText(n) : ''; }
    const ed = $('.mylim', row);
    if (!ed) return;
    const [lo, hi] = mine[n] || [null, null];
    for (const [k, v] of [['lo', lo], ['hi', hi]]) {
      const input = $(`input[data-end="${k}"]`, ed);
      if (document.activeElement !== input) input.value = v === null ? '' : deg(v).toFixed(1);
    }
  }
  // Set one joint's limits, radians or null. Returns a problem, or ''.
  function setMine(n, lo, hi) {
    const [flo, fhi] = fullRange[n];
    if (lo !== null) lo = clamp(lo, flo, fhi);
    if (hi !== null) hi = clamp(hi, flo, fhi);
    if (lo !== null && hi !== null && hi - lo < 0.02) return `${n}: the lower limit must be below the upper`;
    if (lo === null && hi === null) delete mine[n]; else mine[n] = [lo, hi];
    mineWaiting.delete(n);
    saveMine();
    const a = lo === null ? -Infinity : lo;
    const b = hi === null ? Infinity : hi;
    if (mine[n] && (target[n] < a || target[n] > b || J[n].q < a || J[n].q > b)) {
      // Outside: turn it back first, the way a clamp put back waits.
      mineWaiting.add(n);
      fitLimits();
      target[n] = clamp(target[n], a + 0.005, b - 0.005);
      command('arm', { ...target }, teleop.jog_seconds);
      say(`turning ${n} back inside your limits`);
    } else {
      fitLimits();
      say(mine[n] ? `${n}: ${mineText(n)}` : `${n}: your limits cleared`);
    }
    showMine(n);
    dirty = true;
    return '';
  }
  function settleMine() {
    for (const n of [...mineWaiting]) {
      const [lo, hi] = mine[n] || [null, null];
      if ((lo === null || J[n].q >= lo - 1e-6) && (hi === null || J[n].q <= hi + 1e-6)) {
        mineWaiting.delete(n);
        fitLimits();
        showMine(n);
        say(`${n}: ${mineText(n)}`);
      }
    }
  }
  if (!INLINE) {
    const editors = [];
    for (const n of ARM) {
      const row = $(`.jrow[data-joint="${n}"]`);
      if (!row) continue;
      const text = document.createElement('div');
      text.className = 'rng mine';
      text.hidden = true;
      row.append(text);
      const ed = document.createElement('div');
      ed.className = 'mylim';
      ed.hidden = true;
      ed.innerHTML =
        `<label>from <input type="number" step="0.5" data-end="lo" aria-label="${n}: your lower limit, degrees">°</label>` +
        `<button class="chip" data-here="lo" title="Your lower limit where ${n} is now">here</button>` +
        `<label>to <input type="number" step="0.5" data-end="hi" aria-label="${n}: your upper limit, degrees">°</label>` +
        `<button class="chip" data-here="hi" title="Your upper limit where ${n} is now">here</button>` +
        `<button class="chip" data-clear title="Back to the description's limits, and the clamp's">clear</button>`;
      row.append(ed);
      editors.push(ed);
      const apply = (lo, hi) => {
        const why = setMine(n, lo, hi);
        if (why) { say(why); showMine(n); }
      };
      const read = (k) => {
        const v = $(`input[data-end="${k}"]`, ed).value.trim();
        if (v === '') return null;
        const x = Number(v);
        return Number.isFinite(x) ? (x * Math.PI) / 180 : undefined;
      };
      const fromInputs = () => {
        const lo = read('lo');
        const hi = read('hi');
        if (lo === undefined || hi === undefined) { showMine(n); return; }
        apply(lo, hi);
      };
      for (const input of $$('input', ed)) {
        input.addEventListener('change', fromInputs);
        // Typing a number is not driving the arm: keep the keys here.
        input.addEventListener('keydown', (e) => { e.stopPropagation(); if (e.key === 'Enter') input.blur(); });
      }
      for (const b of $$('[data-here]', ed)) {
        b.addEventListener('click', () => {
          const [lo, hi] = mine[n] || [null, null];
          const q = Math.round(J[n].q * 1e4) / 1e4;
          if (b.dataset.here === 'lo') apply(q, hi); else apply(lo, q);
        });
      }
      $('[data-clear]', ed).addEventListener('click', () => apply(null, null));
      showMine(n);
    }
    const poses = $('.poses');
    if (poses && editors.length) {
      const chip = document.createElement('button');
      chip.className = 'chip';
      chip.dataset.mylimits = '';
      chip.setAttribute('aria-pressed', 'false');
      chip.title = "Your own limits for each joint, inside the description's: kept in this browser";
      chip.textContent = 'limits';
      chip.addEventListener('click', () => {
        const open = chip.getAttribute('aria-pressed') !== 'true';
        chip.setAttribute('aria-pressed', String(open));
        for (const ed of editors) ed.hidden = !open;
        if (open) for (const n of ARM) showMine(n);
      });
      poses.append(chip);
    }
    // Saved limits the starting pose is outside of: turn back in first.
    for (const [n, [lo, hi]] of Object.entries(mine)) {
      if ((lo !== null && J[n].q < lo) || (hi !== null && J[n].q > hi)) setMine(n, lo, hi);
    }
  }

  // A joint held on a part's stop: the part glows, the way a link in the
  // bench does, and the status line says which.
  let against = '';
  function againstNow() {
    const out = [];
    for (const n of ALL) {
      for (const end of ['lower', 'upper']) {
        if (Math.abs(J[n].q - J[n][end]) < 0.01 && stopper(n, end)) out.push(`${n} against the ${stopper(n, end)}`);
      }
    }
    // Held short of the arm itself: the part's title, so showAgainst()
    // lights the part, and the links it would have met.
    if (keepClearOn() && keepClear.against.length) {
      out.push(`${keepClear.f.part.title.toLowerCase()} kept clear of the ` +
               keepClear.against.map(plainLink).join(' and '));
    }
    return out.join(', ');
  }
  function showAgainst() {
    for (const f of Object.values(fitted)) {
      const hot = f.on && against.includes(f.part.title.toLowerCase());
      f.solid.emissive.setRGB(hot ? 1 : 0, hot ? 0.45 : 0, 0);
      f.solid.emissiveIntensity = hot ? 0.45 : 0;
    }
    dirty = true;
  }

  // ------------------------------------------------- the world, stage 6
  // A cube on the bench, where the arm can reach it, and an overhead
  // camera looking down at both, its picture inset in the view. Real
  // geometry and a real render: what a model would do with the picture
  // is the planned part, and the dataset view says so.
  const accentColour = () => new THREE.Color(getComputedStyle(document.documentElement)
                                               .getPropertyValue('--accent').trim() || '#8ab4ff');
  let cube = null;
  if (has('cube') && !has('sort')) {
    const side = 0.03 * SCALE;
    cube = new THREE.Mesh(new THREE.BoxGeometry(side, side, side),
                          new THREE.MeshStandardMaterial({ color: 0xe4572e, roughness: 0.5 }));
    // In front of the arm and a little to its left, well inside its reach.
    cube.position.set(homeBase.x + FORWARD.x * 0.6 * REACH + LEFT.x * 0.25 * REACH,
                      homeBase.y + FORWARD.y * 0.6 * REACH + LEFT.y * 0.25 * REACH, side / 2);
    cube.castShadow = true;
    cube.receiveShadow = true;
    scene.add(cube);
  }
  // Sorting: blocks of two colours in a row in front of the arm, a tray at
  // each side, and a prompt saying which colour goes in which tray. No
  // physics: a block within reach of the tool when the jaw closes rides
  // with it, and when the jaw opens it drops straight down -- into a tray
  // if it is over one, onto the bench if not.
  const sorter = has('sort') && (model.prompts || []).length ? makeSorter() : null;
  function makeSorter() {
    const side = 0.026 * SCALE;
    const at = (f, l, z = 0) => new THREE.Vector3(
      homeBase.x + FORWARD.x * f * REACH + LEFT.x * l * REACH,
      homeBase.y + FORWARD.y * f * REACH + LEFT.y * l * REACH, z);
    const yaw = Math.atan2(FORWARD.y, FORWARD.x);
    const COLOUR = { red: 0xe4572e, blue: 0x3a7bd5 };
    const wall = 0.006 * SCALE;
    const tray = { w: 0.20 * REACH, d: 0.30 * REACH, h: 0.022 * SCALE, floor: 0.004 * SCALE };
    const trays = {};
    for (const [name, l] of [['left', 0.45], ['right', -0.45]]) {
      const g = new THREE.Group();
      g.position.copy(at(0.5, l));
      g.rotation.z = yaw;
      const mat = new THREE.MeshStandardMaterial({ color: 0x8a8f98, roughness: 0.8 });
      const floor = new THREE.Mesh(new THREE.BoxGeometry(tray.d, tray.w, tray.floor), mat);
      floor.position.z = tray.floor / 2;
      g.add(floor);
      for (const [dx, dy, sx, sy] of [[tray.d / 2, 0, wall, tray.w], [-tray.d / 2, 0, wall, tray.w],
                                      [0, tray.w / 2, tray.d, wall], [0, -tray.w / 2, tray.d, wall]]) {
        const w = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, tray.h), mat);
        w.position.set(dx, dy, tray.h / 2);
        w.castShadow = true;
        g.add(w);
      }
      for (const m of g.children) m.receiveShadow = true;
      scene.add(g);
      trays[name] = g;
    }
    const blocks = [];
    const start = [['red', -0.15], ['blue', -0.05], ['red', 0.05], ['blue', 0.15]];
    for (const [colour] of start) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(side, side, side),
                               new THREE.MeshStandardMaterial({ color: COLOUR[colour], roughness: 0.5 }));
      b.castShadow = true;
      b.receiveShadow = true;
      b.userData.colour = colour;
      scene.add(b);
      blocks.push(b);
    }
    let held = null;
    let opened = true;  // a grasp needs the jaw to have opened since the last try
    function reset() {
      if (held) { scene.attach(held); held = null; }
      blocks.forEach((b, i) => {
        b.position.copy(at(0.6, start[i][1], side / 2));
        b.rotation.set(0, 0, yaw);
      });
      dirty = true;
    }
    // Which tray a point is over, in the tray's own frame.
    const local = new THREE.Vector3();
    function trayUnder(p) {
      for (const [name, g] of Object.entries(trays)) {
        local.copy(p);
        g.worldToLocal(local);
        if (Math.abs(local.x) < tray.d / 2 - wall && Math.abs(local.y) < tray.w / 2 - wall) return name;
      }
      return null;
    }
    const open = model.gripper.open;
    const closed = model.gripper.closed;
    const shut = () => (J[GRIP].q - open) / ((closed - open) || 1);
    const tip = new THREE.Vector3();
    const where = new THREE.Vector3();
    // What the prompt asks: {red: 'left', blue: 'right'}, a tray per
    // colour it names. An example's comes from the course's YAML; a typed
    // one from parsePrompt().
    let prompt = 0;
    let want = { ...model.prompts[0] };
    delete want.say;
    let said = model.prompts[0].say;
    let done = false;
    let note = '';   // how the last run ended, until the next prompt or run
    // The prompt: a strip under the view, between it and the toolbar, so
    // it never covers the arm however narrow the page.
    const box = document.createElement('div');
    box.className = 'sort-prompt';
    box.innerHTML = '<div class="lbl">Prompt</div><q></q>' +
      '<form><input aria-label="Type a prompt" placeholder="Type a prompt: red to the left…" ' +
      'maxlength="120" autocomplete="off" spellcheck="false"><button type="submit" class="go">Run</button></form>' +
      '<div class="plan"></div>' +
      '<div class="row"><span></span><button type="button" data-next>Example</button>' +
      '<button type="button" data-again>Reset</button></div>' +
      '<div class="who">Run uses a scripted policy: a parser and the arm\'s solver. Not a trained model.</div>';
    host.parentElement.after(box);
    const text = $('q', box);
    const count = $('.row span', box);
    const plan = $('.plan', box);
    const form = $('form', box);
    const input = $('input', box);
    const go = $('button.go', box);
    // Typing in the box is typing, not driving: the lab's keys stay out.
    input.addEventListener('keydown', (e) => e.stopPropagation());
    function readAs(w) {
      const parts = COLOURS.filter((c) => w[c]).map((c) => `${c} → ${w[c]} tray`);
      return parts.length ? `read as: ${parts.join(', ')}` : '';
    }
    $('[data-next]', box).addEventListener('click', () => {
      stopPolicy('a new prompt');
      prompt = (prompt + 1) % model.prompts.length;
      want = { ...model.prompts[prompt] };
      delete want.say;
      said = model.prompts[prompt].say;
      note = '';
      input.value = '';
      reset();
      show();
    });
    $('[data-again]', box).addEventListener('click', () => { stopPolicy('reset'); reset(); show(); });
    form.addEventListener('submit', (e) => {
      e.preventDefault();
      if (policy) { stopPolicy('Stop pressed'); return; }
      const typed = input.value.trim();
      if (typed) {
        const got = parsePrompt(typed);
        if (got.error) { plan.textContent = got.error; plan.classList.add('bad'); return; }
        want = got.want;
        said = typed;
        note = '';
      }
      plan.classList.remove('bad');
      show();
      runPolicy();
    });
    const targeted = () => blocks.filter((b) => want[b.userData.colour]);
    function placed() {
      return targeted().filter((b) => b !== held &&
        trayUnder(b.getWorldPosition(where)) === want[b.userData.colour]).length;
    }
    function show() {
      text.textContent = said;
      if (!policy) plan.textContent = note || readAs(want);
      const n = placed();
      const total = targeted().length;
      const all = total > 0 && n === total;
      count.textContent = all ? `done: all ${n} blocks where the prompt says`
                              : `${n} of ${total} blocks where the prompt says` +
                                (held ? ` · holding a ${held.userData.colour} block` : '');
      count.parentElement.classList.toggle('done', all);
      if (all && !done) say('sorted: every block is where the prompt says');
      done = all;
      go.textContent = policy ? 'Stop' : 'Run';
    }

    // ---- the parser: words it knows, nothing it guesses.
    // A colour waits for the next side named; a side named first waits
    // for the colours after it, up to a comma or a full stop. "all",
    // "everything", "both" or "clear" stand for every colour; "the rest"
    // or "others" for the colours not yet given a side.
    const COLOURS = ['red', 'blue'];
    function parsePrompt(typed) {
      const words = typed.toLowerCase().match(/[a-z]+|[,.;!?]/g) || [];
      const out = {};
      let waiting = [];
      let side = null;
      const give = (cs, where) => { for (const c of cs) out[c] = where; };
      for (const w of words) {
        if (/^[,.;!?]$/.test(w)) { side = null; continue; }
        if (w === 'left' || w === 'right') {
          if (waiting.length) { give(waiting, w); waiting = []; side = null; } else side = w;
          continue;
        }
        let cs = null;
        if (COLOURS.includes(w)) cs = [w];
        else if (['all', 'every', 'everything', 'both', 'clear'].includes(w)) cs = COLOURS.slice();
        else if (['rest', 'others', 'other'].includes(w)) cs = COLOURS.filter((c) => !out[c] && !waiting.includes(c));
        else if (['green', 'yellow', 'orange', 'black', 'white', 'purple'].includes(w)) {
          return { error: `there are no ${w} blocks: the bench has red and blue` };
        }
        if (!cs) continue;
        if (side) give(cs, side);
        else waiting.push(...cs.filter((c) => !waiting.includes(c)));
      }
      if (!Object.keys(out).length) {
        return { error: 'the policy did not read a colour and a tray in that: it knows red, blue, ' +
                        'all, the rest, left and right' };
      }
      return { want: out };
    }

    // ---- the solver: joint angles that put the tool at a point, its jaw
    // pointing down as far as the arm allows. Damped least squares on the
    // solve joints and the wrist's pitch, the tool's position weighted
    // over its pointing: where the arm cannot reach down vertically it
    // tilts, and a point it cannot reach at all is refused.
    const IK = ARM.filter((n) => SOLVE.includes(n) || n === DIRECT[0]);
    // Which way the tool's own axes point the jaw: the one along FORWARD
    // at home, where the profile says the gripper points forward.
    const approach = (() => {
      const saved = ALL.map((n) => J[n].q);
      ALL.forEach((n) => { J[n].q = 0; });
      pose();
      const qt = tool.getWorldQuaternion(new THREE.Quaternion());
      let best = null;
      let most = -2;
      for (const v of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]) {
        const a = new THREE.Vector3(...v).applyQuaternion(qt);
        const d = a.x * FORWARD.x + a.y * FORWARD.y;
        if (d > most) { most = d; best = new THREE.Vector3(...v); }
      }
      ALL.forEach((n, k) => { J[n].q = saved[k]; });
      pose();
      return best;
    })();
    const qtmp = new THREE.Quaternion();
    function residual(goal, wPoint) {
      const p = toolWorld();
      const a = approach.clone().applyQuaternion(tool.getWorldQuaternion(qtmp));
      return [goal.x - p.x, goal.y - p.y, goal.z - p.z,
              wPoint * (0 - a.x), wPoint * (0 - a.y), wPoint * (-1 - a.z)];
    }
    function solveSmall(A, b) {  // n x n, Gaussian elimination with pivoting
      const n = b.length;
      const M = A.map((row, i) => [...row, b[i]]);
      for (let c = 0; c < n; c += 1) {
        let piv = c;
        for (let r = c + 1; r < n; r += 1) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
        if (Math.abs(M[piv][c]) < 1e-14) return null;
        [M[c], M[piv]] = [M[piv], M[c]];
        for (let r = 0; r < n; r += 1) {
          if (r === c) continue;
          const f = M[r][c] / M[c][c];
          for (let k = c; k <= n; k += 1) M[r][k] -= f * M[c][k];
        }
      }
      return M.map((row, i) => row[n] / row[i]);
    }
    // Pointing weighs less each pass until the position lands: the jaw
    // points down where the arm has room, and tilts where it has not.
    function solveFor(goal) {
      const saved = ALL.map((n) => J[n].q);
      let out = null;
      for (const w of [0.03, 0.01, 0.003, 0]) {
        out = solvePass(goal, w * SCALE, w === 0.03);
        if (out.miss < 0.003 * SCALE) break;
      }
      ALL.forEach((n, k) => { J[n].q = saved[k]; });
      pose();
      return out.miss < 0.012 * SCALE ? out.q : null;
    }
    function solvePass(goal, wPoint, first) {
      // From the arm as it is, turned to face the goal: the pan is found,
      // not searched for.
      const pan = ARM[0];
      if (first && IK.includes(pan)) {
        J[pan].q = clamp(Math.atan2(goal.y - homeBase.y, goal.x - homeBase.x) - Math.atan2(FORWARD.y, FORWARD.x),
                         J[pan].lower, J[pan].upper);
      }
      pose();
      let r = residual(goal, wPoint);
      const h = 1e-4;
      for (let it = 0; it < 120; it += 1) {
        const cols = IK.map((n) => {
          const q0 = J[n].q;
          J[n].q = q0 + h;
          pose();
          const rk = residual(goal, wPoint);
          J[n].q = q0;
          return rk.map((v, i) => -(v - r[i]) / h);
        });
        pose();
        const m = IK.length;
        const lambda = 0.01 * SCALE;
        const A = Array.from({ length: m }, (_, i) => Array.from({ length: m }, (_, k) =>
          cols[i].reduce((t, v, row) => t + v * cols[k][row], 0) + (i === k ? lambda * lambda : 0)));
        const g = cols.map((c) => c.reduce((t, v, row) => t + v * r[row], 0));
        const dq = solveSmall(A, g);
        if (!dq) break;
        IK.forEach((n, k) => { J[n].q = clamp(J[n].q + clamp(dq[k], -0.3, 0.3), J[n].lower, J[n].upper); });
        pose();
        const next = residual(goal, wPoint);
        const small = Math.hypot(...next.slice(0, 3)) < 0.002 * SCALE &&
                      Math.abs(Math.hypot(...next) - Math.hypot(...r)) < 1e-7;
        r = next;
        if (small) break;
      }
      // Left posed where it got to: the next, lighter pass starts there.
      return { miss: Math.hypot(...r.slice(0, 3)), q: Object.fromEntries(ARM.map((n) => [n, J[n].q])) };
    }

    // ---- the policy: for each block the prompt sends somewhere it is
    // not, nearest first: open, over it, down, close, up, over its tray,
    // down, open, up. Every move is a goal to the arm's own controller,
    // so it keeps every joint's speed limit. Any key, slider or button
    // that moves the arm takes the controls back, and stops it.
    const settle = () => new Promise((resolve, reject) => {
      const t0 = performance.now();
      const wait = () => {
        if (!policy || !lab.isConnected) { reject(new Error('stopped')); return; }
        if (!ctl.arm && !ctl.gripper) { resolve(); return; }
        if (performance.now() - t0 > 20000) { reject(new Error('a move did not finish')); return; }
        setTimeout(wait, 50);
      };
      wait();
    });
    const pause = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
    async function moveTo(point, what) {
      const goal = solveFor(point);
      if (!goal) throw new Error(`${what} is out of the arm's reach`);
      policyDriving = true;
      ARM.forEach((n) => { target[n] = goal[n]; });
      command('arm', goal, 0.6);
      policyDriving = false;
      await settle();
    }
    async function grip(open) {
      policyDriving = true;
      gripTarget = open ? model.gripper.open : model.gripper.closed;
      command('gripper', { [GRIP]: gripTarget }, 0.4);
      policyDriving = false;
      await settle();
      // The grasp (and the drop) is looked for ten times a second, on the
      // frame: wait for it to be seen, not for a fixed time.
      const t0 = performance.now();
      while (performance.now() - t0 < 1500 && policy) {
        update();
        if (open ? !held : held) break;
        await pause(50);
      }
    }
    function stopPolicy(why) {
      if (!policy) return;
      policy = null;
      note = `policy stopped: ${why}`;
      say(`policy stopped: ${why}`);
      show();
    }
    async function runPolicy() {
      if (game) setGame(false);
      const run = {};
      note = '';
      policy = run;
      show();
      const filled = { left: 0, right: 0 };
      const spots = [-0.22, 0.22, 0, -0.11, 0.11];
      try {
        for (;;) {
          if (policy !== run) return;
          tool.getWorldPosition(tip);
          const todo = targeted().filter((b) => trayUnder(b.getWorldPosition(where)) !== want[b.userData.colour])
            .sort((a, b) => a.getWorldPosition(where).distanceTo(tip) - b.getWorldPosition(new THREE.Vector3()).distanceTo(tip));
          if (!todo.length) break;
          const b = todo[0];
          const colour = b.userData.colour;
          const dest = want[colour];
          const at = b.getWorldPosition(new THREE.Vector3());
          plan.textContent = `policy: ${colour} block to the ${dest} tray (${todo.length} to go)`;
          await grip(true);
          await moveTo(new THREE.Vector3(at.x, at.y, at.z + 0.05 * SCALE), `the ${colour} block`);
          await moveTo(new THREE.Vector3(at.x, at.y, at.z + 0.1 * side), `the ${colour} block`);
          await grip(false);
          if (held !== b) throw new Error(`the jaw closed but did not get the ${colour} block`);
          await moveTo(new THREE.Vector3(at.x, at.y, at.z + 0.05 * SCALE), 'the lift');
          const g = trays[dest];
          const drop = new THREE.Vector3(spots[filled[dest] % spots.length] * tray.d, 0, 0);
          g.localToWorld(drop);
          filled[dest] += 1;
          await moveTo(new THREE.Vector3(drop.x, drop.y, 0.1 * SCALE), `the ${dest} tray`);
          await moveTo(new THREE.Vector3(drop.x, drop.y, 0.06 * SCALE), `the ${dest} tray`);
          await grip(true);
          await moveTo(new THREE.Vector3(drop.x, drop.y, 0.1 * SCALE), 'the lift');
        }
        if (policy === run) {
          policy = null;
          note = 'policy finished';
          say('policy finished');
          show();
        }
      } catch (e) {
        if (policy === run) stopPolicy(e.message || String(e));
      }
    }
    // Taking the controls back stops it (command(), below, calls this).
    takeBack = () => stopPolicy('you took the controls');

    // The plan the policy would follow for the next block, for the build-up
    // page, WITHOUT running it. The policy plans one waypoint at a time as
    // it goes, so there is no whole plan to read out; this solves the same
    // waypoints it would (above the block, down on it, the lift, over the
    // tray, down into it, the release), with the same solver, and joins
    // them with straight lines in joint space. That is a SAMPLING of the
    // planned waypoints, not the quintic path the controller would
    // really draw between them, and it says so wherever it is shown.
    //
    // Returns n arrays of targets, in the order of flowApi.joints() (the
    // arm's joints, then the gripper): the n points are evenly spaced along
    // the path, measured by the largest joint's travel (what limits a move
    // at its speed limit), and the first is one step AHEAD of where the arm
    // is, because an action is where to go next, not where it is. Null
    // when every block is already where the prompt says, or a waypoint is
    // out of the arm's reach. The pose is left as it was found.
    function planAhead(n) {
      if (!(n >= 1)) return null;
      const from = tool.getWorldPosition(new THREE.Vector3());
      const todo = targeted().filter((b) => trayUnder(b.getWorldPosition(where)) !== want[b.userData.colour])
        .sort((a, b) => a.getWorldPosition(new THREE.Vector3()).distanceTo(from) -
                        b.getWorldPosition(new THREE.Vector3()).distanceTo(from));
      if (!todo.length) return null;
      const b = todo[0];
      const at = b.getWorldPosition(new THREE.Vector3());
      const g = trays[want[b.userData.colour]];
      // The first drop of a fresh run: spots[0], as runPolicy's `filled` starts.
      const drop = new THREE.Vector3(-0.22 * tray.d, 0, 0);
      g.localToWorld(drop);
      const waypoints = [
        [new THREE.Vector3(at.x, at.y, at.z + 0.05 * SCALE), model.gripper.open],
        [new THREE.Vector3(at.x, at.y, at.z + 0.1 * side), model.gripper.open],
        [new THREE.Vector3(at.x, at.y, at.z + 0.1 * side), model.gripper.closed],
        [new THREE.Vector3(at.x, at.y, at.z + 0.05 * SCALE), model.gripper.closed],
        [new THREE.Vector3(drop.x, drop.y, 0.1 * SCALE), model.gripper.closed],
        [new THREE.Vector3(drop.x, drop.y, 0.06 * SCALE), model.gripper.closed],
        [new THREE.Vector3(drop.x, drop.y, 0.06 * SCALE), model.gripper.open],
      ];
      const keys = [[...ARM.map((name) => J[name].q), model.gripper.open]];
      for (const [point, jaw] of waypoints) {
        const goal = solveFor(point);
        if (!goal) return null;
        keys.push([...ARM.map((name) => goal[name]), jaw]);
      }
      // Cumulative distance along the keys, by the largest joint's travel.
      const along = [0];
      for (let i = 1; i < keys.length; i += 1) {
        along.push(along[i - 1] + Math.max(...keys[i].map((v, k) => Math.abs(v - keys[i - 1][k]))));
      }
      const total = along[along.length - 1];
      if (!(total > 0)) return null;
      const out = [];
      for (let i = 0; i < n; i += 1) {
        const s = (total * (i + 1)) / n;
        let k = 1;
        while (k < along.length - 1 && along[k] < s) k += 1;
        const span = along[k] - along[k - 1];
        const f = span > 0 ? (s - along[k - 1]) / span : 1;
        out.push(keys[k].map((v, j) => keys[k - 1][j] + f * (v - keys[k - 1][j])));
      }
      return out;
    }

    function update() {
      const c = shut();
      if (c < 0.35) opened = true;
      if (!held && opened && c > 0.6) {
        tool.getWorldPosition(tip);
        let best = null;
        let near = 0.045 * SCALE;
        for (const b of blocks) {
          const d = b.getWorldPosition(where).distanceTo(tip);
          if (d < near) { near = d; best = b; }
        }
        opened = false;
        if (best) { held = best; tool.attach(best); dirty = true; show(); }
      } else if (held && c < 0.45) {
        const b = held;
        held = null;
        scene.attach(b);
        b.getWorldPosition(where);
        const over = trayUnder(where);
        const turn = new THREE.Euler().setFromQuaternion(b.quaternion, 'ZYX').z;
        b.position.z = (over ? tray.floor : 0) + side / 2;
        b.rotation.set(0, 0, turn);
        dirty = true;
        show();
      }
    }
    reset();
    show();
    return { update, show, blocks, trays, reset, plan: planAhead };
  }

  let overhead = null;
  let cameraOn = false;
  let cameraLabel = null;
  const cameraButton = $('[data-camera]');
  if (has('camera')) {
    const cam = model.camera;
    // The profile's camera is the one source for where the overhead camera
    // is and what it sees, because the simulator's camera is built from
    // the same block: the two pictures match by construction. The pose is
    // in the parent link's frame (ROS: x forward, y left, z up), and ROS
    // rpy is extrinsic roll, pitch, yaw, which is three.js's 'ZYX'.
    // A three.js camera looks along its own -Z with +Y up; a ROS camera
    // link looks along +X with +Z up, so the matrix below turns one into
    // the other. Near and far stay the lab's own, sized from the arm.
    if (cam && links[cam.parent]) {
      const aspect = cam.width / cam.height;
      const vfov = 2 * Math.atan(Math.tan(THREE.MathUtils.degToRad(cam.hfov_deg) / 2) / aspect);
      overhead = new THREE.PerspectiveCamera(THREE.MathUtils.radToDeg(vfov), aspect,
                                             0.05 * SCALE, 1.7 * REACH);
      links[cam.parent].updateWorldMatrix(true, false);
      const inLink = new THREE.Matrix4().compose(
        new THREE.Vector3(...cam.xyz),
        new THREE.Quaternion().setFromEuler(new THREE.Euler(...cam.rpy, 'ZYX')),
        new THREE.Vector3(1, 1, 1));
      const rosToThree = new THREE.Matrix4().makeBasis(
        new THREE.Vector3(0, -1, 0), new THREE.Vector3(0, 0, 1), new THREE.Vector3(-1, 0, 0));
      overhead.matrixAutoUpdate = false;
      overhead.matrix.copy(links[cam.parent].matrixWorld).multiply(inLink).multiply(rosToThree);
      overhead.matrix.decompose(overhead.position, overhead.quaternion, overhead.scale);
      overhead.matrixAutoUpdate = true;
    } else {
      // Fallback for a profile with no camera block: a pose computed from
      // the arm. Over the work area in front of it, looking straight down,
      // with the arm's forward at the top of its picture. (For the SO-101
      // this agrees with its profile's block to a millimetre.)
      overhead = new THREE.PerspectiveCamera(58, 4 / 3, 0.05 * SCALE, 1.7 * REACH);
      const over = new THREE.Vector3(homeBase.x + FORWARD.x * 0.5 * REACH,
                                     homeBase.y + FORWARD.y * 0.5 * REACH, 0);
      overhead.position.set(over.x, over.y, 1.6 * REACH);
      overhead.up.set(FORWARD.x, FORWARD.y, 0);
      overhead.lookAt(over);
    }
    overhead.updateMatrixWorld(true);
    // (Its frustum is not drawn: lines from the ceiling read as the
    // arm's reach, which Show > Reach draws instead.)
    cameraLabel = document.createElement('div');
    cameraLabel.className = 'cam-label';
    cameraLabel.setAttribute('aria-hidden', 'true');
    cameraLabel.textContent = 'overhead camera';
    host.parentElement.appendChild(cameraLabel);
    if (!INLINE) {
      // Its frame is the handle: drag it to move the picture, drag the
      // corner to size it (it keeps the camera's 4:3), double-click to
      // put it back at the top of the view.
      cameraLabel.classList.add('movable');
      cameraLabel.title = 'Drag to move the overhead camera\'s picture; drag its corner to size it; double-click to put it back';
      const corner = document.createElement('div');
      corner.className = 'cam-size';
      cameraLabel.appendChild(corner);
      const saveInset = () => { try { localStorage.setItem(INSET_KEY, JSON.stringify(insetAt)); } catch (e) { /* off */ } };
      cameraLabel.addEventListener('pointerdown', (e) => {
        if (e.button !== 0 || phone()) return;
        e.preventDefault();
        e.stopPropagation();
        const sizing = e.target === corner;
        const b = insetBox();
        const h = host.clientHeight;
        const start = { x: b.x, y: h - b.y - b.h, w: b.w };
        const x0 = e.clientX;
        const y0 = e.clientY;
        document.body.classList.add(sizing ? 'resizing-se' : 'moving');
        const follow = (ev) => {
          if (ev.pointerId !== e.pointerId) return;
          const dx = ev.clientX - x0;
          const dy = ev.clientY - y0;
          // The corner follows the pointer on whichever axis moved more.
          insetAt = sizing
            ? { ...start, w: Math.max(INSET_MIN, start.w + Math.max(dx, (dy * 4) / 3)) }
            : { ...start, x: start.x + dx, y: start.y + dy };
          const fit = insetBox();
          insetAt = { x: fit.x, y: host.clientHeight - fit.y - fit.h, w: fit.w };
          dirty = true;
        };
        const up = (ev) => {
          if (ev.pointerId !== e.pointerId) return;
          window.removeEventListener('pointermove', follow);
          window.removeEventListener('pointerup', up);
          window.removeEventListener('pointercancel', up);
          document.body.classList.remove('resizing-se', 'moving');
          if (insetAt) saveInset();
        };
        window.addEventListener('pointermove', follow);
        window.addEventListener('pointerup', up);
        window.addEventListener('pointercancel', up);
      });
      cameraLabel.addEventListener('dblclick', () => {
        insetAt = null;
        try { localStorage.removeItem(INSET_KEY); } catch (e) { /* off */ }
        dirty = true;
      });
    }
    // On in a lesson, where the world is the point; off on the Lab page,
    // where its picture would sit over the arm. The button turns it on.
    cameraOn = INLINE;
  }
  function setCamera(on) {
    cameraOn = on && !!overhead;
    if (cameraButton) cameraButton.setAttribute('aria-pressed', String(cameraOn));
    if (cameraLabel) cameraLabel.hidden = !cameraOn;
    dirty = true;
  }
  if (cameraButton) cameraButton.addEventListener('click', () => setCamera(!cameraOn));
  setCamera(cameraOn);
  // Where the inset goes, in CSS pixels from the bottom left, as three.js
  // counts: top right in a lesson; top centre on the Lab page, where
  // the panels own the sides.
  // On the Lab page the person can move it (drag its frame) and size it
  // (drag its corner), and this browser keeps where they put it:
  // `insetAt` is its top left from the view's top left, and its width.
  const INSET_KEY = '3vn-lab:inset';
  let insetAt = null;
  if (!INLINE) {
    try {
      const got = JSON.parse(localStorage.getItem(INSET_KEY) || 'null');
      if (got && [got.x, got.y, got.w].every(Number.isFinite)) insetAt = got;
    } catch (e) { insetAt = null; }
  }
  const INSET_MIN = 112;
  function insetBox() {
    const w = host.clientWidth;
    const h = host.clientHeight;
    if (insetAt && !phone()) {
      // Kept inside the view, as drawn; what is kept stays as it was set.
      const iw = Math.round(Math.min(Math.max(INSET_MIN, insetAt.w), Math.max(INSET_MIN, w - 8, 0), 720));
      const ih = Math.round((iw * 3) / 4);
      const left = Math.round(Math.min(Math.max(0, insetAt.x), Math.max(0, w - iw)));
      const topY = Math.round(Math.min(Math.max(0, insetAt.y), Math.max(0, h - ih)));
      return { x: left, y: h - topY - ih, w: iw, h: ih };
    }
    const iw = Math.round(Math.max(w < 600 ? 112 : 150, Math.min(320, w * (INLINE ? 0.3 : 0.22))));
    const ih = Math.round((iw * 3) / 4);
    // In a lesson, top right: the bench and what is on it are low in the
    // view, the status line is top left. (three.js counts y from the bottom.)
    return INLINE ? { x: w - iw - 10, y: h - ih - 10, w: iw, h: ih }
                  : { x: REAL_BOARD ? w - iw - 14 : Math.round((w - iw) / 2), y: h - ih - 64, w: iw, h: ih };
  }

  // The wrist camera's picture: an inset like the overhead camera's, which
  // the person can move and size the same way, kept apart (KEY). By
  // default in the overhead's place, or under it while that one shows.
  // Only with the mount on: taken off, there is no camera.
  const wristButton = $('[data-wrist-view]');
  if (wristCam) {
    const KEY = '3vn-lab:inset-wrist';
    let at = null;
    try {
      const got = JSON.parse(localStorage.getItem(KEY) || 'null');
      if (got && [got.x, got.y, got.w].every(Number.isFinite)) at = got;
    } catch (e) { at = null; }
    const label = document.createElement('div');
    label.className = 'cam-label movable';
    label.setAttribute('aria-hidden', 'true');
    label.textContent = 'wrist camera';
    label.title = 'Drag to move the wrist camera\'s picture; drag its corner to size it; double-click to put it back';
    const corner = document.createElement('div');
    corner.className = 'cam-size';
    label.appendChild(corner);
    host.parentElement.appendChild(label);
    const box = () => {
      const w = host.clientWidth;
      const h = host.clientHeight;
      if (at && !phone()) {
        const iw = Math.round(Math.min(Math.max(INSET_MIN, at.w), Math.max(INSET_MIN, w - 8, 0), 720));
        const ih = Math.round((iw * 3) / 4);
        const left = Math.round(Math.min(Math.max(0, at.x), Math.max(0, w - iw)));
        const topY = Math.round(Math.min(Math.max(0, at.y), Math.max(0, h - ih)));
        return { x: left, y: h - topY - ih, w: iw, h: ih };
      }
      // The overhead's place when that picture is off; under it when on
      // (beside it would run under the Lab page's side panels).
      const top = insetBox();
      return cameraOn ? { ...top, y: Math.max(0, top.y - top.h - 8) } : top;
    };
    label.addEventListener('pointerdown', (e) => {
      if (e.button !== 0 || phone()) return;
      e.preventDefault();
      e.stopPropagation();
      const sizing = e.target === corner;
      const b = box();
      const start = { x: b.x, y: host.clientHeight - b.y - b.h, w: b.w };
      const x0 = e.clientX;
      const y0 = e.clientY;
      document.body.classList.add(sizing ? 'resizing-se' : 'moving');
      const follow = (ev) => {
        if (ev.pointerId !== e.pointerId) return;
        const dx = ev.clientX - x0;
        const dy = ev.clientY - y0;
        at = sizing ? { ...start, w: Math.max(INSET_MIN, start.w + Math.max(dx, (dy * 4) / 3)) }
          : { ...start, x: start.x + dx, y: start.y + dy };
        const fit = box();
        at = { x: fit.x, y: host.clientHeight - fit.y - fit.h, w: fit.w };
        dirty = true;
      };
      const up = (ev) => {
        if (ev.pointerId !== e.pointerId) return;
        window.removeEventListener('pointermove', follow);
        window.removeEventListener('pointerup', up);
        window.removeEventListener('pointercancel', up);
        document.body.classList.remove('resizing-se', 'moving');
        if (at) { try { localStorage.setItem(KEY, JSON.stringify(at)); } catch (err) { /* off */ } }
      };
      window.addEventListener('pointermove', follow);
      window.addEventListener('pointerup', up);
      window.addEventListener('pointercancel', up);
    });
    label.addEventListener('dblclick', () => {
      at = null;
      try { localStorage.removeItem(KEY); } catch (e) { /* off */ }
      dirty = true;
    });
    wristInset = { label, box, camera: wristCam };
  }
  // Shown: asked for, and the mount (so the camera) on the arm.
  const wristMounted = () => Object.values(fitted).some((f) => f.on && f.part.camera);
  function setWristView(on) {
    wristViewOn = on;
    const shown = !!wristInset && on && wristMounted();
    if (wristInset) wristInset.label.hidden = !shown;
    if (wristButton) {
      wristButton.setAttribute('aria-pressed', String(shown));
      wristButton.disabled = !wristMounted();
      wristButton.title = wristMounted() ? 'The wrist camera\'s picture' : 'Put the wrist camera mount on first';
    }
    dirty = true;
  }
  if (wristButton) {
    if (!wristInset) wristButton.hidden = true;
    else wristButton.addEventListener('click', () => setWristView(!wristViewOn));
  }
  // On the Lab page with the mount on, the picture starts shown: it is
  // what the mount is for. In a lesson's page, where the view is small,
  // it waits for the button.
  setWristView(!!wristInset && !INLINE);

  // Record and replay: one recorder. It always keeps the arm's setpoints,
  // sampled as they happen, for Replay and the Inspector's Dataset view.
  // With the real arm armed, the Record panel's side (realRec, filled by
  // the Arm code) also saves a training episode: cameras, servo counts.
  // The tool bar's Record, the panel's button and Cross all toggle it.
  let recording = null;
  let recorded = null;
  const recButton = $('[data-record]');
  const playButton = $('[data-replay]');
  const realRec = { armed: () => false, running: () => false, start: null, stop: null, paint: () => {} };
  function recPaint() {
    for (const b of $$('[data-record]')) b.setAttribute('aria-pressed', String(!!recording));
    gate(playButton, recording ? 'recording' : !recorded ? 'record something first, or open an episode in the Dataset panel' : '',
      'Replay the recording on the sim');
    realRec.paint();
  }
  function recBegin() {
    if (recording) return;
    if (realRec.armed() && realRec.start) {
      const why = realRec.start();
      if (why) { recPaint(); return; }
    }
    // The first sample is the arm as Record is pressed.
    recording = [{ t: 0, q: ALL.map((n) => J[n].q) }];
    recording.t0 = performance.now();
    if (!realRec.running()) say('recording: move the arm, then press Record again');
    recPaint();
  }
  // failed: why a real episode is thrown away; the sim's motion is kept.
  function recEnd(failed) {
    if (!recording) return;
    // The state at the moment Record stops, so a recording always ends
    // where the arm is, however few frames the motion took.
    recording.push({ t: (performance.now() - recording.t0) / 1000, q: ALL.map((n) => J[n].q) });
    const done = recording;
    recording = null;
    recorded = done.length > 1 && done.some((r) => r.q.some((v, k) => v !== done[0].q[k])) ? done : recorded;
    if (recorded === done) events.set('record', performance.now());
    if (realRec.running()) {
      realRec.stop(failed);  // says what became of the episode
    } else {
      const seconds = recorded === done ? done[done.length - 1].t : 0;
      say(recorded === done ? `recorded ${seconds.toFixed(1)} s, ${done.length} samples` : 'nothing recorded');
    }
    recPaint();
  }
  function recToggle() { if (recording) recEnd(); else recBegin(); }
  padHooks.record = recToggle;
  if (recButton) recButton.addEventListener('click', recToggle);
  // Replay `recorded` on the sim. A recording from disk (the Dataset
  // panel) is put in `recorded` first, so the Inspector shows it too.
  function replay() {
    if (!recorded || recording) return;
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
  }
  if (playButton) playButton.addEventListener('click', replay);
  // From the Dataset panel: an episode's motion as the sim's recording.
  function replayEpisode(samples) {
    recorded = samples;
    recPaint();
    replay();
  }

  // ----------------------------------------------------------- inspector
  const firstPane = $('.itabs [data-pane]');
  let pane = firstPane ? firstPane.dataset.pane : 'states';
  const inspectOpen = () => { const p = $('#p-inspect'); return !!p && !p.hidden; };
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
    if (!$('#p-inspect') || (!force && !inspectOpen())) return;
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
        ...(cube ? (() => {
          const base = links[model.arm.base_frame].matrixWorld.clone().invert();
          const c = cube.position.clone().applyMatrix4(base);
          return ['', span('c', `the cube, in ${model.arm.base_frame}:`),
                  `- ${span('k', 'Translation:')} ${v([c.x, c.y, c.z])}`,
                  `- ${span('k', 'tool to cube:')} ${span('n', c.distanceTo(p).toFixed(3))} m`];
        })() : []),
      ].join('\n');
      inote.innerHTML = `Where the tool frame, <code>${model.arm.tool_frame}</code>, is ` +
        `in <code>${model.arm.base_frame}</code>: metres, x forward, z up. Turn on ` +
        `Frames to see it, and every joint's own axes.`;
    } else if (pane === 'dataset') {
      ipane.innerHTML = datasetText();
      inote.innerHTML = 'The last recording, or the episode last replayed from the Dataset panel, as ' +
        'the rows of one episode, resampled to 30 frames a second: what the dataset lesson\'s collector writes. ' +
        ($('#p-record') ? 'Saved episodes, with their camera pictures, are in the tool bar\'s <b>Dataset</b> panel.'
          : 'A sim recording keeps no pictures.') +
        (recorded ? ' <button class="chip" data-download>Download the episode (JSON)</button>' : '');
      const dl = $('[data-download]', inote);
      if (dl) dl.addEventListener('click', downloadEpisode);
    } else {
      // What FeetechSystemInterface would put on the bus this cycle: one
      // SYNC WRITE of every goal, built exactly as feetech_protocol.hpp
      // builds it, from the profile's ids, zero counts and directions.
      const servos = ALL.filter((n) => model.servos && model.servos[n]);
      if (!servos.length) {
        ipane.innerHTML = span('c', 'This robot\'s profile names no bus servos.');
        inote.innerHTML = 'The bus view needs each joint\'s servo id, zero count and direction ' +
          'in the profile\'s <code>joints:</code> block.';
        return;
      }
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

  // The last recording as dataset rows: frame, timestamp, the joint
  // positions (the observation and, for a teleop, the action), and the
  // camera frame each row would carry.
  const FPS = 30;
  function episodeRows() {
    if (!recorded || recorded.length < 2) return [];
    const rows = [];
    const end = recorded[recorded.length - 1].t;
    let i = 0;
    for (let f = 0; f * (1 / FPS) <= end - recorded[0].t + 1e-9; f += 1) {
      const t = recorded[0].t + f / FPS;
      while (i < recorded.length - 2 && recorded[i + 1].t <= t) i += 1;
      const a = recorded[i];
      const b = recorded[i + 1];
      const k = b.t > a.t ? clamp((t - a.t) / (b.t - a.t), 0, 1) : 0;
      rows.push({ frame_index: f, timestamp: +(f / FPS).toFixed(4),
                  state: a.q.map((v, n) => +(v + (b.q[n] - v) * k).toFixed(4)) });
    }
    return rows;
  }
  function datasetText() {
    const rows = episodeRows();
    if (!rows.length) {
      return span('c', 'No recording yet.') + '\n\nPress Record, move the arm, and press ' +
        'Record again:\nthe episode appears here, one row a frame.';
    }
    const line = (r) => `${String(r.frame_index).padStart(5)}  ${r.timestamp.toFixed(3).padStart(7)}  ` +
      `[${r.state.map((v) => fmt(v, 2)).join(' ')}]` + (has('camera') ? `  image ${String(r.frame_index).padStart(6, '0')}` : '');
    const head = rows.length > 8 ? [...rows.slice(0, 5).map(line), span('c', '  …'), ...rows.slice(-2).map(line)]
                                 : rows.map(line);
    return [span('c', `episode 0 · ${rows.length} frames · ${FPS} fps · ${rows[rows.length - 1].timestamp.toFixed(1)} s`),
            span('c', `joints: ${ALL.join(', ')}`), '',
            span('k', 'frame  time (s)  observation.state (rad)'), ...head].join('\n');
  }
  function downloadEpisode() {
    const rows = episodeRows();
    const data = { robot: model.profile, fps: FPS, joints: ALL, episode_index: 0,
                   frames: rows.map((r) => ({ ...r, action: r.state })) };
    const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 1)], { type: 'application/json' }));
    const a = document.createElement('a');
    a.href = url;
    a.download = `${model.profile}_episode_000.json`;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  // ------------------------------------------------------------ the code
  // Which of the repository's code would carry what was just done, layer
  // by layer, with the values the model computed written into each note.
  // The snippets were extracted from the repository by the site build
  // (course/traces.yaml names them by symbol), so they are the code that
  // runs; the page itself runs a JavaScript model, and says so.
  const CODE = model.code || { traces: {}, tests: {} };
  const codeIds = (lab.dataset.code || '').split(' ').filter(Boolean);
  const showTrace = (id) => codeIds.includes('*') || codeIds.includes(id);
  const lessonTests = codeIds.filter((id) => CODE.tests[id]);
  const codeBody = $('#code-body');
  let lastTrace = null;
  // The SYNC WRITE for the targets now being commanded, as hex: what the
  // last span of every trace ends in.
  function packetFor(goal) {
    const servos = ALL.filter((n) => model.servos && model.servos[n]);
    if (!servos.length) return '(this robot\'s profile names no bus servos)';
    const per = (2 * Math.PI) / model.counts_per_turn;
    const params = [42, 2];
    for (const n of servos) {
      const sv = model.servos[n];
      const count = clamp(Math.round(sv.zero_count + (sv.direction * goal(n)) / per), 0, model.counts_per_turn - 1);
      params.push(sv.id, count & 0xff, count >> 8);
    }
    const packet = [0xff, 0xff, 0xfe, params.length + 2, 0x83, ...params];
    let sum = 0;
    for (let i = 2; i < packet.length; i += 1) sum += packet[i];
    packet.push(~sum & 0xff);
    return packet.map((b) => b.toString(16).toUpperCase().padStart(2, '0')).join(' ');
  }
  // An action the reader took: `goal` is what it asks for and `send` hands
  // it to the arm. With the debugger on, `send` waits until the reader has
  // stepped to the end of the path, or presses Continue. Until then nothing
  // changes, not even the targets, so a real arm following them waits too.
  function act(id, vars, goal, send) {
    if (!CODE.traces[id] || !showTrace(id)) {
      send();
      return;
    }
    vars.packet = packetFor((n) => (n === GRIP ? (n in goal ? goal[n] : gripTarget) : goal[n]));
    lastTrace = { id, vars };
    const button = $('[data-toggle="p-code"]');
    if (button) button.classList.add('fresh');
    walk = null;
    if (pauseOnActions && codeBody) {
      walk = { stops: stopsOf(lastTrace), at: 0, held: send };
      if (button && button.getAttribute('aria-pressed') !== 'true') button.click();
      say('paused in the debugger: the arm has not been sent this yet');
    } else {
      send();
    }
    renderCode();
  }
  // ---- the debugger: a walk along the stops of the last action's trace.
  // It replays the path the command takes through the repository's code,
  // with the model's values. It is not that code running.
  const stopsOf = (t) => CODE.traces[t.id].spans.flatMap((sp, span) =>
    sp.stops.filter((st) => !st.when || t.vars[st.when]).map((st) => ({ span, ...st })));
  function dbgBusy() {
    if (!walk || !walk.held) return false;
    say('paused in the debugger: Step, Continue or Cancel in the Code panel');
    return true;
  }
  // Something else moved the arm (a slider, a replay, game mode): the held
  // command was worked out from where the arm was, so it is not sent.
  function dbgDrop() {
    if (!walk || !walk.held) return;
    walk = null;
    say('the paused command was dropped: something else moved the arm');
    renderCode();
  }
  function dbgRelease() {
    const send = walk && walk.held;
    if (!send) return;
    walk.held = null;   // before sending: command() drops whatever is held
    send();
    say('sent: the arm is moving');
  }
  function dbgDo(verb, arg) {
    if (verb === 'open') walk = { stops: stopsOf(lastTrace), at: 0, held: null };
    else if (!walk) return;
    else if (verb === 'step') {
      if (walk.at < walk.stops.length - 1) walk.at += 1;
      else dbgRelease();
    } else if (verb === 'back') walk.at = Math.max(0, walk.at - 1);
    else if (verb === 'over') {
      // To the next function (or file) on the path.
      const here = walk.stops[walk.at].span;
      const next = walk.stops.findIndex((st, i) => i > walk.at && st.span !== here);
      if (next >= 0) walk.at = next;
      else { walk.at = walk.stops.length - 1; dbgRelease(); }
    } else if (verb === 'continue') {
      walk.at = walk.stops.length - 1;
      dbgRelease();
    } else if (verb === 'jump') {
      const i = walk.stops.findIndex((st) => st.span === arg);
      if (i >= 0) walk.at = i;
    } else if (verb === 'close') {
      if (walk.held) say('cancelled: the arm was not sent that command');
      walk = null;
    }
    renderCode();
  }
  if (codeBody) {
    codeBody.addEventListener('click', (e) => {
      const b = e.target.closest('[data-dbg]');
      if (!b || b.disabled) return;
      const verb = b.dataset.dbg;
      dbgDo(verb, Number(b.dataset.span));
      // The panel is drawn again: keep the keyboard on the same control.
      const again = $(`[data-dbg="${verb}"]${verb === 'jump' ? `[data-span="${b.dataset.span}"]` : ''}`, codeBody)
        || $('[data-dbg]', codeBody);
      if (again) again.focus({ preventScroll: true });
    });
    codeBody.addEventListener('change', (e) => {
      if (!e.target.matches('[data-dbg-pause]')) return;
      pauseOnActions = e.target.checked;
      // Turning it off lets a held command go, rather than strand it.
      if (!pauseOnActions) dbgRelease();
      renderCode();
      const box = $('[data-dbg-pause]', codeBody);
      if (box) box.focus({ preventScroll: true });
    });
  }
  const AROUND = 4;   // lines shown either side of the one halted on
  function walkHTML() {
    const tr = CODE.traces[lastTrace.id];
    const stop = walk.stops[walk.at];
    const sp = tr.spans[stop.span];
    const lines = sp.code.split('\n');
    const cur = stop.line - sp.start;
    const from = Math.max(0, cur - AROUND), to = Math.min(lines.length, cur + AROUND + 1);
    const code = lines.slice(from, to).map((line, k) =>
      `<span class="row${from + k === cur ? ' cur' : ''}"${from + k === cur ? ' aria-current="true"' : ''}>` +
      `<span class="ln">${sp.start + from + k}</span>${escHTML(line) || ' '}</span>`).join('');
    // The variables in scope: those set so far in this function.
    const seen = new Map();
    walk.stops.slice(0, walk.at + 1).forEach((st, i) => {
      if (st.span !== stop.span) return;
      for (const [name, value] of Object.entries(st.vars)) {
        seen.set(name, { value: fillNote(value, lastTrace.vars), now: i === walk.at });
      }
    });
    const table = seen.size
      ? '<table class="dbg-vars" aria-label="Variables"><tbody>' + [...seen].map(([name, v]) =>
        `<tr class="${v.now ? 'new' : ''}"><th scope="row">${escHTML(name)}</th><td>${v.value}</td></tr>`).join('') +
        '</tbody></table>'
      : '';
    const last = walk.at === walk.stops.length - 1;
    const state = walk.held
      ? '<p class="dbg-state paused"><b>Paused.</b> The arm has not been sent this command yet.</p>'
      : '<p class="dbg-state">The command has been sent. Step back to look again.</p>';
    const button = (verb, label, off, go) =>
      `<button type="button" data-dbg="${verb}"${off ? ' disabled' : ''}${go ? ' class="go"' : ''}>${label}</button>`;
    return `<div class="trace-head"><b>${escHTML(tr.title)}</b></div>` + state +
      '<div class="dbg-bar" role="group" aria-label="Debugger">' +
      button('back', '&#9664; Back', walk.at === 0) +
      button('step', last && walk.held ? 'Step: send it' : 'Step &#9654;', last && !walk.held, true) +
      button('over', 'Next function', last && !walk.held) +
      button('continue', 'Continue', !walk.held) +
      button('close', walk.held ? 'Cancel' : 'Close') + '</div>' +
      `<div class="span-head"><span class="layer">${escHTML(sp.layer)}</span>${link(sp)} <code>${escHTML(sp.symbol)}</code></div>` +
      `<p class="span-note">${fillNote(sp.note, lastTrace.vars)}</p>` +
      `<p class="vh" aria-live="polite">Stop ${walk.at + 1} of ${walk.stops.length}, ${escHTML(sp.symbol)}, line ${stop.line}</p>` +
      `<pre class="dbg-code">${code}</pre>` + table +
      `<p class="code-section">The path &middot; stop ${walk.at + 1} of ${walk.stops.length}</p><ol class="dbg-path">` +
      tr.spans.map((other, i) =>
        `<li><button type="button" data-dbg="jump" data-span="${i}"${i === stop.span ? ' aria-current="step"' : ''}>` +
        `${escHTML(other.layer)} &middot; ${escHTML(other.symbol)}</button></li>`).join('') + '</ol>';
  }
  const fillNote = (text, vars) => escHTML(text).replace(/\{(\w+)\}/g, (m, k) => (k in vars ? escHTML(String(vars[k])) : m))
    .replace(/`([^`]+)`/g, '<code>$1</code>');
  function snippet(sn) {
    const lines = sn.code.split('\n').map((line, i) =>
      `<span class="ln">${sn.start + i}</span>${escHTML(line)}`);
    if (sn.cut) lines.push('<span class="ln"></span>… (cut here; the rest is in the file)');
    return `<pre class="code">${lines.join('\n')}</pre>`;
  }
  const link = (sn) => {
    const href = CODE.repository && CODE.commit ? `${CODE.repository}/blob/${CODE.commit}/${sn.file}#L${sn.start}-L${sn.end}` : '';
    const label = `${sn.file.split('/').pop()}:${sn.start}`;
    return href ? `<a href="${escHTML(href)}" target="_blank" rel="noopener">${escHTML(label)}</a>` : escHTML(label);
  };
  function renderCode() {
    if (!codeBody) return;
    const parts = [];
    const traced = Object.keys(CODE.traces).some(showTrace);
    if (traced) {
      parts.push('<label class="dbg-toggle"><input type="checkbox" data-dbg-pause' +
        `${pauseOnActions ? ' checked' : ''}> Debug: pause before the arm moves</label>`);
    }
    lab.classList.toggle('debugging', !!walk);   // the layout makes room for code
    if (walk && lastTrace) parts.push(walkHTML());
    if (lessonTests.length) {
      parts.push('<p class="code-section">The tests this lesson is about</p><ul class="tests">');
      for (const id of lessonTests) {
        const t = CODE.tests[id];
        const pass = holds(t.check);
        parts.push(`<li><div class="span-head"><b>${escHTML(t.title)}</b>` +
          `<span class="verdict${pass ? ' pass' : ''}">${pass ? 'holds now' : 'not yet'}</span></div>` +
          `<p class="span-note">${fillNote(t.note, {})}</p>` +
          `<details data-k="test:${escHTML(id)}"><summary>${link(t)} <code>${escHTML(t.symbol)}</code></summary>${snippet(t)}</details></li>`);
      }
      parts.push('</ul>');
    }
    if (walk && lastTrace) {
      // The walk is above.
    } else if (lastTrace) {
      const tr = CODE.traces[lastTrace.id];
      parts.push(`<p class="code-section">What you just did, in the repository's code</p>` +
        '<p><button type="button" class="dbg-open" data-dbg="open">Step through it</button></p>' +
        `<div class="trace-head"><b>${escHTML(tr.title)}</b></div><ol class="spans">`);
      tr.spans.forEach((sp, i) => {
        parts.push(`<li><div class="span-head"><span class="layer">${escHTML(sp.layer)}</span>` +
          `${link(sp)} <code>${escHTML(sp.symbol)}</code></div>` +
          `<p class="span-note">${fillNote(sp.note, lastTrace.vars)}</p>` +
          `<details data-k="span:${i}"><summary>the code</summary>${snippet(sp)}</details></li>`);
      });
      parts.push('</ol>');
    } else if (traced) {
      parts.push('<p class="sub">Jog a joint, send a pose or move the jaw: the code that ' +
        'would carry it on the real stack appears here, layer by layer.</p>');
    }
    parts.push('<p class="code-honest">The page runs a JavaScript model of the arm, not this ' +
      'code: this is the path a command takes on the real stack, with the values the model ' +
      `computed. Stepping walks that path; it is not a live debugger attached to running code. Snippets are the repository's own${CODE.commit ? `, at ${escHTML(String(CODE.commit).slice(0, 7))}` : ''}.</p>`);
    // Keep any open <details> open across a re-render.
    const open = new Set($$('details[open]', codeBody).map((d) => d.dataset.k));
    codeBody.innerHTML = parts.join('');
    for (const d of $$('details', codeBody)) if (open.has(d.dataset.k)) d.open = true;
  }

  // ------------------------------------------------------------ the real arm
  // The Lab page can drive a real arm over USB (Web Serial, Chrome or
  // Edge on a computer). That skips every layer the course builds between
  // a command and a motor -- the controller manager's limits, the motor
  // gate, a person approving a deploy -- so the page carries its own gate,
  // in the order the course teaches it:
  //
  //   1. Connect: read only. The sim follows the arm; nothing is written.
  //   2. Calibrate: measure each joint's zero count and direction here,
  //      with the arm limp in your hands (the find-zero lesson). The
  //      profile's numbers are labelled assumed, and a wrong direction
  //      drives a joint the wrong way at full speed the first time
  //      anything moves, so the page will not drive on them.
  //   3. Arm: an on/off switch, locked (with the reason on it) until every
  //      check passes: calibrated, every servo answering, every joint in
  //      reach. Off is always allowed and holds. The first goal is where the arm already is. Then the arm follows
  //      the sim, slowly: every goal is clamped to the URDF's limits and
  //      to the speed chosen in the panel (0.5 rad/s until changed, and again after a hold),
  //      whatever the sim does.
  //   4. Hold: Esc, the Hold button, leaving the tab, or a servo that
  //      falls behind its goal (blocked, or turning the wrong way) stops
  //      following and holds where the arm is, torque on. Releasing the
  //      torque is a separate, two-step action: the arm falls when it
  //      goes limp, so you support it first.
  // While a leader arm is connected and calibrated it owns the sim: the
  // follower's panel stops copying the follower into it.
  let leaderLive = false;
  const armBody = $('#arm-body');
  if (armBody) {
    // rad/s a joint: the fastest a goal may move. 0.5 is what the real arm
    // first moved at, and every arming starts there; 1.0 and 1.5 are for
    // driving it once it is known to behave. The derated servo does about
    // 1.7 (the profile's limit_derate), so 1.5 is the top. A hold puts it
    // back to 0.5, and an episode keeps the speed it was recorded at.
    const SPEEDS = [0.5, 1.0, 1.5];
    let armSpeed = SPEEDS[0];
    const BEHIND = 0.25;       // rad between goal and arm before it is a fault ...
    const BEHIND_FOR = 600;    // ... for this long, in ms
    // A jaw that stops short while closing has closed on something: a
    // grasp, not a fault. Its goal is kept this far past where it stopped,
    // so it squeezes with a bounded push instead of the whole gap.
    // provenance: estimated (about 78 counts on an STS3215), not measured.
    const SQUEEZE = 0.12;      // rad, under BEHIND
    const CLOSING = Math.sign(model.gripper.closed - model.gripper.open) || -1;
    let gripping = false;
    let keptClear = false;     // said once, until a goal is let through again
    const capped = new Set();  // joints already told they stop at the encoder's end
    let squeeze = SQUEEZE;     // eased off while the jaw works too hard
    // What the servos say about themselves, and the profile's rules for
    // when that stops the arm (servos.<model>.watch). A rule the profile
    // leaves out is not checked.
    const W = model.watch || {};
    let lastStates = {};
    let supplyAtArm = null;    // volts, the lowest servo's, when armed
    let sagged = 0;            // cycles in a row under the sag line
    let loadSince = {};
    const nameOf = (id) => named.find((n) => model.servos[n].id === id);
    const lowest = (states) => Math.min(...ids.map((id) => (states[id] ? states[id].volts : Infinity)));
    const hottest = (states) => ids.reduce((a, id) => (states[id] && (!a || states[id].celsius > a.celsius)
      ? { id, celsius: states[id].celsius } : a), null);
    // Why the arm must stop, from one read of every servo, or null. A
    // single low reading is not a brownout (a reply can be read mid-dip):
    // two cycles in a row are.
    function unwell(states, now) {
      const hot = hottest(states);
      if (Number.isFinite(W.temperature_c) && hot && hot.celsius >= W.temperature_c) {
        return `${nameOf(hot.id)} is at ${hot.celsius} °C (the line is ${W.temperature_c} °C): let it cool`;
      }
      const v = lowest(states);
      if (Number.isFinite(W.supply_sag) && supplyAtArm && Number.isFinite(v) && v < supplyAtArm * (1 - W.supply_sag)) {
        sagged += 1;
        if (sagged >= 2) {
          return `the supply fell to ${v.toFixed(1)} V from ${supplyAtArm.toFixed(1)} V at arming: ` +
                 'it cannot keep up with the motors (a brownout resets servos limp)';
        }
      } else {
        sagged = 0;
      }
      if (Number.isFinite(W.load) && Number.isFinite(W.load_for_s)) {
        for (const n of named) {
          const st = states[model.servos[n].id];
          if (n === GRIP || !st || Math.abs(st.load) <= W.load) { delete loadSince[n]; continue; }
          loadSince[n] = loadSince[n] || now;
          if (now - loadSince[n] > W.load_for_s * 1000) {
            return `${n} has worked at ${Math.round(Math.abs(st.load) * 100)}% of its torque for ` +
                   `${W.load_for_s} s: it is pushing against something, or carrying too much`;
          }
        }
      }
      return null;
    }
    const CAL_KEY = `3vn-lab:calibration:${model.profile}`;
    const named = ALL.filter((n) => model.servos[n]);
    const ids = named.map((n) => model.servos[n].id);
    // The servos' position gain (P). The profile may set it per joint;
    // arming writes it, with the EEPROM lock shut so it lasts only until
    // power-off, as the ROS hardware interface and so101_bus.py do.
    // LeRobot's setup leaves 16 (the factory's is 32), and at 16 the
    // SO-101's lift and elbow stop 3 to 6 degrees short of a raise.
    let R = null;              // serial.js's register numbers, once connected
    let gains = {};            // P each servo was last read or set at, by joint
    let gainBusy = false;
    let learnerP = false;      // the learner chose a P other than the profile's
    const LEROBOT_P = 16;
    const gainJoints = named.filter((n) => Number.isInteger(model.servos[n].p_gain));
    const profileGains = () => Object.fromEntries(gainJoints.map((n) => [n, model.servos[n].p_gain]));
    const profileP = [...new Set(gainJoints.map((n) => model.servos[n].p_gain))];
    // The joints the profile leaves at the servo's own P (LeRobot's 16), and
    // that the Drive step may raise to the factory's 32 for faster driving:
    // at 16 a joint trails its goal further the faster the goal moves. Not
    // the jaw: it squeezes, and its squeeze is tuned at the P it has.
    const P_CHOICES = [16, 32];
    const otherJoints = named.filter((n) => !gainJoints.includes(n) && n !== GRIP);
    let connectGains = {};     // P each servo held when connected: put back on disconnect
    let otherP = null;         // the P chosen for otherJoints, or null: left alone
    const per = (2 * Math.PI) / model.counts_per_turn;
    let bus = null;
    let armed = false;
    let arming = false;        // between the Arm click and armed: the bus is being asked
    let holdAsked = null;      // why, if something asked to hold while arming
    let lastCounts = {};
    let sent = null;           // radians last sent, per joint, while armed
    let sentAt = 0;
    let behindSince = {};
    let watching = null;       // {name, from}: a direction check in progress
    let missed = 0;            // cycles in a row with a servo silent
    let releaseAsk = 0;
    let cal = null;
    try { cal = JSON.parse(localStorage.getItem(CAL_KEY) || 'null'); } catch (e) { cal = null; }
    // What was saved is checked as strictly as what the bus says: storage
    // is editable by hand, and a zero outside the servo's range would put
    // every goal at one end of it.
    const isCount = (c) => Number.isInteger(c) && c >= 0 && c < model.counts_per_turn;
    const isDir = (d) => d === 1 || d === -1;
    const measured = () => cal && named.every((n) => cal.joints && cal.joints[n] &&
      isCount(cal.joints[n].zero_count) && isDir(cal.joints[n].direction));
    // The calibration in use: the page's own where measured, else the
    // profile's (assumed) -- good enough to watch, never to drive.
    const calOf = (n) => (cal && cal.joints && cal.joints[n] && isCount(cal.joints[n].zero_count)
      ? { zero_count: cal.joints[n].zero_count,
          direction: isDir(cal.joints[n].direction) ? cal.joints[n].direction : model.servos[n].direction }
      : model.servos[n]);
    const toRad = (n, count) => (calOf(n).direction * (count - calOf(n).zero_count)) * per;
    const toCount = (n, rad) => clamp(Math.round(calOf(n).zero_count + (calOf(n).direction * rad) / per),
                                      0, model.counts_per_turn - 1);
    const saveCal = () => { try { localStorage.setItem(CAL_KEY, JSON.stringify(cal)); } catch (e) { /* off */ } };
    // Saved calibrations, by name, for this profile: one arm on two mounts,
    // or two arms, each keep their own. `cal` is the one in use (kept under
    // CAL_KEY as before); cal.name says which saved one it came from, and
    // cal.dirty that it changed since. The profile's own is not stored
    // here: it is offered from the profile itself.
    const LIB_KEY = `3vn-lab:calibrations:${model.profile}`;
    let library = {};
    try { library = JSON.parse(localStorage.getItem(LIB_KEY) || '{}') || {}; } catch (e) { library = {}; }
    const checkedCal = (c) => !!(c && c.joints && named.every((n) => c.joints[n] &&
      isCount(c.joints[n].zero_count) && isDir(c.joints[n].direction)));
    for (const k of Object.keys(library)) if (!checkedCal(library[k])) delete library[k];
    const saveLibrary = () => { try { localStorage.setItem(LIB_KEY, JSON.stringify(library)); } catch (e) { /* off */ } };
    const copyCal = (c) => JSON.parse(JSON.stringify(c));
    // A change to the calibration in use: it no longer matches what it was loaded from.
    const calChanged = () => { if (cal) cal.dirty = true; };
    // The profile's own numbers, when its `calibration:` block says they
    // were measured on an arm (make find-zero, or this panel, written
    // into the profile). Then they are offered as a calibration, on a
    // press -- never taken silently: which numbers drive the arm is the
    // person's choice, and this browser may have measured another arm.
    // Checked as strictly as storage is: a measured label on numbers a
    // servo cannot have is not a calibration.
    const profileCal = model.calibration && model.calibration.provenance === 'measured' &&
      named.every((n) => isCount(model.servos[n].zero_count) && isDir(model.servos[n].direction))
      ? model.calibration : null;
    // Joints whose numbers in this browser differ from the profile's.
    const unlikeProfile = () => (profileCal && cal && cal.joints
      ? named.filter((n) => !cal.joints[n] || cal.joints[n].zero_count !== model.servos[n].zero_count ||
          cal.joints[n].direction !== model.servos[n].direction)
      : []);
    // Where a joint can really be sent: inside the URDF's limits AND inside
    // the one turn its servo's encoder counts. A zero recorded far from
    // mid-travel leaves less than the URDF's range on one side; a goal past
    // the encoder's end is clamped there by toCount while `sent` went on,
    // and the gap read as a blocked joint and held the arm. EDGE counts are
    // kept clear of the ends, where a reading can wrap to the other end.
    const EDGE = 16;
    // Arming or armed: the calibration and the gate's inputs stay as they
    // were when the Arm press was approved.
    const busy = () => armed || arming;
    // Joints the calibration in use reads outside where they may be sent.
    // Arming starts from where the arm is, clamped into its limits, so a
    // joint read outside them would be driven to the limit at once, faster
    // than the speed cap: what numbers from another arm (a horn a tooth round) or a
    // wrong zero look like. REACH_SLACK covers a jaw squeezed a little past
    // closed, which upstream's -10 degrees of slack allows for.
    const REACH_SLACK = 0.05;   // rad
    const outOfReach = () => named.filter((n) => {
      const c = lastCounts[model.servos[n].id];
      if (!Number.isFinite(c)) return false;
      const [lo, hi] = reach(n);
      const q = toRad(n, c);
      return q < lo - REACH_SLACK || q > hi + REACH_SLACK;
    });
    function reach(n) {
      const a = toRad(n, EDGE);
      const b = toRad(n, model.counts_per_turn - 1 - EDGE);
      return [Math.max(J[n].lower, Math.min(a, b)), Math.min(J[n].upper, Math.max(a, b))];
    }

    const supported = 'serial' in navigator && window.isSecureContext;
    armBody.innerHTML =
      `<p class="arm-state" id="arm-state" role="status"></p>` +
      (supported ? '' : '<p class="sub">This browser has no Web Serial: it needs Chrome or Edge on a ' +
        'computer, over HTTPS or on localhost. Everything else on this page works without it.</p>') +
      `<div class="arm-buttons"><button class="chip" id="arm-connect"${supported ? '' : ' disabled'}>Connect…</button>` +
      '<button class="chip" id="arm-disconnect" hidden>Disconnect</button></div>' +
      '<p class="sub arm-health" id="arm-health"></p>' +
      '<div class="arm-scroll"><table class="arm-table"><thead><tr><th>joint</th><th>id</th><th>count</th><th>rad</th>' +
      '<th title="Share of the servo\'s full torque">load</th><th>°C</th>' +
      '<th title="The servo\'s position gain: how hard it pushes back for each count off its goal">P</th>' +
      '<th title="Degrees from the goal sent, while armed: read it once the arm has stopped">off°</th>' +
      '<th>zero</th><th>dir</th></tr></thead><tbody>' +
      named.map((n) => `<tr data-arm="${escHTML(n)}"><td>${escHTML(n)}</td><td>${model.servos[n].id}</td>` +
        '<td class="c">–</td><td class="r">–</td><td class="l">–</td><td class="t">–</td>' +
        '<td class="p">–</td><td class="o">–</td><td class="z"></td>' +
        `<td><button class="tiny" data-dir="${escHTML(n)}" disabled title="Check which way is positive">±?</button></td></tr>`).join('') +
      '</tbody></table></div>' +
      '<p class="arm-step">1 · Calibration</p>' +
      '<p class="sub">Which numbers turn servo counts into joint angles. Pick a saved one, or measure ' +
      'a new one below and save it under a name.</p>' +
      '<div class="arm-buttons"><label class="sub">In use <select id="arm-cal-pick" aria-label="Calibration in use"></select></label>' +
      '<button class="chip" id="arm-cal-delete" disabled>Delete</button></div>' +
      '<div class="arm-buttons"><input id="arm-cal-name" class="arm-name" aria-label="Name to save the calibration as" ' +
      'autocomplete="off" spellcheck="false" placeholder="name, e.g. arm 1 on the clamp" maxlength="40">' +
      '<button class="chip" id="arm-cal-save" disabled>Save</button>' +
      '<button class="chip" id="arm-cal-copy" disabled>Copy for the profile</button></div>' +
      '<p class="sub" id="arm-cal"></p>' +
      '<p class="arm-step">Measure a calibration, with the arm limp</p>' +
      '<p class="sub">Hold the arm in the zero pose -- the sim at <b>home</b>, jaw closed: upper arm ' +
      'vertical, forearm and wrist level -- and press <b>Record zero</b>. Then, for each joint, press its ' +
      '<b>±?</b> and move that joint by hand a little the way its ring\'s arrow points (turn on ' +
      '<b>Frames</b> to see the arrows): the page reads which way the count went.</p>' +
      '<div class="arm-buttons"><button class="chip" id="arm-zero" disabled>Record zero</button>' +
      '<button class="chip" id="arm-forget" disabled>Start over</button>' +
      '</div>' +
      '<details><summary>For the profile</summary><p class="sub">Measured numbers belong in the ' +
      'profile, never in code: these lines replace the <code>joints:</code> block\'s.</p>' +
      '<pre class="code" id="arm-yaml"></pre></details>' +
      '<p class="arm-step">2 · Drive</p>' +
      '<p class="sub">The arm then follows the sim, at most the speed below a joint, inside the URDF\'s limits. ' +
      'Nothing here stops it hitting the bench, or you. Clear the space around it, keep a hand on the ' +
      'power switch, then turn the arm on. Esc, leaving the tab, or a fault turns it off and holds.</p>' +
      '<div class="arm-buttons"><button class="arm-switch" id="arm-arm" role="switch" aria-checked="false" disabled>' +
      '<span class="knob"></span><span class="arm-switch-text">Arm off</span></button>' +
      '<label class="sub">Speed <select id="arm-speed" aria-label="Fastest a joint moves">' +
      SPEEDS.map((v) => `<option value="${v}">${v.toFixed(1)} rad/s</option>`).join('') +
      '</select></label>' +
      '</div>' +
      '<p class="sub" id="arm-why"></p>' +
      '<div class="arm-buttons"><button class="chip" id="arm-release" disabled>Release torque</button></div>' +
      (gainJoints.length
        ? '<p class="arm-step">3 · The servos\' gain</p>' +
          '<p class="sub">P is how hard a servo pushes back for each count it is off its goal. The profile sets ' +
          `P ${profileP.join('/')} on ${gainJoints.map(escHTML).join(' and ')}, and arming writes it, until ` +
          `power-off. LeRobot's setup leaves ${LEROBOT_P}. Armed, send the sim to <b>ready</b>, then ` +
          '<b>raised</b>; once the arm stops, read <b>off°</b> and <b>load</b>. Switch P, and do it again.</p>' +
          '<div class="arm-buttons">' +
          `<button class="chip" id="arm-p-low" disabled>P ${LEROBOT_P} (LeRobot's)</button>` +
          `<button class="chip" id="arm-p-profile" disabled>P ${profileP.join('/')} (the profile's)</button></div>` +
          '<p class="sub" id="arm-gain"></p>'
        : '') +
      (otherJoints.length
        ? '<p class="sub">The profile leaves ' + otherJoints.map(escHTML).join(', ') + ' at the servos\' own P. ' +
          'Driving faster, 32 keeps them closer to their goals: watch <b>load</b> and <b>°C</b>, and go back if a joint buzzes.</p>' +
          '<div class="arm-buttons"><label class="sub">P on ' + otherJoints.map(escHTML).join(', ') +
          ' <select id="arm-p-other" aria-label="Position gain on the joints the profile leaves alone">' +
          '<option value="">as the servos are</option>' +
          P_CHOICES.map((v) => `<option value="${v}">${v}${v === LEROBOT_P ? ' (LeRobot\'s)' : ' (factory)'}</option>`).join('') +
          '</select></label></div>'
        : '') +
      '<p class="sub">Recording episodes is in the Record panel (the tool bar\'s Dataset).</p>';
    const live = document.createElement('div');
    live.className = 'arm-live';
    live.hidden = true;
    live.textContent = 'REAL ARM FOLLOWING · Esc holds';
    host.appendChild(live);

    // Looked up inside the panel, never the whole document: an element
    // elsewhere on the page (lesson prose is markdown, which can carry
    // HTML) with the same id would otherwise be found first, and the
    // Arm switch is the safety gate.
    const el = (id) => armBody.querySelector(`#${id}`);
    function show(text) { el('arm-state').textContent = text; }
    // The gate, as one test. paint() uses it to enable the Arm button and
    // the click handler checks it again, so the button's disabled
    // attribute is a display of the gate, not the gate itself.
    const mayArm = () => !!(bus && !armed && !arming && measured() && !watching &&
      ids.every((id) => Number.isFinite(lastCounts[id])) && !outOfReach().length);
    // What still stands between the reader and the Arm button, in the
    // order they will meet it: the same tests as mayArm(), said in words.
    function armLock() {
      if (!bus) return 'connect first';
      const zeroless = named.filter((n) => !(cal && cal.joints && cal.joints[n] && isCount(cal.joints[n].zero_count)));
      if (zeroless.length) return 'pick a calibration, or measure one (step 1)';
      const dirless = named.filter((n) => !isDir(cal.joints[n].direction));
      if (dirless.length) return `check the direction (±?) of ${dirless.join(', ')}`;
      if (watching) return `finish the direction check of ${watching.name}: move it, or Forget`;
      if (!ids.every((id) => Number.isFinite(lastCounts[id]))) return 'a servo is silent';
      const out = outOfReach();
      if (out.length) {
        return `with this calibration ${out.join(', ')} ${out.length > 1 ? 'read' : 'reads'} outside ` +
          'its limits: the first goal would snap it there. Check the calibration is this arm\'s';
      }
      return 'wait';
    }
    // The calibration menu: what is in use, and what could be.
    const today = () => new Date().toISOString().slice(0, 10);
    const calChoice = () => (!cal ? 'none'
      : cal.dirty || (!cal.name && cal.source !== 'profile') ? 'current'
        : cal.source === 'profile' && !cal.name ? 'profile' : `lib:${cal.name}`);
    function paintCalPick() {
      const pick = el('arm-cal-pick');
      const names = Object.keys(library).sort((a, b) => a.localeCompare(b));
      const opt = (v, text) => `<option value="${escHTML(v)}">${escHTML(text)}</option>`;
      const choice = calChoice();
      const html = [
        choice === 'none' ? opt('none', profileCal ? 'None: watch only' : 'None: the profile\'s assumed numbers, watch only') : '',
        choice === 'current' ? opt('current', cal.name ? `${cal.name} (changed, not saved)`
          : measured() ? `Measured here ${cal.measured || ''} (not saved)` : 'Being measured…') : '',
        profileCal ? opt('profile', `The profile's (measured ${profileCal.date})`) : '',
        ...names.map((n) => opt(`lib:${n}`, `${n} (saved ${library[n].saved || library[n].measured || ''})`)),
      ].join('');
      if (pick.dataset.html !== html) { pick.innerHTML = html; pick.dataset.html = html; }
      pick.value = choice;
      pick.disabled = busy() || !!watching;
      pick.title = busy() ? 'Not while the arm is on' : watching ? 'Finish the direction check first' : '';
      const del = el('arm-cal-delete');
      del.disabled = busy() || !choice.startsWith('lib:');
      del.title = choice.startsWith('lib:') ? `Delete the saved ${choice.slice(4)}` : 'Pick a saved calibration to delete it';
      const nameBox = el('arm-cal-name');
      if (document.activeElement !== nameBox && !nameBox.value && cal && cal.name) nameBox.value = cal.name;
      const save = el('arm-cal-save');
      const wanted = nameBox.value.trim();
      const unchanged = !!cal && wanted === cal.name && !cal.dirty;
      save.disabled = busy() || !measured() || !wanted || unchanged;
      save.title = busy() ? 'Not while the arm is on' : !measured() ? 'Measure every joint\'s zero and direction first'
        : !wanted ? 'Type a name first' : unchanged ? 'Already saved'
          : library[wanted] && wanted !== cal.name ? `Replace the saved ${wanted}` : `Save as ${wanted}`;
      save.textContent = library[wanted] && wanted !== (cal && cal.name) ? 'Replace' : 'Save';
      el('arm-cal-copy').disabled = !measured();
      el('arm-cal-copy').title = measured() ? 'Copy the joints: block for so101_follower.yaml' : 'Nothing measured to copy';
    }
    function paint() {
      const connected = !!bus;
      el('arm-connect').hidden = connected;
      el('arm-disconnect').hidden = !connected;
      el('arm-zero').disabled = !connected || busy();
      el('arm-forget').disabled = !cal || busy();
      el('arm-forget').title = busy() ? 'Not while the arm is on' : !cal ? 'Nothing measured yet' : 'Clear the numbers being measured';
      el('arm-zero').title = !connected ? 'Connect first' : busy() ? 'Not while the arm is on' : 'Take every joint\'s count now as its zero';
      paintCalPick();
      // The switch: on while armed (or arming), and only turned on when
      // the gate passes. Off is always allowed.
      const sw = el('arm-arm');
      const on = armed || arming;
      sw.setAttribute('aria-checked', String(on));
      sw.disabled = !on && !mayArm();
      $('.arm-switch-text', sw).textContent = arming ? 'Arming…' : armed ? 'Arm on' : 'Arm off';
      sw.title = on ? 'Turn off: the arm holds where it is, torque on (Esc does the same)' : mayArm() ? 'Turn on: the arm follows the sim' : `Locked: ${armLock()}`;
      el('arm-why').textContent = on || mayArm() ? '' : `Arm is locked: ${armLock()}.`;
      paintRec();
      if (gainJoints.length) {
        const off = !connected || arming || gainBusy || !R;
        const pWhy = !connected ? 'connect first' : arming ? 'arming' : gainBusy ? 'writing a gain' : !R ? 'connecting' : '';
        gate(el('arm-p-low'), pWhy, `P ${LEROBOT_P} on ${gainJoints.join(' and ')}, until power-off`);
        gate(el('arm-p-profile'), pWhy, `P ${profileP.join('/')} on ${gainJoints.join(' and ')}, until power-off`);
      }
      if (otherJoints.length) {
        // Not while recording: an episode keeps one P, saved in its episode.json.
        const pick = el('arm-p-other');
        gate(pick, !connected ? 'connect first' : arming ? 'arming' : gainBusy ? 'writing a gain' : !R ? 'connecting'
          : rec ? 'recording: an episode keeps one P' : '', 'Position gain on these joints, until power-off or disconnect');
        if (!gainBusy) pick.value = otherP === null ? '' : String(otherP);
      }
      if (gainJoints.length) {
        const now = gainJoints.map((n) => `${n} ${Number.isInteger(gains[n]) ? gains[n] : '?'}`).join(', ');
        el('arm-gain').textContent = connected ? `P now: ${now}.` : '';
      }
      gate(el('arm-release'), !connected ? 'connect first' : armed ? 'turn the arm off first: limp, it falls' : '',
        'Torque off: the arm goes limp and falls, so support it');
      el('arm-release').textContent = releaseAsk > performance.now() ? 'The arm will fall: press again' : 'Release torque';
      for (const b of $$('[data-dir]', armBody)) {
        b.disabled = !connected || busy() || !(cal && cal.joints);
        // Say why it is locked: a greyed button with no reason reads as broken.
        b.title = !connected ? 'Connect first' : busy() ? 'Not while armed'
          : !(cal && cal.joints) ? 'Record zero first (step 1, below): then this unlocks'
            : 'Check which way is positive';
      }
      for (const n of named) {
        const row = $(`tr[data-arm="${n}"]`, armBody);
        const c = lastCounts[model.servos[n].id];
        $('.c', row).textContent = c === null || c === undefined ? (connected ? 'silent' : '–') : String(c);
        $('.r', row).textContent = Number.isFinite(c) ? fmt(toRad(n, c), 2) : '–';
        const st = connected && lastStates[model.servos[n].id];
        $('.l', row).textContent = st ? `${Math.round(Math.abs(st.load) * 100)}%` : '–';
        $('.t', row).textContent = st ? String(st.celsius) : '–';
        $('.p', row).textContent = connected && Number.isInteger(gains[n]) ? String(gains[n]) : '–';
        $('.o', row).textContent = armed && sent && Number.isFinite(c) ? fmt((toRad(n, c) - sent[n]) * 180 / Math.PI, 1) : '–';
        $('.l', row).classList.toggle('warn', !!st && Number.isFinite(W.load) && Math.abs(st.load) > 0.7 * W.load);
        $('.t', row).classList.toggle('warn', !!st && Number.isFinite(W.temperature_c) && st.celsius > W.temperature_c - 10);
        $('.c', row).title = st && st.error ? `the servo flags error bits 0x${st.error.toString(16)}` : '';
        const j = cal && cal.joints && cal.joints[n];
        $('.z', row).textContent = j && Number.isFinite(j.zero_count) ? String(j.zero_count) : '';
        const b = $('[data-dir]', row);
        b.textContent = watching && watching.name === n ? 'move it…'
          : j && (j.direction === 1 || j.direction === -1) ? (j.direction > 0 ? '+1' : '−1') : '±?';
      }
      const differ = unlikeProfile();
      el('arm-cal').textContent = (measured()
        ? (cal.source === 'profile'
          ? `The profile's calibration, measured ${cal.measured || ''}. Check it: at home, every rad reads about 0.`
          : cal.source === 'profile-edited'
            ? `The profile's calibration, measured ${cal.measured || ''}, with directions re-checked here ${cal.edited || ''}: not saved.`
            : cal.name && !cal.dirty ? `${cal.name}, measured ${cal.measured || ''}.`
              : `Measured here ${cal.measured || ''}, not saved: name it and press Save to keep it.`)
        : cal ? 'Being measured: every joint needs its zero and its direction.'
          : profileCal
            ? `No calibration in use: the page will not drive the arm. Pick the profile's (measured ${profileCal.date}) ` +
              'or a saved one, or Record zero to measure.'
            : 'The profile\'s calibration is labelled assumed: the sim can follow the arm, but the page will not drive it. ' +
              'Start with Record zero: the ±? buttons unlock after it.') +
        (measured() && differ.length && cal.source !== 'profile'
          ? ` Unlike the profile's (measured ${profileCal.date}) for ${differ.length === named.length ? 'every joint' : differ.join(', ')}: hover for the numbers.`
          : '');
      el('arm-cal').title = measured() && differ.length ? differ.map((n) => {
        const here = cal.joints[n] || {};
        const there = model.servos[n];
        const sign = (d) => (d > 0 ? '+1' : d < 0 ? '−1' : '?');
        return `${n}: ${here.zero_count} ${sign(here.direction)} here, ${there.zero_count} ${sign(there.direction)} in the profile`;
      }).join('\n') : '';
      el('arm-yaml').textContent = named.map((n) => {
        const s = calOf(n);
        return `  ${(n + ':').padEnd(15)}{servo: ${model.servo.toLowerCase()}, id: ${model.servos[n].id}, ` +
               `zero_count: ${s.zero_count}, direction: ${s.direction}` +
               ['torque_limit', 'p_gain'].filter((k) => k in model.servos[n])
                 .map((k) => `, ${k}: ${model.servos[n][k]}`).join('') + '}';
      }).join('\n');
      live.hidden = !armed;
      const v = lowest(lastStates);
      const hot = hottest(lastStates);
      el('arm-health').textContent = !connected || !Number.isFinite(v) ? '' :
        `Supply ${v.toFixed(1)} V` + (armed && supplyAtArm ? ` (${supplyAtArm.toFixed(1)} V at arming)` : '') +
        (hot ? ` · hottest ${nameOf(hot.id)}, ${hot.celsius} °C` : '') +
        (gripping ? ` · gripping, squeeze ${squeeze.toFixed(2)} rad` : '');
    }

    // The sim takes the arm's pose: read-only, connected and not armed.
    function mirror() {
      dbgDrop();   // the arm in your hand is moving this one
      for (const n of named) {
        const c = lastCounts[model.servos[n].id];
        if (!Number.isFinite(c)) continue;
        const q = clamp(toRad(n, c), J[n].lower, J[n].upper);
        J[n].q = q;
        if (n === GRIP) gripTarget = q; else target[n] = q;
      }
      ctl.arm = ctl.gripper = null;
      player = null;
      cue = null;
      pose();
      dirty = true;
      movedSinceTick = true;
    }

    // P to each joint in `want`, {joint: P}, with its EEPROM lock shut (a
    // gain written with it open would outlive a power cycle), read back.
    // Null, or why not.
    async function setGains(want) {
      // Every lock first, so a refusal leaves every gain as it was.
      for (const n of Object.keys(want)) {
        const id = model.servos[n].id;
        const lock = await bus.readValue(id, R.lock);
        const was = await bus.readValue(id, R.pGain);
        if (lock === null || was === null) return `${n} did not answer a read of its gain`;
        if (lock !== 1) {
          return `${n}'s EEPROM lock is open (register 55 reads ${lock}): a gain written now would stay ` +
                 'after power-off. Power the arm off and on, then try again';
        }
        gains[n] = was;
      }
      for (const [n, p] of Object.entries(want)) {
        const id = model.servos[n].id;
        const was = gains[n];
        if (was === p) continue;
        if (!(await bus.setValue(id, R.pGain, p))) return `${n} did not take P ${p}`;
        gains[n] = p;
        say(`real ${n}: P ${was} → ${p}, until power-off`);
      }
      return null;
    }
    // Every joint's torque limit, the profile's or full: RAM, so a range
    // test that stopped part way, or a jaw left at full squeeze, is put
    // right every arming.
    async function setTorqueLimits() {
      for (const n of named) {
        const want = Number.isInteger(model.servos[n].torque_limit) ? model.servos[n].torque_limit : 1000;
        if (!(await bus.setValue(model.servos[n].id, R.torqueLimit, want, 2))) {
          return `${n} did not take a torque limit of ${want}`;
        }
      }
      return null;
    }
    // P on the pan and wrist joints, chosen in the Drive step: RAM only, as
    // every gain here, and put back as the servos held it on disconnect.
    async function chooseOtherP(p) {
      if (!bus || !R || arming || gainBusy || rec) return;
      gainBusy = true;
      paint();
      try {
        const want = Object.fromEntries(otherJoints.map((n) =>
          [n, p === null ? connectGains[n] : p]).filter(([, v]) => Number.isInteger(v)));
        const why = await setGains(want);
        if (!why) otherP = p;
        show(why ? `P not changed: ${why}.`
          : p === null ? `P on ${otherJoints.join(', ')} back to what the servos held.`
            : `P ${p} on ${otherJoints.join(', ')}, until power-off or disconnect.`);
      } catch (e) {
        show(`P not changed: ${e.message || e}.`);
      } finally {
        gainBusy = false;
        paint();
      }
    }
    if (otherJoints.length) {
      el('arm-p-other').addEventListener('change', (e) =>
        chooseOtherP(e.target.value === '' ? null : Number(e.target.value)));
    }
    // The learner's P back to the profile's, if they changed it, and the
    // pan and wrist joints' back to what the servos held.
    async function gainsBack() {
      if (bus && R && otherP !== null) {
        otherP = null;
        try {
          const why = await setGains(Object.fromEntries(otherJoints.map((n) => [n, connectGains[n]])
            .filter(([, v]) => Number.isInteger(v))));
          if (why) say(`real arm: pan and wrist gain not put back: ${why}`);
        } catch (e) { /* the bus is going: power-off puts the servo's own back */ }
      }
      if (!bus || !R || !learnerP) return;
      learnerP = false;
      try {
        const why = await setGains(profileGains());
        if (why) say(`real arm: the profile's gain not put back: ${why}`);
      } catch (e) { /* the bus is going: power-off puts the servo's own back */ }
    }
    async function chooseP(low) {
      if (!bus || !R || arming || gainBusy) return;
      gainBusy = true;
      paint();
      try {
        const want = low ? Object.fromEntries(gainJoints.map((n) => [n, LEROBOT_P])) : profileGains();
        const why = await setGains(want);
        learnerP = low;
        show(why ? `P not changed: ${why}.`
          : `P ${low ? LEROBOT_P : profileP.join('/')} on ${gainJoints.join(' and ')}, until power-off` +
            (armed ? '. Read off° once the arm has stopped.' : '.'));
      } catch (e) {
        show(`P not changed: ${e.message || e}.`);
      } finally {
        gainBusy = false;
        paint();
      }
    }
    if (gainJoints.length) {
      el('arm-p-low').addEventListener('click', () => chooseP(true));
      el('arm-p-profile').addEventListener('click', () => chooseP(false));
    }

    // ---------------- step 4: episodes for training
    // Sampled 30 times a second while armed: each servo's present position
    // and the goal this page last sent it, in servo counts (import turns
    // them into the profile's degrees, as the terminal recorder does), and
    // a 320 x 240 picture from each camera, stretched from 640 x 480 as
    // policy_arm.py's are. Written when the episode stops, episode.json
    // last, so a folder without it is a half-written one.
    const recBody = $('#record-body');
    if (recBody) recBody.innerHTML =
            '<p class="sub">One recorder for the sim and the real arm: Record in the tool bar, the button below and ✕ on the controller all start and stop it. Unarmed, it keeps the sim\'s motion in this page (Replay; the Inspector\'s Dataset view). Armed, drive the arm with a controller (or the keys). Each episode saves what the cameras ' +
      'saw, where every joint was and where it was told to go, 30 times a second, into the folder you choose: ' +
      'choose <code>datasets/policy/incoming</code>. Then <code>make policy-import NAME=…</code> makes the ' +
      'training dataset. Put the pieces somewhere new each time, and keep your hands out of the picture. ' +
      'Circle on the controller holds the arm.</p>' +
      ('showDirectoryPicker' in window ? '' : '<p class="sub">This browser cannot write to a folder: it needs Chrome or Edge.</p>') +
      '<div class="arm-buttons"><button class="chip" id="rec-folder">Choose folder…</button>' +
      '<span class="sub" id="rec-where"></span></div>' +
      '<div class="arm-buttons rec-fields"><label class="sub">Dataset <input id="rec-name" value="teleop" list="rec-names" ' +
      'spellcheck="false" autocomplete="off" maxlength="48"></label><datalist id="rec-names"></datalist>' +
      '<label class="sub">Task <input id="rec-task" placeholder="move the blocks from the left to the right" ' +
      'autocomplete="off" maxlength="120"></label></div>' +
      '<div class="arm-buttons rec-fields"><label class="sub">Front <select id="rec-front"></select></label>' +
      '<label class="sub">Wrist <select id="rec-wrist"><option value="">none</option></select></label>' +
      '<button class="chip" id="rec-cams">Start cameras</button>' +
      '<button class="chip" id="rec-cams-off" hidden>Stop cameras</button></div>' +
      '<div class="rec-views"><video id="rec-front-view" muted playsinline hidden title="front"></video>' +
      '<video id="rec-wrist-view" muted playsinline hidden title="wrist"></video></div>' +
      '<div class="arm-buttons"><button class="chip" id="rec-go" disabled>Record (✕)</button>' +
      '<button class="chip" id="rec-drop" disabled>Throw the last away</button></div>' +
      '<p class="sub" id="rec-state" role="status"></p>' +
      '<p class="arm-step">Episodes</p>' +
      '<p class="sub" id="ds-note">Choose the folder above to see the episodes in it, from any session.</p>' +
      '<div class="ds-list" id="ds-list" role="list"></div>' +
      '<div class="ds-view" id="ds-view" hidden>' +
      '<p class="sub" id="ds-title"></p>' +
      '<div class="rec-views"><figure><img id="ds-front" alt="front camera"><figcaption>front</figcaption></figure>' +
      '<figure id="ds-wrist-fig"><img id="ds-wrist" alt="wrist camera"><figcaption>wrist</figcaption></figure></div>' +
      '<input type="range" id="ds-frame" min="0" max="0" value="0" aria-label="Frame">' +
      '<div class="arm-buttons"><button class="chip" id="ds-play">Play</button>' +
      '<button class="chip" id="ds-replay">Replay on the sim</button>' +
      '<button class="chip" id="ds-delete">Throw away…</button>' +
      '<button class="chip" id="ds-close">Close</button></div>' +
      '<pre class="code ds-row" id="ds-row"></pre></div>';
    const rel = (id) => recBody.querySelector(`#${id}`);
    function recShow(text) { rel('rec-state').textContent = text; say(text.toLowerCase()); }
    const REC = { fps: 30, width: 320, height: 240, seconds: 180, movedDeg: 5 };
    let recDir = null;
    const recCams = {};              // camera -> {stream, video, canvas}
    let rec = null;                  // the episode being recorded
    let recSaving = false;
    let recLast = null;              // {parent, name}: the last episode written
    let recKept = 0;
    let lastGoals = null;            // counts sent this cycle, by servo id
    const recName = () => rel('rec-name').value.trim().toLowerCase().replace(/[^a-z0-9-]+/g, '-').replace(/^-+|-+$/g, '');
    const recTask = () => rel('rec-task').value.trim();
    const stampNow = () => new Date().toISOString().replace(/[-:]/g, '').replace('T', '-').slice(0, 15);
    function paintRec() {
      const go = rel('rec-go');
      go.textContent = recording ? 'Stop (✕)' : recSaving ? 'Saving…' : armed ? 'Record an episode (✕)' : 'Record the sim (✕)';
      // The same reasons recStart() refuses with, shown before the press.
      const why = recording ? '' : recSaving ? 'still saving the last episode' : !armed ? ''
        : !recDir ? (recDirAsk ? `reopen ${recDirAsk.name} first` : 'choose a folder first')
          : !recCams.front ? 'start the cameras first' : !recName() ? 'name the dataset' : !recTask() ? 'say what the episodes do, in Task' : '';
      go.disabled = recSaving || !!why;
      go.title = recording ? 'Stop: the episode is saved' : why ? `Locked: ${why}` : !armed ? 'Unarmed: the sim\'s motion, kept in this page'
        : 'Record an episode: cameras, joints and goals';
      rel('rec-folder').textContent = recDirAsk && !recDir ? `Reopen ${recDirAsk.name}` : recDir ? 'Change folder…' : 'Choose folder…';
      const busyRec = rec ? 'recording' : recSaving ? 'saving the last episode' : '';
      gate(rel('rec-folder'), busyRec, 'Where episodes are written, and read from');
      gate(rel('rec-name'), busyRec, 'The dataset: a folder of episodes. Pick one to see its episodes below');
      gate(rel('rec-task'), busyRec, 'What the episodes show the arm doing: training reads it');
      rel('rec-drop').title = !recLast ? 'No episode saved this session' : rec || recSaving ? 'Not while recording or saving' : `Delete ${recLast.name}`;
      paintEpisodes();
      paintViewer();
      rel('rec-drop').disabled = !recLast || !!rec || recSaving;
      const camsOn = !!recCams.front;
      rel('rec-cams').textContent = camsOn ? 'Restart cameras' : 'Start cameras';
      rel('rec-cams-off').hidden = !camsOn;
      for (const id of ['rec-cams', 'rec-cams-off', 'rec-front', 'rec-wrist']) gate(rel(id), busyRec ? `${busyRec}: an episode keeps its cameras` : '');
      // An episode is recorded at one speed: it is in its episode.json.
      gate(el('arm-speed'), rec ? 'recording: an episode keeps one speed' : '', 'Fastest a joint moves; back to 0.5 after any hold');
      rel('rec-where').textContent = recDir ? `writing to ${recDir.name}/${recName() || '…'}` : '';
      if (rec) {
        const t = (performance.now() - rec.start) / 1000;
        rel('rec-state').textContent = `Recording episode: ${t.toFixed(1)} s, ${rec.rows.length} samples. ` +
          'Cross or Stop ends it; Circle or Esc holds the arm and throws it away.';
      } else if (!recSaving && !rel('rec-state').textContent) {
        rel('rec-state').textContent = recKept ? `${recKept} episode(s) saved this session.` : '';
      }
    }
    async function writeFile(dir, name, data) {
      const handle = await dir.getFileHandle(name, { create: true });
      const out = await handle.createWritable();
      await out.write(data);
      await out.close();
    }
    async function listCams() {
      const all = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput');
      for (const [id, none] of [['rec-front', false], ['rec-wrist', true]]) {
        const pick = rel(id);
        const was = pick.value;
        pick.innerHTML = (none ? '<option value="">none</option>' : '') + all.map((d, k) =>
          `<option value="${escHTML(d.deviceId)}">${escHTML(d.label || `camera ${k + 1}`)}</option>`).join('');
        const saved = localStorage.getItem(`lab.${id}`);
        const has = (v) => v !== null && [...pick.options].some((o) => o.value === v);
        if (has(was) && was) pick.value = was;
        else if (has(saved)) pick.value = saved;
      }
      // Two named cameras and no wrist chosen yet: the wrist is the other one.
      const front = rel('rec-front'), wrist = rel('rec-wrist');
      if (!wrist.value && localStorage.getItem('lab.rec-wrist') === null && all.length === 2 && all.every((d) => d.label)) {
        wrist.value = all.find((d) => d.deviceId !== front.value).deviceId;
      }
    }
    function stopCams(why) {
      for (const c of Object.values(recCams)) for (const t of c.stream.getTracks()) t.stop();
      for (const k of Object.keys(recCams)) delete recCams[k];
      for (const cam of ['front', 'wrist']) { const v = rel(`rec-${cam}-view`); v.srcObject = null; v.hidden = true; }
      if (why) recShow(why);
      paint();
    }
    async function startCams() {
      if (rec) return;               // a running episode keeps its cameras
      stopCams();
      const want = { front: rel('rec-front').value, wrist: rel('rec-wrist').value };
      try {
        for (const cam of ['front', 'wrist']) {
          if (cam === 'wrist' && (!want.wrist || want.wrist === want.front)) continue;
          const stream = await navigator.mediaDevices.getUserMedia({
            audio: false,
            video: { ...(want[cam] ? { deviceId: { exact: want[cam] } } : {}), width: { ideal: 640 }, height: { ideal: 480 } },
          });
          const video = rel(`rec-${cam}-view`);
          video.srcObject = stream;
          video.hidden = false;
          await video.play().catch(() => {});
          const canvas = document.createElement('canvas');
          canvas.width = REC.width;
          canvas.height = REC.height;
          recCams[cam] = { stream, video, canvas, ctx: canvas.getContext('2d') };
          const track = stream.getVideoTracks()[0];
          if (track) track.addEventListener('ended', () => {
            if (recCams[cam] && recCams[cam].stream === stream) stopCams(`The ${cam} camera went away (unplugged?). Start the cameras again.`);
          });
        }
        rel('rec-wrist-view').hidden = !recCams.wrist;
        await listCams();
        const label = (cam) => recCams[cam].stream.getVideoTracks()[0].label || cam;
        const size = (cam) => { const t = recCams[cam].stream.getVideoTracks()[0].getSettings(); return `${t.width}x${t.height}`; };
        recShow(`Cameras on: front ${label('front')} (${size('front')})` +
             (recCams.wrist ? `, wrist ${label('wrist')} (${size('wrist')})`
               : want.wrist && want.wrist === want.front ? ', no wrist camera: it was the same as the front one' : ', no wrist camera') +
             '. A dataset keeps the cameras it starts with.');
      } catch (e) {
        stopCams();
        recShow(e && e.name === 'NotReadableError'
          ? 'A camera is there but would not start: another app or the Webcam panel may be holding it.'
          : `The cameras did not start: ${e.message || e}.`);
      }
      paint();
    }
    // Called by the shared recorder when it starts with the arm armed: a
    // reason not to record, or null and the real episode is running.
    function recStart() {
      if (rec || recSaving) return 'still saving the last episode';
      const why = !recDir ? 'choose a folder first' : !recCams.front ? 'start the cameras first'
        : !armed ? 'arm first: an episode is the arm driven' : !recName() ? 'name the dataset'
          : !recTask() ? 'say what the episodes do, in Task' : null;
      if (why) { recShow(`Not recording: ${why}.`); rumble(0.5, 0, 200); paint(); return why; }
      // start: when the episode began, for its times; t0: the schedule,
      // which moves on when a sample is late.
      rec = { start: performance.now(), t0: performance.now(), k: 0, rows: [], gaps: 0, timer: null,
              cams: Object.keys(recCams), frames: Object.fromEntries(Object.keys(recCams).map((c) => [c, []])),
              by: padIndex !== null ? 'controller' : 'keys', speed: armSpeed };
      rumble(0.2, 0.6, 120);
      say('recording an episode');
      recTick();
      return null;
    }
    // One picture from a camera as a JPEG Blob (null if none came). The
    // encoding runs in capture.js, a worker: on this thread, two cameras
    // at 30 a second took about a third of the real arm's cycles, and the
    // arm followed the controller in steps. Only the shrink to the
    // episode's size happens here, and createImageBitmap does that off
    // the thread too. A browser without OffscreenCanvas encodes here.
    let capture = null;
    const pending = new Map();
    let grabs = 0;
    function grab(cam) {
      const c = recCams[cam];
      if (typeof OffscreenCanvas === 'undefined' || typeof createImageBitmap === 'undefined') {
        c.ctx.drawImage(c.video, 0, 0, REC.width, REC.height);
        return new Promise((done) => c.canvas.toBlob(done, 'image/jpeg', 0.9));
      }
      if (!capture) {
        capture = new Worker(`./capture.js${V}`, { type: 'module' });
        capture.onmessage = ({ data }) => {
          const done = pending.get(data.n);
          pending.delete(data.n);
          if (done) done(data.blob || null);
        };
      }
      const n = grabs++;
      return new Promise((done) => {
        pending.set(n, done);
        createImageBitmap(c.video, { resizeWidth: REC.width, resizeHeight: REC.height, resizeQuality: 'medium' })
          .then((bitmap) => capture.postMessage({ cam, n, bitmap, width: REC.width, height: REC.height, quality: 0.9 }, [bitmap]))
          .catch(() => { pending.delete(n); done(null); });
      });
    }
    function recTick() {
      const r = rec;
      if (!r) return;
      if (!armed) { recEnd('the arm stopped following'); return; }
      const now = performance.now();
      const t = (now - r.start) / 1000;
      const state = ids.map((id) => lastCounts[id]);
      const goal = ids.map((id) => (lastGoals ? lastGoals[id] : undefined));
      if (state.every(Number.isFinite) && goal.every(Number.isFinite)) {
        r.rows.push([t, ...state, ...goal]);
        for (const cam of r.cams) r.frames[cam].push(grab(cam));
      } else {
        r.gaps += 1;
      }
      r.k += 1;
      if (t >= REC.seconds) { recEnd(); return; }
      // On a schedule, as the terminal recorder keeps one: late, the
      // schedule moves rather than bunching samples up.
      let next = r.t0 + (r.k * 1000) / REC.fps;
      if (next < now) { r.t0 += now - next; next = now; }
      r.timer = setTimeout(recTick, next - now);
    }
    async function recStop(failed) {
      const r = rec;
      if (!r) return;
      rec = null;
      clearTimeout(r.timer);
      const rows = r.rows;
      const seconds = rows.length > 1 ? rows[rows.length - 1][0] - rows[0][0] : 0;
      const degOf = (c) => (c * 360) / model.counts_per_turn;
      const moved = Math.max(0, ...named.map((n, k) => {
        const col = rows.map((row) => row[1 + k]);
        return col.length ? degOf(Math.max(...col) - Math.min(...col)) : 0;
      }));
      const drop = failed ? failed
        : rows.length < REC.fps ? 'under a second of it'
          : moved < REC.movedDeg ? `no joint moved ${REC.movedDeg}° (an empty episode teaches the model to stand still)` : null;
      if (drop) { recShow(`Episode thrown away: ${drop}.`); rumble(0.5, 0, 200); paint(); return; }
      recSaving = true;
      recShow(`Saving ${rows.length} samples…`);
      paint();
      try {
        const name = recName();
        const parent = await recDir.getDirectoryHandle(name, { create: true });
        const epName = `episode-${stampNow()}`;
        const ep = await parent.getDirectoryHandle(epName, { create: true });
        // One file per camera, the pictures one after another, and each
        // one's size in episode.json: Chrome checks every new file it
        // writes, and with a file per picture it saved 90 pictures a minute.
        const frameBytes = {};
        for (const cam of r.cams) {
          // A picture that did not come (the camera between frames) is
          // the one before it again, so every sample keeps a picture.
          const blobs = await Promise.all(r.frames[cam]);
          for (let k = 0; k < blobs.length; k++) if (!blobs[k]) blobs[k] = blobs[k - 1] || blobs.find(Boolean);
          if (!blobs.every(Boolean)) throw new Error(`no picture came from the ${cam} camera`);
          frameBytes[cam] = blobs.map((b) => b.size);
          await writeFile(ep, `${cam}.jpgs`, new Blob(blobs, { type: 'application/octet-stream' }));
        }
        const head = ['t', ...named.map((n) => `${n}.state`), ...named.map((n) => `${n}.goal`)].join(',');
        await writeFile(ep, 'samples.csv', [head, ...rows.map((row) =>
          [row[0].toFixed(4), ...row.slice(1)].join(','))].join('\n') + '\n');
        const rate = seconds > 0 ? (rows.length - 1) / seconds : 0;
        await writeFile(ep, 'episode.json', JSON.stringify({
          format: '3vn-teleop/2', profile: model.profile, task: recTask(), fps: REC.fps,
          width: REC.width, height: REC.height, joints: named, ids, cameras: r.cams,
          samples: rows.length, seconds: Number(seconds.toFixed(3)), gaps: r.gaps, frame_bytes: frameBytes,
          recorded: new Date().toISOString(), driven_by: r.by,
          // The fastest a goal could move while this was recorded, rad/s a joint.
          max_speed: r.speed,
          // The calibration the counts were recorded with: what turns them
          // back into angles (the Dataset panel's replay; import uses the profile's).
          calibration: { name: cal && cal.name ? cal.name : null, measured: cal ? cal.measured || null : null,
            joints: Object.fromEntries(named.map((n) => [n, { zero_count: calOf(n).zero_count, direction: calOf(n).direction }])) },
          columns: 't in seconds, then each joint\'s present position and the goal this page sent it, in servo counts',
          p_gain: Object.fromEntries(named.map((n) => [n, Number.isInteger(gains[n]) ? gains[n] : null])),
        }, null, 2) + '\n');
        recLast = { parent, name: epName };
        recKept += 1;
        listDatasets().catch(() => {});
        rumble(0.3, 0.3, 120);
        recShow(`Episode saved: ${rows.length} samples in ${seconds.toFixed(1)} s, ${name}/${epName}` +
             (rate < REC.fps * 0.9 ? ` (only ${rate.toFixed(0)} a second: worth throwing away)` : '') +
             `. ${recKept} this session.`);
      } catch (e) {
        recShow(`The episode was not saved: ${e.message || e}.`);
      } finally {
        recSaving = false;
        paint();
      }
    }
    rel('rec-folder').addEventListener('click', async () => {
      if (!('showDirectoryPicker' in window)) { recShow('This browser cannot write to a folder: use Chrome or Edge.'); return; }
      try {
        if (recDirAsk && (await recDirAsk.requestPermission({ mode: 'readwrite' })) === 'granted') {
          await useFolder(recDirAsk);
        } else {
          await useFolder(await window.showDirectoryPicker({ id: '3vn-teleop', mode: 'readwrite' }));
        }
        recShow(`Episodes go to ${recDir.name}/${recName() || '…'}.`);
      } catch (e) {
        if (!(e && e.name === 'AbortError')) recShow(`No folder: ${e.message || e}.`);
      }
      paint();
    });
    rel('rec-cams').addEventListener('click', startCams);
    rel('rec-cams-off').addEventListener('click', () => stopCams('Cameras off.'));
    for (const id of ['rec-front', 'rec-wrist']) rel(id).addEventListener('change', () => {
      localStorage.setItem(`lab.${id}`, rel(id).value);
      if (recCams.front) startCams();  // on already: switch to the new pick
    });
    window.addEventListener('pagehide', () => stopCams());
    rel('rec-name').addEventListener('input', () => { closeEpisode(); paint(); });
    rel('rec-task').addEventListener('input', paint);
    rel('rec-go').addEventListener('click', recToggle);
    rel('rec-drop').addEventListener('click', async () => {
      if (!recLast || rec || recSaving) return;
      try {
        await recLast.parent.removeEntry(recLast.name, { recursive: true });
        recShow(`Thrown away: ${recLast.name}.`);
        recKept -= 1;
        if (viewing && viewing.ep.name === recLast.name) closeEpisode();
        recLast = null;
        await listDatasets();
      } catch (e) {
        recShow(`Not thrown away: ${e.message || e}.`);
      }
      paint();
    });
    // ---------------- the folder, remembered, and the episodes in it
    // The folder's handle is kept in IndexedDB (a handle cannot go in
    // localStorage). On the next visit Chrome still asks once before the
    // page may use it again: the Choose button then says Reopen.
    const HANDLE_DB = '3vn-lab', HANDLE_STORE = 'handles', HANDLE_KEY = `rec-dir:${model.profile}`;
    function handleDB() {
      return new Promise((done, fail) => {
        const open = indexedDB.open(HANDLE_DB, 1);
        open.onupgradeneeded = () => open.result.createObjectStore(HANDLE_STORE);
        open.onsuccess = () => done(open.result);
        open.onerror = () => fail(open.error);
      });
    }
    async function handleKeep(handle) {
      const db = await handleDB();
      await new Promise((done) => { const t = db.transaction(HANDLE_STORE, 'readwrite'); t.objectStore(HANDLE_STORE).put(handle, HANDLE_KEY); t.oncomplete = done; t.onerror = done; });
    }
    async function handleGet() {
      const db = await handleDB();
      return new Promise((done) => { const r = db.transaction(HANDLE_STORE).objectStore(HANDLE_STORE).get(HANDLE_KEY); r.onsuccess = () => done(r.result || null); r.onerror = () => done(null); });
    }
    let recDirAsk = null;            // a remembered folder waiting for permission
    async function useFolder(handle) {
      recDir = handle;
      recDirAsk = null;
      handleKeep(handle).catch(() => {});
      await listDatasets();
      paint();
    }
    // Reopening needs only the stored handle, not the picker that made it.
    if (window.indexedDB) {
      handleGet().then(async (h) => {
        if (!h || recDir || typeof h.queryPermission !== 'function') return;
        if ((await h.queryPermission({ mode: 'readwrite' })) === 'granted') await useFolder(h);
        else { recDirAsk = h; paint(); }
      }).catch(() => {});
    }
    // Every dataset (a folder of episode-* folders) under the chosen folder.
    let datasets = {};               // name -> [{name, meta, dir}], newest first
    async function listDatasets() {
      datasets = {};
      if (!recDir) return;
      for await (const [name, h] of recDir.entries()) {
        if (h.kind !== 'directory') continue;
        const eps = [];
        for await (const [epName, ep] of h.entries()) {
          if (ep.kind !== 'directory' || !epName.startsWith('episode-')) continue;
          try {
            const meta = JSON.parse(await (await (await ep.getFileHandle('episode.json')).getFile()).text());
            eps.push({ name: epName, meta, dir: ep, parent: h });
          } catch (e) { eps.push({ name: epName, meta: null, dir: ep, parent: h }); }
        }
        if (eps.length) datasets[name] = eps.sort((a, b) => b.name.localeCompare(a.name));
      }
      rel('rec-names').innerHTML = Object.keys(datasets).map((n) => `<option value="${escHTML(n)}">`).join('');
      paintEpisodes();
    }
    let viewing = null;              // {ep, rows, pics: {cam: [Blob]}, k, timer}
    function paintEpisodes() {
      const list = rel('ds-list');
      const name = recName();
      const eps = datasets[name] || [];
      rel('ds-note').textContent = !recDir
        ? (recDirAsk ? `Reopen ${recDirAsk.name} (above) to see its episodes.` : 'Choose the folder above to see the episodes in it, from any session.')
        : !eps.length ? `No episodes in ${recDir.name}/${name || '…'} yet` +
            (Object.keys(datasets).length ? `: pick a dataset (${Object.keys(datasets).join(', ')}) in the Dataset box.` : '.')
          : `${eps.length} episode(s) in ${recDir.name}/${name}, newest first.`;
      const html = eps.map((ep, k) => {
        const m = ep.meta;
        const facts = !m ? 'half written (no episode.json)'
          : [`${(m.seconds || 0).toFixed(1)} s`, (m.cameras || []).join('+') || 'no camera',
            m.max_speed ? `${m.max_speed} rad/s` : '', m.calibration && m.calibration.name ? m.calibration.name : '',
            m.task ? `“${m.task}”` : ''].filter(Boolean).join(' · ');
        return `<button class="ds-ep" role="listitem" data-ep="${k}"${viewing && viewing.ep === ep ? ' aria-current="true"' : ''}>` +
          `<b>${escHTML(ep.name.replace('episode-', ''))}</b> <span>${escHTML(facts)}</span></button>`;
      }).join('');
      if (list.dataset.html !== html) { list.innerHTML = html; list.dataset.html = html; }
      for (const b of $$('.ds-ep', list)) gate(b, rec ? 'recording' : recSaving ? 'saving' : '', 'Open: its pictures and rows');
    }
    // The calibration an episode's counts were recorded with: its own, or,
    // for one recorded before episodes kept it, the one in use here.
    const epCal = (m) => (m.calibration && m.calibration.joints ? m.calibration.joints : null);
    async function openEpisode(ep) {
      closeEpisode();
      const m = ep.meta;
      if (!m) { recShow(`${ep.name} has no episode.json: half written. Throw it away.`); return; }
      try {
        const text = await (await (await ep.dir.getFileHandle('samples.csv')).getFile()).text();
        const rows = text.trim().split('\n').slice(1).map((line) => line.split(',').map(Number));
        const pics = {};
        for (const cam of m.cameras || []) {
          const sizes = (m.frame_bytes || {})[cam];
          if (!sizes) continue;
          const all = await (await ep.dir.getFileHandle(`${cam}.jpgs`)).getFile();
          let at = 0;
          pics[cam] = sizes.map((n) => { const b = all.slice(at, at + n, 'image/jpeg'); at += n; return b; });
        }
        viewing = { ep, rows, pics, k: 0, timer: null, urls: {} };
        rel('ds-view').hidden = false;
        rel('ds-frame').max = String(Math.max(0, rows.length - 1));
        rel('ds-wrist-fig').hidden = !pics.wrist;
        rel('ds-title').textContent = `${ep.name} · ${rows.length} samples · ${(m.seconds || 0).toFixed(1)} s · ` +
          `${m.driven_by || ''}${m.task ? ` · ${m.task}` : ''}` +
          (epCal(m) ? '' : ' · recorded before episodes kept their calibration: replay uses the one in use here');
        showFrame(0);
      } catch (e) {
        recShow(`Could not open ${ep.name}: ${e.message || e}.`);
      }
      paint();
    }
    function closeEpisode() {
      if (!viewing) return;
      clearInterval(viewing.timer);
      for (const u of Object.values(viewing.urls)) URL.revokeObjectURL(u);
      viewing = null;
      rel('ds-view').hidden = true;
    }
    function showFrame(k) {
      const v = viewing;
      if (!v) return;
      v.k = Math.max(0, Math.min(v.rows.length - 1, k));
      rel('ds-frame').value = String(v.k);
      for (const cam of ['front', 'wrist']) {
        const pic = v.pics[cam] && v.pics[cam][v.k];
        if (v.urls[cam]) URL.revokeObjectURL(v.urls[cam]);
        v.urls[cam] = pic ? URL.createObjectURL(pic) : '';
        rel(`ds-${cam}`).src = v.urls[cam];
      }
      const m = v.ep.meta;
      const joints = m.joints || named;
      const row = v.rows[v.k];
      const c = epCal(m);
      const deg = (n, count) => { const j = c && c[n] ? c[n] : calOf(n); return (j.direction * (count - j.zero_count) * per * 180 / Math.PI).toFixed(1); };
      rel('ds-row').textContent = `t ${row[0].toFixed(2)} s   frame ${v.k + 1}/${v.rows.length}\n` +
        joints.map((n, i) => `${n.padEnd(14)} at ${deg(n, row[1 + i]).padStart(7)}°   told ${deg(n, row[1 + joints.length + i]).padStart(7)}°`).join('\n');
    }
    // The episode's present positions, as the sim's recording: radians in
    // ALL's order, a joint the episode lacks kept where the sim has it.
    function episodeSamples(v) {
      const m = v.ep.meta;
      const joints = m.joints || named;
      const c = epCal(m);
      return v.rows.map((row) => ({ t: row[0] - v.rows[0][0], q: ALL.map((n) => {
        const i = joints.indexOf(n);
        if (i < 0) return J[n].q;
        const j = c && c[n] ? c[n] : calOf(n);
        return clamp(j.direction * (row[1 + i] - j.zero_count) * per, J[n].lower, J[n].upper);
      }) }));
    }
    rel('ds-list').addEventListener('click', (e) => {
      const b = e.target.closest('[data-ep]');
      if (!b || b.disabled) return;
      openEpisode((datasets[recName()] || [])[Number(b.dataset.ep)]);
    });
    rel('ds-frame').addEventListener('input', (e) => showFrame(Number(e.target.value)));
    rel('ds-play').addEventListener('click', () => {
      const v = viewing;
      if (!v) return;
      if (v.timer) { clearInterval(v.timer); v.timer = null; paint(); return; }
      if (v.k >= v.rows.length - 1) showFrame(0);
      const fps = v.ep.meta.fps || 30;
      v.timer = setInterval(() => {
        if (v.k >= v.rows.length - 1) { clearInterval(v.timer); v.timer = null; paint(); return; }
        showFrame(v.k + 1);
      }, 1000 / fps);
      paint();
    });
    rel('ds-replay').addEventListener('click', () => {
      if (!viewing || armed || arming || recording) return;
      replayEpisode(episodeSamples(viewing));
      recShow(`Replaying ${viewing.ep.name} on the sim.`);
    });
    rel('ds-delete').addEventListener('click', async () => {
      const v = viewing;
      if (!v || rec || recSaving) return;
      if (!confirm(`Throw away ${v.ep.name}? Its folder is deleted from ${recDir.name}/${recName()}, and cannot be brought back.`)) return;
      try {
        await v.ep.parent.removeEntry(v.ep.name, { recursive: true });
        if (recLast && recLast.name === v.ep.name) { recLast = null; recKept -= 1; }
        recShow(`Thrown away: ${v.ep.name}.`);
        closeEpisode();
        await listDatasets();
      } catch (e) {
        recShow(`Not thrown away: ${e.message || e}.`);
      }
      paint();
    });
    rel('ds-close').addEventListener('click', () => { closeEpisode(); paint(); });
    function paintViewer() {
      const v = viewing;
      if (!v) return;
      rel('ds-play').textContent = v.timer ? 'Pause' : 'Play';
      const replayWhy = armed || arming ? 'Not while the real arm is on: it would follow the replay'
        : recording ? 'Not while recording' : '';
      rel('ds-replay').disabled = !!replayWhy;
      rel('ds-replay').title = replayWhy || 'Play the arm\'s motion on the 3D arm';
      rel('ds-delete').disabled = !!rec || recSaving;
      rel('ds-delete').title = rec || recSaving ? 'Not while recording or saving' : 'Delete this episode\'s folder';
    }

    // Until the page has been allowed a camera once, the browser lists at
    // most one camera, with no name, so a second (wrist) camera cannot be
    // picked. Opening a menu asks once, then lists every camera by name;
    // a camera plugged in later appears by itself.
    async function unlockCams() {
      const all = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput');
      if (all.length && all.every((d) => d.label)) return;
      const s = await navigator.mediaDevices.getUserMedia({ audio: false, video: true });
      for (const t of s.getTracks()) t.stop();
      await listCams();
    }
    if (navigator.mediaDevices && navigator.mediaDevices.enumerateDevices) {
      listCams().catch(() => {});
      for (const id of ['rec-front', 'rec-wrist']) {
        rel(id).addEventListener('pointerdown', () => { unlockCams().catch(() => {}); });
        rel(id).addEventListener('focus', () => { unlockCams().catch(() => {}); });
      }
      if (navigator.mediaDevices.addEventListener) {
        navigator.mediaDevices.addEventListener('devicechange', () => { listCams().catch(() => {}); });
      }
    }
    padHooks.hold = (why) => hold(why);
    realRec.start = recStart;
    realRec.stop = recStop;
    realRec.running = () => !!rec;
    realRec.armed = () => armed;
    realRec.paint = () => paint();
    padHooks.speed = () => (armed ? armSpeed : Infinity);
    const speedPick = el('arm-speed');
    function setSpeed(v, why) {
      armSpeed = SPEEDS.includes(v) ? v : SPEEDS[0];
      speedPick.value = String(armSpeed);
      if (why !== undefined) say(`real arm speed ${armSpeed} rad/s${why}`);
    }
    speedPick.addEventListener('change', () => {
      setSpeed(Number(speedPick.value), '');
      if (armed) show(`The arm follows the sim at up to ${armSpeed} rad/s. Esc holds.`);
    });

    // Stop following, and hold where the arm is now: torque stays on.
    async function hold(why) {
      if (arming) holdAsked = why;
      if (!armed) return;
      armed = false;
      sent = null;
      lastGoals = null;
      if (armSpeed !== SPEEDS[0]) setSpeed(SPEEDS[0], ': back to the first speed after a hold');
      const dropped = rec ? ' The episode being recorded was thrown away.' : '';
      if (rec) recEnd(`the arm was held (${why})`);
      try {
        const counts = await bus.positions(ids);
        const goals = {};
        for (const id of ids) if (Number.isFinite(counts[id])) goals[id] = counts[id];
        await bus.goals(goals);
        show(`Holding: ${why}. Torque is on; the arm keeps this pose.${dropped}`);
      } catch (e) {
        show(`${why}, and the bus did not answer the hold. The servos keep their last goal: ` +
             'use the power switch.');
      }
      say(`real arm holding: ${why}`);
      paint();
    }

    // One cycle: read every servo; then, armed, send the next goals.
    async function cycle() {
      const states = await bus.states(ids);
      const counts = Object.fromEntries(ids.map((id) => [id, states[id] ? states[id].position : null]));
      lastStates = states;
      lastCounts = counts;
      const silent = ids.filter((id) => !Number.isFinite(counts[id]));
      missed = silent.length ? missed + 1 : 0;
      if (watching && !(cal && cal.joints && cal.joints[watching.name])) watching = null;
      if (watching) {
        const c = counts[model.servos[watching.name].id];
        if (Number.isFinite(c) && Math.abs(c - watching.from) > 60) {
          cal.joints[watching.name].direction = Math.sign(c - watching.from);
          calChanged();
          const today = new Date().toISOString().slice(0, 10);
          // Changed here, so no longer exactly the profile's numbers; its
          // zeros and its measured date still are, so say both.
          if (cal.source === 'profile' || cal.source === 'profile-edited') {
            cal.source = 'profile-edited';
            cal.edited = today;
          } else if (measured()) cal.measured = today;
          saveCal();
          say(`${watching.name}: direction ${cal.joints[watching.name].direction > 0 ? '+1' : '−1'}`);
          watching = null;
        }
      }
      if (armed) {
        if (missed >= 3) { await hold(`servo ${silent.join(', ')} stopped answering`); return; }
        const now = performance.now();
        const why = unwell(states, now);
        if (why) { await hold(why); return; }
        const dt = Math.min(0.2, (now - sentAt) / 1000);
        sentAt = now;
        const goals = {};
        const was = { ...sent };
        for (const n of named) {
          const [lo, hi] = reach(n);
          const want = clamp(J[n].q, lo, hi);
          if (want !== clamp(J[n].q, J[n].lower, J[n].upper) && !capped.has(n)) {
            capped.add(n);
            say(`real ${n} stops at ${fmt(want, 2)} rad: its servo's encoder ends there with this zero`);
          }
          sent[n] += clamp(want - sent[n], -armSpeed * dt, armSpeed * dt);
          const at = toRad(n, counts[model.servos[n].id]);
          // The jaw closed on something: hold it there, squeezing.
          // Free, the jaw keeps within a few hundredths of its goal, so this
          // only bites when something stops it.
          if (n === GRIP && (sent[n] - at) * CLOSING > squeeze) {
            // Working too hard on what it holds: ease the squeeze off, to
            // a floor that still holds; under the line, let it back up.
            const st = states[model.servos[n].id];
            const load = st ? Math.abs(st.load) : 0;
            if (Number.isFinite(W.load) && load > W.load) squeeze = Math.max(0.02, squeeze - 0.005);
            else if (Number.isFinite(W.load) && load < 0.7 * W.load) squeeze = Math.min(SQUEEZE, squeeze + 0.002);
            sent[n] = at + CLOSING * squeeze;
            if (!gripping) { gripping = true; say('real gripper: closed on something, holding it'); }
          } else if (n === GRIP && (sent[n] - at) * CLOSING < squeeze / 2) {
            gripping = false;
            squeeze = SQUEEZE;
          }
          goals[model.servos[n].id] = toCount(n, sent[n]);
          // The arm should be where it was sent. Far behind for long is a
          // joint blocked, overloaded, or turning the wrong way.
          if (Math.abs(at - sent[n]) > BEHIND) {
            behindSince[n] = behindSince[n] || now;
            if (now - behindSince[n] > BEHIND_FOR) {
              await hold(`${n} is ${Math.abs(at - sent[n]).toFixed(2)} rad from its goal: ` +
                         'blocked, or its direction is wrong');
              return;
            }
          } else {
            delete behindSince[n];
          }
        }
        // A part that keeps clear (the wrist camera mount) is held to it
        // here too: the real arm goes to each goal a joint at a time, each
        // at its own speed, not along the sim's path, so its goals are
        // checked as well. Closer in than the last goal: the last goal.
        if (keepClearOn()) {
          const after = keepClear.touchingAt(sent);
          if (keepClear.count(after) > 0 && keepClear.count(after) > keepClear.count(keepClear.touchingAt(was))) {
            for (const n of named) {
              sent[n] = was[n];
              goals[model.servos[n].id] = toCount(n, sent[n]);
            }
            if (!keptClear) {
              keptClear = true;
              say(`real arm held short: the ${keepClear.f.part.title.toLowerCase()} would come too near the ` +
                  `${Object.keys(after).map(plainLink).join(' and ')}`);
            }
          } else {
            keptClear = false;
          }
        }
        lastGoals = goals;
        await bus.goals(goals);
      } else if (!silent.length && !leaderLive) {
        mirror();
      }
      paint();
    }

    async function loop() {
      while (bus) {
        try {
          await cycle();
        } catch (e) {
          if (!bus) break;
          await hold('the bus failed');
          show(`The bus failed: ${e.message || e}. Disconnect and connect again.`);
          break;
        }
        await new Promise((r) => setTimeout(r, armed ? 10 : 40));
      }
    }

    el('arm-connect').addEventListener('click', async () => {
      try {
        const { Bus, REG } = await import(`./serial.js${V}`);
        bus = await Bus.choose(model.bus.baud, model.counts_per_turn);
        bus.onerror = (e) => { hold('the bus failed'); show(`The bus failed: ${e.message || e}.`); };
        R = REG;
        gains = {};
        learnerP = false;
        // What the servos hold now: another tool (LeRobot) may have changed it.
        for (const n of named) gains[n] = await bus.readValue(model.servos[n].id, R.pGain);
        connectGains = { ...gains };
        otherP = null;
        show(`Connected at ${model.bus.baud} baud. Read only: ` +
             (leaderLive ? 'the sim follows the leader arm' : 'the sim follows the arm') + ', nothing is written.');
        paint();
        loop();
      } catch (e) {
        bus = null;
        // A closed chooser is a choice, not an error.
        show(e && e.name === 'NotFoundError' ? 'No port chosen.' : `Could not connect: ${e.message || e}`);
        paint();
      }
    });
    el('arm-disconnect').addEventListener('click', async () => {
      await hold('disconnecting');
      await gainsBack();
      const b = bus;
      bus = null;
      lastCounts = {};
      watching = null;
      if (b) await b.close();
      show('Disconnected. The servos keep whatever they were last told.');
      paint();
    });
    el('arm-zero').addEventListener('click', () => {
      if (busy()) return;
      watching = null;
      const joints = {};
      for (const n of named) {
        const c = lastCounts[model.servos[n].id];
        if (!Number.isFinite(c)) { show(`${n} is silent: no zero recorded.`); return; }
        joints[n] = { zero_count: c, direction: null };
      }
      cal = { joints, measured: null, name: null, dirty: true };
      saveCal();
      show('Zero recorded. Now each joint\'s direction: its ±? button, then move it by hand the way its arrow points.');
      paint();
    });
    armBody.addEventListener('click', (e) => {
      const b = e.target.closest('[data-dir]');
      if (!b || b.disabled || busy() || !(cal && cal.joints)) return;
      const n = b.dataset.dir;
      const c = lastCounts[model.servos[n].id];
      if (!Number.isFinite(c)) return;
      if (!cal.joints[n]) cal.joints[n] = { zero_count: model.servos[n].zero_count, direction: null };
      watching = { name: n, from: c };
      if (has('frames') && !framesShown()) setFrames(true);
      selected = Math.max(0, ARM.indexOf(n));
      highlight();
      show(`Move ${n} by hand a little the way its ring's arrow points.`);
      paint();
    });
    el('arm-cal-pick').addEventListener('change', (e) => {
      const v = e.target.value;
      if (busy() || watching) { paint(); return; }
      if (cal && cal.dirty && v !== 'current' &&
          !confirm('The calibration in use has changes that are not saved. Switch anyway, and lose them?')) { paint(); return; }
      if (v === 'profile' && profileCal) {
        const joints = {};
        for (const n of named) joints[n] = { zero_count: model.servos[n].zero_count, direction: model.servos[n].direction };
        cal = { joints, measured: profileCal.date, source: 'profile', name: null, dirty: false };
        show(`Using the profile's calibration, measured ${profileCal.date}. Hold the arm at home: every rad should read about 0.`);
      } else if (v.startsWith('lib:') && library[v.slice(4)]) {
        cal = { ...copyCal(library[v.slice(4)]), name: v.slice(4), dirty: false, source: 'saved' };
        show(`Using ${cal.name}. Hold the arm at home: every rad should read about 0.`);
      } else if (v === 'none') {
        cal = null;
      }
      el('arm-cal-name').value = cal && cal.name ? cal.name : '';
      if (cal) saveCal(); else { try { localStorage.removeItem(CAL_KEY); } catch (err) { /* off */ } }
      paint();
    });
    el('arm-cal-name').addEventListener('input', paint);
    el('arm-cal-name').addEventListener('keydown', (e) => { if (e.key === 'Enter' && !el('arm-cal-save').disabled) el('arm-cal-save').click(); });
    el('arm-cal-save').addEventListener('click', () => {
      const name = el('arm-cal-name').value.trim();
      if (busy() || !measured() || !name) return;
      if (library[name] && name !== cal.name && !confirm(`Replace the saved calibration ${name}?`)) return;
      const joints = Object.fromEntries(named.map((n) => [n, { zero_count: cal.joints[n].zero_count, direction: cal.joints[n].direction }]));
      library[name] = { joints, measured: cal.measured || today(), saved: today() };
      saveLibrary();
      cal = { ...cal, name, dirty: false, source: 'saved' };
      saveCal();
      show(`Saved as ${name}.`);
      paint();
    });
    el('arm-cal-delete').addEventListener('click', () => {
      const v = calChoice();
      if (busy() || !v.startsWith('lib:')) return;
      const name = v.slice(4);
      if (!confirm(`Delete the saved calibration ${name}? Its numbers stay in use, not saved, until you pick another.`)) return;
      delete library[name];
      saveLibrary();
      cal = { ...cal, name: null, dirty: true };
      saveCal();
      el('arm-cal-name').value = '';
      show(`${name} deleted. Its numbers are still in use, not saved.`);
      paint();
    });
    el('arm-cal-copy').addEventListener('click', async () => {
      try {
        await navigator.clipboard.writeText(el('arm-yaml').textContent + '\n');
        show('Copied: paste it over the joints: block of the profile (so101_follower.yaml).');
      } catch (e) {
        show('Could not copy: open For the profile, below, and copy it from there.');
      }
    });
    el('arm-forget').addEventListener('click', () => {
      if (busy()) return;
      watching = null;
      if (cal && cal.dirty && !confirm('Throw away the calibration being measured? It is not saved.')) return;
      cal = null;
      try { localStorage.removeItem(CAL_KEY); } catch (e) { /* off */ }
      show('Cleared: no calibration in use. Pick one, or Record zero to measure.');
      paint();
    });
    el('arm-arm').addEventListener('click', async () => {
      if (armed || arming) { hold('the Arm switch was turned off'); return; }
      if (!mayArm()) return;
      arming = true;
      holdAsked = null;
      const calAtArm = cal;
      try {
        // The first goal is where the arm already is, then torque on: a
        // first goal of anywhere else would be a jump at full speed.
        const counts = await bus.positions(ids);
        if (ids.some((id) => !Number.isFinite(counts[id]))) { show('A servo is silent: not arming.'); paint(); return; }
        lastCounts = counts;
        const out = outOfReach();
        if (out.length) { show(`Not arming: ${out.join(', ')} reads outside its limits with this calibration.`); paint(); return; }
        // Before torque: the profile's torque limits, and its gains unless
        // the learner chose their own in step 3.
        const setup = (await setTorqueLimits()) || (learnerP ? null : await setGains(profileGains()));
        if (setup) { show(`Not arming: ${setup}.`); paint(); return; }
        mirror();
        sent = {};
        for (const n of named) sent[n] = clamp(toRad(n, counts[model.servos[n].id]), J[n].lower, J[n].upper);
        await bus.goals(Object.fromEntries(ids.map((id) => [id, counts[id]])));
        await bus.torque(ids, true);
      } finally {
        arming = false;
      }
      // Nothing above can change it (every calibration button refuses
      // while arming), but `sent` is in this calibration's radians, so a
      // change would make the first goal a jump: hold instead.
      if (cal !== calAtArm) holdAsked = holdAsked || 'the calibration changed while arming';
      // Esc, a hidden tab or a lost focus while the lines above were
      // waiting on the bus found nothing armed to hold. It still counts:
      // the arm stays where it is (its goal is its own position, torque
      // on) and does not start following.
      if (holdAsked) {
        sent = null;
        show(`Holding: ${holdAsked}. Torque is on; the arm keeps this pose.`);
        say(`real arm holding: ${holdAsked}`);
        paint();
        return;
      }
      sentAt = performance.now();
      behindSince = {};
      capped.clear();
      gripping = false;
      squeeze = SQUEEZE;
      loadSince = {};
      sagged = 0;
      // The supply's own level, read with the arm still: what a sag is
      // measured from.
      supplyAtArm = Number.isFinite(lowest(lastStates)) ? lowest(lastStates) : null;
      armed = true;
      show(`Armed: the arm follows the sim at up to ${armSpeed} rad/s. Esc holds.`);
      say('real arm armed');
      paint();
    });
    el('arm-release').addEventListener('click', async () => {
      // Never while armed or arming: limp mid-motion, the arm falls.
      if (!bus || armed || arming) return;
      if (releaseAsk < performance.now()) { releaseAsk = performance.now() + 4000; paint(); setTimeout(paint, 4100); return; }
      releaseAsk = 0;
      await bus.torque(ids, false);
      await gainsBack();
      show('Torque off: the arm is limp.');
      paint();
    });
    // Anything that takes the page's attention away holds the arm.
    window.addEventListener('keydown', (e) => { if (e.key === 'Escape' && (armed || arming)) { e.preventDefault(); hold('Esc'); } }, true);
    document.addEventListener('visibilitychange', () => { if (document.hidden) hold('the tab was hidden'); });
    window.addEventListener('blur', () => hold('the window lost focus'));
    window.addEventListener('pagehide', () => hold('the page closed'));
    show('Not connected.');
    paint();
  }

  // ------------------------------------------------------------ the leader
  // A leader arm: the same servos with their gears out, moved by hand.
  // This panel only reads it -- it never turns a leader servo's torque on
  // or sends it a goal -- and the sim copies what it reads, through the
  // arm's own controllers, so every joint keeps its speed limit. With the
  // follower connected and armed in the Arm panel, the follower copies
  // the sim: leader, sim, follower, the chain `make teleop` will be.
  //   1. Connect: a second port, at the profile's baud. A leader built
  //      like the SO-101's uses the follower's servo ids.
  //   2. Calibrate, its own numbers, kept in this browser: the leader in
  //      the zero pose, Record zero; then each joint's direction.
  //   3. It copies at once, calibrated or not; until its directions are
  //      measured the panel says the copy may be mirrored.
  const leaderBody = $('#leader-body');
  if (leaderBody) {
    const KEY = `3vn-lab:calibration:${model.profile}:leader`;
    const named = ALL.filter((n) => model.servos[n]);
    const ids = named.map((n) => model.servos[n].id);
    const per = (2 * Math.PI) / model.counts_per_turn;
    let bus = null;
    let counts = {};
    let watching = null;
    let cal = null;
    try { cal = JSON.parse(localStorage.getItem(KEY) || 'null'); } catch (e) { cal = null; }
    const save = () => { try { localStorage.setItem(KEY, JSON.stringify(cal)); } catch (e) { /* off */ } };
    const zeroed = () => !!(cal && named.every((n) => cal.joints && cal.joints[n] && Number.isFinite(cal.joints[n].zero_count)));
    const directed = () => zeroed() && named.every((n) => cal.joints[n].direction === 1 || cal.joints[n].direction === -1);
    const of = (n) => {
      const j = cal && cal.joints && cal.joints[n];
      return { zero_count: j && Number.isFinite(j.zero_count) ? j.zero_count : model.servos[n].zero_count,
               direction: j && (j.direction === 1 || j.direction === -1) ? j.direction : model.servos[n].direction };
    };
    const toRad = (n, c) => of(n).direction * (c - of(n).zero_count) * per;
    const supported = 'serial' in navigator && window.isSecureContext;
    leaderBody.innerHTML =
      '<p class="arm-state" id="leader-state" role="status"></p>' +
      (supported ? '' : '<p class="sub">This browser has no Web Serial: it needs Chrome or Edge on a ' +
        'computer, over HTTPS or on localhost.</p>') +
      `<div class="arm-buttons"><button class="chip" id="leader-connect"${supported ? '' : ' disabled'}>Connect leader…</button>` +
      '<button class="chip" id="leader-disconnect" hidden>Disconnect</button></div>' +
      '<p class="sub">Only read: the page never turns a leader servo\'s torque on or sends it a goal. ' +
      'The sim copies the leader at each joint\'s speed limit. To have the real follower copy it too, ' +
      'connect the follower in the <b>Arm</b> panel, calibrate it there and arm it: it then follows the ' +
      'sim, at that panel\'s slow cap.</p>' +
      '<table class="arm-table"><thead><tr><th>joint</th><th>id</th><th>count</th><th>rad</th><th>dir</th></tr></thead><tbody>' +
      named.map((n) => `<tr data-leader="${escHTML(n)}"><td>${escHTML(n)}</td><td>${model.servos[n].id}</td>` +
        '<td class="c">–</td><td class="r">–</td>' +
        `<td><button class="tiny" data-ldir="${escHTML(n)}" disabled title="Check which way is positive">±?</button></td></tr>`).join('') +
      '</tbody></table>' +
      '<p class="arm-step">Calibrate the leader</p>' +
      '<p class="sub">Hold the leader in the zero pose -- as the sim at <b>home</b>, handle closed -- and press ' +
      '<b>Record zero</b>. Then each joint\'s <b>±?</b>, and move that joint by hand the way its ring\'s ' +
      'arrow points.</p>' +
      '<div class="arm-buttons"><button class="chip" id="leader-zero" disabled>Record zero</button>' +
      '<button class="chip" id="leader-forget" disabled>Forget</button></div>' +
      '<p class="sub" id="leader-cal"></p>';
    // Inside the panel, as the Arm panel does it: page content with the
    // same id must not be found first.
    const el = (id) => leaderBody.querySelector(`#${id}`);
    const tell = (t) => { el('leader-state').textContent = t; };
    function paint() {
      const on = !!bus;
      el('leader-connect').hidden = on;
      el('leader-disconnect').hidden = !on;
      gate(el('leader-zero'), on ? '' : 'connect the leader first', 'Take every joint\'s count now as its zero');
      gate(el('leader-forget'), cal ? '' : 'nothing calibrated', 'Clear the leader\'s calibration');
      for (const n of named) {
        const row = $(`tr[data-leader="${n}"]`, leaderBody);
        const c = counts[model.servos[n].id];
        $('.c', row).textContent = c === null || c === undefined ? (on ? 'silent' : '–') : String(c);
        $('.r', row).textContent = Number.isFinite(c) ? fmt(toRad(n, c), 2) : '–';
        const b = $('[data-ldir]', row);
        gate(b, !on ? 'connect the leader first' : !zeroed() ? 'record zero first' : '', 'Check which way is positive');
        const d = cal && cal.joints && cal.joints[n] && cal.joints[n].direction;
        b.textContent = watching && watching.name === n ? 'move it…' : d === 1 ? '+1' : d === -1 ? '−1' : '±?';
      }
      el('leader-cal').textContent = directed() ? `Leader calibrated in this browser, ${cal.measured || ''}.`
        : zeroed() ? 'Zero recorded; directions are the profile\'s until measured, so a joint may copy mirrored.'
          : 'Not calibrated: the profile\'s follower numbers stand in, labelled assumed, and the copy may be off.';
    }
    // The sim takes the leader's pose, through the controllers.
    function copy() {
      const arm = {};
      for (const n of named) {
        const c = counts[model.servos[n].id];
        if (!Number.isFinite(c)) return;
        const q = clamp(toRad(n, c), J[n].lower, J[n].upper);
        if (n === GRIP) gripTarget = q; else { arm[n] = q; target[n] = q; }
      }
      if (game) setGame(false);
      command('arm', arm, 0.05);
      if (named.includes(GRIP)) command('gripper', { [GRIP]: gripTarget }, 0.05);
    }
    async function loop() {
      while (bus) {
        try {
          counts = await bus.positions(ids);
        } catch (e) {
          tell(`The leader's bus failed: ${e.message || e}. Disconnect and connect again.`);
          leaderLive = false;
          break;
        }
        const silent = ids.filter((id) => !Number.isFinite(counts[id]));
        if (watching) {
          const c = counts[model.servos[watching.name].id];
          if (Number.isFinite(c) && Math.abs(c - watching.from) > 60) {
            cal.joints[watching.name].direction = Math.sign(c - watching.from);
            if (directed()) cal.measured = new Date().toISOString().slice(0, 10);
            save();
            say(`leader ${watching.name}: direction ${cal.joints[watching.name].direction > 0 ? '+1' : '−1'}`);
            watching = null;
          }
        }
        leaderLive = !silent.length;
        if (leaderLive) copy();
        paint();
        await new Promise((r) => setTimeout(r, 30));
      }
    }
    el('leader-connect').addEventListener('click', async () => {
      try {
        const { Bus } = await import(`./serial.js${V}`);
        bus = await Bus.choose(model.bus.baud, model.counts_per_turn);
        bus.onerror = (e) => { tell(`The leader's bus failed: ${e.message || e}.`); leaderLive = false; };
        tell(`Leader connected at ${model.bus.baud} baud: the sim copies it. Nothing is written to it.`);
        say('leader arm connected');
        paint();
        loop();
      } catch (e) {
        bus = null;
        tell(e && e.name === 'NotFoundError' ? 'No port chosen.' : `Could not connect: ${e.message || e}`);
        paint();
      }
    });
    el('leader-disconnect').addEventListener('click', async () => {
      const b = bus;
      bus = null;
      leaderLive = false;
      counts = {};
      watching = null;
      if (b) await b.close();
      tell('Leader disconnected: the sim keeps its last pose.');
      paint();
    });
    el('leader-zero').addEventListener('click', () => {
      const joints = {};
      for (const n of named) {
        const c = counts[model.servos[n].id];
        if (!Number.isFinite(c)) { tell(`${n} is silent: no zero recorded.`); return; }
        joints[n] = { zero_count: c, direction: null };
      }
      cal = { joints, measured: null };
      save();
      tell('Leader zero recorded. Now each joint\'s direction: its ±?, then move it the way its arrow points.');
      paint();
    });
    leaderBody.addEventListener('click', (e) => {
      const b = e.target.closest('[data-ldir]');
      if (!b || b.disabled) return;
      const n = b.dataset.ldir;
      const c = counts[model.servos[n].id];
      if (!Number.isFinite(c)) return;
      watching = { name: n, from: c };
      if (has('frames') && !framesShown()) setFrames(true);
      selected = Math.max(0, ARM.indexOf(n));
      highlight();
      tell(`Move the leader's ${n} by hand a little the way its ring's arrow points.`);
      paint();
    });
    el('leader-forget').addEventListener('click', () => {
      cal = null;
      try { localStorage.removeItem(KEY); } catch (e) { /* off */ }
      tell('Leader calibration forgotten.');
      paint();
    });
    tell('No leader connected.');
    paint();
  }

  // ---------------------------------------------------------- status line
  const statusEl = $('#lab-status');
  const announcer = $('#lab-announce');
  let shown = '';
  let heardMessage = '';
  let heardBench = '';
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
    let note = message ? `  <span class="${/limit|against|no base|no joint|jaw/.test(message) ? 'warn' : ''}">${message}</span>` : '';
    if (bench) note += `  <span class="bad">${bench}</span>`;
    if (against && !message.includes(against)) note += `  <span class="warn">${against}</span>`;
    // The teleop's line where there is a teleop; elsewhere only what is
    // worth saying, and nothing (an empty line hides) when there is none.
    const tp = game ? toolWorld() : null;
    const gnote = game && gameNote ? `  <span class="warn">${gameNote}</span>` : '';
    const html = game
      ? `game${boost ? ' · fast' : ''}  |  tool <b>x</b> ${fmt(tp.x)} <b>y</b> ${fmt(tp.y)} ` +
        `<b>z</b> ${fmt(tp.z)} m${note}${gnote}`
      : has('teleop')
        ? `speed ${speed + 1}/${teleop.jog_steps.length} (jog ${jogDeg} deg)  |  ` +
          `<b>${name}</b> ${angle >= 0 ? '+' : ''}${angle.toFixed(1)} deg${note}`
        : note.trim();
    if (html !== shown) { statusEl.innerHTML = html; shown = html; }
    // Each said once, when it changes: a contact starting must not repeat
    // the limit message that came before it.
    if (message !== heardMessage) { if (message) announce(message); heardMessage = message; }
    if (bench !== heardBench) { if (bench) announce(bench); heardBench = bench; }
  }
  status();

  // ---------------------------------------------------------------- tasks
  // A null-prototype copy: ?task=__proto__ or ?task=constructor must find
  // nothing, not Object's own properties (which broke the page).
  const tasks = Object.assign(Object.create(null), model.tasks || {});
  const want = lab.dataset.task || new URLSearchParams(location.search).get('task');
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
  // A lesson's tasks on the Lab page get that lesson's arm: a part no
  // lesson up to it has fitted (the clamp, before its lesson) is taken off.
  if (!INLINE && lesson && Array.isArray(lesson.fitted)) {
    for (const name of Object.keys(fitted)) if (!lesson.fitted.includes(name)) setFitted(name, false, true);
  }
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
    // In a lesson the title and the brief are already on the page above.
    body.innerHTML = (INLINE ? '' :
      `<p class="taskhead"><a href="${lesson.href}">${escHTML(lesson.title)}</a></p>` +
      `<p class="sub" style="margin:0 0 8px">${escHTML(lesson.stage)} &middot; ` +
      `<a href="${lesson.href}">back to the lesson</a></p>` + lesson.brief) +
      `<div class="meter2"><span style="width:${(100 * done.size) / lesson.tasks.length}%"></span></div>` +
      `<p class="sub" style="margin:0">${done.size} of ${lesson.tasks.length} done</p>` +
      '<ol class="tasklist">' + lesson.tasks.map((task, i) =>
        `<li class="${done.has(i) ? 'done' : i === first ? 'now' : ''}">${task.do}` +
        (task.hint && i === first ? `<span class="hint">${task.hint}</span>` : '') + '</li>').join('') +
      '</ol>' +
      (done.size === lesson.tasks.length
        ? (INLINE
          ? '<div class="done-banner"><b>All done.</b> Now the steps below, on the real stack.</div>'
          : `<div class="done-banner"><b>All done.</b> <a href="${lesson.href}">Back to the lesson</a>` +
            (next ? `, or on to <a href="lab.html?task=${next}">${escHTML(tasks[next].title)}</a>` : '') + '.</div>')
        : '') +
      `<p class="sub">${INLINE ? '' : '<a href="lab.html">Every lesson with tasks</a>'}` +
      (done.size ? `${INLINE ? '' : ' &middot; '}<a href="#" data-reset-tasks>start again</a>` : '') + '</p>';
    const reset = $('[data-reset-tasks]', body);
    if (reset) {
      reset.addEventListener('click', (e) => {
        e.preventDefault();
        done = new Set();
        events.clear();
        if (store) store.removeItem(storeKey(want));
        progressChanged();
        renderTasks();
      });
    }
  }
  // Signed in (account.js), progress follows the learner: a tick here is
  // announced for it to save, and progress it brings from another device
  // lands in storage and is read again. Signed out, nobody listens.
  function progressChanged() {
    window.dispatchEvent(new CustomEvent('3vn-progress', { detail: { lesson: want } }));
  }
  window.addEventListener('3vn-progress-synced', () => {
    if (!lab.isConnected) return;
    if (lesson) {
      // Only ever more ticks: a sync never undoes one made on this page.
      for (const i of doneOf(want)) done.add(i);
    }
    renderTasks();
  });
  if (lesson && !INLINE) {
    $('#h-tasks').textContent = 'Lab task';
    document.title = `${lesson.title} · Lab`;
  }
  renderTasks();
  // Free play on the Lab page starts in game mode; a lesson's tasks are
  // about the keys of make drive, so with tasks it starts there.
  if (!INLINE && !lesson && has('teleop') && !phone() &&
      window.matchMedia('(hover: hover) and (pointer: fine)').matches && !REAL_BOARD) setGame(true);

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
    if (check.view === 'frames' && !framesShown()) return false;
    if (check.view && check.view !== 'frames' &&
        (!inspectOpen() || pane !== check.view)) return false;
    if (check.did && !events.has(check.did)) return false;
    if (check.taken_off && (!fitted[check.taken_off] || fitted[check.taken_off].on)) return false;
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
    progressChanged();
    renderTasks();
    announce(done.size === lesson.tasks.length
      ? `All ${lesson.tasks.length} tasks done.`
      : `Task ${i + 1} done. ${done.size} of ${lesson.tasks.length}.`);
  }

  // ------------------------------------------------------------- the loop
  lab.dataset.state = 'ready';
  // A small read-only window onto the lab for the build-up page
  // (lab/flow.js): it reads, it never moves the arm. Everything is
  // copied out, so a caller cannot reach the model through it.
  //   joints()       the six joint names, the arm's then the gripper
  //   targets()      {joint: radians} now being commanded
  //   angles()       {joint: radians} the arm is at
  //   calibration()  {counts_per_turn, servos: {joint: {id, zero_count,
  //                  direction}}}: the PROFILE's, which is assumed
  //   packetFor(g)   the SYNC WRITE for goal g ({joint: radians}), as the
  //                  hex string the Code panel shows: the same function
  //   plan(n)        the sorting policy's next plan at n points (see
  //                  planAhead), or null with no plan
  //   highlight(l)   rings on the named joints; [] gives them back
  //   keepClear(q)   {link: points within reach} for the part that keeps
  //                  clear (the wrist camera mount) at pose q ({joint:
  //                  radians}, the rest where they are), or null with none
  //                  on: what arm/keep_clear.py says at the same pose
  lab.flowApi = Object.freeze({
    joints: () => [...ALL],
    targets: () => Object.fromEntries(ALL.map((n) => [n, n === GRIP ? gripTarget : target[n]])),
    angles: () => Object.fromEntries(ALL.map((n) => [n, J[n].q])),
    calibration: () => ({
      counts_per_turn: model.counts_per_turn,
      servos: Object.fromEntries(Object.entries(model.servos || {}).map(([n, s]) => [n, { ...s }])),
    }),
    packetFor: (goal) => packetFor(typeof goal === 'function' ? goal : (n) => goal[n]),
    plan: (n) => (sorter ? sorter.plan(n) : null),
    keepClear: (q) => (keepClearOn() ? keepClear.touchingAt(
      Object.fromEntries(Object.entries(q || {}).filter(([n, v]) => J[n] && Number.isFinite(v)))) : null),
    highlight: (names) => {
      flowLit.clear();
      for (const n of names || []) if (J[n] && ALL.includes(n)) flowLit.add(n);
      highlight();
    },
  });
  lab.dispatchEvent(new CustomEvent('3vn-lab-ready', { bubbles: true, detail: { api: lab.flowApi } }));
  let last = performance.now();
  let slow = 0;
  let movedSinceTick = false;  // so the tick after a move ends still sees it
  let moveTaken = () => {};    // the real board's planned move (board.js): the arm was moved by something else
  const before = {};
  function frame(now) {
    // Its block was swapped out for another stage's (the front page): stop,
    // and give the WebGL context back.
    if (!lab.isConnected) {
      renderer.dispose();
      renderer.forceContextLoss();
      return;
    }
    const dt = Math.max(1e-3, (now - last) / 1000);
    last = now;
    for (const n of ALL) before[n] = J[n].q;
    stepControllers(now);
    stepPad(dt);
    stepGame(dt);
    // A part that keeps clear (the wrist camera mount): a step that brings
    // it closer in to the arm is taken back, and whatever was driving the
    // arm (a key, a slider, the controller, a replay) stops there.
    if (keepClearOn() && ALL.some((n) => J[n].q !== before[n])) {
      pose();
      const t = keepClear.touching(false);
      const hits = keepClear.count(t);
      if (hits > 0 && hits > keepClear.hits) {
        // As far along the step as it may go: halved six times, so where it
        // stops does not depend on how big a frame's step was.
        const after = Object.fromEntries(ALL.map((n) => [n, J[n].q]));
        const at = (f) => { for (const n of ALL) J[n].q = before[n] + (after[n] - before[n]) * f; pose(); };
        let ok = 0, over = 1;
        for (let k = 0; k < 6; k++) {
          const mid = (ok + over) / 2;
          at(mid);
          const h = keepClear.count(keepClear.touching(false));
          if (h === 0 || h <= keepClear.hits) ok = mid; else over = mid;
        }
        at(ok);   // drawn where it stopped: the next check reads this
        ctl.arm = ctl.gripper = null;
        player = null;
        cue = null;
        ARM.forEach((n) => { target[n] = J[n].q; });
        gripTarget = J[GRIP].q;
        keepClear.against = Object.keys(t);
        keepClear.at = now;
        events.set('kept-clear', now);
      } else {
        keepClear.hits = hits;
        if (!hits && now - keepClear.at > 1500) keepClear.against = [];
      }
    }
    let moving = false;
    for (const n of ALL) {
      J[n].v = (J[n].q - before[n]) / dt;
      if (J[n].q !== before[n]) moving = true;
    }
    if (moving) {
      movedSinceTick = true;
      pose();
      if (game) placeGizmo();
      dirty = true;
      moveTaken();
      if (recording) {
        recording.push({ t: Math.max(0, (now - recording.t0) / 1000), q: ALL.map((n) => J[n].q) });
      }
    }
    if (controls.update()) dirty = true;

    slow += dt;
    if (slow > 0.1) {  // ten times a second is plenty for numbers and checks
      slow = 0;
      const now_touching = new Set();
      if (has('bench')) {
        for (const [name, pts] of Object.entries(samples)) {
          if (lowest(links[name], pts) < -0.001) now_touching.add(name);
        }
      }
      const changed = now_touching.size !== touching.size ||
                      [...now_touching].some((n) => !touching.has(n));
      if (changed) { touching = now_touching; highlight(); status(); }
      settleFitted();
      settleMine();
      // How close the part that keeps clear is, as the arm is drawn now
      // (moved by the real arm too): what the next step is held to.
      if (keepClearOn()) {
        const t = keepClear.touching(false);
        keepClear.hits = keepClear.count(t);
        if (keepClear.hits) { keepClear.against = Object.keys(t); keepClear.at = now; }
        else if (now - keepClear.at > 1500) keepClear.against = [];
      } else if (keepClear) {
        keepClear.hits = 0;
        keepClear.against = [];
      }
      const nowAgainst = againstNow();
      if (nowAgainst !== against) { against = nowAgainst; showAgainst(); status(); }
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
      if (game && movedSinceTick) status();
      checkTasks();
      if (sorter) sorter.update();
      if (lessonTests.length && $('#p-code') && !$('#p-code').hidden) {
        // Only the verdicts change between actions: refresh them in place.
        const verdicts = $$('.tests .verdict', codeBody);
        lessonTests.forEach((id, i) => {
          const v = verdicts[i];
          if (!v) return;
          const pass = holds(CODE.tests[id].check);
          v.classList.toggle('pass', pass);
          v.textContent = pass ? 'holds now' : 'not yet';
        });
      }
      if (movedSinceTick) status();
      movedSinceTick = false;
    }
    if (dirty) {
      renderer.render(scene, camera);
      if (cameraOn) {
        // The camera's own picture, in its corner: the scene as the
        // camera sees it, without the reach glass, which is only drawn.
        const box = insetBox();
        renderer.setScissorTest(true);
        renderer.setScissor(box.x, box.y, box.w, box.h);
        renderer.setViewport(box.x, box.y, box.w, box.h);
        renderer.setClearColor(scene.fog ? scene.fog.color : 0x000000, 1);
        renderer.clear();
        const glassOn = reachMesh && reachMesh.visible;
        if (glassOn) reachMesh.visible = false;
        renderer.render(scene, overhead);
        if (glassOn) reachMesh.visible = true;
        renderer.setClearColor(0x000000, 0);
        renderer.setScissorTest(false);
        renderer.setViewport(0, 0, host.clientWidth, host.clientHeight);
        if (cameraLabel) {
          const b = insetBox();
          Object.assign(cameraLabel.style, { left: `${b.x}px`, bottom: `${b.y}px`,
                                             width: `${b.w}px`, height: `${b.h}px` });
        }
      }
      if (wristInset && !wristInset.label.hidden) {
        // The wrist camera's picture, drawn the same way: what a policy
        // trained on the real wrist camera would see from here.
        const box = wristInset.box();
        renderer.setScissorTest(true);
        renderer.setScissor(box.x, box.y, box.w, box.h);
        renderer.setViewport(box.x, box.y, box.w, box.h);
        renderer.setClearColor(scene.fog ? scene.fog.color : 0x000000, 1);
        renderer.clear();
        const glassOn = reachMesh && reachMesh.visible;
        if (glassOn) reachMesh.visible = false;
        renderer.render(scene, wristInset.camera);
        if (glassOn) reachMesh.visible = true;
        renderer.setClearColor(0x000000, 0);
        renderer.setScissorTest(false);
        renderer.setViewport(0, 0, host.clientWidth, host.clientHeight);
        Object.assign(wristInset.label.style, { left: `${box.x}px`, bottom: `${box.y}px`,
                                                width: `${box.w}px`, height: `${box.h}px` });
      }
      dirty = false;
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);

  if (REAL_BOARD) {
    if (cube) { scene.remove(cube); cube = null; }
    for (const id of ['p-tasks', 'p-joints']) toggle(id, false);
    const { realBoard } = await import(`./board.js${V}`);
    const alone = sphere.clone();
    from.set(0.8, -1.05, 0.9).normalize();            // from higher up than the arm alone: the squares
    moveTaken = realBoard({
      THREE, base: links[model.arm.base_frame], tool: links[model.arm.tool_frame], column: $('.lab-col.left'),
      close: () => toggle('p-board', false),
      changed: () => { dirty = true; },
      seen: (points) => {
        sphere.copy(alone);
        for (const point of points) sphere.expandByPoint(point);
        framed();
      },
      // As mirror() does for an arm in the hand: past the controllers, which must not be at work.
      drive: (q, take) => {
        if (!take && (ctl.arm || ctl.gripper || player || cue)) return false;
        dbgDrop();
        if (policy) takeBack();
        ctl.arm = ctl.gripper = null;
        player = null;
        cue = null;
        for (const n of ALL) {
          J[n].q = clamp(q[n], J[n].lower, J[n].upper);
          if (n === GRIP) gripTarget = J[n].q; else target[n] = J[n].q;
        }
        pose();
        dirty = true;
        movedSinceTick = true;
        return true;
      },
      pose: (q) => {
        const arm = Object.fromEntries(ARM.filter((n) => n in q).map((n) => [n, q[n]]));
        command('arm', { ...target, ...arm }, 1.5);
        if (GRIP in q) {
          gripTarget = clamp(q[GRIP], J[GRIP].lower, J[GRIP].upper);
          command('gripper', { [GRIP]: gripTarget }, 1.5);
        }
      },
    });
  }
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
