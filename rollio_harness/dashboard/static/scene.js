import * as T from 'three';
import { OrbitControls } from '/orbit.js';
import { RoundedBoxGeometry } from '/rounded.js';

const Z = new T.Vector3(0, 0, 1),
  Y = new T.Vector3(0, 1, 0),
  V = T.Vector3,
  PI = Math.PI;
const palette = [0x38f6d4, 0xb197ff];
const matte = (color, metalness = 0.4, roughness = 0.33) =>
  new T.MeshStandardMaterial({ color, metalness, roughness });
const led = (color) => new T.MeshBasicMaterial({ color });
const glass = (color, opacity) =>
  new T.MeshBasicMaterial({ color, opacity, transparent: true, depthWrite: false, side: T.DoubleSide });
const ceramic = matte(0xe3eaf4, 0.29, 0.27),
  metal = matte(0x8097ad, 0.56),
  graphite = matte(0x233144),
  rubber = matte(0x0b1421, 0.07, 0.6);
function child(parent, node, pos) {
  parent.add(node);
  if (pos) node.position.fromArray(pos);
  return node;
}
const group = (p, xyz) => child(p, new T.Group(), xyz);
const mesh = (p, geom, m, xyz) => child(p, new T.Mesh(geom, m), xyz);
const box = (p, dims, m, xyz, r = 0.004) => mesh(p, new RoundedBoxGeometry(...dims, 2, r), m, xyz);
function cylinder(p, r, h, m, z, r2 = r) {
  const obj = mesh(p, new T.CylinderGeometry(r, r2, h, 40), m, [0, 0, z]);
  obj.rotation.x = PI / 2;
  return obj;
}
function ring(p, r, w, m, z, arc = 2 * PI) {
  return mesh(p, new T.TorusGeometry(r, w, 7, 88, arc), m, [0, 0, z]);
}
function spindle(p, size, strip) {
  const hub = group(p);
  hub.scale.setScalar(size);
  cylinder(hub, 0.052, 0.095, graphite, 0);
  for (const side of [-1, 1]) {
    cylinder(hub, 0.049, 0.012, metal, 0.05 * side);
    cylinder(hub, 0.047, 0.01, rubber, 0.058 * side);
    cylinder(hub, 0.035, 0.009, graphite, 0.063 * side);
    cylinder(hub, 0.024, 0.002, metal, 0.068 * side);
    cylinder(hub, 0.021, 0.003, rubber, 0.069 * side);
    ring(hub, 0.04, 0.0023, strip, 0.064 * side, 5.4);
    for (let n = 0; n < 6; n++) {
      const a = (n * PI) / 3;
      cylinder(hub, 0.0025, 0.002, ceramic, 0.068 * side).position.set(
        0.029 * Math.cos(a),
        0.029 * Math.sin(a),
        0.068 * side,
      );
    }
  }
}
function strut(p, end, width, strip) {
  const target = new V(...end),
    len = target.length(),
    beam = group(p);
  beam.quaternion.setFromUnitVectors(Z, target.normalize());
  box(beam, [width, width * 0.87, len], ceramic, [0, 0, len / 2], width * 0.22);
  for (const s of [-1, 1]) {
    box(beam, [0.005, width * 0.52, len * 0.65], graphite, [width * 0.49 * s, 0, len / 2], 0.002);
    box(beam, [0.002, 0.004, len * 0.38], strip, [width * 0.524 * s, 0.003, len * 0.51], 0.001);
    box(beam, [width * 0.59, 0.004, len * 0.58], graphite, [0, width * 0.435 * s, len / 2]);
    box(beam, [0.004, 0.002, len * 0.36], strip, [0, width * 0.466 * s, len * 0.51]);
    for (let n = 0; n < 3; n++)
      box(beam, [width * 0.29, 0.003, 0.003], metal, [0, width * 0.47 * s, len * 0.29 + n * 0.007]);
  }
  const cable = [0, 0.16, 0.48, 0.78, 1].map(
    (x, i) => new V(width * [0, 0.68, 0.91, 0.74, 0][i], 0.016, x * len),
  );
  mesh(beam, new T.TubeGeometry(new T.CatmullRomCurve3(cable), 22, 0.004, 7), rubber);
}
function arm(world, defs, side) {
  const color = palette[side],
    strip = led(color);
  const base = group(world, [side ? 0.38 : -0.38, 0, 0]);
  // Approximate workstation mounts. All six local transforms are read from URDF.
  base.rotation.z = PI / 2 + (side ? 1 : -1) * 0.42;
  cylinder(base, 0.088, 0.015, rubber, 0.008);
  cylinder(base, 0.075, 0.016, graphite, 0.023, 0.081);
  cylinder(base, 0.067, 0.004, strip, 0.032);
  cylinder(base, 0.055, 0.055, ceramic, 0.061, 0.07);
  cylinder(base, 0.055, 0.014, graphite, 0.095);
  ring(base, 0.105, 0.0017, strip, 0.002, 5.6);
  ring(base, 0.118, 0.0009, glass(color, 0.46), 0.002);
  for (let i = 0; i < 36; i++) {
    const tick = group(base);
    tick.rotation.z = (i * PI) / 18;
    box(tick, [0.002, i % 3 ? 0.005 : 0.01, 0.001], strip, [0, 0.129, 0.001], 0);
  }
  let node = base;
  const axes = defs.map((d) => {
    const fixed = group(node, d.xyz);
    fixed.rotation.set(...d.rpy, 'ZYX');
    node = group(fixed);
    return { node, axis: new V(...d.axis).normalize() };
  });
  const links = axes.map((a) => a.node);
  spindle(links[1], 1, strip);
  strut(links[1], defs[2].xyz, 0.083, strip);
  spindle(links[2], 0.86, strip);
  strut(links[2], defs[3].xyz, 0.066, strip);
  spindle(links[4], 0.63, strip);
  strut(links[4], defs[5].xyz, 0.046, strip);
  const wrist = links[5];
  cylinder(wrist, 0.034, 0.036, graphite, 0.012);
  cylinder(wrist, 0.035, 0.005, strip, 0.025);
  cylinder(wrist, 0.033, 0.016, metal, 0.035);
  box(wrist, [0.045, 0.111, 0.035], graphite, [0, 0, 0.05], 0.007);
  box(wrist, [0.048, 0.091, 0.019], ceramic, [0, 0, 0.049]);
  box(wrist, [0.052, 0.045, 0.027], rubber, [0.038, 0, 0.032]);
  cylinder(wrist, 0.013, 0.006, metal, 0.047).position.x = 0.048;
  cylinder(wrist, 0.01, 0.008, led(0x1c526d), 0.05).position.x = 0.048;
  const jaws = [-1, 1].map((s) => {
    const finger = group(wrist);
    box(finger, [0.026, 0.013, 0.052], metal, [0, 0, 0.088]);
    box(finger, [0.022, 0.012, 0.034], rubber, [0, 0, 0.119]);
    box(finger, [0.003, 0.011, 0.005], strip, [-0.013, 0, 0.084]);
    return finger;
  });
  const tip = group(wrist, [0, 0, 0.12]);
  function set(row) {
    const start = side * 7;
    axes.forEach(({ node, axis }, i) => node.quaternion.setFromAxisAngle(axis, row[start + i]));
    jaws.forEach((f, i) => (f.position.y = (i ? 1 : -1) * (0.006 + row[start + 6] / 2)));
  }
  return { set, tip, elbow: links[2] };
}
function platform(scene) {
  box(scene, [1.57, 1.24, 0.055], matte(0x0d1e31, 0.28, 0.55), [0, 0.16, -0.032], 0.026);
  box(scene, [1.57, 1.24, 0.006], led(0x1b6380), [0, 0.16, -0.043], 0.002);
  const grid = new T.GridHelper(7, 140, 0x396888, 0x214c6b);
  grid.rotation.x = PI / 2;
  grid.position.z = -0.003;
  grid.material.transparent = true;
  grid.material.opacity = 0.32;
  scene.add(grid);
  const target = group(scene, [0, 0.27, 0]);
  for (const r of [0.17, 0.18, 0.245]) ring(target, r, 0.0008, glass(0x66badc, 0.48), 0);
  for (let i = 0; i < 64; i++) {
    const pivot = group(target);
    pivot.rotation.z = (i * PI) / 32;
    box(pivot, [0.001, i % 4 ? 0.006 : 0.014, 0.0005], led(0x31678a), [0, 0.23, 0], 0);
  }
  const pts = [];
  for (let x = -22; x < 23; x++) for (let y = -10; y < 30; y++) pts.push(x * 0.1, y * 0.1, -0.001);
  scene.add(
    new T.Points(
      new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(pts, 3)),
      new T.PointsMaterial({ size: 0.0035, color: 0x467896 }),
    ),
  );
  for (let i = 0; i < 2; i++) {
    const base = group(scene, [i ? 0.38 : -0.38, 0, 0]);
    for (let k = 0; k < 9; k++)
      mesh(base, new T.CircleGeometry(0.09 + k * 0.012, 48), glass(palette[i], 0.018), [0, 0, -0.001]);
  }
}
export function createTwin(host, defs, states) {
  const scene = new T.Scene();
  scene.fog = new T.FogExp2(0x081420, 0.24);
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'low-power' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.65));
  host.append(renderer.domElement);
  const camera = new T.PerspectiveCamera(34, 1, 0.01, 18);
  camera.up.copy(Z);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.enablePan = false;
  controls.maxPolarAngle = PI / 2 - 0.03;
  controls.minDistance = 0.48;
  controls.maxDistance = 3.5;
  const light = (xyz, c, power) => child(scene, new T.DirectionalLight(c, power), xyz);
  light([-1, -2, 3], 0xf3f8ff, 2.65);
  light([1, 2, 1], 0xaeb7ff, 3);
  light([-2, 0.3, 0.4], 0x75eedf, 1.1);
  scene.add(new T.HemisphereLight(0xdde9ff, 0x526b95, 1.42));
  platform(scene);
  const arms = palette.map((_, i) => arm(scene, defs, i));
  const labels = arms.map((arm, i) => {
    const tag = document.createElement('div');
    tag.className = 'armTag';
    tag.style.setProperty('--sign', i ? 1 : -1);
    tag.style.color = i ? 'var(--b)' : 'var(--a)';
    tag.innerHTML = '<b>ARM ' + (i ? 'R' : 'L') + '</b><span></span>';
    host.append(tag);
    return tag;
  });
  const proj = new V();
  function labelArms() {
    const w = host.clientWidth,
      h = host.clientHeight;
    const positions = arms.map(({ elbow }, i) => {
      elbow.getWorldPosition(proj).project(camera);
      const x = ((1 + proj.x) * w) / 2,
        y = ((1 - proj.y) * h) / 2;
      const offset = i ? 1 : -1;
      const left = x + offset * 85 - 39,
        top = y - 64;
      const label = labels[i];
      label.hidden = w < 600 || proj.z > 1 || left < 6 || left > w - 84 || top < 55 || top > h - 90;
      label.style.transform = 'translate(' + left + 'px,' + top + 'px)';
      return { x, y };
    });
    if (positions[0].x >= positions[1].x - 35) labels.forEach((el) => (el.hidden = true));
  }
  const trails = group(scene);
  const position = (row) => arms.forEach((a) => a.set(row));
  const points = [[], []];
  const step = Math.max(1, Math.ceil(states.length / 500));
  for (let i = 0; i < states.length; i += step) {
    position(states[i]);
    arms.forEach((a, j) => points[j].push(a.tip.getWorldPosition(new V())));
  }
  points.forEach((p, side) => {
    if (p.length < 2) return;
    const geo = new T.BufferGeometry().setFromPoints(p);
    trails.add(
      new T.Line(
        geo,
        new T.LineBasicMaterial({ color: palette[side], transparent: true, opacity: 0.53 }),
      ),
    );
    trails.add(
      new T.Points(
        geo,
        new T.PointsMaterial({ color: palette[side], size: 0.004, transparent: true, opacity: 0.65 }),
      ),
    );
  });
  let preset = 'home',
    dirty = true,
    last = 0;
  controls.addEventListener('change', () => (dirty = true));
  function view(value) {
    preset = value;
    const r = Math.max(1, 1.9 / camera.aspect);
    controls.target.set(0, 0.14, 0.17);
    const eye = {
      home: [0.38, -1.22, 0.85],
      top: [0, -0.01, 1.52],
      front: [0, -1.57, 0.24],
      side: [1.52, 0, 0.42],
    }[preset];
    camera.position.fromArray(eye).multiplyScalar(r).add(controls.target);
    controls.update();
    dirty = true;
  }
  new ResizeObserver(() => {
    const w = host.clientWidth,
      h = host.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    view(preset);
  }).observe(host);
  function draw(now) {
    requestAnimationFrame(draw);
    if (now - last < 16 || !host.offsetWidth) return;
    controls.update();
    if (!dirty) return;
    renderer.render(scene, camera);
    labelArms();
    dirty = false;
    last = now;
  }
  view('home');
  requestAnimationFrame(draw);
  return {
    view,
    set(row) {
      position(row);
      labels.forEach(
        (tag, i) => (tag.lastChild.textContent = (row[i * 7 + 6] * 1000).toFixed(1) + ' mm'),
      );
      dirty = true;
    },
    trails(on) {
      trails.visible = on;
      dirty = true;
    },
  };
}
