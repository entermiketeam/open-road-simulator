// Open Road Simulator — browser client.
//
// All physics runs in Go on the server; this file only renders (WebGL2),
// reads input, plays synthesized audio and draws the HUD. Coordinates are
// the simulation's own: X forward, Y left, Z up, metres.
"use strict";

// ---------------------------------------------------------------- math --
const V = {
  add: (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]],
  sub: (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]],
  scale: (a, s) => [a[0] * s, a[1] * s, a[2] * s],
  dot: (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2],
  cross: (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]],
  len: (a) => Math.hypot(a[0], a[1], a[2]),
  norm: (a) => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; },
};
// Rotate vector v by quaternion q = [w, x, y, z].
function qrot(q, v) {
  const u = [q[1], q[2], q[3]];
  const t = V.scale(V.cross(u, v), 2);
  return V.add(V.add(v, V.scale(t, q[0])), V.cross(u, t));
}
function qaxis(axis, ang) { const s = Math.sin(ang / 2); return [Math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s]; }
function perspective(fovy, aspect, near, far) {
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  return new Float32Array([f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0]);
}
function lookAt(eye, target, up) {
  const z = V.norm(V.sub(eye, target));
  const x = V.norm(V.cross(up, z));
  const y = V.cross(z, x);
  return new Float32Array([x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0,
    -V.dot(x, eye), -V.dot(y, eye), -V.dot(z, eye), 1]);
}
function mul(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
    o[c * 4 + r] = s;
  }
  return o;
}
// Model matrix from translation, quaternion and per-axis scale.
function trs(t, q, s) {
  const [w, x, y, z] = q;
  const m = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y),
    2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x),
    2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
  return new Float32Array([m[0] * s[0], m[1] * s[0], m[2] * s[0], 0, m[3] * s[1], m[4] * s[1], m[5] * s[1], 0,
    m[6] * s[2], m[7] * s[2], m[8] * s[2], 0, t[0], t[1], t[2], 1]);
}
// Model matrix from basis columns.
function basis(t, X, Y, Z) {
  return new Float32Array([X[0], X[1], X[2], 0, Y[0], Y[1], Y[2], 0, Z[0], Z[1], Z[2], 0, t[0], t[1], t[2], 1]);
}
const IDENT = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
const lerpAngle = (a, b, t) => a + (((b - a + Math.PI * 3) % (Math.PI * 2)) - Math.PI) * t;

// --------------------------------------------------------------- WebGL --
const canvas = document.getElementById("view");
const gl = canvas.getContext("webgl2", { antialias: true });
if (!gl) document.getElementById("loading").textContent = "This browser does not support WebGL2.";

// Vertex layout: position(3) normal(3) colour(3) emissive(1).
const STRIDE = 10;
const VS = `#version 300 es
in vec3 aPos; in vec3 aNor; in vec3 aCol; in float aEmit;
in vec3 iOff; in vec3 iScale; in float iTint;
uniform mat4 uVP; uniform mat4 uModel; uniform float uInst;
out vec3 vNor; out vec3 vCol; out vec3 vWorld; out float vEmit;
void main() {
  vec3 p = aPos; vec3 c = aCol;
  if (uInst > 0.5) { p = aPos * iScale + iOff; c = aCol * iTint; }
  vec4 w = uModel * vec4(p, 1.0);
  vWorld = w.xyz; vNor = mat3(uModel) * aNor; vCol = c; vEmit = aEmit;
  gl_Position = uVP * w;
}`;
const FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vCol; in vec3 vWorld; in float vEmit;
uniform vec3 uSun; uniform vec3 uCam; uniform vec3 uFog; uniform float uFogK; uniform float uAlpha;
uniform vec3 uSunCol; uniform vec3 uAmb;      // time of day: sun/moon colour and sky ambient
uniform vec3 uHeadPos; uniform vec3 uHeadDir; uniform float uHeadOn; uniform float uHeadK;
uniform vec3 uLamps[8]; uniform int uLampN;   // nearby street lamps (night)
out vec4 outColor;
void main() {
  vec3 n = normalize(vNor);
  if (!gl_FrontFacing) n = -n;               // all geometry is two-sided
  float diff = max(dot(n, uSun), 0.0);
  float hemi = 0.5 + 0.5 * n.z;
  vec3 c = vCol * (uAmb * (0.18 + 0.32 * hemi) + uSunCol * 0.9 * diff);
  vec3 v = normalize(uCam - vWorld);
  float spec = uAlpha < 1.0 ? 0.6 : 0.12;     // glass and water are glossy
  c += spec * uSunCol * pow(max(dot(n, normalize(v + uSun)), 0.0), 48.0);
  if (uHeadOn > 0.5) {                        // the player's headlights
    vec3 L = vWorld - uHeadPos; float d = max(length(L), 0.3); vec3 l = L / d;
    float torch = step(1.5, uHeadOn);            // 2 = hand torch: weaker, cooler, wider
    float cone = smoothstep(mix(0.80, 0.86, torch), 0.97, dot(l, uHeadDir));
    vec3 tint = mix(vec3(1.0, 0.95, 0.85), vec3(0.75, 0.82, 0.9), torch);
    c += vCol * tint * cone * mix(42.0 * uHeadK, 9.0, torch) / (mix(6.0, 9.0, torch) + d * d) * (0.25 + 0.75 * max(dot(n, -l), 0.0));
  }
  for (int i = 0; i < 8; i++) {               // street lamps: warm pools of light
    if (i >= uLampN) break;
    vec3 L = uLamps[i] - vWorld; float d = length(L);
    float a = max(0.0, 1.0 - d / 20.0);
    c += vCol * vec3(1.0, 0.72, 0.42) * a * a * (0.35 + 0.65 * max(dot(n, L / max(d, 0.1)), 0.0)) * 1.4;
  }
  c = mix(c, vCol, clamp(vEmit, 0.0, 1.0));   // lights glow
  float f = 1.0 - exp(-length(uCam - vWorld) * uFogK);
  c = mix(c, uFog, clamp(f, 0.0, 1.0));
  outColor = vec4(pow(max(c, 0.0), vec3(1.0 / 2.2)), uAlpha);
}`;

function compile(type, src) {
  const s = gl.createShader(type);
  gl.shaderSource(s, src);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS));
["aPos", "aNor", "aCol", "aEmit", "iOff", "iScale", "iTint"].forEach((n, i) => gl.bindAttribLocation(prog, i, n));
gl.linkProgram(prog);
if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
const U = {};
for (const n of ["uVP", "uModel", "uSun", "uCam", "uFog", "uFogK", "uAlpha", "uInst", "uSunCol", "uAmb", "uHeadPos", "uHeadDir", "uHeadOn", "uHeadK", "uLamps", "uLampN"]) U[n] = gl.getUniformLocation(prog, n);

function makeMesh(data, indices, dynamic) {
  const m = { vao: gl.createVertexArray(), vbo: gl.createBuffer(), count: 0, indexed: !!indices };
  gl.bindVertexArray(m.vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, m.vbo);
  gl.bufferData(gl.ARRAY_BUFFER, data, dynamic ? gl.DYNAMIC_DRAW : gl.STATIC_DRAW);
  let off = 0;
  [3, 3, 3, 1].forEach((sz, i) => {
    gl.enableVertexAttribArray(i);
    gl.vertexAttribPointer(i, sz, gl.FLOAT, false, STRIDE * 4, off * 4);
    off += sz;
  });
  if (indices) {
    m.ibo = gl.createBuffer();
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, m.ibo);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    m.count = indices.length;
  } else {
    m.count = data.length / STRIDE;
  }
  gl.bindVertexArray(null);
  return m;
}
function updateMesh(m, data) {
  gl.bindBuffer(gl.ARRAY_BUFFER, m.vbo);
  gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW);
  m.count = data.length / STRIDE;
}
// Instanced mesh: per-instance offset(3), scale(3), tint(1).
function makeInstanced(mesh, inst) {
  gl.bindVertexArray(mesh.vao);
  const ib = gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER, ib);
  gl.bufferData(gl.ARRAY_BUFFER, inst, gl.STATIC_DRAW);
  [[4, 3, 0], [5, 3, 3], [6, 1, 6]].forEach(([loc, sz, off]) => {
    gl.enableVertexAttribArray(loc);
    gl.vertexAttribPointer(loc, sz, gl.FLOAT, false, 28, off * 4);
    gl.vertexAttribDivisor(loc, 1);
  });
  gl.bindVertexArray(null);
  mesh.instances = inst.length / 7;
  return mesh;
}
function drawMesh(m, model) {
  if (!m || m.count === 0) return;
  gl.uniformMatrix4fv(U.uModel, false, model || IDENT);
  gl.bindVertexArray(m.vao);
  if (m.instances) {
    gl.uniform1f(U.uInst, 1);
    gl.drawArraysInstanced(gl.TRIANGLES, 0, m.count, m.instances);
    gl.uniform1f(U.uInst, 0);
  } else if (m.indexed) gl.drawElements(gl.TRIANGLES, m.count, gl.UNSIGNED_INT, 0);
  else gl.drawArrays(gl.TRIANGLES, 0, m.count);
}

// Geometry builder: appends flat triangles.
class Builder {
  constructor() { this.a = []; }
  v(p, n, c, e) { this.a.push(p[0], p[1], p[2], n[0], n[1], n[2], c[0], c[1], c[2], e || 0); }
  tri(p0, p1, p2, col, n, e) {
    n = n || V.norm(V.cross(V.sub(p1, p0), V.sub(p2, p0)));
    this.v(p0, n, col, e); this.v(p1, n, col, e); this.v(p2, n, col, e);
  }
  quad(p0, p1, p2, p3, col, n, e) { this.tri(p0, p1, p2, col, n, e); this.tri(p0, p2, p3, col, n, e); }
  build() { return new Float32Array(this.a); }
}
const BOX_FACES = [[[1, 0, 0], [[1, -1, -1], [1, 1, -1], [1, 1, 1], [1, -1, 1]]],
[[-1, 0, 0], [[-1, 1, -1], [-1, -1, -1], [-1, -1, 1], [-1, 1, 1]]],
[[0, 1, 0], [[1, 1, -1], [-1, 1, -1], [-1, 1, 1], [1, 1, 1]]],
[[0, -1, 0], [[-1, -1, -1], [1, -1, -1], [1, -1, 1], [-1, -1, 1]]],
[[0, 0, 1], [[-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]]],
[[0, 0, -1], [[-1, 1, -1], [1, 1, -1], [1, -1, -1], [-1, -1, -1]]]];
function addBox(b, c, h, q, col, e) {
  const P = (x, y, z) => V.add(c, qrot(q, [x * h[0], y * h[1], z * h[2]]));
  for (const [n, vs] of BOX_FACES) {
    const pts = vs.map(v => P(v[0], v[1], v[2]));
    b.quad(pts[0], pts[1], pts[2], pts[3], col, qrot(q, n), e);
  }
}
// Cylinder along local Y (radius r, half length hl), oriented by q.
function addCylY(b, c, r, hl, q, col, e, seg = 12) {
  const P = (x, y, z) => V.add(c, qrot(q, [x, y, z]));
  for (let i = 0; i < seg; i++) {
    const a0 = i / seg * 2 * Math.PI, a1 = (i + 1) / seg * 2 * Math.PI;
    const c0 = [Math.cos(a0) * r, Math.sin(a0) * r], c1 = [Math.cos(a1) * r, Math.sin(a1) * r];
    const n0 = qrot(q, [Math.cos(a0), 0, Math.sin(a0)]), n1 = qrot(q, [Math.cos(a1), 0, Math.sin(a1)]);
    const p00 = P(c0[0], -hl, c0[1]), p01 = P(c0[0], hl, c0[1]), p10 = P(c1[0], -hl, c1[1]), p11 = P(c1[0], hl, c1[1]);
    b.v(p00, n0, col, e); b.v(p10, n1, col, e); b.v(p11, n1, col, e);
    b.v(p00, n0, col, e); b.v(p11, n1, col, e); b.v(p01, n0, col, e);
    b.tri(P(0, hl, 0), p01, p11, col, qrot(q, [0, 1, 0]), e);
    b.tri(P(0, -hl, 0), p10, p00, col, qrot(q, [0, -1, 0]), e);
  }
}
// Torus around local Y.
function addRing(b, c, R, r, q, col, seg = 20) {
  const pt = (u, v) => {
    const a = u / seg * 2 * Math.PI, t = v / 6 * 2 * Math.PI;
    const n = [Math.cos(a) * Math.cos(t), Math.sin(t), Math.sin(a) * Math.cos(t)];
    return [V.add(c, qrot(q, [Math.cos(a) * (R + r * Math.cos(t)), r * Math.sin(t), Math.sin(a) * (R + r * Math.cos(t))])), qrot(q, n)];
  };
  for (let i = 0; i < seg; i++) for (let j = 0; j < 6; j++) {
    const [p0, n0] = pt(i, j), [p1, n1] = pt(i + 1, j), [p2, n2] = pt(i + 1, j + 1), [p3, n3] = pt(i, j + 1);
    b.v(p0, n0, col); b.v(p1, n1, col); b.v(p2, n2, col);
    b.v(p0, n0, col); b.v(p2, n2, col); b.v(p3, n3, col);
  }
}
function addSphere(b, c, r, col, e) {
  const seg = 8;
  const pt = (u, v) => {
    const a = u / seg * 2 * Math.PI, t = v / (seg / 2) * Math.PI - Math.PI / 2;
    const n = [Math.cos(a) * Math.cos(t), Math.sin(a) * Math.cos(t), Math.sin(t)];
    return [V.add(c, V.scale(n, r)), n];
  };
  for (let i = 0; i < seg; i++) for (let j = 0; j < seg / 2; j++) {
    const [p0, n0] = pt(i, j), [p1, n1] = pt(i + 1, j), [p2, n2] = pt(i + 1, j + 1), [p3, n3] = pt(i, j + 1);
    b.v(p0, n0, col, e); b.v(p1, n1, col, e); b.v(p2, n2, col, e);
    b.v(p0, n0, col, e); b.v(p2, n2, col, e); b.v(p3, n3, col, e);
  }
}
// Vertical cylinder / cone standing on base (world props).
function addPost(b, base, r, rTop, h, col, seg = 10) {
  for (let i = 0; i < seg; i++) {
    const a0 = i / seg * Math.PI * 2, a1 = (i + 1) / seg * Math.PI * 2;
    const d0 = [Math.cos(a0), Math.sin(a0)], d1 = [Math.cos(a1), Math.sin(a1)];
    const p = (d, rr, z) => [base[0] + d[0] * rr, base[1] + d[1] * rr, base[2] + z];
    const slope = (r - rTop) / h;
    const n0 = V.norm([d0[0], d0[1], slope]), n1 = V.norm([d1[0], d1[1], slope]);
    b.v(p(d0, r, 0), n0, col); b.v(p(d1, r, 0), n1, col); b.v(p(d1, rTop, h), n1, col);
    if (rTop > 0) {
      b.v(p(d0, r, 0), n0, col); b.v(p(d1, rTop, h), n1, col); b.v(p(d0, rTop, h), n0, col);
      b.tri(p(d0, rTop, h), p(d1, rTop, h), [base[0], base[1], base[2] + h], col, [0, 0, 1]);
    }
  }
}
// Unit tire (radius 1, width 1, axle = local Y).
function tireMesh() {
  const wheel = new Builder(), T = [0.03, 0.03, 0.03];
  for (let i = 0; i < 20; i++) {
    const a0 = i / 20 * Math.PI * 2, a1 = (i + 1) / 20 * Math.PI * 2;
    const c0 = [Math.cos(a0), 0, Math.sin(a0)], c1 = [Math.cos(a1), 0, Math.sin(a1)];
    const at = (c, y, s) => [c[0] * s, y, c[2] * s];
    wheel.quad(at(c0, -0.5, 1), at(c1, -0.5, 1), at(c1, 0.5, 1), at(c0, 0.5, 1), T, V.norm(V.add(c0, c1)));
    for (const y of [-0.5, 0.5]) wheel.tri([0, y, 0], at(c0, y, 1), at(c1, y, 1), [0.06, 0.06, 0.06], [0, Math.sign(y), 0]);
  }
  return makeMesh(wheel.build());
}

// --------------------------------------------------------------- state --
const SETTINGS_KEY = "openroad-settings";
const state = {
  catalog: null, terrain: null, terrainMesh: null, propsMesh: null, treeMesh: null, waterMesh: null, boundaryMesh: null, spawns: [],
  mapVersion: -1, frame: null, topo: {}, dyn: {}, tire: null, meshCache: new Map(),
  camMode: 0, chaseYaw: null, look: { yaw: 0, pitch: 0, idle: 0 }, free: { pos: [0, 0, 5], yaw: 0, pitch: -0.2 },
  keys: {}, cmds: [], menuOpen: false, inFlight: false, lastTime: performance.now(), clutch: 0,
  fps: { frames: 0, since: performance.now(), value: 0 },
  settings: Object.assign({ fps: true, help: true, strength: 0, keys: {}, paint: "factory", exhaust: "off",
    traffic: { enabled: false, density: "medium", max: 10, variety: "normal", speed: "normal", respawn: true } },
    JSON.parse(localStorage.getItem(SETTINGS_KEY) || "{}")),
  // Interaction mode (O): hover target, active grab, grab distance, pending messages.
  interact: { on: false, hover: null, holding: false, dist: 6, msgs: [], mouse: [0, 0], lastCam: null },
  sky: null, lamps: [], lampMesh: null, particles: [], toasts: [],
  walkLook: { yaw: 0, pitch: 0, bob: 0, was: false },
  signal: { side: null, t0: 0, player: null }, // turn signal: "left" | "right" | null
  beacons: false,                              // fire engine emergency lights (N)
  // Lighting channels, intensity 0-9 each; sel is the channel the number
  // keys adjust. popup: pod position 0..1.
  lights: Object.assign({ sel: null, popup: 0, level: { head: 6, high: 0, rear: 6, dome: 0, dash: 6, extra: 0 } },
    JSON.parse(localStorage.getItem("orsim.lights") || "{}"), { sel: "head", popup: 0 }),
  showroom: { open: false },
  garage: { open: false, sel: 0 },             // vehicle selection menu (J)
};
// Any full-screen menu open: driving and walking input pause.
const uiOpen = () => state.menuOpen || state.garage.open || state.showroom.open || !!(state.campaignUI && state.campaignUI.screen);
const FOREST = "forgotten_forest";
// On foot: on any map (frame.onfoot), and in the Forest mode (forest.walker).
const walkerOf = () => state.frame && (state.frame.onfoot || (state.frame.forest && state.frame.forest.walker));
const walking = () => !!walkerOf();
// Configurable controls: action -> key code (defaults; overrides in settings.keys).
const DEFAULT_KEYS = {
  interact: "KeyO", dummy: "KeyM", camera: "KeyC", recover: "KeyR", respawn: "Backspace",
  shiftUp: "KeyE", shiftDown: "KeyQ", park: "KeyG", pause: "KeyP", fps: "KeyF", help: "F1",
  automatic: "KeyT", diffLock: "Semicolon", lights: "KeyL", rotateLeft: "KeyQ", rotateRight: "KeyE",
  strengthDown: "BracketLeft", strengthUp: "BracketRight", wholeVehicle: "ShiftLeft",
  enterExit: "Enter", repair: "KeyB", seatDummy: "KeyV",
  signalLeft: "KeyZ", signalRight: "KeyX", horn: "KeyH", garage: "KeyJ", ignition: "KeyI",
  hitch: "KeyK", emergency: "KeyN", lightSelect: "KeyU", refuel: "KeyY",
  nitro: "Backquote", hazard: "Quote", plane: "F2",
};
const KEY_LABELS = {
  interact: "Interaction mode", dummy: "Spawn crash test dummy", camera: "Change camera", recover: "Recover vehicle",
  respawn: "Respawn", shiftUp: "Shift up", shiftDown: "Shift down", park: "Park a crash target", pause: "Pause physics",
  fps: "FPS counter", help: "Controls help", automatic: "Auto / manual gearbox", diffLock: "Diff lock",
  rotateLeft: "Rotate held object left", rotateRight: "Rotate held object right",
  strengthDown: "Pull strength −", strengthUp: "Pull strength +", wholeVehicle: "Grab whole vehicle (hold)",
  enterExit: "Get out of / into a vehicle", repair: "Repair ghost car (hold)",
  seatDummy: "Dummy in driver's seat (Shift: next seat)",
  signalLeft: "Left turn signal", signalRight: "Right turn signal", horn: "Horn (hold)",
  garage: "Vehicle selection", ignition: "Ignition on / off",
  hitch: "Hitch / unhitch trailer (trucks)", emergency: "Emergency lights (fire engine)",
  lightSelect: "Select lighting channel (then 0-9 sets intensity)",
  lights: "Headlights on / off (Shift: high beams)",
  refuel: "Refuel (hold, stopped at a pump)",
  nitro: "Nitro on / off (Ё)", hazard: "Hazard lights on / off (Э)",
  plane: "Plane (on a map with a runway)",
};
const key = a => state.settings.keys[a] || DEFAULT_KEYS[a];
// Fuel use multiplier. Realistic consumption (×1) barely moves the gauge
// in a game session, so the default is the 6× game rate; saves from before
// that default (fuelRateV unset, realistic was the default) move to it.
function fuelRate() {
  const S = state.settings;
  if (S.fuelRateV !== 2) { if (S.fuelRate === undefined || S.fuelRate === 1) S.fuelRate = 6; S.fuelRateV = 2; saveSettings(); }
  return S.fuelRate;
}
function saveSettings() { localStorage.setItem(SETTINGS_KEY, JSON.stringify(state.settings)); }
const CAMERAS = ["Chase", "Cockpit", "Hood", "Free"];
// Skin materials (see sim/vehicle/parts.go): paint, glass, trim, underbody,
// headlight, taillight, interior, engine bay.
function matColor(topo, m) {
  switch (m) {
    case 0: return topo.color;
    case 2: return [0.03, 0.03, 0.03];
    case 3: return [0.02, 0.02, 0.02];
    case 4: return [1, 0.95, 0.8];
    case 5: return [0.7, 0.02, 0.02];
    case 6: return topo.interior || [0.1, 0.1, 0.1];
    default: return [0.07, 0.07, 0.075];
  }
}
// Cached small meshes keyed by a string (tinted unit shapes, rims).
function cached(key, build) {
  let m = state.meshCache.get(key);
  if (!m) { const b = new Builder(); build(b); m = makeMesh(b.build()); state.meshCache.set(key, m); }
  return m;
}

async function getJSON(url) { return (await fetch(url)).json(); }

// ------------------------------------------------------------- terrain --
async function loadTerrain() {
  const buf = await (await fetch("/api/terrain")).arrayBuffer();
  const dv = new DataView(buf);
  const nx = dv.getInt32(0, true), ny = dv.getInt32(4, true);
  const cell = dv.getFloat32(8, true), ox = dv.getFloat32(12, true), oy = dv.getFloat32(16, true);
  const H = new Float32Array(buf, 20, nx * ny);
  const cells = (nx - 1) * (ny - 1);
  const S = new Uint8Array(buf, 20 + nx * ny * 4, cells);
  let wOff = 20 + nx * ny * 4 + cells;
  wOff += (4 - wOff % 4) % 4;
  const W = buf.byteLength >= wOff + cells * 4 ? new Float32Array(buf, wOff, cells) : null;
  state.terrain = { nx, ny, cell, ox, oy, H, S, W };

  const colors = state.catalog.surfaces.map(s => s.color);
  const h = (i, j) => H[Math.min(Math.max(j, 0), ny - 1) * nx + Math.min(Math.max(i, 0), nx - 1)];
  const data = new Float32Array(nx * ny * STRIDE);
  for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) {
    const n = V.norm([-(h(i + 1, j) - h(i - 1, j)) / (2 * cell), -(h(i, j + 1) - h(i, j - 1)) / (2 * cell), 1]);
    const s = S[Math.min(j, ny - 2) * (nx - 1) + Math.min(i, nx - 2)];
    const c = colors[s] || [0.2, 0.2, 0.2];
    const noise = 0.85 + 0.3 * (Math.abs((i * 73856093) ^ (j * 19349663)) % 1000 / 1000);
    data.set([ox + i * cell, oy + j * cell, h(i, j), n[0], n[1], n[2], c[0] * noise, c[1] * noise, c[2] * noise, 0], (j * nx + i) * STRIDE);
  }
  const idx = new Uint32Array(cells * 6);
  let p = 0;
  for (let j = 0; j < ny - 1; j++) for (let i = 0; i < nx - 1; i++) {
    const v00 = j * nx + i, v10 = v00 + 1, v01 = v00 + nx, v11 = v01 + 1;
    idx.set([v00, v10, v11, v00, v11, v01], p); // same diagonal as the physics
    p += 6;
  }
  state.terrainMesh = makeMesh(data, idx);
  // Water surface: a quad per wet cell.
  state.waterMesh = null;
  if (W) {
    const b = new Builder(), col = [0.05, 0.2, 0.3];
    for (let j = 0; j < ny - 1; j++) for (let i = 0; i < nx - 1; i++) {
      const w = W[j * (nx - 1) + i];
      if (w !== w) continue;
      const x0 = ox + i * cell, y0 = oy + j * cell;
      b.quad([x0, y0, w], [x0 + cell, y0, w], [x0 + cell, y0 + cell, w], [x0, y0 + cell, w], col, [0, 0, 1]);
    }
    if (b.a.length) state.waterMesh = makeMesh(b.build());
  }
}

// Terrain height at (x, y) — identical interpolation to the Go heightfield.
function groundHeight(x, y) {
  const t = state.terrain;
  if (!t) return 0;
  const gx = Math.min(Math.max((x - t.ox) / t.cell, 0), t.nx - 1.0001);
  const gy = Math.min(Math.max((y - t.oy) / t.cell, 0), t.ny - 1.0001);
  const i = Math.floor(gx), j = Math.floor(gy), fx = gx - i, fy = gy - j;
  const H = (a, b) => t.H[b * t.nx + a];
  const h00 = H(i, j), h10 = H(i + 1, j), h01 = H(i, j + 1), h11 = H(i + 1, j + 1);
  return fx >= fy ? h00 + (h10 - h00) * fx + (h11 - h10) * fy : h00 + (h11 - h01) * fx + (h01 - h00) * fy;
}

// addWindows puts rows of glazed windows, each in a light frame, on the
// walls of a building box: a row per storey (3.2 m), one every ~3 m along
// the wall, flat panes just proud of the wall (two triangles each, so a
// whole city stays light).
function addWindows(b, box, wallCol) {
  const q = box.q, c = box.c, h = box.h;
  const glass = [0.13, 0.17, 0.23], frame = V.scale(wallCol, 1.35);
  const ax = [qrot(q, [1, 0, 0]), qrot(q, [0, 1, 0]), qrot(q, [0, 0, 1])];
  const up = ax[2];
  for (const [ni, ui] of [[0, 1], [1, 0]]) for (const s of [1, -1]) {
    const n = V.scale(ax[ni], s), u = ax[ui], hw = h[ui], hd = h[ni];
    const cols = Math.min(10, Math.floor(2 * hw / 3));
    if (cols < 1) continue;
    const storeys = Math.min(12, Math.max(2 * h[2] >= 2.6 ? 1 : 0, Math.floor((2 * h[2] - 1.0) / 3.2))); // a cottage still gets its row
    for (let f = 0; f < storeys; f++) {
      const z = -h[2] + 1.0 + f * 3.2 + 0.7; // the window's centre height on this storey
      for (let k = 0; k < cols; k++) {
        const y = -hw + (k + 0.5) * (2 * hw / cols);
        const at = (du, dz, out) => V.add(V.add(V.add(c, V.scale(n, hd + out)), V.scale(u, y + du)), V.scale(up, z + dz));
        const pane = (w2, h2, out, col) => b.quad(at(-w2 * s, -h2, out), at(w2 * s, -h2, out), at(w2 * s, h2, out), at(-w2 * s, h2, out), col, n);
        pane(0.62, 0.78, 0.02, frame); // frame
        pane(0.52, 0.68, 0.03, glass); // glass
      }
    }
  }
}

async function loadProps() {
  const props = await getJSON("/api/props");
  const KIND = {
    wall: [0.45, 0.45, 0.43], ramp: [0.5, 0.5, 0.5], curb: [0.62, 0.62, 0.6], bump: [0.75, 0.6, 0.05],
    platform: [0.42, 0.42, 0.4], barrier: [0.8, 0.8, 0.78], rock: [0.3, 0.29, 0.27], roof: [0.45, 0.16, 0.1],
    rail: [0.7, 0.7, 0.72], bridge: [0.5, 0.48, 0.45],
  };
  const b = new Builder(), bnd = new Builder();
  for (const box of props.boxes || []) {
    if (box.kind === "boundary") { addBox(bnd, box.c, box.h, box.q, [0.6, 0.8, 1.0]); continue; }
    let col = KIND[box.kind] || [0.5, 0.5, 0.5];
    const k = Math.abs(Math.sin(box.c[0] * 12.9898 + box.c[1] * 78.233)) % 1;
    if (box.kind === "building") col = [0.45 + 0.25 * k, 0.42 + 0.2 * k, 0.38 + 0.12 * (1 - k)];
    if (box.kind === "container") col = [[0.6, 0.15, 0.08], [0.1, 0.3, 0.55], [0.15, 0.45, 0.2], [0.75, 0.55, 0.1]][Math.floor(k * 4)];
    addBox(b, box.c, box.h, box.q, col);
    if (box.kind === "building") addWindows(b, box, col);
  }
  // Trees are instanced: one unit tree (trunk + canopy), per-tree offset/scale/tint.
  const inst = [], lamps = [];
  for (const c of props.cylinders || []) {
    if (c.kind === "tree") {
      const shade = 0.75 + 0.5 * (Math.abs(Math.sin(c.base[0] * 3.1 + c.base[1] * 7.7)) % 1);
      inst.push(c.base[0], c.base[1], c.base[2], c.r, c.r, c.h, shade);
    } else {
      addPost(b, c.base, c.r, c.r, c.h, c.kind === "pole" ? [0.35, 0.35, 0.38] : [0.6, 0.58, 0.55], 10);
      if (c.kind === "pole" && c.h > 6.5) lamps.push([c.base[0], c.base[1], c.base[2] + c.h - 0.3]); // street light
    }
  }
  state.lamps = lamps;
  const lb = new Builder(); // lamp heads, drawn glowing at night
  for (const l of lamps) addBox(lb, [l[0], l[1], l[2] + 0.15], [0.35, 0.2, 0.08], [1, 0, 0, 0], [1.0, 0.85, 0.55], 1);
  state.lampMesh = lamps.length ? makeMesh(lb.build()) : null;
  // Painted road markings: lane lines, crossings, start lines, kerbs.
  const mk = props.markings || [], mb = new Builder();
  const MCOL = [[0.8, 0.8, 0.76], [0.8, 0.6, 0.08], [0.65, 0.05, 0.04], [0.1, 0.25, 0.7]];
  for (let i = 0; i + 7 < mk.length; i += 8) {
    const a = [mk[i], mk[i + 1], mk[i + 2]], b = [mk[i + 3], mk[i + 4], mk[i + 5]], w = mk[i + 6] / 2;
    const d = V.sub(b, a), l = Math.hypot(d[0], d[1]);
    if (l < 1e-3) continue;
    const sx = -d[1] / l * w, sy = d[0] / l * w;
    mb.quad([a[0] + sx, a[1] + sy, a[2]], [a[0] - sx, a[1] - sy, a[2]], [b[0] - sx, b[1] - sy, b[2]], [b[0] + sx, b[1] + sy, b[2]], MCOL[mk[i + 7]] || MCOL[0], [0, 0, 1]);
  }
  state.markMesh = mb.a.length ? makeMesh(mb.build()) : null;
  state.propsMesh = makeMesh(b.build());
  state.boundaryMesh = bnd.a.length ? makeMesh(bnd.build()) : null;
  state.treeMesh = null;
  if (inst.length) {
    const t = new Builder();
    addPost(t, [0, 0, 0], 1, 0.7, 1, [0.16, 0.1, 0.05], 7); // trunk (scaled by r, h)
    addPost(t, [0, 0, 0.3], 6.5, 0, 0.75, [0.05, 0.17, 0.05], 8); // canopy
    state.treeMesh = makeInstanced(makeMesh(t.build()), new Float32Array(inst));
  }
  state.spawns = props.spawns || [];
}

// ------------------------------------------------------------ vehicles --
// Topology: skin triangles plus decor items prebuilt in rest coordinates.
async function topology(def) {
  if (state.topo[def]) return state.topo[def];
  state.topo[def] = "loading";
  const t = await getJSON("/api/topology?def=" + encodeURIComponent(def));
  t.restFrame = t.anchors.map(a => anchorFrame(t.rest, a));
  // Components removed in this configuration: their nodes and hidden
  // (window) triangles, for previews of the rest pose.
  t.removedSet = new Set(t.removed || []);
  if ((t.hidden || []).length) { const v = Array(t.tris.length / 3).fill("1"); for (const i of t.hidden) v[i] = "0"; t.restVis = v.join(""); }
  t.items = t.decor.map(d => {
    const b = new Builder(), e = d.m === "emit" ? 1 : 0;
    switch (d.s) {
      case "box": addBox(b, [0, 0, 0], d.h, d.q, d.col, e); break;
      case "cyl": addCylY(b, [0, 0, 0], d.h[0], d.h[1], d.q, d.col, e, d.h[0] > 0.1 ? 16 : 10); break;
      case "ring": addRing(b, [0, 0, 0], d.h[0], d.h[1], d.q, d.col); break;
      case "sphere": addSphere(b, [0, 0, 0], d.h[0], d.col, e); break;
    }
    const it = { d, verts: new Float32Array(b.a), glass: d.m === "glass" };
    if (d.l && t.lattices && t.lattices[d.l - 1]) it.w = latticeWeights(t.rest, t.lattices[d.l - 1], it.verts, d.c);
    return it;
  });
  state.topo[def] = t;
  return t;
}

// Deformable decor (engine castings): each item of a lattice moves with its
// anchor's rigid transform plus the trilinear blend of how far the eight
// cage nodes have moved off that rigid motion (see vehicle.Lattice), so a
// block or head crushed in the physics is drawn crushed. Weights are the
// cage coordinates of every rest vertex, found once by Newton iteration.
function latticeWeights(rest, lat, verts, c) {
  const R = lat.n.map(i => [rest[i * 3], rest[i * 3 + 1], rest[i * 3 + 2]]), o = lat.o || [0, 0, 0];
  const n = verts.length / STRIDE, w = new Float32Array(n * 8);
  const N = (u, v, s) => { const r = []; for (let i = 0; i < 8; i++) r.push((i & 1 ? u : 1 - u) * (i & 2 ? v : 1 - v) * (i & 4 ? s : 1 - s)); return r; };
  for (let k = 0; k < n; k++) {
    const q = [verts[k * STRIDE] + c[0] - o[0], verts[k * STRIDE + 1] + c[1] - o[1], verts[k * STRIDE + 2] + c[2] - o[2]];
    let u = 0.5, v = 0.5, s = 0.5;
    for (let it = 0; it < 10; it++) {
      const f = [-q[0], -q[1], -q[2]], du = [0, 0, 0], dv = [0, 0, 0], ds = [0, 0, 0];
      for (let i = 0; i < 8; i++) {
        const a = i & 1 ? u : 1 - u, b = i & 2 ? v : 1 - v, e = i & 4 ? s : 1 - s;
        const sa = i & 1 ? 1 : -1, sb = i & 2 ? 1 : -1, se = i & 4 ? 1 : -1;
        for (let j = 0; j < 3; j++) {
          f[j] += a * b * e * R[i][j];
          du[j] += sa * b * e * R[i][j]; dv[j] += a * sb * e * R[i][j]; ds[j] += a * b * se * R[i][j];
        }
      }
      const det = V.dot(du, V.cross(dv, ds));
      if (Math.abs(det) < 1e-12) break;
      // Solve J·d = f (Cramer) and step.
      const d0 = V.dot(f, V.cross(dv, ds)) / det, d1 = V.dot(du, V.cross(f, ds)) / det, d2 = V.dot(du, V.cross(dv, f)) / det;
      u -= d0; v -= d1; s -= d2;
      if (Math.abs(d0) + Math.abs(d1) + Math.abs(d2) < 1e-6) break;
    }
    // Far outside the cage, keep the edge's motion instead of extrapolating it.
    const cl = x => Math.min(1.25, Math.max(-0.25, isFinite(x) ? x : 0.5));
    const ww = N(cl(u), cl(v), cl(s));
    for (let i = 0; i < 8; i++) w[k * 8 + i] = ww[i];
  }
  return w;
}
// latticeResidual: how far each cage node is off the anchor's rigid motion
// (null when part of the cage is gone: the item is then drawn rigid).
function latticeResidual(topo, nodes, present, li, rf, cf) {
  const lat = topo.lattices[li], r = [];
  for (const i of lat.n) {
    if (!present(i)) return null;
    const p = xform(rf, cf, [topo.rest[i * 3], topo.rest[i * 3 + 1], topo.rest[i * 3 + 2]]);
    let d = [nodes[i * 3] - p[0], nodes[i * 3 + 1] - p[1], nodes[i * 3 + 2] - p[2]];
    const m = V.len(d);
    if (m > 0.3) d = V.scale(d, 0.3 / m); // a component hanging by a thread is not stretched across the bay
    r.push(d);
  }
  return r;
}

// anchorFrame returns origin + orthonormal basis of an anchor's three nodes.
function anchorFrame(nodes, a) {
  const p = i => [nodes[a[i] * 3], nodes[a[i] * 3 + 1], nodes[a[i] * 3 + 2]];
  const p0 = p(0), e1 = V.norm(V.sub(p(1), p0));
  const e3 = V.norm(V.cross(e1, V.sub(p(2), p0)));
  return { o: p0, e1, e2: V.cross(e3, e1), e3 };
}
// Map a rest-space point / direction through (rest frame -> current frame).
function xform(rf, cf, v) {
  const d = V.sub(v, rf.o);
  const l = [V.dot(d, rf.e1), V.dot(d, rf.e2), V.dot(d, rf.e3)];
  return [cf.o[0] + cf.e1[0] * l[0] + cf.e2[0] * l[1] + cf.e3[0] * l[2],
  cf.o[1] + cf.e1[1] * l[0] + cf.e2[1] * l[1] + cf.e3[1] * l[2],
  cf.o[2] + cf.e1[2] * l[0] + cf.e2[2] * l[1] + cf.e3[2] * l[2]];
}
function xdir(rf, cf, v) {
  const l = [V.dot(v, rf.e1), V.dot(v, rf.e2), V.dot(v, rf.e3)];
  return V.add(V.add(V.scale(cf.e1, l[0]), V.scale(cf.e2, l[1])), V.scale(cf.e3, l[2]));
}

// Interior animation from telemetry: steering wheel, needles, pedals.
const beaconLit = tag => { const t = performance.now() / 1000 * 2.6; return (Math.floor(t) % 2 === 0) === (tag === "beacon_a") && (t % 1) < 0.75; };
function animation(d, tele, steer, veh) {
  switch (d.t) {
    case "steer": return { rot: -steer * 14 };
    case "needle_rpm": return tele ? { rot: 2.2 - 4.4 * Math.min(tele.rpm / ((tele.redline || 6000) * 1.15), 1), scale: Math.max(0.15, lightK("dash")) } : null;
    case "needle_fuel": return tele && tele.tank ? { rot: 1.2 - 2.4 * tele.fuel / tele.tank, scale: Math.max(0.15, lightK("dash")) } : null;
    case "needle_speed": return tele ? { rot: 2.2 - 4.4 * Math.min(Math.abs(tele.speed) * 3.6 / 240, 1), scale: Math.max(0.15, lightK("dash")) } : null;
    case "pedal_throttle": return tele ? { move: -0.06 * tele.throttle } : null;
    case "pedal_brake": return tele ? { move: -0.06 * tele.brake } : null;
    case "pedal_clutch": return tele ? { move: -0.06 * tele.clutch } : null;
    case "fan": return tele ? { rot: state.fanAngle } : null; // engine cooling fans turn with the engine
    case "signal_l": return { dim: !(tele && signalLit("left")) };
    case "signal_r": return { dim: !(tele && signalLit("right")) };
    case "beacon_a": case "beacon_b": return { dim: !(tele && state.beacons && beaconLit(d.t)) };
    case "jockey": return veh && veh.towing ? { move: 0.32 } : null; // wound up while on the hitch
    // Lamps follow each vehicle's own light switch (see headKOf).
    case "lamp_head": return { scale: headKOf(veh) };
    case "popup": return { rot: -1.45 * popupOf(veh) };
    case "popup_lens": return { rot: -1.45 * popupOf(veh), scale: popupOf(veh) > 0.95 ? headKOf(veh) : 0 };
    case "lamp_rear": return tele ? { scale: Math.max(lightK("rear"), tele.brake > 0.05 ? 1.5 : 0) } : { scale: lightsOf(veh).head ? 1 : 0.12 }; // brake lights
    case "lamp_dome": return tele ? { scale: lightK("dome") * 1.8, emit: lightK("dome") > 0 } : null;
    case "lamp_extra": return tele ? { scale: lightK("extra") } : null;
    // Dump truck control buttons: pushed in while pressed, lit while their
    // movement runs, brighter under the cursor of a player who can reach them.
    case "btn_raise": case "btn_lower": {
      const i = d.t === "btn_raise" ? 0 : 1, tp = veh && veh.tip;
      if (!tp) return { scale: 0.6 };
      const run = tp.cmd === (i === 0 ? 1 : -1), hot = state.btnHover && state.btnHover.id === veh.id && state.btnHover.i === i;
      return { move: tp.pressed[i] > 0 || run ? 0.012 : 0, scale: run ? 1.5 : hot ? 1.1 : 0.55 };
    }
  }
  return null;
}

// Build a vehicle (or debris) mesh: skin + decor for the nodes present.
// Opaque geometry goes to `out`, glass to `glass`.
// rustColor: worn, chalky paint with rust coming through, most of all low
// down (sills, arches) and in scattered patches higher up. Per triangle,
// always the same pattern.
function rustColor(col, t, z) {
  const h = ((t * 2654435761) >>> 0) % 1000 / 1000, h2 = ((t * 40503 + 7) >>> 0) % 1000 / 1000;
  const low = z < 0.75 ? 0.55 : z < 1.0 ? 0.25 : 0.12;
  if (h < low) return h2 < 0.5 ? [0.3, 0.12, 0.04] : [0.42, 0.19, 0.06];
  const fade = 0.8 + 0.35 * h2; // patchy, sun-bleached paint
  return [Math.min(1, col[0] * fade + 0.04), Math.min(1, col[1] * fade + 0.03), Math.min(1, col[2] * fade + 0.03)];
}
function buildVehicle(topo, nodes, present, vis, out, glass, tele, steer, hl, veh, liv, decal) {
  // hl: null | {all:true} | {part:index} — highlighted for interaction mode.
  const hlNode = i => hl && (hl.all || (hl.part >= 0 && topo.nodePart[i] === hl.part && topo.bolt[i] === "1"));
  const tris = topo.tris;
  for (let t = 0; t < tris.length / 3; t++) {
    const ia = tris[t * 3], ib = tris[t * 3 + 1], ic = tris[t * 3 + 2];
    if (!present(ia) || !present(ib) || !present(ic)) continue;
    if (vis && vis[t] === "0") continue;
    const A = [nodes[ia * 3], nodes[ia * 3 + 1], nodes[ia * 3 + 2]];
    const B = [nodes[ib * 3], nodes[ib * 3 + 1], nodes[ib * 3 + 2]];
    const C = [nodes[ic * 3], nodes[ic * 3 + 1], nodes[ic * 3 + 2]];
    const n = V.norm(V.cross(V.sub(B, A), V.sub(C, A)));
    const m = topo.mats[t];
    if (m === 8) continue; // deck over the engine bay: the hood covers it; without the hood, the engine shows
    if (m === 1) { // translucent windows
      glass.push(...A, ...n, 0.15, 0.2, 0.25, 0, ...B, ...n, 0.15, 0.2, 0.25, 0, ...C, ...n, 0.15, 0.2, 0.25, 0);
      continue;
    }
    let col = m === 0 && liv ? liveryColor(liv, topo, topo.triPart[t]) : matColor(topo, m);
    if (topo.rust && m === 0 && !liv) col = rustColor(col, t, topo.rest[ia * 3 + 2]); // the Rust Bucket's worn paint
    if (hl && (hlNode(ia) || hlNode(ib) || hlNode(ic))) col = tint(col, hl.all ? 0.35 : 0.65);
    out.push(...A, ...n, ...col, 0, ...B, ...n, ...col, 0, ...C, ...n, ...col, 0);
  }
  if (decal) decalTris(topo, nodes, present, vis, decal); // drawn layers of the livery
  const frames = [], lres = [];
  if (veh && veh.far) return; // distant vehicles: skin only (no cabin, engine or trim detail)
  for (const it of topo.items) {
    const ai = it.d.a, a = topo.anchors[ai];
    if (!present(a[0]) || !present(a[1]) || !present(a[2])) continue;
    const cf = frames[ai] || (frames[ai] = anchorFrame(nodes, a));
    const rf = topo.restFrame[ai];
    let lr = null; // cage residuals of a deformable item
    if (it.w) {
      const li = it.d.l - 1;
      if (lres[li] === undefined) lres[li] = latticeResidual(topo, nodes, present, li, rf, cf);
      lr = lres[li];
    }
    const start = (it.glass ? glass : out).length;
    const anim = it.d.t ? animation(it.d, tele, steer, veh) : null;
    const c = it.d.c, v = it.verts;
    let rq = null, mv = null;
    if (anim && anim.rot !== undefined) rq = qaxis(V.norm(it.d.x), anim.rot);
    if (anim && anim.move !== undefined) mv = V.scale(V.norm(it.d.x), anim.move);
    const piv = it.d.p;
    const dst = it.glass ? glass : out;
    const lit = hl && hlNode(a[0]);
    const pc = it.d.pt && liv ? liveryColor(liv, topo, topo.nodePart[a[0]]) : null; // painted to match the body
    for (let k = 0; k < v.length; k += STRIDE) {
      let p = [v[k] + c[0], v[k + 1] + c[1], v[k + 2] + c[2]];
      let nn = [v[k + 3], v[k + 4], v[k + 5]];
      if (rq) { p = V.add(piv, qrot(rq, V.sub(p, piv))); nn = qrot(rq, nn); }
      if (mv) p = V.add(p, mv);
      const wp = xform(rf, cf, p), wn = xdir(rf, cf, nn);
      if (lr) {
        const wk = it.w, b8 = (k / STRIDE) * 8;
        for (let i = 0; i < 8; i++) {
          const wi = wk[b8 + i];
          if (wi !== 0) { wp[0] += wi * lr[i][0]; wp[1] += wi * lr[i][1]; wp[2] += wi * lr[i][2]; }
        }
      }
      if (anim && anim.scale !== undefined) {
        const ks = Math.max(anim.scale, 0.08), em = anim.emit !== undefined ? (anim.emit ? 1 : 0) : (anim.scale > 0.02 ? v[k + 9] : 0);
        dst.push(wp[0], wp[1], wp[2], wn[0], wn[1], wn[2], v[k + 6] * ks, v[k + 7] * ks, v[k + 8] * ks, em);
      } else if (anim && anim.dim) dst.push(wp[0], wp[1], wp[2], wn[0], wn[1], wn[2], v[k + 6] * 0.08, v[k + 7] * 0.08, v[k + 8] * 0.08, 0);
      else if (lit) { const tc = tint([v[k + 6], v[k + 7], v[k + 8]], 0.6); dst.push(wp[0], wp[1], wp[2], wn[0], wn[1], wn[2], tc[0], tc[1], tc[2], v[k + 9]); }
      else if (pc) dst.push(wp[0], wp[1], wp[2], wn[0], wn[1], wn[2], pc[0], pc[1], pc[2], 0);
      else dst.push(wp[0], wp[1], wp[2], wn[0], wn[1], wn[2], v[k + 6], v[k + 7], v[k + 8], v[k + 9]);
    }
    if (lr && it.d.s === "box") { // a crushed box: its faces are no longer where the rigid normals point
      const dst = it.glass ? glass : out;
      for (let t = start; t + 3 * STRIDE <= dst.length; t += 3 * STRIDE) {
        const A = [dst[t], dst[t + 1], dst[t + 2]], B = [dst[t + STRIDE], dst[t + STRIDE + 1], dst[t + STRIDE + 2]], C = [dst[t + 2 * STRIDE], dst[t + 2 * STRIDE + 1], dst[t + 2 * STRIDE + 2]];
        const n = V.cross(V.sub(B, A), V.sub(C, A)), m = V.len(n);
        if (m < 1e-12) continue;
        const old = [dst[t + 3], dst[t + 4], dst[t + 5]], sg = V.dot(n, old) < 0 ? -1 / m : 1 / m;
        for (let j = 0; j < 3; j++) { dst[t + j * STRIDE + 3] = n[0] * sg; dst[t + j * STRIDE + 4] = n[1] * sg; dst[t + j * STRIDE + 5] = n[2] * sg; }
      }
    }
  }
}

// ---------------------------------------------------- tipper buttons --
// Dump trucks have two real buttons on the outside of the chassis (decor
// tagged btn_raise / btn_lower). On foot, the cursor ray is tested against
// them; a click within reach sends the press to the server, which checks
// again that you are outside and next to the panel.
function buttonsUnderCursor() {
  const f = state.frame, ray = mouseRay();
  if (!f || !ray) return null;
  let best = null;
  for (const v of f.vehicles || []) {
    if (!v.tip) continue;
    const topo = state.topo[v.def];
    if (!topo || topo === "loading") continue;
    const off = new Set(v.off || []);
    for (const it of topo.items) {
      if (it.d.t !== "btn_raise" && it.d.t !== "btn_lower") continue;
      const a = topo.anchors[it.d.a];
      if (a.some(n => off.has(n))) continue;
      const p = xform(topo.restFrame[it.d.a], anchorFrame(v.nodes, a), it.d.c);
      const oc = V.sub(p, ray.o), t = V.dot(oc, ray.d);
      if (t < 0) continue;
      const miss = V.len(V.sub(oc, V.scale(ray.d, t)));
      if (miss < 0.08 && (!best || t < best.t)) best = { id: v.id, i: it.d.t === "btn_raise" ? 0 : 1, p, t, reach: topo.buttonReach || 2.2 };
    }
  }
  return best;
}
function updateButtonHover() {
  const b = walking() ? buttonsUnderCursor() : null;
  state.btnHover = b && b.t <= b.reach ? b : null;
  if (!state.interact.on) canvas.style.cursor = state.btnHover ? "pointer" : "grab";
}
function pressButton() {
  const b = buttonsUnderCursor();
  if (!b) return;
  if (b.t > b.reach) { toast({ kind: "hint", title: "", text: "Walk up to the control panel to press its buttons" }); return; }
  cmd("tipper", b.i === 0 ? "raise" : "lower", b.id);
}
// On foot near a dump truck: say what the buttons do.
function tipperHint() {
  let el = document.getElementById("btnhint");
  const f = state.frame, wk = walkerOf();
  let text = "";
  if (f && wk) {
    for (const v of f.vehicles || []) {
      if (!v.tip) continue;
      const d = Math.hypot(v.nodes[0] - wk.pos[0], v.nodes[1] - wk.pos[1]);
      if (d < 9) text = "Dump truck controls on the left side of the chassis: click the <b style=\"color:#4f4\">green</b> button to raise the body, the <b style=\"color:#f55\">red</b> one to lower it" + (v.tip.cmd ? ` · ${v.tip.cmd > 0 ? "raising" : "lowering"} ${Math.round(v.tip.angle * 57.3)}°` : ` · body at ${Math.max(0, Math.round(v.tip.angle * 57.3))}°`);
    }
  }
  if (!el && !text) return;
  if (!el) { el = document.createElement("div"); el.id = "btnhint"; el.className = "panel"; document.body.appendChild(el); }
  el.style.display = text ? "block" : "none";
  if (el.innerHTML !== text) el.innerHTML = text;
}
// Hydraulic rams (dump truck tipper): a barrel on the base node and a rod
// sliding out of it to the top node, drawn between the current positions.
function drawStruts(topo, nodes, present) {
  for (const [a, b] of topo.struts || []) {
    if (!present(a) || !present(b)) continue;
    const A = [nodes[a * 3], nodes[a * 3 + 1], nodes[a * 3 + 2]], B = [nodes[b * 3], nodes[b * 3 + 1], nodes[b * 3 + 2]];
    const ax = V.sub(B, A), len = V.len(ax);
    if (len < 0.05) continue;
    const Y = V.scale(ax, 1 / len), X = V.norm(Math.abs(Y[2]) < 0.9 ? V.cross(Y, [0, 0, 1]) : V.cross(Y, [1, 0, 0])), Z = V.cross(X, Y);
    const cyl = col => cached("strut" + col, bb => addCylY(bb, [0, 0, 0], 1, 0.5, [1, 0, 0, 0], col, 0, 14));
    const barrel = Math.min(len, 1.15);
    drawMesh(cyl([0.12, 0.12, 0.13]), basis(V.add(A, V.scale(Y, barrel / 2)), V.scale(X, 0.1), V.scale(Y, barrel), V.scale(Z, 0.1)));
    drawMesh(cyl([0.75, 0.76, 0.78]), basis(V.add(A, V.scale(Y, len / 2)), V.scale(X, 0.06), V.scale(Y, len), V.scale(Z, 0.06)));
  }
}
// A rock of a dump truck's load: its 8 corner nodes, faceted.
function rockMesh(n, id) {
  const P = i => [n[i * 3], n[i * 3 + 1], n[i * 3 + 2]], c = [0, 0, 0];
  for (let i = 0; i < 8; i++) for (let k = 0; k < 3; k++) c[k] += n[i * 3 + k] / 8;
  const shade = 0.85 + 0.15 * ((id * 7) % 5) / 4, col = [0.33 * shade, 0.3 * shade, 0.27 * shade];
  const out = [];
  for (const f of [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]) {
    for (const t of [[f[0], f[1], f[2]], [f[0], f[2], f[3]]]) {
      let [a, b, cc] = t.map(P);
      let nn = V.norm(V.cross(V.sub(b, a), V.sub(cc, a)));
      if (V.dot(nn, V.sub(a, c)) < 0) { [b, cc] = [cc, b]; nn = V.scale(nn, -1); }
      out.push(...a, ...nn, ...col, 0, ...b, ...nn, ...col, 0, ...cc, ...nn, ...col, 0);
    }
  }
  return out;
}
function dynMesh(key, arr) {
  const data = new Float32Array(arr);
  let m = state.dyn[key];
  if (!m) m = state.dyn[key] = makeMesh(data, null, true);
  else updateMesh(m, data);
  m.used = true;
  return m;
}

function drawWheel(model, rim, spokes) {
  drawMesh(state.tire, model);
  drawMesh(cached("rim" + rim.join(",") + spokes, b => {
    for (const y of [0.505, -0.505]) addCylY(b, [0, y, 0], 0.62, 0.008, [1, 0, 0, 0], rim, 0, 18);
    const n = spokes || 3;
    for (let s = 0; s < n; s++) for (const y of [0.515, -0.515]) addBox(b, [0, y, 0], [0.58, 0.01, 0.06], qaxis([0, 1, 0], s / n * Math.PI), V.scale(rim, 0.7));
  }), model);
}

function drawVehicles() {
  const f = state.frame;
  if (!f) return;
  for (const k in state.dyn) state.dyn[k].used = false;
  const glassAll = [], decals = [];
  const H = highlightOf();
  for (const v of f.vehicles || []) {
    const topo = state.topo[v.def];
    if (!topo) { topology(v.def); continue; }
    if (topo === "loading" || v.skip) continue; // (skip: a rigid vehicle whose shape hasn't arrived yet)
    const off = new Set(v.off || []);
    const out = [];
    let hl = null;
    const cam0 = state.interact.lastCam;
    v.far = v.id !== f.player && cam0 && Math.hypot(v.nodes[0] - cam0.eye[0], v.nodes[1] - cam0.eye[1]) > 70;
    if (H && H.kind === "vehicle" && H.id === v.id && !(H.wheel >= 0)) hl = H.part >= 0 ? { part: H.part } : { all: true };
    const paint = paintOf(v), factory = topo.color, ghost = ghostOf(v);
    // A sleeping vehicle hasn't moved: reuse its mesh unless its look changed.
    const look = JSON.stringify([hl, !!v.head, !!v.high, paint && paint.color, ghost && Math.round(ghost.condition * 50), (v.vis || "").length, (v.off || []).length, v.towing || 0, !!v.far]);
    const prev = state.dyn["v" + v.id];
    if (v.rigid && v.shape) { // gliding or parked: its own shape, placed by its pose (built once)
      const p = v.pose, C = [p[0], p[1], p[2]], q = [p[3], p[4], p[5], p[6]], key = look + "|" + v.shape.ver;
      let m = state.dyn["r" + v.id];
      if (!m || m.look !== key) {
        const glass = [];
        if (paint) topo.color = paint.color;
        if (ghost) topo.color = mixc([0.24, 0.17, 0.12], factory, 0.15 + 0.35 * ghost.condition);
        const liv = !paint && !ghost && liveryOf(v);
        buildVehicle(topo, v.shape.local, i => !off.has(i), v.vis, out, glass, null, v.steer || 0, hl, v, liv || null, null);
        topo.color = factory;
        m = dynMesh("r" + v.id, out);
        m.look = key; m.glassL = glass;
      }
      m.used = true;
      drawMesh(m, trs(C, q, [1, 1, 1]));
      const g = m.glassL;
      for (let i = 0; i < g.length; i += 10) {
        const P = V.add(C, qrot(q, [g[i], g[i + 1], g[i + 2]])), N = qrot(q, [g[i + 3], g[i + 4], g[i + 5]]);
        glassAll.push(P[0], P[1], P[2], N[0], N[1], N[2], g[i + 6], g[i + 7], g[i + 8], g[i + 9]);
      }
    } else if (v.asleep && prev && prev.look === look && v.id !== f.player) {
      prev.used = true;
      drawMesh(prev);
      glassAll.push(...prev.glass);
    } else {
      const glass = [];
      if (paint) topo.color = paint.color;
      if (ghost) topo.color = mixc([0.24, 0.17, 0.12], factory, 0.15 + 0.35 * ghost.condition); // rust and faded paint
      const liv = !paint && !ghost && liveryOf(v), tex = liv && !v.far && liveryTexture(liv, topo), dd = tex ? [] : null;
      buildVehicle(topo, v.nodes, i => !off.has(i), v.vis, out, glass, v.id === f.player ? f.telemetry : null, v.steer || 0, hl, v, liv || null, dd);
      if (dd) decals.push({ tex, data: dd });
      topo.color = factory;
      const m = dynMesh("v" + v.id, out);
      m.look = look; m.glass = glass;
      glassAll.push(...glass);
      drawMesh(m);
    }
    drawStruts(topo, v.nodes, i => !off.has(i));
    v.wheels.forEach((w, wi) => {
      if (w.off || w.hide) return; // (hide: the second half of a three-wheeler's centre wheel)
      const X = V.scale(qrot(w.q, [1, 0, 0]), w.r), Y = V.scale(qrot(w.q, [0, 1, 0]), w.w), Z = V.scale(qrot(w.q, [0, 0, 1]), w.r);
      const lit = H && H.kind === "vehicle" && H.id === v.id && (H.wheel === wi || hl && hl.all);
      const rim = lit ? HL : (topo.rim || [0.6, 0.6, 0.6]);
      if (w.w > 0.4) { // twin tyres on a truck's rear axle
        const Yh = V.scale(Y, 0.47), off = V.scale(Y, 0.26);
        drawWheel(basis(V.add(w.p, off), X, Yh, Z), rim, topo.spokes);
        drawWheel(basis(V.sub(w.p, off), X, Yh, Z), rim, topo.spokes);
      } else drawWheel(basis(w.p, X, Y, Z), rim, topo.spokes);
    });
  }
  // Debris: parts reuse their vehicle's topology with only their own nodes.
  for (const d of f.debris || []) {
    if (d.cargo) { drawMesh(dynMesh("d" + d.id, cargoMesh(d))); continue; }
    if (d.wheel) {
      const n = d.nodes, h0 = [n[0], n[1], n[2]], h1 = [n[3], n[4], n[5]], t0 = [n[6], n[7], n[8]];
      const c = V.scale(V.add(h0, h1), 0.5), Y = V.norm(V.sub(h0, h1));
      let X = V.sub(t0, c); X = V.norm(V.sub(X, V.scale(Y, V.dot(X, Y))));
      const Z = V.cross(X, Y);
      const litW = H && H.kind === "debris" && H.id === d.id;
      drawWheel(basis(c, V.scale(X, d.wheel.Radius), V.scale(Y, d.wheel.Width), V.scale(Z, d.wheel.Radius)), litW ? HL : (d.wheel.Rim || [0.6, 0.6, 0.6]), d.wheel.Spokes);
      continue;
    }
    const topo = state.topo[d.def];
    if (!topo || topo === "loading") { if (!topo) topology(d.def); continue; }
    const nodes = new Float32Array(topo.nodes * 3), have = new Set();
    d.orig.forEach((o, i) => { nodes[o * 3] = d.nodes[i * 3]; nodes[o * 3 + 1] = d.nodes[i * 3 + 1]; nodes[o * 3 + 2] = d.nodes[i * 3 + 2]; have.add(o); });
    const out = [];
    // A torn-off panel keeps the livery of the car it came from.
    const owner = (f.vehicles || []).find(v => v.id === d.owner), liv = owner ? liveryOf(owner) : null, tex = liv && liveryTexture(liv, topo), dd = tex ? [] : null;
    buildVehicle(topo, nodes, i => have.has(i), null, out, glassAll, null, 0, H && H.kind === "debris" && H.id === d.id ? { all: true } : null, null, liv, dd);
    if (dd) decals.push({ tex, data: dd });
    drawMesh(dynMesh("d" + d.id, out));
  }
  // Crash test dummies: yellow limbs between the ragdoll joints.
  const segs = state.catalog.dummy;
  for (const dm of f.dummies || []) {
    const n = dm.nodes, J = i => [n[i * 3], n[i * 3 + 1], n[i * 3 + 2]];
    const litD = H && H.kind === "dummy" && H.id === dm.id;
    const sc = dm.seat ? dm.seat.scale : 1;
    const pov = dm.seat && dm.seat.driver && dm.seat.vehicle === f.player && state.camMode === 1 && !walking(); // you are in its head
    segs.forEach((s0, si) => {
      const s = { a: s0.a, b: s0.b, r: s0.r * sc };
      if (pov && (s.a === 0 || s.b === 0)) return;
      const a = J(s.a), b = J(s.b), axis = V.sub(b, a), len = V.len(axis);
      if (len < 1e-4) return;
      const Y = V.scale(axis, 1 / len);
      const X = V.norm(Math.abs(Y[2]) < 0.9 ? V.cross(Y, [0, 0, 1]) : V.cross(Y, [1, 0, 0]));
      const Z = V.cross(X, Y);
      const col = litD ? [1.0, 0.95, 0.6] : si % 2 ? [0.9, 0.7, 0.05] : [0.8, 0.62, 0.04];
      drawMesh(cached("cyl" + col, bb => addCylY(bb, [0, 0, 0], 1, 0.5, [1, 0, 0, 0], col, 0, 10)),
        basis(V.scale(V.add(a, b), 0.5), V.scale(X, s.r), V.scale(Y, len + s.r), V.scale(Z, s.r)));
    });
    // Head with the black-and-yellow crash-test target.
    drawMesh(cached("head", bb => {
      addSphere(bb, [0, 0, 0], 1, [0.95, 0.75, 0.05]);
      addCylY(bb, [0.97, 0, 0], 0.35, 0.03, qaxis([0, 0, 1], Math.PI / 2), [0.05, 0.05, 0.05], 0, 12);
    }), trs(J(0), [1, 0, 0, 0], pov ? [0, 0, 0] : [0.12 * sc, 0.12 * sc, 0.13 * sc]));
  }
  drawDecals(decals);
  tipperHint();
  if (walking() && !drag) updateButtonHover();
  for (const k in state.dyn) if (!state.dyn[k].used && k !== "glass") { gl.deleteBuffer(state.dyn[k].vbo); delete state.dyn[k]; }
  state.glassData = glassAll;
}

// ------------------------------------------------------- interaction --
// Ray through the mouse cursor from the last rendered camera.
function mouseRay() {
  const c = state.interact.lastCam;
  if (!c) return null;
  const [mx, my] = state.interact.mouse;
  const x = (mx / canvas.clientWidth) * 2 - 1, y = 1 - (my / canvas.clientHeight) * 2;
  const d = V.norm(V.add(c.fwd, V.add(V.scale(c.right, x * c.tanY * c.aspect), V.scale(c.up, y * c.tanY))));
  return { o: c.eye, d };
}

// Pick the closest grabbable thing under the cursor: vehicle nodes (a bolt-on
// part or the whole vehicle), wheels, loose parts and dummies.
function pick() {
  const f = state.frame, ray = mouseRay();
  if (!f || !ray) return null;
  let best = null;
  const consider = (p, radius, hit) => {
    const rel = V.sub(p, ray.o), t = V.dot(rel, ray.d);
    if (t < 0.3 || t > 150) return;
    const perp = V.len(V.sub(rel, V.scale(ray.d, t)));
    if (perp > radius + t * 0.004) return;
    if (!best || t < best.t) best = Object.assign({ t, point: p }, hit);
  };
  const whole = !!state.keys[key("wholeVehicle")];
  for (const v of f.vehicles || []) {
    const topo = state.topo[v.def];
    if (!topo || topo === "loading") continue;
    const off = new Set(v.off || []);
    for (let i = 0; i < topo.nodes; i++) {
      if (off.has(i)) continue;
      const bolt = !whole && topo.bolt[i] === "1";
      consider([v.nodes[i * 3], v.nodes[i * 3 + 1], v.nodes[i * 3 + 2]], 0.28,
        { kind: "vehicle", id: v.id, node: i, wheel: -1, whole: !bolt, part: bolt ? topo.nodePart[i] : -1,
          label: bolt ? state.catalog.parts[topo.nodePart[i]] : topo.name, what: bolt ? "bolt-on part" : "whole vehicle" });
    }
    v.wheels.forEach((w, wi) => {
      if (!w.off) consider(w.p, w.r * 0.9, { kind: "vehicle", id: v.id, node: -1, wheel: wi, whole: false, part: -1,
        label: ["wheel FL", "wheel FR", "wheel RL", "wheel RR"][wi % 4], what: "wheel" });
    });
  }
  for (const d of f.debris || []) {
    for (let i = 0; i < d.nodes.length / 3; i++) {
      consider([d.nodes[i * 3], d.nodes[i * 3 + 1], d.nodes[i * 3 + 2]], d.wheel ? 0.4 : 0.3,
        { kind: "debris", id: d.id, node: i, wheel: -1, label: d.name.replace(/_/g, " "), what: "loose part" });
    }
  }
  for (const dm of f.dummies || []) {
    for (let i = 0; i < dm.nodes.length / 3; i++) {
      consider([dm.nodes[i * 3], dm.nodes[i * 3 + 1], dm.nodes[i * 3 + 2]], 0.18,
        { kind: "dummy", id: dm.id, node: i, wheel: -1, label: "crash test dummy", what: "ragdoll (grabbed by a limb)" });
    }
  }
  return best;
}

// What to highlight: the hovered target, or the object being held.
function highlightOf() {
  const it = state.interact;
  if (!it.on) return null;
  const g = state.frame && state.frame.grab;
  if (it.holding && g) {
    if (g.kind === "debris" || g.kind === "dummy") return { kind: g.kind, id: g.id };
    if (g.kind === "wheel") return { kind: "vehicle", id: g.id, wheel: g.wheel };
    if (g.kind === "part") return { kind: "vehicle", id: g.id, part: (it.grabPart != null ? it.grabPart : -1) };
    return { kind: "vehicle", id: g.id, part: -1 };
  }
  const h = it.hover;
  if (!h) return null;
  return { kind: h.kind, id: h.id, part: h.part, wheel: h.wheel };
}
const HL = [1.0, 0.8, 0.15];
const tint = (c, k) => [c[0] + (HL[0] - c[0]) * k, c[1] + (HL[1] - c[1]) * k, c[2] + (HL[2] - c[2]) * k];

function strength() { return state.settings.strength || state.catalog.defaultStrength || 4; }

function startGrab() {
  const it = state.interact, h = it.hover;
  if (!it.on || !h) return;
  it.dist = h.t;
  // Keep the grabbed point exactly where it is: the cursor ray passes near,
  // not through, the picked node, so carry that offset with the target.
  const ray = mouseRay();
  it.offset = ray ? V.sub(h.point, V.add(ray.o, V.scale(ray.d, h.t))) : [0, 0, 0];
  it.holding = true;
  it.grabPart = h.part;
  it.msgs.push({ start: { kind: h.kind, id: h.id, node: h.node, wheel: h.wheel, whole: !!h.whole }, target: h.point, strength: strength() });
}
function releaseGrab() {
  const it = state.interact;
  if (!it.holding) return;
  it.holding = false;
  it.msgs.push({ release: true });
}
// The grab message for this frame: queued start/release first, else a move.
function grabMessage() {
  const it = state.interact;
  if (it.msgs.length) return it.msgs.shift();
  if (!it.holding) return null;
  const ray = mouseRay();
  if (!ray) return null;
  const spin = (state.keys[key("rotateLeft")] ? 1 : 0) - (state.keys[key("rotateRight")] ? 1 : 0);
  return { target: V.add(V.add(ray.o, V.scale(ray.d, it.dist)), it.offset || [0, 0, 0]), spin, strength: strength() };
}

function setInteract(on) {
  state.interact.on = on;
  if (!on) { releaseGrab(); state.interact.hover = null; }
  canvas.style.cursor = on ? "crosshair" : "grab";
}

// -------------------------------------------------------------- camera --
function playerVehicle() {
  const f = state.frame;
  return f && f.vehicles ? f.vehicles.find(v => v.id === f.player) : null;
}
function camera(dt) {
  const t = state.frame && state.frame.telemetry;
  const L = state.look;
  L.idle += dt;
  if (state.camMode === 0 && L.idle > 2) { L.yaw *= Math.exp(-dt * 2); L.pitch *= Math.exp(-dt * 2); }
  if (flying() && state.camMode !== 3) return planeCamera(dt); // plane.js
  if (state.camMode === 3 || !t) {
    const F = state.free, sp = (state.keys.ShiftLeft ? 60 : 15) * dt;
    const fwd = [Math.cos(F.yaw) * Math.cos(F.pitch), Math.sin(F.yaw) * Math.cos(F.pitch), Math.sin(F.pitch)];
    const left = [-Math.sin(F.yaw), Math.cos(F.yaw), 0];
    const k = state.keys;
    if (state.camMode === 3 && !uiOpen()) {
      F.pos = V.add(F.pos, V.scale(fwd, ((k.KeyW ? 1 : 0) - (k.KeyS ? 1 : 0)) * sp));
      F.pos = V.add(F.pos, V.scale(left, ((k.KeyA ? 1 : 0) - (k.KeyD ? 1 : 0)) * sp));
      F.pos[2] += ((k.KeyE ? 1 : 0) - (k.KeyQ ? 1 : 0)) * sp;
    }
    return { eye: F.pos, target: V.add(F.pos, fwd), fov: 75 };
  }
  if (walking()) {
    const wk = walkerOf(), W = state.walkLook;
    if (!W.was) { W.yaw = wk.yaw; W.pitch = 0; W.was = true; }
    const moving = state.keys.KeyW || state.keys.KeyS || state.keys.KeyA || state.keys.KeyD;
    W.bob += moving ? dt * (state.keys.ShiftLeft ? 11 : 7) : 0;
    const eye = [wk.pos[0], wk.pos[1], wk.pos[2] + wk.eye + (moving ? 0.03 * Math.sin(W.bob) : 0)];
    const dir = [Math.cos(W.yaw) * Math.cos(W.pitch), Math.sin(W.yaw) * Math.cos(W.pitch), Math.sin(W.pitch)];
    return { eye, target: V.add(eye, dir), fov: 72, near: 0.05 };
  }
  state.walkLook.was = false;
  const com = t.pos, q = t.rot;
  const pv = playerVehicle();
  const topo = pv && state.topo[pv.def];
  const fwd = qrot(q, [1, 0, 0]);
  const heading = Math.atan2(fwd[1], fwd[0]);
  if (state.chaseYaw === null) state.chaseYaw = heading;
  state.chaseYaw = lerpAngle(state.chaseYaw, heading, Math.min(1, 3.5 * dt));
  if (state.camMode === 0) {
    let len = topo && topo.length ? topo.length : 4.5;
    const tw = pv && pv.towing && (state.frame.vehicles || []).find(v => v.id === pv.towing), ttopo = tw && state.topo[tw.def];
    if (ttopo && ttopo.length) len += 0.6 * (ttopo.length + 1.4); // pull back to show the trailer
    const dist = 3.5 + len * 0.6, yaw = state.chaseYaw + L.yaw, pitch = Math.min(Math.max(-0.17 + L.pitch, -1.3), 0.5);
    const target = [com[0], com[1], com[2] + 0.7];
    const eye = [target[0] - Math.cos(yaw) * Math.cos(pitch) * dist, target[1] - Math.sin(yaw) * Math.cos(pitch) * dist,
      target[2] - Math.sin(pitch) * dist + 0.6];
    eye[2] = Math.max(eye[2], groundHeight(eye[0], eye[1]) + 0.4);
    return { eye, target, fov: 70 };
  }
  // Cockpit / hood: attached to the body, look around with the mouse.
  const local = state.camMode === 1 ? (topo && topo.eye) || [0, 0.36, 0.6] : (topo && topo.hood) || [1.5, 0, 0.5];
  const eye = V.add(com, qrot(q, local));
  const p = L.pitch - 0.08;
  const dirLocal = [Math.cos(L.yaw) * Math.cos(p), Math.sin(L.yaw) * Math.cos(p), Math.sin(p)];
  return { eye, target: V.add(eye, qrot(q, dirLocal)), fov: state.camMode === 1 ? 78 : 75, up: qrot(q, [0, 0, 1]), near: 0.05 };
}

// ------------------------------------------------------------- render --
// Sky, sun/moon and ambient light for the time of day (hours).
const mixc = (a, b, t) => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
const smooth = (a, b, x) => { const t = Math.min(Math.max((x - a) / (b - a), 0), 1); return t * t * (3 - 2 * t); };
function skyAt(hour) {
  const ang = (hour - 6) / 12 * Math.PI;                 // sun: rises 6:00, sets 18:00
  const el = Math.sin(ang);
  const day = smooth(-0.12, 0.25, el);                   // 0 night .. 1 day
  const dusk = Math.max(0, 1 - Math.abs(el) / 0.25) * smooth(-0.15, 0.05, el); // orange near the horizon
  const sun = V.norm(day > 0.02 ? [Math.cos(ang), 0.35, Math.max(el, 0.04)] : [-0.35, 0.45, 0.8]); // else moon
  const fogDay = [0.55, 0.68, 0.82], fogNight = [0.012, 0.018, 0.04], fogDusk = [0.75, 0.45, 0.3];
  const fog = mixc(mixc(fogNight, fogDay, day), fogDusk, dusk * 0.6);
  const sunCol = mixc(mixc([0.10, 0.12, 0.2], [1, 1, 1], day), [1.0, 0.55, 0.3], dusk * 0.7);
  const amb = mixc([0.10, 0.12, 0.2], [1, 1, 1], day);
  return { day, sun, fog, sunCol, amb, night: day < 0.5 };
}

function render(dt) {
  const w = canvas.clientWidth * devicePixelRatio, h = canvas.clientHeight * devicePixelRatio;
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);
  if (state.showroom.open) { renderShowroom(dt, w, h); return; }
  const sky = state.sky = skyAt(state.frame && state.frame.hour != null ? state.frame.hour : 10);
  const inForest = state.frame && state.frame.map === FOREST;
  if (inForest) { // thick, cold fog; only a faint moon through the canopy
    sky.fog = [0.03, 0.035, 0.045];
    sky.amb = [0.07, 0.08, 0.11];
    sky.sunCol = [0.06, 0.07, 0.1];
  }
  const fog = sky.fog;
  gl.clearColor(Math.pow(fog[0], 1 / 2.2), Math.pow(fog[1], 1 / 2.2), Math.pow(fog[2], 1 / 2.2), 1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.disable(gl.CULL_FACE);
  gl.disable(gl.BLEND);
  gl.useProgram(prog);
  gl.uniform1f(U.uAlpha, 1);
  gl.uniform1f(U.uInst, 0);
  const cam = camera(dt);
  const vp = mul(perspective(cam.fov * Math.PI / 180, w / h, cam.near || 0.1, 5000), lookAt(cam.eye, cam.target, cam.up || [0, 0, 1]));
  {
    const fwd = V.norm(V.sub(cam.target, cam.eye)), right = V.norm(V.cross(fwd, cam.up || [0, 0, 1]));
    state.interact.lastCam = { eye: cam.eye, fwd, right, up: V.cross(right, fwd), tanY: Math.tan(cam.fov * Math.PI / 360), aspect: w / h };
  }
  gl.uniformMatrix4fv(U.uVP, false, vp);
  gl.uniform3fv(U.uSun, sky.sun);
  gl.uniform3fv(U.uSunCol, sky.sunCol);
  gl.uniform3fv(U.uAmb, sky.amb);
  gl.uniform3fv(U.uCam, cam.eye);
  gl.uniform3fv(U.uFog, fog);
  nightLights(cam);
  const nx = state.terrain ? state.terrain.nx : 0;
  gl.uniform1f(U.uFogK, inForest ? 0.03 : nx > 700 ? 0.0011 : nx > 300 ? 0.0016 : 0.0022);
  drawMesh(state.terrainMesh);
  if (state.markMesh) drawMesh(state.markMesh);
  drawMesh(state.propsMesh);
  drawMesh(state.treeMesh);
  if (sky.night && state.lampMesh) drawMesh(state.lampMesh);
  drawVehicles();
  drawPlane();
  drawMissionWorld(dt);
  // Transparent pass: water, glass, and the faint end-of-the-world barrier.
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.depthMask(false);
  gl.uniform1f(U.uAlpha, 0.75);
  drawMesh(state.waterMesh);
  gl.uniform1f(U.uAlpha, 0.35);
  if (state.glassData && state.glassData.length) drawMesh(dynMesh("glass", state.glassData));
  gl.uniform1f(U.uAlpha, 0.05);
  drawMesh(state.boundaryMesh);
  drawMissionGlow(dt);
  drawAirFx(dt); // plane.js: fire and smoke
  gl.depthMask(true);
  gl.disable(gl.BLEND);
  gl.uniform1f(U.uAlpha, 1);
}

// -------------------------------------------------- night lighting --
// Headlights of the player's vehicle and the street lamps nearest the
// camera light the scene at night (plus the contact's flickering lamp).
function nightLights(cam) {
  const sky = state.sky, f = state.frame, t = f && f.telemetry;
  let on = 0;
  const fr = f && f.forest, dead = fr && fr.inside && (fr.inside.state === "dormant" || fr.inside.stalled);
  if (sky.night && t && !walking() && !dead) {
    const pv = playerVehicle(), topo = pv && state.topo[pv.def];
    const half = topo && topo.length ? topo.length / 2 : 2.2;
    const L = beamLevel(topo); // headlights / high beams (0 = off, pods still rising)
    if (L.k > 0) {
      gl.uniform3fv(U.uHeadPos, V.add(t.pos, qrot(t.rot, [half, 0, 0.0])));
      gl.uniform3fv(U.uHeadDir, V.norm(qrot(t.rot, [1, 0, -0.12 + 0.09 * L.high])));
      gl.uniform1f(U.uHeadK, L.k);
      on = 1;
    }
  }
  if (walking() && sky.night) { // a weak torch in your hand
    const L = state.walkLook;
    gl.uniform1f(U.uHeadK, 1);
    gl.uniform3fv(U.uHeadPos, V.add(cam.eye, [0, 0, -0.3]));
    gl.uniform3fv(U.uHeadDir, [Math.cos(L.yaw) * Math.cos(L.pitch - 0.15), Math.sin(L.yaw) * Math.cos(L.pitch - 0.15), Math.sin(L.pitch - 0.15)]);
    on = 2;
  }
  gl.uniform1f(U.uHeadOn, on);
  const lamps = [];
  if (sky.night) {
    for (const m of (f && f.mission && f.mission.markers) || []) {
      if (m.kind === "contact") lamps.push({ p: [m.pos[0] + 2, m.pos[1] + 2, m.pos[2] + 3.5], d: 0, k: flicker() });
    }
    for (const l of state.lamps) {
      const d = (l[0] - cam.eye[0]) ** 2 + (l[1] - cam.eye[1]) ** 2;
      if (d < 140 * 140) lamps.push({ p: l, d });
    }
    lamps.sort((a, b) => a.d - b.d);
  }
  const arr = new Float32Array(24);
  const n = Math.min(lamps.length, 8);
  for (let i = 0; i < n; i++) arr.set(lamps[i].p, i * 3);
  gl.uniform3fv(U.uLamps, arr);
  gl.uniform1i(U.uLampN, n);
}
// The contact's lamp flickers like a failing fluorescent tube.
function flicker() { const t = performance.now() / 1000; return Math.sin(t * 23) + Math.sin(t * 7.3) > 1.6 ? 0.25 : 1; }

// ------------------------------------------------------ mission world --
// Solid mission props: the night contact (a figure under a lamp beside a
// parcel), and the reward paint's underglow is drawn in drawMissionGlow.
function drawMissionWorld(dt) {
  const f = state.frame, mi = f && f.mission;
  for (const m of (mi && mi.markers) || []) {
    if (m.kind !== "contact") continue;
    const p = m.pos, k = flicker();
    drawMesh(cached("contact", b => {
      addCylY(b, [0, 0, 0.55], 0.2, 0.55, qaxis([1, 0, 0], Math.PI / 2), [0.06, 0.06, 0.07], 0, 10); // long dark coat
      addSphere(b, [0, 0, 1.3], 0.13, [0.55, 0.42, 0.33]);
      addCylY(b, [0, 0, 1.43], 0.17, 0.03, qaxis([1, 0, 0], Math.PI / 2), [0.04, 0.04, 0.04], 0, 12); // hat brim
      addCylY(b, [0, 0, 1.5], 0.11, 0.08, qaxis([1, 0, 0], Math.PI / 2), [0.04, 0.04, 0.04], 0, 12);
      addBox(b, [0.55, 0.3, 0.2], [0.25, 0.2, 0.2], [1, 0, 0, 0], [0.55, 0.4, 0.22]);               // the package
      addBox(b, [0.55, 0.3, 0.41], [0.26, 0.04, 0.005], [1, 0, 0, 0], [0.8, 0.1, 0.1]);             // red tape
      addPost(b, [2, 2, 0], 0.07, 0.06, 3.5, [0.3, 0.3, 0.32], 8);                                   // lamp post
    }), trs(p, [1, 0, 0, 0], [1, 1, 1]));
    drawMesh(cached("contactLamp" + k, b => addBox(b, [2, 2, 3.55], [0.3, 0.12, 0.06], [1, 0, 0, 0], [0.75 * k + 0.1, 0.95 * k + 0.1, 1.0 * k + 0.1], 1)),
      trs(p, [1, 0, 0, 0], [1, 1, 1]));
  }
}

const MARKER_COL = { gate: [1.0, 0.75, 0.2], finish: [0.3, 1.0, 0.4], drop: [0.3, 0.85, 1.0], feather: [0.95, 0.95, 1.0], ghost_gate: [0.7, 0.9, 1.0], contact: [1, 1, 1] };

// Translucent, glowing mission markers, the ghost car, spectral exhaust
// and paint underglow. Called in the transparent pass.
function drawMissionGlow(dt) {
  const f = state.frame, mi = f && f.mission, now = performance.now() / 1000;
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE); // additive: things glow
  for (const m of (mi && mi.markers) || []) {
    const col = MARKER_COL[m.kind] || [1, 1, 1], p = m.pos;
    if (m.kind === "contact" || m.kind.startsWith("arch")) continue; // arches: drawArches
    if (m.kind === "feather") { // a white feather turning slowly above the alley mouth
      gl.uniform1f(U.uAlpha, 0.9 * m.alpha);
      const q = qmul(qaxis([0, 0, 1], now * 0.8), qaxis([1, 0, 0], 0.5));
      drawMesh(cached("feather", b => {
        addSphere(b, [0, 0, 0], 1, [0.95, 0.95, 1.0], 1);
      }), trs([p[0], p[1], p[2] + 1.6 + 0.15 * Math.sin(now * 2)], q, [0.08, 0.035, 0.45]));
      gl.uniform1f(U.uAlpha, 0.12 * m.alpha);
      drawMesh(cached("beam" + col, b => addCylY(b, [0, 0, 0], 1, 1, qaxis([1, 0, 0], Math.PI / 2), col, 1, 16)), trs([p[0], p[1], p[2] + 3], [1, 0, 0, 0], [0.6, 0.6, 3]));
      continue;
    }
    if (m.kind === "ghost_gate") { // two pale pillars and a lintel across the road
      const pulse = 0.75 + 0.25 * Math.sin(now * 3);
      gl.uniform1f(U.uAlpha, m.alpha * pulse);
      const r = m.radius;
      drawMesh(cached("gpillar", b => addCylY(b, [0, 0, 0], 1, 1, qaxis([1, 0, 0], Math.PI / 2), [0.7, 0.9, 1.0], 1, 10)), trs([p[0], p[1], p[2] + 3], [1, 0, 0, 0], [0.25, 0.25, 3]));
      drawMesh(cached("gring", b => addRing(b, [0, 0, 0], 1, 0.03, [1, 0, 0, 0], [0.7, 0.9, 1.0], 32)), trs([p[0], p[1], p[2] + 0.1], [1, 0, 0, 0], [r, r, r]));
      continue;
    }
    // Gates, finish, drop: a ring on the ground and a soft beam of light.
    const a = m.next ? 1 : 0.35;
    gl.uniform1f(U.uAlpha, 0.8 * a);
    drawMesh(cached("ring" + col, b => addRing(b, [0, 0, 0], 1, 0.05, [1, 0, 0, 0], col, 32)), trs([p[0], p[1], p[2] + 0.15], qaxis([0, 0, 1], now), [m.radius, m.radius, m.radius]));
    gl.uniform1f(U.uAlpha, (m.kind === "drop" ? 0.25 : 0.14) * a);
    drawMesh(cached("beam" + col, b => addCylY(b, [0, 0, 0], 1, 1, qaxis([1, 0, 0], Math.PI / 2), col, 1, 16)),
      trs([p[0], p[1], p[2] + (m.kind === "drop" ? 15 : 4)], [1, 0, 0, 0], [m.radius * 0.6, m.radius * 0.6, m.kind === "drop" ? 15 : 4]));
  }
  drawGhost(mi && mi.ghost);
  drawGhostCarLights();
  drawSignals();
  drawExhaust(dt);
  drawSmoke(dt);
  drawArches();
  drawUnderglow();
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.uniform1f(U.uAlpha, 1);
}
function qmul(a, b) {
  return [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
}

// Forest of the Forgotten: ghost cars.
function ghostOf(v) {
  const fr = state.frame && state.frame.forest;
  return fr ? fr.cars.find(g => g.id === v.id) : null;
}
// Headlights of the abandoned cars flicker weakly when you're near, cold
// and irregular; a car that answers to you burns warm but stutters.
function drawGhostCarLights() {
  const f = state.frame, fr = f && f.forest;
  if (!fr) return;
  const cam = state.interact.lastCam, now = performance.now() / 1000;
  const parts = state.catalog.parts, hl = [parts.indexOf("headlight_l"), parts.indexOf("headlight_r")];
  for (const g of fr.cars) {
    const v = (f.vehicles || []).find(x => x.id === g.id), topo = v && state.topo[v.def];
    if (!v || !topo || topo === "loading") continue;
    const running = g.state !== "dormant" && !g.stalled;
    const n0 = [v.nodes[0], v.nodes[1], v.nodes[2]];
    const dist = cam ? Math.hypot(n0[0] - cam.eye[0], n0[1] - cam.eye[1]) : 99;
    if (!running && dist > 35) continue;
    const seed = g.index * 7.3;
    let k = running ? (Math.sin(now * 31 + seed) > 0.97 ? 0.3 : 1) : // stutter
      (Math.sin(now * 2.1 + seed) + Math.sin(now * 13.7 + seed * 2) > 1.75 ? 0.55 : 0.04); // dying bulb
    if (!running && g.index % 2) k *= 0.6;
    const col = running ? [1.0, 0.85, 0.6] : [0.6, 0.75, 1.0];
    const off = new Set(v.off || []);
    for (const part of hl) {
      let c = [0, 0, 0], n = 0;
      for (let i = 0; i < topo.nodes; i++) if (topo.nodePart[i] === part && !off.has(i)) { c = V.add(c, [v.nodes[i * 3], v.nodes[i * 3 + 1], v.nodes[i * 3 + 2]]); n++; }
      if (!n) continue;
      c = V.scale(c, 1 / n);
      gl.uniform1f(U.uAlpha, 0.55 * k);
      drawMesh(cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1)), trs(c, [1, 0, 0, 0], [0.13, 0.13, 0.13]));
      gl.uniform1f(U.uAlpha, 0.12 * k);
      drawMesh(cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1)), trs(c, [1, 0, 0, 0], [0.45, 0.45, 0.45]));
    }
  }
}

// Turn signals: amber lamps at the outer corners of the head- and
// taillights of the player's vehicle, flashing about 85 times a minute.
const SIGNAL_PERIOD = 0.7;
function signalLit(side) {
  const s = state.signal;
  // Hazard lights ("both"): every indicator flashes, all in one phase.
  return (s.side === side || s.side === "both") && ((performance.now() / 1000 - s.t0) % SIGNAL_PERIOD) < SIGNAL_PERIOD * 0.55;
}
// Per topology, the outermost nodes of each lamp part (rest coordinates).
function signalNodes(topo) {
  if (topo.signalNodes) return topo.signalNodes;
  const parts = state.catalog.parts, out = {};
  for (const name of ["headlight_l", "headlight_r", "taillight_l", "taillight_r"]) {
    const pi = parts.indexOf(name), idx = [];
    for (let i = 0; i < topo.nodes; i++) if (topo.nodePart[i] === pi) idx.push(i);
    idx.sort((a, b) => Math.abs(topo.rest[b * 3 + 1]) - Math.abs(topo.rest[a * 3 + 1]));
    out[name] = idx.slice(0, Math.max(1, Math.ceil(idx.length / 3)));
  }
  return (topo.signalNodes = out);
}
// Traffic lights: a head on a pole at the right-hand corner of every
// approach to a signalled junction, lit red, amber or green.
function drawTrafficLights() {
  const tf = state.frame && state.frame.traffic, night = state.frame && state.frame.night;
  if (!tf || !tf.signals) return;
  const COL = { r: [1, 0.08, 0.05], y: [1, 0.6, 0.05], g: [0.1, 1, 0.3] };
  for (const j of tf.signals) {
    for (const r of j.roads) {
      for (const s of [1, -1]) { // traffic approaching along +dir and -dir
        const d = [r.dir[0] * s, r.dir[1] * s], right = [d[1], -d[0]];
        const x = j.p[0] - d[0] * (j.box + 2) + right[0] * (r.w / 2 + 1.2), y = j.p[1] - d[1] * (j.box + 2) + right[1] * (r.w / 2 + 1.2);
        const z = groundHeight(x, y);
        gl.uniform1f(U.uAlpha, 1);
        drawMesh(cached("tlpole", b => addCylY(b, [0, 0, 0], 1, 1, qaxis([1, 0, 0], Math.PI / 2), [0.2, 0.2, 0.22], 0, 8)), trs([x, y, z + 2.4], [1, 0, 0, 0], [0.08, 0.08, 2.4]));
        drawMesh(cached("tlhead", b => addBox(b, [0, 0, 0], [0.18, 0.18, 0.5], [1, 0, 0, 0], [0.05, 0.05, 0.05])), trs([x, y, z + 5.1], [1, 0, 0, 0], [1, 1, 1]));
        const lamp = { r: 0.3, y: 0, g: -0.3 }[r.st], col = COL[r.st];
        const ball = cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1));
        const p = [x - d[0] * 0.2, y - d[1] * 0.2, z + 5.1 + lamp];
        gl.uniform1f(U.uAlpha, 1);
        drawMesh(ball, trs(p, [1, 0, 0, 0], [0.11, 0.11, 0.11]));
        gl.uniform1f(U.uAlpha, night ? 0.35 : 0.15);
        drawMesh(ball, trs(p, [1, 0, 0, 0], [0.5, 0.5, 0.5]));
      }
    }
  }
}
function drawSignals() {
  drawTrafficLights();
  drawBeacons();
  drawLampGlows();
  const pv = playerVehicle(), tw = pv && pv.towing && (state.frame.vehicles || []).find(v => v.id === pv.towing);
  signalLamps(pv);
  if (tw) signalLamps(tw); // the trailer's lamps flash with the truck's
}
function signalLamps(pv) {
  const f = state.frame, side = state.signal.side;
  if (!pv || !side || walking() || !signalLit(side)) return;
  const topo = state.topo[pv.def];
  if (!topo || topo === "loading") return;
  const sn = signalNodes(topo), off = new Set(pv.off || []), sides = side === "both" ? ["l", "r"] : [side === "left" ? "l" : "r"];
  const col = [1.0, 0.55, 0.05], ball = cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1));
  for (const name of sides.flatMap(s => ["headlight_" + s, "taillight_" + s])) {
    let c = [0, 0, 0], n = 0;
    for (const i of sn[name] || []) if (!off.has(i)) { c = V.add(c, [pv.nodes[i * 3], pv.nodes[i * 3 + 1], pv.nodes[i * 3 + 2]]); n++; }
    if (!n) continue; // lamp torn off: nothing to flash
    c = V.scale(c, 1 / n);
    gl.uniform1f(U.uAlpha, 0.95);
    drawMesh(ball, trs(c, [1, 0, 0, 0], [0.07, 0.07, 0.07]));
    gl.uniform1f(U.uAlpha, f.night ? 0.3 : 0.18);
    drawMesh(ball, trs(c, [1, 0, 0, 0], [0.22, 0.22, 0.22]));
  }
}
// Emergency lights: a glow around each lit beacon of the player's vehicle.
function drawBeacons() {
  const f = state.frame, pv = playerVehicle();
  if (!state.beacons || !pv || walking()) return;
  const topo = state.topo[pv.def];
  if (!topo || topo === "loading") return;
  const off = new Set(pv.off || []), frames = [];
  for (const it of topo.items) {
    if (it.d.t !== "beacon_a" && it.d.t !== "beacon_b" || !beaconLit(it.d.t)) continue;
    const a = topo.anchors[it.d.a];
    if (off.has(a[0]) || off.has(a[1]) || off.has(a[2])) continue;
    const cf = frames[it.d.a] || (frames[it.d.a] = anchorFrame(pv.nodes, a));
    const c = xform(topo.restFrame[it.d.a], cf, it.d.c), col = it.d.col.map(x => Math.min(1, x));
    const ball = cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1));
    gl.uniform1f(U.uAlpha, f.night ? 0.35 : 0.2);
    drawMesh(ball, trs(c, [1, 0, 0, 0], [0.3, 0.3, 0.3]));
  }
}
function setSignal(side) {
  const s = state.signal;
  s.side = s.side === side ? null : side;
  s.t0 = performance.now() / 1000;
  audio.relay(!!s.side);
}

// The Ghost Ride's pace car: the player's own vehicle, pale and glowing,
// placed where the ghost is on the road.
function drawGhost(g) {
  const f = state.frame, t = f && f.telemetry, pv = playerVehicle();
  if (!g || !t || !pv) return;
  const topo = state.topo[pv.def];
  if (!topo || topo === "loading") return;
  const inv = [t.rot[0], -t.rot[1], -t.rot[2], -t.rot[3]], gq = qaxis([0, 0, 1], g.yaw);
  const lift = t.pos[2] - groundHeight(t.pos[0], t.pos[1]);
  const base = [g.pos[0], g.pos[1], g.pos[2] + lift];
  const nodes = new Float32Array(pv.nodes.length);
  for (let i = 0; i < pv.nodes.length; i += 3) {
    const local = qrot(inv, [pv.nodes[i] - t.pos[0], pv.nodes[i + 1] - t.pos[1], pv.nodes[i + 2] - t.pos[2]]);
    const w = V.add(base, qrot(gq, local));
    nodes[i] = w[0]; nodes[i + 1] = w[1]; nodes[i + 2] = w[2];
  }
  const out = [], off = new Set(pv.off || []);
  buildVehicle(topo, nodes, i => !off.has(i), pv.vis, out, [], null, 0, null);
  for (let k = 0; k < out.length; k += STRIDE) { out[k + 6] = 0.35; out[k + 7] = 0.6; out[k + 8] = 0.9; out[k + 9] = 0.6; }
  gl.uniform1f(U.uAlpha, 0.22 + 0.06 * Math.sin(performance.now() / 120));
  drawMesh(dynMesh("ghost", out));
}

// Spectral Flames exhaust (Ghost Ride reward): blue-violet flames and
// wisps from the tailpipe that grow with throttle.
function drawExhaust(dt) {
  const f = state.frame, t = f && f.telemetry, pv = playerVehicle();
  const ps = state.particles;
  const nitro = !!(pv && pv.nitro);
  const on = nitro || f && f.unlocks && f.unlocks.exhaust_spectral && state.settings.exhaust === "spectral";
  if (on && t && pv && !f.paused) {
    const topo = state.topo[pv.def];
    let src = null;
    if (topo && topo !== "loading") {
      const ex = state.catalog.parts.indexOf("exhaust"), off = new Set(pv.off || []);
      let c = [0, 0, 0], n = 0;
      for (let i = 0; i < topo.nodes; i++) if (topo.nodePart[i] === ex && !off.has(i)) { c = V.add(c, [pv.nodes[i * 3], pv.nodes[i * 3 + 1], pv.nodes[i * 3 + 2]]); n++; }
      if (n) src = V.scale(c, 1 / n);
    }
    if (src) {
      const back = qrot(t.rot, [-1, 0, 0]), vel = qrot(t.rot, [t.speed, 0, 0]);
      const rate = nitro ? 160 : 12 + 90 * t.throttle * Math.min(t.rpm / Math.max(t.redline, 1), 1);
      for (let k = rate * dt; k > 0; k--) {
        if (Math.random() > k) break;
        const jit = [(Math.random() - 0.5) * 0.6, (Math.random() - 0.5) * 0.6, Math.random() * 0.4];
        // Nitro: a long, fast blue-white jet straight out of the tailpipe.
        const push = nitro ? 9 + 4 * Math.random() : 2 + 4 * t.throttle;
        ps.push({ p: V.add(src, V.scale(back, 0.1)), v: V.add(V.scale(vel, 0.8), V.add(V.scale(back, push), V.scale(jit, nitro ? 0.3 : 1))),
          life: 0, max: nitro ? 0.18 + 0.12 * Math.random() : 0.25 + 0.35 * Math.random() * (0.4 + t.throttle), nitro });
      }
    }
  }
  for (const q of ps) { q.life += dt; q.p = V.add(q.p, V.scale(q.v, dt)); q.v[2] += 1.5 * dt; }
  state.particles = ps.filter(q => q.life < q.max).slice(-300);
  for (const q of state.particles) {
    const k = q.life / q.max, size = 0.05 + 0.14 * k;
    const step = Math.min(3, Math.floor(k * 4));
    const col = q.nitro ? mixc([0.06, 0.3, 1.0], [0.2, 0.05, 0.9], step / 3) : mixc([0.25, 0.55, 1.0], [0.45, 0.12, 0.85], step / 3);
    gl.uniform1f(U.uAlpha, (q.nitro ? 0.8 : 0.22) * (1 - k * 0.7));
    // Nitro is blended normally (not added) so it stays blue on a bright road.
    if (q.nitro) gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    drawMesh(cached((q.nitro ? "nitro" : "puff") + step, b => addSphere(b, [0, 0, 0], 1, col, 1)), trs(q.p, [1, 0, 0, 0], [size, size, size]));
    if (q.nitro) gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
  }
}

// Midnight Courier paint (Night Courier reward): deep navy, plus a cyan
// underglow after dark.
const PAINTS = { midnight: { color: [0.02, 0.03, 0.08], glow: [0.1, 0.8, 1.0] },
  // Missions-board rewards (unlock id paint_<key>).
  harvest: { color: [0.85, 0.32, 0.04], name: "Harvest Orange" }, courier: { color: [0.92, 0.7, 0.03], name: "Courier Yellow" },
  teal: { color: [0.03, 0.45, 0.42], name: "Sparrow Teal" }, chrono: { color: [0.62, 0.64, 0.68], name: "Chrono Silver" },
  valley: { color: [0.1, 0.3, 0.12], name: "Valley Green" }, signal: { color: [0.7, 0.02, 0.02], name: "Signal Red" } };
function paintOf(v) {
  if (v.paint) return { color: v.paint }; // traffic cars wear their own colour
  const f = state.frame, p = state.settings.paint;
  if (!f || v.id !== f.player || !PAINTS[p] || !(f.unlocks && f.unlocks["paint_" + p])) return null;
  return PAINTS[p];
}
function drawUnderglow() {
  const f = state.frame, t = f && f.telemetry, pv = playerVehicle();
  if (!t || !pv || !state.sky || !state.sky.night) return;
  const paint = paintOf(pv), topo = state.topo[pv.def];
  if (!paint || !paint.glow || !topo || topo === "loading") return; // only the Midnight paint glows
  const len = topo.length || 4.2;
  gl.uniform1f(U.uAlpha, 0.1 + 0.03 * Math.sin(performance.now() / 300));
  const ground = groundHeight(t.pos[0], t.pos[1]);
  drawMesh(cached("glow" + paint.glow, b => addBox(b, [0, 0, 0], [1, 1, 1], [1, 0, 0, 0], paint.glow, 1)),
    trs([t.pos[0], t.pos[1], ground + 0.06], qaxis([0, 0, 1], Math.atan2(qrot(t.rot, [1, 0, 0])[1], qrot(t.rot, [1, 0, 0])[0])), [len * 0.4, 0.65, 0.01]));
}

// ---------------------------------------------------------------- HUD --
const gctx = document.getElementById("gauges").getContext("2d");
const dctx = document.getElementById("damage").getContext("2d");

function dial(ctx, cx, cy, r, value, max, step, red, label, labelScale) {
  const a0 = Math.PI * 0.75, a1 = Math.PI * 2.25, ang = v => a0 + (a1 - a0) * Math.min(Math.max(v / max, 0), 1);
  ctx.lineWidth = 3; ctx.strokeStyle = "rgba(255,255,255,0.5)";
  ctx.beginPath(); ctx.arc(cx, cy, r, a0, a1); ctx.stroke();
  if (red < max) { ctx.lineWidth = 6; ctx.strokeStyle = "#f22"; ctx.beginPath(); ctx.arc(cx, cy, r, ang(red), a1); ctx.stroke(); }
  ctx.fillStyle = "#eee"; ctx.font = "11px sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
  ctx.lineWidth = 2; ctx.strokeStyle = "#eee";
  for (let v = 0; v <= max + 1e-3; v += step) {
    const a = ang(v), c = Math.cos(a), s = Math.sin(a);
    ctx.beginPath(); ctx.moveTo(cx + c * (r - 10), cy + s * (r - 10)); ctx.lineTo(cx + c * r, cy + s * r); ctx.stroke();
    ctx.fillText(Math.round(v * labelScale), cx + c * (r - 24), cy + s * (r - 24));
  }
  const a = ang(value);
  ctx.lineWidth = 4; ctx.strokeStyle = "#ffa21a";
  ctx.beginPath(); ctx.moveTo(cx - Math.cos(a) * 10, cy - Math.sin(a) * 10); ctx.lineTo(cx + Math.cos(a) * (r - 6), cy + Math.sin(a) * (r - 6)); ctx.stroke();
  ctx.fillStyle = "rgba(255,255,255,0.7)"; ctx.fillText(label, cx, cy + r * 0.55);
}

function damageColor(d) {
  d = Math.min(Math.max(d, 0), 1);
  return `rgb(${Math.round(50 + 195 * d)},${Math.round(215 - 190 * d)},${Math.round(50 - 30 * d)})`;
}

function interactHud() {
  const el = document.getElementById("interact"), it = state.interact;
  el.style.display = it.on ? "block" : "none";
  if (!it.on) return;
  const g = state.frame && state.frame.grab, k = n => key(n).replace(/^Key|^Digit/, "").replace("Bracket", "").replace("Left", "[").replace("Right", "]");
  let html = `<div class="ititle">✋ INTERACTION MODE <span>(${k("interact")} to exit)</span></div>`;
  if (it.holding && g) {
    const kn = g.force > 1000 ? (g.force / 1000).toFixed(1) + " kN" : Math.round(g.force) + " N";
    html += `<div>Holding: <b>${g.label.replace(/_/g, " ")}</b> (${g.kind}, ${Math.round(g.mass)} kg)</div>
      <div>Pull force ${kn} · strength ${strength().toFixed(1)}×</div>
      <div class="ihint">Move mouse: move · wheel: distance · ${k("rotateLeft")}/${k("rotateRight")}: rotate · ${k("strengthDown")} ${k("strengthUp")}: strength · release left button: drop</div>`;
  } else if (it.hover) {
    html += `<div>Under cursor: <b>${it.hover.label.replace(/_/g, " ")}</b> — ${it.hover.what}</div>
      <div class="ok">✔ can be grabbed — hold left mouse button</div>
      <div class="ihint">${it.hover.what === "bolt-on part" ? "Pull hard to tear it off · hold Shift to grab the whole vehicle" : "Drag to move it; it swings and keeps its mass"}</div>`;
  } else {
    html += `<div class="no">Nothing grabbable under the cursor</div><div class="ihint">Point at a vehicle, part, wheel, loose part or dummy · right mouse: look around</div>`;
  }
  if (el.innerHTML !== html) el.innerHTML = html;
}

// Mission HUD: title, objective, timer, warnings and a direction arrow.
const fmtT = s => s >= 60 ? `${Math.floor(s / 60)}:${(s % 60).toFixed(1).padStart(4, "0")}` : s.toFixed(1) + " s";
function missionHud() {
  const el = document.getElementById("mission"), f = state.frame, mi = f && f.mission, t = f && f.telemetry;
  if (!mi || !mi.active) { el.style.display = "none"; return; }
  el.style.display = "block";
  let timer = fmtT(mi.elapsed || 0);
  if (mi.limit) {
    const left = Math.max(0, mi.limit - mi.elapsed);
    timer = `<span class="${left < 10 ? "hot" : ""}">${fmtT(left)}</span> left`;
  }
  let arrow = "";
  if (mi.target && t) {
    const d = V.sub(mi.target, t.pos), fwd = qrot(t.rot, [1, 0, 0]);
    const ang = Math.atan2(d[1], d[0]) - Math.atan2(fwd[1], fwd[0]);
    const dist = Math.hypot(d[0], d[1]);
    arrow = `<div class="marrow"><span style="transform: rotate(${(-ang * 180 / Math.PI).toFixed(0)}deg)">➤</span> ${dist < 1000 ? Math.round(dist) + " m" : (dist / 1000).toFixed(2) + " km"}</div>`;
  }
  const html = `<div class="mtitle">✦ ${mi.title}</div><div class="mtimer">${timer}</div>${arrow}
    <div>${mi.objective || ""}</div>${mi.status ? `<div class="mstatus">${mi.status}</div>` : ""}${mi.warning ? `<div class="mwarn">⚠ ${mi.warning}</div>` : ""}`;
  if (el.innerHTML !== html) el.innerHTML = html;
}

// Toasts for mission events: discoveries, briefings, checkpoints, rewards.
const TOAST = {
  discovered: ["✦", "SECRET MISSION DISCOVERED", 6], hint: ["❂", "", 9], started: ["▶", "", 7], checkpoint: ["✓", "CHECKPOINT", 1.6],
  failed: ["✖", "", 5], completed: ["★", "", 6], reward: ["🎁", "REWARD UNLOCKED", 8],
  cold: ["·", "", 4], start: ["✷", "", 6], died: ["·", "", 6], falter: ["!", "", 2.5],
  repair_unknown: ["?", "", 3], fixed: ["🔧", "", 5], bound: ["✦", "BOUND", 8],
};
function toast(e) {
  const [icon, head, secs] = TOAST[e.kind] || ["•", "", 4];
  const el = document.createElement("div");
  el.className = "toast " + e.kind;
  el.innerHTML = `<div class="ticon">${icon}</div><div><div class="thead">${head || e.title || ""}</div><div class="ttext">${e.kind === "discovered" ? e.text : e.text || ""}</div></div>`;
  document.getElementById("toasts").appendChild(el);
  requestAnimationFrame(() => el.classList.add("show"));
  setTimeout(() => { el.classList.remove("show"); setTimeout(() => el.remove(), 700); }, secs * 1000);
  if (e.kind === "reward" || e.kind === "discovered") buildMenu();
}
const clock = h => `${String(Math.floor(h)).padStart(2, "0")}:${String(Math.floor((h % 1) * 60)).padStart(2, "0")}`;

// Forest of the Forgotten HUD: where you are, what you can do. Never a
// countdown to the engine starting: sitting in a cold car should be tense.
function forestHud() {
  const el = document.getElementById("forest"), fr = state.frame && state.frame.forest;
  const vig = document.getElementById("vignette");
  if (!fr) { el.style.display = "none"; vig.style.opacity = 0; return; }
  el.style.display = "block";
  const K = a => key(a).replace(/^Key/, "");
  let line = "", sub = "";
  const g = fr.inside;
  if (fr.walker) {
    line = fr.door ? `<b>${K("enterExit")}</b>: climb into ${fr.door}` : "On foot. WASD to walk, Shift to run, drag the mouse to look.";
    if (fr.canRepair) sub = `Hold <b>${K("repair")}</b>: work on the car you know`;
  } else if (g) {
    const cond = `condition ${Math.round(g.condition * 100)}%`;
    if (g.state === "dormant") { line = "It's cold in here. Silent."; sub = `<b>${K("enterExit")}</b>: get out` + (g.known ? ` · hold <b>${K("repair")}</b>: repair (${cond})` : ""); }
    else if (g.state === "awake") { line = `It's running. Borrowed time: <b>${fmtT(g.timeLeft)}</b>`; sub = `Stop and hold <b>${K("repair")}</b> to repair (${cond}). At 50% it will answer to you.`; }
    else { line = "It answers to you. It still doesn't feel right."; sub = `${cond} · stop and hold <b>${K("repair")}</b> to keep fixing it`; }
    if (g.stalled) line = "The engine falters…";
  } else {
    line = `<b>${K("enterExit")}</b>: get out and walk. Something is waiting in the clearings.`;
  }
  const html = `<div class="ftitle">FOREST OF THE FORGOTTEN</div><div>${line}</div>${sub ? `<div class="fsub">${sub}</div>` : ""}
    <div class="fsub">Cars that answer to you: ${fr.bound} of ${fr.cars.length}</div>`;
  if (el.innerHTML !== html) el.innerHTML = html;
  // Tension: the edges darken in a dead car and near the wrecks.
  let tense = g && g.state === "dormant" ? 0.85 : 0;
  const cam = state.interact.lastCam;
  if (!tense && cam) for (const c of fr.cars) {
    const v = (state.frame.vehicles || []).find(x => x.id === c.id);
    if (v && c.state === "dormant") tense = Math.max(tense, 0.6 * (1 - Math.min(Math.hypot(v.nodes[0] - cam.eye[0], v.nodes[1] - cam.eye[1]) / 30, 1)));
  }
  vig.style.opacity = tense.toFixed(2);
}

function hud() {
  interactHud();
  forestHud();
  missionHud();
  const f = state.frame, t = f && f.telemetry;
  const st = document.getElementById("status");
  st.style.display = f && f.status ? "block" : "none";
  if (f && f.status) st.textContent = f.status;
  const fpsEl = document.getElementById("fps");
  fpsEl.style.display = state.settings.fps ? "block" : "none";
  fpsEl.textContent = state.fps.value + " FPS";
  document.getElementById("help").style.display = state.settings.help ? "block" : "none";
  if (planeHud()) return; // flying: the plane's instruments instead of the car's
  const onFoot = walking();
  document.getElementById("gauges").style.display = onFoot ? "none" : "block";
  document.getElementById("damage").style.display = onFoot ? "none" : "block";
  const lh = document.getElementById("lightsHud");
  if (lh) lh.style.display = onFoot ? "none" : "block";
  if (!t) return;
  const pv = playerVehicle();
  const topo = pv && state.topo[pv.def];
  const o = t.options;
  if (onFoot) {
    document.getElementById("vname").textContent = "On foot";
    if (f.forest) {
      document.getElementById("vline1").textContent = `${clock(f.hour || 0)} ☾   Map: forest of the forgotten`;
      document.getElementById("vline2").textContent = "Your Ridgeback is parked where you left it.";
    } else {
      const K = key("enterExit").replace(/^Key/, "");
      document.getElementById("vline1").textContent = `${clock(f.hour || 0)} ${f.night ? "☾" : "☀"}   Map: ${f.map.replace(/_/g, " ")}   WASD walk · Shift run · drag the mouse to look`;
      document.getElementById("vline2").textContent = f.onfoot.door ? `${K}: get into the ${f.onfoot.door}` : `Walk up to a vehicle's door and press ${K} to get in`;
    }
    return;
  }
  document.getElementById("vname").textContent = topo && topo.name ? topo.name : "";
  document.getElementById("vline1").textContent = `${clock(f.hour || 0)} ${f.night ? "☾" : "☀"}   Camera: ${CAMERAS[state.camMode]}   Map: ${f.map.replace("_", " ")}` +
    (f.paused ? "   [PAUSED]" : "") + (f.timeScale < 0.99 ? `   slow-mo ${f.timeScale.toFixed(2)}x` : "");
  document.getElementById("vline2").textContent = `ABS ${o.abs ? "on" : "off"}${t.abs ? " (active)" : ""}  TCS ${o.tcs ? "on" : "off"}${t.tcs ? " (active)" : ""}  ESC ${o.esc ? "on" : "off"}${t.esc ? " (active)" : ""}  ` +
    `${o.automatic ? "Automatic" : "Manual"}  Diff ${o.diff_lock ? "locked" : "open"}  Surface: ${t.surfaces[0] || "airborne"}` +
    `   Dummies ${(f.dummies || []).length}  Loose parts ${(f.debris || []).length}` +
    fuelHint(f, t) + (f.tow ? (f.tow.coupled ? `   Trailer hitched (${key("hitch").replace(/^Key/, "")} to unhitch)` : f.tow.inReach ? `   Trailer in reach: press ${key("hitch").replace(/^Key/, "")} to hitch` : "") : "");

  { // lighting channels: the selected one is highlighted
    const topo = pv && state.topo[pv.def], L = state.lights;
    let el = document.getElementById("lightsHud");
    if (!el) { el = document.createElement("div"); el.id = "lightsHud"; el.className = "panel"; document.body.appendChild(el); }
    const html = LIGHTS.map(c => {
      const ok = lightSupported(topo, c.key), sw = lightsOf(pv);
      const st = !ok ? "–" : c.key === "head" ? (sw.head ? `ON ${L.level.head}` : "OFF") : c.key === "high" ? (sw.high ? `ON ${L.level.high}` : "OFF") : L.level[c.key];
      return `<span class="${L.sel === c.key ? "lsel" : ""} ${ok ? "" : "lna"}">${c.name} ${st}</span>`;
    }).join(" · ") + `<span class="lkey"> &nbsp;${key("lights").replace(/^Key/, "")}: lights on/off · ${key("lightSelect").replace(/^Key/, "")}: channel, 0–9: intensity</span>`;
    if (el.innerHTML !== html) el.innerHTML = html;
  }
  const g = gctx;
  g.clearRect(0, 0, 480, 240);
  const kmh = Math.abs(t.speed) * 3.6, maxS = kmh > 200 ? 320 : 240;
  const maxR = Math.ceil((t.redline + 1000) / 1000) * 1000;
  dial(g, 120, 120, 95, t.rpm, maxR, 1000, t.redline, "x1000 rpm", 0.001);
  dial(g, 360, 120, 95, kmh, maxS, 40, maxS + 1, "km/h", 1);
  g.textAlign = "center"; g.fillStyle = "#fff"; g.font = "bold 30px sans-serif";
  g.fillText(String(Math.round(kmh)), 360, 115);
  g.fillStyle = "#ffa21a"; g.font = "bold 34px sans-serif";
  g.fillText(t.gear < 0 ? "R" : t.gear === 0 ? "N" : (t.automatic ? "D" : "") + t.gear, 120, 112);
  // Dashboard lights between the dials: turn-signal arrows, ignition.
  const arrow = (x, dir, lit) => {
    g.fillStyle = lit ? "#3f6" : "rgba(60,255,100,0.13)";
    g.beginPath(); g.moveTo(x + dir * 14, 34); g.lineTo(x, 22); g.lineTo(x, 29); g.lineTo(x - dir * 10, 29);
    g.lineTo(x - dir * 10, 39); g.lineTo(x, 39); g.lineTo(x, 46); g.closePath(); g.fill();
  };
  arrow(228, -1, signalLit("left")); arrow(252, 1, signalLit("right"));
  if (t.ignition === false) { g.fillStyle = "#f44"; g.font = "bold 13px sans-serif"; g.fillText("IGNITION OFF", 240, 228); }
  // Warning lamps from the engine's real state: oil pressure (red) and
  // engine damage (amber), lit only while the engine has the fault.
  {
    g.font = "bold 10px sans-serif"; g.textAlign = "center";
    const oilLow = t.oil !== undefined && t.oil < 0.3 && t.running;
    g.fillStyle = oilLow ? "#f33" : "rgba(255,60,60,0.13)"; g.fillText("OIL", 222, 62);
    const check = (t.engineHealth ?? 1) < 0.85 && t.ignition !== false;
    g.fillStyle = check ? "#ffa21a" : "rgba(255,162,26,0.13)"; g.fillText("ENGINE", 258, 62);
  }
  if (t.tank) { // fuel gauge between the dials, warning lamp when low
    const frac = t.fuel / t.tank, low = frac < 0.12, now = performance.now() / 1000;
    g.fillStyle = "rgba(255,255,255,0.15)"; g.fillRect(205, 196, 70, 8);
    g.fillStyle = frac <= 0 ? "#f33" : low ? "#ffa21a" : "#3d3"; g.fillRect(205, 196, 70 * Math.max(frac, 0), 8);
    g.font = "bold 11px sans-serif"; g.textAlign = "center";
    g.fillStyle = low && (frac <= 0 || Math.floor(now * 2) % 2) ? "#ffa21a" : "#ccc";
    g.fillText(`${t.diesel ? "DIESEL" : "FUEL"} ${t.fuel.toFixed(t.fuel < 10 ? 1 : 0)} L`, 240, 192);
    if (Math.abs(t.speed) > 2 && t.fuelRate > 0) g.fillText(`${(t.fuelRate * 3600 / (Math.abs(t.speed) * 3.6) * 100).toFixed(1)} L/100 km`, 240, 218);
    else if (t.fuelRate > 0) g.fillText(`${(t.fuelRate * 3600).toFixed(1)} L/h`, 240, 218);
  }
  if (t.nitro !== undefined) { // nitro bottle
    g.fillStyle = "rgba(255,255,255,0.15)"; g.fillRect(205, 170, 70, 6);
    g.fillStyle = t.nitroOn ? "#4cf" : "#2a6a8a"; g.fillRect(205, 170, 70 * t.nitro, 6);
    g.font = "bold 10px sans-serif"; g.textAlign = "center"; g.fillStyle = t.nitroOn ? "#6df" : "#9ab";
    g.fillText(t.nitroOn ? "NITRO ON" : "NITRO", 240, 166);
  }
  const bar = (x, v, c) => { g.fillStyle = c; g.fillRect(x, 230 - 60 * v, 8, 60 * v); };
  bar(8, t.throttle, "#3d3"); bar(20, t.brake, "#e33"); bar(32, t.clutch, "#58f");

  // Damage diagram (top view, front up). Parts that came off are dark.
  const d = dctx, parts = state.catalog.parts, P = n => t.parts[parts.indexOf(n)] || 0;
  const lost = new Set(t.detached || []);
  d.clearRect(0, 0, 300, 300);
  d.fillStyle = damageColor(t.damage); d.font = "bold 15px sans-serif"; d.textAlign = "left";
  d.fillText(`Damage ${Math.round(t.damage * 100)}%`, 12, 22);
  const cx = 105, cy = 40;
  const cell = (x, y, w, h, n) => { d.fillStyle = lost.has(n) ? "#333" : damageColor(P(n)); d.fillRect(cx + x, cy + y, w, h); };
  cell(10, 0, 60, 12, "front_bumper"); cell(10, 14, 60, 34, "hood"); cell(0, 14, 8, 34, "fender_fl"); cell(72, 14, 8, 34, "fender_fr");
  cell(0, 50, 8, 34, "door_fl"); cell(72, 50, 8, 34, "door_fr"); cell(0, 86, 8, 30, "door_rl"); cell(72, 86, 8, 30, "door_rr");
  cell(10, 50, 60, 66, "roof"); cell(0, 118, 8, 30, "quarter_rl"); cell(72, 118, 8, 30, "quarter_rr");
  cell(10, 118, 60, 30, "trunk"); cell(10, 150, 60, 12, "rear_bumper");
  // Chassis rails under the body: front zone, cabin floor (frame), rear zone.
  cell(-6, 0, 3, 48, "chassis_front"); cell(83, 0, 3, 48, "chassis_front");
  cell(-6, 50, 3, 66, "frame"); cell(83, 50, 3, 66, "frame");
  cell(-6, 118, 3, 44, "chassis_rear"); cell(83, 118, 3, 44, "chassis_rear");
  const S = t.structure || {};
  // The physical interior inside the cabin outline: dashboard, seats, console.
  const icell = (x, y, w, h, n) => { if (state.catalog.parts.includes(n)) { d.fillStyle = "#111"; d.fillRect(cx + x - 1, cy + y - 1, w + 2, h + 2); cell(x, y, w, h, n); } };
  icell(14, 53, 52, 5, "dashboard"); icell(17, 68, 16, 14, "seat_l"); icell(47, 68, 16, 14, "seat_r");
  icell(36, 66, 8, 20, "console"); icell(16, 95, 48, 10, "seat_rear");
  for (const j of S.JammedDoors || []) { // jammed doors: a white outline
    const r = { door_fl: [0, 50, 8, 34], door_fr: [72, 50, 8, 34], door_rl: [0, 86, 8, 30], door_rr: [72, 86, 8, 30] }[j];
    if (r) { d.strokeStyle = "#fff"; d.lineWidth = 1.5; d.strokeRect(cx + r[0] - 1, cy + r[1] - 1, r[2] + 2, r[3] + 2); }
  }
  const wp = [[-14, 20], [84, 20], [-14, 116], [84, 116]];
  (t.wheels || []).forEach((w, i) => {
    let x = Math.min((Math.abs(w.toe) + Math.abs(w.camber)) * 6, 1);
    if (w.flat) x = Math.max(x, 0.6);
    if (w.broken) x = 1;
    d.fillStyle = w.off ? "#333" : damageColor(x); d.fillRect(cx + wp[i][0], cy + wp[i][1], 10, 28);
    // The arch liner over this wheel: a bar above it (dark once lost).
    const ln = ["liner_fl", "liner_fr", "liner_rl", "liner_rr"][i];
    if (ln) { d.fillStyle = lost.has(ln) ? "#333" : damageColor(P(ln)); d.fillRect(cx + wp[i][0], cy + wp[i][1] - 6, 10, 4); }
    if ((S.Rub || [])[i] && !w.off) { d.strokeStyle = "#f80"; d.lineWidth = 2; d.strokeRect(cx + wp[i][0] - 1, cy + wp[i][1] - 1, 12, 30); } // fender rubbing the tyre
  });
  // Engine components, measured from the soft body (right of the car).
  const ep = t.engineParts;
  if (ep) {
    const ex = 200, pct = x => `${Math.round(Math.min(1, x) * 100)}%`;
    d.font = "bold 11px sans-serif"; d.fillStyle = "#ccc"; d.textAlign = "left";
    d.fillText("ENGINE", ex, 50);
    d.font = "10px sans-serif";
    const row = (y, label, x, warn) => {
      d.fillStyle = damageColor(Math.min(1, x)); d.fillRect(ex, y, 10, 10);
      d.fillStyle = warn ? "#f66" : "#eee"; d.fillText(`${label} ${pct(x)}`, ex + 14, y + 9);
    };
    row(56, "Radiator", ep.radiator, ep.radiator > 0.2);
    row(68, ep.beltOff ? "Cooling (belt)" : "Cooling", ep.cooling || 0, (ep.cooling || 0) > 0.2);
    row(80, "Intake", ep.intake, ep.intake > 0.3);
    row(92, "Head", ep.head, ep.head > 0.3);
    row(104, "Gasket", ep.gasket, ep.gasket > 0.15);
    row(116, "Block", Math.max(ep.block, ep.internal), ep.block > 0.15 || ep.internal > 0.25);
    row(128, "Oil pan", ep.oilPan, ep.oilPan > 0.15 || ep.panTorn > 0);
    row(140, "Exhaust", ep.exhaust || 0, (ep.exhaust || 0) > 0.5);
    row(152, "Belt drive", ep.drive || 0, ep.beltOff);
    row(164, "Gearbox", ep.gearbox || 0, (ep.decoupled || 0) > 0.05);
    row(176, "Mounts", Math.max(ep.mounts, ep.shift), ep.mounts > 0.5);
    d.font = "11px sans-serif";
    d.fillStyle = (t.oil ?? 1) < 0.3 ? "#f66" : "#eee";
    d.fillText(`Oil ${pct(t.oil ?? 1)}`, ex, 200);
    const notes = [];
    if (ep.compression > 0.05) notes.push(`Compr. -${pct(ep.compression)}`);
    if ((ep.deform || 0) >= 0.005) notes.push(`Bent ${Math.round(ep.deform * 100)} cm`);
    if ((ep.decoupled || 0) > 0.05) notes.push(ep.decoupled >= 1 ? "No drive" : `Clutch slip ${pct(ep.decoupled)}`);
    d.fillStyle = "#f66";
    notes.slice(0, 2).forEach((n, i) => d.fillText(n, ex, 213 + i * 12));
  }
  d.font = "12px sans-serif"; d.fillStyle = t.engineTemp > 115 ? "#f44" : "#eee";
  d.fillText(`Engine ${Math.round(t.engineHealth * 100)}%   ${Math.round(t.engineTemp)} °C   coolant ${Math.round(t.coolant * 100)}%`, 12, 252);
  d.fillStyle = "#eee";
  d.fillText(`Chassis F ${Math.round(P("chassis_front") * 100)}% cabin ${Math.round(P("frame") * 100)}% R ${Math.round(P("chassis_rear") * 100)}%` +
    `  bend ${Math.round((S.Bend || 0) * 100)} cm${S.Intrusion > 0.02 ? `  intrusion ${Math.round(S.Intrusion * 100)} cm` : ""}`, 12, 237);
  const inner = [];
  if ((S.LooseSeats || []).length) inner.push(`${S.LooseSeats.length} seat${S.LooseSeats.length > 1 ? "s" : ""} torn loose`);
  if (S.ColumnCollapse > 0.01) inner.push(`column -${Math.round(S.ColumnCollapse * 100)} cm`);
  if (S.SteeringLost) inner.push("steering lost");
  d.fillText(lost.size ? `Lost: ${[...lost].slice(0, 4).join(", ")}${lost.size > 4 ? "…" : ""}` :
    `Radiator ${Math.round(P("radiator") * 100)}%${S.Rack > 0.05 ? `  steering ${Math.round(S.Rack * 100)}% bent` : ""}${(S.JammedDoors || []).length ? "  doors jammed" : ""}`, 12, 272);
  if (inner.length || S.Interior > 0.05) { // the interior's state replaces the g-meter line once it is damaged
    d.fillStyle = S.SteeringLost ? "#f66" : "#eee";
    d.fillText(`Interior ${Math.round((S.Interior || 0) * 100)}%  ${inner.join(", ")}`, 12, 292);
  } else d.fillText(`G lat ${t.latG.toFixed(2)}  long ${t.longG.toFixed(2)}   ${(t.odometer / 1000).toFixed(1)} km`, 12, 292);
}

// Achievement notification (shown once when unlocked).
function showAchievement(a) {
  const el = document.getElementById("achievement");
  el.innerHTML = `<div class="trophy">🏆</div><div><div class="small">${a.secret ? "SECRET ACHIEVEMENT UNLOCKED" : "ACHIEVEMENT UNLOCKED"}</div><div class="title">${a.name}</div><div class="small">${a.description}</div></div>`;
  el.classList.add("show");
  clearTimeout(showAchievement.timer);
  showAchievement.timer = setTimeout(() => el.classList.remove("show"), 7000);
}

// --------------------------------------------------------------- menu --
function cmd(c, arg = "", val = 0) { state.cmds.push({ cmd: c, arg, val }); }

function buildMenu() {
  const m = document.getElementById("menu"), cat = state.catalog;
  let html = `<h1>OPEN ROAD SIMULATOR</h1><div class="desc">Soft-body vehicle physics sandbox. Physics simulated in Go at 2000 Hz.</div>
    <h2>Campaign, missions, challenges, tasks and achievements</h2><div class="row"><button id="openjobs">🗺 Missions</button><button id="opench">🏁 Challenges</button><button id="openplane">✈ Fly the plane</button><button id="opentasks">📋 Tasks on this map</button><button id="openach">🏆 Achievements</button></div>
    <div class="row"><button id="opencampaign">Campaign: four missions ▶</button>
    <span class="desc">Story missions with their own vehicles. Finish them to unlock the Halcyon '58 Saloon.</span></div><h2>Vehicles</h2>`;
  cat.vehicles.forEach((v, i) => {
    if (isLocked(v.id)) {
      html += `<div class="row"><button disabled>🔒 ${v.name}</button><span class="desc">${(cat.lockHints || {})[v.id] || "Complete the Campaign"} to unlock.</span></div>`;
      return;
    }
    html += `<div class="row"><button data-cmd="vehicle" data-arg="${v.id}">${v.name}</button>
      <span class="desc">${v.engine}, ${Math.round(v.power_kw)} kW, ${v.drivetrain}, ${Math.round(v.mass_kg)} kg: ${v.description}</span>
      <button data-cmd="park" data-arg="${v.id}" data-keep="1">Park one ahead</button></div>`;
  });
  for (const t of cat.trailers || []) html += `<div class="row"><button data-cmd="trailer" data-arg="${t.id}">Trailer: ${t.name}</button>
      <span class="desc">${Math.round(t.mass_kg)} kg: ${t.description}</span></div>`;
  html += `<button data-cmd="clear_parked" data-keep="1">Remove parked vehicles and trailers</button>
    <button data-cmd="dummy" data-keep="1">Spawn crash test dummy (M)</button>
    <button data-cmd="clear_dummies" data-keep="1">Remove dummies</button>
    <button data-cmd="clear_debris" data-keep="1">Clear loose parts</button><h2>Maps</h2>`;
  const groups = {};
  for (const mp of cat.maps) (groups[mp.category || "Other"] = groups[mp.category || "Other"] || []).push(mp);
  for (const g of Object.keys(groups)) {
    html += `<div class="mapcat">${g}</div>`;
    for (const mp of groups[g]) html += `<div class="row"><button data-cmd="map" data-arg="${mp.id}">${mp.id.replace(/_/g, " ")}</button><span class="desc">${mp.description}</span></div>`;
  }
  html += `<h2>Teleport</h2>`;
  for (const s of state.spawns) html += `<button data-cmd="teleport" data-arg="${s.name}">${s.name.replace(/_/g, " ")}</button>`;
  html += `<h2>Camera</h2>`;
  CAMERAS.forEach((c, i) => { html += `<button data-cam="${i}">${c}</button>`; });
  html += `<h2>Driving settings</h2>`;
  const opts = [["abs", "ABS"], ["tcs", "Traction control"], ["esc", "Stability control (ESC)"], ["steer_assist", "Speed-sensitive steering"],
    ["automatic", "Automatic gearbox"], ["arcade_reverse", "Brake to reverse (automatic)"], ["diff_lock", "Lock differentials"],
    ["auto_clutch", "Auto clutch (manual gearbox)"]];
  for (const [k, label] of opts) html += `<label><input type="checkbox" data-opt="${k}"> ${label}</label>`;
  const T = state.settings.traffic, sel = (id, opts, v) => `<select id="${id}">${opts.map(([k, l]) => `<option value="${k}" ${k === v ? "selected" : ""}>${l}</option>`).join("")}</select>`;
  html += `<h2>TRAFFIC <span class="desc" id="trafficstat"></span></h2>
    <label><input type="checkbox" id="tr_on" ${T.enabled ? "checked" : ""}> Enable traffic</label>
    <label><input type="checkbox" id="tr_resp" ${T.respawn ? "checked" : ""}> Traffic respawning</label>
    <div class="row">Density ${sel("tr_den", [["low", "Low"], ["medium", "Medium"], ["high", "High"], ["very_high", "Very high"]], T.density)}
    &nbsp; Vehicle variety ${sel("tr_var", [["low", "Cars only"], ["normal", "Cars, vans and pickups"], ["high", "Everything: trucks, buses, sports cars"]], T.variety)}
    &nbsp; Speed ${sel("tr_spd", [["slow", "Slow"], ["normal", "Normal"], ["fast", "Fast"]], T.speed)}</div>
    <div class="row">Maximum traffic vehicles <input type="range" id="tr_max" min="1" max="24" step="1" value="${T.max}"> <span id="tr_maxv">${T.max}</span>
    <span class="desc">Traffic drives on the map's roads with full soft-body physics near you; above 16 cars needs a fast CPU.</span></div>`;
  const FR = fuelRate();
  html += `<h2>Fuel</h2><div class="row">Fuel use <select id="fuelrate"><option value="0" ${FR == 0 ? "selected" : ""}>Off (never runs out)</option>
    <option value="1" ${FR == 1 ? "selected" : ""}>Realistic (a tank lasts ~600 km)</option>
    <option value="6" ${FR == 6 ? "selected" : ""}>Game (6×: a tank lasts ~1–2 hours of driving)</option>
    <option value="15" ${FR == 15 ? "selected" : ""}>Fast (15×)</option></select>
    <button data-cmd="fuel_delivery" data-keep="1">Emergency fuel delivery (+15 L)</button>
    <span class="desc">Refuel at petrol stations: stop at a pump and hold ${key("refuel").replace(/^Key/, "")}.</span></div>`;
  html += `<h2>Display</h2><label><input type="checkbox" id="setfps"> Show FPS counter (F)</label><label><input type="checkbox" id="sethelp"> Show controls help (H)</label>`;
  html += `<h2>Interaction mode (${key("interact").replace("Key", "")})</h2><div class="row">Pull strength <input type="range" id="str" min="0.5" max="10" step="0.5" value="${strength()}"> <span id="strv">${strength().toFixed(1)}×</span>
    <span class="desc">Higher strength tears off bolted parts sooner; the stainless parts of heavy vehicles need more.</span></div>`;
  html += `<h2>Controls <span class="desc">(click a key to change it, Esc to cancel)</span></h2><div class="keys">`;
  for (const a of Object.keys(DEFAULT_KEYS)) {
    const k = state.rebinding === a ? "press a key…" : key(a);
    html += `<div class="row"><span class="kl">${KEY_LABELS[a]}</span><button data-bind="${a}">${k}</button></div>`;
  }
  html += `</div><button data-reset-keys="1">Reset controls to defaults</button>`;
  const f = state.frame || {}, un = f.unlocks || {};
  html += `<h2>Secrets <span class="desc">— three hidden missions in the open world</span></h2><div id="secretlist"></div>
    <button data-cmd="abort_mission" data-keep="1" id="abortm">Abandon current mission</button>`;
  html += `<h2>Cosmetics</h2><div class="row">Paint <select id="paint"><option value="factory">Factory colour</option>
    ${un.paint_midnight ? `<option value="midnight">Midnight Courier</option>` : `<option disabled>??? (locked)</option>`}
    ${Object.entries(PAINTS).filter(([k, p]) => p.name).map(([k, p]) => un["paint_" + k] ? `<option value="${k}">${p.name}</option>` : `<option disabled>${p.name} (Missions reward)</option>`).join("")}</select>
    &nbsp; Exhaust effect <select id="exhaust"><option value="off">Standard</option>
    ${un.exhaust_spectral ? `<option value="spectral">Spectral Flames</option>` : `<option disabled>??? (locked)</option>`}</select></div>`;
  html += `<h2>Simulation</h2><div class="row">Time of day <input type="range" id="tod" min="0" max="23.75" step="0.25" value="${f.hour || 10}"> <span id="todv">${clock(f.hour || 10)}</span>
    <span class="desc">Some things only happen after dark.</span></div><div class="row">Time scale <input type="range" id="ts" min="0.05" max="1" step="0.05" value="1"> <span id="tsv">1.00x</span>
    <button data-cmd="pause" data-keep="1">Pause / resume</button></div>
    <h2>Achievements</h2><div id="achlist"></div>
    <h2>Vehicle</h2><button data-cmd="recover">Recover here (R)</button><button data-cmd="respawn">Respawn (Backspace)</button><button data-close="1">Resume</button>`;
  m.innerHTML = html;
  m.querySelectorAll("button[data-cmd]").forEach(b => b.onclick = () => {
    cmd(b.dataset.cmd, b.dataset.arg || "");
    if (!b.dataset.keep) toggleMenu(false);
  });
  m.querySelectorAll("button[data-cam]").forEach(b => b.onclick = () => { setCamera(Number(b.dataset.cam)); toggleMenu(false); });
  m.querySelector("button[data-close]").onclick = () => toggleMenu(false);
  m.querySelector("#opencampaign").onclick = () => { toggleMenu(false); showScreen("campaign"); };
  m.querySelector("#opentasks").onclick = () => { toggleMenu(false); showScreen("tasks"); };
  m.querySelector("#openach").onclick = () => { toggleMenu(false); showScreen("achievements"); };
  m.querySelector("#opench").onclick = () => { toggleMenu(false); showScreen("challenges"); };
  m.querySelector("#openjobs").onclick = () => { toggleMenu(false); showScreen("jobs"); };
  m.querySelector("#openplane").onclick = () => { toggleMenu(false); cmd("plane"); };
  m.querySelectorAll("input[data-opt]").forEach(c => c.onchange = () => cmd("option", c.dataset.opt));
  const sf = m.querySelector("#setfps"), sh = m.querySelector("#sethelp");
  sf.checked = state.settings.fps; sh.checked = state.settings.help;
  sf.onchange = () => { state.settings.fps = sf.checked; saveSettings(); };
  sh.onchange = () => { state.settings.help = sh.checked; saveSettings(); };
  m.querySelectorAll("button[data-bind]").forEach(b => b.onclick = () => { state.rebinding = b.dataset.bind; buildMenu(); });
  m.querySelector("button[data-reset-keys]").onclick = () => { state.settings.keys = {}; saveSettings(); buildMenu(); };
  const sr = m.querySelector("#str");
  sr.oninput = () => { state.settings.strength = Number(sr.value); saveSettings(); m.querySelector("#strv").textContent = Number(sr.value).toFixed(1) + "x"; };
  const tod = m.querySelector("#tod");
  tod.oninput = () => { cmd("time", "", Number(tod.value)); m.querySelector("#todv").textContent = clock(Number(tod.value)); };
  const ps = m.querySelector("#paint"), ex = m.querySelector("#exhaust");
  ps.value = PAINTS[state.settings.paint] && un["paint_" + state.settings.paint] ? state.settings.paint : "factory";
  ex.value = state.settings.exhaust === "spectral" && un.exhaust_spectral ? "spectral" : "off";
  ps.onchange = () => { state.settings.paint = ps.value; saveSettings(); };
  ex.onchange = () => { state.settings.exhaust = ex.value; saveSettings(); };
  const tr = () => {
    Object.assign(state.settings.traffic, { enabled: m.querySelector("#tr_on").checked, respawn: m.querySelector("#tr_resp").checked,
      density: m.querySelector("#tr_den").value, variety: m.querySelector("#tr_var").value, speed: m.querySelector("#tr_spd").value,
      max: Number(m.querySelector("#tr_max").value) });
    m.querySelector("#tr_maxv").textContent = state.settings.traffic.max;
    saveSettings();
    sendTraffic();
  };
  for (const id of ["tr_on", "tr_resp", "tr_den", "tr_var", "tr_spd"]) m.querySelector("#" + id).onchange = tr;
  m.querySelector("#tr_max").oninput = tr;
  m.querySelector("#fuelrate").onchange = e => { state.settings.fuelRate = Number(e.target.value); saveSettings(); cmd("fuel_rate", "", state.settings.fuelRate); };
  const ts = m.querySelector("#ts");
  ts.oninput = () => { cmd("timescale", "", Number(ts.value)); m.querySelector("#tsv").textContent = Number(ts.value).toFixed(2) + "x"; };
}

function syncMenu() {
  const f = state.frame, t = f && f.telemetry;
  if (!t || !state.menuOpen) return;
  document.querySelectorAll("#menu input[data-opt]").forEach(c => { c.checked = !!t.options[c.dataset.opt]; });
  const tsEl = document.getElementById("trafficstat"), tf = state.frame && state.frame.traffic;
  if (tsEl && tf) tsEl.textContent = !tf.available ? "— not available on this map" : tf.enabled ? `— ${tf.count} vehicles on the roads (target ${tf.target})` : "— off";
  const sl = document.getElementById("secretlist");
  if (sl && f.secrets) {
    const html = f.secrets.map(x => x.discovered
      ? `<div class="row">${x.completed ? "★" : "✦"} <b>${x.title}</b> <span class="desc">${x.completed ? "completed" + (x.best ? `, best ${fmtT(x.best)}` : "") : "discovered — not yet completed"}</span></div>`
      : `<div class="row">❔ <b>???</b> <span class="desc"><i>${x.riddle}</i></span></div>`).join("");
    if (sl.innerHTML !== html) sl.innerHTML = html;
  }
  const ab = document.getElementById("abortm");
  if (ab) ab.style.display = f.mission && f.mission.active ? "inline-block" : "none";
  const al = document.getElementById("achlist");
  if (al && f.achievements) {
    const html = f.achievements.map(a => a.unlocked
      ? `<div class="row">🏆 <b>${a.name}</b> <span class="desc">${a.description}</span></div>`
      : a.secret ? `<div class="row">🔒 <b>???</b> <span class="desc">Secret achievement</span></div>`
      : `<div class="row">🔒 <b>${a.name}</b> <span class="desc">${a.description}</span></div>`).join("");
    if (al.innerHTML !== html) al.innerHTML = html;
  }
}

function toggleMenu(open = !state.menuOpen) {
  state.menuOpen = open;
  if (open) buildMenu(); // reflects newly unlocked rewards and found secrets
  document.getElementById("menu").style.display = open ? "block" : "none";
  if (open) {
    const ts = document.getElementById("ts");
    if (ts && state.frame) { ts.value = state.frame.timeScale; document.getElementById("tsv").textContent = state.frame.timeScale.toFixed(2) + "x"; }
  }
}

function setCamera(i) {
  if (i === 3 && state.camMode !== 3) {
    const c = camera(0), d = V.norm(V.sub(c.target, c.eye));
    state.free = { pos: c.eye, yaw: Math.atan2(d[1], d[0]), pitch: Math.asin(d[2]) };
  }
  state.camMode = i;
  state.look.yaw = state.look.pitch = 0;
}

// -------------------------------------------------------------- input --
const BLOCK = new Set(["Tab", "Space", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Backspace", "F1", "F2"]);
addEventListener("keydown", e => {
  if (state.rebinding) { // capturing a new key in the Controls menu
    e.preventDefault();
    if (e.code !== "Escape") { state.settings.keys[state.rebinding] = e.code; saveSettings(); }
    state.rebinding = null;
    buildMenu();
    return;
  }
  if (BLOCK.has(e.code)) e.preventDefault();
  audio.start();
  if (e.repeat) return;
  state.keys[e.code] = true;
  const is = a => e.code === key(a);
  if (state.showroom.open) {
    const S = state.showroom;
    if (e.code === "Escape") closeShowroom();
    if (e.target && (e.target.tagName === "INPUT" || e.target.tagName === "SELECT")) return; // typing a name or text
    if (e.code === "ArrowLeft") { S.yaw += 0.3; S.idle = 0; }
    if (e.code === "ArrowRight") { S.yaw -= 0.3; S.idle = 0; }
    return;
  }
  if (state.campaignUI.screen) { campaignKey(e); return; }
  if (state.garage.open) { garageKey(e, is); return; }
  if (e.code === "Tab" || e.code === "Escape") { toggleMenu(); return; }
  if (is("help") || e.code === "F1") { state.settings.help = !state.settings.help; saveSettings(); }
  if (is("fps")) { state.settings.fps = !state.settings.fps; saveSettings(); }
  if (state.menuOpen) return;
  if (is("garage")) { openGarage(); return; }
  if (is("plane")) { cmd("plane"); return; }
  if (flying()) { // in the cockpit: only the keys that mean something in a plane
    if (is("camera")) setCamera((state.camMode + 1) % 4);
    if (is("enterExit")) cmd("enter_exit");
    if (is("recover") || is("respawn")) cmd("recover");
    if (is("pause")) cmd("pause");
    if (is("interact")) setInteract(!state.interact.on);
    return;
  }
  if (is("horn") && !walking()) audio.horn(true, playerVehicle());
  if (is("hazard") && !walking()) setSignal("both");
  // Nitro: Ё. On Mac keyboards that key reports IntlBackslash instead of Backquote.
  if ((is("nitro") || key("nitro") === "Backquote" && e.code === "IntlBackslash") && !walking()) { e.preventDefault(); cmd("nitro"); }
  if (is("signalLeft") && !walking()) setSignal("left");
  if (is("signalRight") && !walking()) setSignal("right");
  if (is("ignition")) cmd("ignition");
  if (is("hitch")) cmd("hitch");
  if (is("lightSelect") && !walking()) selectLightChannel();
  if (is("lights") && !walking()) toggleLights(e.shiftKey);
  // Number keys (top row and keypad) set the selected lighting channel's
  // intensity, unless a digit was rebound to another action in the menu.
  const digit = /^(?:Digit|Numpad)(\d)$/.exec(e.code);
  if (digit && !walking() && !Object.keys(DEFAULT_KEYS).some(a => key(a) === e.code)) { setLightLevel(Number(digit[1])); return; }
  if (is("emergency") && !walking()) {
    const pv = playerVehicle(), topo = pv && state.topo[pv.def];
    if (topo && topo.items && topo.items.some(it => it.d.t === "beacon_a")) state.beacons = !state.beacons;
    else toast({ kind: "hint", title: "", text: "Only the fire engine has emergency lights" });
  }
  if (is("interact")) { setInteract(!state.interact.on); return; }
  if (is("strengthUp")) { state.settings.strength = Math.min(10, strength() + 0.5); saveSettings(); }
  if (is("strengthDown")) { state.settings.strength = Math.max(0.5, strength() - 0.5); saveSettings(); }
  const free = state.camMode === 3, holding = state.interact.holding;
  if (is("camera")) setCamera((state.camMode + 1) % 4);
  if (!free && !holding && is("shiftUp")) cmd("shift_up");
  if (!free && !holding && is("shiftDown")) cmd("shift_down");
  if (is("enterExit")) cmd("enter_exit");
  if (is("dummy")) cmd("dummy");
  if (is("seatDummy")) cmd("seat_dummy", e.shiftKey ? "next" : "");
  if (is("recover")) cmd("recover");
  if (is("respawn")) cmd("respawn");
  if (is("automatic")) cmd("option", "automatic");
  if (is("diffLock")) cmd("option", "diff_lock");
  if (is("pause")) cmd("pause");
  if (is("park")) { const p = playerVehicle(); if (p) cmd("park", p.def); }
});
addEventListener("keyup", e => {
  state.keys[e.code] = false;
  if (e.code === key("horn")) audio.horn(false);
});
addEventListener("blur", () => { state.keys = {}; audio.horn(false); });

// Fuel hints on the HUD: at a pump, low fuel with the way to a station.
function fuelHint(f, t) {
  const fi = f.fuelInfo, Y = key("refuel").replace(/^Key/, "");
  if (!fi || !t.tank) return "";
  if (fi.atPump) return fi.filling ? `   Refuelling… ${t.fuel.toFixed(0)}/${t.tank} L` : t.fuel < t.tank - 0.5 ? `   At the pump: stop and hold ${Y} to refuel` : "   Tank full";
  if (t.fuel / t.tank < 0.12 && fi.station != null) {
    const fwd = qrot(t.rot, [1, 0, 0]);
    const rel = Math.atan2(fi.dir[1], fi.dir[0]) - Math.atan2(fwd[1], fwd[0]);
    const arrows = ["↑", "↖", "←", "↙", "↓", "↘", "→", "↗"];
    const a = arrows[((Math.round(rel / (Math.PI / 4)) % 8) + 8) % 8];
    return `   ⛽ LOW FUEL: station ${fi.station > 1000 ? (fi.station / 1000).toFixed(1) + " km" : Math.round(fi.station) + " m"} ${a}`;
  }
  return "";
}

// Traffic settings live in the browser (saved with the other settings) and
// are sent to the server at start and whenever they change.
function sendTraffic() { cmd("traffic", JSON.stringify(state.settings.traffic)); }

// ------------------------------------------------------------ lighting --
// Lighting channels, each with an intensity 0-9 (0 = off). U selects the
// channel the number keys 0-9 adjust (headlights at first); a channel the vehicle doesn't have can't
// be selected. Headlights and high beams also drive the pop-up pods and the
// beam that lights the road at night.
const LIGHTS = [
  { key: "head", name: "Headlights", tags: ["lamp_head", "popup_lens"] },
  { key: "high", name: "High beams", tags: ["lamp_head", "popup_lens"] },
  { key: "rear", name: "Rear lights", tags: ["lamp_rear"] },
  { key: "dome", name: "Interior light", tags: ["lamp_dome"] },
  { key: "dash", name: "Dashboard", tags: ["needle_rpm", "needle_speed"] },
  { key: "extra", name: "Extra lights", tags: ["lamp_extra"] },
];
const lightK = ch => state.lights.level[ch] / 6;           // 0 .. 1.5
// The light switch of a vehicle (server state, per vehicle). Previews (no
// vehicle) use state.lights.preview. The player's intensities (0-9) scale
// their own lamps; other vehicles burn at the standard level.
function lightsOf(veh) {
  if (!veh) return state.lights.preview || { head: true, high: false };
  return { head: !!veh.head, high: !!veh.high };
}
function headKOf(veh) {
  const s = lightsOf(veh), mine = !veh || (state.frame && veh.id === state.frame.player);
  const kh = mine ? Math.max(lightK("head"), 1 / 6) : 1, kb = mine ? Math.max(lightK("high"), 1 / 6) : 1;
  return Math.max(s.head ? kh : 0, s.high ? kb * 1.25 : 0);
}
const headK = () => headKOf(playerVehicle());
// Pop-up pods: the player's are animated, others snap to their switch.
const popupOf = veh => !veh || (state.frame && veh.id === state.frame.player) ? state.lights.popup : (veh.head || veh.high ? 1 : 0);
// Headlamps still on the car (torn-off or removed lamps light nothing).
function lampsPresent(topo, veh) {
  if (!topo || !topo.items) return false;
  const off = new Set((veh && veh.off) || []);
  return topo.items.some(it => (it.d.t === "lamp_head" || it.d.t === "popup_lens") && !topo.anchors[it.d.a].some(n => off.has(n) || topo.removedSet.has(n)));
}
function lightSupported(topo, ch) {
  const c = LIGHTS.find(l => l.key === ch);
  return !!(topo && topo.items && c && topo.items.some(it => c.tags.includes(it.d.t)));
}
function playerTopo() { const pv = playerVehicle(), t = pv && state.topo[pv.def]; return t && t !== "loading" ? t : null; }
// beamLevel: road-lighting strength and high-beam share for the player.
function beamLevel(topo) {
  const pv = playerVehicle(), sw = lightsOf(pv), popups = topo && topo.items && topo.items.some(it => it.d.t === "popup_lens");
  if (!pv || !lampsPresent(topo, pv) || (popups && state.lights.popup < 0.95)) return { k: 0, high: 0 };
  const k = headKOf(pv) * (sw.high ? 1.12 : 1);
  return { k, high: sw.high ? 1 : 0 };
}
function saveLights() { localStorage.setItem("orsim.lights", JSON.stringify({ level: state.lights.level })); }
function selectLightChannel() {
  const topo = playerTopo(), S = state.lights;
  const avail = LIGHTS.filter(c => lightSupported(topo, c.key)).map(c => c.key);
  if (!avail.length) return;
  S.sel = avail[(avail.indexOf(S.sel) + 1) % avail.length]; // wraps round
  toast({ kind: "hint", title: "", text: `Lighting: ${LIGHTS.find(c => c.key === S.sel).name} (${S.level[S.sel]}) · 0–9 set intensity · U next channel` });
}
function setLightLevel(n, ch = state.lights.sel) {
  const topo = playerTopo(), c = LIGHTS.find(l => l.key === ch);
  if (!lightSupported(topo, ch)) { toast({ kind: "hint", title: "", text: `${c.name}: not installed on this vehicle` }); return; }
  state.lights.level[ch] = n;
  saveLights();
  // On the headlight channels the number keys are also the switch: 0 off.
  const sw = lightsOf(playerVehicle());
  if (ch === "head" && (n > 0) !== sw.head) cmd("lights", n > 0 ? "on" : "off");
  if (ch === "high" && (n > 0) !== sw.high) cmd("lights", "high");
}
// L: headlights on / off; Shift+L: high beams.
function toggleLights(high) {
  const pv = playerVehicle(), topo = playerTopo();
  if (!pv || !lightSupported(topo, "head")) { toast({ kind: "hint", title: "", text: "This vehicle has no headlights" }); return; }
  const L = state.lights.level, sw = lightsOf(pv);
  if (high) { if (!sw.high && L.high === 0) L.high = 6; }
  else if (!sw.head && L.head === 0) L.head = 6; // switched on: at least the standard level
  saveLights();
  cmd("lights", high ? "high" : "head");
  const on = high ? !sw.high : !sw.head;
  toast({ kind: "hint", title: "", text: `${high ? "High beams" : "Headlights"} ${on ? "on" : "off"}` });
}
// Pop-up pods rise (~0.6 s) while the headlights or high beams are on.
function updatePopups(dt) {
  const L = state.lights, sw = lightsOf(playerVehicle()), up = sw.head || sw.high;
  L.popup = Math.min(1, Math.max(0, L.popup + (up ? 1 : -1) * dt / 0.6));
}
// Glows around the player's lit lamps (stronger at night).
// Engine smoke: puffs rise from each damaged engine at the rate and in the
// colour the server reports (white steam, blue-grey oil smoke, black soot),
// then drift up, spread and fade; a moving car leaves a trail.
const SMOKE_COL = { steam: [0.92, 0.93, 0.95], oil: [0.42, 0.45, 0.52], black: [0.06, 0.06, 0.06] };
// Drawn in the transparent pass (blending on, depth writes off).
function drawSmoke(dt) {
  const f = state.frame;
  dt = Math.min(0.1, dt || 0);
  const P = state.smoke || (state.smoke = []);
  for (const v of (f && f.vehicles) || []) {
    const s = v.smoke;
    if (!s || v.far) continue;
    const acc = state.smokeAcc || (state.smokeAcc = {});
    acc[v.id] = (acc[v.id] || 0) + dt * (4 + 26 * s.k);
    while (acc[v.id] >= 1 && P.length < 400) {
      acc[v.id] -= 1;
      const j = () => (Math.random() - 0.5) * 0.4;
      P.push({ p: [s.p[0] + j(), s.p[1] + j(), s.p[2]], v: [j() * 0.5, j() * 0.5, 0.8 + 0.8 * s.k], age: 0,
        life: 1.6 + 2.2 * s.k, r: 0.15 + 0.15 * s.k, col: SMOKE_COL[s.kind] || SMOKE_COL.oil, a: 0.25 + 0.35 * s.k });
    }
  }
  for (let i = P.length - 1; i >= 0; i--) {
    const q = P[i];
    q.age += dt;
    if (q.age > q.life) { P.splice(i, 1); continue; }
    q.p = V.add(q.p, V.scale(q.v, dt));
    q.v[2] *= 1 - 0.4 * dt; // buoyancy fades as it cools
    const k = q.age / q.life, r = q.r * (1 + 3 * k);
    gl.uniform1f(U.uAlpha, q.a * (1 - k) * Math.min(1, q.age * 6));
    drawMesh(cached("smoke" + q.col, b => addSphere(b, [0, 0, 0], 1, q.col, 0)), trs(q.p, [1, 0, 0, 0], [r, r, r]));
  }
}
function drawLampGlows() {
  const f = state.frame, pv = playerVehicle(), t = f && f.telemetry;
  const topo = playerTopo();
  if (!pv || !topo || walking() || !t) return;
  const off = new Set(pv.off || []), frames = [], night = f.night;
  for (const it of topo.items) {
    const tag = it.d.t;
    let k = 0;
    if (tag === "lamp_head" || (tag === "popup_lens" && state.lights.popup > 0.95)) k = headKOf(pv) * (night ? 1 : 0.35);
    else if (tag === "lamp_extra") k = lightK("extra") * (night ? 1 : 0.4);
    else if (tag === "lamp_dome") k = lightK("dome") * (night ? 0.8 : 0.25);
    else if (tag === "lamp_rear" && t.brake > 0.05) k = night ? 0.6 : 0.3;
    else if (tag === "lamp_rear") k = lightK("rear") * (night ? 0.5 : 0);
    if (k <= 0.01) continue;
    const a = topo.anchors[it.d.a];
    if (off.has(a[0]) || off.has(a[1]) || off.has(a[2])) continue;
    const cf = frames[it.d.a] || (frames[it.d.a] = anchorFrame(pv.nodes, a));
    let c = it.d.c;
    if (tag === "popup_lens") { const q = qaxis(V.norm(it.d.x), -1.45 * state.lights.popup); c = V.add(it.d.p, qrot(q, V.sub(c, it.d.p))); }
    c = xform(topo.restFrame[it.d.a], cf, c);
    const col = tag === "lamp_rear" ? [1, 0.1, 0.05] : tag === "lamp_dome" ? [1, 0.9, 0.7] : [1, 0.95, 0.85];
    const ball = cached("glowball" + col, b => addSphere(b, [0, 0, 0], 1, col, 1));
    gl.uniform1f(U.uAlpha, Math.min(0.5, 0.18 * k));
    const r = tag === "lamp_dome" ? 0.35 : 0.16 + 0.06 * k;
    drawMesh(ball, trs(c, [1, 0, 0, 0], [r, r, r]));
  }
}

// ------------------------------------------------------------ showroom --
// Kestrel KX: a full-screen showroom with a large rotatable preview drawn
// by the game renderer, the nine configurations, specifications and a
// builder for custom configurations (incompatible parts are disabled; the
// server validates every build).
let KX = null;
const isKX = id => /^(kx_(classic|modern)|aoba)/.test(id);
const configCount = id => id.startsWith("aoba") ? 14 : 9;
// Customizers, fetched per vehicle (every drivable vehicle has one).
const CUSTOM = {};
async function customData(id) {
  const base = id.split("@")[0];
  if (!CUSTOM[base]) {
    const r = await fetch("/api/custom?id=" + encodeURIComponent(base));
    CUSTOM[base] = r.ok ? await r.json() : null;
  }
  return CUSTOM[base];
}
// Saved configurations live in the browser: { base id: [{ name, cfg }] }.
const CONFIGS_KEY = "orsim.configs";
const loadConfigs = () => JSON.parse(localStorage.getItem(CONFIGS_KEY) || "{}");
function saveConfigs(all) { localStorage.setItem(CONFIGS_KEY, JSON.stringify(all)); }
function savedFor(base) { return loadConfigs()[base] || []; }
function setSaved(base, list) { const all = loadConfigs(); all[base] = list; saveConfigs(all); }
// Part categories (tabs); slots not listed go to "Body".
const SLOT_TAB = {
  engine: "Mechanical", transmission: "Mechanical", chassis: "Mechanical", suspension: "Mechanical", drivetrain: "Mechanical", wheels: "Mechanical", exhaust: "Mechanical",
  seats: "Interior", dashboard: "Interior", interior: "Interior",
  cargo: "Equipment", roof: "Equipment", lights: "Equipment",
};
const TABS = ["Mechanical", "Body", "Interior", "Equipment", "Disassembly", "Paint"];

async function openShowroom(id) {
  const g = await customData(id);
  if (!g) return;
  openGarage(false);
  const pv = playerVehicle(), cur = pv && pv.def.split("@")[0] === g.id ? pv.def : null;
  state.showroom = { open: true, g, preset: "stock", cfg: Object.assign({}, g.stock), id: g.id, specs: g.presets[0].specs, err: "",
    yaw: 0.75, pitch: 0.22, dist: 7.2, lights: false, pop: 0, drag: null, idle: 0, tab: "Mechanical", saved: -1,
    liv: clone(activeLivery(g.id)) || newLivery() };
  const P = g.presets.find(p => p.id === cur);
  if (P) showroomPreset(P.key, false);
  else if (cur) { // you are driving a custom build of this vehicle: start from it
    for (const kv of cur.split("@")[1].split(";")) { const [k, v] = kv.split("="); if (v) state.showroom.cfg[k] = v; }
    await showroomSet(null, null, false);
  }
  document.body.classList.add("inshowroom");
  document.getElementById("showroom").style.display = "block";
  showroomPanel();
}
function closeShowroom(back = true) {
  state.showroom.open = false;
  document.body.classList.remove("inshowroom");
  document.getElementById("showroom").style.display = "none";
  if (back) openGarage(true);
}
function showroomPreset(key, redraw = true) {
  const S = state.showroom, p = S.g.presets.find(x => x.key === key);
  Object.assign(S, { preset: key, cfg: Object.assign({}, p.config), id: p.id, specs: p.specs, err: "", saved: -1 });
  topology(S.id);
  if (redraw) showroomPanel();
}
// showroomSet fits a part (or, with slot null, re-validates the whole
// build) and fetches the build's id and specifications from the server.
async function showroomSet(slot, opt, redraw = true) {
  const S = state.showroom;
  if (slot) { S.cfg[slot] = opt; S.preset = "custom"; }
  const r = await getJSON(`/api/kx/specs?gen=${S.g.id}&config=${encodeURIComponent(JSON.stringify(S.cfg))}`);
  if (r.error) S.err = r.error;
  else { Object.assign(S, { err: "", id: r.id, specs: r.specs }); topology(r.id); }
  if (redraw) showroomPanel();
}
// Load a saved configuration (parts that no longer exist fall back to stock).
async function showroomLoad(i) {
  const S = state.showroom, c = savedFor(S.g.id)[i];
  if (!c) return;
  S.cfg = Object.assign({}, S.g.stock);
  for (const sl of S.g.slots) if (c.cfg[sl.key] && sl.options.some(o => o.key === c.cfg[sl.key])) S.cfg[sl.key] = c.cfg[sl.key];
  S.cfg.rm = c.cfg.rm || ""; // removed components
  S.liv = clone(c.paint) || newLivery(); // its paint (older saves: factory paint)
  if (S.paint) { S.paint.sel = -1; S.paint.undo = []; }
  S.preset = "custom"; S.saved = i;
  await showroomSet(null, null);
}
// ------------------------------------------------------- disassembly --
// The removed components are part of the configuration (cfg.rm, "a.b.c"),
// so they are saved, loaded and driven like every other part choice.
function rmList() { const r = state.showroom.cfg.rm || ""; return r ? r.split(".") : []; }
function partsInCat(cat) { return (state.showroom.parts || []).filter(p => p.category === cat).map(p => p.key); }
async function setRemoved(keys, remove) {
  const S = state.showroom, set = new Set(rmList());
  for (const k of keys) remove ? set.add(k) : set.delete(k);
  S.cfg.rm = [...set].sort().join(".");
  S.preset = "custom";
  await showroomSet(null, null);
}
// The components of the current build (fetched once per build without
// removals: what is installed depends on the chosen parts).
async function loadParts() {
  const S = state.showroom;
  const cfg = Object.assign({}, S.cfg, { rm: "" });
  const r = await getJSON(`/api/kx/specs?gen=${S.g.id}&config=${encodeURIComponent(JSON.stringify(cfg))}`);
  if (r.error || S.partsFor === r.id) return;
  S.partsFor = r.id;
  S.parts = (await getJSON("/api/parts?id=" + encodeURIComponent(r.id))).parts || [];
  if (S.open && S.tab === "Disassembly") showroomPanel();
}
function disassemblyHtml() {
  const S = state.showroom, sp = S.specs || {}, rm = new Set(rmList());
  loadParts();
  if (!S.parts) return `<div class="srdesc">Loading components…</div>`;
  const cats = [...new Set(S.parts.map(p => p.category))];
  const inst = S.parts.filter(p => !rm.has(p.key)).length;
  let h = `<div class="srdis">
    <div class="srdsum">Mass <b>${Math.round(sp.mass_kg)} kg</b> · power <b>${sp.power_kw} kW</b> · installed <b>${inst}</b> · removed <b>${S.parts.length - inst}</b> of ${S.parts.length}</div>
    <div><button data-strip="all">Strip to the chassis</button><button data-strip="none" ${rm.size ? "" : "disabled"}>Install everything</button></div>`;
  for (const c of cats) {
    const ps = S.parts.filter(p => p.category === c), nr = ps.filter(p => rm.has(p.key)).length;
    h += `<div class="srdcat"><span>${c}</span> <button data-rmcat="${c}" data-on="1" ${nr === ps.length ? "disabled" : ""}>Remove all</button><button data-rmcat="${c}" data-on="0" ${nr ? "" : "disabled"}>Install all</button></div>`;
    for (const p of ps) {
      const off = rm.has(p.key);
      h += `<div class="srdrow ${off ? "off" : ""}" title="${p.effect || ""}"><span class="nm">${off ? "✕" : "●"} ${p.name}</span>
        <span class="kg">${p.mass_kg ? p.mass_kg.toFixed(p.mass_kg < 10 ? 1 : 0) + " kg" : ""}</span>
        <button data-rm="${p.key}" data-on="${off ? "0" : "1"}">${off ? "Install" : "Remove"}</button></div>`;
      if (off && p.effect) h += `<div class="srdeff">${p.effect}</div>`;
    }
  }
  if (rm.size) h += `<div class="srdcat"><span>Removed</span></div><div class="srdesc">${S.parts.filter(p => rm.has(p.key)).map(p => p.name).join(", ")}</div>`;
  return h + `</div>`;
}

// Why an option can't be fitted with the rest of the build ("" if it can).
function kxBlocked(g, cfg, slot, opt) {
  for (const r of g.rules) {
    if (r.slot === slot && r.option === opt && !r.allowed.includes(cfg[r.needs])) return r.why;
    if (r.needs === slot && cfg[r.slot] === r.option && !r.allowed.includes(opt)) return r.why;
  }
  return "";
}
function showroomPanel() {
  const S = state.showroom, g = S.g, sp = S.specs || {}, P = g.presets.find(p => p.key === S.preset) || {};
  const row = (k, v) => `<tr><td>${k}</td><td>${v}</td></tr>`;
  const saved = savedFor(g.id), brand = g.id.startsWith("kx_") || g.id.startsWith("tora") || g.id === "aoba" ? "KESTREL" : "CUSTOMIZE";
  const changed = g.slots.filter(sl => S.cfg[sl.key] !== g.stock[sl.key]).length, nrm = rmList().length;
  let h = `<div class="srbrand">${brand}</div><h1>${g.name}</h1><div class="srera">${g.era}</div>
    <div class="srpresets">${g.presets.map(p => `<button data-preset="${p.key}" class="${p.key === S.preset ? "sel" : ""}">${p.name}</button>`).join("")}</div>
    <div class="srdesc">${S.preset === "custom" ? `Custom build: ${changed} part${changed === 1 ? "" : "s"} changed from stock${nrm ? `, ${nrm} component${nrm === 1 ? "" : "s"} removed` : ""}.` : P.desc || ""}</div>
    <table class="srspecs">${row("Engine", sp.engine)}${row("Power", `${sp.power_kw} kW @ ${Math.round(sp.power_rpm)} rpm`)}${row("Torque", `${Math.round(sp.torque_nm)} N·m`)}
    ${row("Weight", `${Math.round(sp.mass_kg)} kg · ${sp.power_to_weight} W/kg`)}${row("Drivetrain", sp.drivetrain)}${row("Gearbox", `${sp.gears}-speed, ${Math.round(sp.shift_s * 1000)} ms shifts`)}
    ${row("Suspension", `${sp.spring_kNm} kN/m springs, ${sp.travel_mm} mm travel, ${sp.ride_mm} mm floor`)}${row("Tyres", sp.tyres)}
    ${row("Steering lock", `${sp.lock_deg}°`)}${row("Downforce area", (sp.downforce || 0).toFixed(2) + " m²")}</table>
    <h2>Saved configurations <span>${saved.length ? "click to load" : "none yet"}</span></h2>
    <div class="srsaved">${saved.map((c, i) => `<button data-load="${i}" class="${i === S.saved ? "sel" : ""}">${c.name.replace(/</g, "&lt;")}</button>`).join("")}</div>
    <div class="srsave"><input id="srname" maxlength="32" placeholder="Name" value="${S.saved >= 0 && saved[S.saved] ? saved[S.saved].name.replace(/"/g, "&quot;") : ""}">
      <button data-act="save">Save as new</button><button data-act="overwrite" ${S.saved < 0 ? "disabled" : ""}>Update</button>
      <button data-act="rename" ${S.saved < 0 ? "disabled" : ""}>Rename</button><button data-act="dup" ${S.saved < 0 ? "disabled" : ""}>Duplicate</button>
      <button data-act="del" ${S.saved < 0 ? "disabled" : ""}>Delete</button></div>
    <h2>Parts</h2><div class="srtabs">${TABS.filter(t => t === "Disassembly" || t === "Paint" || g.slots.some(sl => (SLOT_TAB[sl.key] || "Body") === t)).map(t => `<button data-tab="${t}" class="${t === S.tab ? "sel" : ""}">${t}</button>`).join("")}</div><div class="srbuild">`;
  if (S.tab === "Disassembly") h += disassemblyHtml();
  if (S.tab === "Paint") h += paintHtml();
  for (const sl of g.slots) {
    if ((SLOT_TAB[sl.key] || "Body") !== S.tab) continue;
    const mod = S.cfg[sl.key] !== g.stock[sl.key];
    h += `<label class="${mod ? "mod" : ""}">${sl.name}<select data-slot="${sl.key}">` + sl.options.map(o => {
      const why = o.key === S.cfg[sl.key] ? "" : kxBlocked(g, S.cfg, sl.key, o.key);
      return `<option value="${o.key}" ${o.key === S.cfg[sl.key] ? "selected" : ""} ${why ? "disabled" : ""} title="${why || o.desc}">${o.key === S.cfg[sl.key] ? "● " : ""}${o.name}${why ? " ✕" : ""}</option>`;
    }).join("") + `</select></label>`;
  }
  h += `</div><div class="srerr">${S.err}</div>
    <div class="srbtns"><button data-act="lights">${S.lights ? "Lights off" : "Lights on"}</button>
    <button data-act="drive" class="srdrive" ${S.err ? "disabled" : ""}>Drive this car</button><button data-act="back">Back</button></div>
    <div class="srhint">● installed · ✕ needs another part first · drag the car to rotate · wheel to zoom · Esc back</div>`;
  const el = document.getElementById("srpanel");
  el.innerHTML = h;
  el.querySelectorAll("[data-preset]").forEach(b => b.onclick = () => { S.saved = -1; showroomPreset(b.dataset.preset); });
  el.querySelectorAll("[data-tab]").forEach(b => b.onclick = () => { S.tab = b.dataset.tab; showroomPanel(); });
  el.querySelectorAll("[data-load]").forEach(b => b.onclick = () => showroomLoad(Number(b.dataset.load)));
  el.querySelectorAll("select[data-slot]").forEach(x => x.onchange = () => showroomSet(x.dataset.slot, x.value));
  el.querySelectorAll("[data-rm]").forEach(b => b.onclick = () => setRemoved([b.dataset.rm], b.dataset.on === "1"));
  el.querySelectorAll("[data-rmcat]").forEach(b => b.onclick = () => setRemoved(partsInCat(b.dataset.rmcat), b.dataset.on === "1"));
  el.querySelectorAll("[data-strip]").forEach(b => b.onclick = () => {
    const p = (S.parts || []).filter(x => ["Body panels", "Lights", "Glass & mirrors", "Trim & accessories", "Interior"].includes(x.category) && x.key !== "steering_wheel");
    setRemoved(b.dataset.strip === "all" ? p.map(x => x.key) : rmList(), b.dataset.strip === "all");
  });
  const name = () => (el.querySelector("#srname").value || "").trim() || `${g.name.split(" ").slice(-1)[0]} build ${savedFor(g.id).length + 1}`;
  const act = (a, fn) => { const b = el.querySelector(`[data-act="${a}"]`); if (b) b.onclick = fn; };
  // Saved configurations carry their paint (livery) with the parts.
  act("save", () => { const l = savedFor(g.id); l.push({ name: name(), cfg: Object.assign({}, S.cfg), paint: clone(S.liv) }); setSaved(g.id, l); S.saved = l.length - 1; showroomPanel(); });
  act("overwrite", () => { const l = savedFor(g.id); if (l[S.saved]) { l[S.saved].cfg = Object.assign({}, S.cfg); l[S.saved].paint = clone(S.liv); setSaved(g.id, l); } showroomPanel(); });
  act("rename", () => { const l = savedFor(g.id); if (l[S.saved]) { l[S.saved].name = name(); setSaved(g.id, l); } showroomPanel(); });
  act("dup", () => { const l = savedFor(g.id); const c = l[S.saved]; if (c) { l.push({ name: c.name + " (copy)", cfg: Object.assign({}, c.cfg), paint: clone(c.paint) }); setSaved(g.id, l); S.saved = l.length - 1; } showroomPanel(); });
  act("del", () => { const l = savedFor(g.id); l.splice(S.saved, 1); setSaved(g.id, l); S.saved = -1; showroomPanel(); });
  act("lights", () => { S.lights = !S.lights; showroomPanel(); });
  act("back", () => closeShowroom());
  act("drive", () => { setActiveLivery(g.id, S.liv); cmd("vehicle", S.id); closeShowroom(false); });
  if (S.tab === "Paint") paintBind(el);
}
{
  const view = () => document.getElementById("srview");
  addEventListener("pointerdown", e => {
    if (!state.showroom.open || e.target !== view()) return;
    if (paintPointer("down", e)) { state.showroom.idle = 0; return; } // drawing on the car
    state.showroom.drag = [e.clientX, e.clientY];
  });
  addEventListener("pointerup", e => { if (state.showroom.open) { paintPointer("up", e); state.showroom.drag = null; } });
  addEventListener("pointermove", e => {
    const S = state.showroom;
    if (S.open && paintPointer("move", e)) { S.idle = 0; return; }
    if (!S.open || !S.drag) return;
    S.yaw -= (e.clientX - S.drag[0]) * 0.008;
    S.pitch = Math.min(1.2, Math.max(-0.05, S.pitch + (e.clientY - S.drag[1]) * 0.006));
    S.drag = [e.clientX, e.clientY];
    S.idle = 0;
  });
  addEventListener("wheel", e => { const S = state.showroom; if (S.open && e.target === view()) S.dist = Math.min(14, Math.max(3.5, S.dist * (1 + e.deltaY * 0.001))); });
}
// The preview: the configured car on a turntable, studio-lit.
function renderShowroom(dt, w, h) {
  const S = state.showroom, topo = state.topo[S.id];
  const panelW = Math.min(460, w / devicePixelRatio * 0.4) * devicePixelRatio;
  gl.clearColor(0.08, 0.085, 0.1, 1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.viewport(0, 0, w - panelW, h);
  gl.enable(gl.DEPTH_TEST); gl.disable(gl.CULL_FACE); gl.disable(gl.BLEND);
  gl.useProgram(prog);
  S.idle += dt;
  if (!S.drag && S.idle > 3) S.yaw += dt * 0.25;
  S.pop = Math.min(1, Math.max(0, S.pop + (S.lights ? 1 : -1) * dt / 0.6));
  const target = [0, 0, 0.55], cp = Math.cos(S.pitch);
  const eye = [target[0] + S.dist * cp * Math.cos(S.yaw), target[1] + S.dist * cp * Math.sin(S.yaw), target[2] + S.dist * Math.sin(S.pitch)];
  S.cam = { eye, target, fov: 0.62, aspect: (w - panelW) / h }; // for painting on the preview
  gl.uniformMatrix4fv(U.uVP, false, mul(perspective(0.62, (w - panelW) / h, 0.1, 200), lookAt(eye, target, [0, 0, 1])));
  gl.uniform3fv(U.uSun, V.norm([0.35, 0.55, 0.85])); gl.uniform3fv(U.uSunCol, [1, 0.98, 0.95]); gl.uniform3fv(U.uAmb, [0.85, 0.88, 0.95]);
  gl.uniform3fv(U.uCam, eye); gl.uniform3fv(U.uFog, [0.08, 0.085, 0.1]); gl.uniform1f(U.uFogK, 0.004);
  gl.uniform1f(U.uHeadOn, 0); gl.uniform1i(U.uLampN, 0); gl.uniform1f(U.uAlpha, 1); gl.uniform1f(U.uInst, 0);
  drawMesh(cached("srfloor", b => addCylY(b, [0, 0, 0], 1, 0.01, qaxis([1, 0, 0], Math.PI / 2), [0.16, 0.16, 0.18], 0, 48)), trs([0, 0, -0.012], [1, 0, 0, 0], [4.2, 4.2, 1]));
  if (!topo || topo === "loading") { if (!topo) topology(S.id); return; }
  const saved = state.lights; // the preview has its own light switch
  state.lights = { sel: null, popup: S.pop, preview: { head: S.lights, high: false }, level: { head: S.lights ? 7 : 0, high: 0, rear: 6, dome: S.lights ? 5 : 0, dash: 6, extra: S.lights ? 7 : 0 } };
  const out = [], glass = [], liv = S.liv || null, tex = liv && liveryTexture(liv, topo), dd = tex ? [] : null;
  buildVehicle(topo, topo.rest, i => !topo.removedSet.has(i), topo.restVis || null, out, glass, { rpm: 900, redline: 7000, speed: 0, throttle: 0, brake: 0, clutch: 0 }, 0, null, null, liv, dd);
  state.lights = saved;
  const m = dynMesh("srcar", out); drawMesh(m);
  drawStruts(topo, topo.rest, i => !topo.removedSet.has(i));
  if (dd) drawDecals([{ tex, data: dd }]);
  for (const wh of topo.wheels || []) {
    const X = [wh[3], 0, 0], Z = [0, 0, wh[3]], p = [wh[0], wh[1], wh[2]];
    if (wh[4] > 0.4) for (const s of [-1, 1]) drawWheel(basis(V.add(p, [0, s * wh[4] * 0.26, 0]), X, [0, wh[4] * 0.47, 0], Z), topo.rim || [0.6, 0.6, 0.6], topo.spokes);
    else drawWheel(basis(p, X, [0, wh[4], 0], Z), topo.rim || [0.6, 0.6, 0.6], topo.spokes);
  }
  if (glass.length) {
    gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false);
    gl.uniform1f(U.uAlpha, 0.4); drawMesh(dynMesh("srglass", glass));
    gl.depthMask(true); gl.disable(gl.BLEND); gl.uniform1f(U.uAlpha, 1);
  }
  state.dyn.srcar.used = true;
  if (state.dyn.srglass) state.dyn.srglass.used = true;
}

// ------------------------------------------------------ vehicle select --
// J opens a garage of every vehicle in the game with a rendered preview;
// arrows / A,D / W,S (or the mouse) choose, Enter spawns, J or Esc closes.
// Garage entries: every drivable vehicle, then the trailers (spawned behind you).
const garageList = () => state.catalog.vehicles.concat((state.catalog.trailers || []).map(t => Object.assign({ trailer: true }, t)));
function openGarage(open = true) {
  const G = state.garage, list = garageList();
  G.open = open;
  const el = document.getElementById("garage");
  el.style.display = open ? "block" : "none";
  if (!open) return;
  const pv = playerVehicle(), cur = pv ? list.findIndex(v => v.id === pv.def) : -1;
  G.sel = cur >= 0 ? cur : 0;
  el.innerHTML = `<h1>Choose a vehicle</h1><div class="gsub">← → select · Enter spawn · J / Esc close</div><div class="ggrid">` +
    list.map((v, i) => `<div class="gcard${v.trailer ? " gtrailer" : ""}${isLocked(v.id) ? " glocked" : ""}" data-i="${i}">${isLocked(v.id) ? `<div class="glock">🔒 ${/^vireo/.test(v.id) ? "Arden missions" : "Campaign"}</div>` : ""}<div class="gimg"></div><div class="gname">${v.trailer ? "Trailer: " : ""}${v.name}</div>${v.trailer ? "" : `<div class="gkx">${isKX(v.id) ? configCount(v.id) + " configurations · " : ""}customize${savedFor(v.id).length ? ` · ${savedFor(v.id).length} saved` : ""}</div>`}
      <div class="gstats">${v.trailer ? `${Math.round(v.mass_kg)} kg · parks behind you · K to hitch (trucks only)` : `${v.engine} · ${Math.round(v.power_kw)} kW · ${v.drivetrain} · ${Math.round(v.mass_kg)} kg`}${v.category === "truck" ? " · tows" : ""}</div>
      <div class="gdesc">${v.description || ""}</div>
      ${pv && v.id === pv.def ? `<div class="gcur">current</div>` : ""}</div>`).join("") + `</div>`;
  el.querySelectorAll(".gcard").forEach(c => {
    const i = Number(c.dataset.i), topo = state.topo[list[i].id];
    if (topo && topo !== "loading") c.querySelector(".gimg").appendChild(vehiclePreview(topo));
    c.onmouseenter = () => { G.sel = i; garageHighlight(); };
    c.onclick = () => garageSpawn(i);
  });
  garageHighlight();
}
function garageHighlight() {
  document.querySelectorAll("#garage .gcard").forEach(c => c.classList.toggle("sel", Number(c.dataset.i) === state.garage.sel));
  const s = document.querySelector("#garage .gcard.sel");
  if (s) s.scrollIntoView({ block: "nearest" });
}
function garageSpawn(i) {
  const v = garageList()[i];
  if (isLocked(v.id)) { toast({ kind: "hint", title: "", text: `🔒 The ${v.name}: ${(state.catalog.lockHints || {})[v.id] || "earned in the Campaign"}` }); return; }
  if (!v.trailer) { openShowroom(v.id); return; } // every vehicle: customize, then drive
  cmd(v.trailer ? "trailer" : "vehicle", v.id);
  openGarage(false);
}
function garageKey(e, is) {
  const G = state.garage, n = garageList().length, cols = 3;
  const move = d => { G.sel = (G.sel + d + n) % n; garageHighlight(); e.preventDefault(); };
  if (e.code === "Escape" || is("garage")) openGarage(false);
  else if (e.code === "ArrowRight" || e.code === "KeyD") move(1);
  else if (e.code === "ArrowLeft" || e.code === "KeyA") move(-1);
  else if (e.code === "ArrowDown" || e.code === "KeyS") move(Math.min(cols, n));
  else if (e.code === "ArrowUp" || e.code === "KeyW") move(-Math.min(cols, n));
  else if (e.code === "Enter" || e.code === "Space") { e.preventDefault(); garageSpawn(G.sel); }
}
// A three-quarter view of a vehicle's skin and wheels, rasterised once in
// software with a depth buffer (2x supersampled) and cached on its topology.
function vehiclePreview(topo) {
  const W = 260, H = 140;
  if (!topo.preview) {
    const SS = 2, w = W * SS, h = H * SS;
    const d = V.norm([Math.cos(0.6), Math.sin(0.6), 0.42]); // toward the camera: front-left, above
    const f = V.scale(d, -1), r = V.norm(V.cross(f, [0, 0, 1])), u = V.cross(r, f);
    const L = V.norm([0.3, 0.6, 0.9]), R = topo.rest;
    const tris = []; // [p0, p1, p2, colour, emissive]
    const P = i => [R[i * 3], R[i * 3 + 1], R[i * 3 + 2]];
    const gone = topo.removedSet || new Set();
    for (let t = 0; t < topo.tris.length / 3; t++) {
      const m = topo.mats[t];
      if (m >= 6) continue; // inner trim / engine bay: only seen once panels are lost
      if (gone.has(topo.tris[t * 3]) || gone.has(topo.tris[t * 3 + 1]) || gone.has(topo.tris[t * 3 + 2]) || (topo.restVis && topo.restVis[t] === "0")) continue;
      tris.push([P(topo.tris[t * 3]), P(topo.tris[t * 3 + 1]), P(topo.tris[t * 3 + 2]), m === 1 ? [0.06, 0.09, 0.12] : matColor(topo, m), m === 4 || m === 5]);
    }
    for (const wh of topo.wheels || []) {
      const N = 20, pt = (a, rad, y) => [wh[0] + rad * Math.cos(a), y, wh[2] + rad * Math.sin(a)];
      for (const sy of [-1, 1]) {
        const y = wh[1] + sy * wh[4] / 2, c0 = [wh[0], y, wh[2]];
        for (let k = 0; k < N; k++) {
          const a0 = k / N * 2 * Math.PI, a1 = (k + 1) / N * 2 * Math.PI;
          tris.push([c0, pt(a0, wh[3] * 0.62, y), pt(a1, wh[3] * 0.62, y), topo.rim || [0.6, 0.6, 0.6], false]);
          tris.push([pt(a0, wh[3] * 0.62, y), pt(a0, wh[3], y), pt(a1, wh[3], y), [0.03, 0.03, 0.03], false]);
          tris.push([pt(a0, wh[3] * 0.62, y), pt(a1, wh[3], y), pt(a1, wh[3] * 0.62, y), [0.03, 0.03, 0.03], false]);
        }
        for (let k = 0; k < N; k++) { // tread
          const a0 = k / N * 2 * Math.PI, a1 = (k + 1) / N * 2 * Math.PI, y2 = wh[1] - sy * wh[4] / 2;
          if (sy > 0) tris.push([pt(a0, wh[3], y), pt(a1, wh[3], y), pt(a1, wh[3], y2), [0.02, 0.02, 0.02], false], [pt(a0, wh[3], y), pt(a1, wh[3], y2), pt(a0, wh[3], y2), [0.02, 0.02, 0.02], false]);
        }
      }
    }
    // Fit the projection to the canvas.
    let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (const t of tris) for (let k = 0; k < 3; k++) {
      const sx = V.dot(t[k], r), sy = V.dot(t[k], u);
      x0 = Math.min(x0, sx); x1 = Math.max(x1, sx); y0 = Math.min(y0, sy); y1 = Math.max(y1, sy);
    }
    const sc = Math.min((w - 16 * SS) / (x1 - x0), (h - 16 * SS) / (y1 - y0));
    const ox = w / 2 - sc * (x0 + x1) / 2, oy = h / 2 + sc * (y0 + y1) / 2;
    const zbuf = new Float32Array(w * h).fill(-Infinity), img = new Uint8ClampedArray(w * h * 4);
    for (const t of tris) {
      const n = V.norm(V.cross(V.sub(t[1], t[0]), V.sub(t[2], t[0])));
      const k = t[4] ? 1 : 0.3 + 0.7 * Math.abs(V.dot(n, L));
      const col = t[3].map(c => 255 * Math.min(1, Math.pow(Math.max(c * k, 0), 1 / 2.2)));
      const q = t.slice(0, 3).map(p => [ox + sc * V.dot(p, r), oy - sc * V.dot(p, u), V.dot(p, d)]);
      const area = (q[1][0] - q[0][0]) * (q[2][1] - q[0][1]) - (q[2][0] - q[0][0]) * (q[1][1] - q[0][1]);
      if (Math.abs(area) < 1e-9) continue;
      const bx0 = Math.max(0, Math.floor(Math.min(q[0][0], q[1][0], q[2][0]))), bx1 = Math.min(w - 1, Math.ceil(Math.max(q[0][0], q[1][0], q[2][0])));
      const by0 = Math.max(0, Math.floor(Math.min(q[0][1], q[1][1], q[2][1]))), by1 = Math.min(h - 1, Math.ceil(Math.max(q[0][1], q[1][1], q[2][1])));
      for (let py = by0; py <= by1; py++) for (let px = bx0; px <= bx1; px++) {
        const x = px + 0.5, y = py + 0.5;
        const b0 = ((q[1][0] - x) * (q[2][1] - y) - (q[2][0] - x) * (q[1][1] - y)) / area;
        const b1 = ((q[2][0] - x) * (q[0][1] - y) - (q[0][0] - x) * (q[2][1] - y)) / area;
        const b2 = 1 - b0 - b1;
        if (b0 < 0 || b1 < 0 || b2 < 0) continue;
        const z = b0 * q[0][2] + b1 * q[1][2] + b2 * q[2][2], o = py * w + px;
        if (z <= zbuf[o]) continue;
        zbuf[o] = z;
        img[o * 4] = col[0]; img[o * 4 + 1] = col[1]; img[o * 4 + 2] = col[2]; img[o * 4 + 3] = 255;
      }
    }
    const big = document.createElement("canvas"); big.width = w; big.height = h;
    big.getContext("2d").putImageData(new ImageData(img, w, h), 0, 0);
    const cv = document.createElement("canvas"); cv.width = W; cv.height = H;
    const g = cv.getContext("2d"); g.imageSmoothingQuality = "high"; g.drawImage(big, 0, 0, W, H);
    topo.preview = cv;
  }
  const c = document.createElement("canvas"); c.width = W; c.height = H;
  c.getContext("2d").drawImage(topo.preview, 0, 0);
  return c;
}

let drag = null;
canvas.addEventListener("contextmenu", e => e.preventDefault());
canvas.addEventListener("mousedown", e => {
  audio.start();
  state.interact.mouse = [e.offsetX, e.offsetY];
  if (state.interact.on && e.button === 0) { // grab
    state.interact.hover = pick();
    startGrab();
    return;
  }
  drag = [e.clientX, e.clientY]; canvas.style.cursor = "grabbing";
  state.clickAt = [e.clientX, e.clientY];
});
addEventListener("mouseup", e => {
  if (state.interact.on && e.button === 0) { releaseGrab(); return; }
  // A click (no drag) on foot presses a dump truck's control button.
  const c = state.clickAt;
  state.clickAt = null;
  if (c && e.button === 0 && walking() && Math.hypot(e.clientX - c[0], e.clientY - c[1]) < 5) pressButton();
  drag = null; canvas.style.cursor = state.interact.on ? "crosshair" : "grab";
});
canvas.addEventListener("wheel", e => {
  if (!state.interact.on) return;
  e.preventDefault();
  state.interact.dist = Math.min(Math.max(state.interact.dist * (e.deltaY > 0 ? 1.1 : 0.9), 1.5), 80);
}, { passive: false });
addEventListener("mousemove", e => {
  if (e.target === canvas) state.interact.mouse = [e.offsetX, e.offsetY];
  if (!drag) updateButtonHover();
  if (!drag) return;
  const dx = (e.clientX - drag[0]) * 0.005, dy = (e.clientY - drag[1]) * 0.005;
  drag = [e.clientX, e.clientY];
  if (walking()) {
    state.walkLook.yaw -= dx;
    state.walkLook.pitch = Math.min(Math.max(state.walkLook.pitch - dy, -1.3), 1.3);
  } else if (state.camMode === 3) {
    state.free.yaw -= dx;
    state.free.pitch = Math.min(Math.max(state.free.pitch - dy, -1.5), 1.5);
  } else {
    state.look.yaw = Math.min(Math.max(state.look.yaw - dx, -2.6), 2.6);
    state.look.pitch = Math.min(Math.max(state.look.pitch - dy, -1), 1);
    state.look.idle = 0;
  }
});

function driverInput(dt) {
  const k = state.keys, on = c => (k[c] ? 1 : 0);
  const input = { throttle: 0, brake: 0, steer: 0, clutch: 0, handbrake: 0 };
  state.flyIn = flying() ? planeInput(dt) : null; // the plane's controls (plane.js)
  if (state.flyIn) return input;
  if (uiOpen() || state.camMode === 3) return input;
  input.throttle = Math.max(on("KeyW"), on("ArrowUp"));
  input.brake = Math.max(on("KeyS"), on("ArrowDown"));
  input.steer = on("KeyA") + on("ArrowLeft") - on("KeyD") - on("ArrowRight");
  input.handbrake = on("Space");
  const target = on("ShiftLeft");
  state.clutch += Math.sign(target - state.clutch) * Math.min(Math.abs(target - state.clutch), 4 * dt);
  input.clutch = state.clutch;
  const gp = navigator.getGamepads ? [...navigator.getGamepads()].find(g => g) : null;
  if (gp) {
    const dead = x => (Math.abs(x) < 0.1 ? 0 : x);
    input.throttle = Math.max(input.throttle, gp.buttons[7] ? gp.buttons[7].value : 0);
    input.brake = Math.max(input.brake, gp.buttons[6] ? gp.buttons[6].value : 0);
    input.steer = Math.min(Math.max(input.steer - dead(gp.axes[0]), -1), 1);
    if (gp.buttons[1] && gp.buttons[1].pressed) input.handbrake = 1;
  }
  input.steer = Math.min(Math.max(input.steer, -1), 1);
  return input;
}

// -------------------------------------------------------------- audio --
const audio = {
  ctx: null,
  start() {
    if (this.ctx) { if (this.ctx.state === "suspended") this.ctx.resume(); return; }
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return;
    const c = this.ctx = new AC();
    const master = c.createGain(); master.gain.value = 0.35; master.connect(c.destination);
    this.filter = c.createBiquadFilter(); this.filter.type = "lowpass"; this.filter.frequency.value = 600;
    this.engineGain = c.createGain(); this.engineGain.gain.value = 0.2;
    this.filter.connect(this.engineGain); this.engineGain.connect(master);
    this.osc = [c.createOscillator(), c.createOscillator(), c.createOscillator()];
    this.osc[0].type = "sawtooth"; this.osc[1].type = "square"; this.osc[2].type = "sine";
    const mix = [0.5, 0.25, 0.6];
    this.osc.forEach((o, i) => { const g = c.createGain(); g.gain.value = mix[i]; o.connect(g); g.connect(this.filter); o.start(); });
    const noiseBuf = c.createBuffer(1, c.sampleRate * 2, c.sampleRate), nd = noiseBuf.getChannelData(0);
    for (let i = 0; i < nd.length; i++) nd[i] = Math.random() * 2 - 1;
    const noise = (type, freq, q) => {
      const src = c.createBufferSource(); src.buffer = noiseBuf; src.loop = true;
      const f = c.createBiquadFilter(); f.type = type; f.frequency.value = freq; f.Q.value = q;
      const g = c.createGain(); g.gain.value = 0;
      src.connect(f); f.connect(g); g.connect(master); src.start();
      return g;
    };
    this.squeal = noise("bandpass", 950, 8);
    this.gravel = noise("lowpass", 350, 1);
    // Damaged-engine layers (silent unless the engine is running damaged):
    // a metallic knock at crank rate and a bearing / valve-train rattle.
    this.knockOsc = c.createOscillator(); this.knockOsc.type = "square";
    const kf = c.createBiquadFilter(); kf.type = "bandpass"; kf.frequency.value = 1400; kf.Q.value = 4;
    this.knock = c.createGain(); this.knock.gain.value = 0;
    this.knockOsc.connect(kf); kf.connect(this.knock); this.knock.connect(master); this.knockOsc.start();
    this.rattle = noise("bandpass", 2600, 3);
    this.master = master;
  },
  // Turn-signal relay: tick when the lamp lights, tock when it goes dark.
  relay(on) { this.relayLit = null; if (!on) this.click(900, 0.12); },
  click(freq, vol) {
    const c = this.ctx;
    if (!c) return;
    const t = c.currentTime, o = c.createOscillator(), f = c.createBiquadFilter(), g = c.createGain();
    o.type = "square"; o.frequency.value = freq;
    f.type = "bandpass"; f.frequency.value = freq * 1.5; f.Q.value = 3;
    g.gain.setValueAtTime(vol, t); g.gain.exponentialRampToValueAtTime(0.001, t + 0.03);
    o.connect(f); f.connect(g); g.connect(this.master); o.start(t); o.stop(t + 0.04);
  },
  // Horn (held): each vehicle has its own pitch; most are a two-tone chord.
  horn(on, pv) {
    const c = this.ctx;
    if (!c) return;
    const t = c.currentTime;
    if (!on) {
      if (this.hornNodes) {
        const h = this.hornNodes; this.hornNodes = null;
        h.g.gain.cancelScheduledValues(t); h.g.gain.setTargetAtTime(0, t, 0.025);
        h.o.forEach(o => o.stop(t + 0.2));
      }
      return;
    }
    if (this.hornNodes || !pv) return;
    const tones = HORNS[pv.def] || HORNS[pv.def.split("@")[0]] || HORNS.default;
    const g = c.createGain(), f = c.createBiquadFilter();
    f.type = "lowpass"; f.frequency.value = tones.bright; f.Q.value = 1.5;
    g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(tones.vol, t + 0.015);
    f.connect(g); g.connect(this.master);
    const o = tones.hz.map(hz => {
      const x = c.createOscillator(); x.type = tones.wave; x.frequency.value = hz;
      x.connect(f); x.start(t); return x;
    });
    this.hornNodes = { g, o };
  },
  update(t) {
    if (!this.ctx || !t) return;
    const fr = state.frame && state.frame.forest;
    const dead = walking() || (fr && fr.inside && (fr.inside.state === "dormant" || fr.inside.stalled) && t.rpm < 200);
    forestAmbience(this, fr);
    // Signal relay, in step with the lamps.
    const lit = state.signal.side ? signalLit(state.signal.side) : null;
    if (lit !== null && lit !== this.relayLit) this.click(lit ? 1400 : 900, 0.12);
    this.relayLit = lit;
    // Ignition: the starter cranks when it's switched on.
    if (this.lastIgn === false && t.ignition === true && !walking()) for (let i = 0; i < 5; i++) burst(this, this.ctx.currentTime + i * 0.13, 0.1, 450, 0.3);
    this.lastIgn = t.ignition;
    const now = this.ctx.currentTime, cyl = 6;
    // Engine audio state, taken from the engine's real condition every
    // frame: stopped (only the spin-down of a turning engine), running
    // normally, or running damaged (knock, rattle and misfires in
    // proportion to the damage). A repaired engine sounds clean again at
    // once; nothing is latched from earlier.
    const running = !dead && (t.running !== undefined ? t.running : t.ignition !== false && t.rpm > 300);
    const dmg = running ? Math.min(1, Math.max(0, 1 - (t.engineHealth ?? 1))) : 0, mis = running ? (t.misfire || 0) : 0;
    this.knock.gain.setTargetAtTime(dmg > 0.12 ? 0.05 + 0.25 * dmg : 0, now, 0.05);
    this.rattle.gain.setTargetAtTime(dmg > 0.2 ? Math.min(0.35, dmg * 0.4 * Math.min(1, t.rpm / 2500)) : 0, now, 0.08);
    if (dead) { this.engineGain.gain.setTargetAtTime(0, now, 0.15); this.squeal.gain.value = 0; this.gravel.gain.value = 0; return; }
    const fire = Math.max(t.rpm, 300) / 60 * cyl / 2;
    this.osc[0].frequency.setTargetAtTime(fire, now, 0.02);
    this.osc[1].frequency.setTargetAtTime(fire * 0.5, now, 0.02);
    this.osc[2].frequency.setTargetAtTime(fire * 0.25, now, 0.02);
    this.filter.frequency.setTargetAtTime(300 + 1800 * t.throttle + fire * 2, now, 0.05);
    this.knockOsc.frequency.setTargetAtTime(Math.max(t.rpm, 300) / 120, now, 0.02); // a knock every second turn
    // Not running (switched off, stalled, seized, out of fuel): no
    // combustion, only the fading whirr of an engine still spinning down.
    const spin = running ? 1 : 0.5 * Math.min(t.rpm / 1500, 1) ** 2;
    let gain = (0.12 + 0.18 * (running ? t.throttle : 0)) * spin * (t.noExhaust ? 1.9 : 1);
    // Misfires: the note drops out for a moment, with a pop in the exhaust.
    if (mis > 0.05 && Math.random() < mis * 0.35) { gain *= 0.25; if (Math.random() < 0.4) burst(this, now, 0.05, 160, 0.15 + 0.3 * mis); }
    this.engineGain.gain.setTargetAtTime(gain, now, mis > 0.05 ? 0.012 : 0.05);
    const paved = t.surfaces.length && (t.surfaces[0] === "asphalt" || t.surfaces[0] === "concrete");
    this.squeal.gain.setTargetAtTime(paved ? Math.min(Math.max(t.slip * 3, 0), 1) * 0.5 : 0, now, 0.05);
    this.gravel.gain.setTargetAtTime(!paved && t.contact ? Math.min(Math.abs(t.speed) / 20, 1) * 0.4 : 0, now, 0.08);
  },
};

// Horn voices per vehicle: frequencies (Hz), waveform, tone, loudness.
const HORNS = {
  kx_classic: { hz: [460, 580], wave: "square", bright: 2600, vol: 0.25 },
  kx_modern: { hz: [480, 600], wave: "sawtooth", bright: 3000, vol: 0.27 },
  truck_cabover: { hz: [233, 294], wave: "sawtooth", bright: 1400, vol: 0.38 },   // air horns
  truck_conventional: { hz: [185, 233, 277], wave: "sawtooth", bright: 1200, vol: 0.4 },
  truck_fire: { hz: [147, 185, 220], wave: "sawtooth", bright: 1100, vol: 0.42 },
  default: { hz: [420, 525], wave: "sawtooth", bright: 2400, vol: 0.3 },
  sedan: { hz: [415, 520], wave: "sawtooth", bright: 2400, vol: 0.3 },
  sports: { hz: [500, 630], wave: "sawtooth", bright: 3200, vol: 0.28 },
  pickup: { hz: [330, 415], wave: "sawtooth", bright: 1900, vol: 0.34 },
  suv: { hz: [350, 440], wave: "sawtooth", bright: 2100, vol: 0.32 },
  van: { hz: [390, 470], wave: "square", bright: 1700, vol: 0.26 },
  sparrow: { hz: [740], wave: "square", bright: 2600, vol: 0.22 }, // a small, tinny meep
};

// Forest sounds, all synthesised: wind in the canopy, creaks from the
// wrecks, a starter that coughs, an engine that sputters.
function forestAmbience(a, fr) {
  const c = a.ctx;
  if (!a.wind) {
    const buf = c.createBuffer(1, c.sampleRate * 3, c.sampleRate), d = buf.getChannelData(0);
    for (let i = 0; i < d.length; i++) d[i] = Math.random() * 2 - 1;
    a.noiseBuf = buf;
    const src = c.createBufferSource(); src.buffer = buf; src.loop = true;
    const f = c.createBiquadFilter(); f.type = "lowpass"; f.frequency.value = 280;
    a.wind = c.createGain(); a.wind.gain.value = 0;
    src.connect(f); f.connect(a.wind); a.wind.connect(c.destination); src.start();
    a.nextCreak = 0;
  }
  const inside = fr && fr.inside && fr.inside.state === "dormant";
  a.wind.gain.setTargetAtTime(fr ? (inside ? 0.015 : 0.06) : 0, c.currentTime, 0.8); // muffled inside a cold car
  if (!fr) return;
  // Creaks from the nearest dormant wreck, every few seconds.
  const cam = state.interact.lastCam;
  let near = 99;
  for (const g of fr.cars) {
    const v = (state.frame.vehicles || []).find(x => x.id === g.id);
    if (v && g.state === "dormant" && cam) near = Math.min(near, Math.hypot(v.nodes[0] - cam.eye[0], v.nodes[1] - cam.eye[1]));
  }
  if (near < 25 && c.currentTime > a.nextCreak) {
    a.nextCreak = c.currentTime + 4 + Math.random() * 9;
    creak(a, 0.25 * (1 - near / 25) + (inside ? 0.15 : 0));
  }
}
function creak(a, vol) {
  const c = a.ctx, t = c.currentTime, o = c.createOscillator(), f = c.createBiquadFilter(), g = c.createGain();
  o.type = "sawtooth";
  const base = 70 + Math.random() * 90;
  o.frequency.setValueAtTime(base, t);
  o.frequency.linearRampToValueAtTime(base * (0.7 + Math.random() * 0.6), t + 0.6 + Math.random() * 0.8);
  f.type = "bandpass"; f.frequency.value = 500 + Math.random() * 600; f.Q.value = 6;
  g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(vol, t + 0.15); g.gain.linearRampToValueAtTime(0, t + 1.4);
  o.connect(f); f.connect(g); g.connect(c.destination); o.start(t); o.stop(t + 1.5);
}
function burst(a, at, len, freq, vol) {
  const c = a.ctx, src = c.createBufferSource(), f = c.createBiquadFilter(), g = c.createGain();
  src.buffer = a.noiseBuf; f.type = "lowpass"; f.frequency.value = freq;
  g.gain.setValueAtTime(vol, at); g.gain.exponentialRampToValueAtTime(0.001, at + len);
  src.connect(f); f.connect(g); g.connect(c.destination); src.start(at); src.stop(at + len + 0.05);
}
function forestSound(kind) {
  const a = audio;
  if (!a.ctx || !a.noiseBuf) return;
  const t = a.ctx.currentTime;
  if (kind === "start") for (let i = 0; i < 6; i++) burst(a, t + i * 0.16 + (i > 3 ? 0.25 : 0), 0.12, 400, 0.35); // cranking, then it catches
  if (kind === "falter") for (let i = 0; i < 4; i++) burst(a, t + i * 0.22 + Math.random() * 0.1, 0.08, 300, 0.25);
  if (kind === "cold") creak(a, 0.12);
}

// ---------------------------------------------------------------- loop --
// Rigid vehicles (distant traffic gliding along its lane, parked cars) come
// without their nodes: each vehicle's shape is kept in its own frame from
// the last full update, and its nodes are placed by the pose it comes with.
const VSHAPE = new Map(); // id -> { local, vis, def, ver }
state.needShape = new Set(); // rigid vehicles to ask the server for in full
function rigidVehicles(f) {
  const seen = new Set();
  for (const v of f.vehicles || []) {
    seen.add(v.id);
    const p = v.pose, C = [p[0], p[1], p[2]], q = [p[3], p[4], p[5], p[6]], qi = [q[0], -q[1], -q[2], -q[3]];
    let sh = VSHAPE.get(v.id);
    if (!v.rigid && v.nodes && v.nodes.length) {
      const n = v.nodes, loc = new Float32Array(n.length);
      for (let i = 0; i < n.length; i += 3) {
        const l = qrot(qi, [n[i] - C[0], n[i + 1] - C[1], n[i + 2] - C[2]]);
        loc[i] = l[0]; loc[i + 1] = l[1]; loc[i + 2] = l[2];
      }
      VSHAPE.set(v.id, sh = { local: loc, vis: v.vis, def: v.def, ver: sh ? sh.ver + 1 : 0 });
    } else if (v.rigid) {
      if (!sh || sh.def !== v.def) { v.skip = true; v.nodes = []; v.vis = ""; state.needShape.add(v.id); continue; }
      const L = sh.local, nodes = new Float32Array(L.length);
      for (let i = 0; i < L.length; i += 3) {
        const w = qrot(q, [L[i], L[i + 1], L[i + 2]]);
        nodes[i] = C[0] + w[0]; nodes[i + 1] = C[1] + w[1]; nodes[i + 2] = C[2] + w[2];
      }
      v.nodes = nodes; v.vis = sh.vis; v.shape = sh;
    }
  }
  for (const id of VSHAPE.keys()) if (!seen.has(id)) VSHAPE.delete(id);
}

// This tab's id: the server takes the controls from the tab with keyboard
// focus, so a second tab (or an old one that reconnected) cannot override them.
const CLIENT_ID = Math.random().toString(36).slice(2, 10);
async function sendFrame(input) {
  state.inFlight = true;
  try {
    const cmds = state.cmds; state.cmds = [];
    const grab = grabMessage();
    let walk = null;
    if (walking() && !uiOpen()) {
      const k = state.keys, on = c => (k[c] ? 1 : 0);
      walk = { f: on("KeyW") + on("ArrowUp") - on("KeyS") - on("ArrowDown"), s: on("KeyA") + on("ArrowLeft") - on("KeyD") - on("ArrowRight"),
        run: !!k.ShiftLeft, yaw: state.walkLook.yaw };
    }
    const repair = !!state.keys[key("repair")] && !uiOpen();
    const refuel = !!state.keys[key("refuel")] && !uiOpen();
    const r = await fetch("/api/frame", { method: "POST", body: JSON.stringify({ input, cmds, grab, walk, repair, refuel, fly: state.flyIn, need: [...state.needShape], client: CLIENT_ID, focus: document.hasFocus() && !document.hidden }) });
    state.needShape.clear();
    const f = await r.json();
    if (f.mapVersion !== state.mapVersion) {
      state.mapVersion = f.mapVersion;
      state.chaseYaw = null;
      await loadWorld();
    }
    for (const a of f.unlocked || []) showAchievement(a);
    for (const e of f.missionEvents || []) toast(e);
    for (const e of (f.forest && f.forest.events) || []) { toast(Object.assign({ title: "" }, e)); forestSound(e.kind); }
    rigidVehicles(f);
    state.frame = f;
    campaignFrame(f);
    if (state.signal.player !== f.player || (f.forest && f.forest.walker)) { // new vehicle (or on foot): signals off
      if (state.signal.side) state.signal.side = null;
      state.beacons = false;
      state.signal.player = f.player;
    }
    if (state.litPlayer !== f.player) { // a new vehicle after dark: headlights on (L switches them off)
      state.litPlayer = f.player;
      const pv = playerVehicle();
      if (f.night && pv && !pv.head && !walking()) cmd("lights", "on");
    }
    if (state.interact.holding && !f.grab && !state.interact.msgs.length) state.interact.holding = false; // object vanished
  } catch (e) {
    document.getElementById("status").style.display = "block";
    document.getElementById("status").textContent = "Lost connection to the simulation server (is it still running?)";
  } finally {
    state.inFlight = false;
  }
}

async function loadWorld() {
  document.getElementById("loading").style.display = "flex";
  await loadTerrain();
  await loadProps();
  buildMenu();
  document.getElementById("loading").style.display = "none";
}

function loop(now) {
  const dt = Math.min((now - state.lastTime) / 1000, 0.1);
  state.lastTime = now;
  // Real measured frame rate, averaged over half-second windows.
  state.fps.frames++;
  if (now - state.fps.since >= 500) {
    state.fps.value = Math.round(state.fps.frames * 1000 / (now - state.fps.since));
    state.fps.frames = 0;
    state.fps.since = now;
  }
  const tl = state.frame && state.frame.telemetry; // fans: a visible fraction of engine speed
  if (tl) state.fanAngle = ((state.fanAngle || 0) + dt * Math.min(tl.rpm, 7000) / 60 * 2 * Math.PI * 0.06) % (2 * Math.PI);
  updatePopups(dt);
  const input = driverInput(dt);
  if (!state.inFlight) sendFrame(input);
  render(dt);
  if (state.interact.on && !state.interact.holding) state.interact.hover = pick();
  hud();
  syncMenu();
  audio.update(flying() ? planeSound() : state.frame && state.frame.telemetry);
  requestAnimationFrame(loop);
}

(async function main() {
  state.catalog = await getJSON("/api/catalog");
  state.tire = tireMesh();
  for (const v of state.catalog.vehicles.concat(state.catalog.trailers || [])) topology(v.id);
  sendTraffic();
  cmd("fuel_rate", "", fuelRate());
  const cam = /cam=(\d)/.exec(location.hash); // e.g. #cam=1 starts in the cockpit
  if (cam) state.camMode = Number(cam[1]) % 4;
  requestAnimationFrame(loop);
  const page = /#(campaign|tasks|achievements|challenges|jobs)\b/.exec(location.hash);
  if (page) showScreen(page[1]); // a link straight to a page
  else if (/#fly\b/.test(location.hash)) cmd("plane"); // a link straight into the cockpit
  else if (!sessionStorage.getItem("orsMenuSeen")) showScreen("main"); // Campaign or Free Roam
})();
