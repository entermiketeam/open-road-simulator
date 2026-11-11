// Open Road Simulator — the flyable plane (client side).
//
// The flight physics run on the server (sim/aircraft); this file draws the
// plane, flies the camera behind it, turns the keyboard into the pilot's
// controls and shows the flight instruments. Hooks in app.js: camera(),
// render(), hud(), driverInput(), sendFrame() and the keydown handler.
"use strict";

const planeOf = () => state.frame && state.frame.plane;
const flying = () => { const p = planeOf(); return !!(p && p.flying); };
// The throttle is a lever: W / S move it and it stays where it is put.
const FLY = { throttle: 0, was: false, yaw: null, pitch: 0 };

// Controls (fixed, shown in the help): W/S throttle lever, ↑/↓ pitch
// (↓ pulls the nose up, as in a flight sim), A/D or ←/→ roll, Q/E rudder
// and nose-wheel steering, Space wheel brakes.
function planeInput(dt) {
  const p = planeOf(), k = state.keys, on = c => (k[c] ? 1 : 0);
  if (!FLY.was) { FLY.throttle = p ? p.throttle : 0; FLY.was = true; }
  if (uiOpen()) return { throttle: FLY.throttle, elevator: 0, aileron: 0, rudder: 0, brake: 0 };
  FLY.throttle = Math.min(1, Math.max(0, FLY.throttle + (on("KeyW") - on("KeyS")) * 0.6 * dt));
  const inp = {
    throttle: FLY.throttle,
    elevator: on("ArrowDown") - on("ArrowUp"),
    aileron: on("KeyD") + on("ArrowRight") - on("KeyA") - on("ArrowLeft"),
    rudder: on("KeyE") - on("KeyQ"),
    brake: on("Space"),
  };
  const gp = navigator.getGamepads ? [...navigator.getGamepads()].find(g => g) : null;
  if (gp) { // left stick: roll and pitch; triggers: rudder
    const dead = x => (Math.abs(x) < 0.1 ? 0 : x);
    inp.aileron = Math.min(1, Math.max(-1, inp.aileron + dead(gp.axes[0])));
    inp.elevator = Math.min(1, Math.max(-1, inp.elevator + dead(gp.axes[1])));
    inp.rudder += (gp.buttons[7] ? gp.buttons[7].value : 0) - (gp.buttons[6] ? gp.buttons[6].value : 0);
  }
  return inp;
}

// Chase camera behind the plane (follows heading and part of the pitch,
// not the roll), or the pilot's seat for the cockpit and hood cameras.
function planeCamera(dt) {
  const p = planeOf(), q = p.rot, pos = p.pos, L = state.look;
  const fwd = qrot(q, [1, 0, 0]);
  if (state.camMode === 1 || state.camMode === 2) {
    const eye = V.add(pos, qrot(q, [0.55, 0.25, 0.8]));
    const pt = L.pitch - 0.05;
    const dir = [Math.cos(L.yaw) * Math.cos(pt), Math.sin(L.yaw) * Math.cos(pt), Math.sin(pt)];
    return { eye, target: V.add(eye, qrot(q, dir)), fov: 80, up: qrot(q, [0, 0, 1]), near: 0.05 };
  }
  const heading = Math.atan2(fwd[1], fwd[0]), pitch = Math.asin(Math.max(-1, Math.min(1, fwd[2])));
  if (FLY.yaw === null) FLY.yaw = heading;
  FLY.yaw = lerpAngle(FLY.yaw, heading, Math.min(1, 2.5 * dt));
  FLY.pitch += (pitch * 0.6 - FLY.pitch) * Math.min(1, 2.5 * dt);
  const dist = 15, yaw = FLY.yaw + L.yaw, pc = Math.max(-1.2, Math.min(1.2, FLY.pitch - 0.2 + L.pitch));
  const target = V.add(pos, [0, 0, 0.6]);
  const eye = [target[0] - Math.cos(yaw) * Math.cos(pc) * dist, target[1] - Math.sin(yaw) * Math.cos(pc) * dist,
    target[2] - Math.sin(pc) * dist + 2.5];
  eye[2] = Math.max(eye[2], groundHeight(eye[0], eye[1]) + 0.8);
  return { eye, target, fov: 68 };
}

// ------------------------------------------------------------ airframes --
// Aircraft are soft bodies: the server sends each type's structure once
// (/api/aircraft: rest nodes, skin triangles, where the propellers, wheels
// and lights go) and, for the player's plane and any stricken or wrecked
// aircraft, the node positions every frame, so dents, bends and torn-off
// parts show. Cruising traffic is drawn rigidly from the rest shape.
const AIR = { topo: null, fx: [] };
getJSON("/api/aircraft").then(t => { AIR.topo = t; });
TOAST.mayday = ["⚠", "MAYDAY", 7];
TOAST.aircrash = ["💥", "PLANE DOWN", 8];
const MAT = topo => [topo.paint, topo.trim, [0.12, 0.2, 0.28], [0.36, 0.37, 0.4], [0.05, 0.05, 0.05]];

// skin builds the airframe's triangles from node positions (world, or rest
// for the rigid mesh), skipping torn skin.
function skin(b, topo, P, vis, k = 1) {
  const col = MAT(topo), tr = topo.tris;
  for (let i = 0; i < tr.length / 4; i++) {
    if (vis && vis[i] === "0") continue;
    const c = col[tr[i * 4 + 3]];
    b.tri(P(tr[i * 4]), P(tr[i * 4 + 1]), P(tr[i * 4 + 2]), k === 1 ? c : V.scale(c, k));
  }
}
const nodeAt = arr => i => [arr[i * 3], arr[i * 3 + 1], arr[i * 3 + 2]];
function meanOf(P, idx) { let c = [0, 0, 0]; for (const i of idx) c = V.add(c, P(i)); return V.scale(c, 1 / idx.length); }

// drawAircraft draws one aircraft: a = {type, pos, rot, prop, nodes?, vis?,
// crashed?}. Soft bodies are rebuilt from their nodes each frame.
function drawAircraft(a, key, cabin) {
  const topo = AIR.topo && AIR.topo[a.type];
  if (!topo) return;
  const q = a.rot, s = topo.scale, dark = a.crashed ? 0.35 : 1;
  let P;
  if (a.nodes) {
    P = nodeAt(a.nodes);
    const b = new Builder();
    skin(b, topo, P, a.vis, dark);
    drawMesh(dynMesh("air_" + key, b.a));
  } else {
    const R = nodeAt(topo.rest);
    drawMesh(cached("airframe_" + topo.id, b => skin(b, topo, R)), trs(a.pos, q, [1, 1, 1]));
    P = i => V.add(a.pos, qrot(q, R(i)));
  }
  // Propellers: at each hub, ahead of it, turning.
  for (const hub of topo.hubs) {
    const c = V.add(meanOf(P, hub), qrot(q, [0.2 * s, 0, 0]));
    drawMesh(cached("prop_" + topo.id, b => {
      for (const ang of [0, Math.PI]) addBox(b, [0, 0, 0], [0.03 * s, 0.09 * s, 0.95 * s], qaxis([1, 0, 0], ang), [0.08, 0.08, 0.08]);
      addSphere(b, [-0.05 * s, 0, 0], 0.17 * s, [0.36, 0.37, 0.4]);
    }), trs(c, qmul(q, qaxis([1, 0, 0], a.prop || 0)), [1, 1, 1]));
  }
  // Wheels on their hubs.
  for (const w of topo.wheels) {
    drawMesh(cached("airwheel_" + topo.id, b => addCylY(b, [0, 0, 0], topo.wheelR, 0.08 * s, [1, 0, 0, 0], [0.03, 0.03, 0.03], 0, 14)), trs(P(w), q, [1, 1, 1]));
  }
  // Navigation lights: red left tip, green right tip, white tail.
  if (!a.crashed) {
    const lights = [[topo.tips[0], [1, 0.1, 0.1]], [topo.tips[1], [0.1, 1, 0.2]], [topo.tail, [1, 1, 1]]];
    for (const [n, col] of lights) drawMesh(cached("navlight" + col.join(","), b => addSphere(b, [0, 0, 0], 0.09, col, 1)), trs(P(n), [1, 0, 0, 0], [s, s, s]));
  }
  if (cabin) drawMesh(cached("cockpit", cockpitMesh), trs(a.pos, q, [1, 1, 1]));
  // Fire and smoke from a burning or failed engine.
  if (a.fire) AIR.fx.push({ at: meanOf(P, topo.hubs[0]), s, born: performance.now() });
}

// The Skylark's cabin: instrument panel with dials, two seats, two yokes,
// the throttle and the pilot.
function cockpitMesh(b) {
  const I = [1, 0, 0, 0], panel = [0.1, 0.1, 0.11], seat = [0.25, 0.22, 0.2];
  addBox(b, [1.15, 0, 0.32], [0.05, 0.5, 0.14], qaxis([0, 1, 0], -0.25), panel);
  for (let i = 0; i < 6; i++) addCylY(b, [1.1, -0.38 + i * 0.15, 0.36], 0.045, 0.006, qaxis([0, 0, 1], Math.PI / 2), i % 2 ? [0.9, 0.9, 0.8] : [0.2, 0.8, 0.3], 1, 10);
  for (const y of [0.26, -0.26]) {
    addBox(b, [0.0, y, -0.38], [0.24, 0.2, 0.05], I, seat);
    addBox(b, [-0.24, y, -0.08], [0.05, 0.2, 0.3], qaxis([0, 1, 0], 0.15), seat);
    addBox(b, [0.85, y, 0.12], [0.18, 0.02, 0.02], I, [0.05, 0.05, 0.05]);  // yoke column
    addBox(b, [0.68, y, 0.12], [0.02, 0.12, 0.03], I, [0.05, 0.05, 0.05]);  // yoke
  }
  addBox(b, [0.95, 0, 0.0], [0.04, 0.03, 0.12], I, [0.6, 0.1, 0.1]);       // throttle
  addSphere(b, [-0.05, 0.26, 0.38], 0.11, [0.85, 0.66, 0.52]);              // the pilot's head
  addBox(b, [-0.05, 0.26, 0.06], [0.13, 0.17, 0.22], I, [0.2, 0.3, 0.5]);   // and shoulders
}

function drawPlane() {
  const p = planeOf();
  if (p) drawAircraft(p, "player", true);
  for (const f of (state.frame && state.frame.air) || []) drawAircraft(f, "f" + f.id, false);
}

// Flames and smoke (transparent pass): short-lived puffs at burning engines.
function drawAirFx(dt) {
  const now = performance.now();
  for (const e of AIR.fx.splice(0)) {
    for (let k = 0; k < 3; k++) AIR.particles = (AIR.particles || []).concat([{ p: V.add(e.at, [(Math.random() - 0.5) * e.s, (Math.random() - 0.5) * e.s, 0]),
      v: [(Math.random() - 0.5) * 2, (Math.random() - 0.5) * 2, 2 + Math.random() * 3], age: 0, life: 1.5 + Math.random() * 2.5, s: e.s, fire: k === 0 }]);
  }
  const ps = (AIR.particles || []).filter(q => (q.age += dt) < q.life).slice(-600);
  AIR.particles = ps;
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  for (const q of ps) {
    q.p = V.add(q.p, V.scale(q.v, dt));
    const k = q.age / q.life, r = (q.fire ? 0.5 : 0.8 + 2.5 * k) * q.s;
    gl.uniform1f(U.uAlpha, (q.fire ? 0.8 : 0.45) * (1 - k));
    const col = q.fire ? (k < 0.3 ? [1.0, 0.55, 0.1] : [0.6, 0.15, 0.03]) : [0.08, 0.08, 0.09];
    drawMesh(cached("airfx" + col.join(","), b => addSphere(b, [0, 0, 0], 1, col, q.fire ? 1 : 0)), trs(q.p, [1, 0, 0, 0], [r, r, r]));
  }
  gl.uniform1f(U.uAlpha, 1);
}

// Flight instruments. Returns true while flying (the car's dials are
// hidden); otherwise hides its own panel.
function planeHud() {
  let el = document.getElementById("planeHud");
  const p = planeOf();
  if (!flying()) {
    FLY.was = false; FLY.yaw = null;
    if (el) el.style.display = "none";
    return false;
  }
  if (!el) { el = document.createElement("div"); el.id = "planeHud"; el.className = "panel"; document.body.appendChild(el); }
  el.style.display = "block";
  for (const id of ["gauges", "damage", "lightsHud"]) { const g = document.getElementById(id); if (g) g.style.display = "none"; }
  const kmh = p.speed * 3.6, warn = [];
  if (p.crashed) warn.push(`<span class="pwarn">WRECKED: ${p.why}</span>`);
  else {
    if (p.stall) warn.push(`<span class="pwarn">STALL</span>`);
    if (p.engineOut) warn.push(`<span class="pwarn">ENGINE OUT</span>`);
    if (!p.onGround && p.alt < 30 && p.vz < -4) warn.push(`<span class="pwarn">SINK RATE</span>`);
    if (p.edge) warn.push(`<span class="pcaution">EDGE OF THE MAP: TURNED BACK</span>`);
    if (p.onGround && kmh < 100 && FLY.throttle > 0.9) warn.push(`<span class="pcaution">ROTATE AT 110 km/h (↓)</span>`);
  }
  const bar = (v, col) => `<span class="pbar"><span style="width:${Math.round(Math.min(1, Math.max(0, v)) * 100)}%;background:${col}"></span></span>`;
  const html = `<div class="ptitle">✈ Skylark trainer</div>
    <div class="prow"><b>${Math.round(kmh)}</b> km/h &nbsp; <b>${Math.max(0, p.alt).toFixed(0)}</b> m &nbsp; <b>${p.vz >= 0 ? "+" : ""}${p.vz.toFixed(1)}</b> m/s</div>
    <div class="prow">Heading <b>${String(Math.round(p.heading) % 360).padStart(3, "0")}°</b> &nbsp; ${p.onGround ? "On the ground" : "Airborne"}</div>
    <div class="prow">Throttle ${bar(FLY.throttle, "#ffa21a")} ${Math.round(FLY.throttle * 100)}%</div>
    <div class="prow">${warn.join(" ")}</div>
    <div class="pdmg">${Object.entries(p.health || {}).map(([n, h]) => `<span style="color:${h > 0.85 ? "#7fe08a" : h > 0.5 ? "#ffc040" : "#ff5040"}">${n} ${Math.round(h * 100)}%</span>`).join(" · ")}</div>
    <div class="pkeys">W/S throttle · ↓/↑ nose up/down · A/D roll · Q/E rudder · Space brakes · Enter climb out (stopped) · R new plane</div>`;
  if (el.innerHTML !== html) el.innerHTML = html;
  const f = state.frame;
  document.getElementById("vname").textContent = "Skylark trainer";
  document.getElementById("vline1").textContent = `${clock(f.hour || 0)} ${f.night ? "☾" : "☀"}   Camera: ${state.camMode === 0 ? "Chase" : state.camMode === 3 ? "Free" : "Cockpit"}   Map: ${f.map.replace(/_/g, " ")}` +
    (f.paused ? "   [PAUSED]" : "");
  document.getElementById("vline2").textContent = "Your car is parked where you left it.";
  return true;
}

// Engine sound for the plane: a big four-cylinder turning the propeller.
function planeSound() {
  const p = planeOf();
  return { rpm: p.crashed ? 0 : 900 + FLY.throttle * 1800 + p.speed * 6, throttle: FLY.throttle, ignition: true,
    running: !p.crashed, engineHealth: 1, surfaces: p.onGround ? ["asphalt"] : [], slip: 0, contact: p.onGround, speed: p.speed };
}

(function planeStyle() {
  const s = document.createElement("style");
  s.textContent = `#planeHud { right: 16px; bottom: 16px; min-width: 330px; font: 14px sans-serif; display: none; }
    #planeHud .ptitle { font-weight: bold; font-size: 16px; margin-bottom: 4px; }
    #planeHud .prow { margin: 3px 0; } #planeHud .prow b { font-size: 20px; }
    #planeHud .pbar { display: inline-block; width: 120px; height: 9px; background: rgba(255,255,255,0.15); vertical-align: middle; }
    #planeHud .pbar span { display: block; height: 100%; }
    #planeHud .pwarn { color: #fff; background: #c0261c; padding: 1px 6px; font-weight: bold; }
    #planeHud .pcaution { color: #000; background: #ffb020; padding: 1px 6px; font-weight: bold; }
    #planeHud .pdmg { font-size: 12px; margin-top: 3px; max-width: 420px; }
    #planeHud .pkeys { opacity: 0.7; font-size: 12px; margin-top: 4px; }`;
  document.head.appendChild(s);
})();
