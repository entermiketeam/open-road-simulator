"use strict";
// ---------------------------------------------------------------- paint --
// Liveries: a body colour, per-panel colours and drawn layers (stripes,
// shapes, text, numbers, symbols, patterns, freehand strokes and eraser
// strokes). Layers live in "view" coordinates, metres on one of five
// projections of the car (left, right, top, front, rear). They are
// rasterised into a texture atlas, and every painted skin triangle of the
// soft body samples it at its *rest* position, so the drawing is glued to
// its panel: it bends with crash damage and flies off with a torn-off door.
//
// A livery is stored with each saved configuration (cfg + paint), as the
// active livery of a vehicle (applied to the car you drive), and in a
// library of named designs that can be applied to any vehicle.

const LIVERY_KEY = "orsim.livery", DESIGNS_KEY = "orsim.paints";
const ATLAS = 2048;
const VIEWS = ["left", "right", "top", "front", "rear"];
const VIEW_NAMES = { left: "Left side", right: "Right side", top: "Top", front: "Front", rear: "Rear" };
const PANEL_NAMES = {
  frame: "Body sides & sills", front_bumper: "Front bumper", rear_bumper: "Rear bumper", hood: "Hood", trunk: "Trunk / tailgate",
  roof: "Roof & pillars", door_fl: "Door front left", door_fr: "Door front right", door_rl: "Door rear left", door_rr: "Door rear right",
  fender_fl: "Fender left", fender_fr: "Fender right", quarter_rl: "Quarter left", quarter_rr: "Quarter right", mirror_l: "Mirror left", mirror_r: "Mirror right",
  extra: "Spoilers & extras",
};
const SYMBOLS = ["star", "bolt", "flame", "arrow", "heart", "chevron", "flag", "ring"];
const PATTERNS = ["checker", "stripes", "dots", "hatch", "fade"];

const jget = (k, d) => { try { return JSON.parse(localStorage.getItem(k) || "null") ?? d; } catch (e) { return d; } };
const jset = (k, v) => localStorage.setItem(k, JSON.stringify(v));
const clone = o => o ? JSON.parse(JSON.stringify(o)) : null;
const newLivery = () => ({ base: null, panels: {}, layers: [] });
function activeLivery(base) { return jget(LIVERY_KEY, {})[base] || null; }
function setActiveLivery(base, liv) {
  const all = jget(LIVERY_KEY, {});
  if (liv && (liv.base || Object.keys(liv.panels).length || liv.layers.length)) all[base] = clone(liv); else delete all[base];
  jset(LIVERY_KEY, all);
}
const designs = () => jget(DESIGNS_KEY, []);
const setDesigns = l => jset(DESIGNS_KEY, l);

// Colours: the editor uses sRGB hex, the renderer linear RGB.
const hexToLin = h => [1, 3, 5].map(i => Math.pow(parseInt(h.substr(i, 2), 16) / 255, 2.2));
const linToHex = c => "#" + c.map(x => Math.round(Math.pow(Math.min(1, Math.max(0, x)), 1 / 2.2) * 255).toString(16).padStart(2, "0")).join("");

// Body colour of a skin triangle / painted decor item.
function liveryColor(liv, topo, part) {
  const name = state.catalog.parts[part];
  if (liv.panels[name]) return hexToLin(liv.panels[name]);
  return liv.base ? hexToLin(liv.base) : topo.color;
}

// ------------------------------------------------------- projections --
// Rest bounds of a vehicle and the atlas tiles: an affine map from view
// coordinates (u, v metres) to atlas pixels. View axes are as seen from
// outside: u to the right, v up.
function viewOf(n) {
  const ax = Math.abs(n[0]), ay = Math.abs(n[1]), az = Math.abs(n[2]);
  if (ay >= ax && ay >= az * 0.8) return n[1] > 0 ? "left" : "right";
  if (az >= ax) return n[2] > 0 ? "top" : null;
  return n[0] > 0 ? "front" : "rear";
}
function projUV(view, p) {
  switch (view) {
    case "left": return [-p[0], p[2]];
    case "right": return [p[0], p[2]];
    case "top": return [-p[1], p[0]];
    case "front": return [p[1], p[2]];
    case "rear": return [-p[1], p[2]];
  }
}
function paintTiles(topo) {
  if (topo.paintTiles) return topo.paintTiles;
  const r = topo.rest, lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  for (let i = 0; i < r.length; i += 3) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], r[i + k]); hi[k] = Math.max(hi[k], r[i + k]); }
  const pad = 0.12, X = [lo[0] - pad, hi[0] + pad], Y = [lo[1] - pad, hi[1] + pad], Z = [Math.min(0, lo[2]), hi[2] + pad];
  // tile rects in the atlas, and the view spans they hold
  const fit = (x, y, w, h, u, v, rot) => {
    const su = u[1] - u[0], sv = v[1] - v[0];
    const s = rot ? Math.min(w / sv, h / su) : Math.min(w / su, h / sv);
    // rot: the tile stores v along pixel x and u along pixel y (long views fit the atlas)
    return rot ? { rect: [x, y, w, h], m: [0, s, s, 0, x - v[0] * s, y - u[0] * s], s, u, v }
      : { rect: [x, y, w, h], m: [s, 0, 0, -s, x - u[0] * s, y + v[1] * s], s, u, v };
  };
  const H = 560, Q = ATLAS - 3 * H;
  topo.paintTiles = {
    left: fit(0, 0, ATLAS, H, [-X[1], -X[0]], Z), right: fit(0, H, ATLAS, H, X, Z),
    top: fit(0, 2 * H, ATLAS, H, [-Y[1], -Y[0]], X, true),
    front: fit(0, 3 * H, ATLAS / 2, Q, Y, Z), rear: fit(ATLAS / 2, 3 * H, ATLAS / 2, Q, [-Y[1], -Y[0]], Z),
    bounds: { lo, hi },
  };
  return topo.paintTiles;
}
function atlasUV(tile, uv) {
  const m = tile.m;
  return [(m[0] * uv[0] + m[2] * uv[1] + m[4]) / ATLAS, (m[1] * uv[0] + m[3] * uv[1] + m[5]) / ATLAS];
}
// Per skin triangle: its view and atlas UVs at the rest pose (painted
// triangles only), computed once per vehicle type.
function decalUVs(topo) {
  if (topo.decalUV) return topo.decalUV;
  const T = paintTiles(topo), r = topo.rest, n = topo.tris.length / 3;
  const uv = new Float32Array(n * 6).fill(-1);
  const P = i => [r[i * 3], r[i * 3 + 1], r[i * 3 + 2]];
  for (let t = 0; t < n; t++) {
    if (topo.mats[t] !== 0) continue;
    const a = P(topo.tris[t * 3]), b = P(topo.tris[t * 3 + 1]), c = P(topo.tris[t * 3 + 2]);
    const view = viewOf(V.norm(V.cross(V.sub(b, a), V.sub(c, a))));
    if (!view) continue;
    [a, b, c].forEach((p, k) => { const q = atlasUV(T[view], projUV(view, p)); uv[t * 6 + k * 2] = q[0]; uv[t * 6 + k * 2 + 1] = q[1]; });
  }
  return topo.decalUV = uv;
}

// ---------------------------------------------------------- raster --
function drawLayer(ctx, L, s) {
  ctx.save();
  ctx.globalAlpha = L.alpha ?? 1;
  ctx.fillStyle = ctx.strokeStyle = L.col || "#ffffff";
  ctx.translate(L.x, L.y);
  ctx.rotate(L.rot || 0);
  if (L.kind === "stroke") {
    if (L.erase) ctx.globalCompositeOperation = "destination-out";
    ctx.lineWidth = L.lw; ctx.lineCap = ctx.lineJoin = "round";
    const k = L.scale || 1;
    ctx.beginPath();
    L.pts.forEach((p, i) => i ? ctx.lineTo(p[0] * k, p[1] * k) : ctx.moveTo(p[0] * k, p[1] * k));
    if (L.pts.length === 1) ctx.lineTo(L.pts[0][0] * k + 1e-3, L.pts[0][1] * k);
    ctx.stroke();
    ctx.restore();
    return;
  }
  ctx.scale(1, -1); // local y down, like a page: text and symbols read upright
  const w = L.w, h = L.h;
  switch (L.kind) {
    case "stripe": case "rect": ctx.fillRect(-w / 2, -h / 2, w, h); break;
    case "circle": ctx.beginPath(); ctx.ellipse(0, 0, w / 2, h / 2, 0, 0, 7); ctx.fill(); break;
    case "text": case "number": {
      if (L.kind === "number") { ctx.save(); ctx.fillStyle = L.col2 || "#ffffff"; ctx.beginPath(); ctx.ellipse(0, 0, w / 2, h / 2, 0, 0, 7); ctx.fill(); ctx.restore(); }
      const px = 100, str = String(L.text || "");
      ctx.font = `900 ${px}px Arial Black, Impact, sans-serif`;
      const tw = Math.max(ctx.measureText(str).width, 1), th = px * 0.74;
      const k = L.kind === "number" ? Math.min(w * 0.75 / tw, h * 0.62 / th) : Math.min(w / tw, h / th);
      ctx.scale(k, k);
      ctx.textAlign = "center"; ctx.textBaseline = "middle";
      ctx.fillText(str, 0, px * 0.04);
      break;
    }
    case "symbol": symbol(ctx, L.sym, w, h); break;
    case "pattern": pattern(ctx, L.pat, w, h, L.col, L.col2); break;
  }
  ctx.restore();
}
function poly(ctx, pts, w, h) { ctx.beginPath(); pts.forEach(([x, y], i) => i ? ctx.lineTo(x * w / 2, y * h / 2) : ctx.moveTo(x * w / 2, y * h / 2)); ctx.closePath(); ctx.fill(); }
function symbol(ctx, s, w, h) {
  switch (s) {
    case "star": { const p = []; for (let i = 0; i < 10; i++) { const a = -Math.PI / 2 + i * Math.PI / 5, r = i % 2 ? 0.42 : 1; p.push([Math.cos(a) * r, Math.sin(a) * r]); } poly(ctx, p, w, h); break; }
    case "bolt": poly(ctx, [[0.2, -1], [-0.55, 0.1], [-0.05, 0.1], [-0.25, 1], [0.55, -0.15], [0.05, -0.15], [0.35, -1]], w, h); break;
    case "flame": poly(ctx, [[-1, 0.6], [0.2, 0.8], [-0.1, 0.45], [0.8, 0.5], [0.3, 0.15], [1, 0], [0.3, -0.15], [0.8, -0.5], [-0.1, -0.45], [0.2, -0.8], [-1, -0.6]], w, h); break;
    case "arrow": poly(ctx, [[-1, -0.3], [0.2, -0.3], [0.2, -0.8], [1, 0], [0.2, 0.8], [0.2, 0.3], [-1, 0.3]], w, h); break;
    case "chevron": poly(ctx, [[-1, -1], [-0.2, -1], [1, 0], [-0.2, 1], [-1, 1], [0.2, 0]], w, h); break;
    case "heart": { ctx.beginPath(); ctx.moveTo(0, h * 0.45); ctx.bezierCurveTo(-w * 0.9, -h * 0.1, -w * 0.35, -h * 0.75, 0, -h * 0.25); ctx.bezierCurveTo(w * 0.35, -h * 0.75, w * 0.9, -h * 0.1, 0, h * 0.45); ctx.fill(); break; }
    case "flag": { const n = 6, m = 4; for (let i = 0; i < n; i++) for (let j = 0; j < m; j++) if ((i + j) % 2 === 0) ctx.fillRect(-w / 2 + i * w / n, -h / 2 + j * h / m, w / n, h / m); break; }
    case "ring": { ctx.lineWidth = Math.min(w, h) * 0.16; ctx.beginPath(); ctx.ellipse(0, 0, w * 0.42, h * 0.42, 0, 0, 7); ctx.stroke(); break; }
  }
}
function pattern(ctx, p, w, h, c1, c2) {
  ctx.save();
  ctx.beginPath(); ctx.rect(-w / 2, -h / 2, w, h); ctx.clip();
  if (c2) { ctx.fillStyle = c2; ctx.fillRect(-w / 2, -h / 2, w, h); ctx.fillStyle = c1; }
  const t = 0.1; // cell size (m)
  switch (p) {
    case "checker": for (let x = -w / 2, i = 0; x < w / 2; x += t, i++) for (let y = -h / 2, j = 0; y < h / 2; y += t, j++) if ((i + j) % 2 === 0) ctx.fillRect(x, y, t, t); break;
    case "stripes": ctx.rotate(0.6); for (let x = -w - h; x < w + h; x += t * 1.6) ctx.fillRect(x, -w - h, t * 0.7, 2 * (w + h)); break;
    case "dots": for (let x = -w / 2 + t / 2; x < w / 2; x += t) for (let y = -h / 2 + t / 2; y < h / 2; y += t) { ctx.beginPath(); ctx.arc(x, y, t * 0.3, 0, 7); ctx.fill(); } break;
    case "hatch": ctx.lineWidth = t * 0.15; ctx.strokeStyle = c1; for (let x = -w - h; x < w + h; x += t * 0.6) { ctx.beginPath(); ctx.moveTo(x, -h / 2 - w); ctx.lineTo(x + w + h, h / 2 + w); ctx.stroke(); } break;
    case "fade": for (let i = 0; i < 12; i++) { const x = -w / 2 + i * w / 12; ctx.globalAlpha = 1 - i / 12; ctx.fillRect(x, -h / 2, w / 12 + 0.002, h); } break;
  }
  ctx.restore();
}
// The mirrored copy of a layer: across the centreline (top, front, rear)
// or onto the other side (left <-> right) at the same place on the car.
function mirrorOf(L) {
  const m = Object.assign({}, L, { x: -L.x, rot: -(L.rot || 0), mirror: false });
  if (L.view === "left") m.view = "right"; else if (L.view === "right") m.view = "left";
  if (L.kind === "stroke") m.pts = L.pts.map(p => [-p[0], p[1]]);
  return m;
}
const atlasCanvas = document.createElement("canvas");
atlasCanvas.width = atlasCanvas.height = ATLAS;
function rasterLivery(liv, topo) {
  const T = paintTiles(topo), ctx = atlasCanvas.getContext("2d");
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.clearRect(0, 0, ATLAS, ATLAS);
  for (const view of VIEWS) {
    const t = T[view];
    ctx.save();
    ctx.beginPath(); ctx.rect(...t.rect); ctx.clip();
    ctx.setTransform(...t.m);
    for (const L of liv.layers) {
      if (L.hidden) continue;
      if (L.view === view) drawLayer(ctx, L);
      if (L.mirror) { const M = mirrorOf(L); if (M.view === view) drawLayer(ctx, M); }
    }
    ctx.restore();
  }
  return atlasCanvas;
}
// Livery textures, cached by content and vehicle type.
const liveryTex = new Map();
function liveryTexture(liv, topo) {
  if (!liv || !liv.layers.length) return null;
  const key = topo.def + "|" + JSON.stringify(liv.layers);
  let t = liveryTex.get(key);
  if (t) return t;
  rasterLivery(liv, topo);
  t = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, t);
  gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, false);
  gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, atlasCanvas);
  gl.generateMipmap(gl.TEXTURE_2D);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  if (liveryTex.size > 12) { const [k0, t0] = liveryTex.entries().next().value; gl.deleteTexture(t0); liveryTex.delete(k0); }
  liveryTex.set(key, t);
  return t;
}

// ---------------------------------------------------------- render --
// The decal pass: painted skin triangles again, at their current (deformed)
// positions, textured with the livery atlas, lit like the body.
const DVS = `#version 300 es
in vec3 aPos; in vec3 aNor; in vec2 aUV;
uniform mat4 uVP; uniform mat4 uModel;
out vec3 vNor; out vec3 vWorld; out vec2 vUV;
void main() { vec4 w = uModel * vec4(aPos, 1.0); vWorld = w.xyz; vNor = mat3(uModel) * aNor; vUV = aUV; gl_Position = uVP * w; }`;
const DFS = FS.replace("in vec3 vNor; in vec3 vCol; in vec3 vWorld; in float vEmit;",
  "in vec3 vNor; in vec3 vWorld; in vec2 vUV; uniform sampler2D uTex; vec3 vCol; float vEmit; vec4 tx;")
  .replace("void main() {", "void main() {\n  tx = texture(uTex, vUV); if (tx.a < 0.02) discard; vCol = pow(tx.rgb, vec3(2.2)); vEmit = 0.0;")
  .replace("vec3(1.0 / 2.2)), uAlpha);", "vec3(1.0 / 2.2)), uAlpha * tx.a);");
const dprog = gl.createProgram();
gl.attachShader(dprog, compile(gl.VERTEX_SHADER, DVS));
gl.attachShader(dprog, compile(gl.FRAGMENT_SHADER, DFS));
["aPos", "aNor", "aUV"].forEach((n, i) => gl.bindAttribLocation(dprog, i, n));
gl.linkProgram(dprog);
if (!gl.getProgramParameter(dprog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(dprog));
const SHARED_U = ["uVP", "uSun", "uCam", "uFog", "uFogK", "uSunCol", "uAmb", "uHeadPos", "uHeadDir", "uHeadOn", "uHeadK", "uLampN"]
  .concat([...Array(8).keys()].map(i => `uLamps[${i}]`));
const DU = {}, MU = {};
for (const n of SHARED_U.concat(["uModel", "uAlpha", "uTex"])) DU[n] = gl.getUniformLocation(dprog, n);
for (const n of SHARED_U) MU[n] = gl.getUniformLocation(prog, n);
const decalMesh = { vao: gl.createVertexArray(), vbo: gl.createBuffer(), count: 0 };
gl.bindVertexArray(decalMesh.vao);
gl.bindBuffer(gl.ARRAY_BUFFER, decalMesh.vbo);
[3, 3, 2].reduce((off, sz, i) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, sz, gl.FLOAT, false, 32, off * 4); return off + sz; }, 0);
gl.bindVertexArray(null);

// Append the painted triangles of a vehicle mesh (current node positions)
// with their atlas UVs.
function decalTris(topo, nodes, present, vis, out) {
  const uv = decalUVs(topo), tris = topo.tris;
  for (let t = 0; t < tris.length / 3; t++) {
    if (uv[t * 6] < 0) continue;
    const ia = tris[t * 3], ib = tris[t * 3 + 1], ic = tris[t * 3 + 2];
    if (!present(ia) || !present(ib) || !present(ic) || (vis && vis[t] === "0")) continue;
    const A = [nodes[ia * 3], nodes[ia * 3 + 1], nodes[ia * 3 + 2]], B = [nodes[ib * 3], nodes[ib * 3 + 1], nodes[ib * 3 + 2]], C = [nodes[ic * 3], nodes[ic * 3 + 1], nodes[ic * 3 + 2]];
    const n = V.norm(V.cross(V.sub(B, A), V.sub(C, A)));
    out.push(...A, ...n, uv[t * 6], uv[t * 6 + 1], ...B, ...n, uv[t * 6 + 2], uv[t * 6 + 3], ...C, ...n, uv[t * 6 + 4], uv[t * 6 + 5]);
  }
}
// Draw decal jobs [{tex, data}] with the main program's current lighting.
function drawDecals(jobs) {
  if (!jobs.length) return;
  const vals = SHARED_U.map(n => gl.getUniform(prog, MU[n]));
  gl.useProgram(dprog);
  SHARED_U.forEach((n, i) => {
    const v = vals[i], l = DU[n];
    if (l === null || v === null) return;
    if (n === "uVP") gl.uniformMatrix4fv(l, false, v);
    else if (n === "uLampN") gl.uniform1i(l, v);
    else if (typeof v === "number") gl.uniform1f(l, v);
    else gl.uniform3fv(l, v);
  });
  gl.uniformMatrix4fv(DU.uModel, false, IDENT);
  gl.uniform1f(DU.uAlpha, 1);
  gl.uniform1i(DU.uTex, 0);
  gl.activeTexture(gl.TEXTURE0);
  gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(-1, -4);
  gl.depthFunc(gl.LEQUAL);
  gl.bindVertexArray(decalMesh.vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, decalMesh.vbo);
  for (const j of jobs) {
    if (!j.data.length) continue;
    gl.bindTexture(gl.TEXTURE_2D, j.tex);
    gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(j.data), gl.DYNAMIC_DRAW);
    gl.drawArrays(gl.TRIANGLES, 0, j.data.length / 8);
  }
  gl.bindVertexArray(null);
  gl.disable(gl.POLYGON_OFFSET_FILL); gl.disable(gl.BLEND); gl.depthFunc(gl.LESS);
  gl.useProgram(prog);
}
// The livery of a vehicle in the world (the car you drive wears yours).
function liveryOf(v) {
  const f = state.frame;
  if (!f || v.id !== f.player) return null;
  return activeLivery(v.def.split("@")[0]);
}

// ---------------------------------------------------------- editor --
// The Paint tab of the showroom. Tools act on the 3D preview: a ray from
// the cursor hits the car at rest, and the hit point is projected into the
// view of the surface it lands on.
const TOOLS = [["select", "Select / move"], ["brush", "Brush"], ["erase", "Eraser"], ["stripe", "Stripe"], ["rect", "Rectangle"],
  ["circle", "Circle"], ["text", "Text"], ["number", "Number"], ["symbol", "Symbol"], ["pattern", "Pattern"]];
function paintState() {
  const S = state.showroom;
  if (!S.paint) S.paint = { tool: "select", col: "#ffffff", col2: "#111111", size: 0.3, alpha: 1, mirror: true, text: "RACE", num: "7", sym: "star", pat: "checker", sel: -1, undo: [] };
  if (!S.liv) S.liv = newLivery();
  return S.paint;
}
function pushUndo() { const P = paintState(); P.undo.push(JSON.stringify(state.showroom.liv)); if (P.undo.length > 60) P.undo.shift(); }
function changed(redraw = true) { if (redraw) showroomPanel(); }

// Ray through a point of the preview (client coordinates).
function showroomRay(cx, cy) {
  const S = state.showroom, c = S.cam, el = document.getElementById("srview");
  if (!c || !el) return null;
  const r = el.getBoundingClientRect();
  const x = (cx - r.left) / r.width * 2 - 1, y = 1 - (cy - r.top) / r.height * 2;
  const fwd = V.norm(V.sub(c.target, c.eye)), right = V.norm(V.cross(fwd, [0, 0, 1])), up = V.cross(right, fwd);
  const ty = Math.tan(c.fov / 2);
  return { o: c.eye, d: V.norm(V.add(fwd, V.add(V.scale(right, x * ty * c.aspect), V.scale(up, y * ty)))) };
}
// Nearest hit on the car's skin at rest: point, view and view coordinates.
function showroomPick(cx, cy) {
  const S = state.showroom, topo = state.topo[S.id], ray = showroomRay(cx, cy);
  if (!ray || !topo || topo === "loading") return null;
  const r = topo.rest, tris = topo.tris;
  let best = Infinity, hit = null;
  for (let t = 0; t < tris.length / 3; t++) {
    const m = topo.mats[t];
    if (m === 1 || m === 8) continue;
    const ia = tris[t * 3], ib = tris[t * 3 + 1], ic = tris[t * 3 + 2];
    if (topo.removedSet.has(ia) || topo.removedSet.has(ib) || topo.removedSet.has(ic)) continue;
    if (topo.restVis && topo.restVis[t] === "0") continue;
    const A = [r[ia * 3], r[ia * 3 + 1], r[ia * 3 + 2]], B = [r[ib * 3], r[ib * 3 + 1], r[ib * 3 + 2]], C = [r[ic * 3], r[ic * 3 + 1], r[ic * 3 + 2]];
    const e1 = V.sub(B, A), e2 = V.sub(C, A), p = V.cross(ray.d, e2), det = V.dot(e1, p);
    if (Math.abs(det) < 1e-9) continue;
    const s = V.sub(ray.o, A), u = V.dot(s, p) / det;
    if (u < 0 || u > 1) continue;
    const q = V.cross(s, e1), v = V.dot(ray.d, q) / det;
    if (v < 0 || u + v > 1) continue;
    const d = V.dot(e2, q) / det;
    if (d > 0.01 && d < best) { best = d; hit = { t, n: V.norm(V.cross(e1, e2)) }; }
  }
  if (!hit) return null;
  const P = V.add(ray.o, V.scale(ray.d, best));
  const view = viewOf(hit.n) || "top";
  const uv = projUV(view, P);
  return { view, u: uv[0], v: uv[1], part: state.catalog.parts[topo.triPart[hit.t]], mat: topo.mats[hit.t] };
}
// Layer under a view point (topmost first).
function layerAt(liv, view, u, v) {
  for (let i = liv.layers.length - 1; i >= 0; i--) {
    const L = liv.layers[i];
    if (L.view !== view || L.erase) continue;
    const dx = u - L.x, dy = v - L.y, c = Math.cos(-(L.rot || 0)), s = Math.sin(-(L.rot || 0));
    const lx = dx * c - dy * s, ly = dx * s + dy * c;
    if (L.kind === "stroke") {
      const k = L.scale || 1;
      if (L.pts.some(p => Math.hypot(p[0] * k - lx, p[1] * k - ly) < L.lw + 0.04)) return i;
    } else if (Math.abs(lx) <= L.w / 2 + 0.02 && Math.abs(ly) <= L.h / 2 + 0.02) return i;
  }
  return -1;
}
// Default size of a new layer for its view.
function newLayer(kind, hit) {
  const P = paintState(), S = state.showroom, b = paintTiles(state.topo[S.id]).bounds;
  const len = b.hi[0] - b.lo[0], sz = P.size;
  const L = { kind, view: hit.view, x: hit.u, y: hit.v, rot: 0, w: sz, h: sz, col: P.col, alpha: P.alpha, mirror: P.mirror && kind !== "text" };
  switch (kind) {
    case "stripe":
      if (hit.view === "top") Object.assign(L, { x: hit.u, y: (b.lo[0] + b.hi[0]) / 2, w: sz, h: len + 0.3 });
      else if (hit.view === "left" || hit.view === "right") Object.assign(L, { x: 0, w: len + 0.3, h: sz * 0.4 });
      else Object.assign(L, { w: 2.2, h: sz * 0.4 });
      if (hit.view === "top") L.mirror = false;
      break;
    case "rect": Object.assign(L, { w: sz * 1.6, h: sz }); break;
    case "text": Object.assign(L, { text: P.text || "TEXT", w: Math.max(1, (P.text || "TEXT").length) * sz * 0.75, h: sz }); L.mirror = P.mirror && (hit.view === "left" || hit.view === "right"); break;
    case "number": Object.assign(L, { text: P.num || "1", col: P.col2, col2: P.col, w: sz * 1.6, h: sz * 1.6 }); L.mirror = P.mirror && (hit.view === "left" || hit.view === "right"); break;
    case "symbol": Object.assign(L, { sym: P.sym, w: sz * 1.4, h: sz * 1.4 }); break;
    case "pattern": Object.assign(L, { pat: P.pat, col2: null, w: sz * 3, h: sz * 1.5 }); break;
  }
  return L;
}
// Pointer actions on the preview while the Paint tab is open. Returns
// true when the paint tool took the pointer (otherwise the car rotates).
function paintPointer(kind, e) {
  const S = state.showroom;
  if (!S.open || S.tab !== "Paint") return false;
  const P = paintState(), liv = S.liv;
  if (kind === "down") {
    const hit = showroomPick(e.clientX, e.clientY);
    if (!hit) { if (P.tool === "select") { P.sel = -1; changed(); } return false; }
    if (P.tool === "select") {
      const i = layerAt(liv, hit.view, hit.u, hit.v);
      P.sel = i;
      if (i >= 0) { pushUndo(); P.drag = { view: hit.view, u: hit.u, v: hit.v, x: liv.layers[i].x, y: liv.layers[i].y }; }
      changed();
      return i >= 0;
    }
    pushUndo();
    if (P.tool === "brush" || P.tool === "erase") {
      const L = { kind: "stroke", view: hit.view, x: hit.u, y: hit.v, rot: 0, pts: [[0, 0]], lw: P.size * 0.25, col: P.col, alpha: P.alpha, erase: P.tool === "erase", mirror: P.mirror };
      liv.layers.push(L);
      P.stroke = L;
      return true;
    }
    liv.layers.push(newLayer(P.tool, hit));
    P.sel = liv.layers.length - 1;
    changed();
    return true;
  }
  if (kind === "move") {
    if (P.stroke) {
      const hit = showroomPick(e.clientX, e.clientY);
      if (hit && hit.view === P.stroke.view) {
        const q = [hit.u - P.stroke.x, hit.v - P.stroke.y], last = P.stroke.pts[P.stroke.pts.length - 1];
        if (Math.hypot(q[0] - last[0], q[1] - last[1]) > 0.01) P.stroke.pts.push(q);
      }
      return true;
    }
    if (P.drag && P.sel >= 0) {
      const hit = showroomPick(e.clientX, e.clientY), L = liv.layers[P.sel];
      if (hit && hit.view === P.drag.view && L) { L.x = P.drag.x + hit.u - P.drag.u; L.y = P.drag.y + hit.v - P.drag.v; }
      return true;
    }
    return false;
  }
  if (kind === "up") {
    const was = !!(P.stroke || P.drag);
    if (P.stroke) { P.sel = liv.layers.indexOf(P.stroke); P.stroke = null; changed(); }
    if (P.drag) { P.drag = null; changed(); }
    return was;
  }
  return false;
}

function layerName(L) {
  const what = { stroke: L.erase ? "Eraser stroke" : "Brush stroke", stripe: "Stripe", rect: "Rectangle", circle: "Circle",
    text: `Text “${(L.text || "").slice(0, 12)}”`, number: `Number ${L.text}`, symbol: `Symbol: ${L.sym}`, pattern: `Pattern: ${L.pat}` }[L.kind];
  return `${what} · ${VIEW_NAMES[L.view]}${L.mirror ? " + mirror" : ""}`;
}
const esc = s => String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;").replace(/"/g, "&quot;");
function paintHtml() {
  const S = state.showroom, P = paintState(), liv = S.liv, topo = state.topo[S.id];
  if (!topo || topo === "loading") return `<div class="srdesc">Loading…</div>`;
  const factory = linToHex(topo.color);
  const parts = [...new Set(topo.triPart.filter((p, t) => topo.mats[t] === 0))].map(p => state.catalog.parts[p]).filter(n => PANEL_NAMES[n]);
  const L = liv.layers[P.sel];
  let h = `<div class="srpaint">
  <div class="srprow">Body colour <input type="color" data-pc="base" value="${liv.base || factory}"> <button data-pa="factory" ${liv.base ? "" : "disabled"}>Factory colour</button></div>
  <details ${Object.keys(liv.panels).length ? "open" : ""}><summary>Panel colours (${Object.keys(liv.panels).length} custom)</summary><div class="srpanels">
  ${parts.map(n => `<label>${PANEL_NAMES[n]} <input type="color" data-panel="${n}" value="${liv.panels[n] || liv.base || factory}">${liv.panels[n] ? `<button data-unpanel="${n}">×</button>` : ""}</label>`).join("")}
  </div></details>
  <h3>Draw on the car <span>click or drag on the preview</span></h3>
  <div class="srtools">${TOOLS.map(([k, n]) => `<button data-tool="${k}" class="${P.tool === k ? "sel" : ""}">${n}</button>`).join("")}</div>
  <div class="srprow">Colour <input type="color" data-pp="col" value="${P.col}"> 2nd <input type="color" data-pp="col2" value="${P.col2}">
    Size <input type="range" data-pp="size" min="0.05" max="1.2" step="0.01" value="${P.size}"> Opacity <input type="range" data-pp="alpha" min="0.1" max="1" step="0.05" value="${P.alpha}"></div>
  <div class="srprow"><label><input type="checkbox" data-pp="mirror" ${P.mirror ? "checked" : ""}> Mirror (both sides / symmetric)</label></div>
  <div class="srprow">Text <input data-pp="text" maxlength="24" value="${esc(P.text)}" size="10"> Number <input data-pp="num" maxlength="3" value="${esc(P.num)}" size="3">
    <select data-pp="sym">${SYMBOLS.map(s => `<option ${s === P.sym ? "selected" : ""}>${s}</option>`).join("")}</select>
    <select data-pp="pat">${PATTERNS.map(s => `<option ${s === P.pat ? "selected" : ""}>${s}</option>`).join("")}</select></div>
  <h3>Layers <span>${liv.layers.length}</span></h3><div class="srlayers">
  ${liv.layers.map((x, i) => `<div class="srlayer ${i === P.sel ? "sel" : ""}" data-layer="${i}"><span style="background:${x.erase ? "#444" : x.col}"></span>${layerName(x)}</div>`).reverse().join("") || `<div class="srdesc">No drawings yet: pick a tool and click on the car.</div>`}
  </div>`;
  if (L) {
    const num = (k, lab, min, max, st, val) => `<label>${lab} <input type="range" data-lp="${k}" min="${min}" max="${max}" step="${st}" value="${val}"></label>`;
    h += `<div class="srlprops"><b>${layerName(L)}</b><div class="srprow">
      ${L.erase ? "" : `Colour <input type="color" data-lp="col" value="${L.col}">`}
      ${L.col2 !== undefined && L.col2 !== null || L.kind === "pattern" ? `2nd <input type="color" data-lp="col2" value="${L.col2 || "#000000"}">` : ""}
      ${L.text !== undefined ? `Text <input data-lp="text" maxlength="24" value="${esc(L.text)}" size="10">` : ""}</div>
      <div class="srprow">${L.kind === "stroke" ? num("scale", "Size", 0.2, 4, 0.05, L.scale || 1) + num("lw", "Line", 0.01, 0.4, 0.005, L.lw)
        : num("w", "Width", 0.04, 6, 0.01, L.w) + num("h", "Height", 0.02, 6, 0.01, L.h)}
      ${num("rot", "Rotate", -3.1416, 3.1416, 0.01, L.rot || 0)} ${num("alpha", "Opacity", 0.1, 1, 0.05, L.alpha ?? 1)}</div>
      <div class="srprow">Move <button data-nudge="-1,0">←</button><button data-nudge="1,0">→</button><button data-nudge="0,1">↑</button><button data-nudge="0,-1">↓</button>
      <label><input type="checkbox" data-lp="mirror" ${L.mirror ? "checked" : ""}> Mirror</label></div>
      <div class="srprow"><button data-la="up">Bring forward</button><button data-la="down">Send back</button><button data-la="dup">Duplicate</button><button data-la="del">Delete</button></div></div>`;
  }
  const D = designs();
  h += `<div class="srprow"><button data-pa="undo" ${P.undo.length ? "" : "disabled"}>Undo</button><button data-pa="clear" ${liv.layers.length ? "" : "disabled"}>Erase all drawings</button><button data-pa="reset">Reset paint</button></div>
  <h3>Paint designs <span>saved designs work on every vehicle</span></h3>
  <div class="srprow"><input id="pdname" maxlength="32" placeholder="Design name" size="14"><button data-pa="dsave">Save design</button></div>
  <div class="srdesigns">${D.map((d, i) => `<div class="srdrow"><span class="nm">${esc(d.name)}</span><span class="kg">${d.liv.layers.length} layers</span>
    <button data-dapply="${i}">Apply</button><button data-dupdate="${i}">Update</button><button data-drename="${i}">Rename</button><button data-ddel="${i}">Delete</button></div>`).join("") || `<div class="srdesc">No saved designs.</div>`}</div>
  <div class="srdesc">Paint is saved with the configuration (Save / Update above) and goes on the car when you drive it.</div></div>`;
  return h;
}
function paintBind(el) {
  const S = state.showroom, P = paintState(), liv = S.liv;
  const on = (sel, ev, fn) => el.querySelectorAll(sel).forEach(x => x[ev] = () => fn(x));
  on("[data-tool]", "onclick", b => { P.tool = b.dataset.tool; changed(); });
  on("[data-pc=base]", "oninput", x => { liv.base = x.value; });
  on("[data-pc=base]", "onchange", () => { pushUndo(); changed(); });
  on("[data-panel]", "oninput", x => { liv.panels[x.dataset.panel] = x.value; });
  on("[data-panel]", "onchange", () => changed());
  on("[data-unpanel]", "onclick", b => { pushUndo(); delete liv.panels[b.dataset.unpanel]; changed(); });
  on("[data-pp]", "oninput", x => { const k = x.dataset.pp; P[k] = x.type === "checkbox" ? x.checked : x.type === "range" ? Number(x.value) : x.value; });
  on("[data-layer]", "onclick", d => { P.sel = Number(d.dataset.layer); P.tool = "select"; changed(); });
  const L = liv.layers[P.sel];
  on("[data-lp]", "oninput", x => { if (!L) return; const k = x.dataset.lp; L[k] = x.type === "checkbox" ? x.checked : x.type === "range" ? Number(x.value) : x.value; });
  on("[data-lp]", "onchange", () => changed());
  on("[data-lp]", "onfocus", () => pushUndo());
  on("[data-nudge]", "onclick", b => { if (!L) return; pushUndo(); const [dx, dy] = b.dataset.nudge.split(",").map(Number); L.x += dx * 0.05; L.y += dy * 0.05; changed(); });
  on("[data-la]", "onclick", b => {
    if (!L) return;
    pushUndo();
    const i = P.sel, a = b.dataset.la, ls = liv.layers;
    if (a === "del") { ls.splice(i, 1); P.sel = -1; }
    if (a === "dup") { const c = clone(L); c.x += 0.15; c.y -= 0.1; ls.splice(i + 1, 0, c); P.sel = i + 1; }
    if (a === "up" && i < ls.length - 1) { [ls[i], ls[i + 1]] = [ls[i + 1], ls[i]]; P.sel = i + 1; }
    if (a === "down" && i > 0) { [ls[i], ls[i - 1]] = [ls[i - 1], ls[i]]; P.sel = i - 1; }
    changed();
  });
  on("[data-pa]", "onclick", b => {
    const a = b.dataset.pa;
    if (a === "undo") { const u = P.undo.pop(); if (u) S.liv = JSON.parse(u); P.sel = -1; }
    if (a === "factory") { pushUndo(); liv.base = null; }
    if (a === "clear") { pushUndo(); liv.layers = []; P.sel = -1; }
    if (a === "reset") { pushUndo(); S.liv = newLivery(); P.sel = -1; }
    if (a === "dsave") {
      const n = (el.querySelector("#pdname").value || "").trim() || `Design ${designs().length + 1}`;
      const D = designs(); D.push({ name: n, liv: clone(S.liv) }); setDesigns(D);
    }
    changed();
  });
  const D = designs();
  on("[data-dapply]", "onclick", b => { pushUndo(); S.liv = clone(D[b.dataset.dapply].liv); P.sel = -1; changed(); });
  on("[data-dupdate]", "onclick", b => { D[b.dataset.dupdate].liv = clone(S.liv); setDesigns(D); changed(); });
  on("[data-drename]", "onclick", b => { const n = (el.querySelector("#pdname").value || "").trim(); if (n) { D[b.dataset.drename].name = n; setDesigns(D); } changed(); });
  on("[data-ddel]", "onclick", b => { D.splice(Number(b.dataset.ddel), 1); setDesigns(D); changed(); });
}
