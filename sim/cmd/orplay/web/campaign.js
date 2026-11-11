// Campaign mode: main menu, campaign screen, victory and finale screens,
// the finale's camera and effects, cardboard cargo, locked vehicles.
// Loaded after app.js and uses its helpers (state, cmd, drawMesh, ...).
"use strict";

const CAMP = state.campaignUI = { screen: null, lastResult: null };
const stars = n => "★".repeat(n) + "☆".repeat(Math.max(0, 3 - n));
const VEH_NAME = { "sparrow@rm=bed_cage": "Sparrow Microtruck (no cage)", relic: "Halcyon '58 Saloon (lent)", pickup: "Hauler 1500" };
const MAP_NAME = { open_world: "Open world" };

function campaignOverlay(html) {
  const el = document.getElementById("campaignui");
  if (CAMP.html === html && el.style.display !== "none") return; // unchanged: keep the buttons under the mouse
  CAMP.html = html;
  el.innerHTML = html;
  el.style.display = html ? "flex" : "none";
  el.querySelectorAll("[data-c]").forEach(b => b.onclick = () => campaignAction(b.dataset.c, Number(b.dataset.i || 0)));
}

function showScreen(name) {
  CAMP.screen = name;
  if (name === "main") mainMenu();
  else if (name === "campaign") campaignScreen();
  else if (name === "result") resultScreen(CAMP.lastResult);
  else if (name === "achievements") achievementsScreen();
  else if (name === "tasks") tasksScreen();
  else if (name === "challenges") challengesScreen();
  else if (name === "jobs") jobsScreen();
  else campaignOverlay("");
}

function campaignAction(a, i) {
  switch (a) {
    case "campaign": showScreen("campaign"); break;
    case "free": showScreen(null); sessionStorage.setItem("orsMenuSeen", "1"); break;
    case "play": cmd("campaign_start", "", i); sessionStorage.setItem("orsMenuSeen", "1"); showScreen(null); break;
    case "abort": cmd("campaign_abort"); showScreen("campaign"); break;
    case "back": showScreen(sessionStorage.getItem("orsMenuSeen") ? null : "main"); break;
    case "close": showScreen(null); break;
    case "achievements": showScreen("achievements"); break;
    case "tasks": showScreen("tasks"); break;
    case "challenges": showScreen("challenges"); break;
    case "chplay": cmd("challenge_start", "", i); sessionStorage.setItem("orsMenuSeen", "1"); showScreen(null); break;
    case "chabort": cmd("challenge_abort"); break;
    case "task": cmd("task_start", CAMP.taskIds[i]); sessionStorage.setItem("orsMenuSeen", "1"); showScreen(null); break;
    case "taskabort": cmd("task_abort"); break;
    case "jobs": showScreen("jobs"); break;
    case "jobplay": cmd("job_start", "", i); sessionStorage.setItem("orsMenuSeen", "1"); showScreen(null); break;
    case "jobabort": cmd("job_abort"); break;
  }
}

function mainMenu() {
  const f = state.frame, c = f && f.campaign, sum = c && c.summary;
  campaignOverlay(`<div class="cpanel cmain">
    <div class="cbrand">OPEN ROAD SIMULATOR</div>
    <div class="csub">Soft-body driving: every vehicle bends, breaks and burns for real.</div>
    <button class="cbig" data-c="campaign">▶ Campaign<span>${sum ? `${sum.completed} / ${sum.total} missions · ${sum.stars} ★` : "Four missions: the story of the Halcyon '58"}</span></button>
    <button class="cbig" data-c="free">Free Roam<span>Every map, every vehicle you own, no rules</span></button>
    <button class="cbig" data-c="jobs">🗺 Missions<span>${f && f.jobs ? `${f.jobs.list.filter(m => m.completed).length} / ${f.jobs.list.length} done · deliveries, city runs, trials, the Arden missions` : "Nine missions: deliveries, city runs, trials, long routes"}</span></button>
    <div class="crow2"><button data-c="challenges">🏁 Challenges</button><button data-c="tasks">📋 Tasks</button><button data-c="achievements">🏆 Achievements</button></div>
    <div class="chint">Tab opens the game menu at any time · the Campaign is also there</div></div>`);
}

function campaignScreen() {
  const c = state.frame && state.frame.campaign;
  if (!c) { campaignOverlay(`<div class="cpanel">Loading…</div>`); return; }
  const sum = c.summary;
  const rows = c.missions.map(m => {
    const state = !m.available ? "locked" : m.completed ? "done" : "open";
    const best = (m.stats || []).map(s => `${esc(s.label)}: <b>${esc(s.value)}</b>`).join(" · ");
    const btn = !m.available ? `<button disabled>🔒 Locked</button>`
      : c.active === m.index ? `<button data-c="abort">Abandon</button>`
      : `<button class="cgo" data-c="play" data-i="${m.index}">${m.completed ? "Replay" : "Play"}</button>`;
    return `<div class="cmission ${state}">
      <div class="cnum">${m.index + 1}</div>
      <div class="cbody"><div class="ctitle">${esc(m.title)} <span class="cstars">${m.completed ? stars(m.stars) : ""}</span></div>
        <div class="ctag">${esc(m.tagline)}</div>
        <div class="cmeta">${esc(VEH_NAME[m.vehicle] || m.vehicle)} · ${esc(MAP_NAME[m.map] || m.map)}${m.attempts ? ` · ${m.attempts} attempt${m.attempts > 1 ? "s" : ""}` : ""}</div>
        ${m.available ? `<div class="cbrief">${esc(m.briefing)}${(m.goals || []).length ? `<ul class="cgoals">${m.goals.map(g => `<li>${esc(g)}</li>`).join("")}</ul>` : ""}${m.reward ? `<div class="creward">🎁 ${esc(m.reward)}</div>` : ""}</div>` : `<div class="cbrief">Complete the mission before to unlock.</div>`}
        ${best ? `<div class="cbest">${best}</div>` : ""}</div>
      <div class="cact">${btn}</div></div>`;
  }).join("");
  const relic = sum.finished ? `<div class="cunlock ok">✔ Halcyon '58 Saloon unlocked for free roam</div>`
    : `<div class="cunlock">🔒 Halcyon '58 Saloon: lent for the Checkpoint Challenge and Homecoming, yours when you bring it home</div>`;
  campaignOverlay(`<div class="cpanel">
    <div class="chead"><div><div class="cbrand">CAMPAIGN</div><div class="csub">${sum.completed} of ${sum.total} missions · ${sum.stars} / ${sum.maxStars} ★ · ${sum.attempts} attempts</div></div>
      <button data-c="back">✕</button></div>
    ${rows}${relic}
    <div class="chint">Missions are played in order. Completed missions can be replayed for more stars. Esc to close.</div></div>`);
}

function resultScreen(r) {
  if (!r) return showScreen(null);
  if (r.kind === "challenge") return challengeResult(r);
  if (r.kind === "job") return jobResult(r);
  const c = state.frame && state.frame.campaign, sum = c && c.summary;
  const stats = r.stats.map(s => `<tr><td>${esc(s.label)}</td><td>${esc(s.value)}</td></tr>`).join("");
  const rewards = (r.rewards || []).map(x => `<div class="creward">🎁 ${esc(x)}</div>`).join("");
  if (r.campaign) {
    const all = (c ? c.missions : []).map(m => `<tr><td>${m.index + 1}. ${esc(m.title)}</td><td>${stars(m.stars)}</td></tr>`).join("");
    campaignOverlay(`<div class="cpanel cfinal">
      <div class="cbrand big">CAMPAIGN COMPLETE</div>
      <div class="csub">Home before midnight, without a scratch. The Halcyon is yours now: find it in the garage.</div>
      <div class="cstarsbig">${stars(r.stars)}</div>
      <table class="cstats">${stats}</table>
      <h3>Your campaign</h3><table class="cstats">${all}
        <tr><td>Total</td><td>${sum ? `${sum.stars} / ${sum.maxStars} ★ in ${sum.attempts} attempts` : ""}</td></tr></table>
      ${rewards}
      <div class="cbtns"><button class="cgo" data-c="free">Free Roam</button><button data-c="campaign">Campaign</button></div></div>`);
    return;
  }
  const next = r.next >= 0 ? `<button class="cgo" data-c="play" data-i="${r.next}">Next mission ▶</button>` : "";
  campaignOverlay(`<div class="cpanel cwin">
    <div class="cbrand">MISSION COMPLETE</div><div class="ctitle big">${esc(r.title)}</div>
    <div class="cstarsbig">${stars(r.stars)}</div>
    <table class="cstats">${stats}</table>${rewards}
    <div class="cbtns">${next}<button data-c="play" data-i="${r.index}">Replay</button><button data-c="campaign">Campaign</button><button data-c="free">Free Roam</button></div></div>`);
}

// Per frame: results, locked vehicles, the blast.
function campaignFrame(f) {
  const c = f.campaign;
  if (f.locked && state.catalog) state.catalog.locked = f.locked;
  if (!c) return;
  if (CAMP.screen === "main" && c.active >= 0) showScreen(null); // back into a running mission
  if (c.result && String(c.result.stamp) !== sessionStorage.getItem("orsResultSeen")) {
    sessionStorage.setItem("orsResultSeen", String(c.result.stamp));
    CAMP.lastResult = c.result;
    setTimeout(() => showScreen("result"), c.result.campaign ? 1500 : 600);
  }
  const ch = f.challenges;
  if (ch && ch.result && String(ch.result.stamp) !== sessionStorage.getItem("orsResultSeen")) {
    sessionStorage.setItem("orsResultSeen", String(ch.result.stamp));
    CAMP.lastResult = ch.result;
    setTimeout(() => showScreen("result"), 600);
  }
  const jb = f.jobs;
  if (jb && jb.result && String(jb.result.stamp) !== sessionStorage.getItem("orsResultSeen")) {
    sessionStorage.setItem("orsResultSeen", String(jb.result.stamp));
    CAMP.lastResult = jb.result;
    setTimeout(() => showScreen("result"), 600);
  }
  if (CAMP.screen === "jobs") jobsScreen();
  if (CAMP.screen === "challenges") challengesScreen();
  if (CAMP.screen === "campaign") campaignScreen();
  if (CAMP.screen === "tasks") tasksScreen();
  if (CAMP.screen === "achievements") achievementsScreen();
}
function campaignKey(e) {
  if (e.code === "Escape") { campaignAction(CAMP.screen === "main" ? "free" : "back"); e.preventDefault(); }
  if (e.code === "Enter" && CAMP.screen === "main") { campaignAction("campaign"); e.preventDefault(); }
}

// ---------------------------------------------------------- checkpoints --
// The Checkpoint Challenge's arches: two glowing pillars and a lintel across
// the road, the next one pulsing, with a tall beam of light that can be
// seen from far away; driven-through arches turn green and fade.
const ARCH_COL = { arch: [1.0, 0.72, 0.15], arch_finish: [0.95, 0.95, 1.0], arch_done: [0.3, 1.0, 0.45] };
function drawArches() {
  const f = state.frame, mi = f && f.mission, now = performance.now() / 1000;
  for (const m of (mi && mi.markers) || []) {
    if (!m.kind.startsWith("arch")) continue;
    const done = m.kind === "arch_done", col = m.next ? [0.2, 0.9, 1.0] : ARCH_COL[m.kind] || ARCH_COL.arch;
    const yaw = m.yaw || 0, side = [-Math.sin(yaw), Math.cos(yaw), 0], w = m.radius, h = 7;
    const a = done ? 0.18 : m.next ? 0.75 + 0.25 * Math.sin(now * 4) : 0.4;
    gl.uniform1f(U.uAlpha, a);
    const q = qaxis([0, 0, 1], yaw);
    for (const s of [1, -1]) { // pillars
      const p = V.add(m.pos, V.scale(side, s * w));
      drawMesh(cached("archpillar" + col, b => addBox(b, [0, 0, 0], [0.35, 0.35, 1], [1, 0, 0, 0], col, 1)), trs([p[0], p[1], p[2] + h / 2], q, [1, 1, h / 2]));
    }
    drawMesh(cached("archbeam" + col, b => addBox(b, [0, 0, 0], [0.3, 1, 0.45], [1, 0, 0, 0], col, 1)), trs([m.pos[0], m.pos[1], m.pos[2] + h], q, [1, w + 0.35, 1]));
    if (!done) { // a thin curtain of light across the opening
      gl.uniform1f(U.uAlpha, a * 0.12);
      drawMesh(cached("archveil" + col, b => addBox(b, [0, 0, 0], [0.02, 1, 1], [1, 0, 0, 0], col, 1)), trs([m.pos[0], m.pos[1], m.pos[2] + h / 2], q, [1, w, h / 2]));
    }
    if (m.next) { // a beacon seen from far away
      gl.uniform1f(U.uAlpha, 0.18);
      drawMesh(cached("beam" + col, b => addCylY(b, [0, 0, 0], 1, 1, qaxis([1, 0, 0], Math.PI / 2), col, 1, 16)), trs([m.pos[0], m.pos[1], m.pos[2] + 60], [1, 0, 0, 0], [1.2, 1.2, 60]));
    }
  }
}

// ------------------------------------------------------------- cargo --
// A cardboard box drawn from its eight simulated corner nodes, with tape.
function boxMesh(n, id) {
  const P = i => [n[i * 3], n[i * 3 + 1], n[i * 3 + 2]];
  let c = [0, 0, 0];
  for (let i = 0; i < 8; i++) c = V.add(c, P(i));
  c = V.scale(c, 1 / 8);
  const shade = 0.9 + 0.1 * ((id * 7) % 5) / 4, card = [0.62 * shade, 0.45 * shade, 0.26 * shade], tape = [0.85, 0.78, 0.55];
  const out = [];
  const tri = (a, b, cc, col) => {
    let nn = V.norm(V.cross(V.sub(b, a), V.sub(cc, a)));
    if (V.dot(nn, V.sub(a, c)) < 0) { [b, cc] = [cc, b]; nn = V.scale(nn, -1); }
    out.push(...a, ...nn, ...col, 0, ...b, ...nn, ...col, 0, ...cc, ...nn, ...col, 0);
  };
  for (const fc of [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]) {
    const q = fc.map(P);
    tri(q[0], q[1], q[2], card); tri(q[0], q[2], q[3], card);
    // a strip of tape across the face's middle, just proud of it
    const ctr = V.scale(V.add(V.add(q[0], q[1]), V.add(q[2], q[3])), 0.25), nrm = V.norm(V.sub(ctr, c));
    const lerp = (a, b, t) => V.add(a, V.scale(V.sub(b, a), t)), lift = p => V.add(p, V.scale(nrm, 0.004));
    const a0 = lift(lerp(q[0], q[1], 0.42)), a1 = lift(lerp(q[0], q[1], 0.58)), b0 = lift(lerp(q[3], q[2], 0.42)), b1 = lift(lerp(q[3], q[2], 0.58));
    tri(a0, a1, b1, tape); tri(a0, b1, b0, tape);
  }
  return out;
}
const cargoMesh = d => d.name === "box" ? boxMesh(d.nodes, d.id) : rockMesh(d.nodes, d.id);

// ------------------------------------------------------- locked cars --
const isLocked = id => ((state.catalog && state.catalog.locked) || []).includes(String(id).split("@")[0]);

// ------------------------------------------------------- achievements --
// Every achievement: earned ones with their date, locked ones with how far
// along you are; secret ones stay hidden until earned.
function achievementsScreen() {
  const f = state.frame;
  if (!f || !f.achievements) { campaignOverlay(`<div class="cpanel">Loading…</div>`); return; }
  const prog = f.achievementProgress || {};
  const got = f.achievements.filter(a => a.unlocked).length;
  const rows = f.achievements.map(a => {
    if (!a.unlocked && a.secret) return `<div class="cach locked"><div class="cicon">❔</div><div class="cbody"><div class="ctitle">???</div><div class="ctag">A secret achievement</div></div></div>`;
    let bar = "";
    if (!a.unlocked && a.goal) {
      const v = Math.min(prog[a.id] || 0, a.goal), k = v / a.goal;
      const fmt = x => a.unit === "km" || a.unit === "L" || a.unit === "s" ? x.toFixed(1) : Math.floor(x);
      bar = `<div class="cbar"><span style="width:${(k * 100).toFixed(1)}%"></span></div><div class="cmeta">${fmt(v)} / ${a.goal} ${esc(a.unit || "")}</div>`;
    }
    const when = a.unlocked && a.when ? `<div class="cmeta">Earned ${new Date(a.when).toLocaleDateString()}</div>` : "";
    return `<div class="cach ${a.unlocked ? "done" : "locked"}"><div class="cicon">${a.unlocked ? "🏆" : "🔒"}</div>
      <div class="cbody"><div class="ctitle">${esc(a.name)}</div><div class="ctag">${esc(a.description)}</div>${bar}${when}</div></div>`;
  }).join("");
  campaignOverlay(`<div class="cpanel">
    <div class="chead"><div><div class="cbrand">ACHIEVEMENTS</div><div class="csub">${got} of ${f.achievements.length} earned · saved between sessions</div></div>
      <button data-c="back">✕</button></div><div class="cgrid">${rows}</div>
    <div class="chint">Esc to close.</div></div>`);
}

// -------------------------------------------------------------- tasks --
// The current map's tasks: start one, see what is done and your best times.
const TASK_ICON = { reach: "📍", speed: "⚡", distance: "🛣", refuel: "⛽", airtime: "🛫", brake: "🛑" };
function tasksScreen() {
  const f = state.frame, tb = f && f.tasks;
  if (!tb) { campaignOverlay(`<div class="cpanel">Loading…</div>`); return; }
  CAMP.taskIds = tb.list.map(t => t.id);
  const done = tb.list.filter(t => t.completed).length;
  const busy = f.campaign && f.campaign.active >= 0;
  const rows = tb.list.map((t, i) => {
    const btn = t.active ? `<button data-c="taskabort">Abandon</button>`
      : busy ? `<button disabled>Campaign running</button>`
      : `<button class="cgo" data-c="task" data-i="${i}">${t.completed ? "Again" : "Start"}</button>`;
    const rec = t.completed ? `<div class="cbest">✔ Completed${t.best ? ` · best ${fmtT(t.best)}` : ""} · ${t.attempts} attempt${t.attempts > 1 ? "s" : ""}</div>`
      : t.attempts ? `<div class="cmeta">${t.attempts} attempt${t.attempts > 1 ? "s" : ""}</div>` : "";
    return `<div class="cmission ${t.completed ? "done" : "open"}"><div class="cnum">${TASK_ICON[t.kind] || "•"}</div>
      <div class="cbody"><div class="ctitle">${esc(t.title)}</div><div class="cbrief">${esc(t.goal)}${t.limit ? ` Time limit ${fmtT(t.limit)}.` : ""}</div>${rec}</div>
      <div class="cact">${btn}</div></div>`;
  }).join("");
  campaignOverlay(`<div class="cpanel">
    <div class="chead"><div><div class="cbrand">TASKS · ${esc(String(tb.map).replace(/_/g, " ").toUpperCase())}</div>
      <div class="csub">${done} of ${tb.list.length} done on this map · every map has its own (Tab → map to switch)</div></div>
      <button data-c="back">✕</button></div>${rows}
    <div class="chint">The current objective shows at the top of the screen while a task runs. Esc to close.</div></div>`);
}

// ---------------------------------------------------------- challenges --
// Stand-alone challenges: always open, replayable for a better medal.
const MEDAL = ["—", "🥉 Bronze", "🥈 Silver", "🥇 Gold"];
const CH_VEH = { sports: "Vanta GT", pickup: "Hauler 1500 V8", kx_classic: "Kestrel KX Classic" };
const CH_MAP = { circuit: "Circuit", drag_strip: "Drag strip", mountain: "Mountain pass" };
function challengesScreen() {
  const f = state.frame, ch = f && f.challenges;
  if (!ch) { campaignOverlay(`<div class="cpanel">Loading…</div>`); return; }
  const busy = f.campaign && f.campaign.active >= 0;
  const rows = ch.list.map(c => {
    const btn = ch.active === c.index ? `<button data-c="chabort">Abandon</button>`
      : `<button class="cgo" data-c="chplay" data-i="${c.index}">${c.done ? "Again" : "Start"}</button>`;
    const limits = c.race ? "Beat the ghost rival to the top arch" : `🥇 ${fmtT(c.medals[0])} · 🥈 ${fmtT(c.medals[1])} · 🥉 ${fmtT(c.medals[2])}`;
    const rec = c.done ? `<div class="cbest">${MEDAL[c.medal]} · best ${fmtT(c.best)} · ${c.attempts} attempt${c.attempts > 1 ? "s" : ""}</div>`
      : c.attempts ? `<div class="cmeta">${c.attempts} attempt${c.attempts > 1 ? "s" : ""}</div>` : "";
    return `<div class="cmission ${c.done ? "done" : "open"}"><div class="cnum">🏁</div>
      <div class="cbody"><div class="ctitle">${esc(c.title)}</div><div class="ctag">${esc(c.tagline)}</div>
        <div class="cmeta">${esc(CH_VEH[c.vehicle] || c.vehicle)} · ${esc(CH_MAP[c.map] || c.map)} · ${limits}</div>
        <div class="cbrief">${esc(c.goal)}</div>${rec}</div>
      <div class="cact">${btn}</div></div>`;
  }).join("");
  campaignOverlay(`<div class="cpanel">
    <div class="chead"><div><div class="cbrand">CHALLENGES</div><div class="csub">Always open · replay for a better medal${busy ? " · starting one abandons the campaign mission" : ""}</div></div>
      <button data-c="back">✕</button></div>${rows}
    <div class="chint">Arches count only in order and driven through forwards. Recovering the car ends the run. Esc to close.</div></div>`);
}
function challengeResult(r) {
  const stats = r.stats.map(s => `<tr><td>${esc(s.label)}</td><td>${esc(s.value)}</td></tr>`).join("");
  campaignOverlay(`<div class="cpanel cwin">
    <div class="cbrand">CHALLENGE COMPLETE</div><div class="ctitle big">${esc(r.title)}</div>
    <div class="cstarsbig">${MEDAL[r.stars]}</div>
    <table class="cstats">${stats}</table>
    <div class="cbtns"><button class="cgo" data-c="chplay" data-i="${r.index}">Try again</button><button data-c="challenges">Challenges</button><button data-c="free">Free Roam</button></div></div>`);
}

// ------------------------------------------------------------ missions --
// The Missions board: six open missions and the three Arden missions,
// played in order, that earn the Arden Vireo.
const JOB_ICON = { Delivery: "📦", City: "🏙", "Three wheels": "🛺", "Time trial": "⏱", "Long route": "🛣", Arden: "🅰" };
const JOB_VEH = { pickup: "Hauler 1500", hatchback: "Pico 1.3", sparrow: "Sparrow Microtruck", sports: "Vanta GT", suv: "Ridgeback 4x4",
  truck_fire: "Sentinel fire engine", truck_conventional: "Ironside 9000 Flatbed", sedan: "Meridian 2.8 Sedan",
  pickup_rusty: "Hauler 1500 'Rust Bucket'", vireo_shadow: "Arden Vireo V6 'Shadow'" };
const JOB_MAP = { open_world: "Open world", city: "City", offroad: "Off-road park", metro_city: "Metro City", highway: "Highway" };
function jobRow(m, jb) {
  const btn = !m.available ? `<button disabled>🔒 Locked</button>`
    : jb.active === m.index ? `<button data-c="jobabort">Abandon</button>`
    : `<button class="cgo" data-c="jobplay" data-i="${m.index}">${m.completed ? "Replay" : "Play"}</button>`;
  const goals = m.goals.map(g => `<li>${esc(g)}</li>`).join("");
  const rec = m.completed ? `<div class="cbest">${stars(m.stars)} · best ${fmtT(m.best)} · ${m.attempts} attempt${m.attempts > 1 ? "s" : ""}</div>`
    : m.attempts ? `<div class="cmeta">${m.attempts} attempt${m.attempts > 1 ? "s" : ""}</div>` : "";
  return `<div class="cmission ${!m.available ? "locked" : m.completed ? "done" : "open"}"><div class="cnum">${JOB_ICON[m.kind] || "•"}</div>
    <div class="cbody"><div class="ctitle">${esc(m.title)} <span class="cstars">${m.completed ? stars(m.stars) : ""}</span></div>
      <div class="ctag">${esc(m.tagline)}</div>
      <div class="cmeta">${esc(m.kind)} · ${esc(JOB_VEH[m.vehicle] || m.vehicle)} · ${esc(JOB_MAP[m.map] || m.map)}${m.timeLimit ? ` · limit ${fmtT(m.timeLimit)}` : ""}${m.chaser ? ` · chased by the black ${esc(JOB_VEH[m.chaser] || m.chaser)}` : ""}</div>
      ${m.available ? `<div class="cbrief">${esc(m.briefing)}<ul class="cgoals">${goals}</ul><div class="creward">🎁 ${esc(m.reward)}</div></div>`
        : `<div class="cbrief">Finish the Arden mission before it to unlock.</div>`}${rec}</div>
    <div class="cact">${btn}</div></div>`;
}
function jobsScreen() {
  const f = state.frame, jb = f && f.jobs;
  if (!jb) { campaignOverlay(`<div class="cpanel">Loading…</div>`); return; }
  const open = jb.list.filter(m => !m.arden), arden = jb.list.filter(m => m.arden);
  const done = jb.list.filter(m => m.completed).length;
  const vireo = jb.arden ? `<div class="cunlock ok">✔ Arden Vireo Sedan, Estate and Hatchback unlocked for free roam</div>`
    : `<div class="cunlock">🔒 Arden Vireo (sedan, estate, hatchback): finish the three Arden missions</div>`;
  campaignOverlay(`<div class="cpanel">
    <div class="chead"><div><div class="cbrand">MISSIONS</div><div class="csub">${done} of ${jb.list.length} complete · each has its own reward · replay for more stars</div></div>
      <button data-c="back">✕</button></div>
    ${open.map(m => jobRow(m, jb)).join("")}
    <h3 class="csec">The Arden missions</h3>${arden.map(m => jobRow(m, jb)).join("")}${vireo}
    <div class="chint">Arches count in order, driven through forwards; stop zones need you to stand still for a moment. Esc to close.</div></div>`);
}
function jobResult(r) {
  const stats = r.stats.map(s => `<tr><td>${esc(s.label)}</td><td>${esc(s.value)}</td></tr>`).join("");
  const rewards = (r.rewards || []).map(x => `<div class="creward">🎁 ${esc(x)}</div>`).join("");
  const next = r.next >= 0 ? `<button class="cgo" data-c="jobplay" data-i="${r.next}">Next Arden mission ▶</button>` : "";
  campaignOverlay(`<div class="cpanel cwin">
    <div class="cbrand">MISSION COMPLETE</div><div class="ctitle big">${esc(r.title)}</div>
    <div class="cstarsbig">${stars(r.stars)}</div>
    <table class="cstats">${stats}</table>${rewards}
    <div class="cbtns">${next}<button data-c="jobplay" data-i="${r.index}">Replay</button><button data-c="jobs">Missions</button><button data-c="free">Free Roam</button></div></div>`);
}
