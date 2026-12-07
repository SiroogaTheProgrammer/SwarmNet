// SwarmNet replay viewer. Plain JS, no dependencies.
// Two views of one recording: "Truth" (simulation omniscience) and "Ground picture"
// (only what reached the ground station, with staleness) - a real operator only has the second.
"use strict";

const PALETTE = ["#4cc2ff", "#3ddc84", "#ffb020", "#ff6ad5", "#9b8cff", "#ff7a45", "#2ee6d6", "#e6e05a"];
const LEVEL = [{ name: "NOMINAL", cls: "b-ok", color: "#3ddc84" },
               { name: "DEGRADED", cls: "b-warn", color: "#ffb020" },
               { name: "LOST", cls: "b-bad", color: "#ff4d5e" }];
const LAYERS = [
  { id: "terrain", label: "Terrain", on: true },
  { id: "sectors", label: "Sectors", on: true },
  { id: "links", label: "Radio links", on: true },
  { id: "uncert", label: "Uncertainty", on: true },
  { id: "trails", label: "Trails", on: true },
  { id: "bearings", label: "Bearings", on: true },
  { id: "estimates", label: "Fused estimates", on: true },
  { id: "threats", label: "True threats", on: true, truth: true },
  { id: "intruders", label: "True intruders", on: true, truth: true },
  { id: "truepos", label: "True positions", on: true, truth: true },
];

const $ = (id) => document.getElementById(id);
const state = {
  run: null, t: 0, playing: false, speed: 10, mode: "truth", selected: null,
  layers: Object.fromEntries(LAYERS.map((l) => [l.id, l.on])),
  view: { cx: 1000, cy: 1000, scale: 0.3 }, lastTs: null, eventsRendered: -1,
  live: false, token: null, user: null, role: null, next: 0, follow: true, tasks: [], audit: [], paused: false,
};
const store = {
  get(k) { try { return sessionStorage.getItem(k); } catch (_) { return null; } },
  set(k, v) { try { v == null ? sessionStorage.removeItem(k) : sessionStorage.setItem(k, v); } catch (_) { /* private mode */ } },
};

// ------------------------------------------------------------------ loading
async function boot() {
  buildLayerChips();
  buildLegend();
  bindUi();
  state.token = store.get("swarmnet-token");
  let liveProbe = null;
  try { liveProbe = await fetch("api/state?since=0", { headers: authHeaders(), cache: "no-store" }); } catch (_) { /* file:// */ }
  if (liveProbe && (liveProbe.status === 200 || liveProbe.status === 401)) {
    state.live = true;
    $("control").hidden = false;
    if (liveProbe.status === 200) onLiveState(await liveProbe.json()); else showLogin();
    setInterval(poll, 500);
  } else {
    try {
      const res = await fetch("run.json", { cache: "no-store" });
      if (res.ok) load(await res.json());
    } catch (_) { /* opened from file:// - use the picker */ }
  }
  requestAnimationFrame(tick);
}

// ------------------------------------------------------------------ live mode
function authHeaders() { return state.token ? { Authorization: "Bearer " + state.token } : {}; }
function showLogin(msg) {
  $("login").hidden = false; $("cmds").hidden = true; $("session").textContent = "";
  $("l-msg").textContent = msg || "Log in to watch and command the live swarm.";
}
async function poll() {
  if (!state.token) return;
  try {
    const res = await fetch(`api/state?since=${state.next}`, { headers: authHeaders(), cache: "no-store" });
    if (res.status === 401) { state.token = null; store.set("swarmnet-token", null); showLogin("Session expired."); return; }
    if (res.ok) onLiveState(await res.json());
  } catch (_) { /* server gone */ }
}
function onLiveState(st) {
  state.user = st.user; state.role = st.role;
  $("login").hidden = true; $("cmds").hidden = false;
  $("session").textContent = `${st.user} (${st.role}) · ` ;
  const out = document.createElement("a"); out.href = "#"; out.textContent = "log out";
  out.onclick = async (e) => { e.preventDefault(); await api("api/logout", {}); state.token = null; store.set("swarmnet-token", null); showLogin(); };
  $("session").appendChild(out);
  if (st.meta && !state.run) {
    load({ meta: st.meta, static: st.static, frames: [], events: [] }, true);
  }
  if (!state.run) return;
  state.run.frames.push(...st.frames);
  state.next = st.next;
  state.run.events = st.events;
  state.tasks = st.tasks; state.audit = st.audit; state.paused = st.paused;
  if (state.follow && state.run.frames.length) state.t = state.run.frames[state.run.frames.length - 1].t;
  drawMarks(); renderEvents(true); renderControl();
}
async function api(path, body) {
  const res = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json", ...authHeaders() }, body: JSON.stringify(body) });
  let data = {}; try { data = await res.json(); } catch (_) { /* empty */ }
  return { ok: res.ok, status: res.status, data };
}
function renderControl() {
  if (!state.run) return;
  const canCommand = state.role === "operator" || state.role === "commander";
  const sel = state.selected;
  $("sel-label").textContent = sel != null ? `Drone D${sel}:` : (state.live ? "Select a drone in the fleet table" : "Replay: read-only");
  document.querySelectorAll("#cmds button[data-cmd]").forEach((b) => { b.disabled = !state.live || !canCommand || sel == null; });
  $("pause").disabled = !state.live || !canCommand;
  $("pause").textContent = state.paused ? "Resume sim" : "Pause sim";
  if (state.live && !canCommand) $("c-msg").textContent = "Viewer role: watch only.";
  else if ($("c-msg").textContent === "Viewer role: watch only.") $("c-msg").textContent = "";
  const tasks = state.tasks || [];
  $("tasks").innerHTML = tasks.length ? tasks.slice(-6).reverse().map((t) => `<div class="task"><span>#${t.id} ${escapeHtml(t.capability)} <span class="why">${escapeHtml(t.reason || t.requester)}</span></span>` +
    (t.status === "pending" && state.live
      ? `<span><button data-task="${t.id}" data-ok="1" ${canCommand ? "" : "disabled"}>Approve</button> <button data-task="${t.id}" data-ok="0" ${canCommand ? "" : "disabled"}>Reject</button></span>`
      : `<span class="badge ${t.status === "approved" ? "b-ok" : t.status === "rejected" ? "b-mute" : "b-warn"}">${t.status}${t.drone != null ? " → D" + t.drone : ""}</span>`) + `</div>`).join("")
    : `<div class="empty">No task requests from extensions.</div>`;
  $("audit").innerHTML = (state.audit || []).slice().reverse().map((a) => `<li class="${a.allowed ? "" : "refused"}">${fmt(a.t)} ${escapeHtml(a.operator)} (${a.role}): ${escapeHtml(a.action)}${a.target ? " D" + a.target : ""}${a.allowed ? "" : " — REFUSED: " + escapeHtml(a.detail)}</li>`).join("") || "<li class='muted'>empty</li>";
}

function load(run, keepLive) {
  state.run = run;
  state.t = 0;
  state.colors = {};
  run.static.drones.forEach((d, i) => { state.colors[d.id] = PALETTE[i % PALETTE.length]; });
  $("scn-name").textContent = `SwarmNet Ops — ${run.meta.name}`;
  $("scn-desc").textContent = run.meta.description;
  $("scn-desc").title = run.meta.description;
  fitView();
  drawMarks();
  renderEvents(true);
  if (!keepLive) {
    state.tasks = run.tasks || []; state.audit = run.audit || [];
    $("control").hidden = !(run.tasks?.length || run.audit?.length);
    $("login").hidden = true; $("cmds").hidden = false;
    renderControl();
  }
  state.playing = !state.live;
  updatePlayButton();
}

// ------------------------------------------------------------------ time & interpolation
function frameAt(t) {
  const f = state.run.frames;
  const dt = state.run.meta.record_dt;
  const i = Math.max(0, Math.min(f.length - 1, Math.floor(t / dt) - 1));
  const a = f[i], b = f[Math.min(f.length - 1, i + 1)];
  const u = b.t > a.t ? Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t))) : 0;
  return { a, b, u, i };
}
const lerp = (x, y, u) => (x == null || y == null ? (u < 0.5 ? x : y) : x + (y - x) * u);
function drone(fr, id) {
  const da = fr.a.d.find((d) => d.id === id), db = fr.b.d.find((d) => d.id === id) || da;
  const o = { ...da };
  for (const k of ["tx", "ty", "ex", "ey", "sig", "gx", "gy", "sx", "sy"]) o[k] = lerp(da[k], db[k], fr.u);
  return o;
}

// ------------------------------------------------------------------ map transform
const canvas = $("map");
const ctx = canvas.getContext("2d");
function resize() {
  const r = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(r.width * dpr);
  canvas.height = Math.round(r.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
function fitView() {
  const [x0, y0, x1, y1] = state.run.meta.area;
  const r = canvas.getBoundingClientRect();
  state.view.cx = (x0 + x1) / 2;
  state.view.cy = (y0 + y1) / 2;
  state.view.scale = Math.min(r.width / (x1 - x0 + 300), r.height / (y1 - y0 + 300));
}
function W2S(x, y) {
  const r = canvas.getBoundingClientRect();
  return [r.width / 2 + (x - state.view.cx) * state.view.scale, r.height / 2 - (y - state.view.cy) * state.view.scale];
}
function S2W(px, py) {
  const r = canvas.getBoundingClientRect();
  return [state.view.cx + (px - r.width / 2) / state.view.scale, state.view.cy - (py - r.height / 2) / state.view.scale];
}

// ------------------------------------------------------------------ drawing helpers
function circle(x, y, rMeters, stroke, fill, dash) {
  const [sx, sy] = W2S(x, y);
  ctx.beginPath();
  ctx.arc(sx, sy, Math.max(1, rMeters * state.view.scale), 0, Math.PI * 2);
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.setLineDash(dash || []); ctx.strokeStyle = stroke; ctx.stroke(); ctx.setLineDash([]); }
}
function line(x0, y0, x1, y1, color, width = 1, dash) {
  const [a, b] = W2S(x0, y0), [c, d] = W2S(x1, y1);
  ctx.beginPath(); ctx.moveTo(a, b); ctx.lineTo(c, d);
  ctx.setLineDash(dash || []); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.stroke();
  ctx.setLineDash([]); ctx.lineWidth = 1;
}
function label(x, y, text, color, dx = 8, dy = -8, size = 11) {
  const [sx, sy] = W2S(x, y);
  ctx.font = `${size}px Inter, system-ui, sans-serif`;
  ctx.fillStyle = "rgba(11,15,20,.75)";
  const w = ctx.measureText(text).width;
  ctx.fillRect(sx + dx - 2, sy + dy - size + 1, w + 4, size + 3);
  ctx.fillStyle = color;
  ctx.fillText(text, sx + dx, sy + dy);
}
function boxRect(b) { const [x0, y0] = W2S(b[0], b[3]), [x1, y1] = W2S(b[2], b[1]); return [x0, y0, x1 - x0, y1 - y0]; }
function crosshair(x, y, color, size = 8) {
  const [sx, sy] = W2S(x, y);
  ctx.strokeStyle = color; ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(sx - size, sy); ctx.lineTo(sx + size, sy); ctx.moveTo(sx, sy - size); ctx.lineTo(sx, sy + size);
  ctx.stroke(); ctx.lineWidth = 1;
}
function droneGlyph(x, y, color, heading, hollow) {
  const [sx, sy] = W2S(x, y);
  ctx.save(); ctx.translate(sx, sy); ctx.rotate(-heading);
  ctx.beginPath(); ctx.moveTo(9, 0); ctx.lineTo(-6, 6); ctx.lineTo(-3, 0); ctx.lineTo(-6, -6); ctx.closePath();
  if (hollow) { ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke(); }
  else { ctx.fillStyle = color; ctx.fill(); ctx.strokeStyle = "#0b0f14"; ctx.stroke(); }
  ctx.restore();
}
const active = (o, t) => t >= o.start && (o.end == null || t < o.end);

// ------------------------------------------------------------------ main draw
function draw() {
  const r = canvas.getBoundingClientRect();
  ctx.clearRect(0, 0, r.width, r.height);
  if (!state.run) {
    ctx.fillStyle = "#7d8fa1"; ctx.font = "14px Inter, system-ui";
    ctx.fillText("No recording loaded. Run a swarm scenario with --record, or use “Open replay…”.", 24, 40);
    return;
  }
  const run = state.run, t = state.t, L = state.layers, truth = state.mode === "truth";
  if (!run.frames.length) return;
  const fr = frameAt(t), cur = fr.a;
  const [x0, y0, x1, y1] = run.meta.area;

  // grid
  ctx.strokeStyle = "#18232f";
  for (let gx = x0; gx <= x1; gx += 250) line(gx, y0, gx, y1, "#18232f");
  for (let gy = y0; gy <= y1; gy += 250) line(x0, gy, x1, gy, "#18232f");
  ctx.strokeStyle = "#2a3a4b"; ctx.strokeRect(...boxRect(run.meta.area));

  if (L.terrain) for (const z of run.static.terrain) {
    const rect = boxRect(z.box);
    ctx.fillStyle = "rgba(40,110,180,.16)"; ctx.fillRect(...rect);
    ctx.strokeStyle = "rgba(76,160,230,.45)"; ctx.setLineDash([4, 4]); ctx.strokeRect(...rect); ctx.setLineDash([]);
    label(z.box[0], z.box[3], z.label || z.kind, "#6fb2e8", 4, 14);
  }

  // sectors, tinted by who flies them (truth: drones' own tables; ground: what the ground heard)
  if (L.sectors) {
    const owner = {};
    for (const d of cur.d) for (const s of (truth ? d.sec : d.gsec)) if (d.alive || !truth) owner[s] = d.id;
    for (const s of run.static.sectors) {
      const rect = boxRect(s.box);
      const c = owner[s.id] != null ? state.colors[owner[s.id]] : null;
      if (c) { ctx.fillStyle = c + "14"; ctx.fillRect(...rect); }
      ctx.strokeStyle = "#2a3a4b"; ctx.strokeRect(...rect);
      label(s.box[0], s.box[1], `S${s.id}${owner[s.id] != null ? " → D" + owner[s.id] : ""}`, c || "#7d8fa1", 4, -4, 10);
    }
  }

  if (truth && L.threats) {
    for (const j of run.static.jammers) {
      const on = active(j, t);
      circle(j.x, j.y, j.radius, on ? "#ff4d5e" : "#5a2a31", on ? "rgba(255,77,94,.08)" : null, [6, 4]);
      label(j.x, j.y, on ? "JAMMER (truth)" : "jammer (off)", on ? "#ff4d5e" : "#7d8fa1", 6, -6, 10);
    }
    for (const s of run.static.spoofers) {
      const on = active(s, t);
      circle(s.x, s.y, s.radius, on ? "#c77dff" : "#4a3560", on ? "rgba(199,125,255,.08)" : null, [6, 4]);
      label(s.x, s.y, on ? "SPOOFER (truth)" : "spoofer (off)", on ? "#c77dff" : "#7d8fa1", 6, -6, 10);
    }
    for (const m of run.static.emitters || []) {
      const on = m.start <= t;
      const [mx, my] = W2S(m.x, m.y);
      ctx.fillStyle = on ? "#4de1d6" : "#2e5b58"; ctx.fillRect(mx - 3, my - 3, 6, 6);
      label(m.x, m.y, `${m.model} (truth)`, on ? "#4de1d6" : "#7d8fa1", 6, -6, 10);
    }
  }

  // ground station
  const [gx, gy] = run.meta.ground;
  const [gsx, gsy] = W2S(gx, gy);
  ctx.fillStyle = "#d7e1ea"; ctx.fillRect(gsx - 6, gsy - 6, 12, 12);
  label(gx, gy, "GROUND", "#d7e1ea", 10, 4, 10);

  const pos = (d) => truth ? [d.tx, d.ty] : [d.gx, d.gy];
  const posOf = (id) => {
    if (id === 0) return run.meta.ground;
    const d = cur.d.find((q) => q.id === id);
    return d ? pos(drone(fr, id)) : null;
  };

  if (L.links && truth) for (const [a, b] of cur.e) {
    const p = posOf(a), q = posOf(b);
    if (p && q && p[0] != null && q[0] != null) line(p[0], p[1], q[0], q[1], "rgba(76,194,255,.22)", 1);
  }

  // trails (last 60 s)
  if (L.trails) {
    const back = Math.round(60 / run.meta.record_dt);
    for (const d0 of cur.d) {
      ctx.beginPath(); let started = false;
      for (let k = Math.max(0, fr.i - back); k <= fr.i; k++) {
        const d = run.frames[k].d.find((q) => q.id === d0.id);
        const [x, y] = truth ? [d.tx, d.ty] : [d.gx, d.gy];
        if (x == null) continue;
        const [sx, sy] = W2S(x, y);
        if (!started) { ctx.moveTo(sx, sy); started = true; } else ctx.lineTo(sx, sy);
      }
      ctx.strokeStyle = state.colors[d0.id] + "55"; ctx.stroke();
    }
  }

  if (L.bearings) for (const [n, ox, oy, b] of cur.b) {
    line(ox, oy, ox + Math.cos(b) * 900, oy + Math.sin(b) * 900, "rgba(255,176,32,.35)", 1, [3, 3]);
  }

  if (truth && L.intruders) for (const [x, y] of cur.i) {
    const [sx, sy] = W2S(x, y);
    ctx.fillStyle = "#ff4d5e"; ctx.beginPath();
    ctx.moveTo(sx, sy - 6); ctx.lineTo(sx + 6, sy); ctx.lineTo(sx, sy + 6); ctx.lineTo(sx - 6, sy); ctx.closePath(); ctx.fill();
    label(x, y, "intruder", "#ff8a95", 8, -6, 10);
  }

  if (L.estimates) for (const e of cur.est) {
    if (e.kind === "gnss.jammer") {
      if (L.uncert) circle(e.x, e.y, e.s, "rgba(255,138,60,.8)", "rgba(255,138,60,.10)");
      if (e.r) circle(e.x, e.y, e.r, "rgba(255,138,60,.6)", null, [2, 5]);
      crosshair(e.x, e.y, "#ff8a3c"); label(e.x, e.y, `J${e.id} est ±${Math.round(e.s)}m`, "#ff8a3c", 10, 14);
    } else if (e.kind === "gnss.spoof_zone") {
      if (L.uncert) circle(e.x, e.y, e.s, "rgba(199,125,255,.8)", "rgba(199,125,255,.08)");
      crosshair(e.x, e.y, "#c77dff"); label(e.x, e.y, `spoof zone est ±${Math.round(e.s)}m`, "#c77dff", 10, 14);
    } else if (e.kind === "rf.emitter") {
      if (L.uncert) circle(e.x, e.y, e.s, "rgba(77,225,214,.8)", "rgba(77,225,214,.08)");
      crosshair(e.x, e.y, "#4de1d6"); label(e.x, e.y, `E${e.id} ±${Math.round(e.s)}m`, "#4de1d6", 10, 14);
    } else if (e.kind === "uav.track") {
      const [sx, sy] = W2S(e.x, e.y);
      ctx.strokeStyle = "#ffe14d"; ctx.lineWidth = 2; ctx.strokeRect(sx - 6, sy - 6, 12, 12); ctx.lineWidth = 1;
      label(e.x, e.y, `T${e.id}`, "#ffe14d", 9, -8, 10);
    }
  }

  // drones
  for (const d0 of cur.d) {
    const d = drone(fr, d0.id), c = state.colors[d.id];
    const nb = fr.b.d.find((q) => q.id === d.id) || d;
    const heading = Math.atan2((nb.ty ?? d.ty) - d.ty, (nb.tx ?? d.tx) - d.tx) || 0;
    const naive = run.static.drones.find((q) => q.id === d.id)?.naive;
    const sel = state.selected === d.id;
    if (!d.alive) {
      const [x, y] = truth ? [d.tx, d.ty] : [d.gx, d.gy];
      if (x == null) continue;
      const [sx, sy] = W2S(x, y);
      ctx.strokeStyle = "#ff4d5e"; ctx.lineWidth = 2; ctx.beginPath();
      ctx.moveTo(sx - 6, sy - 6); ctx.lineTo(sx + 6, sy + 6); ctx.moveTo(sx + 6, sy - 6); ctx.lineTo(sx - 6, sy + 6); ctx.stroke(); ctx.lineWidth = 1;
      label(x, y, `D${d.id} LOST`, "#ff4d5e");
      continue;
    }
    if (truth) {
      if (L.uncert) circle(d.ex, d.ey, Math.max(2, 2 * d.sig), LEVEL[d.lvl].color + "aa", LEVEL[d.lvl].color + "14");
      const err = Math.hypot(d.ex - d.tx, d.ey - d.ty);
      if (err > 3) line(d.tx, d.ty, d.ex, d.ey, "#ff4d5e", 1.5, [4, 3]);
      if (L.truepos) droneGlyph(d.tx, d.ty, c, heading, false);
      droneGlyph(d.ex, d.ey, c, heading, true);
      let tag = `D${d.id}${d.lead && d.quorum ? " ★" : ""}${naive ? " naive" : ""}`;
      if (err > 10) tag += `  err ${err.toFixed(0)} m`;
      label(d.tx, d.ty, tag, sel ? "#ffffff" : c);
    } else {
      if (d.gx == null) continue;
      const stale = d.stale ?? 0;
      ctx.globalAlpha = stale > 5 ? 0.45 : 1;
      if (L.uncert) circle(d.gx, d.gy, Math.max(2, 2 * d.sig), LEVEL[d.lvl].color + "aa", LEVEL[d.lvl].color + "14");
      droneGlyph(d.gx, d.gy, c, heading, false);
      label(d.gx, d.gy, `D${d.id}${stale > 3 ? `  stale ${stale.toFixed(0)}s` : ""}`, sel ? "#ffffff" : c);
      ctx.globalAlpha = 1;
    }
    if (sel) circle(...(truth ? [d.tx, d.ty] : [d.gx, d.gy]), 30 / state.view.scale, "#ffffff", null, [2, 3]);
  }

  // HUD
  const alive = cur.d.filter((d) => d.alive).length;
  const linked = cur.d.filter((d) => d.alive && d.hops != null).length;
  const queued = cur.d.reduce((s, d) => s + (d.queued || 0), 0);
  const leader = cur.d.find((d) => d.lead && d.quorum);
  $("hud").innerHTML = `<b>${truth ? "TRUTH" : "GROUND PICTURE"}</b> · t=${t.toFixed(1)} s · drones ${alive}/${cur.d.length} · ` +
    `linked to ground ${linked}/${alive} · leader ${leader ? "D" + leader.id : "<span style='color:var(--warn)'>none (no quorum)</span>"}` +
    (queued ? ` · <span style="color:var(--warn)">${queued} msgs held (store-and-forward)</span>` : "");
}

// ------------------------------------------------------------------ side panels
function renderFleet() {
  if (!state.run || !state.run.frames.length) return;
  const fr = frameAt(state.t), cur = fr.a, truth = state.mode === "truth";
  $("err-h").textContent = truth ? "Err" : "Stale";
  const rows = cur.d.map((d0) => {
    const d = drone(fr, d0.id);
    const naive = state.run.static.drones.find((q) => q.id === d.id)?.naive;
    const lvl = LEVEL[d.lvl];
    const src = ["vio", "gnss", "mapmatch"].map((s) => `<span class="src ${d.src.includes(s) ? "on" : ""}">${{ vio: "VIO", gnss: "GNSS", mapmatch: "MAP" }[s]}</span>`).join("");
    const link = !d.alive ? `<span class="badge b-mute">—</span>` : d.hops == null
      ? `<span class="badge b-bad">NO LINK${d.queued ? " · " + d.queued + " held" : ""}</span>`
      : `<span class="badge b-ok">${d.hops} hop${d.hops > 1 ? "s" : ""}</span>`;
    const err = truth ? Math.hypot(d.ex - d.tx, d.ey - d.ty) : d.stale;
    const errTxt = err == null ? "—" : truth ? `${err.toFixed(1)} m` : `${err.toFixed(0)} s`;
    const errCls = truth ? (err > 10 ? "b-bad" : err > 4 ? "b-warn" : "b-ok") : (err > 5 ? "b-warn" : "b-ok");
    let secs = (truth ? d.sec : d.gsec).map((s) => "S" + s).join(" ") || "—";
    if (d.alive && (d.mode === "rtb" || d.mode === "investigate")) secs += ` <span class="badge b-warn mode-b">${d.mode.toUpperCase()}</span>`;
    return `<tr data-id="${d.id}" class="${d.alive ? "" : "dead"} ${state.selected === d.id ? "sel" : ""}">
      <td><span class="dot" style="background:${state.colors[d.id]}"></span>D${d.id}${d.lead && d.quorum ? " ★" : ""}${naive ? ` <span class="badge b-mute">naive</span>` : ""}${d.liar ? ` <span class="badge b-bad">LIAR</span>` : ""}${d.maint ? ` <span class="badge b-warn">SERVICE</span>` : ""}${d.sw ? ` <span class="sw">${escapeHtml(d.sw)}</span>` : ""}</td>
      <td>${d.alive ? `<span class="badge ${lvl.cls}">${lvl.name}</span>` : `<span class="badge b-bad">LOST</span>`}</td>
      <td>${d.alive ? src : ""}</td><td>${link}</td><td>${secs}</td>
      <td><span class="bat"><i style="width:${Math.round(d.bat * 100)}%"></i></span></td>
      <td><span class="badge ${errCls}">${errTxt}</span></td></tr>`;
  });
  $("fleet").innerHTML = rows.join("");
}

function renderEstimates() {
  if (!state.run || !state.run.frames.length) return;
  const cur = frameAt(state.t).a;
  const name = { "gnss.jammer": "GNSS jammer", "gnss.spoof_zone": "Spoofing zone", "uav.track": "Small UAV",
    "rf.emitter": "RF emitter" };
  const items = cur.est.map((e) => {
    let extra = "";
    if (state.mode === "truth") {
      let truthPts = [];
      if (e.kind === "gnss.jammer") truthPts = state.run.static.jammers.map((j) => [j.x, j.y]);
      if (e.kind === "gnss.spoof_zone") truthPts = state.run.static.spoofers.map((s) => [s.x, s.y]);
      if (e.kind === "uav.track") truthPts = cur.i;
      if (e.kind === "rf.emitter") truthPts = (state.run.static.emitters || []).filter((m) => m.start <= state.t).map((m) => [m.x, m.y]);
      if (truthPts.length) {
        const err = Math.min(...truthPts.map(([x, y]) => Math.hypot(x - e.x, y - e.y)));
        extra = ` · true err ${err.toFixed(0)} m`;
      }
    }
    const tag = e.kind === "uav.track" ? `T${e.id}` : e.kind === "rf.emitter" ? `E${e.id}` : `#${e.id}`;
    return `<div class="est"><span class="k">${name[e.kind] || e.kind} ${tag}</span><span class="v">(${e.x.toFixed(0)}, ${e.y.toFixed(0)}) ±${e.s.toFixed(0)} m${extra}</span></div>`;
  });
  $("estimates").innerHTML = items.join("") || `<div class="empty">Nothing fused yet.</div>`;
}

function renderEvents(force) {
  if (!state.run) return;
  const showInfo = $("f-info").checked;
  const evs = state.run.events.filter((e) => showInfo || e.sev !== "info");
  const pastCount = evs.filter((e) => e.t <= state.t).length + (state.live ? evs.length * 1000 : 0);
  if (!force && pastCount === state.eventsRendered) return;
  state.eventsRendered = pastCount;
  const ol = $("events");
  ol.innerHTML = evs.map((e, i) => `<li class="${e.sev} ${e.t <= state.t ? "past" : ""}" data-t="${e.t}" data-i="${i}">` +
    `<span class="t">${fmt(e.t)}</span><span>${escapeHtml(e.text)}</span></li>`).join("");
  const last = ol.querySelectorAll("li.past");
  if (last.length) last[last.length - 1].scrollIntoView({ block: "nearest" });
}

function drawMarks() {
  const c = $("marks"), r = c.getBoundingClientRect(), g = c.getContext("2d");
  const dpr = window.devicePixelRatio || 1;
  c.width = r.width * dpr; c.height = r.height * dpr; g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, r.width, r.height);
  if (!state.run) return;
  const dur = state.run.meta.duration;
  for (const e of state.run.events) {
    if (e.sev === "info") continue;
    g.fillStyle = e.sev === "critical" ? "#ff4d5e" : "#ffb020";
    g.fillRect(8 + (e.t / dur) * (r.width - 16), 2, 2, 7);
  }
}

// ------------------------------------------------------------------ UI
function buildLayerChips() {
  $("layers").innerHTML = LAYERS.map((l) => `<button class="chip ${l.on ? "on" : ""} ${l.truth ? "truth" : ""}" data-layer="${l.id}" title="${l.truth ? "Simulation truth: not available to a real operator" : ""}">${l.label}</button>`).join("");
}
function buildLegend() {
  $("legend").innerHTML = [
    ["#3ddc84", "NOMINAL nav", "ring"], ["#ffb020", "DEGRADED (no GNSS)", "ring"],
    ["#ff4d5e", "jammer (truth)", "dash"], ["#c77dff", "spoofer (truth)", "dash"],
    ["#ff8a3c", "jammer estimate", "ring"], ["#ffe14d", "UAV track", ""],
    ["#6fb2e8", "no map-matching", ""], ["#ffb020", "bearing", ""],
  ].map(([c, t, k]) => `<span class="${k}" style="--c:${c}">${t}</span>`).join("");
}
function updatePlayButton() { $("play").textContent = state.playing ? "❚❚" : "▶"; }
function setMode(m) {
  state.mode = m;
  $("mode-truth").classList.toggle("active", m === "truth");
  $("mode-ground").classList.toggle("active", m === "ground");
  document.querySelectorAll(".chip.truth").forEach((b) => { b.disabled = m !== "truth"; });
}
function bindUi() {
  $("play").onclick = () => {
    if (state.live) { state.follow = true; return; }
    state.playing = !state.playing; updatePlayButton();
  };
  $("speed").onchange = (e) => { state.speed = +e.target.value; };
  $("scrubber").oninput = (e) => {
    if (!state.run) return;
    state.t = (+e.target.value / 1000) * state.run.meta.duration;
    if (state.live) { const last = state.run.frames.at(-1); state.follow = last ? state.t >= last.t - 1 : true; }
    renderEvents(true);
  };
  $("mode-truth").onclick = () => setMode("truth");
  $("mode-ground").onclick = () => setMode("ground");
  $("f-info").onchange = () => renderEvents(true);
  $("layers").onclick = (e) => {
    const b = e.target.closest(".chip"); if (!b || b.disabled) return;
    state.layers[b.dataset.layer] = !state.layers[b.dataset.layer];
    b.classList.toggle("on", state.layers[b.dataset.layer]);
  };
  $("events").onclick = (e) => { const li = e.target.closest("li"); if (li) { state.t = +li.dataset.t; renderEvents(true); } };
  $("fleet").onclick = (e) => { const tr = e.target.closest("tr"); if (tr) { state.selected = state.selected === +tr.dataset.id ? null : +tr.dataset.id; renderControl(); } };
  $("file").onchange = async (e) => { const f = e.target.files[0]; if (f) { state.live = false; load(JSON.parse(await f.text())); } };
  $("login").onsubmit = async (e) => {
    e.preventDefault();
    const r = await api("api/login", { user: $("l-user").value, password: $("l-pass").value, code: $("l-code").value });
    $("l-code").value = "";
    if (!r.ok && r.data.reason === "code_required") { $("l-msg").textContent = r.data.error; $("l-msg").className = "msg err"; $("l-code").focus(); return; }
    $("l-pass").value = "";
    if (!r.ok) { $("l-msg").textContent = r.data.error || "login failed"; $("l-msg").className = "msg err"; return; }
    state.token = r.data.token; store.set("swarmnet-token", state.token); state.next = 0; state.run = null;
    poll();
  };
  $("cmds").onclick = async (e) => {
    const b = e.target.closest("button[data-cmd]");
    if (!b || state.selected == null) return;
    const cmd = b.dataset.cmd;
    if (cmd === "declare_lost" && !confirm(`Declare drone D${state.selected} lost? The swarm will stop counting it for quorum.`)) return;
    const r = await api("api/command", { command: cmd, target: state.selected });
    $("c-msg").textContent = r.ok ? `${cmd} sent to D${state.selected}` : `refused (${r.data.role || r.status})`;
    $("c-msg").className = r.ok ? "msg" : "msg err";
    poll();
  };
  $("pause").onclick = async () => { await api("api/pause", { paused: !state.paused }); poll(); };
  $("tasks").onclick = async (e) => {
    const b = e.target.closest("button[data-task]"); if (!b) return;
    const r = await api("api/task", { task_id: +b.dataset.task, approve: b.dataset.ok === "1" });
    $("c-msg").textContent = r.ok ? `task #${b.dataset.task} ${b.dataset.ok === "1" ? "approved" : "rejected"}` : "refused";
    poll();
  };
  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" && e.target.type !== "range") return;
    if (e.code === "Space") { e.preventDefault(); state.playing = !state.playing; updatePlayButton(); }
    if (e.key === "g") setMode(state.mode === "truth" ? "ground" : "truth");
  });
  window.addEventListener("resize", () => { resize(); drawMarks(); });

  // pan & zoom
  let drag = null;
  canvas.addEventListener("mousedown", (e) => { drag = { x: e.clientX, y: e.clientY, cx: state.view.cx, cy: state.view.cy }; canvas.classList.add("dragging"); });
  window.addEventListener("mouseup", () => { drag = null; canvas.classList.remove("dragging"); });
  window.addEventListener("mousemove", (e) => {
    if (drag) {
      state.view.cx = drag.cx - (e.clientX - drag.x) / state.view.scale;
      state.view.cy = drag.cy + (e.clientY - drag.y) / state.view.scale;
    }
    hover(e);
  });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    const [wx, wy] = S2W(e.clientX - r.left, e.clientY - r.top);
    state.view.scale *= Math.exp(-e.deltaY * 0.0015);
    const [nx, ny] = S2W(e.clientX - r.left, e.clientY - r.top);
    state.view.cx += wx - nx; state.view.cy += wy - ny;
  }, { passive: false });
  canvas.addEventListener("dblclick", () => state.run && fitView());
}

function hover(e) {
  const tip = $("tooltip");
  if (!state.run) { tip.hidden = true; return; }
  const r = canvas.getBoundingClientRect();
  const px = e.clientX - r.left, py = e.clientY - r.top;
  if (px < 0 || py < 0 || px > r.width || py > r.height) { tip.hidden = true; return; }
  const fr = frameAt(state.t), truth = state.mode === "truth";
  let best = null, bd = 14;
  for (const d0 of fr.a.d) {
    const d = drone(fr, d0.id);
    const [x, y] = truth ? [d.tx, d.ty] : [d.gx, d.gy];
    if (x == null) continue;
    const [sx, sy] = W2S(x, y);
    const dist = Math.hypot(sx - px, sy - py);
    if (dist < bd) { bd = dist; best = d; }
  }
  if (!best) { tip.hidden = true; return; }
  const d = best;
  const lines = [`Drone ${d.id}${d.alive ? "" : " — LOST"}`,
    `nav: ${LEVEL[d.lvl].name}  σ ${d.sig.toFixed(1)} m  [${d.src.join(", ")}]`,
    truth ? `true error: ${Math.hypot(d.ex - d.tx, d.ey - d.ty).toFixed(1)} m` : `last report: ${d.stale?.toFixed(1) ?? "—"} s ago`,
    `GNSS C/N0: ${d.cn0.toFixed(1)} dB-Hz${d.spoof > 0 ? `  (spoof offset ${d.spoof.toFixed(0)} m, truth)` : ""}`,
    `link: ${d.hops == null ? "none" : d.hops + " hop(s)"}${d.queued ? `, ${d.queued} msgs held` : ""}`,
    `sectors: ${(truth ? d.sec : d.gsec).join(", ") || "—"}  progress ${(d.prog * 100).toFixed(0)}%`,
    `battery: ${(d.bat * 100).toFixed(0)}%   mode: ${d.mode || "—"}`];
  tip.textContent = lines.join("\n");
  tip.hidden = false;
  tip.style.left = Math.min(px + 16, r.width - 280) + "px";
  tip.style.top = Math.min(py + 16, r.height - 150) + "px";
}

const fmt = (t) => `${String(Math.floor(t / 60)).padStart(2, "0")}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
const escapeHtml = (s) => s.replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

let lastPanel = 0;
function tick(ts) {
  if (state.lastTs == null) state.lastTs = ts;
  const dt = Math.min(0.1, (ts - state.lastTs) / 1000);
  state.lastTs = ts;
  if (state.run && state.playing && !state.live) {
    state.t = Math.min(state.run.meta.duration, state.t + dt * state.speed);
    if (state.t >= state.run.meta.duration) { state.playing = false; updatePlayButton(); }
  }
  if (state.run && state.run.frames.length) {
    $("scrubber").value = Math.round((state.t / state.run.meta.duration) * 1000);
    $("clock").textContent = `${fmt(state.t)} / ${fmt(state.run.meta.duration)}`;
    if (ts - lastPanel > 150) { lastPanel = ts; renderFleet(); renderEstimates(); renderEvents(false); }
  }
  draw();
  requestAnimationFrame(tick);
}

resize();
boot();
