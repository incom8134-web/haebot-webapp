"use strict";
/*
 * HAEBOT Robot setup - browser side.
 *
 * Makes a new robot usable without typing serial numbers. Parts (right arm, left arm, wheels, leader arms):
 * press Set up, plug the motor cables in one at a time, each new motor gets its number; skip what is not
 * there yet and add it later. Then the three cameras, the lidar (with its on / off switch) and the arm
 * calibration. A board or camera plugged in without a name shows up at the top ("New board found"): one
 * click names it (plug in and click, setup_logic.found). The server does the work (robot_server/setup.py); this page shows its "setup" values and
 * sends {t: "setup", cmd}. Locked until this page has control (same sign-in as Training).
 */
const $ = (id) => document.getElementById(id);
const esc = (s) => Kiro.esc(s);

const st = { open: false, server: null, robot: null, studio: null, at: 0, rtt: null, seenT: null, snapT: {}, pick: null, later: new Set() };
try { st.leaders = localStorage.getItem("kiro-setup-leaders") === "1"; } catch (e) { st.leaders = false; }
const isOperator = () => !!st.server && st.server.you.role === "operator";
const isEngineer = () => !!st.server && !!st.server.you.engineer;
const S = () => (st.studio && st.studio.setup) || null;
const scan = () => (S() && S().scan) || null;
const serverNow = () => (st.studio ? st.studio.now + (performance.now() - st.at) / 1000 : Date.now() / 1000);

const ARM_ROLES = ["right_follower", "left_follower", "right_leader", "left_leader"];
const WHEEL_POS = ["fl", "fr", "rl", "rr"];
const CAM_SLOTS = ["main", "cam_right_wrist", "cam_left_wrist"];
const roleName = (r) => t("su.role." + r);
const posName = (p) => t("su.pos." + p);

// ---------------------------------------------------------------- connection
let link = null;
function send(obj) { if (link) link.send(obj); }
function connect() {
  link = Kiro.connect({
    name: () => Kiro.deviceName(),
    onOpen() { st.open = true; renderAll(); },
    onClose() { st.open = false; st.robot = null; st.server = null; st.rtt = null; relock(); renderAll(); },
    onMessage(m) {
      if (m.t === "state") {
        const was = isEngineer();
        st.server = m;
        if (was && !isEngineer()) relock();
        renderTop(); renderLock();
        if (isEngineer() && S()) renderLidarDev();         // the obstacle stop switch follows the server
      } else if (m.t === "robot") {
        const fix = m.board_fix, prev = st.robot;   // a hung servo board was re-plugged (board_fix.py): say it once
        st.robot = m; renderTop(); if (isEngineer() && S()) renderLidarDev();
        if (fix && prev && (prev.board_fix || {}).t !== fix.t) toast(Kiro.boardText(fix.code, fix.role), fix.code !== "RESTARTED");
      }
      else if (m.t === "studio") {
        if (!isEngineer()) return;
        const first = !st.studio;
        st.studio = m; st.at = performance.now();
        const s = S();
        if (first) {
          st.seenT = s && s.last ? s.last.t : 0;
          if (s && !s.scan && !s.busy) send({ t: "setup", cmd: "scan" });   // the first visit scans by itself
        }
        announce();
        renderSetup();
      } else if (m.t === "pong") { st.rtt = performance.now() - m.ts; Kiro.renderLink(st.open, st.rtt); }
      else if (m.t === "note") onNote(m);
    },
  });
}

function relock() {
  st.studio = null;
  for (const id of ["su-found", "su-cfg", "su-part-list", "su-cam-list", "su-pick", "su-calib-list", "su-lidar-dev"]) {
    const el = $(id); el.innerHTML = ""; delete el.dataset.html;
  }
}

// ---------------------------------------------------------------- notes
let toastTimer = null;
function toast(text, isError) {
  if (!text) return;
  const n = $("toast");
  n.textContent = text; n.hidden = false;
  n.className = "toast" + (isError ? " err" : "");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { n.hidden = true; }, 5000);
}
const errText = (code) => (STRINGS.en["su.e." + code] ? t("su.e." + code) : Kiro.serverText(code));
function onNote(m) {
  const text = Kiro.serverText(m.msg);
  if (m.about === "take" || m.about === "engineer") {
    if (!m.ok) { $("lock-hint").textContent = text; $("lock-hint").className = "small note err"; }
    return;
  }
  if (m.about === "setup") {
    if (!m.ok && !S()) toast(errText(m.msg), true);   // refused before it ran (E-STOP, confirmation): no "last" comes
    else if (!m.ok && /^(E-STOP|Confirmation|Take control|Unlock)/.test(m.msg || "")) toast(text, true);
    return;
  }
  if (m.about === "lidar_setup" && !m.ok) toast(text, true);
  else if (!m.ok && m.about !== "confirm") toast(text, true);
  else if (m.about === "confirm") toast(text, true);
}

/* A setup command finished (the server's "last"): say what happened, once. */
function announce() {
  const L = S() && S().last;
  if (!L || L.t === st.seenT) return;
  st.seenT = L.t;
  if (!L.ok) { toast(errText(L.msg), true); return; }
  const d = L.data || {};
  const say = {
    register: () => t("su.n.named", { role: d.role.endsWith("leader") ? t(CHOICE[d.role]) : roleName(d.role) }),   // "Grey leader named"
    spin: () => t("su.n.spin", { id: d.id }),
    jog: () => t("su.n.jog"),
    forget: () => t("su.n.forget", { n: (d.removed || []).length }),
    calibrate: () => t("su.n.calib"),
  }[L.cmd];
  if (say) toast(say());
}

// --------------------------------------------------------------- top bar
function renderTop() {
  const s = st.server, me = isOperator();
  applyStrings();
  document.title = t("title.setup");
  for (const b of document.querySelectorAll(".lang button")) b.classList.toggle("on", b.dataset.lang === LANG);
  Kiro.renderLink(st.open, st.rtt);
  $("backend").textContent = s ? t(s.backend === "ros" ? "be.ros" : "be.mock") : "...";
  Kiro.renderBattery(st.robot && st.robot.battery);
  const op = $("opstat");
  op.textContent = !s || !s.operator ? t("op.none") : me ? t("op.you") : t("op.other", { name: s.operator.name });
  op.className = me ? "accent" : "";
  const stopped = !!s && s.estop;
  $("estop").classList.toggle("on", stopped);
  $("estop-label").textContent = stopped ? t("estop.stopped") : t("estop");
  $("estop").setAttribute("aria-pressed", stopped ? "true" : "false");
  $("estop-release").hidden = !(stopped && me);
  const banner = $("banner");
  if (!st.open) { banner.hidden = false; banner.className = "banner"; banner.textContent = t("banner.offline"); }
  else if (stopped) {
    banner.hidden = false; banner.className = "banner stop";
    banner.textContent = t("banner.estop", { by: s.estop_by ? t("banner.estop.by", { name: s.estop_by }) : "" }) +
      t(me ? "banner.estop.op" : "banner.estop.viewer");
  } else banner.hidden = true;
  $("ver").textContent = s ? `HAEBOT Robot v${s.version} · ${t("su.name")}` : "";
}

Kiro.bindEstop($("estop"), $("estop-release"), send, () => !!(st.server && st.server.estop), isOperator);
Kiro.bindKeys(send);
for (const b of document.querySelectorAll(".lang button")) b.addEventListener("click", () => { setLang(b.dataset.lang); renderAll(); });
$("theme-btn").addEventListener("click", () => toggleTheme());
window.addEventListener("kiro-theme", () => themeIcon($("theme-btn")));
themeIcon($("theme-btn"));

// ------------------------------------------------------------------ lock
function renderLock() {
  const s = st.server, en = isEngineer(), me = isOperator();
  $("lock").hidden = en || !st.open;
  $("setup").hidden = !en;
  if (en) return;
  const other = s && s.operator && !me;
  $("lock-other").hidden = !other;
  if (other) $("lock-other").textContent = t("studio.other", { name: s.operator.name });
  $("unlock-btn").disabled = !s;
}
$("unlock").addEventListener("submit", (e) => {
  e.preventDefault();
  const s = st.server;
  if (!s) return;
  $("lock-hint").className = "small mute"; $("lock-hint").textContent = "";
  if (!isOperator()) {
    let force = false;
    if (s.operator) {
      force = confirm(t("takeover", { name: s.operator.name }));
      if (!force) return;
    }
    send({ t: "take", force });
  } else send({ t: "engineer" });
});
$("lock-btn").addEventListener("click", () => send({ t: "engineer", lock: true }));

// --------------------------------------------------------------- actions
const MOVES = ["spin", "jog", "calibrate"], WRITES = ["forget"];
function act(cmd, extra, ask) {
  const msg = Object.assign({ t: "setup", cmd }, extra || {});
  if (ask && !confirm(ask)) return;
  if (MOVES.includes(cmd)) Kiro.confirmSend(send, "setup:move", msg);
  else if (WRITES.includes(cmd)) Kiro.confirmSend(send, "setup:write", msg);
  else send(msg);
}
$("su-scan").addEventListener("click", () => act("scan"));
$("su-forget").addEventListener("click", () => {
  const sc = scan();
  const gone = sc ? Object.entries(sc.roles).filter(([, v]) => v.registered && v.state === "off").map(([k]) => roleName(k)) : [];
  if (!gone.length) { toast(t("su.n.forget", { n: 0 })); return; }
  act("forget", {}, t("su.ask.forget", { list: gone.join(", ") }));
});
$("su-leaders").addEventListener("click", () => {
  st.leaders = !st.leaders;
  try { localStorage.setItem("kiro-setup-leaders", st.leaders ? "1" : "0"); } catch (e) { /* ignore */ }
  renderSetup();
});
$("setup").addEventListener("click", (e) => {
  const b = e.target.closest("[data-act]");
  if (!b || b.disabled) return;
  const d = b.dataset;
  if (d.act === "cfg") act("cfg_start", { role: d.role });
  else if (d.act === "cfg_fresh") act("cfg_start", { role: d.role, fresh: true }, t("su.ask.fresh"));
  else if (["cfg_skip", "cfg_finish", "cfg_close"].includes(d.act)) send({ t: "setup", cmd: d.act });
  else if (d.act === "jog") act("jog", { role: d.role }, t("su.ask.jog", { role: roleName(d.role) }));
  else if (d.act === "spin") act("spin", { pos: d.pos }, t("su.ask.spin", { pos: posName(d.pos) }));
  else if (d.act === "pick") { st.pick = d.role; renderCams(); }
  else if (d.act === "pick_close") { st.pick = null; renderCams(); }
  else if (d.act === "register") { st.pick = null; act("register", { role: d.role, dev: d.dev }); }
  else if (d.act === "calibrate") act("calibrate", { role: d.role }, t("su.ask.calib", { role: roleName(d.role) }));
  else if (d.act === "snap") { st.snapT[d.dev] = Date.now(); delete $("su-cam-list").dataset.html; renderCams(); renderFound(); }
  else if (d.act === "later") { st.later.add(d.dev); renderFound(); }
});
$("su-cal-next").addEventListener("click", () => send({ t: "setup", cmd: "calib_next" }));
$("su-cal-stop").addEventListener("click", () => send({ t: "setup", cmd: "calib_stop" }));
$("su-obst").addEventListener("change", () => {
  const on = $("su-obst").checked;
  if (!on && !confirm(t("su.l.ask"))) { $("su-obst").checked = true; return; }
  send({ t: "guard", on });
});

// ---------------------------------------------------------------- render
function put(id, html) {
  const el = $(id), key = html + LANG;
  if (el.dataset.html !== key) { el.innerHTML = html; el.dataset.html = key; }
}
const cfgOn = () => !!(S() && S().cfg);
const blocked = () => !S() || !!S().busy || cfgOn() || !!(st.server && st.server.estop);
const dis = (extra) => (blocked() || extra ? " disabled" : "");
function chip(id, ok, text) {
  const el = $(id);
  el.textContent = text;
  el.dataset.st = ok ? "ok" : "warn";
}
const boards = () => (scan() && scan().boards) || [];
const roleState = (r) => ((scan() && scan().roles[r]) || {}).state || "none";
const boardOf = (role) => boards().find((b) => b.role === role);
const kindOf = (role) => (role === "base" ? "wheels" : "arm");
const targets = (role) => S().targets[kindOf(role)];
const motorName = (role, id) => (role === "base" ? posName(WHEEL_POS[targets(role).indexOf(id)]) : t("su.j." + id));
/* What a part has now: its named board's motors (a parked motor 1 counts as 1). */
function part(role) {
  const b = boardOf(role), named = roleState(role) === "ok" && !!b;
  const ids = b ? new Set(b.ids.map((i) => (i === 21 ? 1 : i))) : new Set();
  const want = targets(role), have = want.filter((i) => ids.has(i));
  return { b, named, have, want, done: named && have.length === want.length };
}

function renderParts() {
  const roles = ["right_follower", "left_follower", "base"].concat(st.leaders ? ["right_leader", "left_leader"] : []);
  const html = !scan() ? `<p class="small mute">${esc(t("su.scanning"))}</p>` : roles.map((r) => {
    const p = part(r);
    const status = p.done ? t("su.part.ready") : p.named ? t("su.part.of", { n: p.have.length, of: p.want.length }) : t("su.part.none");
    const dots = r === "base"
      ? `<div class="su-mini">${WHEEL_POS.map((w) => {
          const id = S().wheels[w], has = p.have.includes(id);
          return `<button type="button" class="${has ? "on" : ""}" data-act="spin" data-pos="${w}" title="${esc(t("su.part.spin", { pos: posName(w) }))}"${dis(!p.named || !has)}>
            <small>${esc(posName(w))}</small><b>${id}</b></button>`;
        }).join("")}</div>`
      : `<div class="su-motors">${[1, 2, 3, 4, 5, 6].map((i) => `<span class="${p.have.includes(i) ? "on" : ""}" title="${esc(t("su.j." + i))}">${i}</span>`).join("")}</div>`;
    const main = p.done ? "" : `<button class="btn primary" type="button" data-act="cfg" data-role="${r}"${dis()}><i class="ri-plug-line"></i><span>${esc(t(p.named ? "su.part.add" : "su.part.setup"))}</span></button>`;
    const test = r !== "base" && r.endsWith("follower") && p.named
      ? `<button class="btn" type="button" data-act="jog" data-role="${r}"${dis()}><i class="ri-play-line"></i><span>${esc(t("su.test"))}</span></button>` : "";
    const again = p.named ? `<button class="linkbtn" type="button" data-act="cfg_fresh" data-role="${r}"${dis()}>${esc(t("su.part.again"))}</button>` : "";
    const jog = S().jog[r];
    const jogHtml = jog ? `<div class="su-jog">${jog.map((j) => `<span class="chip ${j.ok ? "pass" : "fail"}" title="${esc(t("su.j." + j.id))}">${j.id} ${j.ok ? "✓" : j.skip ? "–" : `${j.up}° / ${j.down}°`}</span>`).join("")}</div>` : "";
    return `<div class="su-part${p.done ? " done" : ""}">
      <div class="row"><b>${esc(roleName(r))}</b><span class="grow"></span><span class="chip${p.done ? " pass" : p.named ? " fail" : ""}">${esc(status)}</span></div>
      ${dots}${jogHtml}
      <div class="row">${main}${test}<span class="grow"></span>${again}</div></div>`;
  }).join("");
  put("su-part-list", html);
  $("su-part-list").hidden = cfgOn();
  $("su-leaders").hidden = cfgOn();
  $("su-leaders").textContent = t(st.leaders ? "su.leader.hide" : "su.leader.add");
  const ready = ["right_follower", "left_follower", "base"].filter((r) => scan() && part(r).done).length;
  chip("su-parts-st", ready === 3, ready === 3 ? t("su.st.ok") : t("su.st.of", { n: ready, of: 3 }));
}

/* Plug in and click: every board or camera that is plugged in and has no working name yet, with its
   choices. One click names it (the server's "register": the old registration program, no password).
   A board that sends back every byte is shown as faulty, never as a new arm (setup_tool.py refuses it). */
const CHOICE = { right_leader: "su.f.right_leader", left_leader: "su.f.left_leader", right_follower: "su.role.right_follower",
  left_follower: "su.role.left_follower", base: "su.role.base", cam_right_wrist: "su.f.right_hand", cam_left_wrist: "su.f.left_hand" };
function renderFound() {
  const items = (S().found || []).filter((f) => !st.later.has(f.dev));
  const later = (f) => `<button class="linkbtn" type="button" data-act="later" data-dev="${esc(f.dev)}">${esc(t("su.c.later"))}</button>`;
  const html = items.map((f) => {
    if (f.what === "faulty" || f.what === "check") {
      const text = f.what === "faulty" ? t("su.b.echo", { port: f.port })
        : t(["empty", "error"].includes(f.code) ? "su.f.check." + f.code : "su.f.check.setup", { port: f.port });
      return `<div class="su-new attn"><span class="su-new-i" aria-hidden="true"><i class="ri-error-warning-line"></i></span>
        <div class="grow"><b>${esc(t(f.what === "faulty" ? "su.f.faulty" : "su.f.board"))}</b><span class="small">${esc(text)}</span></div>${later(f)}</div>`;
    }
    const cam = f.what === "camera";
    const btns = f.roles.map((r) => {
      const taken = f.taken.includes(r);
      return `<button class="btn${f.named === r ? " primary" : ""}" type="button" data-act="register" data-role="${r}" data-dev="${esc(f.dev)}"${taken ? ` title="${esc(t("su.f.taken"))}"` : ""}${dis(taken)}>${esc(t(CHOICE[r]))}</button>`;
    }).join("");
    const motors = cam ? "" : f.roles.includes("base") ? f.ids.join(" ")
      : `<span class="su-motors">${[1, 2, 3, 4, 5, 6].map((i) => `<span class="${f.ids.includes(i) ? "on" : ""}" title="${esc(t("su.j." + i))}">${i}</span>`).join("")}</span>`;
    const pic = cam ? `<div class="su-new-pic">${camPic(f.dev)}<button class="iconbtn" type="button" data-act="snap" data-dev="${esc(f.dev)}" title="${esc(t("su.c.refresh"))}" aria-label="${esc(t("su.c.refresh"))}"><i class="ri-refresh-line"></i></button></div>`
      : `<span class="su-new-i" aria-hidden="true"><i class="ri-plug-line"></i></span>`;
    const ask = f.named ? t("su.f.pending", { role: t(CHOICE[f.named] || "su.role." + f.named) }) : t(cam ? "su.f.which.camera" : "su.f.which.board");
    return `<div class="su-new">${pic}<div class="grow">
      <div class="row"><b>${esc(t(cam ? "su.f.camera" : "su.f.board"))}</b><span class="small mute">${esc(t("su.b.port", { port: f.port }))}</span>${motors}</div>
      <span class="small">${esc(ask)}</span>
      <div class="su-new-acts">${btns}<span class="grow"></span>${later(f)}</div></div></div>`;
  }).join("");
  $("su-found").hidden = !html;
  put("su-found", html ? `<div class="row head"><h3><i class="ri-plug-line"></i><span>${esc(t("su.f.title"))}</span></h3></div>${html}` : "");
}

/* The plug-in session: one big instruction at a time. */
function renderCfg() {
  const c = S().cfg;
  $("su-cfg").hidden = !c;
  if (!c) { put("su-cfg", ""); return; }
  const r = c.role, wheels = c.kind === "wheels";
  let big = "", small = "", buttons = "";
  const finish = `<button class="btn" type="button" data-act="cfg_finish">${esc(t("su.cfg.finish"))}</button>`;
  if (c.phase === "board") {
    big = t(wheels ? "su.cfg.board.wheels" : "su.cfg.board.arm");
    buttons = finish;
  } else if (c.phase === "unplug") {
    big = t("su.cfg.unplug");
    buttons = finish;
  } else if (c.phase === "motors" && c.current != null) {
    big = t("su.cfg.plug", { part: motorName(r, c.current) });
    small = t("su.cfg.becomes", { id: c.current });
    buttons = `<button class="btn" type="button" data-act="cfg_skip">${esc(t("su.cfg.skip"))}</button>${finish}`;
  } else if (c.phase === "motors" || c.phase === "saving") {
    big = t("su.cfg.saving");
  } else if (c.phase === "done") {
    const got = c.order.filter((i) => ["have", "set"].includes(c.items[i])).length;
    big = t("su.cfg.done", { n: got, of: c.order.length });
    small = got < c.order.length ? t("su.cfg.later") : "";
    buttons = `<button class="btn primary" type="button" data-act="cfg_close">${esc(t("su.cfg.close"))}</button>`;
  } else if (c.phase === "error") {
    big = errText(c.msg);
    buttons = `<button class="btn primary" type="button" data-act="cfg_close">${esc(t("su.cfg.close"))}</button>`;
  }
  const live = ["board", "unplug", "motors"].includes(c.phase) && c.current != null || c.phase === "board" || c.phase === "unplug";
  const steps = c.order.map((i) => {
    const s = c.items[String(i)];
    const icon = s === "have" || s === "set" ? "ri-check-line" : s === "skip" ? "ri-subtract-line" : s === "wait" ? "ri-plug-line" : "";
    return `<li class="${s}"><b>${i}</b><span>${esc(motorName(r, i))}</span><i class="${icon}"></i></li>`;
  }).join("");
  put("su-cfg", `<div class="row"><b class="su-cfg-t">${esc(roleName(r))}</b><span class="grow"></span></div>
    <div class="su-prompt${live ? " live" : ""}">${live ? '<span class="su-pulse" aria-hidden="true"></span>' : ""}<div>
      <p class="big">${esc(big)}</p>${small ? `<p class="small mute">${esc(small)}</p>` : ""}
      ${c.warn ? `<p class="small warn">${esc(t("su.cfg.w." + c.warn))}</p>` : ""}</div></div>
    ${c.phase === "board" ? "" : `<ol class="su-steps">${steps}</ol>`}
    <div class="stepfoot">${buttons}</div>`);
}

function camPic(dev) {
  if (S().mock || !dev) return `<div class="su-snap empty"><i class="ri-image-line"></i></div>`;
  const v = dev.replace("/dev/", ""), ts = st.snapT[dev] || Math.round(((scan() && scan().t) || 0) * 1000);
  return `<img class="su-snap" alt="" loading="lazy" src="/api/setup/snap/${esc(v)}.jpg?ts=${ts}" onerror="this.classList.add('empty')">`;
}
function renderCams() {
  const sc = scan(), cams = (sc && sc.cameras) || [];
  const html = !sc ? "" : CAM_SLOTS.map((slot) => {
    if (slot === "main") {
      const top = cams.find((c) => c.top);
      return `<div class="su-tile cam">${camPic(top && top.dev)}
        <div class="row"><b>${esc(t("su.c.main"))}</b><span class="grow"></span>${top ? `<span class="chip pass">${esc(t("su.c.auto"))}</span>` : ""}</div>
        <p class="small ${top ? "mute" : "warn"}">${esc(top ? top.product : t("su.c.nomain"))}</p></div>`;
    }
    const cam = cams.find((c) => c.role === slot), ok = roleState(slot) === "ok" && cam;
    return `<div class="su-tile cam${st.pick === slot ? " picking" : ""}">${camPic(ok ? cam.dev : null)}
      <div class="row"><b>${esc(t(slot === "cam_right_wrist" ? "su.c.right" : "su.c.left"))}</b><span class="grow"></span>
        ${ok ? `<button class="iconbtn" type="button" data-act="snap" data-dev="${esc(cam.dev)}" title="${esc(t("su.c.refresh"))}" aria-label="${esc(t("su.c.refresh"))}"><i class="ri-refresh-line"></i></button>` : ""}</div>
      <div class="row"><span class="small mute grow">${esc(ok ? cam.product : t("su.c.notset"))}</span>
        <button class="btn" type="button" data-act="pick" data-role="${slot}"${dis()}>${esc(t(ok ? "su.c.change" : "su.c.choose"))}</button></div></div>`;
  }).join("");
  put("su-cam-list", html);
  const others = cams.filter((c) => !c.top);
  $("su-pick").hidden = !st.pick;
  put("su-pick", !st.pick ? "" : `<div class="row"><b>${esc(t("su.c.pick", { slot: t(st.pick === "cam_right_wrist" ? "su.c.right" : "su.c.left") }))}</b>
      <span class="grow"></span><button class="btn" type="button" data-act="pick_close">${esc(t("su.c.later"))}</button></div>
    <div class="su-grid cams">${others.length ? others.map((c) => `<button type="button" class="su-pickcam" data-act="register" data-role="${st.pick}" data-dev="${esc(c.dev)}"${dis()}>
      ${camPic(c.dev)}<span class="small">${esc(c.role ? t(c.role === "cam_right_wrist" ? "su.c.right" : "su.c.left") : c.product)} · ${esc(t("su.b.port", { port: c.port }))}</span></button>`).join("")
      : `<p class="small mute">${esc(t("su.c.none"))}</p>`}</div>`);
  const ok = ["cam_right_wrist", "cam_left_wrist"].filter((r) => roleState(r) === "ok").length + (cams.some((c) => c.top) ? 1 : 0);
  chip("su-cams-st", ok === 3, ok === 3 ? t("su.st.ok") : t("su.st.of", { n: ok, of: 3 }));
}

function renderLidarDev() {
  const sc = scan(), L = (sc && sc.lidars) || [];
  const html = !sc ? "" : !L.length ? `<p class="small warn">${esc(t("su.l.none"))}</p>` : L.map((d) =>
    `<div class="su-item"><i class="su-dot ${d.role === "lidar" ? "ok" : "warn"}"></i>
      <div class="grow"><b>${esc(t("su.role.lidar"))}</b><span class="small mute">${esc(d.product)} · ${esc(t("su.b.port", { port: d.port }))}</span></div>
      ${d.role === "lidar" ? `<span class="chip pass">${esc(t("su.named"))}</span>` : `<button class="btn primary" type="button" data-act="register" data-role="lidar" data-dev="${esc(d.dev)}"${dis()}>${esc(t("su.name.it"))}</button>`}
    </div>`).join("");
  put("su-lidar-dev", html);
  const s = st.server, rob = st.robot || {};
  const on = !!(s && s.guard && s.guard.on) && (!s || s.backend !== "ros" || rob.obstacle_stop !== false);
  $("su-obst").checked = on;
  $("su-obst").disabled = !isOperator();
  $("su-obst-l").textContent = t(on ? "su.l.onshort" : "su.l.offshort");
  $("su-obst-t").textContent = t(on ? "su.l.on" : "su.l.off");
  $("su-obst-t").className = "small " + (on ? "mute" : "warn");
}

/* A calibration file counts only if it was made on or after the day this arm was named:
   an older file belongs to the arm that had this name before (the old robot). */
function fresh(r) {
  const f = S().calib.files[r], since = ((scan() && scan().roles[r]) || {}).since;
  if (!f) return null;
  if (!since) return f;
  const day = new Date(f.t * 1000);
  const stamp = `${day.getFullYear()}-${String(day.getMonth() + 1).padStart(2, "0")}-${String(day.getDate()).padStart(2, "0")}`;
  return stamp >= since ? f : null;
}

function renderCalib() {
  const s = S(), c = s.calib;
  const roles = ARM_ROLES.filter((r) => r.endsWith("follower") || roleState(r) === "ok");
  const html = roles.map((r) => {
    const p = part(r), f = fresh(r), six = p.have.length === 6;
    const old = c.files[r] && !f;
    const when = !p.named ? t("su.cal.namefirst") : !six ? t("su.cal.six") : f ? t("su.cal.done", { date: new Date(f.t * 1000).toLocaleDateString() })
      : old ? t("su.cal.old") : t("su.cal.never");
    return `<div class="su-item"><i class="su-dot ${f && p.named ? "ok" : p.named && six ? "warn" : ""}"></i>
      <div class="grow"><b>${esc(roleName(r))}</b><span class="small mute">${esc(when)}</span></div>
      <button class="btn" type="button" data-act="calibrate" data-role="${r}"${dis(!p.named || !six || c.running)}><i class="ri-ruler-2-line"></i><span>${esc(t(f ? "su.cal.again" : "su.cal.start"))}</span></button></div>`;
  }).join("");
  put("su-calib-list", html);
  const run = c.running && c.role;
  $("su-calrun").hidden = !run;
  if (run) {
    const two = (c.lines || []).some((l) => /entire range|Recording positions/i.test(l));
    for (const li of $("su-calrun").querySelectorAll("li")) li.className = li.dataset.c === (two ? "2" : "1") ? "on" : two && li.dataset.c === "1" ? "done" : "";
    $("su-cal-next-t").textContent = t(two ? "su.cal.save" : "su.cal.ready");
    $("su-cal-out").textContent = (c.lines || []).slice(-6).join("\n");
  }
  const done = ["right_follower", "left_follower"].filter((r) => fresh(r) && part(r).named).length;
  chip("su-calib-st", done === 2, done === 2 ? t("su.st.ok") : t("su.st.of", { n: done, of: 2 }));
}

function renderNav() {
  const ids = { parts: "su-parts-st", cams: "su-cams-st", lidar: "ls-st", calib: "su-calib-st" };
  for (const a of $("su-nav").querySelectorAll("a")) a.dataset.st = $(ids[a.dataset.k]).dataset.st || "";
}

function renderSetup() {
  if (!isEngineer() || !S()) return;
  renderFound(); renderCfg(); renderParts(); renderCams(); renderLidarDev(); renderLidar(); renderCalib(); renderNav();
  $("su-scan").disabled = blocked();
  $("su-forget").disabled = blocked();
}
function renderAll() { renderTop(); renderLock(); renderSetup(); }

// ------------------------------------------------------------- lidar setup
// Two snapshots (clear, box in front) -> front angle + the robot's own parts -> lidar.env, obstacle stop on.
const lsSend = (cmd) => send({ t: "lidar_setup", cmd });
$("ls-start").addEventListener("click", () => lsSend("start"));
$("ls-cancel").addEventListener("click", () => lsSend("cancel"));
$("ls-clear").addEventListener("click", () => lsSend("clear"));
$("ls-box").addEventListener("click", () => lsSend("box"));
$("ls-apply").addEventListener("click", () => lsSend("apply"));

function lsMap(res) {
  // Robot frame seen from above: front up. Amber wedges = directions where the lidar sees the robot itself.
  const R = 50, toXY = (deg, r) => [-Math.sin(deg * Math.PI / 180) * r, -Math.cos(deg * Math.PI / 180) * r];
  let g = `<circle cx="0" cy="0" r="${R}" class="ring"/><circle cx="0" cy="0" r="${R / 2}" class="ring"/>`;
  for (const [a, m] of (res && res.mask) || []) {
    const r = Math.min(R, 8 + m * 90);
    const [x1, y1] = toXY(a, r), [x2, y2] = toXY(a + 5, r);
    g += `<path d="M0 0L${x1.toFixed(1)} ${y1.toFixed(1)}A${r.toFixed(1)} ${r.toFixed(1)} 0 0 0 ${x2.toFixed(1)} ${y2.toFixed(1)}Z" class="self"/>`;
  }
  g += `<rect x="-9" y="-11" width="18" height="22" rx="3" class="body"/><path d="M0 -${R + 4}L-4 -${R - 3}L4 -${R - 3}Z" class="front"/>`;
  return g;
}

function renderLidar() {
  const s = st.studio, L = s && s.lidar_setup;
  if (!L) return;
  const step = L.step, busy = !!L.busy;
  $("ls-st").textContent = t(L.stop_on ? "ls.on" : "ls.off");
  $("ls-st").dataset.st = L.stop_on ? "ok" : "warn";
  const scans = !L.plugged ? t("ls.v.unplugged") : L.scan_age == null ? t("ls.v.none")
    : L.scan_age < 2 ? t("ls.v.live") : t("ls.v.age", { s: Math.round(L.scan_age) });
  const rows = [["ls.k.stop", t(L.stop_on ? "ls.v.on" : "ls.v.off")],
    ["ls.k.front", L.yaw_deg == null ? t("ls.v.nofront") : t("ls.v.front", { deg: -L.yaw_deg })],
    ["ls.k.mask", L.mask_bins ? t("ls.v.mask", { k: L.mask_bins }) : t("ls.v.nomask")],
    ["ls.k.scans", scans]];
  put("ls-now", rows.map(([k, v]) => `<tr><th>${esc(t(k))}</th><td>${esc(v)}</td></tr>`).join(""));
  const map = lsMap(L.result || L);  // the new measurement, else what lidar.env holds now
  if ($("ls-map").dataset.html !== map) { $("ls-map").innerHTML = map; $("ls-map").dataset.html = map; }

  const order = ["clear", "box", "result"], at = order.indexOf(step);
  for (const li of $("ls-steps").children) {
    const i = order.indexOf(li.dataset.s);
    li.className = at < 0 ? "todo" : i === at ? "on" : i < at ? "done" : "todo";
  }
  $("ls-steps").hidden = at < 0;
  $("ls-clear").disabled = busy || step !== "clear";
  $("ls-box").disabled = busy || step !== "box";
  $("ls-apply").disabled = busy || step !== "result";
  $("ls-start-t").textContent = t(at < 0 ? "ls.start" : "ls.again");
  $("ls-start").disabled = busy;
  $("ls-cancel").hidden = at < 0;
  $("ls-busy").hidden = !busy;

  const r = L.result;
  $("ls-res").textContent = r ? t("ls.res", { deg: -r.yaw_deg, cm: Math.round(r.box.dist * 100), n: r.box.points, k: r.mask.length }) : "";
  const warns = (r && r.warnings) || [];
  put("ls-warn", warns.map((w) => `<p class="small note err">${esc(t(w.key, { lo: w.deg ? w.deg[0] : "", hi: w.deg ? w.deg[1] : "", cm: w.cm ?? "", pct: w.pct ?? "" }))}</p>`).join(""));

  const e = L.error;
  let msg = e ? (STRINGS.en[e.key] ? t(e.key, e) : e.msg) : "";
  let cls = "small note err";
  if (L.saved && at < 0 && !e) {
    msg = t("ls.saved", { time: new Date(L.saved.t * 1000).toLocaleTimeString(), deg: -L.saved.yaw_deg });
    cls = "small note ok";
  }
  $("ls-err").textContent = msg;
  $("ls-err").hidden = !msg;
  $("ls-err").className = cls;
}

applyStrings();
renderAll();
Kiro.bindLogin({ onReady: connect });
