"use strict";
/*
 * HAEBOT Robot setup - browser side.
 *
 * Makes a new robot usable without typing serial numbers: boards are found and named, motors get the
 * standard IDs, arms and wheels are found by turning them by hand, the wrist cameras are told apart by
 * their picture, then the lidar and the arms are set up. The server does the work (robot_server/setup.py);
 * this page only shows its "setup" values and sends {t: "setup", cmd}. Locked until this page is the
 * operator (same sign-in as Training). Anything that moves or writes asks first.
 */
const $ = (id) => document.getElementById(id);
const esc = (s) => Kiro.esc(s);

const st = { open: false, server: null, robot: null, studio: null, at: 0, rtt: null, seenT: null, snapT: {} };
const isOperator = () => !!st.server && st.server.you.role === "operator";
const isEngineer = () => !!st.server && !!st.server.you.engineer;
const S = () => (st.studio && st.studio.setup) || null;
const scan = () => (S() && S().scan) || null;
const serverNow = () => (st.studio ? st.studio.now + (performance.now() - st.at) / 1000 : Date.now() / 1000);

const ARM_ROLES = ["right_follower", "left_follower", "right_leader", "left_leader"];
const WHEEL_POS = ["fl", "fr", "rl", "rr"];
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
      } else if (m.t === "robot") { st.robot = m; renderTop(); }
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
  for (const id of ["su-board-list", "su-arm-list", "su-wheelmap", "su-wheel-foot", "su-cam-list", "su-calib-list", "su-lidar-dev"]) {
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
    find_arm: () => t("su.n.arm", { role: roleName(d.role) }),
    find_wheel: () => t("su.n.wheel", { pos: posName(d.pos), id: d.id }) +
      ((d.cleared || []).length ? " · " + t("su.n.cleared", { pos: d.cleared.map(posName).join(", ") }) : ""),
    fix_wheels: () => t("su.n.wheels"),
    register: () => t("su.n.named", { role: roleName(d.role) }),
    setid: () => t("su.n.setid", { old: d.old, id: d.new }),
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
const MOVES = ["spin", "jog", "calibrate"], WRITES = ["setid", "fix_wheels", "forget"];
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
$("setup").addEventListener("click", (e) => {
  const b = e.target.closest("[data-act]");
  if (!b || b.disabled) return;
  const d = b.dataset;
  if (d.act === "find_arm") act("find_arm", { role: d.role });
  else if (d.act === "jog") act("jog", { role: d.role }, t("su.ask.jog", { role: roleName(d.role) }));
  else if (d.act === "find_wheel") act("find_wheel", { pos: d.pos });
  else if (d.act === "spin") act("spin", { pos: d.pos }, t("su.ask.spin", { pos: posName(d.pos) }));
  else if (d.act === "fix_wheels") {
    const f = S().wheels || {}, all = WHEEL_POS.every((p) => f[p] != null);
    const change = all && WHEEL_POS.some((p) => f[p] !== S().standard[p]);
    act("fix_wheels", {}, t(change ? "su.ask.wheels" : "su.ask.wheelsname"));
  }
  else if (d.act === "register") act("register", { role: d.role, dev: d.dev });
  else if (d.act === "setid") {
    const sel = b.parentElement.querySelector("select");
    const id = Number(d.id || (sel && sel.value));
    if (id) act("setid", { dev: d.dev, id }, t("su.ask.setid", { id }));
  } else if (d.act === "calibrate") act("calibrate", { role: d.role }, t("su.ask.calib", { role: roleName(d.role) }));
  else if (d.act === "snap") { st.snapT[d.dev] = Date.now(); delete $("su-cam-list").dataset.html; renderCams(); }
});
$("su-cal-next").addEventListener("click", () => send({ t: "setup", cmd: "calib_next" }));
$("su-cal-stop").addEventListener("click", () => send({ t: "setup", cmd: "calib_stop" }));

// ---------------------------------------------------------------- render
function put(id, html) {
  const el = $(id), key = html + LANG;
  if (el.dataset.html !== key) { el.innerHTML = html; el.dataset.html = key; }
}
const blocked = () => !S() || !!S().busy || !!(st.server && st.server.estop);
const dis = (extra) => (blocked() || extra ? " disabled" : "");
function chip(id, ok, text) {
  const el = $(id);
  el.textContent = text;
  el.dataset.st = ok ? "ok" : "warn";
}
const boards = () => (scan() && scan().boards) || [];
const roleState = (r) => ((scan() && scan().roles[r]) || {}).state || "none";
const boardOf = (role) => boards().find((b) => b.role === role);
const wheelBoard = () => boards().find((b) => b.kind === "wheels") || boards().find((b) => b.kind === "new");

function idPills(b) {
  const want = b.kind === "wheels" ? [7, 8, 9, 10] : b.kind === "arm" ? [1, 2, 3, 4, 5, 6] : b.ids;
  return `<div class="su-ids">${want.map((i) => {
    const cls = b.shared.includes(i) ? "warn" : b.ids.includes(i) ? "on" : "";
    return `<span class="${cls}" title="${esc(b.kind === "arm" ? t("su.j." + i) : "")}">${i}</span>`;
  }).join("")}</div>`;
}
function issueText(b) {
  if (b.busy) return t("su.i.busy", { prog: b.busy });
  return (b.issues || []).map((i) => t("su.i." + i.code, { ids: i.ids.join(", ") })).join(" · ");
}
function idOptions(b) {
  const arm = [1, 2, 3, 4, 5, 6].map((i) => `<option value="${i}">${i} · ${esc(t("su.j." + i))}</option>`).join("");
  const wheel = WHEEL_POS.map((p) => `<option value="${S().standard[p]}">${S().standard[p]} · ${esc(posName(p))}</option>`).join("");
  if (b.kind === "arm") return arm;
  if (b.kind === "wheels") return wheel;
  return `<optgroup label="${esc(t("su.arms"))}">${arm}</optgroup><optgroup label="${esc(t("su.wheels"))}">${wheel}</optgroup>`;
}

function renderBoards() {
  const list = boards();
  const html = !scan() ? `<p class="small mute">${esc(t("su.scanning"))}</p>` : !list.length ? `<p class="small mute">${esc(t("su.b.none"))}</p>` :
    list.map((b) => {
      const issue = issueText(b);
      const fix = !b.busy && (b.issues || []).some((i) => ["missing", "shared"].includes(i.code));
      const title = b.role ? roleName(b.role) : t("su.b.unnamed");
      return `<div class="su-tile${issue ? " attn" : ""}">
        <div class="row"><b>${esc(title)}</b><span class="grow"></span><span class="chip${b.kind === "arm" || b.kind === "wheels" ? " pass" : ""}">${esc(t("su.k." + b.kind))}</span></div>
        ${b.ids.length || b.kind === "arm" || b.kind === "wheels" ? idPills(b) : ""}
        <p class="small mute">${esc([b.port && t("su.b.port", { port: b.port }), b.volt && `${b.volt.toFixed(1)} V`].filter(Boolean).join(" · "))}</p>
        ${issue ? `<p class="small warn">${esc(issue)}</p>` : ""}
        ${fix ? `<details class="su-fix"><summary>${esc(t("su.b.setid"))}</summary>
          <p class="small mute">${esc(t("su.b.setid.how"))}</p>
          <div class="row"><select aria-label="${esc(t("su.b.setid"))}">${idOptions(b)}</select>
          <button class="btn" type="button" data-act="setid" data-dev="${esc(b.dev)}"${dis()}>${esc(t("su.set"))}</button></div></details>` : ""}
      </div>`;
    }).join("");
  put("su-board-list", html);
  const bad = list.filter((b) => issueText(b)).length;
  chip("su-boards-st", scan() && list.length && !bad, !scan() ? "…" : bad ? t("su.st.fix", { n: bad }) : list.length ? t("su.st.ok") : t("su.st.none"));
}

function renderArms() {
  const s = S();
  const html = ARM_ROLES.map((r) => {
    const state = roleState(r), b = boardOf(r), ok = state === "ok";
    const leader = r.endsWith("leader");
    const sub = ok && b ? t("su.a.motors", { ids: b.ids.filter((i) => i <= 6).join(" ") }) + (issueText(b) ? " · " + issueText(b) : "")
      : leader ? t("su.a.optional") : t("su.a.notyet");
    const jog = s.jog[r];
    const jogHtml = jog ? `<div class="su-jog">${jog.map((j) => `<span class="chip ${j.ok ? "pass" : "fail"}" title="${esc(t("su.j." + j.id))}">${j.id} ${j.ok ? "✓" : j.skip ? "–" : `${j.up}° / ${j.down}°`}</span>`).join("")}</div>` : "";
    const finding = s.busy && s.busy.cmd === "find_arm" && s.busy.what === r;
    return `<div class="su-item"><i class="su-dot ${ok ? "ok" : state === "pending" || state === "warn" ? "warn" : ""}"></i>
      <div class="grow"><b>${esc(roleName(r))}</b><span class="small mute">${esc(sub)}</span>${jogHtml}</div>
      <button class="btn${finding ? " on" : ""}" type="button" data-act="find_arm" data-role="${r}"${dis()}><i class="ri-hand"></i><span>${esc(t(ok ? "su.again" : "su.find"))}</span></button>
      ${!leader ? `<button class="btn" type="button" data-act="jog" data-role="${r}"${dis(!ok || !b)}><i class="ri-play-line"></i><span>${esc(t("su.test"))}</span></button>` : ""}
    </div>`;
  }).join("");
  put("su-arm-list", html);
  const need = ["right_follower", "left_follower"], done = need.filter((r) => roleState(r) === "ok").length;
  chip("su-arms-st", done === need.length, done === need.length ? t("su.st.ok") : t("su.st.of", { n: done, of: need.length }));
}

function renderWheels() {
  const s = S(), wb = wheelBoard(), found = s.wheels || {};
  const isNew = wb && wb.kind === "new";
  $("su-wheels-how").textContent = !scan() ? "" : !wb ? t("su.w.none") : isNew ? t("su.w.new") : t("su.w.how");
  const tile = (p) => {
    const want = s.standard[p], got = found[p];
    const finding = s.busy && s.busy.cmd === "find_wheel" && s.busy.what === p;
    const num = got == null ? "–" : String(got);
    const off = got != null && got !== want;
    const buttons = isNew
      ? `<button class="btn" type="button" data-act="setid" data-dev="${esc(wb.dev)}" data-id="${want}"${dis()}>${esc(t("su.w.setto", { id: want }))}</button>`
      : `<button class="btn${finding ? " on" : ""}" type="button" data-act="find_wheel" data-pos="${p}"${dis(!wb)}><i class="ri-hand"></i><span>${esc(t("su.find"))}</span></button>
         <button class="btn" type="button" data-act="spin" data-pos="${p}"${dis(!wb || roleState("base") !== "ok" || !(wb.ids || []).includes(want))}><i class="ri-play-line"></i><span>${esc(t("su.test"))}</span></button>`;
    return `<div class="su-wheel ${p}${off ? " attn" : got === want ? " done" : ""}">
      <span class="small mute">${esc(posName(p))}</span>
      <b class="su-num">${esc(num)}${off ? `<small> → ${want}</small>` : ""}</b>
      <div class="row">${buttons}</div></div>`;
  };
  put("su-wheelmap", `<div class="su-front">${esc(t("su.w.front"))} <i class="ri-arrow-up-line"></i></div>
    <div class="su-body">${WHEEL_POS.map(tile).join("")}</div>`);
  const all = WHEEL_POS.every((p) => found[p] != null);
  const standard = all && WHEEL_POS.every((p) => found[p] === s.standard[p]);
  const baseOk = roleState("base") === "ok";
  // One button: Save wheels. With all four found it also gives them the standard numbers.
  const note = all && !standard ? t("su.w.renumber") : !all ? t("su.w.keep") : "";
  const foot = !wb || isNew || wb.kind !== "wheels" || (baseOk && (!all || standard)) ? ""
    : `<button class="btn primary" type="button" data-act="fix_wheels"${dis()}><i class="ri-save-3-line"></i><span>${esc(t("su.w.save"))}</span></button>
       <span class="small mute">${esc(note)}</span>`;
  put("su-wheel-foot", foot);
  const ready = baseOk && wb && wb.kind === "wheels" && !issueText(wb);
  chip("su-wheels-st", ready, ready ? t("su.st.ok") : t("su.st.todo"));
}

function renderCams() {
  const sc = scan(), cams = (sc && sc.cameras) || [];
  const html = !sc ? "" : !cams.length ? `<p class="small mute">${esc(t("su.c.none"))}</p>` : cams.map((c) => {
    const v = c.dev.replace("/dev/", "");
    const ts = st.snapT[c.dev] || Math.round((sc.t || 0) * 1000);
    const img = S().mock ? `<div class="su-snap empty"><i class="ri-image-line"></i></div>`
      : `<img class="su-snap" alt="" loading="lazy" src="/api/setup/snap/${esc(v)}.jpg?ts=${ts}" onerror="this.classList.add('empty')">`;
    const roles = c.top ? `<span class="chip pass">${esc(t("su.c.auto"))}</span>` : ["cam_right_wrist", "cam_left_wrist"].map((r) =>
      `<button class="btn${c.role === r ? " on" : ""}" type="button" data-act="register" data-role="${r}" data-dev="${esc(c.dev)}"${dis(c.role === r)}>${esc(roleName(r))}</button>`).join("");
    return `<div class="su-tile cam">${img}
      <div class="row"><b>${esc(c.top ? t("su.c.top") : c.role ? roleName(c.role) : t("su.c.unnamed"))}</b><span class="grow"></span>
        <button class="iconbtn" type="button" data-act="snap" data-dev="${esc(c.dev)}" title="${esc(t("su.c.refresh"))}" aria-label="${esc(t("su.c.refresh"))}"><i class="ri-refresh-line"></i></button></div>
      <p class="small mute">${esc(c.product)} · ${esc(t("su.b.port", { port: c.port }))}</p>
      <div class="row">${roles}</div></div>`;
  }).join("");
  put("su-cam-list", html);
  const ok = ["cam_right_wrist", "cam_left_wrist"].filter((r) => roleState(r) === "ok").length;
  const top = cams.some((c) => c.top);
  chip("su-cams-st", ok === 2 && top, ok === 2 && top ? t("su.st.ok") : t("su.st.of", { n: ok + (top ? 1 : 0), of: 3 }));
}

function renderLidarDev() {
  const sc = scan(), L = (sc && sc.lidars) || [];
  const html = !sc ? "" : !L.length ? `<p class="small warn">${esc(t("su.l.none"))}</p>` : L.map((d) =>
    `<div class="su-item"><i class="su-dot ${d.role === "lidar" ? "ok" : "warn"}"></i>
      <div class="grow"><b>${esc(t("su.role.lidar"))}</b><span class="small mute">${esc(d.product)} · ${esc(t("su.b.port", { port: d.port }))}</span></div>
      ${d.role === "lidar" ? `<span class="chip pass">${esc(t("su.named"))}</span>` : `<button class="btn primary" type="button" data-act="register" data-role="lidar" data-dev="${esc(d.dev)}"${dis()}>${esc(t("su.name.it"))}</button>`}
    </div>`).join("");
  put("su-lidar-dev", html);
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
    const named = roleState(r) === "ok", f = fresh(r);
    const old = c.files[r] && !f;
    const when = f ? t("su.cal.done", { date: new Date(f.t * 1000).toLocaleDateString() }) : old ? t("su.cal.old") : t("su.cal.never");
    return `<div class="su-item"><i class="su-dot ${f && named ? "ok" : named ? "warn" : ""}"></i>
      <div class="grow"><b>${esc(roleName(r))}</b><span class="small mute">${esc(named ? when : t("su.cal.namefirst"))}</span></div>
      <button class="btn" type="button" data-act="calibrate" data-role="${r}"${dis(!named || c.running)}><i class="ri-ruler-2-line"></i><span>${esc(t(f ? "su.cal.again" : "su.cal.go"))}</span></button></div>`;
  }).join("");
  put("su-calib-list", html);
  const run = c.running && c.role;
  $("su-calrun").hidden = !run;
  if (run) {
    const two = (c.lines || []).some((l) => /entire range|Recording positions/i.test(l));
    for (const li of $("su-calrun").querySelectorAll("li")) li.className = li.dataset.c === (two ? "2" : "1") ? "on" : two && li.dataset.c === "1" ? "done" : "";
    $("su-cal-next-t").textContent = t(two ? "su.cal.finish" : "su.cal.next");
    $("su-cal-out").textContent = (c.lines || []).slice(-6).join("\n");
  }
  const done = ["right_follower", "left_follower"].filter((r) => fresh(r) && roleState(r) === "ok").length;
  chip("su-calib-st", done === 2, done === 2 ? t("su.st.ok") : t("su.st.of", { n: done, of: 2 }));
}

function renderBusy() {
  const b = S() && S().busy;
  $("su-busy").hidden = !b;
  if (!b) return;
  const what = b.cmd === "find_arm" ? t("su.busy.arm", { role: roleName(b.what) })
    : b.cmd === "find_wheel" ? t("su.busy.wheel", { pos: posName(b.what) })
    : b.cmd === "scan" ? t("su.scanning") : t("su.busy.work");
  $("su-busy-t").textContent = what;
  const left = Math.max(0, Math.round(b.until - serverNow()));
  $("su-busy-s").textContent = b.cmd.startsWith("find") ? `${left} s` : "";
}

function renderNav() {
  const ids = { boards: "su-boards-st", arms: "su-arms-st", wheels: "su-wheels-st", cams: "su-cams-st", lidar: "ls-st", calib: "su-calib-st" };
  for (const a of $("su-nav").querySelectorAll("a")) a.dataset.st = $(ids[a.dataset.k]).dataset.st || "";
}

function renderSetup() {
  if (!isEngineer() || !S()) return;
  renderBusy(); renderBoards(); renderArms(); renderWheels(); renderCams(); renderLidarDev(); renderLidar(); renderCalib(); renderNav();
  $("su-scan").disabled = blocked();
  $("su-forget").disabled = blocked();
}
function renderAll() { renderTop(); renderLock(); renderSetup(); }
setInterval(() => { if (S() && S().busy) renderBusy(); }, 500);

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
