"use strict";
/*
 * HAEBOT Robot command center - browser side.
 *
 * 1. Keeps one WebSocket open to the robot server.
 * 2. Reads three inputs (gamepad, on-screen sticks, keyboard) and picks one.
 * 3. While this device is the operator, sends the drive command 20 times per
 *    second. That message is also the heartbeat: if it stops, the robot stops.
 * 4. Cameras, arms (with the leader arm on this laptop), voice, skills, health.
 */

const $ = (id) => document.getElementById(id);
const SEND_MS = 50;      // 20 messages per second
const DEADZONE = 0.12;   // ignore tiny gamepad stick noise
const PX_PER_M = 36;     // map scale: about 3.5 m each way in the inset
const HOLD_MS = 2000;    // hold-to-confirm for dangerous buttons
const css = (name, fallback) => getComputedStyle(document.documentElement).getPropertyValue(name).trim() || fallback;
const ACCENT = css("--accent", "#34d07f");
let ACC = ACCENT;
let C = {};
function readColors() {   // canvas colours follow the theme
  ACC = css("--accent", "#38bdf8");
  C = { ink: css("--ink", "#e8eef8"), line: css("--line", "#1f2b47"), panel: css("--panel", "#0f172a"), stop: css("--stop", "#ff3b30") };
}
readColors();

/* A button with an icon and a label: change both without losing the icon. */
function setBtn(el, text, icon) {
  const span = el.querySelector("span:not(.fill)"), i = el.querySelector("i");
  if (span) span.textContent = text;
  if (i && icon) i.className = icon;
}

/* Why the live map did not start (Robot.live_map), and why the base may not start with it on */
const MAP_NOTES = { "MAP_BASE_ON": "map.baseon", "MAP_THERE": "map.there", "MAP_NO_LIDAR": "map.nolidar", "MAP_LIDAR_BUSY": "map.lidarbusy",
  "MAP_NOT_INSTALLED": "map.notinstalled", "MAP_ON": "map.on", "WHEELS_IN_USE": "base.inuse", "E-STOP is on.": "map.estop", "Take control first.": "map.pin",
  "MAP_NO_WHEELS": "map.nowheels", "ROAM_NO_DRIVE": "auto.nodrive" };
const state = { ws: null, open: false, server: null, robot: null, rtt: null, scan: null };
const input = {
  keys: new Set(),
  move: { x: 0, y: 0, active: false },   // left on-screen stick
  turn: { x: 0, y: 0, active: false },   // right on-screen stick
  pad: null,
  padBack: false,
  talking: false,
};
const trail = [];
let noteTimer = null;

const isOperator = () => !!state.server && state.server.you.role === "operator";
const esc = (s) => Kiro.esc(s);
const jobs = () => (state.robot && state.robot.jobs) || {};
const jobRunning = (name) => !!(jobs()[name] && jobs()[name].running);
const navOn = () => !!(state.server && state.server.nav && state.server.backend === "ros");   // so101_nav (live map, autonomous driving) has the wheels
const mapJob = () => (state.robot && state.robot.map) || {};                                   // the live map as started from this page
const mapAlone = () => !!mapJob().on && mapJob().wheels === false;                             // it runs without wheels: sensors only

// ---------------------------------------------------------------- connection
let link = null;
function send(obj) { if (link) link.send(obj); }
function connect() {
  link = Kiro.connect({
    name: () => Kiro.deviceName(),
    onOpen(ws) { state.ws = ws; state.open = true; render(); },
    onClose() {
      state.open = false; state.robot = null; state.server = null; state.rtt = null; state.ws = null;
      if (leader.on) leader.paused = true;   // Wi-Fi lost: keep the leader arm open; the robot's bridge holds the arm
      dropInputs(); render();
    },
    onMessage(m) {
      if (m.t === "state") {
        state.server = m;
        if (pendingGuard !== null && m.you.role === "operator") { send({ t: "guard", on: pendingGuard }); pendingGuard = null; }
        render();
      }
      else if (m.t === "robot") {
        const fix = m.board_fix, prev = state.robot;   // a hung servo board was re-plugged (board_fix.py): say it once
        state.robot = m; renderRobot();
        if (fix && prev && (prev.board_fix || {}).t !== fix.t) showNote(Kiro.boardText(fix.code, fix.role), fix.code !== "RESTARTED");
      }
      else if (m.t === "scan") { m.at = performance.now(); state.scan = m; }
      else if (m.t === "pong") { state.rtt = performance.now() - m.ts; renderLink(); }
      else if (m.t === "note") {
        if (m.about === "map") { mapErr = m.ok ? "" : m.msg; showMapCard(); showAutoBar(); }   // shown where the button is
        if (m.about === "roam" && !m.ok) hold(false);
        if (m.about !== "map" || !m.ok) showNote(m.msg, !m.ok);
      }
    },
  });
}

// -------------------------------------------------------------------- inputs
function dz(v) {
  return Math.abs(v) < DEADZONE ? 0 : (v - Math.sign(v) * DEADZONE) / (1 - DEADZONE);
}

function readPad() {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  for (const p of pads) if (p && p.connected) return p;
  return null;
}

const pressed = (p, i) => !!(p && p.buttons[i] && p.buttons[i].pressed);

/* Keyboard: holding a movement key IS the dead-man. Letting go of all keys stops. */
const KEYMAP = {
  KeyW: ["x", 1], ArrowUp: ["x", 1], KeyS: ["x", -1], ArrowDown: ["x", -1],
  KeyA: ["y", 1], KeyD: ["y", -1],
  KeyQ: ["z", 1], ArrowLeft: ["z", 1], KeyE: ["z", -1], ArrowRight: ["z", -1],
};
const LETTER = { w: "KeyW", a: "KeyA", s: "KeyS", d: "KeyD", q: "KeyQ", e: "KeyE", v: "KeyV" };
const keyCode = (e) => (e.code && e.code !== "Unidentified" ? e.code : LETTER[(e.key || "").toLowerCase()] || "");

/* Pick ONE input. Order: real gamepad (LB held) > on-screen sticks > keyboard.
 * x = forward, y = left, z = turn left, each from -1 to 1. en = dead-man is held. */
function currentInput() {
  const turboUi = $("turbo").checked;
  const p = readPad();
  input.pad = p;
  if (pressed(p, 4)) {
    return { src: "gamepad", en: true, turbo: turboUi || pressed(p, 5),
             x: -dz(p.axes[1] || 0), y: -dz(p.axes[0] || 0), z: -dz(p.axes[2] || 0) };
  }
  if (input.move.active || input.turn.active) {
    return { src: "screen", en: true, turbo: turboUi,
             x: -input.move.y, y: -input.move.x, z: -input.turn.x };
  }
  const v = { x: 0, y: 0, z: 0 };
  let held = input.keys.has("Space");
  for (const k of input.keys) {
    const m = KEYMAP[k];
    if (m) { v[m[0]] += m[1]; held = true; }
  }
  if (held) {
    const cl = (a) => Math.max(-1, Math.min(1, a));
    return { src: "keyboard", en: true, turbo: turboUi || input.keys.has("ShiftLeft") || input.keys.has("ShiftRight"),
             x: cl(v.x), y: cl(v.y), z: cl(v.z) };
  }
  return { src: "none", en: false, turbo: false, x: 0, y: 0, z: 0 };
}

function setupStick(el, target, horizontalOnly) {
  const knob = el.querySelector(".knob");
  let pid = null;
  const set = (cx, cy) => {
    const r = el.getBoundingClientRect();
    const lim = r.width / 2 - 22;
    let dx = cx - (r.left + r.width / 2);
    let dy = horizontalOnly ? 0 : cy - (r.top + r.height / 2);
    const d = Math.hypot(dx, dy);
    if (d > lim) { dx *= lim / d; dy *= lim / d; }
    knob.style.transform = `translate(${dx}px, ${dy}px)`;
    if (!horizontalOnly) {
      el.style.setProperty("--stick-heading", Math.atan2(dx, -dy) + "rad");
      el.style.setProperty("--stick-strength", Math.min(d / lim, 1));
    }
    target.x = dx / lim; target.y = dy / lim;
  };
  const end = () => {
    pid = null; target.x = 0; target.y = 0; target.active = false;
    knob.style.transform = ""; el.classList.remove("active");
  };
  el.addEventListener("pointerdown", (e) => {
    if (!isOperator() || state.server.estop || state.server.base_stopped || pid !== null) return;
    if (e.pointerType === "touch" && e.target !== knob) return;
    pid = e.pointerId; el.setPointerCapture(pid);
    target.active = true; el.classList.add("active");
    set(e.clientX, e.clientY); e.preventDefault();
  });
  el.addEventListener("pointermove", (e) => { if (e.pointerId === pid) set(e.clientX, e.clientY); });
  for (const name of ["pointerup", "pointercancel", "lostpointercapture"]) {
    el.addEventListener(name, (e) => { if (e.pointerId === pid) end(); });
  }
  return end;
}
const viewOptions = document.querySelector(".view-options");
$("show-map").addEventListener("change", () => {
  document.querySelector(".inset.glass").hidden = !$("show-map").checked;
  if ($("show-map").checked) drawMap();
});
$("wrist-cameras").addEventListener("toggle", renderCams);
$("show-demo-camera").addEventListener("change", render);
document.addEventListener("pointerdown", (event) => {
  if (!viewOptions.contains(event.target)) viewOptions.open = false;
});
viewOptions.addEventListener("keydown", (event) => {
  if (event.key === "Escape") {
    event.preventDefault();
    event.stopPropagation();
    viewOptions.open = false;
    viewOptions.querySelector("summary").focus();
  }
});

const endMove = setupStick($("stick-move"), input.move, false);
const endTurn = setupStick($("stick-turn"), input.turn, true);

/* Hold-to-talk: on-screen button, V key, or Y on the gamepad. */
function setTalk(on) {
  if (on === input.talking) return;
  input.talking = on;
  send({ t: "talk", on });
}

/* Anything that could leave the robot moving by mistake clears every input. */
function dropInputs() { input.keys.clear(); endMove(); endTurn(); setTalk(false); }
window.addEventListener("blur", dropInputs);
document.addEventListener("visibilitychange", () => { if (document.hidden) dropInputs(); });

window.addEventListener("keydown", (e) => {
  if (e.code === "Escape" || e.key === "Escape") {
    if (!Kiro.typing(e)) send({ t: "estop", on: true });   // not while a PIN or a command is being typed
    return;
  }
  if (Kiro.typing(e) || Kiro.interactive(e)) return;       // Space and Enter stay with the focused control
  const code = keyCode(e);
  if (code === "KeyV" && !e.repeat && isOperator()) setTalk(true);
  if (KEYMAP[code] || code === "Space" || code === "ShiftLeft" || code === "ShiftRight") {
    input.keys.add(code);
    if (isOperator() && (KEYMAP[code] || code === "Space")) e.preventDefault(); // no page scroll
  }
});
window.addEventListener("keyup", (e) => {
  const code = keyCode(e);
  input.keys.delete(code);
  if (code === "KeyV") setTalk(false);
});
window.addEventListener("gamepadconnected", render);
window.addEventListener("gamepaddisconnected", render);

// The send loop. Browsers slow this down in a hidden tab, which stops the robot: good.
let padY = false;
setInterval(() => {
  const cur = currentInput();
  const back = pressed(input.pad, 8);          // Back / Select button = E-STOP
  if (back && !input.padBack) send({ t: "estop", on: true });
  input.padBack = back;
  const y = pressed(input.pad, 3);             // Y = hold to talk
  if (y !== padY && isOperator()) setTalk(y);
  padY = y;
  if (isOperator()) send({ t: "drive", x: cur.x, y: cur.y, z: cur.z, en: cur.en, turbo: cur.turbo, src: cur.src });
}, SEND_MS);

// ------------------------------------------------------------------- buttons
$("take-box").addEventListener("submit", (e) => {
  e.preventDefault();
  const s = state.server;
  let force = false;
  if (s && s.operator && s.you.role !== "operator") {
    force = confirm(t("takeover", { name: s.operator.name }));
    if (!force) return;
  }
  send({ t: "take", force });
});
$("release").addEventListener("click", () => send({ t: "release" }));
Kiro.bindEstop($("estop"), $("estop-release"), send, () => !!(state.server && state.server.estop), isOperator);
for (const b of document.querySelectorAll(".lang button")) {
  b.addEventListener("click", () => { setLang(b.dataset.lang); render(); });
}
$("turbo").addEventListener("change", () => $("turbo").blur());
$("theme-btn").addEventListener("click", () => toggleTheme());
window.addEventListener("kiro-theme", () => { readColors(); themeIcon($("theme-btn")); drawMap(); });
themeIcon($("theme-btn"));


$("base-btn").addEventListener("click", () => send({ t: "base", on: !jobRunning("base") }));   // guard distance: set in the Studio
/* Obstacle stop: always clickable. Without control, the page takes control first (asking if someone else
   has it), then sends the switch: before, the switch was greyed out whenever another tab had control. */
let pendingGuard = null;
$("guard-sw").addEventListener("change", () => {
  const on = $("guard-sw").checked;
  $("guard-sw").checked = !on;                     // the server's answer sets it
  if (!on && !confirm(t("guard.confirm.off"))) return;
  const s = state.server;
  if (s && s.you.role !== "operator") {
    let force = false;
    if (s.operator) {
      force = confirm(t("takeover", { name: s.operator.name }));
      if (!force) return;
    }
    pendingGuard = on;
    send({ t: "take", force });
    return;
  }
  send({ t: "guard", on });
});

// The main view: the camera, or the depth picture or the live map (navmap.js) with the camera small in its corner
const mainView = document.querySelector(".view.main");
let navmap = { isBig: false, show() {}, text() {} };
try { navmap = new NavMap($("navmap"), setBig); } catch (e) { console.error("live map", e); document.querySelector(".views").hidden = true; }   // the map is an extra
function setView(v) {
  mainView.dataset.view = v;
  for (const b of document.querySelectorAll("[data-view]")) if (b !== mainView) b.classList.toggle("on", b.dataset.view === v);
  if (v !== "map" && navmap.isBig) { navmap.isBig = false; setBig(false); }
  navmap.show(v === "map");
  showMapCard(); showAutoBar(); showDepth();
  try { sessionStorage.setItem("kiro-view", v); } catch (e) { /* private window */ }   // a phone reloads the page by itself: same view again
}
/* Large: the view fills the page under the top bar, so E-STOP stays in reach */
function setBig(on) {
  document.body.classList.toggle("bigview", on);
  if (on) window.scrollTo(0, 0);
  placeBig();
}
function placeBig() {
  const last = $("banner").hidden ? document.querySelector(".bar") : $("banner");
  document.body.style.setProperty("--top", `${Math.round(last.getBoundingClientRect().bottom)}px`);
}
window.addEventListener("resize", placeBig);
for (const b of document.querySelectorAll(".views [data-view]")) b.addEventListener("click", () => setView(b.dataset.view));
mainView.querySelector(":scope > img.cam").addEventListener("click", () => { if (mainView.dataset.view !== "cam") setView("cam"); });

/* The map and the depth picture come from the lidar, the depth camera and so101_nav. The operator switches them on and
   off here (server: Robot.live_map); a card in the middle of the view says what is missing. */
let mapErr = "", mapAsked = -Infinity;
$("map-btn").addEventListener("click", () => { mapErr = ""; mapAsked = performance.now(); send({ t: "map", on: true }); showMapCard(); });
$("map-off").addEventListener("click", () => send({ t: "map", on: false }));
function showMapCard() {
  const s = state.server, m = mapJob(), v = mainView.dataset.view, me = isOperator();
  const nav = !!(s && s.nav), depth = !!(s && s.depth), asked = !m.on && performance.now() - mapAsked < 2500 && !mapErr;
  $("map-off").hidden = !(m.on && me && v !== "cam");
  const card = $("mapcard"), btn = $("map-btn"), [title, text, pre] = ["b", "span", "pre"].map((q) => card.querySelector(":scope > " + q));
  card.hidden = !s || v === "cam" || (v === "depth" ? depth : nav);
  if (card.hidden) return;
  let head = v === "depth" ? "depth.off" : "map.off", say = m.board ? "map.off.w" : "map.off.s", warn = false, tail = "";
  if (v === "depth" && m.on && m.usb === 0 && m.s > 3) [head, say] = ["depth.none", "depth.unplugged"];
  else if (m.on || asked) [head, say] = v === "depth" && nav && m.s > 25 ? ["depth.none", "depth.again"] : ["map.starting", "map.starting.s"];
  else if (nav) [head, say] = ["depth.none", "depth.unplugged"];
  else if (mapErr) { say = MAP_NOTES[mapErr] || ""; warn = true; }
  else if (m.fail) { say = "map.f." + (m.fail === "LIDAR" || m.fail === "NAV" ? m.fail : "ERROR"); warn = true; if (m.fail !== "LIDAR") tail = ((jobs().map || {}).tail || []).slice(-5).join("\n"); }
  const wait = m.on || asked || nav ? "" : !me ? "map.pin" : s.estop ? "map.estop" : jobRunning("base") ? "map.baseon" : "";
  title.textContent = t(head, { s: m.on ? m.s : 0 });
  text.textContent = (say ? t(say) : mapErr) + (wait ? "\n" + t(wait) : "");
  text.className = warn ? "warn" : "";
  pre.hidden = !tail; pre.textContent = tail;
  btn.hidden = m.on || asked || nav; btn.disabled = !!wait;
  setBtn(btn, t(v === "depth" ? "btn.start" : "map.go"));
  const drv = $("map-drive");
  drv.hidden = btn.hidden || v === "depth" || !m.board; drv.disabled = !!wait;
  setBtn(drv, t("map.drive"));
}

/* Auto drive: the map started with "drive"; "Roam" lets so101_nav pick its own goals around the obstacles and the robot
   moves by itself at once (user's choice 24 Dec 2026: one click, no holding). "Pause" / "Move" switches it. While it moves
   the page sends nav_hold 10 times a second (like holding the gamepad's RB): a lost connection, a locked phone or
   leaving the page sends none, and after 0.5 s the robot stops. E-STOP and the gamepad's B stop it as before. */
$("map-drive").addEventListener("click", () => { mapErr = ""; mapAsked = performance.now(); send({ t: "map", on: true, drive: true }); showMapCard(); });
$("roam-btn").addEventListener("click", () => { const on = !(mapJob().roam || {}).on; send({ t: "roam", on, area: 3 }); hold(on); });
const holdBtn = $("hold-btn");
let holdTimer = null;
function hold(on) {
  if (!!holdTimer === on) return;
  clearInterval(holdTimer); holdTimer = null;
  holdBtn.classList.toggle("held", on);
  setBtn(holdBtn, t(on ? "auto.pause" : "auto.hold"), on ? "ri-pause-fill" : "ri-play-fill");
  send({ t: "nav_hold", on });
  if (on) holdTimer = setInterval(() => send({ t: "nav_hold", on: true }), 100);
}
holdBtn.addEventListener("click", () => { if (!holdBtn.disabled) hold(!holdTimer); });
document.addEventListener("visibilitychange", () => { if (document.hidden) hold(false); });
// so101_nav's roam says what it does in Korean; on the English page the known lines are translated
const ROAM_EN = [[/^시작: 자율주행을 기다리는 중$/, "starting: waiting for auto drive"], [/^끝: 자율주행이 켜져 있지 않습니다.*/, "ended: auto drive is not on"],
  [/^끝: 지도나 로봇 위치가 안 나옵니다$/, "ended: no map or robot position"], [/^끝: 비상정지$/, "ended: E-STOP"],
  [/^이 자리에서 ([\d.]+) m 안을 돌아다닙니다$/, "roaming within $1 m of here"], [/^끝: 갈 수 있는 빈 곳이 없습니다$/, "ended: no free place to go, even after looking around"],
  [/^갈 곳을 찾는 중$/, "looking for a place to go"], [/^둘러보는 중 \((\d+)\/8\)$/, "looking around ($1/8)"],
  [/^목표를 받지 않았습니다, 다시$/, "goal refused, trying again"], [/^가는 중: \((.+)\), ([\d.]+) m$/, "going to ($1), $2 m"],
  [/^2분 동안 못 가서 다른 곳으로$/, "could not get there in 2 min, trying elsewhere"], [/^도착$/, "arrived"],
  [/^끝: 다른 곳에서 멈췄습니다.*/, "ended: stopped elsewhere (E-STOP, gamepad B, cancel). Press Roam again"],
  [/^사람이 조종하는 중: .*/, "you are driving: it carries on 2 s after you let go"], [/^이어서 돌아다닙니다$/, "roaming again"],
  [/^멈춰 있는 동안 목표가 끝나서 다시 찾습니다$/, "the goal ended while paused, finding a new one"], [/^못 갔습니다 \((\d)\/5\)$/, "could not get there ($1/5)"],
  [/^끝: 5번 연달아 못 갔습니다 \(막힘\)$/, "ended: failed 5 times in a row (blocked)"], [/^끝: 꺼짐$/, "ended: switched off"], [/^꺼짐$/, "off"]];
function roamText(s) {
  if (LANG === "ko" || !s) return s;
  const hit = ROAM_EN.find(([re]) => re.test(s));
  return hit ? s.replace(hit[0], hit[1]) : s;
}
let roamWas = false;
function showAutoBar() {
  const m = mapJob(), r = m.roam || {}, set = m.setup || {};
  if (roamWas && !r.on) hold(false);                               // roaming ended (by itself, E-STOP, gamepad B): moving too
  roamWas = !!r.on;
  const on = !!((m.drive || (m.on && m.board)) && isOperator() && mainView.dataset.view === "map");
  $("autobar").hidden = !on;
  holdBtn.disabled = !on || !m.drive || !!(state.server && state.server.estop);
  if (holdBtn.disabled) hold(false);
  if (!on) return;
  $("roam-btn").hidden = holdBtn.hidden = !m.drive;                // a view-only map: only how to switch
  setBtn($("roam-btn"), t(r.on ? "auto.roam.stop" : "auto.roam"));
  setBtn(holdBtn, t(holdTimer ? "auto.pause" : "auto.hold"), holdTimer ? "ri-pause-fill" : "ri-play-fill");
  const need = [!set.measured && t("auto.need.meas"), !set.mask && t("auto.need.mask")].filter(Boolean);
  $("auto-text").textContent = !m.drive ? t("auto.viewmap")
    : (need.length ? t("auto.notready", { what: need.join(", ") }) + " " : "") + (r.on ? (roamText(r.text) || t("auto.roam.starting")) : t("auto.ready"));
  $("auto-text").className = m.drive && need.length ? "warn" : "";
  placeAutoBar();
}
/* The sticks sit in a strip at the bottom of the main view: the auto drive bar stays just above them */
function placeAutoBar() {
  const pad = mainView.querySelector(":scope > .pad"), bar = $("autobar");
  if (bar.hidden) return;
  const v = mainView.getBoundingClientRect(), p = pad ? pad.getBoundingClientRect() : null;
  const over = p && p.height && getComputedStyle(pad).display !== "none" && p.top < v.bottom && p.bottom > v.top;
  bar.style.bottom = over ? `${Math.round(v.bottom - p.top + 8)}px` : "";
}
window.addEventListener("resize", placeAutoBar);

/* The depth picture (/camera/depth.mjpg), only while it is looked at and the camera sends. It always flickers a little:
   a picture that does not change at all is a dead connection, and asked for again. */
const depthImg = $("depthview").querySelector("img"), depthEye = document.createElement("canvas");
let depthOn = false, depthSame = 0, depthLast = "";
depthEye.width = 32; depthEye.height = 18;
function showDepth(again) {
  const want = mainView.dataset.view === "depth" && !!(state.server && state.server.depth) && !document.hidden;
  $("depth-usb").textContent = mapJob().usb > 0 && mapJob().usb < 5000 ? t("depth.usb2") : "";
  if (want === depthOn && !again) return;
  depthOn = want; depthSame = 0; depthImg.hidden = !want;
  if (want) depthImg.src = `/camera/depth.mjpg?t=${Date.now()}`; else depthImg.removeAttribute("src");
}
depthImg.addEventListener("error", () => { depthOn = false; depthImg.hidden = true; });     // the next state message asks again
document.addEventListener("visibilitychange", () => showDepth());
setInterval(() => {
  if (!depthOn || !depthImg.naturalWidth) return;
  const g = depthEye.getContext("2d", { willReadFrequently: true });
  g.drawImage(depthImg, 0, 0, 32, 18);
  const now = g.getImageData(0, 0, 32, 18).data.join();
  depthSame = now === depthLast ? depthSame + 1 : 0; depthLast = now;
  if (depthSame >= 3) showDepth(true);
}, 2000);

try {
  let v = location.hash.slice(1);                                   // a link straight to a view: #map, #depth
  if (v === "map") navmap.isBig = true;
  if (!["map", "depth"].includes(v)) try { v = sessionStorage.getItem("kiro-view"); } catch (e) { /* private window */ }
  setView(["map", "depth"].includes(v) ? v : "cam");
  if (navmap.isBig) setBig(true);
} catch (e) { console.error("view", e); }                           // whatever goes wrong here, the page must still connect
// Speech language: the operator's choice (remembered in this browser), not the page language
const VOICE_SAY = {
  en: ["go forward", "go back", "go left", "go right", "turn left", "turn right", "stop"],
  ko: ["앞으로 가", "뒤로 가", "왼쪽으로 가", "오른쪽으로 가", "좌회전", "우회전", "멈춰"],
};
let voiceLang = (() => { try { return localStorage.getItem("kiro-voice-lang"); } catch (e) { return null; } })() || (LANG === "en" ? "en" : "ko");
// Step per command: "big" 0.5 m / 90 degrees, or "test" 0.2 m / 45 degrees as the voice test form asks
let voiceStep = (() => { try { return localStorage.getItem("kiro-voice-step"); } catch (e) { return null; } })() || "big";
// Microphone: "device" = this phone or laptop (the page sends the sound), "robot" = the robot's USB microphone
let voiceMic = (() => { try { return localStorage.getItem("kiro-voice-mic"); } catch (e) { return null; } })() || "device";
const voiceMsg = (on) => ({ t: "voice", on, lang: voiceLang, step: voiceStep, mic: voiceMic });
// Tap to listen, tap again to stop (no holding). It keeps listening in between.
// With "this phone / laptop": the button follows THIS device's microphone, even if voice was started elsewhere.
const listeningHere = () => (voiceMic === "device" ? mic.on : jobRunning("voice"));
$("voice-btn").addEventListener("click", async () => {
  if (listeningHere()) { micStop(); send(voiceMsg(false)); return; }
  if (voiceMic === "device" && !(await micStart())) return;
  send(voiceMsg(true));                        // starts voice, or switches it to this microphone
});
const voiceRestart = () => {
  const r = state.robot;
  if (jobRunning("voice") && r && (r.voice_lang !== voiceLang || r.voice_step !== voiceStep || (r.voice_mic || "device") !== voiceMic)) {
    if (voiceMic !== "device") micStop();
    send(voiceMsg(true));
  }
  renderRobot();
};
for (const b of document.querySelectorAll("[data-vmic]")) b.addEventListener("click", async () => {
  voiceMic = b.dataset.vmic;
  try { localStorage.setItem("kiro-voice-mic", voiceMic); } catch (e) { /* private window */ }
  if (voiceMic === "device" && jobRunning("voice") && !mic.on && !(await micStart())) return;
  voiceRestart();
});

/* This device's microphone -> 16 kHz mono 16-bit pieces over the WebSocket (binary), about 8 a second.
 * Browsers allow the microphone only on https (or localhost). The page is already https. */
const mic = { on: false, stream: null, ctx: null, src: null, node: null, level: 0, sawVoice: false };
async function micStart() {
  if (!window.isSecureContext) {               // http: browsers block the microphone. Go to the https page (same robot).
    location.href = `https://${location.host}${location.pathname}#voice`;
    return false;
  }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    showNote(t("voice.nomicapi"), true);
    return false;
  }
  try {
    mic.stream = await navigator.mediaDevices.getUserMedia({ audio: { channelCount: 1, echoCancellation: true, noiseSuppression: true, autoGainControl: true } });
  } catch (e) {
    showNote(t("voice.denied"), true);
    return false;
  }
  const AC = window.AudioContext || window.webkitAudioContext;
  mic.ctx = new AC();
  mic.src = mic.ctx.createMediaStreamSource(mic.stream);
  mic.node = mic.ctx.createScriptProcessor(4096, 1, 1);
  mic.node.onaudioprocess = (ev) => {
    const x = ev.inputBuffer.getChannelData(0), ratio = mic.ctx.sampleRate / 16000;
    const n = Math.floor(x.length / ratio), out = new Int16Array(n);
    let sum = 0;
    for (let i = 0; i < n; i++) {
      const p = i * ratio, k = Math.floor(p), f = p - k;
      const v = Math.max(-1, Math.min(1, x[k] * (1 - f) + (k + 1 < x.length ? x[k + 1] : x[k]) * f));
      out[i] = v * 32767;
      sum += v * v;
    }
    mic.level = Math.min(1, Math.sqrt(sum / Math.max(1, n)) * 6);
    const bar = $("mic-level").firstElementChild;
    if (bar) bar.style.width = Math.round(mic.level * 100) + "%";
    if (state.open && state.ws.readyState === WebSocket.OPEN && isOperator()) state.ws.send(out.buffer);
  };
  mic.src.connect(mic.node);
  mic.node.connect(mic.ctx.destination);  // needed for the processor to run; its output is silence
  if (mic.ctx.state === "suspended") await mic.ctx.resume();
  mic.on = true;
  mic.sawVoice = false;
  renderRobot();
  return true;
}
function micStop() {
  if (!mic.on && !mic.stream) return;
  mic.on = false;
  try { mic.node && mic.node.disconnect(); mic.src && mic.src.disconnect(); } catch (e) { /* already gone */ }
  if (mic.stream) for (const tr of mic.stream.getTracks()) tr.stop();
  if (mic.ctx) mic.ctx.close().catch(() => {});
  Object.assign(mic, { stream: null, ctx: null, src: null, node: null, level: 0 });
}
for (const b of document.querySelectorAll("[data-vlang]")) b.addEventListener("click", () => {
  voiceLang = b.dataset.vlang;
  try { localStorage.setItem("kiro-voice-lang", voiceLang); } catch (e) { /* private window */ }
  voiceRestart();
});
for (const b of document.querySelectorAll("[data-vstep]")) b.addEventListener("click", () => {
  voiceStep = b.dataset.vstep;
  try { localStorage.setItem("kiro-voice-step", voiceStep); } catch (e) { /* private window */ }
  voiceRestart();
});
$("voice-base").addEventListener("click", () => send({ t: "base", on: true }));   // voice needs the wheel program
$("stops-clear").addEventListener("click", () => send({ t: "stops_clear" }));
// Copy mode: ONE leader (the grey one, on the robot) moves both arms the same way
const following = () => jobRunning("relay") && ((state.robot && state.robot.bridge) || {}).mode === "follow";
// Teleop uses the leader wherever it is plugged in: on the robot (teleop program) or on this laptop (Web Serial)
const DEMO = "__demo__";   // picker value for the built-in demo. A real model name cannot start with "_".
const WAVE = "__wave__";   // picker value for the built-in hello wave (robot.hello_target)
let skillPick = "";
function clampInt(v, lo, hi, fallback) {
  const n = parseInt(v, 10);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}
function clampNum(v, lo, hi, fallback) {
  const n = parseFloat(v);
  if (!Number.isFinite(n)) return fallback;
  return Math.max(lo, Math.min(hi, n));
}
/* Once is always a single run. Loop reads Times and Pause. Seconds per run always come from Advanced.
 * The old repeat button ignored these fields and always said "30 runs × 30 s (5 s apart)". */
function skillPlan(mode, runs, pause, seconds) {
  const loop = mode === "loop";
  return {
    repeat: loop ? clampInt(runs, 1, 50, 1) : 1,
    pause: loop ? clampNum(pause, 0, 120, 0) : 0,
    seconds: Math.round(clampNum(seconds, 5, 120, 30)),
  };
}
function skillNums() {
  const on = document.querySelector("#skill-mode .on");
  return skillPlan(on && on.dataset.runmode, $("skill-repeat").value, $("skill-pause").value, $("skill-secs").value);
}
$("skill-pick").addEventListener("change", () => { skillPick = $("skill-pick").value; render(); });
$("skill-mode").addEventListener("click", (e) => {
  const b = e.target.closest("[data-runmode]");
  if (!b || b.disabled) return;
  for (const x of $("skill-mode").querySelectorAll("[data-runmode]")) x.classList.toggle("on", x === b);
  render();
});
for (const id of ["skill-repeat", "skill-pause", "skill-secs"]) $(id).addEventListener("input", () => render());
$("skill-play").addEventListener("click", () => {
  const r2 = state.robot || {};
  const skillOn = !!(jobRunning("skill") || r2.skill_series);
  const demoOn = jobRunning("demo");
  if (skillOn) {
    send({ t: "skill", name: (r2.skill_series && r2.skill_series.name) || $("skill-pick").value, on: false, ...skillNums() });
    return;
  }
  if (demoOn) { send({ t: "demo", on: false }); return; }
  const name = $("skill-pick").value;
  if (name === WAVE) { send({ t: "wave", side: armTarget() === "left" ? "left" : "right" }); return; }
  const nums = skillNums();
  if (name === DEMO) {
    if (!confirm(nums.repeat > 1 ? t("skill.confirm30", { n: nums.repeat }) : t("demo.confirm"))) return;
    send({ t: "demo", on: true, repeat: nums.repeat, pause: nums.pause });
    return;
  }
  if (!name || !confirm(nums.repeat > 1 ? t("skill.confirm30", { n: nums.repeat }) : t("skill.confirm"))) return;
  send({ t: "skill", name, on: true, ...nums });
});
const robotLeader = (side) => {
  const plugged = state.robot && state.robot.leaders;   // the leader's /dev name, from the server
  if (plugged) return !!plugged[side];
  const l = ((state.robot && state.robot.health && state.robot.health.boards) || {})[side + "_leader"];
  return !!l && l.state !== "missing";
};
// Which leader on the robot moves this arm: its own (grey = right, yellow = left), else the other one,
// so the two can be swapped on one USB cable (robot.py teleop / follow, leadermath.pick_leader)
const pickLeader = (arm) => robotLeader(arm) ? arm : robotLeader(arm === "right" ? "left" : "right") ? (arm === "right" ? "left" : "right") : null;
const leaderName = (side) => t(side === "left" ? "su.f.left_leader" : "su.f.right_leader");
const laptopTele = (side) => leader.on && (leader.side === side || leader.side === "both");
const armTarget = () => document.querySelector("input[name=arm-target]:checked").value;
const armLabel = side => t(side === "both" ? "both.title" : "arm." + side);
function armRoute(side) {
  if (side === "both" && $("both-mode").value === "one") return "mirror";
  const hasRobotLeaders = side === "both" ? robotLeader("right") && robotLeader("left") : !!pickLeader(side);
  return $("arm-source").value === "auto" && hasRobotLeaders ? "robot" : "usb";
}
function armOccupied(side) {
  return following() || (side === "both"
    ? leader.on || jobRunning("teleop_right") || jobRunning("teleop_left")
    : laptopTele(side) || jobRunning("teleop_" + side));
}
function renderManual() {
  const side = armTarget(), both = side === "both", r = state.robot;
  const me = isOperator(), stopped = !!state.server?.estop;
  const locked = !!r && side !== "right" && !r.left_arm_ok;
  const allowed = !!r && me && !stopped && !locked;
  if (both && following()) $("both-mode").value = "one";
  if (both && jobRunning("teleop_right") && jobRunning("teleop_left")) $("both-mode").value = "each";
  const mirror = both && $("both-mode").value === "one";
  const route = armRoute(side);
  const occupied = armOccupied(side);
  const board = r?.health?.boards?.[side + "_follower"];
  const issues = [];
  if (!state.open) issues.push(t("link.offline"));
  else if (stopped) issues.push(t("hint.estop"));
  else if (!me) issues.push(t("manual.view"));
  if (locked) issues.push(t("arm.leftblocked"));
  else if (board?.state === "missing") issues.push(t("arm.missing"));
  else if (board?.state === "silent") issues.push(t("arm.nopower"));
  else if (Number.isFinite(board?.vmin)) issues.push(board.vmin + " V");
  $("arm-feedback").textContent = issues.join(" · ");
  $("arm-recal").hidden = !locked;
  if (!locked) $("arm-recal").open = false;
  $("arm-pair").hidden = !both;
  $("both-mode").disabled = occupied || leader.starting;
  $("leader-box").hidden = mirror;
  $("arm-source").disabled = occupied || leader.starting;
  for (const radio of document.querySelectorAll("input[name=arm-target]")) radio.disabled = leader.starting;
  const routeText = route === "mirror" ? "routeMirror" : route === "usb" ? (both ? "routeUSB2" : "routeUSB") : (both ? "routeRobot2" : "routeRobot");
  const lead = route === "mirror" ? pickLeader("right") : route === "robot" && !both ? pickLeader(side) : null;
  $("arm-route").textContent = lead ? t(route === "mirror" ? "manual.routeMirrorL" : "manual.routeRobotL", {arm:armLabel(side), leader:leaderName(lead)})
    : t("manual." + routeText, {arm:armLabel(side)});
  const button = $("arm-follow");
  // A second independent Jetson leader may join an already-running single side.
  const canAddSide = both && route === "robot" && !following() && !leader.on &&
    jobRunning("teleop_right") !== jobRunning("teleop_left");
  button.hidden = occupied && !canAddSide;
  $("arm-route").hidden = button.hidden;
  button.disabled = !allowed || leader.starting || (route === "usb" && leader.on) || (route === "mirror" && leader.on);
  button.textContent = t(leader.starting ? "manual.waiting" : route !== "usb" ? "manual.start" : both ? "manual.connect2" : "manual.connect");
  const paired = both && jobRunning("teleop_right") && jobRunning("teleop_left");
  for (const stop of document.querySelectorAll("[data-stop-arm]")) {
    const key = stop.dataset.stopArm;
    const active = key === "usb" ? leader.on : key === "mirror" ? following() : key === "both" ? paired : !paired && jobRunning("teleop_" + key);
    stop.hidden = !active;
    stop.disabled = !me;
    stop.textContent = t("manual.stop", {arm:armLabel(key === "usb" ? leader.side : key === "mirror" ? "both" : key)});
  }
  const using = Object.entries(r?.leader_of || {}).map(([job, l]) => t("leader.inuse", { leader:leaderName(l), arm:armLabel(job === "relay" ? "both" : job.replace("teleop_", "")) })).join(" · ");
  $("leader-st").textContent = leader.paused ? t("leader.paused") : leader.on ? t("leader.live", { arm:armLabel(leader.side), n:leader.ok, state:r?.bridge?.state || "…" })
    : using ? using
    : route === "usb" && !LeaderArm.supported() ? t(location.protocol === "https:" ? "leader.browser" : "leader.https", {url:`https://${location.host}`}) : "";
  $("arm-pose").hidden = both;
  for (const el of document.querySelectorAll("[data-pose]")) el.disabled = !allowed || both;
  $("torque-options").hidden = both;
  for (const el of document.querySelectorAll("[data-release]")) {
    el.hidden = el.dataset.release !== side;
    // Torque-off is also available to an operator when the left arm is calibration-locked.
    el.disabled = !me || !r || el.hidden;
  }
}
for (const radio of document.querySelectorAll("input[name=arm-target]")) radio.addEventListener("change", () => {
  $("torque-options").open = false;
  renderManual();
});
for (const id of ["arm-source","both-mode"]) $(id).addEventListener("change", renderManual);
$("arm-follow").addEventListener("click", () => {
  const target = armTarget(), route = armRoute(target);
  if ($("arm-follow").disabled || $("arm-follow").hidden) return;
  if (route === "mirror") send({ t: "follow", on: true });
  else if (route === "usb") { leader.side = target; leaderStart(); }
  else for (const side of target === "both" ? ["right","left"] : [target]) {
    if (!jobRunning("teleop_" + side)) send({ t: "teleop", side, on: true });
  }
});
for (const btn of document.querySelectorAll("[data-stop-arm]")) btn.addEventListener("click", () => {
  const key = btn.dataset.stopArm;
  if (key === "usb") leaderStop("");
  else if (key === "mirror") send({ t: "follow", on: false });
  else for (const side of key === "both" ? ["right","left"] : [key]) send({ t: "teleop", side, on: false });
});
for (const btn of document.querySelectorAll("[data-pose]")) btn.addEventListener("click", () => {
  send({ t: "arm", side: armTarget(), action: btn.dataset.pose });
});
for (const btn of document.querySelectorAll("[data-release]")) Kiro.holdButton(btn, () =>
  Kiro.confirmSend(send, "arm:release", { t: "arm", side: btn.dataset.release, action: "release" }));

// Tabs in the dock: Drive, Arms, Voice, System. The last one used is remembered.
function showTab(name) {
  for (const b of document.querySelectorAll(".tabs [data-tab]")) {
    const on = b.dataset.tab === name;
    b.classList.toggle("on", on);
    b.setAttribute("aria-selected", on ? "true" : "false");
    b.tabIndex = on ? 0 : -1;
  }
  for (const p of document.querySelectorAll(".panel[data-panel]")) {
    const on = p.dataset.panel === name;
    p.classList.toggle("on", on);
    p.setAttribute("aria-hidden", on ? "false" : "true");
  }
  try { localStorage.setItem("kiro-tab", name); } catch (e) { /* ignore */ }
}
for (const b of document.querySelectorAll(".tabs [data-tab]")) b.addEventListener("click", () => showTab(b.dataset.tab));
const tablist = document.querySelector(".tabs");
if (tablist) tablist.addEventListener("keydown", (e) => {
  const tabs = [...tablist.querySelectorAll("[role=tab]")];
  const i = tabs.indexOf(document.activeElement);
  if (i < 0) return;
  let n = i;
  if (e.key === "ArrowRight") n = (i + 1) % tabs.length;
  else if (e.key === "ArrowLeft") n = (i + tabs.length - 1) % tabs.length;
  else if (e.key === "Home") n = 0;
  else if (e.key === "End") n = tabs.length - 1;
  else return;
  e.preventDefault();
  showTab(tabs[n].dataset.tab);
  tabs[n].focus();
});
let startTab = "drive";
try { startTab = localStorage.getItem("kiro-tab") || "drive"; } catch (e) { /* ignore */ }
if (location.hash === "#voice" || location.hash === "#arms") startTab = location.hash.slice(1);   // sent here from the http page (microphone, USB)
showTab(document.querySelector(`.panel[data-panel="${startTab}"]`) ? startTab : "drive");

/* A dot on a tab: green when something there runs, amber when something there failed. */
function tabDot(name, busy, alert) {
  const b = document.querySelector(`.tabs [data-tab="${name}"]`);
  if (!b) return;
  b.classList.toggle("busy", !!busy && !alert);
  b.classList.toggle("alert", !!alert);
}

// Folded sections remember whether they were open
for (const d of document.querySelectorAll("details.fold")) {
  try { d.open = localStorage.getItem("kiro-open-" + d.id) === "1"; } catch (e) { /* ignore */ }
  d.addEventListener("toggle", () => { try { localStorage.setItem("kiro-open-" + d.id, d.open ? "1" : "0"); } catch (e) { /* ignore */ } });
}

const holdButton = (el, action) => Kiro.holdButton(el, action);
holdButton($("shutdown"), () => Kiro.confirmSend(send, "system:shutdown", { t: "system", action: "shutdown" }));
holdButton($("reboot"), () => Kiro.confirmSend(send, "system:reboot", { t: "system", action: "reboot" }));

function showNote(text, isError) {
  if (!text || (!isError && Kiro.serverText(text) === t("err.gotcontrol"))) return;
  const known = { ...MAP_NOTES, "LEFT_BLOCKED": "arm.leftblocked", "TWO_ARM": "fm.noplay.both", "LEFT_ARM": "fm.noplay.left", "NO_FIT": "fm.noplay.other",
    "LIDAR_MISSING": "base.nolidar", "WHEELS_IN_USE": "base.inuse", "NO_MIC": "voice.nomic" };
  const n = $("note");
  n.textContent = known[text] ? t(known[text]) : Kiro.serverText(text);
  n.className = "note" + (isError ? " err" : "");
  clearTimeout(noteTimer);
  noteTimer = setTimeout(() => { n.textContent = ""; n.className = "note"; renderHintNote(); }, 5000);
}

function renderHintNote() { /* the PIN is not shown on the page */ }

// -------------------------------------------------------------------- render
function renderLink() {
  Kiro.renderLink(state.open, state.rtt);
}

function render() {
  const s = state.server;
  const me = isOperator();
  applyStrings();
  for (const b of document.querySelectorAll(".lang button")) b.classList.toggle("on", b.dataset.lang === LANG);
  renderLink();


  $("backend").textContent = s ? t(s.backend === "ros" ? "be.ros" : "be.mock") : "...";
  Kiro.renderBattery(state.open && state.robot && state.robot.battery);
  const op = $("opstat");
  op.textContent = !s || !s.operator ? t("op.none") : me ? t("ui.self") : t("op.other", { name: s.operator.name });
  op.className = me ? "accent" : "";

  $("take-box").hidden = me;
  $("held-box").hidden = !me;
  $("take").disabled = !s;
  renderHintNote();

  const es = $("estop");
  const stopped = !!s && s.estop;
  es.classList.toggle("on", stopped);
  $("estop-label").textContent = stopped ? t("estop.stopped") : t("estop");
  es.setAttribute("aria-pressed", stopped ? "true" : "false");
  if ($("estop-release")) $("estop-release").hidden = !(stopped && me);

  const banner = $("banner");
  const fold = state.robot && state.robot.estop_fold;   // after E-STOP the arms fold home by themselves
  const foldText = fold ? " " + t(fold === "pending" ? "banner.fold.pending" : "banner.fold.running") : "";
  if (!state.open) {
    banner.hidden = false; banner.className = "banner";
    banner.textContent = t("banner.offline");
  } else if (stopped) {
    banner.hidden = false; banner.className = "banner stop";
    banner.textContent = t("banner.estop", { by: s.estop_by ? t("banner.estop.by", { name: s.estop_by }) : "" }) +
      t(me ? "banner.estop.op" : "banner.estop.viewer") + foldText;
  } else if (fold) {
    banner.hidden = false; banner.className = "banner";
    banner.textContent = foldText.trim();
  } else {
    banner.hidden = true;
  }

  for (const axis of ["vx", "vy", "wz"]) {
    const command = s?.cmd?.[axis];
    const measured = s?.odom?.[axis];
    $(axis).textContent = Number.isFinite(command) ? command.toFixed(2) : "—";
    $("odom-" + axis).textContent = Number.isFinite(measured) ? measured.toFixed(2) : "—";
  }

  // Obstacle stop of the server: on / off, and whether it is holding the robot right now
  const gd = (s && s.guard) || { on: false, lidar: false, block: [] };
  const held = gd.lost ? t("guard.lost")
    : gd.block && gd.block.length ? t("guard.held", { where: gd.block.map((d) => t("dir." + d)).join(", ") }) : "";
  const rob = state.robot || {};
  $("guard-sw").checked = !!gd.on && (s.backend !== "ros" || rob.obstacle_stop !== false);  // the page's stop and the robot's own lidar guard
  $("guard-st").textContent = !s ? "" : !gd.on ? t("guard.off") : gd.lost ? held : !gd.lidar ? t("guard.nolidar") : held || t("guard.on", { cm: Math.round((gd.stop_m || 0) * 100) });
  $("guard-st").className = "st grow" + (!s ? "" : gd.on && gd.lidar && !held ? " live" : " warn");
  const rg = state.robot && state.robot.voice && state.robot.voice.guard;  // the old lidar guard on the robot (gamepad, voice, page)
  $("guard-note").textContent = !s ? "" : !$("guard-sw").checked ? t("guard.offnote") : gd.lost ? t("guard.lostnote")
    : s.backend === "ros" && rob.lidar_measured === false ? t("guard.unmeasured") : !gd.lidar ? t("guard.nolidarnote")
    : rg && jobRunning("base") ? t("guard.robot", { st: rg }) : "";

  const hint = !state.open ? t("link.offline") : !me ? t("hint.viewer") : stopped ? t("hint.estop") : s.need_neutral ? t("hint.neutral")
    : held ? held
    : navOn() ? (s.odom && !mapAlone() ? "" : t("st.nowheels"))
    : (s.base_stopped || (!jobRunning("base") && s.backend === "ros")) ? t("hint.nobase")
    : state.robot && state.robot.wheels === "off" ? t("st.nowheels") : "";
  $("hint").textContent = hint;
  $("hint").hidden = !hint;
  $("hint").classList.toggle("warn", !!hint && me);
  $("stick-move").classList.toggle("off", !me || stopped || !!s?.base_stopped);
  $("stick-turn").classList.toggle("off", !me || stopped || !!s?.base_stopped);
  for (const el of document.querySelectorAll("[data-op]")) el.disabled = !me;

  const o = s && s.odom;
  $("pose").textContent = o ? t("pose", { x: o.x.toFixed(2), y: o.y.toFixed(2), th: Math.round(o.th * 180 / Math.PI) }) : "";
  document.title = t("title.control");
  $("ver").textContent = s ? t("foot.ver", { v: s.version, n: t(s.clients === 1 ? "devices.one" : "devices.many", { n: s.clients }) }) : "";
  drawMap();
  renderRobot();
  showNav(s);
}

/* The live map: is so101_nav on, is E-STOP on */
function showNav(s) {
  showMapCard(); showAutoBar(); showDepth();
  document.querySelector(".views .dot").hidden = !(s && s.nav);
  navmap.estop = !!s && s.estop;
  navmap.text();
  if (navmap.isBig) placeBig();
}

/* Stop meter: each stop with its test item and pass limit (robot_server/stopmeter.py), newest first. */
function renderStops(rows) {
  const tm = (ts) => new Date(ts * 1000).toLocaleTimeString([], { hour12: false });
  const num = (v, d = 2) => (v == null ? "-" : Number(v).toFixed(d));
  const body = rows.slice().reverse().map((x) => {
    const unit = x.meter === "arm" ? "°" : " cm";
    const ok = x.state === "measuring" ? t("stops.measuring") : x.state === "timeout" ? t("stops.timeout") : x.ok == null ? "" : x.ok ? "✓" : "✗";
    const cls = x.ok === true ? "go" : x.ok === false ? "no" : "";
    return `<tr><td>${tm(x.ts)}</td><td>${esc(x.test || "")}</td><td title="${esc(x.detail)}">${esc(t("stops.k." + x.kind))}</td>
      <td>${num(x.cmd_s)}</td><td>${num(x.still_s)}</td><td>${x.dist == null ? "-" : num(x.dist, 1) + unit}</td>
      <td>${x.creep ? num(x.creep, 1) + unit : "0"}</td><td class="${cls}">${esc(ok)}</td></tr>`;
  }).join("");
  const head = ["time", "test", "what", "cmd", "still", "dist", "creep", "ok"].map((k) => `<th>${esc(t("stops.h." + k))}</th>`).join("");
  const html = rows.length ? `<tr>${head}</tr>${body}` : `<tr><td class="mute">${esc(t("stops.none"))}</td></tr>`;
  const el = $("stops");
  if (el.dataset.html !== html) { el.innerHTML = html; el.dataset.html = html; }
}

/* Why a job ended, shown only when it was a surprise (not when we stopped it): its USB board went away,
   something killed it (an arm then keeps its torque), or it failed (its last lines). */
function failTail(el, job) {
  const why = job && !job.running ? job.why : null;
  const failed = why === "USB_LOST" || why === "KILLED" || why === "ERROR";
  el.hidden = !failed;
  if (failed) {
    const head = t("why." + why, { name: job.label || job.name });
    el.textContent = why === "ERROR" ? head + "\n" + job.tail.slice(-5).join("\n") : head;
  }
  return failed;
}

function renderRobot() {
  renderCams();
  Kiro.renderBattery(state.open && state.robot && state.robot.battery);
  const r = state.robot;
  if (!r) { renderManual(); return; }
  const me = isOperator();
  const s = state.server;
  const estop = !!(s && s.estop);
  const J = jobs();

  // Base
  const baseOn = jobRunning("base");
  setBtn($("base-btn"), t(baseOn ? "btn.stop" : "btn.start"), baseOn ? "ri-stop-fill" : "ri-play-fill");
  $("base-btn").classList.toggle("on", baseOn);
  const be = $("base-err");
  if (failTail(be, J.base)) be.textContent = t("base.exited", { code: J.base.code }) + "\n" + J.base.tail.slice(-5).join("\n");
  else if (baseOn && r.wheels === "off") { be.hidden = false; be.textContent = t("base.nowheels"); }
  $("base-st").textContent = baseOn ? (r.wheels === "off" ? t("st.nowheels") : r.wheels === "ok" ? t("st.on") : t("st.starting")) : "";
  if (be.hidden && baseOn && r.base_guard === "pass" && r.obstacle_stop) { be.hidden = false; be.textContent = t("base.pass"); }
  const rates = s && s.rates, br0 = $("base-rates");   // test R2: wheel odometry back to 20 Hz after a restart
  br0.hidden = !(baseOn && rates);
  if (!br0.hidden) br0.textContent = rates.odom_age != null && rates.odom_age > 1 ? t("base.noodom", { s: Math.round(rates.odom_age) })
    : t("base.rates", { odom: Math.round(rates.odom_hz), scan: Math.round(rates.scan_hz) });
  $("base-st").className = "st" + (baseOn && r.wheels === "ok" ? " live" : "");
  if (navOn() && !baseOn) { $("base-st").textContent = mapAlone() ? "" : t(mapJob().on ? "base.map" : "base.nav"); be.hidden = true; }   // the live map, or a run from a terminal

  const b = r.health?.boards || {};
  const armJobs = ["teleop_right", "teleop_left", "arm_right", "arm_left", "bridge", "record"].map((n) => J[n]).filter(Boolean);
  const anyArm = armJobs.some((j) => j.running);
  $("arms-st").textContent = anyArm ? t("st.busy") : "";
  $("arms-st").className = "st" + (anyArm ? " live" : "");
  const lastArm = armJobs.sort((a, c) => (c.ended || 1e12) - (a.ended || 1e12) || c.started - a.started)[0];
  failTail($("arms-err"), lastArm);

  // Leader arm on this laptop, and the wave
  const br = r.bridge || {};
  if (leader.on && br.running && br.mode === "leader") leader.sawRunning = true;
  if (leader.on && estop) leaderStop(t("hint.estop"));
  else if (leader.on && leader.paused && me) {        // control taken back after a lost link: carry on from the arm's pose
    leader.paused = false; leader.sawRunning = false;
    send({ t: "leader", on: true, side: leader.side });
  } else if (leader.on && !leader.paused && (!me || (leader.sawRunning && !br.running))) leaderStop("");
  renderManual();

  // Voice
  const vOn = jobRunning("voice");
  // The page's microphone ends with the voice program, E-STOP, or losing control
  if (mic.on && vOn) mic.sawVoice = true;
  if (mic.on && ((mic.sawVoice && !vOn) || !me || (state.server && state.server.estop) || (r.voice_mic && r.voice_mic !== "device" && vOn))) micStop();
  const listening = vOn && listeningHere();
  setBtn($("voice-btn"), t(listening ? "voice.stoplisten" : "voice.listen"), listening ? "ri-mic-off-fill" : "ri-mic-fill");
  $("voice-btn").classList.toggle("on", listening);
  // Is the sound arriving at the robot? (the server counts it)
  const rx = r.voice_rx || {};
  $("voice-rx").hidden = !mic.on || !r.voice_rx;   // an older server does not report it
  $("voice-rx").textContent = rx.age != null && rx.age < 2 ? t("voice.rxok") : t("voice.rxnone");
  $("voice-rx").className = "small " + (rx.age != null && rx.age < 2 ? "ok" : "err");
  for (const b of document.querySelectorAll("[data-vmic]")) {
    b.classList.toggle("on", b.dataset.vmic === voiceMic);
    b.disabled = !me;
  }
  $("mic-level").hidden = !mic.on;
  $("voice-nobase").hidden = !(vOn && !jobRunning("base") && !navOn() && state.server && state.server.backend === "ros");
  const insecure = voiceMic === "device" && !window.isSecureContext;
  $("voice-https").hidden = !insecure;
  const secureVoice = Kiro.httpsUrl(`https://${location.host}${location.pathname}#voice`);
  if (secureVoice) $("voice-https-go").href = secureVoice;
  $("voice-st").textContent = vOn ? (r.voice_lang || "ko").toUpperCase() : "";
  for (const b of document.querySelectorAll("[data-vstep]")) {
    b.classList.toggle("on", b.dataset.vstep === voiceStep);
    b.disabled = !me;
  }
  for (const b of document.querySelectorAll("[data-vlang]")) {
    b.classList.toggle("on", b.dataset.vlang === voiceLang);
    b.disabled = !me || (b.dataset.vlang === "en" && !(r.voice_models || []).some((m) => m.includes("-en-")));
  }
  $("voice-st").className = "st" + (vOn ? " live" : "");
  $("voice-on").hidden = !vOn;
  // The phrases the voice program knows (old voice_cmd.py PHRASES): a single direction word alone does not move
  const say = (VOICE_SAY[voiceLang] || VOICE_SAY.ko).map((w) => `<span${w === VOICE_SAY[voiceLang][VOICE_SAY[voiceLang].length - 1] ? ' class="stop"' : ""}>${esc(w)}</span>`).join("");
  if ($("voice-say").dataset.html !== say) { $("voice-say").innerHTML = say; $("voice-say").dataset.html = say; }
  $("voice-text").textContent = (r.voice && r.voice.text) || "-";
  // The voice node's own record, newest first: what it heard (with confidence) and what it did, with the time
  const vlog = ((r.voice && r.voice.log) || []).slice().reverse();
  const vhtml = vlog.map((e) => {
    const d = new Date(e.ts * 1000), cls = /^\[(실행|완료)\]/.test(e.text) ? "go" : /^\[(무시|중단|취소|오류)\]/.test(e.text) ? "no" : "";
    const tm = d.toLocaleTimeString([], { hour12: false }) + "." + String(d.getMilliseconds()).padStart(3, "0").slice(0, 1);
    return `<li><time>${tm}</time><span class="${cls}">${esc(e.text)}</span></li>`;
  }).join("");
  renderStops(r.stops || []);
  const vl = $("voice-log");
  if (vl.dataset.html !== vhtml) { vl.innerHTML = vhtml; vl.dataset.html = vhtml; }
  const noEn = voiceLang === "en" && !(r.voice_models || []).some((m) => m.includes("-en"));
  $("voice-note").hidden = vOn || !noEn;
  $("voice-note").textContent = noEn ? t("voice.koonly") : "";
  renderQuick();

  // One picker: installed models, plus the built-in demo. Run uses Once or Loop.
  const sk = J.skill;
  const series = r.skill_series;            // repeat: runs left, and the pause in between (no program runs then)
  const skillOn = jobRunning("skill") || !!series;
  const demoOn = jobRunning("demo");
  const waveOn = r.bridge?.mode === "wave" && !!r.bridge.running;
  const running = skillOn || demoOn;
  const models = r.models || [];
  const camOk = (k) => ((r.cams || []).find((c) => c.key === k) || {}).present;
  const camLabel = (k) => (STRINGS.en["cam." + k] ? t("cam." + k) : k);
  if (series && series.name) skillPick = series.name;
  else if (demoOn) skillPick = DEMO;
  if (skillPick !== DEMO && skillPick !== WAVE && !models.some((m) => m.name === skillPick)) skillPick = (models.find((m) => m.playable !== false) || models[0] || {}).name || DEMO;
  const pick = $("skill-pick");
  const opts = `<option value="${WAVE}">${esc(t("skill.waveopt"))}</option><option value="${DEMO}">${esc(t("skill.demoopt"))}</option>`
    + models.map((m) => `<option value="${esc(m.name)}">${esc(m.name)} · ${esc(String(m.type).toUpperCase())}</option>`).join("");
  if (pick.dataset.html !== opts) { pick.innerHTML = opts; pick.dataset.html = opts; }
  if (skillPick) pick.value = skillPick;
  pick.disabled = running || waveOn;
  const demoPick = pick.value === DEMO, wavePick = pick.value === WAVE;
  const m = demoPick || wavePick ? null : models.find((x) => x.name === pick.value);
  const need = m ? (m.cams.length ? m.cams : ["top", "right_wrist"]) : [];
  const lacking = need.filter((k) => !camOk(k));
  const noplay = !!(m && m.playable === false);
  const blocked = !me || estop || (!demoPick && !wavePick && (!m || noplay));   // a missing camera gets a black picture
  const play = $("skill-play");
  play.disabled = running ? !me : blocked || waveOn;
  play.classList.toggle("on", running);
  play.classList.toggle("primary", !running && !play.disabled);
  setBtn(play, t(running ? "skill.stop" : "skill.run"), running ? "ri-stop-fill" : "ri-play-fill");
  for (const btn of $("skill-mode").querySelectorAll("[data-runmode]")) btn.disabled = running;
  const modeOn = document.querySelector("#skill-mode .on") || $("skill-mode").querySelector("[data-runmode=once]");
  if (modeOn && !modeOn.classList.contains("on")) modeOn.classList.add("on");
  const looping = modeOn && modeOn.dataset.runmode === "loop";
  $("skill-mode").hidden = wavePick;
  $("skill-loopfields").hidden = !looping || wavePick;
  $("skill-adv").hidden = demoPick || wavePick;
  $("skill-repeat").disabled = $("skill-pause").disabled = $("skill-secs").disabled = running;
  $("skill-empty").hidden = models.length > 0;
  $("skill-how").hidden = models.length > 0;
  const armK = m && { both: "rec.arm.both", left: "rec.arm.left", right: "rec.arm.right" }[m.arms];
  const why = !m ? "" : m.block === "cams" ? t("skill.badcam", { cams: m.cams.join(", ") })
    : noplay ? t("fm.noplay." + m.arms)
    : lacking.length ? t("skill.nocam", { cams: lacking.map(camLabel).join(", ") }) : "";
  // The first ~40 s of a run: countdown, then the model loads. Say so, or people press Stop before the arm moves.
  const skJob = J.skill, now = (r.health && r.health.t) || Date.now() / 1000;
  const loading = !!(skJob && skJob.running && now - skJob.started < 45);
  const prog = [series ? t(series.waiting ? "skill.waiting" : "skill.runof", { n: series.run, of: series.of, s: Math.round(series.pause) }) : "",
    loading && !(series && series.waiting) ? t("skill.loading.short") : ""].filter(Boolean).join(" · ");
  const demoJob = J.demo;
  const demoLine = demoOn && demoJob ? (demoJob.tail || []).slice().reverse().find((l) => /^run \d+ of \d+/.test(l)) : "";
  const plan = skillNums();
  const when = plan.repeat > 1 ? t("skill.status.loop", { n: plan.repeat, s: plan.pause }) : t("skill.status.once");
  let line = "", kind = "mute";
  if (skillOn && prog) { line = prog; kind = "accent"; }
  else if (skillOn) { line = t("skill.running"); kind = "accent"; }
  else if (demoOn) { line = demoLine ? t("demo.run", { run: demoLine.replace(/^run (\d+) of (\d+).*/, "$1/$2") }) : t("demo.starting"); kind = "accent"; }
  else if (waveOn) { line = t("wave.running"); kind = "accent"; }
  else if (why) { line = why; kind = "note err"; }
  else if (wavePick) line = t("wave.line");
  else if (demoPick) line = `${t("skill.demo.line")} · ${when}`;
  else if (m) line = `${t(armK || "skill.arm")} · ${need.map(camLabel).join(" + ")} · ${when}`;
  const status = $("skill-status");
  status.textContent = line;
  status.className = "small " + kind;
  $("skill-st").textContent = running ? t("st.on") : "";
  $("skill-st").className = "st" + (running ? " live" : "");
  failTail($("skill-tail"), sk);

  // System
  const h = r.health || {}, jt = h.jetson || {};
  $("sys-sum").textContent = [jt.temp != null ? `${jt.temp}°C` : null, jt.load != null && jt.cores ? `CPU ${Math.round(100 * jt.load / jt.cores)}%` : null,
    b.base && b.base.state === "ok" ? `${b.base.vmin} V` : null].filter(Boolean).join(" · ");
  const rows = [[t("h.jetson"), [jt.temp != null ? `${jt.temp}°C` : null, jt.mem != null ? `${t("h.mem")} ${jt.mem}%` : null,
    jt.disk != null ? `${t("h.disk")} ${jt.disk}%` : null].filter(Boolean).join(" · ")]];
  const names = { right_follower: `${t("arm.right")} ${t("arm.follower")}`, left_follower: `${t("arm.left")} ${t("arm.follower")}`,
    right_leader: `${t("arm.right")} ${t("arm.leader")}`, left_leader: `${t("arm.left")} ${t("arm.leader")}`, base: t("sec.base") };
  for (const [k, label] of Object.entries(names)) {
    const x = b[k];
    if (!x) continue;
    const v = x.state === "missing" ? esc(t("arm.missing")) : x.state === "busy" ? esc(t("h.inuse", { job: x.by })) :
      x.state === "silent" ? esc(t("arm.nopower")) : x.state === "ok" ? `<b>${esc(x.vmin ?? "-")} V</b> · ${esc(x.tmax ?? "-")}°C${x.alarm ? " · ALARM" : ""}` : esc(x.msg || x.state);
    rows.push([label, v]);
  }
  $("health").innerHTML = rows.map(([k, v]) => `<tr><th>${esc(k)}</th><td>${v}</td></tr>`).join("");

  for (const el of document.querySelectorAll("[data-op]")) if (el.id !== "wave-btn") el.disabled = !me;

  tabDot("drive", baseOn, !$("base-err").hidden);
  tabDot("arms", anyArm || running || leader.on, !$("arms-err").hidden || !$("skill-tail").hidden);
  tabDot("voice", vOn, false);
  tabDot("system", jobRunning("wizard"), Object.values(b).some((x) => x && x.alarm));
}

// ------------------------------------------------------------------ cameras
/* A stock photo identifies an unavailable main feed. Wrist views report their own status. */
function renderCams() {
  const cams = (state.robot && state.robot.cams) || [];
  const mockCamera = c => c?.simulated ?? (state.server?.backend === "mock");
  $("demo-camera-option").hidden = !mockCamera(cams.find(c => c.key === "top"));
  for (const view of document.querySelectorAll(".view[data-cam]")) {
    const key = view.dataset.cam;
    const c = cams.find((x) => x.key === key);
    const isDemoPhoto = key === "top" && mockCamera(c) && !$("show-demo-camera").checked;
    let reason = "";
    if (!state.open) reason = "link.offline";
    else if (key !== "top" && !$("wrist-cameras").open) reason = "b.cams.off";
    else if (!c) reason = "cam.notconfigured";
    else if (!c.present) reason = "cam.notconnected";
    else if (c.paused_by) reason = key === "top" && mapJob().on ? "cam.indepth" : "cam.inuse";   // the depth camera has the USB share
    else if (isDemoPhoto) reason = "ui.simView";
    Kiro.cameraFrame(view, key, reason, c?.error, c);
    const title = view.querySelector(".tagtext");
    if (title && key === "top") title.textContent = t(mockCamera(c) && !reason ? "ui.simView" : "cam.top");
    const tag = view.querySelector(":scope > .tag");
    tag.title = c?.auto ? `${t("cam.auto")} ${c.auto}` : "";
  }
}

/* Top-down view. The robot stays in the middle; forward is up. */
function drawMap() {
  const c = $("map");
  const dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return;
  if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
    c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
  }
  const g = c.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  const s = state.server;
  const o = (s && s.odom) || { x: 0, y: 0, th: 0 };
  const S = PX_PER_M;
  const sx = (wy) => w / 2 - (wy - o.y) * S;
  const sy = (wx) => h / 2 - (wx - o.x) * S;

  const step = 0.5 * S;
  g.strokeStyle = C.line; g.lineWidth = 1; g.beginPath();
  for (let x = ((w / 2 + o.y * S) % step + step) % step; x < w; x += step) { g.moveTo(x, 0); g.lineTo(x, h); }
  for (let y = ((h / 2 + o.x * S) % step + step) % step; y < h; y += step) { g.moveTo(0, y); g.lineTo(w, y); }
  g.stroke();

  const last = trail[trail.length - 1];
  if (last && Math.hypot(o.x - last.x, o.y - last.y) > 1.5) trail.length = 0;
  if (!last || Math.hypot(o.x - last.x, o.y - last.y) > 0.02) { trail.push({ x: o.x, y: o.y }); if (trail.length > 600) trail.shift(); }
  if (trail.length > 1) {
    g.strokeStyle = ACC; g.lineWidth = 1.5; g.beginPath();
    trail.forEach((p, i) => (i ? g.lineTo(sx(p.y), sy(p.x)) : g.moveTo(sx(p.y), sy(p.x))));
    g.lineTo(w / 2, h / 2); g.stroke();
  }

  g.save(); g.translate(w / 2, h / 2); g.rotate(-o.th);
  // lidar points, robot frame (x forward = up, y left = left). Hidden when older than 1 s.
  const sc = state.scan && performance.now() - state.scan.at < 1000 ? state.scan : null;
  $("scan-src").textContent = sc ? (sc.src === "mock" ? t("scan.mock") : t("scan.live")) : "";
  if (sc) {
    g.fillStyle = C.ink;
    const xy = sc.xy;
    for (let i = 0; i < xy.length; i += 2) g.fillRect(-xy[i + 1] / 100 * S - 1, -xy[i] / 100 * S - 1, 2, 2);
  }
  const L = 0.45 * S, W = 0.35 * S;
  const stop = s && s.estop;
  g.fillStyle = C.panel; g.strokeStyle = stop ? C.stop : ACC; g.lineWidth = 1.5;
  g.fillRect(-W / 2, -L / 2, W, L); g.strokeRect(-W / 2, -L / 2, W, L);
  g.fillStyle = g.strokeStyle; g.beginPath(); g.moveTo(0, -L / 2 + 3); g.lineTo(-5, -L / 2 + 11); g.lineTo(5, -L / 2 + 11); g.closePath(); g.fill();
  const cmd = s ? s.cmd : { vx: 0, vy: 0 };
  const ax = -cmd.vy * S * 3, ay = -cmd.vx * S * 3, al = Math.hypot(ax, ay);
  if (al > 3) {
    g.strokeStyle = ACC; g.fillStyle = ACC; g.lineWidth = 2;
    g.beginPath(); g.moveTo(0, 0); g.lineTo(ax, ay); g.stroke();
    const a = Math.atan2(ay, ax);
    g.beginPath(); g.moveTo(ax, ay); g.lineTo(ax - 7 * Math.cos(a - 0.5), ay - 7 * Math.sin(a - 0.5));
    g.lineTo(ax - 7 * Math.cos(a + 0.5), ay - 7 * Math.sin(a + 0.5)); g.closePath(); g.fill();
  }
  g.restore();
}
window.addEventListener("resize", drawMap);

// ------------------------------------------------- quick and typed commands
/* Sent to the old voice node (/voice/say) in the language it was started with. */
const QUICK = {
  ko: { fwd: "앞으로 가", back: "뒤로 가", left: "왼쪽 으로 가", right: "오른쪽 으로 가", rotl: "좌회전", rotr: "우회전", stop: "멈춰" },
  en: { fwd: "go forward", back: "go back", left: "go left", right: "go right", rotl: "turn left", rotr: "turn right", stop: "stop" },
};
const QUICK_GRID = ["rotl", "fwd", "rotr", "left", "stop", "right", "", "back", ""];

function renderQuick() {
  const me = isOperator();
  const ok = me && jobRunning("voice") && !(state.server && state.server.estop);
  const html = QUICK_GRID.map((k) => k ? `<button type="button" class="btn${k === "stop" ? " stopq" : ""}" data-q="${k}" ${ok || (k === "stop" && me) ? "" : "disabled"}>${t("q." + k)}</button>`
    : `<span class="gap"></span>`).join("");
  const box = $("quick");
  if (box.dataset.html !== html + LANG) {
    box.innerHTML = html; box.dataset.html = html + LANG;
    for (const b of box.querySelectorAll("[data-q]")) b.addEventListener("click", () => {
      const lang = (state.robot && state.robot.voice_lang) || "ko";
      send({ t: "say", text: QUICK[lang][b.dataset.q] });
    });
  }
}
$("say-box").addEventListener("submit", (e) => {
  e.preventDefault();
  const v = $("say-text").value.trim();
  if (v) send({ t: "say", text: v });
  $("say-text").value = ""; $("say-text").blur();
});

// ------------------------------------------------- leader arm on this laptop
/* Plug the leader arm into this laptop's USB and press the button. The browser finds the
 * servo board, reads the six joints 30 times per second and sends them to the robot, which
 * moves the follower arm through the old twin_bridge (limits, speed ramp, hold on silence). */
const leader = { starting: false, arms: {}, on: false, side: "right", ok: 0, fail: 0, sawRunning: false, paused: false };
// Leader arm(s) plugged into this laptop: right, left, or both (two leaders). Each moves the arm of its own side.
const FEETECH_FILTERS = () => FEETECH_VENDORS.map((v) => ({ usbVendorId: v }));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/* Every board this browser may use (granted before) where six servos answer: the leader arms on this laptop. */
async function grantedLeaders() {
  const out = [];
  for (const port of (await navigator.serial.getPorts()).filter((p) => FEETECH_VENDORS.includes(p.getInfo().usbVendorId))) {
    const arm = new LeaderArm(port);
    try { await arm.open(); } catch (e) { continue; }
    if (await arm.readPositions()) out.push(arm); else await arm.close();
  }
  return out;
}
const closeAll = async (arms) => { for (const a of arms) await a.close(); };

/* Two leaders look the same to the browser. The person moves the RIGHT one a little: the board that moves is
 * the right leader, the other one the left. Returns { right: arm, left: arm } or null (nothing moved). */
async function whichIsWhich(arms, side) {
  showNote(t("leader.wiggle." + side));
  const p0 = [];
  for (const a of arms) p0.push(await a.readPositions());
  const moved = arms.map(() => 0);
  const end = performance.now() + 15000;
  while (performance.now() < end) {
    for (let i = 0; i < arms.length; i++) {
      const p = await arms[i].readPositions();
      if (p && p0[i]) moved[i] = Math.max(moved[i], p.slice(0, 5).reduce((sum, v, j) => sum + Math.abs(v - p0[i][j]), 0));
    }
    const best = moved.indexOf(Math.max(...moved));
    const rest = Math.max(0, ...moved.filter((_, i) => i !== best));
    if (moved[best] > 150 && moved[best] > 3 * rest) {
      const other = arms.find((_, i) => i !== best);
      showNote(t("leader.found"));
      return side === "left" ? { left: arms[best], right: other } : { right: arms[best], left: other };
    }
    await sleep(50);
  }
  return null;
}

async function leaderStart() {
  if (!window.isSecureContext) {               // http: browsers block USB. Same robot, the https page, Arms tab.
    location.href = `https://${location.host}${location.pathname}#arms`;
    return;
  }
  if (!LeaderArm.supported()) {
    showNote(t(location.protocol === "https:" ? "leader.browser" : "leader.https", { url: `https://${location.host}` }), true);
    return;
  }
  if (leader.starting || leader.on) return;
  leader.starting = true;
  renderManual();
  const sides = leader.side === "both" ? ["right", "left"] : [leader.side];
  try {
    let arms = await grantedLeaders();
    if (arms.length < sides.length) {          // the browser's list: pick (another) leader arm's USB port
      await closeAll(arms);
      await navigator.serial.requestPort({ filters: FEETECH_FILTERS() });
      arms = await grantedLeaders();
      if (arms.length < sides.length) {
        await closeAll(arms);
        if (arms.length) showNote(t("leader.picksecond")); else showNote(t("leader.noservos"), true);
        return;
      }
    }
    let map;
    if (arms.length === 1) map = { [sides[0]]: arms[0] };
    else {
      map = await whichIsWhich(arms.slice(0, 2), sides[0]);
      await closeAll(arms.slice(2));
      if (!map) { await closeAll(arms.slice(0, 2)); showNote(t("leader.nomove." + sides[0]), true); return; }
      if (sides.length === 1) {                // one arm wanted: let the other leader go
        const other = sides[0] === "right" ? "left" : "right";
        await map[other].close();
        delete map[other];
      }
    }
    if (!isOperator() || state.server?.estop || (leader.side !== "right" && !state.robot?.left_arm_ok)) {
      await closeAll(Object.values(map));
      return;
    }
    Object.assign(leader, { arms: map, on: true, ok: 0, fail: 0, sawRunning: false });
    send({ t: "leader", on: true, side: leader.side });
    renderRobot();
    leaderLoop();
  } catch (e) {
    if (e && e.name !== "NotFoundError") showNote(String((e && e.message) || e), true);   // NotFoundError = chooser closed
  } finally {
    leader.starting = false;
    renderManual();
  }
}

async function leaderLoop() {
  while (leader.on) {
    const t0 = performance.now();
    const list = Object.entries(leader.arms);
    if (!list.length) return;
    for (const [side, arm] of list) {          // each leader for the arm of its own side
      let pos = null;
      try { pos = await arm.readPositions(); } catch (e) { leaderStop(t("leader.lost")); return; }
      if (pos) {
        leader.ok++; leader.fail = 0;
        if (isOperator()) send({ t: "leader_pos", side, raw: pos });
      } else if (++leader.fail > 15 * list.length) { leaderStop(t("leader.lost")); return; }
    }
    const wait = 33 - (performance.now() - t0);
    if (wait > 0) await sleep(wait);
  }
}

async function leaderStop(reason) {
  const was = leader.on;
  leader.on = false; leader.paused = false;
  if (was) send({ t: "leader", on: false, side: leader.side });
  const arms = Object.values(leader.arms);
  leader.arms = {};
  await closeAll(arms);
  if (reason) showNote(reason, true);
  renderRobot();
}
if (LeaderArm.supported()) navigator.serial.addEventListener("disconnect", () => { if (leader.on) leaderStop(t("leader.unplugged")); });

applyStrings();
render();
Kiro.bindLogin({ onReady: connect });
