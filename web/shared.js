"use strict";
/*
 * Shared by the control page, the dashboard, Studio and the battery page. One copy of the connection,
 * the emergency stop, escaping, and hold-to-confirm, so the three pages cannot drift.
 * Classic script: sets window.Kiro. No build, no network.
 */
(function () {
  const HOLD_MS = 2000;

  function esc(s) {
    return String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  }

  function deviceName() {
    try {
      let n = sessionStorage.getItem("kiro-name");
      if (!n) {
        const kind = /Mobi|Android|iPhone|iPad/.test(navigator.userAgent) ? "Phone" : "Laptop";
        n = kind + "-" + Math.random().toString(36).slice(2, 5).toUpperCase();
        sessionStorage.setItem("kiro-name", n);
      }
      return n;
    } catch (e) {
      return "Device";
    }
  }

  function typing(e) {
    const el = e.target;
    return el instanceof HTMLSelectElement || el instanceof HTMLTextAreaElement ||
      (el instanceof HTMLInputElement && ["password", "text", "number", "search", "email", "tel"].includes(el.type));
  }

  /* Space and Enter belong to the focused control (a button, a link, a field), not to driving. */
  function interactive(e) {
    const el = e.target;
    return !!(el && el.closest && el.closest("button, a, input, select, textarea, summary, [role=tab]"));
  }

  function httpsUrl(value) {
    try {
      const u = new URL(String(value || ""), location.href);
      return u.protocol === "https:" ? u.href : "";
    } catch (e) {
      return "";
    }
  }

  /* Known English server lines, shown in the page language. Unknown text is left as the server sent it.
     The English strings the tests look for are unchanged on the server. */
  /* "Right arm board restarted." The leaders by their colour: grey = right leader, yellow = left leader. */
  function boardText(code, role) {
    const part = t(role.endsWith("leader") ? "su.f." + role : "su.role." + role);
    return t("board." + code, { part });
  }

  function serverText(msg) {
    const s = String(msg ?? "");
    const wait = /^Too many wrong PINs\. Wait (\d+)/.exec(s);
    if (wait) return t("err.lockout", { s: wait[1] });
    const rules = [
      [/^Wrong PIN/, "err.pin"],
      [/^Log in first/, "err.login"],
      [/^Take control first/, "err.take"],
      [/^E-STOP is on/, "err.estop"],
      [/^Unlock the engineer tools first/, "err.engineer"],
      [/^Confirmation required/, "err.confirm"],
      [/^Only the operator can release/, "err.releaseop"],
      [/^Mock mode: the Jetson is not shut down/, "err.mockoff"],
      [/^Unknown action/, "err.unknown"],
      [/^You already have control/, "err.already"],
      [/^You are in control/, "err.gotcontrol"],
      [/^Engineer tools unlocked/, "err.engok"],
      [/^E-STOP released/, "err.estopoff"],
      [/^Engineer tools are off/, "err.engoff"],
    ];
    const names = /^CAM_NAMES:(.*)$/.exec(s);
    if (names) return t("skill.badcam", { cams: names[1] });
    const miss = /^MISSING:(.*)$/.exec(s);
    if (miss) return t("skill.missing", { files: miss[1] });
    const busy = /^CAM_BUSY:(.*)$/.exec(s);
    if (busy) return t("skill.cambusy", { cam: busy[1] });
    const board = /^BOARD_(RESTARTED|MOVE_PORT|NO_HELPER):(\w+)$/.exec(s);   // a hung servo board (board_fix.py)
    if (board) return boardText(board[1], board[2]);
    for (const [re, key] of rules) if (re.test(s)) return t(key);
    const who = /^(.*) is in control\.$/.exec(s);
    if (who) return t("err.busy", { name: who[1] });
    return s;
  }

  /* Hold for 2 seconds with a pointer or with Space / Enter. Letting go cancels. */
  function holdButton(el, action) {
    if (!el || el.dataset.kiroHold) return;
    el.dataset.kiroHold = "1";
    let timer = null, start = 0, raf = 0, active = false;
    const fill = () => el.querySelector(".fill");
    const reset = () => {
      active = false;
      clearTimeout(timer);
      cancelAnimationFrame(raf);
      timer = null;
      const f = fill();
      if (f) f.style.width = "0";
    };
    const begin = () => {
      if (el.disabled || active) return;
      active = true;
      start = performance.now();
      const step = () => {
        const f = fill();
        if (f) f.style.width = Math.min(100, (performance.now() - start) / HOLD_MS * 100) + "%";
        if (active) raf = requestAnimationFrame(step);
      };
      step();
      timer = setTimeout(() => { reset(); if (el.isConnected && !el.disabled) action(); }, HOLD_MS);
    };
    el.addEventListener("pointerdown", (e) => {
      if (el.disabled || (e.button != null && e.button !== 0)) return;
      try { el.setPointerCapture(e.pointerId); } catch (err) { /* already captured */ }
      begin();
    });
    for (const n of ["pointerup", "pointercancel", "lostpointercapture"]) el.addEventListener(n, reset);
    el.addEventListener("keydown", (e) => {
      if (e.repeat) return;
      if (e.key === " " || e.key === "Enter") { e.preventDefault(); e.stopPropagation(); begin(); }
    });
    el.addEventListener("keyup", (e) => {
      if (e.key === " " || e.key === "Enter") { e.preventDefault(); e.stopPropagation(); reset(); }
    });
    el.addEventListener("blur", reset);
    el.addEventListener("contextmenu", (e) => e.preventDefault());
  }

  /* Ask the server for a one-use token, then send the action. The answer is caught in connect(). */
  let pending = null;
  function confirmSend(send, action, payload) {
    pending = { action, payload, send };
    send({ t: "confirm", action });
  }

  function connect(opts) {
    let ws = null, open = false, soon = false, queue = [];
    function enqueue(obj) {
      if (!obj || obj.t === "drive" || obj.t === "ping") return;
      queue = queue.filter((m) => m.t !== obj.t);
      queue.push(obj);
      if (queue.length > 12) queue.shift();
    }
    const api = {
      send(obj) {
        if (open && ws && ws.readyState === 1) ws.send(JSON.stringify(obj));
        else enqueue(obj);   // a take or an E-STOP pressed while the socket is reconnecting is not dropped
      },
      socket() { return ws; },
      reconnect() { soon = true; try { if (ws) ws.close(); } catch (e) { /* already closing */ } },
    };
    function start() {
      soon = false;
      const proto = location.protocol === "https:" ? "wss" : "ws";
      const name = typeof opts.name === "function" ? opts.name() : opts.name;
      ws = new WebSocket(`${proto}://${location.host}/ws?name=${encodeURIComponent(name || "device")}`);
      ws.onopen = () => {
        open = true;
        const pending = queue;
        queue = [];
        for (const m of pending) ws.send(JSON.stringify(m));
        if (opts.onOpen) opts.onOpen(ws);
      };
      ws.onmessage = (ev) => {
        let m;
        try { m = JSON.parse(ev.data); } catch (e) { return; }
        if (m.t === "confirm" && pending && m.action === pending.action) {
          const p = pending;
          pending = null;
          if (m.ok) p.send(Object.assign({}, p.payload, { confirm: m.token }));
          else if (opts.onMessage) opts.onMessage({ t: "note", ok: false, msg: m.msg || "Confirmation required.", about: "confirm" });
          return;
        }
        if (opts.onMessage) opts.onMessage(m);
      };
      ws.onclose = () => {
        open = false;
        if (opts.onClose) opts.onClose();
        setTimeout(start, soon ? 0 : 1000);
      };
      ws.onerror = () => { try { ws.close(); } catch (e) { /* ignore */ } };
    }
    start();
    setInterval(() => api.send({ t: "ping", ts: performance.now() }), 1000);
    return api;
  }

  /* Press sets E-STOP. A second press does not release it: the server uses that press to
     cancel the fold-home and keep the arms still. Releasing is a separate hold, operator only. */
  function bindEstop(btn, releaseBtn, send, stopped, isOperator) {
    if (btn) btn.addEventListener("click", () => { send({ t: "estop", on: true }); });
    if (releaseBtn) holdButton(releaseBtn, () => { if (stopped() && isOperator()) send({ t: "estop", on: false }); });
  }

  function bindKeys(send) {
    window.addEventListener("keydown", (e) => {
      if ((e.code === "Escape" || e.key === "Escape") && !typing(e)) send({ t: "estop", on: true });
    });
  }

  /* Sign in once. The cookie is HttpOnly; this only shows or hides the form. */
  function bindLogin(opts) {
    const box = document.getElementById("login");
    const form = document.getElementById("login-form");
    if (!box || !form) return;
    const err = document.getElementById("login-err");
    const pin = document.getElementById("login-pin");
    // Only a same-tab navigation from another signed-in console page can reuse its session.
    // A direct visit, new tab or refresh starts at the PIN form.
    const transitionKey = "haebot-navigation";
    let unlocked = false;
    const siblings = [...box.parentElement.children].filter(el => el !== box && el.tagName !== "SCRIPT");
    function lock(locked) {
      box.hidden = !locked;
      siblings.forEach(el => { el.inert = locked; });
      if (locked) pin?.focus();
    }
    function enter() {
      if (unlocked) return;
      unlocked = true;
      lock(false);
      if (opts.onReady) opts.onReady();
    }
    document.addEventListener("click", e => {
      const a = e.target.closest?.("a[href]");
      if (!unlocked || !a || e.defaultPrevented || e.button !== 0 || e.ctrlKey || e.metaKey || e.shiftKey ||
          e.altKey || a.hasAttribute("download") || (a.target && a.target !== "_self")) return;
      const url = new URL(a.href);
      if (url.origin !== location.origin || !["/", "/index.html", "/studio.html", "/dashboard.html", "/battery.html"].includes(url.pathname) ||
          (url.pathname === location.pathname && url.hash)) return;
      try { sessionStorage.setItem(transitionKey, JSON.stringify([url.pathname, Date.now()])); } catch {}
    });
    async function refresh() {
      lock(true);
      let ticket;
      try {
        ticket = JSON.parse(sessionStorage.getItem(transitionKey));
        sessionStorage.removeItem(transitionKey);
      } catch {}
      if (ticket?.[0] !== location.pathname || Date.now() - ticket[1] > 10000 ||
          performance.getEntriesByType("navigation")[0]?.type !== "navigate") return;
      try {
        if ((await fetch("/api/session", { credentials: "same-origin", cache: "no-store" })).ok) enter();
      } catch {}
    }
    form.addEventListener("submit", async (e) => {
      e.preventDefault();
      let r, body = {};
      try {
        r = await fetch("/api/login", {
          method: "POST", credentials: "same-origin",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ pin: pin ? pin.value : "" }),
        });
        body = await r.json();
      } catch (ex) {
        r = { ok: false };
      }
      if (!r.ok) {
        if (err) { err.hidden = false; err.textContent = serverText(body.msg || "Wrong PIN."); }
        return;
      }
      if (pin) pin.value = "";
      if (err) err.hidden = true;
      enter();
    });
    refresh();
  }

  function renderBattery(b) {
    const el = document.getElementById("battery");
    if (!el) return;
    const pct = document.getElementById("bat-pct");
    const icon = document.getElementById("bat-icon");
    const known = !!(b && typeof b.percent === "number");
    const n = known ? Math.round(b.percent) : null;
    el.classList.toggle("low", known && n <= 20);
    if (icon) {
      icon.className = !known ? "ri-battery-line"
        : b.charging ? "ri-battery-charge-line"
        : n <= 15 ? "ri-battery-low-line"
        : n <= 45 ? "ri-battery-2-line" : "ri-battery-fill";
    }
    if (pct) pct.textContent = known ? n + "%" : t("bat.unknown");
    el.title = t("bat.manage");
  }

  function renderLink(open, latency) {
    const link = document.getElementById("link");
    const connected = open && Number.isFinite(latency);
    link.dataset.state = connected ? "online" : open ? "waiting" : "offline";
    link.textContent = connected ? t("ui.connected") : t(open ? "link.connecting" : "link.offline");
    link.title = connected ? Math.round(latency) + " ms" : link.textContent;
  }

  for (const fold of document.querySelectorAll("details[data-remember][id]")) {
    const key = "haebot-fold-" + fold.id;
    try {
      const saved = localStorage.getItem(key);
      if (saved !== null) fold.open = saved === "open";
    } catch { /* Browser storage is optional. */ }
    fold.addEventListener("toggle", () => {
      try { localStorage.setItem(key, fold.open ? "open" : "closed"); } catch { /* Keep the local state. */ }
    });
  }

  // A camera can be present before its MJPEG stream has delivered a frame.
  function cameraFrame(box, key, reason, busy, camera) {
    const img = box.querySelector("img.cam");
    const empty = box.querySelector(".empty");
    const message = empty.querySelector(".msg");
    img.alt = t("cam." + key);
    function show(why) {
      img.hidden = Boolean(why);
      empty.hidden = !why;
      message.textContent = why ? t(why) : "";
    }
    const device = String(camera?.device ?? "");
    if (device !== img.dataset.device) {
      img.onload = img.onerror = null;
      img.removeAttribute("src");
      delete img.dataset.retryAt;
      delete img.dataset.hadFrames;
      img.dataset.device = device;
    }
    if (Number.isFinite(camera?.fps_real)) img.dataset.hadFrames = "1";
    else if (img.dataset.hadFrames && camera && !reason) busy = true;
    if (reason) {
      delete img.dataset.hadFrames;
      delete img.dataset.busy;
      img.onload = img.onerror = null;
      if (img.hasAttribute("src")) img.removeAttribute("src");
      delete img.dataset.retryAt;
      show(reason);
      return;
    }
    const now = Date.now();
    if (busy && img.dataset.busy !== "1") {
      img.removeAttribute("src");
      img.dataset.busy = "1";
    } else if (!busy && img.dataset.busy) {
      img.removeAttribute("src");
      delete img.dataset.retryAt;
      delete img.dataset.busy;
    }
    if (img.hasAttribute("src") && img.naturalWidth && !busy) {
      show("");
      return;
    }
    show(busy ? "cam.busy" : "cam.connecting");
    if (now < Number(img.dataset.retryAt || 0)) return;
    if (!busy && img.hasAttribute("src") && img.dataset.busy !== "1") return;
    img.onload = () => { if (!busy) show(""); };
    img.onerror = () => {
      img.removeAttribute("src");
      img.dataset.retryAt = String(Date.now() + 2000);
      show("cam.connecting");
    };
    img.dataset.retryAt = String(now + 5000);
    img.src = `/camera/${encodeURIComponent(key)}.mjpg?t=${now}`;
  }

  window.Kiro = { cameraFrame, renderLink, esc, deviceName, typing, interactive, httpsUrl, serverText, boardText, holdButton, confirmSend, connect, bindEstop, bindKeys, bindLogin, renderBattery };
})();
