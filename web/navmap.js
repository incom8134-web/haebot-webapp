"use strict";
/*
 * Live 3D map of the autonomous driving (so101_nav): what the lidar and the Gemini depth camera found, the
 * robot and its planned way. View only: nothing here can move the robot.
 *
 * Data: its own WebSocket /ws/map (robot_server/navmap.py), open only while the map is on the screen.
 * Drawing: WebGL2 without a library. A new picture only when something changed, to spare a phone's battery.
 * Map metres: x = forward when the map was started (up on the screen), y = left, z = up.
 */
const NavMap = (() => {
  const CELL = 0.05, LAYERS = 25;                       // cubes of so101_nav: 5 cm, 1.25 m high
  const FOV = 0.7, FOV_2D = 0.06;                       // seen from very far through a long lens, the 2D view has no perspective
  const SLANT = 0.95, ABOVE = Math.PI / 2;              // view angle over the floor (rad): usual, and straight from above
  // The camera view is black in both themes, so the map keeps the dark theme's colours
  const BG = [0.027, 0.027, 0.035], FREE = [0.115, 0.115, 0.137], LINE = [0.30, 0.30, 0.34], KEEP = [0.27, 0.20, 0.10];
  const LOW = [0.45, 0.46, 0.50], HIGH = [0.93, 0.94, 0.97];
  const BLUE = [0.42, 0.55, 1.0], GREEN = [0.243, 0.812, 0.557], RED = [0.898, 0.145, 0.106], INK = [0.04, 0.07, 0.19];

  const HEAD = "#version 300 es\nprecision highp float;\n";
  const PROGRAMS = {
    floor: [`uniform mat4 M; uniform vec4 r; layout(location=0) in vec2 p; out vec2 w;
      void main(){ w = mix(r.xy, r.zw, p); gl_Position = M * vec4(w, 0., 1.); }`,
    `in vec2 w; out vec4 o; uniform sampler2D g; uniform vec3 at; uniform vec2 size; uniform vec3 bg, free, keep, line;
      void main(){
        vec2 c = (w - at.xy) / at.z; float v = 0.;
        if (c.x >= 0. && c.y >= 0. && c.x < size.x && c.y < size.y) v = texelFetch(g, ivec2(c), 0).r * 255.;
        vec2 d = max(fwidth(w), 1e-5), a = abs(fract(w - .5) - .5) / d;                // a line every metre
        float l = (1. - min(min(a.x, a.y), 1.)) * smoothstep(.4, .05, max(d.x, d.y));
        vec2 out_ = max(at.xy - w, w - at.xy - size * at.z); float fade = 1. - smoothstep(0., 2.5, max(out_.x, out_.y));
        vec3 k = v < .5 ? bg : v < 1.5 ? free : keep;
        o = vec4(mix(k, line, l * (v < .5 ? .35 * fade : .55)), 1.);
      }`],
    boxes: [`uniform mat4 M; uniform float cell; layout(location=0) in vec3 p; layout(location=1) in vec3 n; layout(location=2) in vec4 b;
      out vec3 w; flat out vec3 f; void main(){ w = (b.xyz + p * vec3(1., 1., b.w)) * cell; f = n; gl_Position = M * vec4(w, 1.); }`,
    `in vec3 w; flat in vec3 f; out vec4 o; uniform float cell, top; uniform vec3 low, high;
      void main(){
        float side = f.z > .5 ? 1. : abs(f.x) > .5 ? .72 : .55;
        vec3 q = w / cell, d = max(fwidth(q), 1e-4), a = abs(fract(q - .5) - .5) / d + abs(f) * 1e3;   // edges of the 5 cm cubes
        float l = (1. - min(min(a.x, min(a.y, a.z)), 1.)) * smoothstep(.4, .1, max(d.x, max(d.y, d.z)));
        o = vec4(mix(low, high, clamp(w.z / top, 0., 1.)) * side * (1. - .32 * l), 1.);
      }`],
    solid: [`uniform mat4 M; layout(location=0) in vec3 p; layout(location=1) in vec3 c; out vec3 k;
      void main(){ k = c; gl_Position = M * vec4(p, 1.); }`,
    `in vec3 k; out vec4 o; uniform float alpha; void main(){ o = vec4(k * alpha, alpha); }`],
    dots: [`uniform mat4 M; uniform float size; uniform vec3 eye; layout(location=0) in vec3 p;
      void main(){ gl_Position = M * vec4(p + normalize(eye - p) * .1, 1.); gl_PointSize = size; }`,     // in front of the cube they lie in
    `out vec4 o; uniform vec3 color; void main(){ float r = length(gl_PointCoord - .5); if (r > .5) discard; o = vec4(color, 1.); }`],
  };

  /* 'u1Af7t2' (robot_server/navmap.py pack_grid) -> one byte per cell: 0 unknown, 1 free, 2 taken */
  function unpackGrid(m) {
    const out = new Uint8Array(m.w * m.h), kind = { u: 0, f: 1, t: 2 };
    let i = 0;
    for (const [, k, n] of m.cells.matchAll(/([uft])([0-9A-Z]+)/g)) {
      const end = i + parseInt(n, 36);
      if (kind[k]) out.fill(kind[k], i, end);
      i = end;
    }
    return out;
  }

  /* Columns (int16 x, int16 y, uint32 layer bits) -> boxes x, y, bottom, height in cells: cubes on top of each other are one box */
  function unpackBoxes(text) {
    const s = atob(text), v = new DataView(new ArrayBuffer(s.length)), out = [];
    for (let i = 0; i < s.length; i++) v.setUint8(i, s.charCodeAt(i));
    for (let i = 0; i + 8 <= s.length; i += 8) {
      const x = v.getInt16(i, true), y = v.getInt16(i + 2, true), bits = v.getUint32(i + 4, true);
      for (let z = 0; z < LAYERS;) {
        if (!(bits >>> z & 1)) { z++; continue; }
        let top = z + 1;
        while (top < LAYERS && bits >>> top & 1) top++;
        out.push(x, y, z, top - z);
        z = top;
      }
    }
    return new Float32Array(out);
  }

  const CUBE = (() => {     // 6 faces, 2 triangles each: corner 0..1 and face direction
    const out = [];
    for (let axis = 0; axis < 3; axis++) for (const end of [0, 1]) {
      const n = [0, 0, 0]; n[axis] = end * 2 - 1;
      for (const [a, b] of [[0, 0], [1, 0], [1, 1], [0, 0], [1, 1], [0, 1]]) {
        const p = [0, 0, 0]; p[axis] = end; p[(axis + 1) % 3] = a; p[(axis + 2) % 3] = b;
        out.push(...p, ...n);
      }
    }
    return new Float32Array(out);
  })();

  /* The matrix from map metres to the screen. f = straight ahead, u = up, r = right of the eye.
     flat 0..1 goes from the 3D view to the 2D view: the eye moves back while the lens gets longer, sizes stay. */
  function lens(cam, aspect) {
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw), cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    const f = [cp * cy, cp * sy, -sp], u = [sp * cy, sp * sy, cp], r = [sy, -cy, 0];
    const k = 1 / Math.tan((FOV + (FOV_2D - FOV) * cam.flat) / 2), kx = k / aspect, away = cam.dist * Math.tan(FOV / 2) * k;
    const eye = [cam.x - f[0] * away, cam.y - f[1] * away, 0.15 - f[2] * away];
    const dot = (a) => a[0] * eye[0] + a[1] * eye[1] + a[2] * eye[2];
    const near = Math.max(0.1, away - 60), far = away + 60, a = (far + near) / (near - far), b = 2 * far * near / (near - far);
    const M = new Float32Array(16);
    M.eye = eye;
    for (let i = 0; i < 3; i++) { M[i * 4] = kx * r[i]; M[i * 4 + 1] = k * u[i]; M[i * 4 + 2] = -a * f[i]; M[i * 4 + 3] = f[i]; }
    M[12] = -kx * dot(r); M[13] = -k * dot(u); M[14] = a * dot(f) + b; M[15] = -dot(f);
    return M;
  }
  const project = (M, x, y, z) => {
    const w = M[3] * x + M[7] * y + M[11] * z + M[15];
    return w < 0.1 ? null : [(M[0] * x + M[4] * y + M[8] * z + M[12]) / w, (M[1] * x + M[5] * y + M[9] * z + M[13]) / w];
  };

  /* Triangles in map metres with a colour, for the robot, the way and the goal */
  class Solids {
    constructor() { this.v = []; }
    tri(c, ...pts) { for (const p of pts) this.v.push(p[0], p[1], p[2], c[0], c[1], c[2]); }
    quad(c, a, b, d, e) { this.tri(c, a, b, d); this.tri(c, a, d, e); }
    robot(p, size, color) {
      const c = Math.cos(p.th), s = Math.sin(p.th), at = (x, y, z) => [p.x + x * c - y * s, p.y + x * s + y * c, z];
      const F = size.front, B = -size.rear, H = size.half, lo = 0.03, hi = 0.24, dim = (k) => color.map((q) => q * k);
      this.quad(color, at(F, H, hi), at(B, H, hi), at(B, -H, hi), at(F, -H, hi));
      this.quad(dim(0.62), at(F, H, lo), at(F, -H, lo), at(F, -H, hi), at(F, H, hi));
      this.quad(dim(0.4), at(B, H, lo), at(B, -H, lo), at(B, -H, hi), at(B, H, hi));
      this.quad(dim(0.5), at(F, H, lo), at(B, H, lo), at(B, H, hi), at(F, H, hi));
      this.quad(dim(0.5), at(F, -H, lo), at(B, -H, lo), at(B, -H, hi), at(F, -H, hi));
      const n = F - 0.06, w = Math.min(H * 0.62, 0.2);          // the arrow on its back shows where the front is
      this.tri(INK, at(n, 0, hi + 0.004), at(n - 0.26, w, hi + 0.004), at(n - 0.18, 0, hi + 0.004));
      this.tri(INK, at(n, 0, hi + 0.004), at(n - 0.18, 0, hi + 0.004), at(n - 0.26, -w, hi + 0.004));
    }
    ribbon(xy, width, z, color) {
      const n = xy.length / 2, L = [], R = [];
      for (let i = 0; i < n; i++) {
        const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1);
        const dx = xy[2 * b] - xy[2 * a], dy = xy[2 * b + 1] - xy[2 * a + 1], d = Math.hypot(dx, dy) || 1;
        const ox = -dy / d * width / 2, oy = dx / d * width / 2;
        L.push([xy[2 * i] + ox, xy[2 * i + 1] + oy, z]); R.push([xy[2 * i] - ox, xy[2 * i + 1] - oy, z]);
      }
      for (let i = 0; i + 1 < n; i++) this.quad(color, L[i], R[i], R[i + 1], L[i + 1]);
    }
    goal(x, y, th, color) {
      const at = (r, a, z = 0.02) => [x + r * Math.cos(a), y + r * Math.sin(a), z], N = 32;
      for (let i = 0; i < N; i++) {
        const a = 2 * Math.PI * i / N, b = 2 * Math.PI * (i + 1) / N;
        this.quad(color, at(0.21, a), at(0.27, a), at(0.27, b), at(0.21, b));
      }
      this.tri(color, at(0.17, th), at(0.13, th + 2.5), at(0.13, th - 2.5));
    }
  }

  return class NavMap {
    /* box = an empty element that the map fills. big(on) is called when the person wants it large or small. */
    constructor(box, big) {
      this.box = box;
      this.info = null; this.grid = null; this.boxes = new Float32Array(0); this.tall = 0; this.path = []; this.goalTh = 0; this.front = [];
      this.pose = null; this.shownPose = null;
      this.cam = { x: 0, y: 0, yaw: 0, pitch: SLANT, dist: 6, flat: 0 }; this.want = { ...this.cam };
      this.auto = true; this.follow = false; this.above = false; this.isBig = false; this.estop = false;
      this.on = false; this.ws = null; this.lost = false; this.heard = 0;
      this.pointers = new Map(); this.frame = 0; this.last = 0;
      box.innerHTML = `<canvas data-i18n-aria="nav.view"></canvas>
        <div class="nm-msg" hidden><i class="ri-map-2-line"></i><b></b><span></span></div>
        <div class="nm-tools">
          <button type="button" data-do="big" data-i18n-title="nav.big" data-i18n-aria="nav.big"><i class="ri-fullscreen-line"></i></button>
          <button type="button" data-do="fit" data-i18n-title="nav.fit" data-i18n-aria="nav.fit"><i class="ri-focus-3-line"></i></button>
          <button type="button" data-do="follow" data-i18n-title="nav.follow" data-i18n-aria="nav.follow" aria-pressed="false"><i class="ri-navigation-line"></i></button>
          <button type="button" data-do="top" data-i18n-title="nav.top" data-i18n-aria="nav.top" aria-pressed="false"><b></b></button>
        </div>
        <div class="nm-foot">
          <div class="nm-legend">
            <span><i class="sw robot"></i><span data-i18n="nav.l.robot"></span></span>
            <span><i class="sw path"></i><span data-i18n="nav.l.path"></span></span>
            <span><i class="sw now"></i><span data-i18n="nav.l.now"></span></span>
            <span><i class="sw keep"></i><span data-i18n="nav.l.keep"></span></span>
            <span><i class="sw height"></i><span data-i18n="nav.l.height"></span></span>
          </div>
          <div class="nm-bar"><b class="nm-mode"></b><span class="nm-goal"></span><span class="nm-sens"></span></div>
        </div>`;
      const q = (s) => box.querySelector(s);
      this.canvas = q("canvas"); this.msg = q(".nm-msg"); this.bar = { mode: q(".nm-mode"), goal: q(".nm-goal"), sens: q(".nm-sens") }; this.foot = q(".nm-foot");
      this.btn = Object.fromEntries([...box.querySelectorAll("[data-do]")].map((b) => [b.dataset.do, b]));
      const click = {
        big: () => { this.isBig = !this.isBig; big(this.isBig); },
        fit: () => { this.auto = true; this.follow = false; this.want.pitch = this.above ? ABOVE : SLANT; this.want.yaw = Math.round(this.want.yaw / (2 * Math.PI)) * 2 * Math.PI; this.fit(); },
        follow: () => { this.follow = !this.follow; this.auto = !this.follow; if (this.follow) this.want.dist = Math.min(this.want.dist, 4.5); else this.fit(); },
        top: () => { this.above = !this.above; this.want.pitch = this.above ? ABOVE : SLANT; this.want.flat = +this.above; if (this.auto) this.fit(); },
      };
      for (const [k, b] of Object.entries(this.btn)) b.addEventListener("click", () => { click[k](); this.text(); this.draw(); });
      this.gestures();
      const resized = new ResizeObserver(() => { if (this.auto) this.fit(); this.draw(); });
      resized.observe(box); resized.observe(this.foot);          // the map stays clear of the texts at the bottom
      this.canvas.addEventListener("webglcontextlost", (e) => { e.preventDefault(); this.gl = null; });     // a phone does this when it switches apps
      this.canvas.addEventListener("webglcontextrestored", () => { this.start(); this.draw(); });
      document.addEventListener("visibilitychange", () => this.link());
      setInterval(() => { if (this.ws && performance.now() - this.heard > 4000) this.ws.close(); }, 1000);   // the Wi-Fi went away without a word
      this.start();
      applyStrings(box); this.text();
    }

    // ------------------------------------------------------------ connection
    show(on) { this.on = on; this.link(); if (on) { this.text(); this.draw(); } }

    /* Open or close the connection to match what the person sees */
    link() {
      const need = this.on && !!this.gl && document.visibilityState === "visible";
      if (!need && this.ws) { const ws = this.ws; this.ws = null; ws.close(); }
      if (!need || this.ws) return;
      const ws = this.ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws/map`);
      this.heard = performance.now();
      ws.onmessage = (e) => { if (ws !== this.ws) return; this.heard = performance.now(); this.lost = false; this.take(JSON.parse(e.data)); };
      ws.onclose = () => {
        if (ws !== this.ws) return;                 // closed here on purpose
        this.ws = null; this.lost = true; this.text();
        setTimeout(() => this.link(), 1000);
      };
    }

    take(m) {
      if (m.t === "info") {
        this.info = m;
        if (!m.on) this.clear();
      } else if (m.t === "pose") {
        this.pose = m;
        if (!this.shownPose || Math.hypot(m.x - this.shownPose.x, m.y - this.shownPose.y) > 0.5) this.shownPose = { x: m.x, y: m.y, th: m.th };
      } else if (m.t === "grid") {
        this.grid = { ...m, cells: unpackGrid(m), sent: false };
        this.bounds();
        if (this.auto) this.fit();
      } else if (m.t === "vox") {
        const b = this.boxes = unpackBoxes(m.cols);
        this.boxesSent = false; this.tall = 0;
        for (let i = 2; i < b.length; i += 4) this.tall = Math.max(this.tall, (b[i] + b[i + 1]) * CELL);
      } else if (m.t === "path") { this.path = m.xy.map((v) => v / 100); this.goalTh = m.th; }
      else if (m.t === "front") this.front = m.xy;
      else return;
      this.text(); this.draw();
    }

    clear() {
      this.grid = this.pose = this.shownPose = null; this.path = []; this.front = [];
      this.boxes = new Float32Array(0); this.boxesSent = false;
    }

    // ------------------------------------------------------------------ view
    /* The rectangle of the map that is known */
    bounds() {
      const g = this.grid, c = g.cells;
      let x0 = g.w, x1 = -1, y0 = g.h, y1 = -1;
      for (let j = 0, k = 0; j < g.h; j++) for (let i = 0; i < g.w; i++, k++) if (c[k]) {
        if (i < x0) x0 = i; if (i > x1) x1 = i; if (j < y0) y0 = j; if (j > y1) y1 = j;
      }
      g.known = x1 < 0 ? null : [g.x0 + x0 * g.res, g.y0 + y0 * g.res, g.x0 + (x1 + 1) * g.res, g.y0 + (y1 + 1) * g.res];
    }

    /* The whole known map as large as possible between the texts at the bottom and the buttons on the right */
    fit() {
      const k = this.grid && this.grid.known, w = this.canvas.clientWidth, h = this.canvas.clientHeight, want = this.want;
      if (!k || !w || !h) return;
      const side = Math.min(60 / w, 0.3), low = Math.min(this.foot.offsetHeight / h, 0.4);          // share of the picture they take
      const corners = [k[0], k[2]].flatMap((x) => [k[1], k[3]].flatMap((y) => [[x, y, 0], [x, y, this.tall]]));
      const frame = (dist) => {                                 // the map's outline on the screen: middle x, y and half its size
        const q = corners.map((c) => project(lens({ ...want, dist }, w / h), ...c));
        if (q.includes(null)) return null;
        const X = q.map((p) => p[0]), Y = q.map((p) => p[1]), x0 = Math.min(...X), x1 = Math.max(...X), y0 = Math.min(...Y), y1 = Math.max(...Y);
        return [(x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2];
      };
      want.x = (k[0] + k[2]) / 2; want.y = (k[1] + k[3]) / 2;
      for (let round = 0; round < 3; round++) {
        let near = 0.8, far = 45;
        for (let n = 0; n < 16; n++) {
          const dist = (near + far) / 2, o = frame(dist);
          if (o && o[2] < 0.96 - side && o[3] < 0.95 - low) far = dist; else near = dist;
        }
        want.dist = far;
        const o = frame(far), half = far * Math.tan(FOV / 2);   // then its middle goes to the middle of the free part
        if (o) this.shift((o[0] + side) * half * w / h, (o[1] - low) * half / Math.sin(want.pitch));
      }
    }

    /* Look `right` and `ahead` metres further, as seen on the screen */
    shift(right, ahead) {
      const v = this.want, c = Math.cos(v.yaw), s = Math.sin(v.yaw);
      v.x += ahead * c + right * s; v.y += ahead * s - right * c;
    }

    gestures() {
      const c = this.canvas, pts = this.pointers;
      const pan = (dx, dy) => {
        const k = 2 * this.want.dist * Math.tan(FOV / 2) / (c.clientHeight || 1);          // metres per pixel
        this.shift(-dx * k, dy * k / Math.max(Math.sin(this.want.pitch), 0.35));
        this.auto = this.follow = false;
      };
      const zoom = (k) => { this.want.dist = Math.min(45, Math.max(0.8, this.want.dist * k)); this.auto = false; };
      const turn = (dx, dy) => {
        this.want.yaw -= dx * 0.008;
        this.want.pitch = Math.min(1.45, Math.max(0.12, this.want.pitch + dy * 0.008));
        this.auto = false;
      };
      const go = () => { Object.assign(this.cam, this.want); this.text(); this.draw(); };        // the picture sticks to the finger
      c.addEventListener("pointerdown", (e) => {
        c.setPointerCapture(e.pointerId);
        if (!pts.size && !this.follow) Object.assign(this.want, this.cam);          // a view that still glides stops under the finger
        pts.set(e.pointerId, { x: e.clientX, y: e.clientY, pan: e.button > 0 || e.shiftKey });
      });
      c.addEventListener("pointermove", (e) => {
        const p = pts.get(e.pointerId);
        if (!p) return;
        const dx = e.clientX - p.x, dy = e.clientY - p.y;
        if (pts.size === 1) { if (p.pan || this.above) pan(dx, dy); else turn(dx, dy); }
        else if (pts.size === 2) {
          const o = [...pts.values()].find((q) => q !== p), before = Math.hypot(p.x - o.x, p.y - o.y), after = Math.hypot(e.clientX - o.x, e.clientY - o.y);
          if (before > 10 && after > 10) zoom(before / after);
          pan(dx / 2, dy / 2);
        }
        p.x = e.clientX; p.y = e.clientY;
        go();
      });
      for (const t of ["pointerup", "pointercancel", "lostpointercapture"]) c.addEventListener(t, (e) => pts.delete(e.pointerId));
      c.addEventListener("wheel", (e) => { e.preventDefault(); zoom(Math.exp(Math.max(-60, Math.min(60, e.deltaY)) * 0.003)); go(); }, { passive: false });
      c.addEventListener("dblclick", () => this.btn.fit.click());
      c.addEventListener("contextmenu", (e) => e.preventDefault());
    }

    // ------------------------------------------------------------------ text
    /* Metres left on the planned way, from where the robot is now */
    left() {
      const p = this.path, n = p.length / 2, me = this.pose;
      if (n < 2 || !me) return null;
      let near = 0, best = Infinity, sum = 0;
      for (let i = 0; i < n; i++) { const d = Math.hypot(p[2 * i] - me.x, p[2 * i + 1] - me.y); if (d < best) { best = d; near = i; } }
      for (let i = near; i + 1 < n; i++) sum += Math.hypot(p[2 * i + 2] - p[2 * i], p[2 * i + 3] - p[2 * i + 1]);
      return best + sum;
    }

    text() {
      const i = this.info, live = !!i && i.on && !this.lost, set = (el, s) => { if (el.textContent !== s) el.textContent = s; };
      const say = this.nogl ? ["nav.nogl", ""]
        : !i ? [this.lost ? "nav.lost" : "nav.connecting", ""] : i.on && !this.grid ? ["nav.wait", "nav.wait.s"] : null;     // off: app.js shows its card
      this.msg.hidden = !say;
      if (say) { set(this.msg.querySelector("b"), t(say[0])); set(this.msg.querySelector("span"), say[1] ? t(say[1]) : ""); }
      this.foot.hidden = !i || !i.on;
      for (const k of ["fit", "follow", "top"]) this.btn[k].hidden = !this.grid;
      this.canvas.classList.toggle("old", !!i && i.on && this.lost);
      if (i && i.on) {
        const mode = this.estop ? "estop" : i.mode;
        set(this.bar.mode, !live ? t("nav.lost") : t("nav.m." + mode) + (i.blocked && !this.estop ? " · " + t("nav.blocked") : ""));
        this.bar.mode.className = "nm-mode" + (!live ? " warn" : mode === "estop" ? " stop" : i.blocked || mode === "sensor" || mode === "rb" ? " warn" : mode === "auto" || mode === "manual" ? " live" : "");
        const m = live ? this.left() : null;
        set(this.bar.goal, m == null ? "" : t("nav.goal", { m: m.toFixed(1) }));
        set(this.bar.sens, !live ? "" : [i.lidar_hz ? t("nav.lidar", { n: i.lidar_hz }) : t("nav.nolidar"),
          i.depth_hz == null ? t("nav.depthoff") : i.depth_hz ? t("nav.depth", { n: i.depth_hz }) : t("nav.nodepth")].join(" · "));
        this.bar.sens.classList.toggle("warn", live && (!i.lidar_hz || i.depth_hz === 0));
      }
      this.btn.follow.setAttribute("aria-pressed", this.follow);
      this.btn.top.setAttribute("aria-pressed", this.above);
      set(this.btn.top.firstElementChild, this.above ? "3D" : "2D");
      this.btn.big.querySelector("i").className = this.isBig ? "ri-fullscreen-exit-line" : "ri-fullscreen-line";
    }

    // --------------------------------------------------------------- drawing
    /* Everything the graphics chip holds. Again after it forgot everything (webglcontextrestored). */
    start() {
      const gl = this.canvas.getContext("webgl2", { antialias: true, alpha: false, powerPreference: "low-power" });
      this.nogl = !gl;
      if (!gl) return;
      this.prog = {};
      for (const [name, parts] of Object.entries(PROGRAMS)) {
        const p = gl.createProgram();
        parts.forEach((src, k) => {
          const s = gl.createShader(k ? gl.FRAGMENT_SHADER : gl.VERTEX_SHADER);
          gl.shaderSource(s, HEAD + src); gl.compileShader(s);
          if (!gl.getShaderParameter(s, gl.COMPILE_STATUS) && !gl.isContextLost()) console.error("map", name, gl.getShaderInfoLog(s));
          gl.attachShader(p, s);
        });
        gl.linkProgram(p);
        const u = {};
        for (let k = 0; k < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); k++) { const n = gl.getActiveUniform(p, k).name; u[n] = gl.getUniformLocation(p, n); }
        this.prog[name] = { p, u };
      }
      const vao = (...parts) => {        // parts: [data or null, [[location, floats], ...], per box?]
        const a = gl.createVertexArray(), bufs = [];
        gl.bindVertexArray(a);
        for (const [data, attrs, each] of parts) {
          const b = gl.createBuffer(), n = attrs.reduce((s, q) => s + q[1], 0);
          gl.bindBuffer(gl.ARRAY_BUFFER, b);
          if (data) gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
          let off = 0;
          for (const [loc, k] of attrs) {
            gl.enableVertexAttribArray(loc); gl.vertexAttribPointer(loc, k, gl.FLOAT, false, n * 4, off * 4);
            if (each) gl.vertexAttribDivisor(loc, 1);
            off += k;
          }
          bufs.push(b);
        }
        gl.bindVertexArray(null);
        return { a, bufs };
      };
      this.va = {
        floor: vao([new Float32Array([0, 0, 1, 0, 0, 1, 1, 1]), [[0, 2]]]),
        boxes: vao([CUBE, [[0, 3], [1, 3]]], [null, [[2, 4]], true]),
        solid: vao([null, [[0, 3], [1, 3]]]),
        dots: vao([null, [[0, 3]]]),
      };
      this.tex = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, this.tex);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE); gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
      this.gl = gl;
      if (this.grid) this.grid.sent = false;
      this.boxesSent = false;
      this.link();
    }

    draw() { if (!this.frame && this.on) this.frame = requestAnimationFrame((now) => this.paint(now)); }

    paint(now) {
      this.frame = 0;
      const gl = this.gl, c = this.canvas, dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = Math.round(c.clientWidth * dpr), h = Math.round(c.clientHeight * dpr);
      if (!gl || !this.on || !w || !h) return;
      if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }

      // The robot and the view glide to their new places instead of jumping
      const dt = Math.min(0.1, (now - this.last) / 1000 || 0.016), slow = matchMedia("(prefers-reduced-motion: reduce)").matches;
      this.last = now;
      let moving = false;
      const glide = (a, b, k, eps) => { const d = b - a; if (Math.abs(d) < eps) return b; moving = true; return slow ? b : a + d * Math.min(1, dt * k); };
      if (this.pose) {
        const s = this.shownPose, p = this.pose;
        s.x = glide(s.x, p.x, 12, 0.002); s.y = glide(s.y, p.y, 12, 0.002);
        s.th = glide(s.th, s.th + Math.atan2(Math.sin(p.th - s.th), Math.cos(p.th - s.th)), 12, 0.003);
        if (this.follow) { this.want.x = s.x; this.want.y = s.y; }
      }
      for (const [k, eps] of [["x", 0.003], ["y", 0.003], ["yaw", 0.002], ["pitch", 0.002], ["dist", 0.01], ["flat", 0.002]]) this.cam[k] = glide(this.cam[k], this.want[k], 9, eps);
      const M = lens(this.cam, w / h);

      const use = (name) => { const { p, u } = this.prog[name]; gl.useProgram(p); gl.uniformMatrix4fv(u.M, false, M); gl.bindVertexArray(this.va[name].a); return u; };
      const fill = (name, k, data) => { gl.bindBuffer(gl.ARRAY_BUFFER, this.va[name].bufs[k]); gl.bufferData(gl.ARRAY_BUFFER, data, gl.DYNAMIC_DRAW); };
      gl.viewport(0, 0, w, h); gl.clearColor(...BG, 1); gl.enable(gl.DEPTH_TEST); gl.depthMask(true); gl.depthFunc(gl.LEQUAL); gl.disable(gl.BLEND);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

      const g = this.grid;
      if (g) {
        gl.bindTexture(gl.TEXTURE_2D, this.tex);
        if (!g.sent) { gl.texImage2D(gl.TEXTURE_2D, 0, gl.R8, g.w, g.h, 0, gl.RED, gl.UNSIGNED_BYTE, g.cells); g.sent = true; }
        const u = use("floor");
        gl.uniform4f(u.r, g.x0 - 2.5, g.y0 - 2.5, g.x0 + g.w * g.res + 2.5, g.y0 + g.h * g.res + 2.5);
        gl.uniform3f(u.at, g.x0, g.y0, g.res); gl.uniform2f(u.size, g.w, g.h); gl.uniform1i(u.g, 0);
        gl.uniform3fv(u.bg, BG); gl.uniform3fv(u.free, FREE); gl.uniform3fv(u.keep, KEEP); gl.uniform3fv(u.line, LINE);
        gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
      }
      if (this.boxes.length) {
        const u = use("boxes");
        if (!this.boxesSent) { fill("boxes", 1, this.boxes); this.boxesSent = true; }
        gl.uniform1f(u.cell, CELL); gl.uniform1f(u.top, CELL * LAYERS); gl.uniform3fv(u.low, LOW); gl.uniform3fv(u.high, HIGH);
        gl.drawArraysInstanced(gl.TRIANGLES, 0, 36, this.boxes.length / 4);
      }

      const s = new Solids(), p = this.path;
      if (p.length > 3) { s.ribbon(p, 0.07, 0.015, BLUE); s.goal(p[p.length - 2], p[p.length - 1], this.goalTh, BLUE); }
      if (this.shownPose) s.robot(this.shownPose, this.info.robot, this.estop || this.info.mode === "estop" ? RED : BLUE);
      if (s.v.length) {
        const u = use("solid"), n = s.v.length / 6;
        fill("solid", 0, new Float32Array(s.v));
        gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false); gl.depthFunc(gl.GREATER); gl.uniform1f(u.alpha, 0.3); gl.drawArrays(gl.TRIANGLES, 0, n);   // behind a wall: still there, faint
        gl.depthMask(true); gl.depthFunc(gl.LEQUAL); gl.uniform1f(u.alpha, 1); gl.drawArrays(gl.TRIANGLES, 0, n);
        gl.disable(gl.BLEND);
      }
      if (this.front.length && this.pose) {
        const xy = this.front, z = this.info.laser[2] + 0.03, v = new Float32Array(xy.length / 2 * 3), u = use("dots");
        for (let i = 0, k = 0; i < xy.length; i += 2) { v[k++] = xy[i] / 100; v[k++] = xy[i + 1] / 100; v[k++] = z; }
        fill("dots", 0, v);
        gl.uniform1f(u.size, 3.5 * dpr); gl.uniform3fv(u.color, GREEN); gl.uniform3fv(u.eye, M.eye);
        gl.drawArrays(gl.POINTS, 0, v.length / 3);
      }
      gl.bindVertexArray(null);
      if (moving) this.draw();
    }
  };
})();
