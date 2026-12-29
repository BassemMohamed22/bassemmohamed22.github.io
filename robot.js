/* A two-wheeled robot that follows a drawn line with pure pursuit. */
(function () {
  "use strict";
  var cv = document.getElementById("canvas"), ctx = cv.getContext("2d");
  var errEl = document.getElementById("err"), leftEl = document.getElementById("left");
  var driveBtn = document.getElementById("drive"), resetBtn = document.getElementById("reset");
  var GO = driveBtn.textContent, STOP = driveBtn.dataset.stop, TR = document.documentElement.lang === "tr";
  var calm = window.matchMedia("(prefers-reduced-motion: reduce)").matches;

  var SPEED = 120, LOOK = 30, TURN = 4.2, STEP = 4;   // px/s, px, rad/s, px
  var W = 0, H = 0, S = 1, path = [], own = false, drawing = false;
  var bot = { x: 0, y: 0, a: 0, roll: 0 }, at = 0, running = false, last = 0, shown = 0;

  // The starting line: a brain wave that settles into a drivable path.
  function startLine() {
    var p = [], x0 = W * 0.07, x1 = W * 0.93, mid = H * 0.52, wave = Math.max(74, W / 12);
    for (var x = x0; x <= x1; x += 2) {
      var t = (x - x0) / (x1 - x0), u = (x - x0) / wave * 2 * Math.PI;
      var fade = Math.min(1, t * 7) * Math.pow(Math.max(0, 1 - t / 0.66), 0.7);
      var eeg = (Math.sin(u) * 0.75 + Math.sin(u * 0.43 + 1) * 0.45) * fade;
      var ease = Math.max(0, (t - 0.5) / 0.5);
      p.push([x, mid + H * 0.27 * eeg - H * 0.24 * Math.sin(ease * Math.PI * 1.5) * Math.min(1, ease * 3)]);
    }
    for (var n = 0; n < 3; n++) p = p.map(function (q, i) {   // smooth the joints
      var a = Math.max(0, i - 5), b = Math.min(p.length - 1, i + 5), m = Math.min(i - a, b - i), sum = 0;
      for (var k = i - m; k <= i + m; k++) sum += p[k][1];
      return [q[0], sum / (2 * m + 1)];
    });
    return p;
  }
  function resample(p) {
    var out = [p[0].slice()], prev = p[0], need = STEP, i = 1;
    while (i < p.length) {
      var dx = p[i][0] - prev[0], dy = p[i][1] - prev[1], d = Math.hypot(dx, dy);
      if (d >= need) { prev = [prev[0] + dx / d * need, prev[1] + dy / d * need]; out.push(prev); need = STEP; }
      else { need -= d; prev = p[i]; i++; }
    }
    return out;
  }
  function wrap(a) { return Math.atan2(Math.sin(a), Math.cos(a)); }
  function place() {                                   // put the robot at the start of the line
    var q = path[Math.min(6, path.length - 1)];
    bot.x = path[0][0]; bot.y = path[0][1]; bot.a = Math.atan2(q[1] - bot.y, q[0] - bot.x); at = 0;
  }
  function size() {
    var w = cv.clientWidth, h = cv.clientHeight, d = Math.min(window.devicePixelRatio || 1, 2);
    if (w === W && Math.abs(h - H) < 90 && H) return;  // ignore phone address-bar changes
    var ow = W, oh = H; W = w; H = h; S = w < 600 ? 0.8 : 1;
    cv.width = w * d; cv.height = h * d; ctx.setTransform(d, 0, 0, d, 0, 0);
    if (own && ow) {
      path = resample(path.map(function (q) { return [q[0] * w / ow, q[1] * h / oh]; }));
      bot.x *= w / ow; bot.y *= h / oh; at = Math.min(at, path.length - 1);
    } else { path = resample(startLine()); place(); }
    paint();
  }

  function step(dt) {
    var end = path.length - 1, best = at, bd = Infinity, i, d;
    for (i = at; i <= Math.min(end, at + 24); i++) {   // nearest point, only moving forward
      d = Math.hypot(path[i][0] - bot.x, path[i][1] - bot.y);
      if (d < bd) { bd = d; best = i; }
    }
    if (bd < LOOK || at > 0) at = best;
    var goal = at;
    while (goal < end && Math.hypot(path[goal][0] - bot.x, path[goal][1] - bot.y) < LOOK) goal++;
    var gx = path[goal][0] - bot.x, gy = path[goal][1] - bot.y, L = Math.hypot(gx, gy);
    if (goal === end && L < 9) { at = end; stop(); readout(0, true); return; }
    var alpha = wrap(Math.atan2(gy, gx) - bot.a);
    var v = SPEED * S * Math.max(0, Math.cos(alpha));  // turn on the spot if the goal is behind
    if (goal === end) v = Math.min(v, L * 4 + 12);
    var w = Math.abs(alpha) > 1.2 ? Math.sign(alpha) * TURN : 2 * v * Math.sin(alpha) / Math.max(L, 12);
    w = Math.max(-TURN, Math.min(TURN, w));
    bot.a = wrap(bot.a + w * dt);
    bot.x += v * Math.cos(bot.a) * dt; bot.y += v * Math.sin(bot.a) * dt; bot.roll += v * dt;
    readout(alpha, false);
  }
  function readout(alpha, now) {
    var t = performance.now();
    if (!now && t - shown < 120) return;
    shown = t;
    errEl.textContent = Math.round(Math.abs(alpha) * 180 / Math.PI) + "°";
    var left = Math.round(100 * (1 - at / Math.max(1, path.length - 1)));
    leftEl.textContent = TR ? "%" + left : left + "%";
  }

  function tape(p) {
    if (p.length < 2) return;
    ctx.beginPath(); ctx.moveTo(p[0][0], p[0][1]);
    for (var i = 1; i < p.length; i++) ctx.lineTo(p[i][0], p[i][1]);
    ctx.lineWidth = 11 * S; ctx.lineJoin = "round"; ctx.lineCap = "butt"; ctx.strokeStyle = "#000"; ctx.stroke();
  }
  var MARK = ["1011", "0100", "1101", "0010"];
  function robot() {
    ctx.save(); ctx.translate(bot.x, bot.y); ctx.rotate(bot.a); ctx.scale(S * 1.2, S * 1.2);
    [-25, 17].forEach(function (y) {                   // wheels, with moving treads
      ctx.fillStyle = "#000"; ctx.fillRect(-15, y, 27, 8);
      ctx.fillStyle = "#888";
      for (var k = 0; k < 4; k++) ctx.fillRect(-15 + (k * 6.5 + bot.roll) % 26, y + 1, 1.5, 6);
    });
    ctx.fillStyle = "#0b45c9"; ctx.fillRect(-30, -16, 56, 32);    // board
    ctx.fillStyle = "#000"; ctx.fillRect(-27, -11, 9, 22);        // battery
    ctx.fillStyle = "#fff"; ctx.fillRect(-14, -14, 28, 28);       // tracking marker
    ctx.fillStyle = "#000"; ctx.fillRect(-11, -11, 22, 22);
    ctx.fillStyle = "#fff";
    MARK.forEach(function (row, r) { for (var c = 0; c < 4; c++) if (row[c] === "1") ctx.fillRect(-8 + c * 4, -8 + r * 4, 4.2, 4.2); });
    ctx.fillRect(19, -9, 5, 5); ctx.fillRect(19, 4, 5, 5);        // front
    ctx.restore();
  }
  function paint() { ctx.clearRect(0, 0, W, H); tape(path); robot(); }

  function frame(t) {
    if (!running) return;
    var dt = Math.max(0, Math.min(0.05, (t - last) / 1000)); last = t;
    step(dt / 2); if (running) step(dt / 2);
    paint(); if (running) requestAnimationFrame(frame);
  }
  function go() {
    if (running || path.length < 2) return;
    if (at >= path.length - 1) place();
    running = true; driveBtn.textContent = STOP; last = performance.now(); requestAnimationFrame(frame);
  }
  function stop() { running = false; driveBtn.textContent = GO; }

  function pos(e) {
    var r = cv.getBoundingClientRect();
    return [Math.max(6, Math.min(W - 6, e.clientX - r.left)), Math.max(6, Math.min(H - 6, e.clientY - r.top))];
  }
  var kept;
  cv.addEventListener("pointerdown", function (e) {
    if (e.button || drawing) return;
    stop(); kept = { path: path, own: own, at: at };
    drawing = true; cv.setPointerCapture(e.pointerId); path = [pos(e)]; paint();
  });
  cv.addEventListener("pointermove", function (e) {
    if (!drawing) return;
    var q = pos(e), l = path[path.length - 1];
    if (Math.hypot(q[0] - l[0], q[1] - l[1]) > 3) { path.push(q); paint(); }
  });
  function done() {
    if (!drawing) return;
    drawing = false;
    var p = path.length > 1 ? resample(path) : path;
    if (p.length < 12) { path = kept.path; own = kept.own; at = kept.at; paint(); return; }  // a tap, not a line
    path = p; own = true; at = 0; go();
  }
  cv.addEventListener("pointerup", done);
  cv.addEventListener("pointercancel", done);
  driveBtn.addEventListener("click", function () { if (running) stop(); else go(); });
  resetBtn.addEventListener("click", function () { stop(); own = false; path = resample(startLine()); place(); readout(0, true); paint(); });

  document.querySelectorAll(".lang a").forEach(function (a) {   // keep the section when switching language
    a.addEventListener("click", function () { a.hash = location.hash; });
  });

  size();
  window.addEventListener("resize", size);
  if (!calm) setTimeout(function () { if (!own && !drawing) go(); }, 900);
})();
