/* The main page. Polls /api/control/state every 0.5 s; the picture is a Motion-JPEG stream.
   Text from the API goes in with textContent only (never as HTML). The only POSTs are the model menu and the thresholds
   (/api/control/model, /api/control/thresholds): nothing here talks to the robot. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var NS = "http://www.w3.org/2000/svg";
  var TOOLS = ["stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers"];
  var COLORS = { "stick": "#4f9dff", "scissors": "#3fd28b", "round box": "#19c6c0", "scissors_large": "#ff6fcf",
                 "scissors_small": "#ff9a2e", "tweezers": "#ffe14d" };
  var GREY = "#8ea6a8";
  var open = null, S = null, thrBusyUntil = 0;

  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; }
  function colorOf(name) { return COLORS[name] || GREY; }
  function okWord(c) { return c.ok === null || c.ok === undefined ? "unknown" : (c.ok ? (c.warn ? "warn" : "yes") : "no"); }
  function chip(key) { return S && S.chips.filter(function (c) { return c.key === key; })[0]; }
  function post(path, body) {
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
      .then(function (r) { return r.json().catch(function () { return { ok: false, error: "server " + r.status }; }); });
  }

  /* ---------- status items ---------- */
  function drawStatus() {
    ["robot", "camera", "model"].forEach(function (k) {
      var c = chip(k), b = $("st-" + k);
      if (!c) return;
      b.dataset.ok = okWord(c);
      b.querySelector(".v").textContent = c.text;
      b.title = c.detail || "";
      if (k === "camera") b.querySelector(".dev").hidden = !c.dev;
      if (k === "model" && c.models && c.models.loading) { b.dataset.ok = "unknown"; b.querySelector(".v").textContent = "loading " + c.models.loading + " ..."; }
    });
    ["robot", "camera"].forEach(function (k) { $("st-" + k).setAttribute("aria-expanded", String(open === k)); });
  }
  function drawDetail() {
    var box = $("detail"), c = open && chip(open);
    if (!c) { box.hidden = true; return; }
    box.hidden = false; box.textContent = "";
    box.appendChild(el("h3", null, c.title));
    var ul = el("ul");
    c.items.forEach(function (it) {
      var li = el("li");
      li.appendChild(el("span", "k", it.name));
      li.appendChild(el("span", it.ok === null || it.ok === undefined ? "u" : (it.ok ? "y" : "n"), it.value == null ? (it.ok ? "yes" : "no") : String(it.value)));
      ul.appendChild(li);
    });
    box.appendChild(ul);
    if (c.detail) box.appendChild(el("p", null, c.detail));
  }
  function toggleDetail(k) { open = open === k ? null : k; closeMenu(); drawStatus(); drawDetail(); }
  $("st-robot").addEventListener("click", function () { toggleDetail("robot"); });
  $("st-camera").addEventListener("click", function () { toggleDetail("camera"); });

  /* ---------- model menu ---------- */
  function menuOpen() { return !$("models").hidden; }
  function closeMenu() { $("models").hidden = true; $("st-model").setAttribute("aria-expanded", "false"); }
  function drawMenu() {
    var c = chip("model"); if (!c || !c.models) return;
    var m = c.models, ul = $("models-list");
    $("models-dir").textContent = m.folder || "-";
    ul.textContent = "";
    if (!m.files.length) ul.appendChild(el("li", "empty", "No .pt files in this folder."));
    m.files.forEach(function (f) {
      var li = el("li"), b = el("button", "pick", f);
      b.type = "button"; b.setAttribute("role", "option");
      b.setAttribute("aria-selected", String(f === m.current));
      if (f === m.current) b.classList.add("cur");
      b.disabled = !!m.loading;
      b.addEventListener("click", function () {
        if (f === m.current) { closeMenu(); return; }
        $("models-msg").textContent = "Loading " + f + " ...";
        post("/api/control/model", { name: f }).then(function (r) { if (!r.ok) $("models-msg").textContent = r.error; });
      });
      li.appendChild(b); ul.appendChild(li);
    });
    var msg = m.loading ? "Loading " + m.loading + " - the video keeps running." : (m.error || "");
    $("models-msg").textContent = msg;
    $("models-msg").className = "menu-msg" + (m.error && !m.loading ? " bad" : "");
  }
  $("st-model").addEventListener("click", function () {
    var show = !menuOpen();
    open = null; drawDetail(); drawStatus();
    $("models").hidden = !show; $("st-model").setAttribute("aria-expanded", String(show));
    if (show) drawMenu();
  });
  $("model-info").addEventListener("click", function () { closeMenu(); open = "model"; drawDetail(); });
  document.addEventListener("keydown", function (e) { if (e.key === "Escape") { closeMenu(); if (open) { open = null; drawDetail(); drawStatus(); } } });
  document.addEventListener("click", function (e) { if (menuOpen() && !e.target.closest(".model-wrap")) closeMenu(); });

  /* ---------- picture overlay: reach shading (light), detection masks, the target with its jaw line and countdown. Nothing else. ---------- */
  function shape(svg, tag, attrs, cls) {
    var e = document.createElementNS(NS, tag);
    Object.keys(attrs).forEach(function (k) { e.setAttribute(k, attrs[k]); });
    if (cls) e.setAttribute("class", cls);
    svg.appendChild(e);
    return e;
  }
  function drawOverlay(det, frame, ov, view) {
    var svg = $("over");
    ov = ov || {}; view = view || {};
    svg.classList.toggle("late", !!ov.stale && !ov.cleared);   // not "stale": live.css has a global .stale badge (light, centred) that made this layer a white box
    var w = det.width || frame.width || 640, h = det.height || frame.height || 480;
    svg.setAttribute("viewBox", "0 0 " + w + " " + h);
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (view.moving) return;                             // the picture moves: no boxes, no shading, no target
    armReach(svg);
    if (!ov.cleared) {
      det.detections.forEach(function (d) {
        if (!d.polygon || d.polygon.length <= 2) return;
        var col = colorOf(d["class"]);
        shape(svg, "polygon", { points: d.polygon.map(function (q) { return q[0] + "," + q[1]; }).join(" "), stroke: col, fill: col }, "poly");
      });
    }
    var first = S && S.take_first;                       // the highest tool: take it first
    if (first && !ov.cleared) {
      var x = first.at[0], y = first.at[1];
      shape(svg, "circle", { cx: x, cy: y, r: 13 }, "firstdot");
      shape(svg, "text", { x: x, y: y + 6 }, "firstnum").textContent = "1";
      shape(svg, "text", { x: x, y: y + 30 }, "firstlab").textContent = "take first" + (first.level ? " (about level)" : " - " + first.height_mm + " mm high");
    }
    armTarget(svg);
  }
  function redraw() { if (S) drawOverlay(S.detections, S.frame, S.overlay, S.view); }

  /* ---------- click-to-move (the arm MOVES) ----------
     A click -> /api/arm/plan: the server decides what it means (tool: pick; empty spot: put down / look closer). The target is shown with a
     countdown on the picture; then /api/arm/go: the same for a pick, a put-down and the empty test, on the table and in the tray. The server checks everything again. STOP (button, Space) cancels and stops, always.
     The status line shows the SERVER's plain sentence; robot protocol text never comes to this page's screen. */
  var A = null, planInfo = null, countTimer = null, armBusy = false;
  function armPost(path, body) {
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) })
      .then(function (r) { return r.json().catch(function () { return { ok: false }; }); })
      .catch(function () { return { ok: false }; });
  }
  function setStatus(st) {
    var p = $("arm-status");
    p.textContent = st.text; p.dataset.kind = st.kind;
  }
  function answered(r, lost) { setStatus(r.status || { text: lost || "No answer from the dashboard", kind: "bad" }); }
  var reach = { key: "", red: "", strip: null, loading: false };
  function loadReach(key) {                                  // what the arm cannot reach, in THIS view (new key = new view)
    if (reach.loading) return;
    reach.loading = true;
    fetch("/api/arm/reach", { cache: "no-store" }).then(function (r) { return r.json(); }).then(function (r) {
      reach.key = r.available ? r.key : key;
      reach.red = r.available ? r.red.map(function (q) { return "M" + q[0] + " " + q[1] + "H" + q[2] + "V" + q[3] + "H" + q[0] + "Z"; }).join("") : "";
      reach.strip = r.available ? r.no_depth : null;
    }).catch(function () { reach.key = key; reach.red = ""; reach.strip = null; }).then(function () { reach.loading = false; redraw(); });
  }
  function armReach(svg) {
    if (!A || !A.reach_key || A.reach_key !== reach.key) return;
    var n = reach.strip;
    if (n) shape(svg, "rect", { x: n[0], y: n[1], width: n[2] - n[0], height: n[3] - n[1] }, "nodepth");
    if (reach.red) shape(svg, "path", { d: reach.red }, "reach");
  }
  var refused = null;                                      // a refused plan stays on the picture for a moment: it shows WHY
  var cutNote = "";                                        // "not fully in the picture": stays until the next click or Home
  function armTarget(svg) {
    if (refused && performance.now() > refused.until) refused = null;
    var p = planInfo ? planInfo.plan : (refused && refused.plan);
    if (!p) { drawRot(null); return; }
    drawPlan(svg, p.draw);
    drawRot(p);
    var u = p.pixel[0], v = p.pixel[1];
    shape(svg, "circle", { cx: u, cy: v, r: 9 }, "target");
    [[-15, 0, -5, 0], [5, 0, 15, 0], [0, -15, 0, -5], [0, 5, 0, 15]].forEach(function (d) {
      shape(svg, "line", { x1: u + d[0], y1: v + d[1], x2: u + d[2], y2: v + d[3] }, "target");
    });
    if (!planInfo) return;             // the countdown sits beside the target, so fingertips and contacts stay visible
    var x = u > 580 ? u - 34 : u + 34, y = v < 50 ? v + 34 : v - 34;
    var left = Math.max(1, Math.ceil(p.countdown_s - (performance.now() - planInfo.t0) / 1000));
    shape(svg, "circle", { cx: x, cy: y, r: 17 }, "badge");
    shape(svg, "text", { x: x, y: y + 8 }, "count").textContent = String(left);
  }
  /* ---------- orientation panel: tool axis, wanted closing axis, planned turn, enabled / blocked and WHY (server: rotation_gate.py) ---------- */
  function deg(v) { return v === null || v === undefined ? "-" : Math.round(v) + "\u00b0"; }
  function drawRot(p) {
    var r = p && p.rotation, box = $("rot");
    box.hidden = !r || r.state === "n/a";
    if (box.hidden) { return; }
    var st = $("rot-state");
    st.textContent = { blocked: "BLOCKED", enabled: "ENABLED", not_needed: "no turn needed" }[r.state] || r.state;
    st.dataset.s = r.state;
    $("rot-tool").textContent = deg(r.tool_deg) + (p.orient && p.orient.length_mm ? "  (" + Math.round(p.orient.length_mm) + " mm long)" : "");
    $("rot-close").textContent = deg(r.closing_deg) + "  (tool + 90\u00b0, mod 180)";
    $("rot-turn").textContent = r.tool_deg === null ? "-" : (r.planned_deg > 0 ? "+" : "") + r.planned_deg + "\u00b0 about the table normal" + (r.state === "blocked" ? "  (NOT sent)" : "");
    $("rot-jaw").textContent = deg(r.jaw_after_deg) + (r.state === "blocked" ? "  if turned; now: " + deg(r.jaw_ref_deg) : "");
    $("rot-why").textContent = r.reason || "";
    $("rot-why").dataset.s = r.state;
    var ul = $("rot-gates"); while (ul.firstChild) ul.removeChild(ul.firstChild);
    r.gates.forEach(function (g) {
      var li = el("li", g.ok === true ? "ok" : g.ok === false ? (g.intentional ? "off" : "bad") : "unk");
      li.textContent = (g.ok === true ? "\u2713 " : g.ok === false ? "\u2717 " : "? ") + g.label + " - " + g.text;
      ul.appendChild(li);
    });
  }
  function dzBad() {                                         // the same rule as the server (grasp_height.py): whole mm, min ... max, never clamped here
    var rg = (A && A.dz_range_mm) || [1, 60], t = $("arm-dz").value.trim(), v = Number(t);
    if (t === "") return "";                                 // empty = the default, chosen by the server
    if (!isFinite(v) || v !== Math.floor(v) || v < rg[0] || v > rg[1]) return "Grasp height must be " + rg[0] + " to " + rg[1] + " mm (whole number)";
    return "";
  }
  function drawDz(p) {                                         // a refusal or an ambiguity note, never a silent change
    var n = $("dz-note"), r = p && p.dz_report, bad = dzBad();
    n.textContent = bad || cutNote || (r && r.ambiguity) || "";
    n.dataset.kind = n.textContent ? "warn" : "ok";
  }
  function line(svg, l, cls) { shape(svg, "line", { x1: l[0][0], y1: l[0][1], x2: l[1][0], y2: l[1][1] }, cls); }
  function drawPlan(svg, d) {                              // one layer for every tool: what the server says the robot will really do
    if (!d) return;
    (d.pads_desired || []).forEach(function (q) { shape(svg, "polygon", { points: q.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "pad want"); });
    if (d.tweezers) {                                          // joined end (square), tips (triangle), suggested grasp (cross)
      var tw = d.tweezers;
      if (tw.joined) shape(svg, "rect", { x: tw.joined[0] - 5, y: tw.joined[1] - 5, width: 10, height: 10 }, "twjoin");
      if (tw.tip) shape(svg, "polygon", { points: (tw.tip[0] - 6) + "," + (tw.tip[1] + 5) + " " + (tw.tip[0] + 6) + "," + (tw.tip[1] + 5) + " " + tw.tip[0] + "," + (tw.tip[1] - 7) }, "twtip");
      if (tw.grasp) shape(svg, "circle", { cx: tw.grasp[0], cy: tw.grasp[1], r: 4 }, "twgrasp");
    }
    if (d.held) shape(svg, "polygon", { points: d.held.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "held");
    (d.pads || []).forEach(function (q) { shape(svg, "polygon", { points: q.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "pad"); });
    if (d.axis) line(svg, d.axis, "axis");
    if (d.jaw) line(svg, d.jaw, "jawline" + (d.jaw_warn ? " warn" : ""));
    (d.contacts || []).forEach(function (c) { shape(svg, "circle", { cx: c[0], cy: c[1], r: 3 }, "contact"); });
    if (d.turn) shape(svg, "text", { x: Math.min(d.at[0] + 16, 470), y: Math.min(d.at[1] + 30, 470) }, "turnlab").textContent = d.turn;
    if (d.dest) {                                          // where it will be put down, and how it will lie there
      line(svg, [d.at, d.dest], "destpath");
      if (d.dest_axis) line(svg, d.dest_axis, "destaxis");
      shape(svg, "circle", { cx: d.dest[0], cy: d.dest[1], r: 12 }, "destmark");
    }
  }
  function pictureXY(e) {                                    // the <img> letterboxes the 640x480 picture (object-fit: contain)
    var r = $("video").getBoundingClientRect(), w = (S && S.frame && S.frame.width) || 640, h = (S && S.frame && S.frame.height) || 480;
    var sc = Math.min(r.width / w, r.height / h), cw = w * sc, ch = h * sc, ox = r.left + (r.width - cw) / 2, oy = r.top + (r.height - ch) / 2;
    var u = (e.clientX - ox) / sc, v = (e.clientY - oy) / sc;
    return (u < 0 || v < 0 || u >= w || v >= h) ? null : { u: u, v: v };
  }
  function countingDown() { return !!countTimer; }
  function stopCount() { if (countTimer) { clearInterval(countTimer); countTimer = null; } }

  document.querySelector(".live").addEventListener("click", function (e) {
    if (!A || !A.enabled) return;
    if (A.moving || A.gripping || A.cycle || countingDown() || armBusy || (S && S.view && S.view.moving)) return;    // clicks are paused
    var xy = pictureXY(e);
    if (!xy) return;
    var badDz = dzBad(); if (badDz) { drawDz(null); setStatus({ text: badDz, kind: "warn" }); return; }          // nothing is sent with a bad height
    askPlan(xy);
  });
  var flipOn = false;                                      // Flip 180: a switch for the NEXT put-down; off again when nothing is held (drawFlip)
  var stopCalls = 0;                                       // STOP pressed while the server still measures: its answer must not start a countdown
  function askPlan(xy) {
    var asked = stopCalls;
    planInfo = null;
    armBusy = true; refused = null; setStatus({ text: "Measuring...", kind: "busy" }); drawFlip();
    armPost("/api/arm/plan", { u: xy.u, v: xy.v, source: "click", dz: $("arm-dz").value, turn: flipOn ? 180 : 0 }).then(function (r) {
      armBusy = false;
      if (asked !== stopCalls) { armPost("/api/arm/cancel", {}); redraw(); return; }
      cutNote = (r.ok && r.plan && r.plan.cut_note) || "";
      answered(r);
      if (!r.ok || !r.plan || !r.plan.allowed) {
        planInfo = null;
        if (r.ok && r.plan) { refused = { plan: r.plan, until: performance.now() + 3000 }; setTimeout(redraw, 3100); }
        redraw(); return;
      }
      planInfo = { plan: r.plan, t0: performance.now() };
      countTimer = setInterval(armTick, 100);
      armTick();
    });
  }
  function flipBusy() { return !A || !!A.moving || !!A.gripping || !!A.cycle || countingDown() || armBusy; }
  function drawFlip() {
    var b = $("arm-flip"), busy = flipBusy();
    if (A && !A.holding && !busy) flipOn = false;           // put down (or let go): the next tool starts without it
    $("arm-flip-row").hidden = !(A && A.can_flip);
    b.disabled = busy;                                      // what is counting down keeps the way it was shown
    b.setAttribute("aria-pressed", String(flipOn));
    $("arm-flip-state").textContent = flipOn ? "on" : "off";
  }
  $("arm-flip").addEventListener("click", function () {
    if (flipBusy() || !A.can_flip) return;
    flipOn = !flipOn; drawFlip();
  });
  /* ---------- HOME with a full turn of wrist 3: the server sends nothing until the warning's countdown is over ---------- */
  var homeWarn = null;                                     // {w: the server's warning, t0}
  function dropHomeWarn() { if (homeWarn) { homeWarn = null; stopCount(); } $("home-warn").hidden = true; }
  function homeTick() {
    if (!homeWarn) { stopCount(); return; }
    var left = homeWarn.w.countdown_s - (performance.now() - homeWarn.t0) / 1000;
    $("home-warn-left").textContent = String(Math.max(0, Math.ceil(left)));
    if (left > 0) return;
    var token = homeWarn.w.token;
    dropHomeWarn(); armBusy = true;
    armPost("/api/arm/home", { token: token }).then(function (r) { armBusy = false; answered(r); redraw(); });
  }
  function askHome() {
    var asked = stopCalls;
    planInfo = null; cutNote = ""; stopCount(); armBusy = true; redraw();
    armPost("/api/arm/home", {}).then(function (r) {
      armBusy = false;
      if (r.warning && asked !== stopCalls) { armPost("/api/arm/cancel", {}); redraw(); return; }
      answered(r);
      if (r.warning) {
        homeWarn = { w: r.warning, t0: performance.now() };
        $("home-warn-text").textContent = r.warning.text; $("home-warn").hidden = false;
        countTimer = setInterval(homeTick, 100); homeTick();
      }
      redraw();
    });
  }
  $("home-warn-cancel").addEventListener("click", function () {
    dropHomeWarn();
    armPost("/api/arm/cancel", {}).then(function (r) { answered(r); redraw(); });
  });
  function armTick() {
    if (!planInfo) { stopCount(); return; }
    var p = planInfo.plan;
    if (p.countdown_s - (performance.now() - planInfo.t0) / 1000 > 0) { redraw(); return; }
    stopCount();
    var plan = planInfo; armBusy = true;
    armPost("/api/arm/go", { token: p.token }).then(function (r) {
      armBusy = false;
      if (planInfo === plan) planInfo = null;
      answered(r);
      redraw();
    });
  }
  function armStop() {
    stopCalls++; stopCount(); dropHomeWarn(); planInfo = null; refused = null; redraw();
    armPost("/api/arm/stop", {}).then(function (r) { answered(r, "STOP not sent - use the e-stop on the tablet"); });
  }
  $("arm-stop").addEventListener("click", armStop);
  document.addEventListener("keydown", function (e) {
    if (e.code === "Space" && A) { e.preventDefault(); if (!e.repeat) armStop(); }
  });
  document.addEventListener("keyup", function (e) { if (e.code === "Space" && A) e.preventDefault(); });
  $("arm-grip").addEventListener("click", function () {
    var word = A && A.gripper && A.gripper.closed === false ? "GRIP" : "RELEASE";
    planInfo = null; stopCount(); redraw();
    setStatus({ text: word === "GRIP" ? "Closing..." : "Opening...", kind: "busy" });
    armPost("/api/arm/gripper", { word: word }).then(function (r) { answered(r); });
  });
  $("arm-home").addEventListener("click", askHome);
  $("arm-tray").addEventListener("click", function () {
    planInfo = null; cutNote = ""; stopCount(); redraw();
    armPost("/api/arm/tray", {}).then(function (r) { answered(r); });
  });
  /* ---------- which way the tools go: the server remembers it and refuses a change while the arm moves or holds a tool ---------- */
  var dirBtns = [].slice.call(document.querySelectorAll(".arm-dir-btn"));
  dirBtns.forEach(function (b) {
    b.addEventListener("click", function () {
      if (!A || !A.can_switch || flipBusy() || homeWarn || b.dataset.dir === A.direction) return;
      planInfo = null; refused = null; cutNote = "";
      armPost("/api/arm/direction", { direction: b.dataset.dir }).then(function (r) { answered(r); redraw(); });
    });
  });
  function drawDir(busy) {
    $("arm-dir").hidden = !A.fixed;
    dirBtns.forEach(function (b) {
      b.setAttribute("aria-pressed", String(b.dataset.dir === A.direction));
      b.disabled = busy || !A.can_switch;
    });
  }
  function drawArm(a) {
    A = a && a.present ? a : null;
    var on = !!A;
    $("arm").hidden = !on; $("arm-stop").hidden = !on;
    if (!on) return;
    var busy = !!A.moving || !!A.gripping || !!A.cycle || countingDown() || armBusy;
    if (!armBusy) setStatus(A.status);
    var closed = A.gripper ? A.gripper.closed : null;
    $("arm-grip").textContent = closed === false ? "Close" : "Open";
    var partly = closed && !A.holding && A.gripper.pos !== null && A.gripper.pos < 225;      // opened only as far as the last tool needed
    $("arm-grip-state").textContent = "gripper: " + (closed === null ? "unknown" : (partly ? "partly open" : (closed ? "closed" : "open")));
    var rg = A.dz_range_mm || [1, 60]; $("arm-dz").min = rg[0]; $("arm-dz").max = rg[1];
    drawDz(planInfo ? planInfo.plan : (refused && refused.plan));
    $("arm-dz").disabled = busy;                              // no height change while the arm moves; the camera stays visible
    $("arm-grip").disabled = busy || !A.enabled || (!A.dry_run && !A.ready);
    $("arm-home").disabled = busy || !A.enabled || (!A.dry_run && !A.ready);
    $("arm-tray").disabled = busy || !A.enabled || A.at_tray || (!A.dry_run && !A.ready);
    drawFlip(); drawDir(busy);
    if (A.reach_key && A.reach_key !== reach.key) loadReach(A.reach_key);
  }

  /* ---------- the count ---------- */
  function buildRows() {
    var ul = $("rows");
    TOOLS.forEach(function (name) {
      var li = el("li"); li.dataset.cls = name;
      var sw = el("span", "sw"); sw.style.background = colorOf(name);
      li.appendChild(sw); li.appendChild(el("span", "nm", name.replace("_", " "))); li.appendChild(el("span", "n", "0"));
      li.title = "";
      ul.appendChild(li);
    });
  }
  function drawCounts(counts, total, updating) {
    var n = {}, known = {};
    (counts || []).forEach(function (c) { n[c["class"]] = c.n; known[c["class"]] = c.known !== false; });
    TOOLS.forEach(function (name) {
      var li = $("rows").querySelector('[data-cls="' + name + '"]'), k = n[name] || 0, sees = known[name] !== false;
      li.querySelector(".n").textContent = sees ? String(k) : "-";
      li.classList.toggle("zero", sees && k === 0);
      li.classList.toggle("unseen", !sees);
      li.title = sees ? "" : "this model does not know " + name;
    });
    $("total").textContent = String(total || 0);
    $("total-unit").textContent = total === 1 ? "tool" : "tools";
    $("updating").hidden = !updating;
  }

  /* ---------- thresholds ---------- */
  var sliders = {};
  function buildSliders(t) {
    var box = $("thr-sliders");
    TOOLS.forEach(function (name) {
      var row = el("label", "thr-row"), id = "thr-" + name.replace(/\W/g, "_");
      var sw = el("span", "sw"); sw.style.background = colorOf(name);
      var nm = el("span", "nm", name.replace("_", " "));
      var input = el("input"); input.type = "range"; input.id = id;
      input.min = t.min; input.max = t.max; input.step = t.step; input.value = t.values[name];
      input.style.accentColor = colorOf(name);
      var val = el("output", "val", Number(t.values[name]).toFixed(2)); val.htmlFor = id;
      input.addEventListener("input", function () { val.textContent = Number(input.value).toFixed(2); thrBusyUntil = Date.now() + 2000; });
      input.addEventListener("change", function () {
        var v = {}; v[name] = Number(input.value); thrBusyUntil = Date.now() + 1500;
        post("/api/control/thresholds", { values: v }).then(function (r) { $("thr-msg").textContent = r.ok ? "saved" : r.error; });
      });
      row.appendChild(sw); row.appendChild(nm); row.appendChild(input); row.appendChild(val);
      box.appendChild(row);
      sliders[name] = { input: input, val: val };
    });
  }
  function drawSliders(t) {
    if (!t) return;
    if (!Object.keys(sliders).length) buildSliders(t);
    if (Date.now() < thrBusyUntil) return;              // do not fight a slider that is being moved
    TOOLS.forEach(function (name) {
      var s = sliders[name], v = t.values[name];
      if (document.activeElement !== s.input && Number(s.input.value) !== v) { s.input.value = v; s.val.textContent = Number(v).toFixed(2); }
    });
    if (t.error && !$("thr-msg").textContent) $("thr-msg").textContent = t.error;
  }
  $("thr-btn").addEventListener("click", function () {
    var p = $("thr-panel"), show = p.hidden;
    p.hidden = !show; $("thr-btn").setAttribute("aria-expanded", String(show));
  });
  $("thr-reset").addEventListener("click", function () {
    thrBusyUntil = 0;
    post("/api/control/thresholds", { reset: true }).then(function (r) { $("thr-msg").textContent = r.ok ? "reset to 0.35" : r.error; });
  });

  /* ---------- render ---------- */
  function render(s) {
    S = s;
    drawStatus(); if (open) drawDetail(); if (menuOpen()) drawMenu();
    var model = chip("model"), cam = chip("camera");
    var warn = $("warn");
    if (model && model.detail && model.ok) { warn.hidden = false; warn.textContent = "Warning: " + model.detail; } else warn.hidden = true;
    var cw = $("calwarn"), cal = s.calibration;                  // the calibration comes from hand_eye.json; the old file only with this warning
    if (cal && cal.warning) { cw.hidden = false; cw.textContent = cal.warning; } else cw.hidden = true;
    var msgs = [];
    if (model && !model.ok) msgs.push("No model: " + (model.detail || "not loaded") + " - the picture is live but nothing is detected.");
    if (model && model.models && model.models.error && !model.models.loading) msgs.push(model.models.error);
    if (s.detections.error) msgs.push(s.detections.error);
    if (cam && !cam.ok) msgs.push("The camera is not streaming.");
    var view = s.view || {};
    $("moving").hidden = !view.moving;
    document.querySelector("figure.live").classList.toggle("is-moving", !!view.moving);
    var note = !s.frame.seq ? "Waiting for the camera" : (view.moving ? "" : view.warning || "");
    $("viewwarn").hidden = !note; $("viewwarn").textContent = note;
    $("err").hidden = !msgs.length; $("err").textContent = msgs.join("  ");
    drawArm(s.arm_move);
    drawOverlay(s.detections, s.frame, s.overlay, s.view);
    drawCounts(s.counts, s.total, s.updating);
    drawSliders(s.thresholds);
  }

  function tick() {
    fetch("/api/control/state", { cache: "no-store" }).then(function (r) {
      if (r.status === 404) { throw new Error("This mode has no main page. Open /collect."); }
      if (!r.ok) throw new Error("server " + r.status);
      return r.json();
    }).then(function (s) { render(s); }).catch(function (e) {
      var err = $("err"); err.hidden = false; err.textContent = "Lost the dashboard: " + e.message;
    }).then(function () { setTimeout(tick, 500); });
  }
  /* ---------- the live picture: never black ----------
     The <img> starts on /control/frame.jpg (set in the HTML), so a refresh shows the newest picture at once. The
     Motion-JPEG stream is read here with fetch(), one whole JPEG at a time; every frame is decoded off-screen
     (a hidden Image) and only then swapped in, so the visible picture is never empty or half-drawn. If no frame
     arrives for STALL_MS, or the stream ends or fails, the last picture stays and the stream is reopened (new ?t=)
     every RETRY_MS, for ever. A hidden tab closes its stream and reopens it when it is shown again. */
  var STALL_MS = 2000, RETRY_MS = 2000;
  var vid = $("video"), recon = $("recon");
  var st = { gen: 0, ctl: null, last: 0, retry: null, shown: null, nShown: 0, nMade: 0 };

  function noPicture() { if (!st.shown) vid.style.visibility = "hidden"; }    // no broken-image icon while there is no picture yet
  vid.addEventListener("error", noPicture);
  if (vid.complete && !vid.naturalWidth) noPicture();
  function swapIn(url, n) {                                  // decode first, then show: no black gap, no half picture
    var im = new Image();
    im.onload = function () {
      if (n < st.nShown) { URL.revokeObjectURL(url); return; }   // an older frame finished late: drop it
      var old = st.shown;
      vid.style.visibility = "";                         // a real picture now (it was hidden while there was none)
      vid.src = url; st.shown = url; st.nShown = n;
      if (old) URL.revokeObjectURL(old);
    };
    im.onerror = function () { URL.revokeObjectURL(url); };
    im.src = url;
  }
  function gotFrame(bytes) {
    st.last = Date.now(); recon.hidden = true;
    swapIn(URL.createObjectURL(new Blob([bytes], { type: "image/jpeg" })), ++st.nMade);
  }
  function concat(a, b) { var c = new Uint8Array(a.length + b.length); c.set(a, 0); c.set(b, a.length); return c; }
  function parseParts(buf) {                                 // the server writes: --frame, headers incl. Content-Length, blank line, JPEG
    for (;;) {
      var i = -1;
      for (var k = 0; k + 3 < buf.length && k < 400; k++) {
        if (buf[k] === 13 && buf[k + 1] === 10 && buf[k + 2] === 13 && buf[k + 3] === 10) { i = k; break; }
      }
      if (i < 0) return buf;
      var m = /Content-Length:\s*(\d+)/i.exec(String.fromCharCode.apply(null, buf.subarray(0, i)));
      if (!m) { buf = buf.subarray(i + 4); continue; }
      var total = i + 4 + Number(m[1]);
      if (buf.length < total) return buf;
      gotFrame(buf.slice(i + 4, total));
      buf = buf.subarray(total);
    }
  }
  function stopStream() {
    st.gen++;
    if (st.retry) { clearTimeout(st.retry); st.retry = null; }
    if (st.ctl) { try { st.ctl.abort(); } catch (e) { /* already closed */ } st.ctl = null; }
  }
  function startStream() {
    stopStream();
    var gen = st.gen, ctl = new AbortController();
    st.ctl = ctl; st.last = Date.now();
    function again() { if (gen === st.gen && !document.hidden) { stopStream(); st.retry = setTimeout(startStream, RETRY_MS); } }
    fetch("/control/stream.mjpg?t=" + Date.now(), { cache: "no-store", signal: ctl.signal }).then(function (r) {
      if (!r.ok || !r.body) throw new Error("stream " + r.status);
      var rd = r.body.getReader(), buf = new Uint8Array(0);
      return (function pump() {
        return rd.read().then(function (x) {
          if (gen !== st.gen) return;
          if (x.done) throw new Error("stream ended");
          buf = parseParts(concat(buf, x.value));
          return pump();
        });
      })();
    }).catch(function () { /* any failure: fall through to reconnect */ }).then(again);
  }
  function showLatest() {                                     // newest picture now, whatever the stream is doing
    fetch("/control/frame.jpg?t=" + Date.now(), { cache: "no-store" }).then(function (r) { return r.ok ? r.blob() : null; })
      .then(function (b) { if (b) swapIn(URL.createObjectURL(b), ++st.nMade); }).catch(function () { /* keep what is shown */ });
  }
  setInterval(function () {                                   // watchdog: no new frame for STALL_MS -> reconnect
    if (document.hidden) return;
    if (Date.now() - st.last > STALL_MS) {
      recon.hidden = false;
      if (st.ctl) { stopStream(); st.retry = setTimeout(startStream, 0); }
    }
  }, 500);
  document.addEventListener("visibilitychange", function () {
    if (document.hidden) { stopStream(); return; }
    showLatest(); startStream();
  });
  window.addEventListener("pagehide", stopStream);
  if (!document.hidden) startStream();

  buildRows();
  tick();
})();
