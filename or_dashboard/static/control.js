/* The main page. Polls /api/control/state every 0.5 s; the picture is a Motion-JPEG stream.
   The picture, the drawing on it and the status items are in view.js (window.View), shared with the Auto page.
   Text from the API goes in with textContent only (never as HTML). The only POSTs are the model menu and the thresholds
   (/api/control/model, /api/control/thresholds): nothing here talks to the robot. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var V = window.View, el = V.el, colorOf = V.colorOf, TOOLS = V.TOOLS;
  var open = null, S = null, thrBusyUntil = 0;

  function chip(key) { return S && S.chips.filter(function (c) { return c.key === key; })[0]; }
  function post(path, body) {
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
      .then(function (r) { return r.json().catch(function () { return { ok: false, error: "server " + r.status }; }); });
  }

  /* ---------- status items ---------- */
  function drawStatus() { V.status(S ? S.chips : [], open); }
  function drawDetail() { V.detail($("detail"), open && chip(open)); }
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

  /* ---------- picture overlay (view.js): shading, detection masks, then the target with its jaw line and countdown ---------- */
  function drawOverlay() { V.draw($("over"), S, A && A.reach_key, armTarget); }
  function redraw() { if (S) drawOverlay(); }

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
  var refused = null;                                      // a refused plan stays on the picture for a moment: it shows WHY
  var cutNote = "";                                        // "not fully in the picture": stays until the next click or Home
  function armTarget(svg) {
    if (refused && performance.now() > refused.until) refused = null;
    var p = planInfo ? planInfo.plan : (refused && refused.plan);
    if (!p) { drawRot(null); return; }
    drawRot(p);
    V.target(svg, p, planInfo ? p.countdown_s - (performance.now() - planInfo.t0) / 1000 : null);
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
    $("arm-grip").disabled = busy || !A.enabled || (!A.dry_run && !A.ready && !A.grip_ok);
    $("arm-home").disabled = busy || !A.enabled || (!A.dry_run && !A.ready);
    $("arm-tray").disabled = busy || !A.enabled || A.at_tray || (!A.dry_run && !A.ready);
    drawFlip(); drawDir(busy);
    if (A.reach_key) V.loadReach(A.reach_key, redraw);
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
    V.notes(s);
    var cal = s.calibration;                                     // the calibration comes from hand_eye.json; the old file only with this warning
    V.banner($("calwarn"), cal && cal.warning);
    drawArm(s.arm_move);
    drawOverlay();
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
  V.live($("video"), $("recon"));

  buildRows();
  tick();
})();
