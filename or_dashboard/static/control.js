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

  /* ---------- picture overlay ---------- */
  function drawOverlay(det, frame, ov) {
    var svg = $("over");
    ov = ov || {};
    svg.classList.toggle("late", !!ov.stale && !ov.cleared);   // not "stale": live.css has a global .stale badge (light, centred) that made this layer a white box
    var w = det.width || frame.width || 640, h = det.height || frame.height || 480;
    svg.setAttribute("viewBox", "0 0 " + w + " " + h);
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    armReach(svg);
    armMarker(svg);
    if (det.crop && det.crop.length === 4) {
      var r = document.createElementNS(NS, "rect");
      r.setAttribute("x", det.crop[0]); r.setAttribute("y", det.crop[1]);
      r.setAttribute("width", det.crop[2] - det.crop[0]); r.setAttribute("height", det.crop[3] - det.crop[1]);
      r.setAttribute("class", "croparea"); svg.appendChild(r);
    }
    if (ov.cleared) return;                              // replay: a new picture, its detection is not here yet
    det.detections.forEach(function (d) {
      var col = colorOf(d["class"]);
      if (d.polygon && d.polygon.length > 2) {
        var p = document.createElementNS(NS, "polygon");
        p.setAttribute("points", d.polygon.map(function (q) { return q[0] + "," + q[1]; }).join(" "));
        p.setAttribute("class", "poly"); p.setAttribute("stroke", col); p.setAttribute("fill", col);
        svg.appendChild(p);
      }
      var t = document.createElementNS(NS, "text");
      t.setAttribute("x", Math.max(2, d.box[0])); t.setAttribute("y", Math.max(14, d.box[1] - 5));
      t.setAttribute("class", "lab"); t.setAttribute("fill", col);
      t.textContent = d["class"] + " " + d.score.toFixed(2);
      svg.appendChild(t);
    });
  }

  /* ---------- click-to-move (the arm MOVES) ----------
     click on the picture (or on a detected tool: its grasp point, else the mask centroid) -> /api/arm/plan shows the target; then a 3 s
     countdown with Cancel; only then /api/arm/go. The server checks everything again. Dry-run (default ON) sends nothing.
     STOP (button, Space) goes to /api/arm/stop at once and is never disabled. */
  var A = null, planInfo = null, countTimer = null, armBusy = false;
  function armPost(path, body) {
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}) })
      .then(function (r) { return r.json().catch(function () { return { ok: false, error: "server " + r.status }; }); })
      .catch(function (e) { return { ok: false, error: "no answer from the dashboard (" + e.message + ")" }; });
  }
  function armSay(text, cls) { var t = $("arm-target"); t.textContent = text || ""; t.className = "arm-target" + (cls ? " " + cls : ""); }
  var reach = { key: "", shapes: null, loading: false, paths: null };
  function loadReach(key) {                                  // the unreachable part of the picture (reach_map.json), fetched once per map / calibration
    if (reach.loading) return;
    reach.loading = true;
    fetch("/api/arm/reach", { cache: "no-store" }).then(function (r) { return r.json(); }).then(function (r) {
      reach.key = key; reach.shapes = r.available ? r.shapes : null; reach.paths = null;
      if (reach.shapes) {
        var q = function (list) { return list.map(function (c) { return "M" + c[0] + " " + c[1] + "L" + c[2] + " " + c[3] + "L" + c[4] + " " + c[5] + "L" + c[6] + " " + c[7] + "Z"; }).join(""); };
        var bx = reach.shapes.box;
        reach.paths = { red: q(reach.shapes.red), orange: q(reach.shapes.orange),
                        out: "M0 0H640V480H0Z M" + bx.map(function (p) { return p[0] + " " + p[1]; }).join("L") + "Z" };
      }
    }).catch(function () { reach.key = key; reach.shapes = null; }).then(function () { reach.loading = false; });
  }
  function armReach(svg) {
    if (!A || !A.enabled || !reach.paths) return;
    [["out", "reach-out"], ["orange", "reach-orange"], ["red", "reach-red"]].forEach(function (k) {
      if (!reach.paths[k[0]]) return;
      var p = document.createElementNS(NS, "path"); p.setAttribute("d", reach.paths[k[0]]); p.setAttribute("class", k[1]); svg.appendChild(p);
    });
  }
  function armMarker(svg) {
    var p = planInfo && planInfo.plan;
    if (!p) return;
    var u = p.pixel[0], v = p.pixel[1], cls = "armmark" + (p.allowed ? " ok" : "");
    var c = document.createElementNS(NS, "circle"); c.setAttribute("cx", u); c.setAttribute("cy", v); c.setAttribute("r", 11); c.setAttribute("class", cls); svg.appendChild(c);
    [[-18, 0, 18, 0], [0, -18, 0, 18]].forEach(function (d) {
      var l = document.createElementNS(NS, "line"); l.setAttribute("x1", u + d[0]); l.setAttribute("y1", v + d[1]); l.setAttribute("x2", u + d[2]); l.setAttribute("y2", v + d[3]);
      l.setAttribute("class", cls); svg.appendChild(l);
    });
    var t = document.createElementNS(NS, "text"); t.setAttribute("x", u + 14); t.setAttribute("y", v - 12); t.setAttribute("class", "armlab");
    t.textContent = "x " + p.x_mm + "  y " + p.y_mm + " mm"; svg.appendChild(t);
    if (p.jaw_px) {                                          // the fixed jaw closing line (REF orientation): does the tool lie across it?
      var j = document.createElementNS(NS, "line");
      j.setAttribute("x1", p.jaw_px[0][0]); j.setAttribute("y1", p.jaw_px[0][1]); j.setAttribute("x2", p.jaw_px[1][0]); j.setAttribute("y2", p.jaw_px[1][1]);
      j.setAttribute("class", "jawline" + (p.warnings && p.warnings.some(function (w) { return w.indexOf("ALONG") >= 0; }) ? " warn" : "")); svg.appendChild(j);
    }
    if (p.grasp_debug) armGraspDebug(svg, p.grasp_debug, p);
    if (p.orient) orientLayer(svg, p.orient, u, v);
  }
  function armGraspDebug(svg, g, p) {                        // ring tools: why this point - old point, pivot, ends, axis, closing line, fingertips, contacts
    function el(tag, attrs, cls) {
      var e = document.createElementNS(NS, tag);
      Object.keys(attrs).forEach(function (k) { e.setAttribute(k, attrs[k]); });
      e.setAttribute("class", "gd " + cls); svg.appendChild(e); return e;
    }
    function dot(pt, r, cls) { if (pt) el("circle", { cx: pt[0], cy: pt[1], r: r }, cls); }
    if (g.axis) el("line", { x1: g.axis[0][0], y1: g.axis[0][1], x2: g.axis[1][0], y2: g.axis[1][1] }, "gd-axis");
    if (g.closing_line) el("line", { x1: g.closing_line[0][0], y1: g.closing_line[0][1], x2: g.closing_line[1][0], y2: g.closing_line[1][1] }, "gd-close");
    (g.pads || []).forEach(function (q) { el("polygon", { points: q.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "gd-pad"); });
    dot(g.ring_end, 5, "gd-ring"); dot(g.blade_end, 5, "gd-blade");
    if (g.pivot) el("polygon", { points: [[0, -8], [8, 0], [0, 8], [-8, 0]].map(function (c) { return (g.pivot[0] + c[0]) + "," + (g.pivot[1] + c[1]); }).join(" ") }, "gd-pivot");
    (g.contacts || []).forEach(function (c) { dot(c, 3, "gd-contact"); });
    if (g.old) {                                             // the point the class-blind rule would have used
      dot(g.old, 9, "gd-old");
      var t = el("text", { x: g.old[0] + 11, y: g.old[1] - 8 }, "gd-oldlab"); t.textContent = "old";
    }
  }
  function orientLayer(svg, o, u, v) {                       // grasp_orientation.py: the tool's long axis, the closing direction, both fingers at the target orientation
    var on = o.applied ? " on" : "";
    [[o.axis_px, "orient-axis"], [o.close_px, "orient-close" + on]].forEach(function (s) {
      if (!s[0]) return;
      var l = document.createElementNS(NS, "line");
      l.setAttribute("x1", s[0][0][0]); l.setAttribute("y1", s[0][0][1]); l.setAttribute("x2", s[0][1][0]); l.setAttribute("y2", s[0][1][1]);
      l.setAttribute("class", s[1]); svg.appendChild(l);
    });
    (o.fingers_px || []).forEach(function (f) {
      var g = document.createElementNS(NS, "polygon");
      g.setAttribute("points", f.map(function (q) { return q[0] + "," + q[1]; }).join(" ")); g.setAttribute("class", "orient-finger" + on); svg.appendChild(g);
    });
    var t = document.createElementNS(NS, "text"); t.setAttribute("x", u + 14); t.setAttribute("y", v + 26); t.setAttribute("class", "armlab");
    t.textContent = orientText(o); svg.appendChild(t);
  }
  function orientText(o) {                                   // tool angle (long axis, base frame) and the gripper's turn from REF, in degrees
    if (o.tool_deg === null || o.tool_deg === undefined || !o.reliable) return "tool angle: unreliable - jaws stay at REF";
    var turn = o.refused ? "turn: NOT POSSIBLE here" : "turn " + (o.rot_deg > 0 ? "+" : "") + o.rot_deg + " deg";
    return "tool " + o.tool_deg.toFixed(0) + " deg  " + turn + (o.applied ? "" : "  (preview: rotation off)");
  }
  function pictureXY(e) {                                    // the <img> letterboxes the 640x480 picture (object-fit: contain)
    var r = $("video").getBoundingClientRect(), w = (S && S.frame && S.frame.width) || 640, h = (S && S.frame && S.frame.height) || 480;
    var sc = Math.min(r.width / w, r.height / h), cw = w * sc, ch = h * sc, ox = r.left + (r.width - cw) / 2, oy = r.top + (r.height - ch) / 2;
    var u = (e.clientX - ox) / sc, v = (e.clientY - oy) / sc;
    return (u < 0 || v < 0 || u >= w || v >= h) ? null : { u: u, v: v };
  }
  function countingDown() { return !!countTimer; }
  function stopCount() { if (countTimer) { clearInterval(countTimer); countTimer = null; } }
  function armCancel(silent) {
    stopCount();
    var had = planInfo; planInfo = null;
    if (had && !silent) { armPost("/api/arm/cancel", {}); armSay("Cancelled. Nothing was sent.", ""); }
    if (S) drawArm(A);
  }
  $("arm-cancel").addEventListener("click", function () { armCancel(false); });

  document.querySelector(".live").addEventListener("click", function (e) {
    if (!A || !A.enabled) return;
    if (A.moving) { armSay("The arm is moving: press STOP, or wait.", "bad"); return; }
    if (countingDown() || armBusy) { armSay("A target is waiting: Cancel it first.", "bad"); return; }
    var xy = pictureXY(e);
    if (!xy) return;
    armBusy = true; armSay("Measuring the spot (10 pictures) ...", "count");
    armPost("/api/arm/plan", { u: xy.u, v: xy.v, source: "click", dz: $("arm-dz").value }).then(function (r) {
      armBusy = false;
      if (!r.ok) { planInfo = null; armSay(r.error || "refused", "bad"); return; }
      var p = r.plan;
      planInfo = { plan: p, t0: performance.now() };
      if (!p.allowed) { armSay(describe(p) + ": REFUSED - " + p.refused, "bad"); return; }
      armTick();
      countTimer = setInterval(armTick, 100);
    });
  });
  function describe(p) {                                     // what the click means, in words
    if (p.kind === "pick") return "PICK " + p["class"] + " at x " + p.x_mm + ", y " + p.y_mm + " mm, grasp height " + p.dz_mm + " mm" + (p.width_mm ? " (" + p.width_mm + " mm wide across the jaws)" : "") + (p.orient && p.orient.applied ? ", gripper turned " + p.orient.rot_deg + " deg" : "");
    return "Go above x " + p.x_mm + ", y " + p.y_mm + " mm";
  }
  function armTick() {
    if (!planInfo) { stopCount(); return; }
    var p = planInfo.plan, left = p.countdown_s - (performance.now() - planInfo.t0) / 1000;
    var what = (A && A.dry_run) ? "DRY-RUN: nothing will be sent. " : "The arm will MOVE. ";
    var warn = (p.warnings && p.warnings.length) ? "  WARNING: " + p.warnings.join("; ") + "." : "";
    if (left > 0) { armSay(describe(p) + ". " + what + "Sending in " + left.toFixed(1) + " s ..." + warn, "count"); drawArm(A); return; }
    stopCount();
    var plan = planInfo; armBusy = true;
    armPost("/api/arm/go", { token: p.token }).then(function (r) {
      armBusy = false;
      if (planInfo === plan) planInfo = null;
      if (!r.ok) armSay("NOT sent: " + (r.error || "refused"), "bad");
      else armSay(r.dry_run ? "DRY-RUN: would have sent " + r.command + ". Nothing was sent." : "Sent " + r.command + ".", "");     // "moving" appears below ONLY when the robot says it started
    });
  }
  function armStop() {
    armCancel(true);
    armPost("/api/arm/stop", {}).then(function (r) {
      if (r.ok) armSay("STOP sent.", "bad");
      else armSay(r.error || "STOP NOT SENT: USE THE E-STOP ON THE TABLET.", "bad");
    });
  }
  $("arm-stop").addEventListener("click", armStop);
  document.addEventListener("keydown", function (e) {
    if (e.code === "Space" && A && A.enabled) { e.preventDefault(); if (!e.repeat) armStop(); }
  });
  document.addEventListener("keyup", function (e) { if (e.code === "Space" && A && A.enabled) e.preventDefault(); });
  $("arm-lower").addEventListener("click", function () {
    armPost("/api/arm/lower", {}).then(function (r) { armSay(r.ok ? (r.dry_run ? "DRY-RUN: would have sent LOWER." : "Sent LOWER.") : "NOT sent: " + r.error, r.ok ? "" : "bad"); });
  });
  $("arm-place").addEventListener("click", function () {
    planInfo = null;
    armPost("/api/arm/place", {}).then(function (r) { armSay(r.ok ? (r.dry_run ? "DRY-RUN: would have sent PLACE." : "Sent PLACE.") : "NOT sent: " + r.error, r.ok ? "" : "bad"); });
  });
  function gripperButton(word, label) {
    planInfo = null; armSay(label + " ...", "count");
    armPost("/api/arm/gripper", { word: word }).then(function (r) { armSay(r.ok ? (r.dry_run ? "DRY-RUN: would have sent " + word + "." : label + " done.") : "Gripper: " + (r.error || "failed"), r.ok ? "" : "bad"); });
  }
  $("arm-open").addEventListener("click", function () { gripperButton("RELEASE", "Open"); });
  $("arm-close").addEventListener("click", function () { gripperButton("GRIP", "Close"); });
  $("arm-home").addEventListener("click", function () {
    planInfo = null;
    armPost("/api/arm/home", {}).then(function (r) { armSay(r.ok ? (r.dry_run ? "DRY-RUN: would have sent HOME." : "Sent HOME.") : "NOT sent: " + r.error, r.ok ? "" : "bad"); });
  });
  $("arm-dry").addEventListener("change", function () {
    var box = $("arm-dry"), want = box.checked;
    if (want) { armPost("/api/arm/dry_run", { on: true }).then(function (r) { if (!r.ok) armSay(r.error, "bad"); }); return; }
    if (!window.confirm("Leave dry-run? Clicks on the picture will then MOVE THE ARM (after the 3 s countdown). The tablet e-stop must be in reach.")) { box.checked = true; return; }
    armPost("/api/arm/dry_run", { on: false, confirm: true }).then(function (r) { if (!r.ok) { box.checked = true; armSay(r.error, "bad"); } });
  });
  function drawArm(a) {
    A = a && a.enabled ? a : null;
    var on = !!A;
    $("arm").hidden = !on; $("arm-stop").hidden = !on;
    if (!on) return;
    var down = countingDown() || armBusy, mv = !!A.moving;
    var gate = S && S.arm, away = !!(gate && gate.enabled && !gate.at_pose) && !mv;       // the arm is not where the picture is taken from
    $("arm-hint").textContent = !away ? "" : "The arm is NOT at the capture pose (" + (gate.reason || "unknown") + "). " +
      (A.dry_run ? "Dry-run is ON, so Home would send NOTHING: untick Dry-run first, then press Home." : "Press Home to go back.");
    var box = $("arm-dry"); if (document.activeElement !== box) box.checked = !!A.dry_run;
    box.disabled = mv || down;
    var mode = $("arm-mode");
    mode.textContent = A.dry_run ? "DRY-RUN: nothing is sent" + (A.ready ? "" : " (a live move would be refused: see below)") : "LIVE: a click moves the arm";
    mode.className = "arm-mode " + (A.dry_run ? "dry" : "live");
    var how = [];
    if (!A.ready) how.push("Live move not possible: " + A.not_ready.join("; "));
    if (A.limits) how.push("Allowed area x " + A.limits.box_mm.x_lo + " ... " + A.limits.box_mm.x_hi + ", y " + A.limits.box_mm.y_lo + " ... " + A.limits.box_mm.y_hi +
                          " mm; above-point z " + A.limits.above_z_mm + " mm, lowest z " + A.limits.lowest_z_mm + " mm. No clicks in the left " + A.no_depth_left_px + " px.");
    $("arm-how").textContent = (S && S.arm && S.arm.enabled && !S.arm.at_pose ? "Arm not at the capture pose: clicks are refused. " : "") + how.join("  ");
    $("arm-cancel").hidden = !countingDown();
    var gbusy = !!A.gripping;
    $("arm-lower").disabled = !A.can_lower || mv || down || gbusy || (!A.dry_run && !A.ready);
    $("arm-home").disabled = mv || down || gbusy || (!A.dry_run && !A.ready);
    $("arm-place").disabled = !A.holding || mv || down || gbusy || (!A.dry_run && !A.pick_ready);
    $("arm-open").disabled = $("arm-close").disabled = mv || down || gbusy;
    $("arm-grip").textContent = (A.gripper ? "gripper position " + A.gripper.pos + " (0 open, 255 closed)" : "gripper position unknown") + (A.holding ? " - HOLDING an object" : "");
    if (A.reach_available && String(A.reach_key) !== reach.key) loadReach(String(A.reach_key));
    $("arm-legend").hidden = !reach.paths;
    // what the robot is doing, from the STATE (never from what we sent): "moving" only after the robot says STEP; every refusal stays in red
    var live = $("arm-live");
    if (mv) live.textContent = A.moving.started ? "The arm is moving: " + A.moving.cmd + " (" + A.moving.seconds + " s). STOP is the red button (or Space)." : "Sent " + A.moving.cmd + " - waiting for the robot's answer ...";
    else live.textContent = "";
    var last = A.last, res = $("arm-result");
    if (!mv && last) {
      res.textContent = last.dry_run ? last.reply : (last.ok ? "Robot: " + last.reply : last.miss ? "MISSED (nothing in the jaws): " + last.reply : (last.no_reply ? "NO REPLY from the robot (" + last.reply + "). STOP was sent to be safe. " : "ROBOT REFUSED / FAILED: ") + (last.no_reply ? "" : last.reply));
      res.className = "arm-result" + (last.dry_run ? " warn" : (last.ok ? " good" : (last.miss ? " warn" : " bad")));
    } else { res.textContent = ""; res.className = "arm-result"; }
    $("arm-last").textContent = last ? "Last: " + last.time + (last.z_mm != null ? "  (above-height used: z " + last.z_mm + " mm)" : "") +
      (last.off_capture_deg != null ? "  (ended " + last.off_capture_deg + " deg from the capture pose, " + last.off_joint + ")" : "") : "";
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
    $("paused").hidden = !(armPaused() && !s.frame.seq);       // no good picture yet: say why the box is empty
    if (s.arm && s.arm.enabled && !s.arm.at_pose)
      msgs.push("Arm not at capture pose: " + (s.arm.reason || "unknown") + ". The picture and the detection are paused (last good picture shown); no 3D / robot values.");
    $("err").hidden = !msgs.length; $("err").textContent = msgs.join("  ");
    drawArm(s.arm_move);
    drawOverlay(s.detections, s.frame, s.overlay);
    drawCounts(s.counts, s.total, s.updating);
    drawSliders(s.thresholds);
    $("cap").textContent = s.frame.seq ? (s.fps ? Math.round(s.fps) + " fps" : "") + (s.detections.ms ? "  ·  model " + Math.round(s.detections.ms) + " ms" : "") : "Waiting for the camera";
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
  function armPaused() { return !!(S && S.arm && S.arm.enabled && !S.arm.at_pose); }   // the pose gate is closed ON PURPOSE
  setInterval(function () {                                   // watchdog: no new frame for STALL_MS -> reconnect
    if (document.hidden) return;
    if (armPaused()) { st.last = Date.now(); recon.hidden = true; return; }   // no frames because the arm is away, not a dead stream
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
