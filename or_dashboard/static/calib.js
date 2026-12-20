/* The calibration page. Polls /api/calib/state (2 Hz) and the last good picture (4 Hz). Text from the API goes in with textContent
   only. Nothing here moves the arm; the only POSTs are the calibration steps (calib.py), and GRIP / RELEASE after a confirm. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var NS = "http://www.w3.org/2000/svg";
  var S = null, redoId = null, testMode = false, picUrl = null, busy = false, lastKey = "";

  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; }
  function say(text, kind) {                                       // the bar at the top stays on screen while you scroll; the time shows a NEW message
    var m = $("msg"); m.textContent = text ? new Date().toLocaleTimeString() + "  " + text : ""; m.className = "msg" + (kind ? " " + kind : "");
  }
  function inline(id, text, kind) { var e = $(id); e.textContent = text || ""; e.className = "res" + (kind ? " " + kind : ""); }
  function fmt3(v) { return v ? v.map(function (x) { return x.toFixed(1); }).join(", ") : "-"; }
  function post(path, body, ms) {
    var ctl = new AbortController(), limit = ms || 20000, timer = setTimeout(function () { ctl.abort(); }, limit);
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}), signal: ctl.signal })
      .then(function (r) { return r.json().catch(function () { return { ok: false, error: "server " + r.status }; }); })
      .catch(function (e) { return { ok: false, error: e.name === "AbortError" ? "no answer from the dashboard within " + Math.round(limit / 1000) + " s" : "no answer from the dashboard (" + e.message + ")" }; })
      .then(function (r) { clearTimeout(timer); return r; });
  }
  function act(path, body, okText, failPrefix, ms) {              // one request at a time; show the answer
    if (busy) { say("Still busy with the previous request - try again in a moment.", "warn"); return Promise.resolve(null); }
    busy = true;
    return post(path, body, ms).then(function (r) {
      busy = false;
      if (!r.ok) say((failPrefix || "") + (r.error || "failed"), "bad");
      else if (okText) { var t = typeof okText === "function" ? okText(r) : okText; if (t) say(t, "good"); }
      refresh();
      return r;
    });
  }

  /* ---------- the picture: the last good frame, polled; a click maps straight onto the 640x480 picture ---------- */
  function pic() {
    fetch("/control/frame.jpg?t=" + Date.now(), { cache: "no-store" }).then(function (r) { return r.ok ? r.blob() : null; }).then(function (b) {
      if (!b) return;
      var url = URL.createObjectURL(b), im = new Image();
      im.onload = function () { $("pic").src = url; if (picUrl) URL.revokeObjectURL(picUrl); picUrl = url; $("nopic").hidden = true; };
      im.onerror = function () { URL.revokeObjectURL(url); };
      im.src = url;
    }).catch(function () { /* keep the last picture */ }).then(function () { setTimeout(pic, 250); });
  }
  $("frame").addEventListener("click", function (e) {
    if (!S || !S.enabled) return;
    var r = $("frame").getBoundingClientRect();
    var u = (e.clientX - r.left) / r.width * 640, v = (e.clientY - r.top) / r.height * 480;
    if (testMode) {
      act("/api/calib/test", { u: u, v: v }, function (x) { return "Test " + x.test.n + ": off by " + x.test.xy_mm + " mm in xy, " + x.test.diff_mm[2] + " mm in z."; });
    } else if (redoId !== null) {
      var id = redoId; redoId = null;
      act("/api/calib/click", { u: u, v: v, replace: id }, "Point " + id + " clicked again.");
    } else if (!S.locked) {
      act("/api/calib/click", { u: u, v: v }, function (x) { return "Point " + x.id + ": camera " + fmt3(x.cam_mm) + " mm."; });
    } else {
      say("The camera points are locked. Use Redo on a point, or Test mode.", "warn");
    }
  });

  /* ---------- drawing ---------- */
  function markers() {
    var svg = $("mk");
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    function mark(u, v, label, cls) {
      var c = document.createElementNS(NS, "circle"); c.setAttribute("cx", u); c.setAttribute("cy", v); c.setAttribute("r", 9);
      if (cls) c.setAttribute("class", cls); svg.appendChild(c);
      var t = document.createElementNS(NS, "text"); t.setAttribute("x", u + 11); t.setAttribute("y", v - 8); t.textContent = label; svg.appendChild(t);
    }
    S.points.forEach(function (p) { mark(p.u, p.v, String(p.id), S.robot[String(p.id)] ? "done" : ""); });
    (S.tests || []).forEach(function (t) { mark(t.pixel[0], t.pixel[1], "T" + t.n, "test"); });
  }
  function chip(id, ok, text) { var c = $(id); c.dataset.ok = ok; c.textContent = text; }
  function setRows(tbl, rows) { var tb = $(tbl).querySelector("tbody"); tb.textContent = ""; rows.forEach(function (r) { tb.appendChild(r); }); }
  function cell(tr, text, cls) { var td = el("td", cls || "", text); tr.appendChild(td); return td; }
  function btn(text, fn, cls, disabled) {
    var b = el("button", "small" + (cls ? " " + cls : ""), text); b.type = "button"; b.disabled = !!disabled; b.addEventListener("click", function (ev) { fn(ev); }); return b;
  }

  function light() {                                              // every poll: chips, buttons that depend on the arm, the live TCP line, the hint
    var g = S.gate, n = S.points.length, rec = Object.keys(S.robot).length, min = S.limits.min_points;
    chip("c-gate", g.at_pose ? "yes" : "warn", g.at_pose ? "Arm at the capture pose" : "Arm not at the capture pose" + (g.reason ? ": " + g.reason : ""));
    chip("c-link", S.robot_link === null ? "warn" : (S.robot_link ? "yes" : "no"),
         S.robot_link === null ? "Robot link off (finger buttons off)" : (S.robot_link ? "Robot link up" : "Robot link: waiting"));
    chip("c-cal", S.calibration ? (S.calibration_matches_pose ? "yes" : "warn") : "warn",
         S.calibration ? "Saved " + S.calibration.saved + ", max " + S.calibration.max_mm + " mm" + (S.calibration_matches_pose ? "" : " (other capture pose)") : "No calibration saved yet");
    $("b-lock").hidden = !!S.locked; $("b-lock").disabled = !(g.at_pose && n >= min);
    $("b-lock").title = n < min ? "at least " + min + " points" : (g.at_pose ? "" : "the arm must be at the capture pose");
    $("b-unlock").hidden = !S.locked;
    $("b-grip").disabled = $("b-release").disabled = !S.robot_link;
    var live = S.live_tcp, lv = $("live");
    if (live) {
      var d = live.orient_diff_deg, warn = d !== null && d > S.limits.warn_deg;
      lv.textContent = "TCP now: x, y, z = " + fmt3(live.xyz_mm) + " mm" + (d === null ? "" : "; tool tilt vs the first point: " + d.toFixed(1) + " deg" + (warn ? " - keep the SAME rotation (limit " + S.limits.warn_deg + ")" : ""));
      lv.className = "live" + (warn ? " warn" : "");
    } else { lv.textContent = "TCP now: no reading from the robot (port 30013)."; lv.className = "live warn"; }
    var hint = "";
    if (testMode) hint = "Test mode: click the spot where the fingertip is. The picture is the last one taken at the capture pose.";
    else if (redoId !== null) hint = "Click the sticker for point " + redoId + ".";
    else if (!S.locked) hint = g.at_pose ? "Click a sticker (" + n + " so far, " + min + "-11 wanted)." : "Move the arm to the capture pose, then click the stickers.";
    else hint = "Camera points are locked. Record the robot points, then Fit.";
    $("hint").textContent = hint;
    $("b-fit").disabled = !(S.locked && rec >= min);
  }

  function render() {                                             // only when the data changed: the tables (and their buttons) are rebuilt
    var g = S.gate, n = S.points.length, rec = Object.keys(S.robot).length, min = S.limits.min_points;
    $("s2").classList.toggle("off", !S.locked); $("s3").classList.toggle("off", !S.locked);
    $("s4").classList.toggle("off", !(S.calibration && S.calibration_matches_pose));
    markers();

    /* 1 */
    setRows("t1", S.points.map(function (p) {
      var tr = el("tr"); cell(tr, String(p.id)); cell(tr, Math.round(p.u) + ", " + Math.round(p.v)); cell(tr, fmt3(p.cam_mm));
      var td = el("td");
      if (!S.locked) td.appendChild(btn("Delete", function () { act("/api/calib/delete", { id: p.id }, "Point " + p.id + " deleted (the others are renumbered)."); }, "quiet"));
      td.appendChild(btn(redoId === p.id ? "Click it now" : "Redo click", function () { redoId = p.id; testMode = false; say("Click the sticker for point " + p.id + " on the picture.", "warn"); render(); light(); }, "quiet", !g.at_pose));
      tr.appendChild(td); return tr;
    }));

    /* 2 */
    setRows("t2", S.points.map(function (p) {
      var r = S.robot[String(p.id)], tr = el("tr", r && r.warn ? "warn" : "");
      cell(tr, String(p.id)); cell(tr, fmt3(p.cam_mm)); cell(tr, r ? fmt3(r.robot_mm) : "-");
      cell(tr, r ? r.orient_diff_deg.toFixed(1) + " deg" + (r.warn ? " (!)" : "") : "-", r && r.warn ? "warn" : "");
      var td = el("td"); td.appendChild(btn(r ? "Record again" : "Record", function (ev) { record(p.id, ev.currentTarget); }, r ? "quiet" : "", !S.locked)); tr.appendChild(td); return tr;
    }));

    /* 3 */
    var f = S.fit;
    if (f) {
      $("fit-sum").textContent = (f.saved ? "SAVED. " : "NOT saved. ") + f.n + " points: mean " + f.mean_mm + " mm, max " + f.max_mm + " mm (limit " + f.limit_mm + ")." +
        (f.saved ? "" : " Redo the red point(s): freedrive onto that sticker again and press Record; if its camera click was off, use Redo click.");
      $("fit-sum").className = "res " + (f.saved ? "good" : "bad");
      $("t3").hidden = false;
      setRows("t3", f.rows.map(function (r) {
        var tr = el("tr", r.error_mm > f.limit_mm ? "bad" : (r.warn ? "warn" : ""));
        cell(tr, String(r.id) + (r.id === f.worst && !f.saved ? "  (worst)" : "")); cell(tr, r.error_mm.toFixed(2)); cell(tr, r.loo_mm.toFixed(2)); cell(tr, r.orient_diff_deg.toFixed(1) + " deg");
        return tr;
      }));
    } else { $("fit-sum").textContent = S.locked ? (rec + " of " + n + " points have a robot position (" + min + " needed).") : ""; $("fit-sum").className = "res"; $("t3").hidden = true; }

    /* 4 */
    var can = !!(S.calibration && S.calibration_matches_pose);
    $("b-test").disabled = !can; $("b-test").textContent = "Test mode: " + (testMode ? "ON (click the spot)" : "off");
    var tests = S.tests || [];
    $("t4").hidden = !tests.length;
    setRows("t4", tests.map(function (t) {
      var tr = el("tr"); cell(tr, "T" + t.n); cell(tr, fmt3(t.predicted_mm)); cell(tr, fmt3(t.real_mm)); cell(tr, fmt3(t.diff_mm)); cell(tr, t.xy_mm.toFixed(1)); cell(tr, t.total_mm.toFixed(1)); return tr;
    }));
    if (tests.length) {
      var xy = tests.map(function (t) { return t.xy_mm; }), tot = tests.map(function (t) { return t.total_mm; });
      $("test-sum").textContent = tests.length + " test(s): xy error mean " + (xy.reduce(function (a, b) { return a + b; }, 0) / xy.length).toFixed(1) + " mm, max " + Math.max.apply(null, xy).toFixed(1) +
        " mm; total mean " + (tot.reduce(function (a, b) { return a + b; }, 0) / tot.length).toFixed(1) + " mm, max " + Math.max.apply(null, tot).toFixed(1) + " mm.";
    } else $("test-sum").textContent = can ? "" : "Available after a saved fit made at this capture pose.";
  }

  function record(id, b) {
    if (busy) { say("Still busy with the previous request - try again in a moment.", "warn"); return; }
    var label = b.textContent;
    b.textContent = "Recording ..."; b.disabled = true;                       // you see the click arrive
    say("Recording point " + id + " (0.5 s, hold the arm still) ...", "warn");
    inline("rec-msg", "Point " + id + ": recording ...", "");
    act("/api/calib/record", { id: id, tcp_name: $("tcp-name").value }, function (r) {
      var p = r.point;
      if (p.warn) {
        var w = "Point " + id + " recorded, but the tool is tilted " + p.orient_diff_deg + " deg against the first point (limit 3): redo it with the same rotation.";
        say(w, "warn"); inline("rec-msg", w, "warn"); return null;
      }
      var ok = "Point " + id + " recorded: " + fmt3(p.robot_mm) + " mm (TCP offset " + fmt3(p.tcp_offset_mm) + ", " + p.tcp_source + ").";
      inline("rec-msg", ok, "good"); return ok;
    }, "Point " + id + " NOT recorded: ").then(function (r) {
      if (r && !r.ok) inline("rec-msg", "Point " + id + " NOT recorded: " + (r.error || "failed"), "bad");
      b.textContent = label; b.disabled = !(S && S.locked);                  // a refusal changes no data, so the table is not rebuilt: restore the button here
    });
  }

  $("b-lock").addEventListener("click", function () { act("/api/calib/lock", {}, "Camera points locked with the capture pose."); });
  $("b-unlock").addEventListener("click", function () {
    if (window.confirm("Unlock deletes all recorded robot points. Continue?")) act("/api/calib/unlock", {}, "Unlocked.");
  });
  $("b-grip").addEventListener("click", function () {
    if (window.confirm("Send GRIP now? The fingers close (the arm does not move). Keep hands and tools out of the gripper.")) act("/api/calib/gripper", { word: "GRIP", confirm: true }, function (r) { return "Gripper: " + r.reply; }, "Gripper: ", 40000);
  });
  $("b-release").addEventListener("click", function () {
    if (window.confirm("Send RELEASE now? The fingers open (the arm does not move).")) act("/api/calib/gripper", { word: "RELEASE", confirm: true }, function (r) { return "Gripper: " + r.reply; }, "Gripper: ", 40000);
  });
  $("b-fit").addEventListener("click", function () {
    act("/api/calib/fit", {}, function (r) { return r.fit.saved ? "Saved data/calib/camera_to_robot_usb.json (max " + r.fit.max_mm + " mm)." : ""; }).then(function (r) {
      if (r && r.ok && !r.fit.saved) say("Not saved: the largest error is " + r.fit.max_mm + " mm (limit " + r.fit.limit_mm + "). Point(s) " + r.fit.bad.join(", ") + " are bad.", "bad");
    });
  });
  $("b-test").addEventListener("click", function () { testMode = !testMode; redoId = null; render(); light(); });

  function refresh() {
    fetch("/api/calib/state", { cache: "no-store" }).then(function (r) { return r.json(); }).then(function (s) {
      if (!s.enabled) { S = null; $("nopic").hidden = false; $("nopic").textContent = s.reason || "Calibration is not available."; say(s.reason || "", "bad"); return; }
      S = s;
      var key = JSON.stringify([s.points, s.robot, s.locked, s.fit, s.tests, s.calibration, s.calibration_matches_pose, s.gate.at_pose, redoId, testMode]);
      if (key !== lastKey) { lastKey = key; render(); }
      light();
    }).catch(function () { say("Lost the dashboard.", "bad"); });
  }
  refresh(); pic();
  setInterval(refresh, 500);
})();
