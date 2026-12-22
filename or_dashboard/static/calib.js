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
      if (!r.ok) say((failPrefix || "") + (r.error || "failed"), r.tilt_blocked ? "warn" : "bad");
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
      act("/api/calib/predict", { u: u, v: v }, function (x) { return "Prediction " + x.pending.n + ": base x, y, z = " + fmt3(x.pending.predicted_mm) + " mm. Now freedrive the fingertip onto that spot and press Compare."; }, "Prediction failed: ");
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
    if (S.pending) mark(S.pending.pixel[0], S.pending.pixel[1], "T" + S.pending.n + "?", "test");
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
    $("b-clear").disabled = !rec;
    var live = S.live_tcp, lv = $("live"), lim = S.limits.tilt_limit_deg, over = false, have1 = !!S.robot["1"];
    if (live) {
      var d = live.orient_diff_deg;
      over = d !== null && d > lim;
      lv.textContent = "TCP now: x, y, z = " + fmt3(live.xyz_mm) + " mm. Tool Z vs straight down: " + live.tilt_deg.toFixed(2) + " deg. Rotation vs point 1: " +
        (d === null ? "- (point 1 sets the reference)" : d.toFixed(2) + " deg" + (over ? " - TOO FAR (limit " + lim.toFixed(1) + "): Record is blocked, turn the tool back to the rotation of point 1" : " (limit " + lim.toFixed(1) + ")"));
      lv.className = "live" + (over ? " bad" : "");
    } else { lv.textContent = "TCP now: no reading from the robot (port 30013)."; lv.className = "live warn"; }
    var recs = document.querySelectorAll("button[data-rec]");
    Array.prototype.forEach.call(recs, function (b) {                  // the Record buttons follow the LIVE tilt, before you press anything
      var id = b.dataset.rec, blocked = over && id !== "1", no1 = !have1 && id !== "1";
      if (!b.dataset.working) b.disabled = !S.locked || blocked || no1;
      b.classList.toggle("bad", blocked);
      b.title = no1 ? "record point 1 first" : (blocked ? "tool rotation is " + live.orient_diff_deg.toFixed(2) + " deg from point 1 (limit " + lim.toFixed(1) + ")" : "");
    });
    Array.prototype.forEach.call(document.querySelectorAll("button[data-anyway]"), function (b) {
      b.hidden = !(over && b.dataset.anyway !== "1");
    });
    $("b-compare").disabled = !S.pending || g.at_pose;
    $("b-compare").title = !S.pending ? "click a pixel first" : (g.at_pose ? "move the fingertip onto the spot first" : "");
    var hint = "";
    if (testMode) hint = S.pending ? "Prediction " + S.pending.n + " is waiting: freedrive the fingertip onto the spot, hold still, press Compare." : (g.at_pose ? "Test mode: click a spot of the table; the predicted base x, y, z shows." : "Test mode: move the arm to the capture pose, then click a spot.");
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
      var dp = p.depth || {}; cell(tr, dp.frames ? dp.frames + " pic, " + Math.round(dp.valid_share * 100) + "% valid, sd " + (dp.sd_mm == null ? "-" : dp.sd_mm) + " mm" : "-");
      var td = el("td");
      if (!S.locked) td.appendChild(btn("Delete", function () { act("/api/calib/delete", { id: p.id }, "Point " + p.id + " deleted (the others are renumbered)."); }, "quiet"));
      td.appendChild(btn(redoId === p.id ? "Click it now" : "Redo click", function () { redoId = p.id; testMode = false; say("Click the sticker for point " + p.id + " on the picture.", "warn"); render(); light(); }, "quiet", !g.at_pose));
      tr.appendChild(td); return tr;
    }));

    /* 2 */
    var lim = S.limits.tilt_limit_deg;
    setRows("t2", S.points.map(function (p) {
      var r = S.robot[String(p.id)], tr = el("tr", r && r.warn ? "bad" : "");
      cell(tr, String(p.id)); cell(tr, fmt3(p.cam_mm)); cell(tr, r ? fmt3(r.robot_mm) : "-");
      cell(tr, r ? r.tilt_deg.toFixed(2) + " deg" : "-");
      cell(tr, r ? (p.id === 1 ? "reference" : r.orient_diff_deg.toFixed(2) + " deg" + (r.warn ? " (> " + lim.toFixed(1) + (r.override ? ", recorded anyway" : "") + ")" : "")) : "-", r && r.warn ? "bad" : "");
      var td = el("td");
      var b = btn(r ? "Record again" : "Record", function (ev) { record(p.id, ev.currentTarget, false); }, r ? "quiet" : "", !S.locked); b.dataset.rec = String(p.id); td.appendChild(b);
      var a = btn("Record anyway", function (ev) {
        if (window.confirm("The tool is turned more than " + lim.toFixed(1) + " deg away from point 1. This point will be marked as recorded anyway. Continue?")) record(p.id, ev.currentTarget, true);
      }, "quiet", false); a.dataset.anyway = String(p.id); a.hidden = true; td.appendChild(a);
      tr.appendChild(td); return tr;
    }));

    /* 3 */
    var f = S.fit;
    if (f) {
      $("fit-sum").textContent = (f.saved ? "SAVED to hand_eye.json" + (f.backup ? " (old file backed up)" : "") + ". " : "NOT saved. ") + f.n + " points: total mean " + f.mean_mm + " mm, max " + f.max_mm + " mm (limit " + f.limit_mm + "). " +
        "xy: mean " + f.mean_xy_mm + ", max " + f.max_xy_mm + " mm. z: mean " + f.mean_z_mm + ", max " + f.max_z_mm + " mm. Dropping point " + f.best_drop + " would give the smallest max error (" +
        f.rows.filter(function (r) { return r.id === f.best_drop; })[0].loo_max_mm + " mm)." +
        (f.saved ? "" : " Redo the red point(s): freedrive onto that sticker again and press Record; if its camera click was off, use Redo click.");
      $("fit-sum").className = "res " + (f.saved ? "good" : "bad");
      $("t3").hidden = false;
      setRows("t3", f.rows.map(function (r) {
        var tr = el("tr", r.error_mm > f.limit_mm ? "bad" : (r.warn ? "warn" : ""));
        cell(tr, String(r.id) + (r.id === f.worst && !f.saved ? "  (worst)" : "") + (r.id === f.best_drop ? "  (drop?)" : "")); cell(tr, r.xy_mm.toFixed(2)); cell(tr, r.z_mm.toFixed(2) + " (" + (r.dz >= 0 ? "+" : "") + r.dz.toFixed(2) + ")");
        cell(tr, r.error_mm.toFixed(2)); cell(tr, r.loo_max_mm.toFixed(2)); cell(tr, r.loo_mm.toFixed(2)); cell(tr, r.id === 1 ? "reference" : r.orient_diff_deg.toFixed(2) + " deg" + (r.override ? " (anyway)" : ""));
        return tr;
      }));
    } else { $("fit-sum").textContent = S.locked ? (rec + " of " + n + " points have a robot position (" + min + " needed).") : ""; $("fit-sum").className = "res"; $("t3").hidden = true; }

    /* 4 */
    var can = !!(S.calibration && S.calibration_matches_pose);
    $("b-test").disabled = !can; $("b-test").textContent = "Test mode: " + (testMode ? "ON (click the spot)" : "off");
    var tests = S.tests || [];
    $("t4").hidden = !tests.length;
    setRows("t4", tests.map(function (t) {
      var tr = el("tr"); cell(tr, "T" + t.n); cell(tr, fmt3(t.predicted_mm)); cell(tr, fmt3(t.real_mm)); cell(tr, fmt3(t.diff_mm)); cell(tr, t.xy_mm.toFixed(1)); cell(tr, t.z_mm.toFixed(1)); cell(tr, t.total_mm.toFixed(1)); return tr;
    }));
    if (tests.length) {
      var xy = tests.map(function (t) { return t.xy_mm; }), tot = tests.map(function (t) { return t.total_mm; });
      $("test-sum").textContent = tests.length + " test(s): xy error mean " + (xy.reduce(function (a, b) { return a + b; }, 0) / xy.length).toFixed(1) + " mm, max " + Math.max.apply(null, xy).toFixed(1) +
        " mm; total mean " + (tot.reduce(function (a, b) { return a + b; }, 0) / tot.length).toFixed(1) + " mm, max " + Math.max.apply(null, tot).toFixed(1) + " mm.";
    } else $("test-sum").textContent = can ? "" : "Available after a saved fit made at this capture pose.";
    var pr = S.pending;
    inline("pred", pr ? "Prediction " + pr.n + " (pixel " + Math.round(pr.pixel[0]) + ", " + Math.round(pr.pixel[1]) + "): base x, y, z = " + fmt3(pr.predicted_mm) + " mm. Touch that spot, then press Compare." : "", "good");
  }

  function record(id, b, anyway) {
    if (busy) { say("Still busy with the previous request - try again in a moment.", "warn"); return; }
    var label = b.textContent;
    b.textContent = "Recording ..."; b.disabled = true; b.dataset.working = "1";                       // you see the click arrive
    say("Recording point " + id + " (0.5 s, hold the arm still) ...", "warn");
    inline("rec-msg", "Point " + id + ": recording ...", "");
    act("/api/calib/record", { id: id, tcp_name: $("tcp-name").value, anyway: !!anyway }, function (r) {
      var p = r.point;
      var ok = "Point " + id + " recorded: " + fmt3(p.robot_mm) + " mm (tool Z " + p.tilt_deg.toFixed(2) + " deg from down, " + p.orient_diff_deg.toFixed(2) + " deg from point 1" + (p.override ? ", RECORDED ANYWAY" : "") +
        "; TCP offset " + fmt3(p.tcp_offset_mm) + ", " + p.tcp_source + ").";
      inline("rec-msg", ok, p.override ? "warn" : "good"); return ok;
    }, "Point " + id + " NOT recorded: ").then(function (r) {
      if (r && !r.ok) inline("rec-msg", "Point " + id + " NOT recorded: " + (r.error || "failed"), "bad");
      b.textContent = label; delete b.dataset.working; if (S) light();         // a refusal changes no data, so the table is not rebuilt: restore the button here
    });
  }

  $("b-lock").addEventListener("click", function () { act("/api/calib/lock", {}, "Camera points locked with the capture pose."); });
  $("b-unlock").addEventListener("click", function () {
    if (window.confirm("Unlock the CAMERA points? This also deletes all recorded robot points (they belong to the locked camera points). Continue?")) act("/api/calib/unlock", {}, "Camera points unlocked, robot points cleared.");
  });
  $("b-clear").addEventListener("click", function () {
    var n = Object.keys((S && S.robot) || {}).length;
    if (window.confirm("Clear all " + n + " recorded robot points? The camera points stay locked. This cannot be undone.")) act("/api/calib/clear_robot", { confirm: true }, function (r) { return r.cleared + " robot point(s) cleared. The camera points are still locked."; });
  });
  $("b-compare").addEventListener("click", function () {
    act("/api/calib/compare", {}, function (x) { var t = x.test; return "Test " + t.n + ": off by " + t.xy_mm + " mm in xy, " + t.z_mm + " mm in z, " + t.total_mm + " mm in total."; }, "Compare failed: ");
  });
  $("b-grip").addEventListener("click", function () {
    if (window.confirm("Send GRIP now? The fingers close (the arm does not move). Keep hands and tools out of the gripper.")) act("/api/calib/gripper", { word: "GRIP", confirm: true }, function (r) { return "Gripper: " + r.reply; }, "Gripper: ", 40000);
  });
  $("b-release").addEventListener("click", function () {
    if (window.confirm("Send RELEASE now? The fingers open (the arm does not move).")) act("/api/calib/gripper", { word: "RELEASE", confirm: true }, function (r) { return "Gripper: " + r.reply; }, "Gripper: ", 40000);
  });
  $("b-fit").addEventListener("click", function () {
    act("/api/calib/fit", {}, function (r) { return r.fit.saved ? "Saved data/calib/hand_eye.json (max " + r.fit.max_mm + " mm)." + (r.fit.backup ? " Old file backed up." : "") : ""; }).then(function (r) {
      if (r && r.ok && !r.fit.saved) say("Not saved: the largest error is " + r.fit.max_mm + " mm (limit " + r.fit.limit_mm + "). Point(s) " + r.fit.bad.join(", ") + " are bad.", "bad");
    });
  });
  $("b-test").addEventListener("click", function () { testMode = !testMode; redoId = null; render(); light(); });

  function refresh() {
    fetch("/api/calib/state", { cache: "no-store" }).then(function (r) { return r.json(); }).then(function (s) {
      if (!s.enabled) { S = null; $("nopic").hidden = false; $("nopic").textContent = s.reason || "Calibration is not available."; say(s.reason || "", "bad"); return; }
      S = s;
      var key = JSON.stringify([s.points, s.robot, s.locked, s.fit, s.tests, s.pending, s.calibration, s.calibration_matches_pose, s.gate.at_pose, redoId, testMode]);
      if (key !== lastKey) { lastKey = key; render(); }
      light();
    }).catch(function () { say("Lost the dashboard.", "bad"); });
  }
  refresh(); pic();
  setInterval(refresh, 500);
})();
