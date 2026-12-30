/* The Auto page. Polls /api/control/state (picture, detections, status) and /api/auto/state (what Auto does) every 0.5 s, one request
   of each at a time. The picture and its drawing are in view.js. A click on the picture does nothing. Text goes in with textContent only.
   The page decides nothing: the server runs Auto; the only POSTs are /api/auto/* and, if STOP fails there, /api/arm/stop. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var V = window.View, el = V.el;
  var POLL_MS = 500, ANSWER_MS = 4000, STOP_MS = 1500, NOTE_MS = 6000;
  var NO_STOP = "STOP not sent - use the e-stop on the tablet";
  var S = null, A = null;                  // the last /api/control/state and /api/auto/state
  var lost = false;                        // no answer from /api/auto/state: every button but STOP is off
  var open = null;                         // which status item shows its details
  var asking = false;                      // a button was pressed and its answer is not here yet
  var stops = 0;                           // STOP presses: an older answer must not bring anything back
  var stopNote = null, note = null;        // the page's own sentence, shown instead of the server's
  var startsAt = 0, planEnds = 0;          // local end of the two countdowns (the server's remaining_s, counted on between polls)

  function request(path, ms, body) {       // -> the JSON answer; fails on no answer in time and on any error code
    var ctl = new AbortController(), t = setTimeout(function () { ctl.abort(); }, ms);
    var o = { cache: "no-store", signal: ctl.signal };
    if (body) { o.method = "POST"; o.headers = { "Content-Type": "application/json" }; o.body = JSON.stringify(body); }
    return fetch(path, o).then(function (r) {
      if (!r.ok) { var e = new Error("server " + r.status); e.code = r.status; throw e; }
      return r.json();
    }).then(function (d) { clearTimeout(t); return d; }, function (e) { clearTimeout(t); throw e; });
  }
  function plain(name) { return String(name || "").replace(/_/g, " "); }
  function cap(t) { t = String(t || ""); return t.charAt(0).toUpperCase() + t.slice(1); }
  function time(s) {
    s = Math.round(s || 0);
    return s < 60 ? s + " s" : Math.floor(s / 60) + " min " + (s % 60) + " s";
  }
  function put(id, text) { var e = $(id); text = text || ""; if (e.textContent !== text) e.textContent = text; }    // unchanged text is not announced again

  /* ---------- STOP: the button and Space, always ---------- */
  function sendStop() {                    // Auto's own STOP first; if that fails, straight to the arm
    return request("/api/auto/stop", STOP_MS, {}).then(function (r) { if (!r.ok) throw new Error("not sent"); })
      .catch(function () { return request("/api/arm/stop", STOP_MS, {}).then(function (r) { if (!r.ok) throw new Error("not sent"); }); });
  }
  function stop() {
    var mine = ++stops;
    startsAt = planEnds = 0; note = null;
    stopNote = { text: "Stopping...", kind: "busy" };
    draw(); redraw();
    sendStop().then(function () { if (mine === stops) stopNote = null; }, function () { if (mine === stops) stopNote = { text: NO_STOP, kind: "bad" }; })
      .then(function () { draw(); autoLoop.now(); });
  }
  $("stop").addEventListener("click", stop);
  /* caught before any button sees it: Space never presses the button that has the focus */
  window.addEventListener("keydown", function (e) {
    if (e.code !== "Space" && e.key !== " ") return;
    e.preventDefault(); e.stopImmediatePropagation();
    if (!e.repeat) stop();
  }, true);
  window.addEventListener("keyup", function (e) {
    if (e.code === "Space" || e.key === " ") { e.preventDefault(); e.stopImmediatePropagation(); }
  }, true);

  /* ---------- the other buttons ---------- */
  function press(path, body, then) {
    if (asking) return;
    var before = stops;
    asking = true; note = stopNote = null; draw();
    request(path, ANSWER_MS, body || {}).catch(function () { return { ok: false, error: "No answer from the dashboard" }; }).then(function (r) {
      asking = false;
      if (before !== stops) {              // STOP was pressed while this was on its way: STOP wins
        if (path === "/api/auto/start") stop();
        return;
      }
      var text = r.ok ? r.message : (r.error || "That did not work");
      if (text) note = { text: text, kind: r.ok ? "ok" : "warn", until: performance.now() + NOTE_MS, over: serverText() };
      if (r.ok && then) then();
      draw(); autoLoop.now();
    });
  }
  $("start").addEventListener("click", function () { press("/api/auto/start"); });
  $("pause").addEventListener("click", function () { press("/api/auto/pause"); });
  $("save").addEventListener("click", function () { press("/api/auto/save_layout"); });
  $("handover").addEventListener("click", function () { press("/api/auto/handover", {}, function () { location.href = "/manual"; }); });
  var dirs = [].slice.call(document.querySelectorAll(".arm-dir-btn"));
  dirs.forEach(function (b) {
    b.addEventListener("click", function () { if (A && b.dataset.dir !== A.direction) press("/api/auto/direction", { direction: b.dataset.dir }); });
  });

  /* ---------- what Auto does ---------- */
  function serverText() { return A && A.message ? A.message.text : ""; }
  function message() {
    if (stopNote) return stopNote;
    if (lost) return { text: "No connection to the dashboard. The arm may still be moving - use the e-stop on the tablet if you need it.", kind: "bad" };
    if (note && (performance.now() > note.until || note.over !== serverText())) note = null;     // news from the server goes first
    if (note) return note;
    if (!A) return { text: "Connecting...", kind: "busy" };
    if (A.available === false) return { text: "Auto is not available", kind: "warn" };
    return A.message && A.message.text ? A.message : { text: "Press Start", kind: "ok" };
  }
  function row(cls, mark, name, right, text) {
    var li = el("li", cls);
    li.appendChild(el("span", "mark", mark)); li.appendChild(el("span", "nm", cap(plain(name)))); li.appendChild(el("span", "t", right));
    if (text) li.appendChild(el("span", "note", text));
    return li;
  }
  var shownRows = "";
  function drawResults(done, skipped) {
    var key = JSON.stringify([done, skipped]);
    if (key === shownRows) return;         // redrawn only when it changed, so the list keeps its scroll place
    shownRows = key;
    var ul = $("results");
    ul.textContent = ""; ul.hidden = !done.length && !skipped.length;
    skipped.forEach(function (t) { ul.appendChild(row("skip", t.state === "later" ? "\u2026" : "!", t.name || t["class"], t.state || "skipped", t.reason)); });
    done.slice().reverse().forEach(function (t) { ul.appendChild(row("done", "\u2713", t.name || t["class"], time(t.seconds), t.note)); });   // newest first
  }
  function draw() {
    var a = A || {}, can = lost ? {} : a.can || {}, ready = !!A && !lost && a.available !== false;
    var m = message();
    put("msg", m.text); $("msg").dataset.kind = m.kind || "ok";
    var on = ["countdown", "running", "pausing"].indexOf(a.state) >= 0;
    $("start").disabled = asking || !ready || !can.start;
    $("pause").disabled = asking || !ready || !can.pause;
    $("handover").hidden = !can.handover; $("handover").disabled = asking;
    var why = !lost && A && !on && (a.available === false || !can.start) ? a.why_not : "";
    put("whynot", why === m.text ? "" : why); $("whynot").hidden = !$("whynot").textContent;
    /* now */
    var t = a.tool;
    put("now", on ? a.now : ""); put("why", on && a.why ? "Why: " + a.why : "");
    put("tool", on && t ? cap(plain(t.name || t["class"])) + (t["try"] > 1 ? ", try " + t["try"] : "") + ", " + time(t.seconds) : "");
    $("now-box").hidden = lost || !($("now").textContent || $("why").textContent || $("tool").textContent);
    /* progress */
    var p = a.progress || {}, n = p.done || 0, all = p.total || 0;
    put("prog-text", (p.where || "Tray") + " " + n + " / " + (all || "-"));
    put("time", a.seconds ? time(a.seconds) : "");
    $("prog-fill").style.width = (all ? Math.min(100, 100 * n / all) : 0) + "%";
    $("prog-bar").setAttribute("aria-valuemax", String(all)); $("prog-bar").setAttribute("aria-valuenow", String(n));
    var miss = !on && a.state !== "idle" && a.missing || [];
    put("missing", miss.length ? "Still missing: " + miss.map(plain).join(", ") : ""); $("missing").hidden = !miss.length;
    drawResults(a.done || [], a.skipped || []);
    /* direction, layout */
    dirs.forEach(function (b) {
      b.setAttribute("aria-pressed", String(b.dataset.dir === (a.direction || "table_to_tray")));
      b.disabled = asking || !ready || !can["switch"];
    });
    $("save").disabled = asking || !ready || !can.save_layout;
    var hint = can.save_layout ? "Stores where the tools lie now" : (ready ? a.save_layout_why || "" : "");
    put("save-why", hint); $("save").title = hint;
    drawCount();
  }
  function drawCount() {
    var left = (startsAt - performance.now()) / 1000, show = left > 0 && !lost && !!A && A.state === "countdown";
    $("bigcount").hidden = !show;
    if (show) put("bigcount-n", String(Math.ceil(left)));
  }

  /* ---------- the picture ---------- */
  function top(svg) {                      // the slots (only at the tray), then the tool Auto is going for
    var slots = (A && !lost && A.slots) || [];
    slots.forEach(function (s) {
      if (s.outline_px && s.outline_px.length > 2) V.shape(svg, "polygon", { points: s.outline_px.map(function (q) { return q[0] + "," + q[1]; }).join(" ") }, "slot");
    });
    slots.forEach(function (s) { if (s.at_px) V.shape(svg, "text", { x: s.at_px[0], y: s.at_px[1] + 4 }, "slotname").textContent = plain(s.name || s["class"]); });
    var p = S.arm_move && S.arm_move.plan;
    if (!p || !p.allowed || !p.pixel) return;
    var left = (planEnds - performance.now()) / 1000;
    V.target(svg, p, left > 0 ? left : null);
  }
  function redraw() {
    if (!S) return;
    var arm = S.arm_move;
    V.draw($("over"), S, arm && arm.present && arm.reach_key, top);
  }
  function drawPicture() {
    var arm = S.arm_move;
    V.status(S.chips, open); $("st-model").setAttribute("aria-expanded", String(open === "model"));
    V.detail($("detail"), S.chips.filter(function (c) { return c.key === open; })[0]);
    V.notes(S);
    V.banner($("calwarn"), S.calibration && S.calibration.warning);
    if (arm && arm.present && arm.reach_key) V.loadReach(arm.reach_key, redraw);
    redraw();
  }
  ["robot", "camera", "model"].forEach(function (k) {
    $("st-" + k).addEventListener("click", function () { open = open === k ? null : k; if (S) drawPicture(); });
  });

  /* ---------- polling: the next request goes out only after the last one is answered ---------- */
  function loop(path, good, bad) {
    var timer = null, busy = false, again = false;
    function go() {
      if (busy) { again = true; return; }
      busy = true; clearTimeout(timer);
      var before = stops;
      request(path, ANSWER_MS).then(function (d) { if (before === stops) good(d); }, bad).catch(function (e) { console.error(e); }).then(function () {
        busy = false;
        timer = setTimeout(go, again ? 0 : POLL_MS); again = false;
      });
    }
    go();
    return { now: go };
  }
  var autoLoop = loop("/api/auto/state", function (a) {
    A = a; lost = false;
    startsAt = a.state === "countdown" ? performance.now() + 1000 * (a.remaining_s || 0) : 0;
    draw(); redraw();
  }, function (e) {
    if (e.code === 404) { A = { available: false, why_not: "This dashboard was started without Auto. Start it again from the desktop icon." }; lost = false; } else lost = true;
    draw(); redraw();
  });
  loop("/api/control/state", function (s) {
    S = s;
    s.take_first = null;                   // Manual's "take first" hint: here Auto chooses, and says why
    var p = s.arm_move && s.arm_move.plan;
    planEnds = p && p.remaining_s ? performance.now() + 1000 * p.remaining_s : 0;
    drawPicture();
  }, function () {
    V.banner($("err"), "Lost the dashboard: the picture and the boxes may be old.");
  });
  setInterval(function () {                // both countdowns go on between two polls
    drawCount();
    if (planEnds) { if (performance.now() > planEnds) planEnds = 0; redraw(); }
  }, 100);

  V.live($("video"), $("recon"));
})();
