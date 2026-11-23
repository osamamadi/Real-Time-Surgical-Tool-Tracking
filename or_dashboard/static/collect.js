/* /collect: polls /api/collect/state, READY = Space. Text from the API: textContent only. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var S = null, sending = false, lastSaved = null, lastBeepN = null, editing = false;
  var WORD = { stopped: "Stopped", countdown: "Starting", locate: "Arm → camera pose", ready: "Ready for the next scene",
               paused: "Paused", scene_countdown: "Hands out", shooting: "Taking pictures", same: "Same as last scene?" };

  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined && text !== null) e.textContent = String(text);
    return e;
  }

  // beep made in the browser; allowed after the first click on the page
  var audio = null;
  document.addEventListener("pointerdown", function () {
    try { if (!audio) audio = new (window.AudioContext || window.webkitAudioContext)(); if (audio.state === "suspended") audio.resume(); }
    catch (e) { audio = null; }
  }, true);
  function beep(long) {
    if (!audio) return;
    try {
      var o = audio.createOscillator(), g = audio.createGain(), t = audio.currentTime, d = long ? 0.35 : 0.12;
      o.type = "square"; o.frequency.value = long ? 1320 : 880;
      g.gain.setValueAtTime(0.0001, t); g.gain.exponentialRampToValueAtTime(0.25, t + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, t + d);
      o.connect(g); g.connect(audio.destination); o.start(t); o.stop(t + d + 0.02);
    } catch (e) { /* no sound */ }
  }

  // ---- the sketch: tools drawn from above, in picture pixels (853 x 480), +x of a tool = its tip
  var NS = "http://www.w3.org/2000/svg", sketchKey = "";
  function sv(tag, attrs, parent) {
    var e = document.createElementNS(NS, tag);
    Object.keys(attrs || {}).forEach(function (k) { e.setAttribute(k, attrs[k]); });
    if (parent) parent.appendChild(e);
    return e;
  }
  function defs(svg) {
    var d = sv("defs", {}, svg);
    var g = sv("linearGradient", { id: "metal", x1: "0", y1: "0", x2: "0", y2: "1" }, d);
    sv("stop", { offset: "0", "stop-color": "#f4f8f9" }, g);
    sv("stop", { offset: "0.55", "stop-color": "#b9c6cb" }, g);
    sv("stop", { offset: "1", "stop-color": "#7f9096" }, g);
    var pt = sv("pattern", { id: "boxpat", width: "14", height: "14", patternUnits: "userSpaceOnUse",
      patternTransform: "rotate(45)" }, d);
    sv("rect", { width: "14", height: "14", fill: "#1f8f95" }, pt);
    sv("rect", { width: "7", height: "7", fill: "#47c4c2" }, pt);
    sv("rect", { x: "7", y: "7", width: "7", height: "7", fill: "#47c4c2" }, pt);
    var f = sv("filter", { id: "lift", x: "-30%", y: "-30%", width: "160%", height: "160%" }, d);
    sv("feDropShadow", { dx: "6", dy: "9", stdDeviation: "5", "flood-color": "#000", "flood-opacity": "0.75" }, f);
  }
  // one tool's shape at the origin; `edge` = colour of the outline
  function shape(g, tool, edge, w) {
    if (tool === "stick") {
      sv("path", { d: "M-109 -6.5 L109 -1.8 L109 1.8 L-109 6.5 Z", fill: "url(#metal)", stroke: edge, "stroke-width": w,
        "stroke-linejoin": "round" }, g);
      sv("path", { d: "M-104 0 L100 0", stroke: "#5d6d72", "stroke-width": "1.2" }, g);
    } else if (tool === "scissors") {
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -84, cy: 18 * k, r: 16, fill: "none", stroke: edge, "stroke-width": 9 + w }, g);
        sv("path", { d: "M-70 " + 12 * k + " L-12 " + 3 * k, stroke: edge, "stroke-width": 10 + w, "stroke-linecap": "round" }, g);
      });
      sv("path", { d: "M-14 -7 L101 -2 L101 2 L-14 7 Z", fill: edge, stroke: edge, "stroke-width": w + 1, "stroke-linejoin": "round" }, g);
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -84, cy: 18 * k, r: 16, fill: "none", stroke: "url(#metal)", "stroke-width": 8 }, g);
        sv("path", { d: "M-70 " + 12 * k + " L-12 " + 3 * k, stroke: "url(#metal)", "stroke-width": 9, "stroke-linecap": "round" }, g);
      });
      sv("path", { d: "M-14 -6 L100 -1.4 L100 1.4 L-14 6 Z", fill: "url(#metal)" }, g);
      sv("circle", { cx: -10, cy: 0, r: 6, fill: "#5d6d72" }, g);
    } else {                                                    // round box
      sv("circle", { cx: 0, cy: 0, r: 40, fill: "url(#boxpat)", stroke: edge, "stroke-width": 3 + w }, g);
      sv("circle", { cx: 0, cy: 0, r: 40, fill: "none", stroke: "#e8f6f6", "stroke-width": 2, opacity: 0.6 }, g);
    }
  }
  function drawSketch(card) {
    var svg = $("sketch"), key = JSON.stringify(card ? card.sketch : null);
    if (key === sketchKey) return;
    sketchKey = key;
    svg.textContent = "";
    defs(svg);
    sv("rect", { x: 0, y: 0, width: 853, height: 480, fill: "#3e5862" }, svg);          // the table, as the camera sees it
    sv("rect", { x: 120, y: 70, width: 560, height: 350, rx: 18, fill: "#47636e" }, svg); // where to work
    sv("polygon", { points: "43,24 810,24 810,456 35,451", fill: "none", stroke: "#e8d44d", "stroke-width": 2,
      opacity: 0.8 }, svg);                                                               // Eyes' yellow frame
    if (!card) return;
    if (!card.sketch || !card.sketch.length) {
      var t = sv("text", { x: 426, y: 252, "text-anchor": "middle", "font-size": 46, "font-weight": 800, fill: "#9fb4ba" }, svg);
      t.textContent = "nothing on the tray";
      return;
    }
    card.sketch.slice().sort(function (a, b) { return a.layer - b.layer; }).forEach(function (t) {
      var top = t.layer > 0;
      var g = sv("g", { transform: "translate(" + t.u + " " + t.v + ") rotate(" + (-t.angle) + ")" }, svg);
      if (top) g.setAttribute("filter", "url(#lift)");
      if (top) shape(sv("g", {}, g), t.tool, "#ffffff", 7);  // white outline under the top tool
      shape(g, t.tool, "#1b2a30", 1.5);
    });
  }

  function cats() {
    if (editing) return;
    var ul = $("cats"), next = S.card ? S.card.category : null;
    ul.textContent = "";
    S.categories.forEach(function (c) {
      var li = el("li", "cat");
      li.dataset.done = c.n >= c.target && c.target > 0 ? "1" : "0";
      li.dataset.next = c.key === next ? "1" : "0";
      li.appendChild(el("span", "cat-l", c.label));
      var bar = el("span", "cat-bar"), fill = el("i");
      fill.style.width = (c.target ? Math.min(100, 100 * c.n / c.target) : 100) + "%";
      bar.appendChild(fill);
      li.appendChild(bar);
      var n = el("span", "cat-n", c.n + " / ");
      var inp = el("input");
      inp.type = "number"; inp.min = "0"; inp.max = "500"; inp.value = c.target;
      inp.setAttribute("aria-label", "Target for " + c.label);
      inp.addEventListener("focus", function () { editing = true; });
      inp.addEventListener("blur", function () { editing = false; });
      inp.addEventListener("change", function () { post("/api/collect/target", { category: c.key, n: Number(inp.value) }); });
      n.appendChild(inp);
      li.appendChild(n);
      ul.appendChild(li);
    });
  }

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
    var st = S.state, run = st !== "stopped";
    $("status").dataset.s = st === "ready" ? "ready" : (st === "shooting" || st === "locate" ? "shooting" : st);
    $("statusWord").textContent = st === "stopped" && !S.robot.ready ? "Robot not ready" : (WORD[st] || st);
    $("ctot").textContent = S.scenes + (S.scenes === 1 ? " scene · " : " scenes · ") + S.pictures + " pictures" +
      (S.clean_pct !== null ? " · " + S.clean_pct + "% clean" : "");

    var img = $("camImg"), url = S.picture;
    var showSketch = !!S.card && (st === "ready" || st === "paused" || st === "scene_countdown" || st === "same");
    $("cam").classList.toggle("is-sketch", showSketch);
    $("sketch").toggleAttribute("hidden", !showSketch);       // (an <svg> has no .hidden property)
    if (showSketch) drawSketch(S.card);
    $("empty").hidden = !!url || showSketch;
    if (url && img.dataset.url !== url) { img.dataset.url = url; img.src = url; }
    $("inset").hidden = !(showSketch && url);
    if (showSketch && url && $("insetImg").dataset.url !== url) { $("insetImg").dataset.url = url; $("insetImg").src = url; }

    var c = S.card, card = $("card");
    card.dataset.s = !c && run ? "done" : "";
    $("cardK").textContent = c ? "Next scene · " + c.label : (run ? "All targets reached" : "Next scene");
    $("cardT").textContent = !run ? (S.busy_elsewhere ? "Main screen is watching" : (S.scenes ? "Press Start to continue" : "Press Start"))
      : (c ? c.title : "Raise a target or press STOP");
    $("cardK").textContent = run && c ? "Next scene · " + c.label : (run ? "All targets reached" : "Collect data");
    $("btnReady").hidden = !run;

    var ready = $("btnReady");
    ready.disabled = sending || st !== "ready" || !c;
    if (st === "shooting" && S.shot) ready.firstChild.textContent = "Picture " + S.shot.k + " / " + S.shot.of + " ";
    else ready.firstChild.textContent = "READY ";
    $("btnSkip").disabled = sending || !(st === "ready" || st === "paused");
    $("btnUndo").disabled = sending || !S.scenes || st === "scene_countdown" || st === "shooting";
    var pz = $("btnPause");
    pz.disabled = sending || !(st === "ready" || st === "paused");
    pz.setAttribute("aria-pressed", st === "paused" ? "true" : "false");
    pz.textContent = st === "paused" ? "Resume" : "Pause";
    $("same").hidden = st !== "same";

    $("btnStart").hidden = run;
    $("btnStop").hidden = !run;
    $("btnStart").disabled = sending || !S.can_start;
    if (!$("notice").dataset.local) {
      $("notice").textContent = S.message || (!run && S.busy_elsewhere ? "The main screen is watching: press STOP there first." : "");
      $("notice").classList.toggle("is-ok", /^Saved/.test(S.message || ""));
      $("notice").classList.toggle("is-bad", !!S.save_error);
    }
    $("btnSkip").hidden = $("btnPause").hidden = !run;

    var cd = S.countdown;
    $("countdown").hidden = !cd;
    if (cd) {
      $("cdN").textContent = cd.n > 0 ? cd.n : "";
      $("cdWhat").textContent = st === "countdown" ? "then: Arm → camera pose (first look)" : "then: " + 3 + " pictures";
      if (cd.n !== lastBeepN) { if (cd.n > 0) beep(false); lastBeepN = cd.n; }
    } else lastBeepN = null;
    if (lastSaved !== null && S.saved_n !== lastSaved) beep(true);        // a scene was saved
    lastSaved = S.saved_n;

    var strip = $("strip");
    strip.textContent = "";
    S.strip.forEach(function (s) {
      var li = el("li"), im = el("img");
      im.src = s.url; im.alt = "Scene " + s.n; im.loading = "lazy";
      li.appendChild(im);
      li.appendChild(el("span", "", s.n));
      strip.appendChild(li);
    });
    cats();

    var done = !run && S.scenes > 0;
    $("summary").hidden = !done;
    if (done) {
      $("sumLine").textContent = S.scenes + " scenes, " + S.pictures + " pictures, " +
        (S.clean_pct !== null ? S.clean_pct + "% clean" : "") + " · " +
        S.categories.map(function (c) { return c.label + " " + c.n; }).join(", ");
      $("sumCmd").textContent = S.command;
      $("sumFolder").textContent = S.folder;
      $("sumBackup").textContent = S.backup;
    }
  }

  function post(path, body) {
    sending = true;
    $("notice").textContent = "";
    fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}), cache: "no-store" })
      .then(function (r) { return r.json(); })
      .then(function (r) {
        sending = false;
        if (!r.ok && r.error) { $("notice").textContent = r.error; $("notice").dataset.local = "1";
          setTimeout(function () { delete $("notice").dataset.local; }, 4000); }
        poll();
      })
      .catch(function () { sending = false; $("notice").textContent = "No connection"; });
  }
  $("btnStart").addEventListener("click", function () { post("/api/collect/start"); });
  $("btnStop").addEventListener("click", function () { post("/api/collect/stop"); });
  $("btnCancel").addEventListener("click", function () { post("/api/collect/stop"); });
  $("btnReady").addEventListener("click", function () { post("/api/collect/ready"); });
  $("btnSkip").addEventListener("click", function () { post("/api/collect/skip"); });
  $("btnPause").addEventListener("click", function () { post("/api/collect/pause"); });
  $("btnUndo").addEventListener("click", function () {
    if (window.confirm("Delete the last saved scene?")) post("/api/collect/undo");
  });
  $("btnKeep").addEventListener("click", function () { post("/api/collect/keep"); });
  $("btnDiscard").addEventListener("click", function () { post("/api/collect/discard"); });
  $("btnCopy").addEventListener("click", function () {
    var t = $("sumCmd").textContent;
    if (navigator.clipboard) navigator.clipboard.writeText(t).then(function () { $("notice").textContent = "Copied."; });
  });
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });
  document.addEventListener("keydown", function (e) {
    if (e.code !== "Space" || editing || e.target.tagName === "INPUT" || e.target.tagName === "BUTTON") return;
    e.preventDefault();
    if (S && S.state === "ready" && !sending) post("/api/collect/ready");
  });

  function poll() {
    fetch("/api/collect/state", { cache: "no-store" }).then(function (r) {
      if (!r.ok) throw new Error("x");
      return r.json();
    }).then(function (d) { S = d; render(); })
      .catch(function (e) {
        $("notice").textContent = e && e.message === "x" ? "Collect data needs the dashboard with the robot (--source robot)."
          : "Screen error: " + (e && e.message);
      });
  }
  setInterval(poll, 500);
  poll();
})();
