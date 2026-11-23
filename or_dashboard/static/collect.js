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
    $("empty").hidden = !!url;
    if (url && img.dataset.url !== url) { img.dataset.url = url; img.src = url; }

    var c = S.card, card = $("card");
    card.dataset.s = !c && run ? "done" : "";
    $("cardK").textContent = c ? "Next scene · " + c.label : (run ? "All targets reached" : "Next scene");
    $("cardT").textContent = !run ? (S.busy_elsewhere ? "Main screen is watching" : (S.scenes ? "Press Start to continue" : "Press Start"))
      : (c ? c.title : "Raise a target or press STOP");
    $("cardH").textContent = run && c ? c.hint : "";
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
      .catch(function () { $("notice").textContent = "Collect data needs the dashboard with the robot (--source robot)."; });
  }
  setInterval(poll, 500);
  poll();
})();
