/* Main screen: watch + the brain's plan + Grab. Polls /api/state once a second. Text from the API: textContent only. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var SVGNS = "http://www.w3.org/2000/svg";
  var S = null, sending = false;
  var CHIP = { watching: "watching", taking: "taking", stopped: "stopped", notready: "notready", safety: "safety",
               moved: "away", away: "away", countdown: "countdown", moving: "moving", paused: "paused" };

  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined && text !== null) e.textContent = String(text);
    return e;
  }
  function svg(tag, attrs) {
    var e = document.createElementNS(SVGNS, tag);
    Object.keys(attrs).forEach(function (k) { e.setAttribute(k, attrs[k]); });
    return e;
  }
  function proj(H, x, y) {
    var w = H[2][0] * x + H[2][1] * y + H[2][2];
    return [(H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w];
  }

  // ---- beep: made in the browser (Web Audio), no sound file. Browsers allow sound only after a click on the page,
  // so the audio is unlocked by the first click (AUTO, Start, Grab ...).
  var audio = null, lastBeep = null;
  function unlockAudio() {
    try {
      if (!audio) audio = new (window.AudioContext || window.webkitAudioContext)();
      if (audio.state === "suspended") audio.resume();
    } catch (e) { audio = null; }
  }
  document.addEventListener("pointerdown", unlockAudio, true);
  function beep(long) {
    if (!audio) return;
    try {
      var o = audio.createOscillator(), g = audio.createGain(), t = audio.currentTime, d = long ? 0.35 : 0.12;
      o.type = "square"; o.frequency.value = long ? 1320 : 880;
      g.gain.setValueAtTime(0.0001, t);
      g.gain.exponentialRampToValueAtTime(0.25, t + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, t + d);
      o.connect(g); g.connect(audio.destination); o.start(t); o.stop(t + d + 0.02);
    } catch (e) { /* no sound: the countdown is still on screen */ }
  }

  function countLine() {
    var line = $("mline");
    line.textContent = "";
    var parts = [];
    if ((S.out || []).length) parts.push(["out", "Out: " + S.out.join(", ")]);
    (S.missing || []).forEach(function (m) { parts.push(["miss", "MISSING: " + m.name + (m.since ? " since " + m.since : "")]); });
    if ((S.unsure || []).length) parts.push(["unsure", "Not sure: " + S.unsure.join(", ")]);
    if ((S.missing || []).length && (S.auto || {}).off && S.auto.off.indexOf("MISSING") === 0) parts = parts.filter(function (p) { return p[0] !== "miss"; });
    parts.forEach(function (p, i) {
      if (i) line.appendChild(document.createTextNode(" · "));
      line.appendChild(el("span", p[0], p[1]));
    });
  }

  function planList(moving) {
    var ol = $("plan");
    ol.textContent = "";
    var rows = S.plan || [], A = S.auto || {};
    if (S.take) {                                     // the arm is back: the person takes the tool
      var tk = el("li", "take" + (S.take.late ? " is-late" : ""));
      tk.appendChild(el("span", "take-k", "Take the " + S.take.name));
      tk.appendChild(el("span", "take-sub", "waiting for the camera to see it gone"));
      var pr = el("span", "take-prog"), pips = el("span", "pips");
      for (var k = 0; k < S.take.need; k++) pips.appendChild(el("i", k < S.take.gone ? "on" : ""));
      pr.appendChild(pips);
      pr.appendChild(document.createTextNode("seen gone " + S.take.gone + " / " + S.take.need));
      tk.appendChild(pr);
      ol.appendChild(tk);
      rows = rows.filter(function (r) { return r.name !== S.take.name; });
      rows.forEach(function (r, i) {
        var li = el("li", "prow");
        li.appendChild(el("span", "pn", i + 2));
        var txt = el("div");
        txt.appendChild(el("div", "pname", r.name));
        txt.appendChild(el("span", "pwhy" + (r.unsure ? " is-unsure" : ""), r.reason));
        li.appendChild(txt);
        ol.appendChild(li);
      });
      return;
    }
    if (!rows.length) {
      if (S.phase !== "stopped" && S.look > 0) ol.appendChild(el("li", "prow", "Nothing to take"));
      return;
    }
    rows.forEach(function (r, i) {
      var li = el("li", "prow" + (i === 0 ? " is-first" : ""));
      li.appendChild(el("span", "pn", r.n));
      var txt = el("div");
      txt.appendChild(el("div", "pname", r.name));
      txt.appendChild(el("span", "pwhy" + (r.unsure ? " is-unsure" : ""), r.reason));
      li.appendChild(txt);
      if (i === 0 && A.on) {
        var nx = el("p", "auto-next");
        var ic = document.createElementNS(SVGNS, "svg"), u = document.createElementNS(SVGNS, "use");
        u.setAttribute("href", "#i-auto"); ic.appendChild(u); nx.appendChild(ic);
        nx.appendChild(document.createTextNode("Next: " + r.name + " (auto)"));
        li.appendChild(nx);
      } else if (i === 0) {
        var g = S.grab || {}, b = el("button", "btn-grab", "Grab " + r.name);
        b.type = "button";
        b.disabled = !g.enabled || sending || moving;
        if (!g.enabled && g.why) b.appendChild(el("small", "", g.why));
        b.addEventListener("click", function () { post("/api/grab"); });
        li.appendChild(b);
      }
      ol.appendChild(li);
    });
  }

  function samEyesMarks(m, ov) {
    ov = ov || {};
    if (ov.size && ov.size[0] && ov.size[1]) m.setAttribute("viewBox", "0 0 " + ov.size[0] + " " + ov.size[1]);
    // SAM 3: magenta outline (no fill) + "SAM 0.87" at its top-left
    (ov.sam || []).forEach(function (s) {
      if (!s.poly || s.poly.length < 3) return;
      (s.polys || [s.poly]).forEach(function (pg) {          // every piece (a tool cut apart by another one)
        if (pg.length < 3) return;
        m.appendChild(svg("polygon", { points: pg.map(function (p) { return p[0] + "," + p[1]; }).join(" "),
          fill: "none", stroke: "var(--sam)", "stroke-width": 3, "stroke-linejoin": "round" }));
      });
      var x = Math.min.apply(null, s.poly.map(function (p) { return p[0]; }));
      var y = Math.min.apply(null, s.poly.map(function (p) { return p[1]; }));
      var label = "SAM " + Number(s.score).toFixed(2) + (s.unsure ? " ?" : "");
      m.appendChild(svg("rect", { x: x, y: Math.max(0, y - 24), width: 9.5 * label.length + 8, height: 22, rx: 4,
        fill: "var(--ground)", stroke: "var(--sam)", "stroke-width": 1.5 }));
      var t = svg("text", { x: x + 4, y: Math.max(0, y - 24) + 16, "font-size": 16, "font-weight": 700, fill: "var(--sam)" });
      t.textContent = label;
      m.appendChild(t);
    });
  }

  function eyesMarks(m, list) {
    // Eyes: small SOLID amber dot + "E" (drawn last: on top of the plan numbers, the "E" outside them)
    (list || []).forEach(function (e) {
      m.appendChild(svg("circle", { cx: e.u, cy: e.v, r: 7, fill: "var(--eyes)", stroke: "var(--black)", "stroke-width": 2 }));
      var t = svg("text", { x: e.u + 24, y: e.v + 30, "font-size": 20, "font-weight": 800, fill: "var(--eyes)",
        stroke: "var(--black)", "stroke-width": 4, "paint-order": "stroke" });
      t.textContent = "E";
      m.appendChild(t);
    });
  }

  function marks(hasCam) {
    var m = $("marks");
    m.textContent = "";
    m.setAttribute("viewBox", "0 0 853 480");
    if (!hasCam) return;
    samEyesMarks(m, S.overlay);
    if (S.H) planMarks(m);
    eyesMarks(m, (S.overlay || {}).eyes);
  }

  function planMarks(m) {
    (S.plan || []).forEach(function (r, i) {
      var p = proj(S.H, r.x, r.y), first = i === 0;
      var g = svg("g", {});
      g.appendChild(svg("circle", { cx: p[0], cy: p[1], r: first ? 22 : 18,
        fill: first ? "var(--blue)" : "var(--ground)", stroke: first ? "var(--ground)" : "var(--ink)", "stroke-width": 3 }));
      var t = svg("text", { x: p[0], y: p[1] + 1, "text-anchor": "middle", "dominant-baseline": "middle",
        "font-size": first ? 26 : 22, "font-weight": 700, fill: first ? "var(--ground)" : "var(--ink)" });
      t.textContent = String(r.n);
      g.appendChild(t);
      m.appendChild(g);
    });
  }

  function sourceBar() {
    var src = S.source || null, bar = $("srcbar");
    bar.hidden = !src || src.sam.state === "none";
    if (bar.hidden) { $("who").hidden = true; $("srcNote").hidden = true; return; }
    Array.prototype.forEach.call(bar.querySelectorAll("[data-v]"), function (b) {
      b.setAttribute("aria-checked", b.dataset.v === src.view ? "true" : "false");
      b.disabled = sending;
    });
    var chip = $("samChip");
    chip.dataset.s = src.sam.state;
    chip.textContent = src.sam.word;
    var note = $("srcNote");
    note.hidden = !src.note;
    note.textContent = src.note || "";
    var shot = S.shot, oneshot = src.mode === "oneshot";
    bar.querySelector(".srcsw").hidden = oneshot;     // laptop: no switch, the count is always Eyes
    var who = oneshot ? ((shot && shot.state === "done" && shot.who) || []) : (S.who || []);
    $("who").hidden = !who.length;
    var tb = $("whoBody");
    tb.textContent = "";
    var samUp = src.sam.state === "ready";
    who.forEach(function (w) {
      var tr = el("tr");
      tr.appendChild(el("td", "", w.name));
      tr.appendChild(el("td", w.eyes ? "yes-e" : "no", w.eyes ? "✓" : "✗"));
      tr.appendChild(el("td", w.sam !== null ? "yes-s" : "no",
        w.sam !== null ? "✓ " + Number(w.sam).toFixed(2) : (samUp ? "✗" : "–")));
      var f = el("td", "", w.final);
      f.dataset.v = w.verdict;
      tr.appendChild(f);
      tb.appendChild(tr);
    });
    var s = src.sam, bits = [];
    if (oneshot) {
      if (shot && shot.run_s !== null && shot.run_s !== undefined) bits.push("ran " + Number(shot.run_s).toFixed(1) + " s");
      if (shot && shot.taken) bits.push("picture " + shot.taken);
      $("whoTime").textContent = bits.length ? "SAM: " + bits.join(", ") + " · shown only, not counted" : "";
    } else {
      if (s.run_s !== null && s.run_s !== undefined) bits.push("last run " + Number(s.run_s).toFixed(1) + " s");
      if (s.age_s !== null && s.age_s !== undefined) bits.push("picture " + Math.round(s.age_s) + " s old");
      $("whoTime").textContent = bits.length ? "SAM: " + bits.join(", ") : "";
    }
    shotView(shot, oneshot);
    poseTable(oneshot && shot && shot.state === "done" ? shot : null);
    picker();
  }

  // offline (--source pictures): choose a saved picture
  var picSig = "";
  function picker() {
    var P = S.pictures, sel = $("picSel");
    sel.hidden = !P;
    if (!P) return;
    var sig = P.list.map(function (p) { return p.key + (p.sam ? "*" : ""); }).join("|") + "#" + (P.key || "");
    if (sig !== picSig) {
      picSig = sig;
      sel.textContent = "";
      var first = el("option", "", P.list.length ? "Choose a saved picture (" + P.list.length + ")" : "No saved pictures");
      first.value = "";
      sel.appendChild(first);
      P.list.forEach(function (p) {
        var o = el("option", "", p.label);
        o.value = p.key;
        sel.appendChild(o);
      });
      sel.value = P.key || "";
    }
    sel.disabled = sending || !!(S.shot && S.shot.state === "working");
  }

  // one-shot: "box on scissors" and x y z Rx Ry Rz per SAM tool, with the difference to Eyes (tools seen alone)
  function poseTable(shot) {
    var top = $("whoTop"), t = $("poseTable"), tb = $("poseBody");
    var tops = shot ? shot.on_top || [] : [];
    top.hidden = !tops.length;
    top.textContent = tops.length ? "On top: " + tops.join(", ") : "";
    var poses = shot ? shot.poses : null;
    t.hidden = !poses || !poses.length;
    tb.textContent = "";
    if (t.hidden) return;
    var acc = {};
    (shot.accuracy || []).forEach(function (a) { acc[a.name] = a; });
    var f1 = function (v) { return v === null || v === undefined ? "–" : Number(v).toFixed(1); };
    var f3 = function (v) { return Number(v).toFixed(3); };
    var f2 = function (v) { return v === null || v === undefined ? "–" : Number(v).toFixed(2); };
    poses.forEach(function (p) {
      var tr = el("tr");
      var nm = el("td", "", p.name + (p.under && p.under.length ? " (on " + p.under.join(", ") + ")" : ""));
      if (p.unsure_class) {
        var sc = p.scores || {};
        nm.appendChild(el("small", "unsure-class", " unsure class (scissors " + f2(sc.scissors) + " / stick " + f2(sc.stick) + ")"));
      }
      tr.appendChild(nm);
      [f1(p.x), f1(p.y), f1(p.z), f3(p.rx), f3(p.ry), f3(p.rz)].forEach(function (v) { tr.appendChild(el("td", "", v)); });
      var a = acc[p.name], txt = "–";
      if (a) {
        txt = f1(a.d_mm) + " mm" + (a.d_deg !== null ? ", " + f1(a.d_deg) + "°" : "");
        if (a.d_mm_corr !== null && a.d_mm_corr !== undefined)
          txt += " → " + f1(a.d_mm_corr) + " mm" + (a.d_deg_corr !== null ? ", " + f1(a.d_deg_corr) + "°" : "") +
            " (offset, " + a.offset_n + " pairs)";
      }
      var d = el("td", "", txt);
      if (a) d.className = (a.d_mm_corr !== null && a.d_mm_corr !== undefined ? a.d_mm_corr : a.d_mm) <= 10 ? "d-ok" : "d-far";
      if (p.offset_n) nm.appendChild(el("small", "", " · offset-corrected (" + p.offset_n + ")"));
      tr.appendChild(d);
      tb.appendChild(tr);
    });
  }

  // one-shot SAM: button + timer, then the picture SAM used with its outlines and the Eyes dots (shown only)
  function shotView(shot, oneshot) {
    var b = $("btnSam"), box = $("shot");
    b.hidden = !oneshot;
    if (!oneshot || !shot) { box.hidden = true; return; }
    var working = shot.state === "working";
    b.disabled = working || sending || shot.sam.state !== "ready";
    b.textContent = working ? "SAM working… " + shot.elapsed + " s" : "SAM on this picture";
    if (shot.state === "error") {
      box.hidden = true;
      if (!$("notice").dataset.local) $("notice").textContent = "SAM: " + shot.error;
      return;
    }
    box.hidden = shot.state !== "done";
    if (box.hidden) return;
    var img = $("shotImg");
    if (shot.image && img.dataset.url !== shot.image) { img.dataset.url = shot.image; img.src = shot.image; }
    var m = $("shotMarks");
    m.textContent = "";
    m.setAttribute("viewBox", "0 0 853 480");
    samEyesMarks(m, { sam: shot.sam_marks, size: shot.size });
    eyesMarks(m, shot.eyes_marks);
    var n = (shot.sam_marks || []).length, top = (shot.on_top || []).join(", ");
    $("shotCap").textContent = "SAM: " + n + " found" + (shot.outside ? " (+" + shot.outside + " outside the area, ignored)" : "") +
      (top ? " · " + top : "") + " · " +
      Number(shot.run_s || 0).toFixed(1) + " s · picture " + (shot.taken || "") + " · shown only, not counted";
  }

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
    sourceBar();
    var chip = CHIP[S.chip.state] || "stopped", moving = chip === "moving";
    $("app").classList.toggle("is-moving", moving);
    $("status").dataset.s = chip;
    $("statusWord").textContent = S.chip.word;
    var hasCam = typeof S.image === "string" && /^\/(?!\/)/.test(S.image);
    $("cam").dataset.s = chip === "taking" ? "taking" : (hasCam ? "ready" : "never");
    var img = $("camImg");
    if (hasCam && img.dataset.url !== S.image) { img.dataset.url = S.image; img.src = S.image; }
    $("pic").hidden = !hasCam && !!S.map;
    $("empty").hidden = hasCam || !!S.map;
    var note = $("statusNote");
    note.hidden = !(hasCam && S.picture && S.picture.taken);
    note.textContent = S.picture && S.picture.taken ? "Picture " + S.picture.taken : "";
    var big = !hasCam && !!S.map;                  // simulator / replay: the tray drawn from the data
    $("bigMap").hidden = !big;
    if (big && typeof drawSmallMap === "function") drawSmallMap($("bigMap"), S.map);
    marks(hasCam);

    var c = S.count || {}, none = S.phase === "stopped" && !S.updated;
    $("nOn").textContent = none ? "–" : c.on;
    $("nKit").textContent = c.kit;
    $("mcount").dataset.ok = none ? "none" : ((S.missing || []).length ? "no" : "yes");
    countLine();
    planList(moving);
    var A = S.auto || {}, ab = $("btnAuto");
    ab.classList.toggle("is-on", !!A.on);
    ab.setAttribute("aria-checked", A.on ? "true" : "false");
    ab.disabled = sending || (!A.on && !A.can);
    var on = $("swOn"), off = $("swOff");
    if (A.on && on.tagName !== "B") { swap(on, "b"); swap(off, "i"); }
    if (!A.on && on.tagName !== "I") { swap(on, "i"); swap(off, "b"); }
    var al = $("alert"), miss = (S.missing || [])[0];
    al.hidden = !A.off || A.off === "turned off" || A.off === "all out";
    if (!al.hidden) {
      if (A.off.indexOf("MISSING") === 0 && miss) {
        al.className = "alert is-red";
        al.textContent = "MISSING: " + miss.name + (miss.since ? " " + miss.since : "") + " · AUTO off";
      } else {
        al.className = "alert is-orange";
        al.textContent = "AUTO off: " + A.off;
      }
    }
    var end = S.allout;
    $("app").classList.toggle("is-end", !!end);
    $("end").hidden = !end;
    if (end) {
      $("endN").textContent = end.n + " / " + end.n;
      var ul = $("endList");
      ul.textContent = "";
      end.list.forEach(function (x) {
        var li = el("li", "", null);
        li.appendChild(el("span", "", x.name));
        li.appendChild(el("time", "", x.time || ""));
        ul.appendChild(li);
      });
    }
    if (S.message && !$("notice").dataset.local) $("notice").textContent = S.message;

    var stopped = S.phase === "stopped" && !S.press;
    $("btnStart").hidden = !stopped;
    $("btnStop").hidden = stopped;
    $("btnStart").disabled = !S.can_start || sending;
    $("btnStop").disabled = sending;
    var p = S.press;
    $("countdown").hidden = !p;
    var isArm = !!p && (p.kind === "auto" || p.kind === "grab");
    $("cdBeep").toggleAttribute("hidden", !isArm);         // (an <svg> has no .hidden property)
    $("cdNote").hidden = !(p && A.on);
    if (isArm && p.n !== lastBeep) { if (p.n > 0) beep(false); lastBeep = p.n; }
    if (!p) lastBeep = null;
    if (p) {
      $("cdN").textContent = p.n > 0 ? p.n : "";
      $("cdWhat").textContent = "then: " + String(p.where || "").replace("->", "→");
    }
  }

  function swap(node, tag) {
    var n = document.createElement(tag);
    n.id = node.id; n.textContent = node.textContent;
    node.parentNode.replaceChild(n, node);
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
  $("btnStart").addEventListener("click", function () { post("/api/start"); });
  $("btnStop").addEventListener("click", function () { post("/api/stop"); });
  $("btnAuto").addEventListener("click", function () { post(S && S.auto && S.auto.on ? "/api/auto/off" : "/api/auto/on"); });
  $("btnNew").addEventListener("click", function () { post("/api/newtray"); });
  $("btnSam").addEventListener("click", function () { post("/api/sam/shot"); });
  $("picSel").addEventListener("change", function () { if (this.value) post("/api/picture", { key: this.value }); });
  $("shotClose").addEventListener("click", function () { post("/api/sam/close"); });
  Array.prototype.forEach.call(document.querySelectorAll("#srcbar [data-v]"), function (b) {
    b.addEventListener("click", function () { post("/api/source", { source: b.dataset.v }); });
  });
  $("btnCancel").addEventListener("click", function () { post(S && S.press && S.press.kind === "grab" ? "/api/cancel" : "/api/stop"); });
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });

  function poll() {
    fetch("/api/state", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (d) { S = d; render(); })
      .catch(function () { $("notice").textContent = "No connection to the dashboard"; });
  }
  setInterval(poll, 1000);
  setInterval(function () { if (S && (S.press || S.chip.state === "moving")) poll(); }, 250);
  poll();
})();
