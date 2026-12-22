/* /collect: polls /api/collect/state, READY = Space. Text from the API: textContent only. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var S = null, sending = false, lastSaved = null, lastBeepN = null, editing = false;
  var WORD = { stopped: "Stopped", countdown: "Starting", locate: "Arm → camera pose", ready: "Ready for the next scene",
               paused: "Paused", scene_countdown: "Hands out", shooting: "Taking pictures", same: "Same as last scene?",
               confirm0: "Is the outline right?", need_crop: "Draw the tray area" };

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

  // ---- the sketch: tools drawn from above, in camera-picture pixels (853 x 480), +x of a tool = its tip.
  // After step 0 every tool is drawn from its OWN measured outline (S.silhouettes); before that, from a simple drawing.
  var NS = "http://www.w3.org/2000/svg", sketchKey = "";
  var FILL = { "stick": "url(#metal)", "scissors": "url(#metal)", "scissors_large": "url(#metal)", "scissors_small": "url(#metal)",
               "tweezers": "url(#metal)", "round box": "url(#boxpat)" };
  var SHORT = { "stick": "stick", "scissors": "scissors", "round box": "box", "scissors_large": "forceps",
                "scissors_small": "mini scissors", "tweezers": "tweezers" };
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
  function ringsAt(g, cx, cy, r, w, edge, stroke) {
    [-1, 1].forEach(function (k) { sv("circle", { cx: cx, cy: cy * k, r: r, fill: "none", stroke: stroke, "stroke-width": w }, g); });
  }
  // a simple drawing of each tool (only until its outline was measured)
  function simple(g, tool, edge, w) {
    var M = "url(#metal)";
    if (tool === "stick") {
      sv("path", { d: "M-109 -6.5 L109 -1.8 L109 1.8 L-109 6.5 Z", fill: M, stroke: edge, "stroke-width": w, "stroke-linejoin": "round" }, g);
    } else if (tool === "scissors") {
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -84, cy: 18 * k, r: 16, fill: "none", stroke: edge, "stroke-width": 9 + w }, g);
        sv("path", { d: "M-70 " + 12 * k + " L-12 " + 3 * k, stroke: edge, "stroke-width": 10 + w, "stroke-linecap": "round" }, g);
      });
      sv("path", { d: "M-14 -7 L101 -2 L101 2 L-14 7 Z", fill: edge, stroke: edge, "stroke-width": w + 1, "stroke-linejoin": "round" }, g);
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -84, cy: 18 * k, r: 16, fill: "none", stroke: M, "stroke-width": 8 }, g);
        sv("path", { d: "M-70 " + 12 * k + " L-12 " + 3 * k, stroke: M, "stroke-width": 9, "stroke-linecap": "round" }, g);
      });
      sv("path", { d: "M-14 -6 L100 -1.4 L100 1.4 L-14 6 Z", fill: M }, g);
    } else if (tool === "scissors_large") {                       // sponge forceps: big rings, long rounded tip
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -118, cy: 28 * k, r: 24, fill: "none", stroke: edge, "stroke-width": 12 + w }, g);
        sv("circle", { cx: -118, cy: 28 * k, r: 24, fill: "none", stroke: M, "stroke-width": 10 }, g);
      });
      sv("path", { d: "M-96 -16 L-18 -5 L130 -9 Q155 0 130 9 L-18 5 L-96 16 Z", fill: M, stroke: edge, "stroke-width": w, "stroke-linejoin": "round" }, g);
    } else if (tool === "scissors_small") {                       // rings close together at the end
      [-1, 1].forEach(function (k) {
        sv("circle", { cx: -66, cy: 9 * k, r: 11, fill: "none", stroke: edge, "stroke-width": 7 + w }, g);
        sv("circle", { cx: -66, cy: 9 * k, r: 11, fill: "none", stroke: M, "stroke-width": 6 }, g);
      });
      sv("path", { d: "M-55 -5 L-8 -2 L70 -.8 L70 .8 L-8 2 L-55 5 Z", fill: M, stroke: edge, "stroke-width": w }, g);
    } else if (tool === "tweezers") {
      sv("path", { d: "M-95 -5 L95 -.7 L95 .7 L-95 5 Z", fill: M, stroke: edge, "stroke-width": w, "stroke-linejoin": "round" }, g);
      sv("path", { d: "M-95 0 L95 0", stroke: "#5d6d72", "stroke-width": "1" }, g);
    } else {                                                      // round box
      sv("circle", { cx: 0, cy: 0, r: 40, fill: "url(#boxpat)", stroke: edge, "stroke-width": 3 + w }, g);
      sv("circle", { cx: 0, cy: 0, r: 40, fill: "none", stroke: "#e8f6f6", "stroke-width": 2, opacity: 0.6 }, g);
    }
  }
  // one tool at the origin: its measured outline if there is one
  function shape(g, tool, edge, w, poly) {
    if (poly && poly.length > 2) {
      sv("polygon", { points: poly.map(function (p) { return p[0] + "," + p[1]; }).join(" "), fill: FILL[tool] || "#ccc",
        stroke: edge, "stroke-width": 3 + w, "stroke-linejoin": "round" }, g);
    } else simple(g, tool, edge, w);
  }
  function drawSketch(card, sil, crop, dark, image) {
    var svg = $("sketch"), key = JSON.stringify([card ? card.sketch : null, card ? card.background : "", crop, !!sil && Object.keys(sil)]);
    if (key === sketchKey) return;
    sketchKey = key;
    svg.textContent = "";
    var c = crop || [55, 36, 798, 439];
    svg.setAttribute("viewBox", [c[0] - 14, c[1] - 14, c[2] - c[0] + 28, c[3] - c[1] + 28].join(" "));
    defs(svg);
    sv("rect", { x: 0, y: 0, width: image ? image[0] : 853, height: image ? image[1] : 480, fill: dark ? "#1b1f22" : "#3e5862" }, svg);          // the table, as the camera sees it
    sv("rect", { x: c[0], y: c[1], width: c[2] - c[0], height: c[3] - c[1], rx: 10, fill: dark ? "#23282b" : "#47636e",
      stroke: "#9fb4ba", "stroke-width": 2, "stroke-dasharray": "10 8" }, svg);                         // the crop = the training picture
    if (!card) return;
    if (!card.sketch || !card.sketch.length) {
      var t = sv("text", { x: (c[0] + c[2]) / 2, y: (c[1] + c[3]) / 2, "text-anchor": "middle", "font-size": 46, "font-weight": 800, fill: "#9fb4ba" }, svg);
      t.textContent = dark ? "empty dark sheet" : "nothing on the tray";
      return;
    }
    var multi = card.sketch.some(function (t) { return t.layer > 0; });
    card.sketch.slice().sort(function (a, b) { return a.layer - b.layer; }).forEach(function (t) {
      var top = t.layer > 0;
      var g = sv("g", { transform: "translate(" + t.u + " " + t.v + ") rotate(" + (-t.angle) + ")" }, svg);
      if (top) g.setAttribute("filter", "url(#lift)");
      var poly = sil && sil[t.tool];
      if (top) shape(sv("g", {}, g), t.tool, "#ffffff", 7, poly);  // white outline under the top tool
      shape(g, t.tool, "#1b2a30", 1.5, poly);
      var up = sv("g", { transform: "translate(" + t.u + " " + t.v + ")" }, svg);     // upright labels
      if (t.face) {
        sv("circle", { r: 15, fill: "#ffa23a" }, up);
        sv("text", { "text-anchor": "middle", y: 7, "font-size": 20, "font-weight": 800, fill: "#1a1000" }, up).textContent = t.face;
      }
      if (multi) {
        var b = sv("g", { transform: "translate(0 " + (t.face ? -26 : -2) + ")" }, up);
        sv("circle", { r: 12, fill: "#0f1a1d", stroke: "#fff", "stroke-width": 2 }, b);
        sv("text", { "text-anchor": "middle", y: 5.5, "font-size": 16, "font-weight": 800, fill: "#fff" }, b).textContent = t.layer + 1;
      }
    });
  }

  // ---- the card: the plain-words list, the chips, the notes
  function cardExtras(c, run) {
    var ul = $("cardLines"), chips = $("cardChips"), notes = $("cardNotes");
    ul.textContent = ""; chips.textContent = ""; notes.textContent = "";
    if (!c || !run) return;
    (c.lines || []).forEach(function (l) {
      var li = el("li"); li.appendChild(el("i", "", l.k)); li.appendChild(el("span", "", l.text)); ul.appendChild(li);
    });
    Object.keys(c.faces || {}).forEach(function (t) { chips.appendChild(el("span", "chip face", "face " + c.faces[t] + " UP")); });
    if (c.background === "dark") chips.appendChild(el("span", "chip dark", "DARK MATTE SHEET"));
    else if (c.tools.some(function (t) { return S.levels && S.levels[t] && S.levels[t].level && /low/.test(S.levels[t].level); }))
      chips.appendChild(el("span", "chip", "normal tray"));
    (c.notes || []).forEach(function (n) { notes.appendChild(el("li", "", n)); });
  }

  // ---- coverage panel
  var COLS = [["seen", "seen"], ["top", "on top"], ["under", "under"], ["alone", "alone"]];
  function bar(n, t) {
    var d = el("span", "m" + (t > 0 && n >= t ? " ok" : "")), i = el("i"), s = el("b", "", n + "/" + t);
    i.style.width = (t ? Math.min(100, 100 * n / t) : 100) + "%";
    d.appendChild(i); d.appendChild(s);
    return d;
  }
  function targetInput(key, label) {
    var inp = el("input");
    inp.type = "number"; inp.min = "0"; inp.max = "500"; inp.value = S.targets[key];
    inp.setAttribute("aria-label", "Target: " + label);
    inp.addEventListener("focus", function () { editing = true; });
    inp.addEventListener("blur", function () { editing = false; });
    inp.addEventListener("change", function () { post("/api/collect/target", { category: key, n: Number(inp.value) }); });
    return inp;
  }
  function coverage() {
    if (editing || !S.coverage) return;
    var cov = S.coverage, tb = $("covBody"), next = S.card ? S.card.tools : [];
    var head = $("covHead");
    head.textContent = "";
    head.appendChild(el("th", "", "Tool"));
    COLS.forEach(function (c) {
      var th = el("th", "", c[1] + " / ");
      th.appendChild(targetInput(c[0], c[1]));
      head.appendChild(th);
    });
    tb.textContent = "";
    var worst = null, wg = -1;
    cov.tools.forEach(function (t) {
      var g = Math.max(0, S.targets.seen - t.seen) + 2 * Math.max(0, S.targets.top - t.top) + 2 * Math.max(0, S.targets.under - t.under);
      if (g > wg) { wg = g; worst = t.key; }
    });
    cov.tools.forEach(function (t, i) {
      var tr = el("tr");
      tr.dataset.next = next.indexOf(t.key) >= 0 ? "1" : "0";
      tr.dataset.gap = t.key === worst && wg > 0 ? "1" : "0";
      var th = el("td", "tn", (i + 1) + " " + t.label);
      tr.appendChild(th);
      [[t.seen, S.targets.seen], [t.top, S.targets.top], [t.under, S.targets.under]].forEach(function (p) {
        var td = el("td"); td.appendChild(bar(p[0], p[1])); tr.appendChild(td);
      });
      var ta = el("td");
      ta.appendChild(bar(t.alone, S.targets.alone));
      tr.appendChild(ta);
      if (t.dark) tr.title = t.dark + " of its scenes on the dark sheet";
      tb.appendChild(tr);
    });
    var hm = $("hm");
    hm.textContent = "";
    hm.appendChild(el("div", "h", ""));
    cov.tools.forEach(function (t, i) { hm.appendChild(el("div", "h", i + 1)); });
    cov.pairs.forEach(function (row, i) {
      hm.appendChild(el("div", "h", i + 1));
      row.forEach(function (n, j) {
        var d = el("div", n === null ? "diag" : (n >= 3 ? "p3" : (n > 0 ? "p1" : "p0")), n === null ? "" : n);
        if (n !== null) d.title = cov.tools[i].label + " + " + cov.tools[j].label + ": overlapped " + n + "x";
        hm.appendChild(d);
      });
    });
    $("covFaces").textContent = "empty trays " + cov.empty + "/" + S.targets.empty;
    var ew = $("est"), e = S.estimate;
    ew.textContent = e ? "Still to do: about " + e.scenes + " scenes (" + e.pictures + " pictures), ~" + e.minutes + " min, about " +
      e.sessions + (e.sessions === 1 ? " session" : " sessions") : "Estimating what is left ...";
    var w = $("warns");
    w.textContent = "";
    (S.warnings || []).forEach(function (t) { w.appendChild(el("li", "", t)); });
    w.hidden = !w.children.length;
  }

  // ---- USB camera: drag the tray area on the live picture (picture pixels)
  var drag = null, box = null;
  function usbCrop(on) {
    var svg = $("cropSvg");
    svg.toggleAttribute("hidden", !on);                         // (an <svg> has no .hidden property)
    $("cropBox").hidden = !on;
    if (!on) { box = null; return; }
    var im = S.usb && S.usb.image ? S.usb.image : [640, 480];
    svg.setAttribute("viewBox", "0 0 " + im[0] + " " + im[1]);
    svg.textContent = "";
    if (box) {
      var r = sv("rect", { x: box[0], y: box[1], width: box[2] - box[0], height: box[3] - box[1], fill: "rgba(255,162,58,.18)",
        stroke: "#ffa23a", "stroke-width": 3, "stroke-dasharray": "10 6" }, svg);
      r.setAttribute("vector-effect", "non-scaling-stroke");
    }
    var ok = box && box[2] - box[0] >= 120 && box[3] - box[1] >= 90;
    $("btnCropSave").disabled = !ok;
    $("cropInfo").textContent = box ? (ok ? "x " + box[0] + "…" + box[2] + ", y " + box[1] + "…" + box[3] + "  (" + (box[2] - box[0]) +
      " × " + (box[3] - box[1]) + " px)" : "too small: drag a bigger rectangle") : "no rectangle yet";
  }
  function svgPoint(e) {
    var svg = $("cropSvg"), p = svg.createSVGPoint();
    p.x = e.clientX; p.y = e.clientY;
    var q = p.matrixTransform(svg.getScreenCTM().inverse());
    var im = S.usb && S.usb.image ? S.usb.image : [640, 480];
    return [Math.max(0, Math.min(im[0], Math.round(q.x))), Math.max(0, Math.min(im[1], Math.round(q.y)))];
  }
  $("cropSvg").addEventListener("pointerdown", function (e) { drag = svgPoint(e); box = [drag[0], drag[1], drag[0], drag[1]]; this.setPointerCapture(e.pointerId); usbCrop(true); });
  $("cropSvg").addEventListener("pointermove", function (e) {
    if (!drag) return;
    var p = svgPoint(e);
    box = [Math.min(drag[0], p[0]), Math.min(drag[1], p[1]), Math.max(drag[0], p[0]), Math.max(drag[1], p[1])];
    usbCrop(true);
  });
  $("cropSvg").addEventListener("pointerup", function () { drag = null; });
  $("btnCropSave").addEventListener("click", function () { if (box) post("/api/collect/crop", { x0: box[0], y0: box[1], x1: box[2], y1: box[3] }); });
  $("btnRedoCrop").addEventListener("click", function () {
    if (window.confirm("Draw the tray area again? The step-0 sizes were measured with the old one.")) post("/api/collect/redo_crop");
  });

  function cats() {
    if (editing) return;
    var ul = $("cats"), next = S.card ? S.card.category : null;
    ul.textContent = "";
    S.categories.forEach(function (c) {
      var li = el("li", "cat");
      li.dataset.done = c.n >= c.target && c.target > 0 ? "1" : "0";
      li.dataset.next = c.key === next ? "1" : "0";
      li.appendChild(el("span", "cat-l", c.label));
      var bar2 = el("span", "cat-bar"), fill = el("i");
      fill.style.width = (c.target ? Math.min(100, 100 * c.n / c.target) : 100) + "%";
      bar2.appendChild(fill);
      li.appendChild(bar2);
      var n = el("span", "cat-n", c.n + " / ");
      if (c.fixed && c.key === "alone") n.appendChild(document.createTextNode(c.target));
      else {
        var inp = el("input");
        inp.type = "number"; inp.min = "0"; inp.max = "500"; inp.value = c.target;
        inp.setAttribute("aria-label", "Target for " + c.label);
        inp.addEventListener("focus", function () { editing = true; });
        inp.addEventListener("blur", function () { editing = false; });
        inp.addEventListener("change", function () { post("/api/collect/target", { category: c.key, n: Number(inp.value) }); });
        n.appendChild(inp);
      }
      li.appendChild(n);
      ul.appendChild(li);
    });
  }

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
    var st = S.state, run = st !== "stopped";
    $("status").dataset.s = st === "ready" ? "ready" : (st === "shooting" || st === "locate" ? "shooting" : st);
    var nc = S.not_clean;
    $("statusWord").textContent = nc && st === "stopped" ? "Picture not clean"
      : (st === "stopped" && !S.robot.ready ? "Robot not ready" : (WORD[st] || st));
    $("bad").hidden = !nc;
    $("cam").classList.toggle("is-bad", !!nc);
    if (nc) $("badWhy").textContent = "Found: " + nc.reason + (nc.shot ? " (picture " + nc.shot + " of the scene)" : " (the first look)");
    $("sameT").textContent = S.same_why === "eyes" ? "This looks like the last scene (Eyes sees the tools in the same places)."
      : "This looks like the last scene (the picture is almost the same).";
    $("ctot").textContent = S.scenes + (S.scenes === 1 ? " scene · " : " scenes · ") + S.pictures + " pictures" +
      (S.clean_pct !== null ? " · " + S.clean_pct + "% clean" : "");

    var img = $("camImg"), url = S.picture;
    var showSketch = !!S.card && (st === "ready" || st === "paused" || st === "scene_countdown" || st === "same");
    var cf = S.confirm;
    if (st === "confirm0" && cf) url = cf.url;                  // step 0: the picture with the found outline
    $("cam").classList.toggle("is-sketch", showSketch);
    $("sketch").toggleAttribute("hidden", !showSketch);       // (an <svg> has no .hidden property)
    if (showSketch) drawSketch(S.card, S.silhouettes, S.frame ? S.frame.crop : null, S.card && S.card.background === "dark", S.frame ? S.frame.image : null);
    usbCrop(st === "need_crop");
    $("usbLink").hidden = !S.usb;
    $("estop").hidden = !!S.usb;                               // no robot with the USB camera
    $("btnRedoCrop").hidden = !S.usb || st === "need_crop" || st === "shooting" || st === "scene_countdown";
    if (S.usb) document.querySelector(".inset figcaption").textContent = "Live camera";
    $("empty").hidden = !!url || showSketch;
    if (url && img.dataset.url !== url) { img.dataset.url = url; img.src = url; }
    $("inset").hidden = !(showSketch && url);
    if (showSketch && url && $("insetImg").dataset.url !== url) { $("insetImg").dataset.url = url; $("insetImg").src = url; }

    var c = S.card, card = $("card");
    card.dataset.s = !c && run ? "done" : "";
    $("cardK").textContent = c ? "Next scene · " + c.label : (run ? "All targets reached" : "Next scene");
    $("cardT").textContent = !run ? (S.busy_elsewhere ? "Main screen is watching" : (S.scenes ? "Press Start to continue" : "Press Start"))
      : (c ? c.title : (st === "need_crop" ? "Draw the tray area" : (st === "locate" || st === "countdown" ? "Looking ..." : "Raise a target or press STOP")));
    $("cardK").textContent = run && c ? "Next scene · " + c.label : (run ? (st === "need_crop" || st === "locate" || st === "countdown" ? "Starting" : "All targets reached") : "Collect data");
    $("btnReady").hidden = !run;
    cardExtras(c, run);
    var s0 = S.step0;
    $("step0").hidden = !(run && s0 && !s0.complete);
    if (s0) $("step0T").textContent = "Step 0: every tool alone, measured (" + s0.done + " of " + s0.total + " done). Then the real cards.";
    $("confirm0").hidden = !(st === "confirm0" && cf);
    if (cf) {
      $("cf0T").textContent = cf.ok ? "Outline found: " + cf.length + " × " + cf.width + " px" : "Not found: " + cf.reason;
      $("cf0S").textContent = "Contrast on the " + (cf.bg === "dark" ? "dark sheet" : "tray") + ": " + (cf.level ? cf.level.replace("_", " ") : "?") +
        (cf.dE !== null && cf.dE !== undefined ? " (dE " + cf.dE + ")" : "") + (cf.glare > 0.08 ? " · shiny: glare" : "") +
        (cf.ok ? "" : " · keep = default size, dark sheet planned");
      $("confirm0").dataset.ok = cf.ok ? "1" : "0";
    }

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
    $("btnRedo0").hidden = !(S.step0 && S.step0.done > 0) || st === "shooting" || st === "scene_countdown";

    $("btnStart").hidden = run;
    $("btnStop").hidden = !run;
    $("btnStart").disabled = sending || !S.can_start;
    if (!$("notice").dataset.local) {
      $("notice").textContent = S.message || (!run && S.busy_elsewhere ? "The main screen is watching: press STOP there first." : "");
      $("notice").classList.toggle("is-ok", /^Saved/.test(S.message || ""));
      $("notice").classList.toggle("is-bad", !!S.save_error || !!nc);
    }
    $("btnSkip").hidden = $("btnPause").hidden = !run;

    var cd = S.countdown;
    $("countdown").hidden = !cd || !!S.usb;                     // the USB camera has no "Hands out" countdown
    if (cd && !S.usb) {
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
    coverage();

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
  $("btn0Keep").addEventListener("click", function () { post("/api/collect/keep"); });
  $("btn0Retake").addEventListener("click", function () { post("/api/collect/discard"); });
  $("btnRedo0").addEventListener("click", function () {
    if (window.confirm("Measure every tool again? The old measurements are kept in a backup file.")) post("/api/collect/redo0");
  });
  $("btnCopy").addEventListener("click", function () {
    var t = $("sumCmd").textContent;
    if (navigator.clipboard) navigator.clipboard.writeText(t).then(function () { $("notice").textContent = "Copied."; });
  });
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });
  document.addEventListener("keydown", function (e) {
    if (e.code !== "Space" || editing || e.target.tagName === "INPUT" || e.target.tagName === "BUTTON") return;
    if ($("app").dataset.mode === "overlap") return;           // Overlap mode has its own keys (overlap.js)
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
