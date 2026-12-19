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
    svg.classList.toggle("stale", !!ov.stale && !ov.cleared);
    var w = det.width || frame.width || 640, h = det.height || frame.height || 480;
    svg.setAttribute("viewBox", "0 0 " + w + " " + h);
    while (svg.firstChild) svg.removeChild(svg.firstChild);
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
    var msgs = [];
    if (model && !model.ok) msgs.push("No model: " + (model.detail || "not loaded") + " - the picture is live but nothing is detected.");
    if (model && model.models && model.models.error && !model.models.loading) msgs.push(model.models.error);
    if (s.detections.error) msgs.push(s.detections.error);
    if (cam && !cam.ok) msgs.push("The camera is not streaming.");
    $("err").hidden = !msgs.length; $("err").textContent = msgs.join("  ");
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
  buildRows();
  tick();
})();
