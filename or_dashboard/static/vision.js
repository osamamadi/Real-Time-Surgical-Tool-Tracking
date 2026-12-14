/* Live vision page: the video is an <img> on the MJPEG stream; this script polls /api/vision/state
   about twice a second for the status, counts, detections and the new log lines. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var video = $("video"), logEl = $("log"), logN = 0, streaming = false, failed = 0;

  function text(el, s) { if (el.textContent !== s) el.textContent = s; }

  function setChip(state, word) { $("chip").dataset.s = state; text($("chip"), word); }

  function row(cells) {
    var tr = document.createElement("tr");
    cells.forEach(function (c) { var td = document.createElement("td"); td.textContent = c; tr.appendChild(td); });
    return tr;
  }

  // ---- confidence sliders: one "All tools" + one per tool. The page tells the dashboard, the dashboard tells the
  // agent with its answer to the next picture. ----
  var slider = $("conf"), allDragging = false, allTouched = 0, allTimer = null;
  var toolRows = {};                                  // tool name -> {input, out, small, touched, dragging, timer}
  var classKey = "";

  function f2(v) { return v.toFixed(2); }

  function sendConf(v, cls) {
    var body = { conf: v }; if (cls) body["class"] = cls;
    fetch("/api/vision/conf", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) })
      .then(function (r) { return r.json(); })
      .then(function (j) {
        $("confHint").className = "note" + (j.ok ? "" : " bad");
        text($("confHint"), j.ok ? 'Each tool has its own slider. Moving "All tools" sets them all to the same value.'
                                 : "Not changed: " + j.error);
      })
      .catch(function () { $("confHint").className = "note bad"; text($("confHint"), "Not changed: dashboard not reachable."); });
  }

  function hook(input, onValue) {                    // throttled while dragging, immediate when released / pressed by keys
    var st = { dragging: false, touched: 0, timer: null };
    input.addEventListener("input", function () {
      st.dragging = true; st.touched = Date.now(); onValue(parseFloat(input.value), false);
      if (!st.timer) st.timer = setTimeout(function () { st.timer = null; sendNow(); }, 150);
    });
    input.addEventListener("change", function () {
      st.dragging = false; st.touched = Date.now(); clearTimeout(st.timer); st.timer = null; sendNow();
    });
    function sendNow() { onValue(parseFloat(input.value), true); }
    return st;
  }

  var allState = hook(slider, function (v, send) {
    text($("confVal"), f2(v));
    Object.keys(toolRows).forEach(function (n) { var r = toolRows[n]; r.input.value = v; text(r.out, f2(v)); r.st.touched = Date.now(); });
    if (send) sendConf(v, null);
  });
  Array.prototype.forEach.call(document.querySelectorAll(".presets button"), function (b) {
    b.addEventListener("click", function () {
      var v = parseFloat(b.dataset.v); slider.value = v; allState.touched = Date.now();
      text($("confVal"), f2(v));
      Object.keys(toolRows).forEach(function (n) { var r = toolRows[n]; r.input.value = v; text(r.out, f2(v)); r.st.touched = Date.now(); });
      sendConf(v, null);
    });
  });

  function buildTools(classes) {                     // one slider per tool the model knows; built once
    var key = classes.map(function (c) { return c.name; }).join("|");
    if (key === classKey) return;
    classKey = key; toolRows = {}; var box = $("tools"); box.textContent = "";
    classes.forEach(function (c) {
      var row = document.createElement("div"); row.className = "row";
      var lab = document.createElement("label"), sw = document.createElement("span"), nm = document.createElement("span"), small = document.createElement("small");
      var out = document.createElement("output"), input = document.createElement("input");
      var id = "conf_" + c.id;
      sw.className = "swatch"; sw.style.background = c.color; lab.htmlFor = id;
      nm.textContent = c.name; lab.appendChild(sw); lab.appendChild(nm); lab.appendChild(small);
      input.type = "range"; input.id = id; input.min = "0.05"; input.max = "0.95"; input.step = "0.01"; input.value = slider.value;
      out.textContent = f2(parseFloat(slider.value));
      row.appendChild(lab); row.appendChild(out); row.appendChild(input); box.appendChild(row);
      var st = hook(input, function (v, send) { text(out, f2(v)); if (send) sendConf(v, c.name); });
      toolRows[c.name] = { input: input, out: out, small: small, st: st };
    });
  }

  function syncConf(s) {                             // follow the dashboard / agent unless the user is busy with that slider
    var info = s.info || {};
    if (info.classes && info.classes.length) buildTools(info.classes);
    var own = s.conf_cls || {}, thr = info.thresholds || {}, counts = s.counts || {};
    var vals = [];
    Object.keys(toolRows).forEach(function (n) {
      var r = toolRows[n];
      var v = own[n] !== undefined ? own[n] : (s.conf_set !== null && s.conf_set !== undefined ? s.conf_set : thr[n]);
      if (v !== undefined && v !== null) {
        vals.push(v);
        if (!r.st.dragging && Date.now() - r.st.touched > 2000 && Math.abs(parseFloat(r.input.value) - v) > 0.004) { r.input.value = v; text(r.out, f2(v)); }
      }
      text(r.small, (counts[n] || 0) + " shown");
    });
    if (!allState.dragging && Date.now() - allState.touched > 2000) {
      var same = vals.length > 0 && vals.every(function (v) { return Math.abs(v - vals[0]) < 0.004; });
      if (same) { if (Math.abs(parseFloat(slider.value) - vals[0]) > 0.004) slider.value = vals[0]; text($("confVal"), f2(vals[0])); }
      else if (vals.length) text($("confVal"), "mixed");
    }
    Array.prototype.forEach.call(document.querySelectorAll(".presets button"), function (b) {
      b.setAttribute("aria-pressed", vals.length && vals.every(function (v) { return Math.abs(parseFloat(b.dataset.v) - v) < 0.005; }) ? "true" : "false");
    });
  }

  function fmtDist(mm) { return (mm === null || mm === undefined) ? "-" : mm + " mm"; }

  function render(s) {
    var live = s.connected;
    if (s.has_frame && !streaming) {                 // open the stream once the first frame exists
      streaming = true;
      video.src = "/vision/stream.mjpg";
      video.hidden = false; $("empty").hidden = true;
    }
    document.querySelector(".video").classList.toggle("dim", !live);
    if (live) setChip("live", "Agent live");
    else if (s.has_frame) setChip("stale", "Agent stopped (" + Math.round(s.age || 0) + " s ago)");
    else setChip("off", "Agent not running");

    var info = s.info || {};
    text($("meta"), live && info.source ? info.source + " - " + (info.model || "") : "");

    var counts = s.counts || {}, names = Object.keys(counts).sort(), total = 0;
    var ul = $("counts"); ul.textContent = "";
    names.forEach(function (n) {
      total += counts[n];
      var li = document.createElement("li");
      var a = document.createElement("span"), b = document.createElement("span");
      a.textContent = n; b.textContent = counts[n]; li.appendChild(a); li.appendChild(b); ul.appendChild(li);
    });
    text($("total"), String(total));

    var dets = s.detections || [], body = $("det"); body.textContent = "";
    dets.forEach(function (d) { body.appendChild(row([d.class_name, d.conf.toFixed(2), fmtDist(d.depth_mm)])); });
    $("detTable").hidden = !dets.length; $("detNone").hidden = dets.length > 0 || !s.has_frame;

    syncConf(s);
    var kv = [];
    if (info.frame !== undefined) kv.push(["Frame", info.frame]);
    if (info.fps !== undefined) kv.push(["Speed", info.fps + " frames/s"]);
    if (info.latency_ms !== undefined) kv.push(["Model time", info.latency_ms + " ms"]);
    if (s.ingest_fps !== undefined && live) kv.push(["On this page", s.ingest_fps + " frames/s"]);
    if (s.delay_ms !== null && s.delay_ms !== undefined && live) kv.push(["Delay camera to page", s.delay_ms + " ms"]);
    if (info.camera_fps !== undefined) kv.push(["Camera", info.camera_fps + " fps (dropped " + info.dropped + ")"]);
    if (info.size) kv.push(["Picture", info.size[0] + " x " + info.size[1]]);
    if (info.image_name) kv.push(["Image", info.image_name]);
    if (info.depth !== undefined) kv.push(["Depth", info.depth ? "yes (distance per tool)" : "no (no depth camera)"]);
    if (s.age !== null && s.age !== undefined) kv.push(["Last frame", s.age.toFixed(1) + " s ago"]);
    var dl = $("kv"); dl.textContent = "";
    kv.forEach(function (p) {
      var dt = document.createElement("dt"), dd = document.createElement("dd");
      dt.textContent = p[0]; dd.textContent = p[1]; dl.appendChild(dt); dl.appendChild(dd);
    });

    if (s.log && s.log.length) {
      var atEnd = logEl.scrollTop + logEl.clientHeight >= logEl.scrollHeight - 20;
      logEl.textContent += s.log.join("\n") + "\n";
      if (logEl.textContent.length > 60000) logEl.textContent = logEl.textContent.slice(-40000);
      if (atEnd) logEl.scrollTop = logEl.scrollHeight;
    }
    logN = s.log_n;
  }

  function poll() {
    fetch("/api/vision/state?after=" + logN, { cache: "no-store" })
      .then(function (r) { return r.json(); })
      .then(function (s) { failed = 0; render(s); })
      .catch(function () {
        if (++failed > 2) setChip("off", "Dashboard not reachable");
      })
      .then(function () { setTimeout(poll, 500); });
  }
  poll();
}());
