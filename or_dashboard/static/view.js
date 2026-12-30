/* What Manual (control.js) and Auto (auto.js) both show: the live picture, the drawing on it, the status items and the banners.
   Loaded before the page's own script. It only reads (GET): nothing in this file can move the arm. Text goes in with textContent only.

   View.live(img, recon)              start the live picture: never black, reconnects for ever; recon = the "reconnecting" label
   View.draw(svg, state, reachKey, top)   the whole overlay from /api/control/state; top(svg) draws the page's own things last (not while the arm moves)
   View.target(svg, plan, left)       a plan on the picture; left = seconds for the countdown badge, null = no badge
   View.loadReach(key, done)          fetch the red "cannot reach" shading of a new view
   View.status(chips, open)  View.detail(box, chip)  View.notes(state)  View.banner(box, text)
   View.TOOLS  View.colorOf(name)  View.el(tag, cls, text)  View.shape(svg, tag, attrs, cls) */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var NS = "http://www.w3.org/2000/svg";
  var TOOLS = ["stick", "scissors", "round box", "scissors_large", "scissors_small", "tweezers"];
  var COLORS = { "stick": "#4f9dff", "scissors": "#3fd28b", "round box": "#19c6c0", "scissors_large": "#ff6fcf",
                 "scissors_small": "#ff9a2e", "tweezers": "#ffe14d" };
  var GREY = "#8ea6a8";

  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; }
  function colorOf(name) { return COLORS[name] || GREY; }
  function okWord(c) { return c.ok === null || c.ok === undefined ? "unknown" : (c.ok ? (c.warn ? "warn" : "yes") : "no"); }
  function chipOf(chips, key) { return chips.filter(function (c) { return c.key === key; })[0]; }

  /* ---------- status items ---------- */
  function status(chips, open) {
    ["robot", "camera", "model"].forEach(function (k) {
      var c = chipOf(chips, k), b = $("st-" + k);
      if (!c) return;
      b.dataset.ok = okWord(c);
      b.querySelector(".v").textContent = c.text;
      b.title = c.detail || "";
      if (k === "camera") b.querySelector(".dev").hidden = !c.dev;
      if (k === "model" && c.models && c.models.loading) { b.dataset.ok = "unknown"; b.querySelector(".v").textContent = "loading " + c.models.loading + " ..."; }
    });
    ["robot", "camera"].forEach(function (k) { $("st-" + k).setAttribute("aria-expanded", String(open === k)); });
  }
  function detail(box, c) {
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

  /* ---------- banners and the notes on the picture ---------- */
  function banner(box, text) { box.hidden = !text; if (text) box.textContent = text; }
  function notes(s) {
    var model = chipOf(s.chips, "model"), cam = chipOf(s.chips, "camera");
    banner($("warn"), model && model.detail && model.ok ? "Warning: " + model.detail : "");
    var msgs = [];
    if (model && !model.ok) msgs.push("No model: " + (model.detail || "not loaded") + " - the picture is live but nothing is detected.");
    if (model && model.models && model.models.error && !model.models.loading) msgs.push(model.models.error);
    if (s.detections.error) msgs.push(s.detections.error);
    if (cam && !cam.ok) msgs.push("The camera is not streaming.");
    var view = s.view || {};
    $("moving").hidden = !view.moving;
    document.querySelector("figure.live").classList.toggle("is-moving", !!view.moving);
    var note = !s.frame.seq ? "Waiting for the camera" : (view.moving ? "" : view.warning || "");
    $("viewwarn").hidden = !note; $("viewwarn").textContent = note;
    $("err").hidden = !msgs.length; $("err").textContent = msgs.join("  ");
  }

  /* ---------- picture overlay: reach shading (light), detection masks, the target with its jaw line and countdown. Nothing else. ---------- */
  function shape(svg, tag, attrs, cls) {
    var e = document.createElementNS(NS, tag);
    Object.keys(attrs).forEach(function (k) { e.setAttribute(k, attrs[k]); });
    if (cls) e.setAttribute("class", cls);
    svg.appendChild(e);
    return e;
  }
  function draw(svg, s, reachKey, top) {
    var det = s.detections, frame = s.frame, ov = s.overlay || {}, view = s.view || {};
    svg.classList.toggle("late", !!ov.stale && !ov.cleared);   // not "stale": live.css has a global .stale badge (light, centred) that made this layer a white box
    var w = det.width || frame.width || 640, h = det.height || frame.height || 480;
    svg.setAttribute("viewBox", "0 0 " + w + " " + h);
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (view.moving) return;                             // the picture moves: no boxes, no shading, no target
    drawReach(svg, reachKey);
    if (!ov.cleared) {
      det.detections.forEach(function (d) {
        if (!d.polygon || d.polygon.length <= 2) return;
        var col = colorOf(d["class"]);
        shape(svg, "polygon", { points: d.polygon.map(function (q) { return q[0] + "," + q[1]; }).join(" "), stroke: col, fill: col }, "poly");
      });
    }
    var first = s.take_first;                       // the highest tool: take it first
    if (first && !ov.cleared) {
      var x = first.at[0], y = first.at[1];
      shape(svg, "circle", { cx: x, cy: y, r: 13 }, "firstdot");
      shape(svg, "text", { x: x, y: y + 6 }, "firstnum").textContent = "1";
      shape(svg, "text", { x: x, y: y + 30 }, "firstlab").textContent = "take first" + (first.level ? " (about level)" : " - " + first.height_mm + " mm high");
    }
    if (top) top(svg);
  }
  var reach = { key: "", red: "", strip: null, loading: false };
  function loadReach(key, done) {                             // what the arm cannot reach, in THIS view (new key = new view)
    if (reach.loading || key === reach.key) return;
    reach.loading = true;
    fetch("/api/arm/reach", { cache: "no-store" }).then(function (r) { return r.json(); }).then(function (r) {
      reach.key = r.available ? r.key : key;
      reach.red = r.available ? r.red.map(function (q) { return "M" + q[0] + " " + q[1] + "H" + q[2] + "V" + q[3] + "H" + q[0] + "Z"; }).join("") : "";
      reach.strip = r.available ? r.no_depth : null;
    }).catch(function () { reach.key = key; reach.red = ""; reach.strip = null; }).then(function () { reach.loading = false; done(); });
  }
  function drawReach(svg, key) {
    if (!key || key !== reach.key) return;
    var n = reach.strip;
    if (n) shape(svg, "rect", { x: n[0], y: n[1], width: n[2] - n[0], height: n[3] - n[1] }, "nodepth");
    if (reach.red) shape(svg, "path", { d: reach.red }, "reach");
  }
  function target(svg, p, left) {
    drawPlan(svg, p.draw);
    var u = p.pixel[0], v = p.pixel[1];
    shape(svg, "circle", { cx: u, cy: v, r: 9 }, "target");
    [[-15, 0, -5, 0], [5, 0, 15, 0], [0, -15, 0, -5], [0, 5, 0, 15]].forEach(function (d) {
      shape(svg, "line", { x1: u + d[0], y1: v + d[1], x2: u + d[2], y2: v + d[3] }, "target");
    });
    if (left === null) return;         // the countdown sits beside the target, so fingertips and contacts stay visible
    var x = u > 580 ? u - 34 : u + 34, y = v < 50 ? v + 34 : v - 34;
    shape(svg, "circle", { cx: x, cy: y, r: 17 }, "badge");
    shape(svg, "text", { x: x, y: y + 8 }, "count").textContent = String(Math.max(1, Math.ceil(left)));
  }
  function line(svg, l, cls) { shape(svg, "line", { x1: l[0][0], y1: l[0][1], x2: l[1][0], y2: l[1][1] }, cls); }
  function drawPlan(svg, d) {                              // one layer for every tool: what the server says the robot will really do
    if (!d) return;
    (d.pads_desired || []).forEach(function (q) { shape(svg, "polygon", { points: q.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "pad want"); });
    if (d.tweezers) {                                          // joined end (square), tips (triangle), suggested grasp (cross)
      var tw = d.tweezers;
      if (tw.joined) shape(svg, "rect", { x: tw.joined[0] - 5, y: tw.joined[1] - 5, width: 10, height: 10 }, "twjoin");
      if (tw.tip) shape(svg, "polygon", { points: (tw.tip[0] - 6) + "," + (tw.tip[1] + 5) + " " + (tw.tip[0] + 6) + "," + (tw.tip[1] + 5) + " " + tw.tip[0] + "," + (tw.tip[1] - 7) }, "twtip");
      if (tw.grasp) shape(svg, "circle", { cx: tw.grasp[0], cy: tw.grasp[1], r: 4 }, "twgrasp");
    }
    if (d.held) shape(svg, "polygon", { points: d.held.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "held");
    (d.pads || []).forEach(function (q) { shape(svg, "polygon", { points: q.map(function (c) { return c[0] + "," + c[1]; }).join(" ") }, "pad"); });
    if (d.axis) line(svg, d.axis, "axis");
    if (d.jaw) line(svg, d.jaw, "jawline" + (d.jaw_warn ? " warn" : ""));
    (d.contacts || []).forEach(function (c) { shape(svg, "circle", { cx: c[0], cy: c[1], r: 3 }, "contact"); });
    if (d.turn) shape(svg, "text", { x: Math.min(d.at[0] + 16, 470), y: Math.min(d.at[1] + 30, 470) }, "turnlab").textContent = d.turn;
    if (d.dest) {                                          // where it will be put down, and how it will lie there
      line(svg, [d.at, d.dest], "destpath");
      if (d.dest_axis) line(svg, d.dest_axis, "destaxis");
      shape(svg, "circle", { cx: d.dest[0], cy: d.dest[1], r: 12 }, "destmark");
    }
  }

  /* ---------- the live picture: never black ----------
     The <img> starts on /control/frame.jpg (set in the HTML), so a refresh shows the newest picture at once. The
     Motion-JPEG stream is read here with fetch(), one whole JPEG at a time; every frame is decoded off-screen
     (a hidden Image) and only then swapped in, so the visible picture is never empty or half-drawn. If no frame
     arrives for STALL_MS, or the stream ends or fails, the last picture stays and the stream is reopened (new ?t=)
     every RETRY_MS, for ever. A hidden tab closes its stream and reopens it when it is shown again. */
  var STALL_MS = 2000, RETRY_MS = 2000;
  function live(vid, recon) {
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
    setInterval(function () {                                   // watchdog: no new frame for STALL_MS -> reconnect
      if (document.hidden) return;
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
  }

  window.View = { TOOLS: TOOLS, colorOf: colorOf, el: el, shape: shape, status: status, detail: detail, banner: banner, notes: notes,
                  draw: draw, target: target, loadReach: loadReach, live: live };
})();
