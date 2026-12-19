/* The control page. Polls /api/control/state; the picture is a Motion-JPEG stream.
   Text from the API is put in with textContent only (never as HTML). */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var COLORS = ["#5aaaff", "#3fd28b", "#ffa23a", "#ff7ad9", "#c9a0ff", "#ffe14d", "#58e0e0", "#ff7a5a"];
  var NS = "http://www.w3.org/2000/svg";
  var open = null, S = null;

  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; }
  function colorOf(name) { var h = 0; for (var i = 0; i < name.length; i++) h = (h * 31 + name.charCodeAt(i)) >>> 0; return COLORS[h % COLORS.length]; }
  function okWord(c) { return c.ok === null || c.ok === undefined ? "unknown" : (c.ok ? (c.warn ? "warn" : "yes") : "no"); }

  function drawChips(chips) {
    var bar = $("bar"), links = bar.querySelector(".links");
    chips.forEach(function (c) {
      var b = bar.querySelector('[data-key="' + c.key + '"]');
      if (!b) {
        b = el("button", "chip"); b.type = "button"; b.dataset.key = c.key;
        b.appendChild(el("span", "dot")); var box = el("span", "box");
        box.appendChild(el("span", "t")); box.appendChild(el("span", "v")); box.appendChild(el("span", "s")); b.appendChild(box);
        b.addEventListener("click", function () { open = open === c.key ? null : c.key; drawDetail(); markOpen(); });
        bar.insertBefore(b, links);
      }
      b.dataset.ok = okWord(c);
      b.querySelector(".t").textContent = c.title;
      b.querySelector(".v").textContent = c.text;
      b.querySelector(".s").textContent = c.sub || "";
      b.title = c.detail || "";
    });
    markOpen();
  }
  function markOpen() {
    var bs = $("bar").querySelectorAll(".chip");
    for (var i = 0; i < bs.length; i++) bs[i].setAttribute("aria-expanded", String(bs[i].dataset.key === open));
  }
  function drawDetail() {
    var box = $("detail");
    var c = S && S.chips.filter(function (x) { return x.key === open; })[0];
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

  function drawOverlay(det, frame) {
    var svg = $("over");
    var w = det.width || frame.width || 640, h = det.height || frame.height || 480;
    svg.setAttribute("viewBox", "0 0 " + w + " " + h);
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (det.crop && det.crop.length === 4) {             // the area the model looks at (the training crop)
      var r = document.createElementNS(NS, "rect");
      r.setAttribute("x", det.crop[0]); r.setAttribute("y", det.crop[1]);
      r.setAttribute("width", det.crop[2] - det.crop[0]); r.setAttribute("height", det.crop[3] - det.crop[1]);
      r.setAttribute("class", "croparea");
      svg.appendChild(r);
    }
    det.detections.forEach(function (d) {
      var col = colorOf(d["class"]);
      if (d.polygon && d.polygon.length > 2) {
        var p = document.createElementNS(NS, "polygon");
        p.setAttribute("points", d.polygon.map(function (q) { return q[0] + "," + q[1]; }).join(" "));
        p.setAttribute("class", "poly"); p.setAttribute("stroke", col); p.setAttribute("fill", col);
        svg.appendChild(p);
      }
      var t = document.createElementNS(NS, "text");
      t.setAttribute("x", Math.max(2, d.box[0])); t.setAttribute("y", Math.max(18, d.box[1] - 6));
      t.setAttribute("class", "lab"); t.setAttribute("fill", col);
      t.textContent = d["class"] + " " + d.score.toFixed(2);
      svg.appendChild(t);
    });
  }
  function drawTools(det) {
    var ul = $("tools"); ul.textContent = "";
    det.detections.forEach(function (d) {
      var li = el("li"); var sw = el("span", "sw"); sw.style.background = colorOf(d["class"]);
      li.appendChild(sw); li.appendChild(el("span", null, d["class"])); li.appendChild(el("span", "sc", d.score.toFixed(2)));
      ul.appendChild(li);
    });
    $("none").hidden = det.detections.length > 0;
  }

  function drawCounts(counts) {
    var body = $("counts").tBodies[0]; body.textContent = "";
    (counts || []).forEach(function (c) {
      var tr = el("tr"); if (c.n) tr.className = "has";
      var name = el("td"); var sw = el("span", "sw"); sw.style.background = colorOf(c["class"]);
      name.appendChild(sw); name.appendChild(document.createTextNode(c["class"]));
      tr.appendChild(name); tr.appendChild(el("td", "n", String(c.n)));
      body.appendChild(tr);
    });
  }

  function render(s) {
    S = s;
    drawChips(s.chips); drawDetail();
    var model = s.chips.filter(function (c) { return c.key === "model"; })[0];
    var warn = $("warn");
    if (model && model.detail && model.ok) { warn.hidden = false; warn.textContent = "Warning: " + model.detail; } else warn.hidden = true;
    var err = $("err"), msgs = [];
    if (model && !model.ok) msgs.push("No model: " + (model.detail || "not loaded") + " - the picture is live but nothing is detected.");
    if (s.detections.error) msgs.push(s.detections.error);
    var cam = s.chips.filter(function (c) { return c.key === "camera"; })[0];
    if (cam && !cam.ok) msgs.push("The camera is not streaming.");
    err.hidden = !msgs.length; err.textContent = msgs.join("  ");
    $("replay").hidden = !s.replay;
    drawOverlay(s.detections, s.frame); drawTools(s.detections); drawCounts(s.counts);
    var age = s.detections_age_s;
    $("cap").textContent = s.frame.seq ? "picture " + s.frame.width + "x" + s.frame.height + "   detections " +
      (age == null ? "-" : age.toFixed(1) + " s old") + (s.detections.ms ? "   model " + Math.round(s.detections.ms) + " ms" : "") : "Waiting for the camera";
    $("meta").textContent = s.detections.detections.length + " tool(s) in the last detection.";
  }

  function tick() {
    fetch("/api/control/state", { cache: "no-store" }).then(function (r) {
      if (r.status === 404) { throw new Error("This mode has no control page. Open /collect."); }
      if (!r.ok) throw new Error("server " + r.status);
      return r.json();
    }).then(function (s) { render(s); }).catch(function (e) {
      var err = $("err"); err.hidden = false; err.textContent = "Lost the dashboard: " + e.message;
    }).then(function () { setTimeout(tick, 500); });
  }
  tick();
})();
