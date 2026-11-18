/* Live screen: the tray seen from above, drawn ONLY from the tools' real robot coordinates (x, y, angle, shape,
   in millimetres, from the last look). Robot +y up; the robot base is marked by an arrow at the edge.
   Each tool: its planned removal number; the next one gets a big arrow and its name.
   The same marks are drawn on the camera picture when a calibration exists and the arm is at the camera pose. */
(function () {
  "use strict";
  var NS = "http://www.w3.org/2000/svg";
  var STATE = {   // colour + line, so no state depends on colour alone
    next:    { c: "var(--blue)",   w: 7, dash: "",        fill: "rgba(90,170,255,.16)" },
    waiting: { c: "var(--ink)",    w: 3, dash: "",        fill: "rgba(235,243,242,.04)" },
    removed: { c: "var(--green)",  w: 3, dash: "3 9",     fill: "none", faded: true },
    unsure:  { c: "var(--orange)", w: 4, dash: "14 7",    fill: "rgba(255,162,58,.10)" },
    lost:    { c: "var(--red)",    w: 4, dash: "2 6 10 6", fill: "none" }
  };

  function el(name, attrs, parent) {
    var e = document.createElementNS(NS, name);
    for (var k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function text(parent, x, y, str, attrs) {
    var t = el("text", Object.assign({ x: x, y: y, "text-anchor": "middle" }, attrs || {}), parent);
    t.textContent = str;
    return t;
  }

  function view(tray) {
    var k = (((tray.rotate || 0) / 90) | 0) % 4;
    function rot(mx, my) { for (var i = 0; i < k; i++) { var t = mx; mx = -my; my = t; } return [mx, my]; }
    var odd = k % 2 === 1;
    return {
      W: odd ? tray.h : tray.w, H: odd ? tray.w : tray.h,
      pt: function (x, y) { var r = rot(x - tray.cx, y - tray.cy); return [r[0], -r[1]]; },
      ang: function (a) { return -(a + 90 * k); }
    };
  }

  function size(t) {
    if (t.kind === "round") return [t.diameter, t.diameter];
    if (t.kind === "unknown") return [56, 56];
    return [t.length, Math.max(t.width, t.ring || 0, 10)];
  }

  function shape(g, t, st) {
    var s = size(t), L = s[0], B = s[1];
    var a = t.angle === null || t.angle === undefined ? 0 : t.angle;
    var body = el("g", { transform: "rotate(" + a.toFixed(1) + ")" }, g);
    var attrs = { stroke: st.c, "stroke-width": st.w, fill: st.fill, "stroke-linecap": "round",
                  "stroke-linejoin": "round", "vector-effect": "non-scaling-stroke" };
    if (st.dash) attrs["stroke-dasharray"] = st.dash;
    if (t.kind === "round" || t.kind === "unknown") el("circle", Object.assign({ r: L / 2 }, attrs), body);
    else el("rect", Object.assign({ x: -L / 2, y: -B / 2, width: L, height: B, rx: Math.min(B / 2, 10) }, attrs), body);
    return Math.max(L, B) / 2;
  }

  function badge(svg, x, y, r, t, st) {
    var g = el("g", { transform: "translate(" + x.toFixed(1) + " " + y.toFixed(1) + ")" }, svg);
    if (t.state === "removed") {
      el("circle", { r: r, fill: "var(--ground)", stroke: st.c, "stroke-width": 3, "vector-effect": "non-scaling-stroke" }, g);
      el("path", { d: "M" + (-r * .45) + " 0l" + (r * .3) + " " + (r * .32) + "l" + (r * .6) + " " + (-r * .64),
                   fill: "none", stroke: st.c, "stroke-width": 5, "stroke-linecap": "round", "vector-effect": "non-scaling-stroke" }, g);
      return;
    }
    var next = t.state === "next";
    el("circle", { r: r, fill: next ? "var(--blue)" : "var(--ground)", stroke: st.c, "stroke-width": next ? 0 : 3,
                   "vector-effect": "non-scaling-stroke" }, g);
    if (t.order) text(g, 0, r * 0.36, String(t.order), { "font-size": r * 1.05, "font-weight": 700,
                                                         fill: next ? "var(--ground)" : st.c });
    else text(g, 0, r * 0.36, "?", { "font-size": r * 1.0, "font-weight": 700, fill: st.c });
  }

  function arrow(svg, x, y, reach, r, label) {
    // a fat arrow coming down onto the next tool, and its name above it
    var top = y - reach - r * 0.6, len = r * 2.6, hw = r * 0.9;
    var g = el("g", { class: "next-arrow" }, svg);
    el("path", { d: "M" + x + " " + (top) + "l" + (-hw) + " " + (-hw) + "h" + (hw * .5) + "v" + (-len) + "h" + hw + "v" + len +
                 "h" + (hw * .5) + "z", fill: "var(--blue)" }, g);
    var t = text(g, x, top - hw - len - r * 0.45, label, { "font-size": r * 1.25, "font-weight": 700, fill: "var(--blue)" });
    t.setAttribute("paint-order", "stroke");
    t.setAttribute("stroke", "var(--ground)");
    t.setAttribute("stroke-width", r * 0.3);
  }

  function base(svg, v, box) {
    // the robot base is at (0, 0): an arrow on the edge of the drawing, pointing to it
    var p = v.pt(0, 0), cx = box.x + box.w / 2, cy = box.y + box.h / 2;
    var dx = p[0] - cx, dy = p[1] - cy, n = Math.hypot(dx, dy) || 1;
    var ux = dx / n, uy = dy / n;
    var s = Math.min((box.w / 2 - 34) / Math.abs(ux || 1e-9), (box.h / 2 - 34) / Math.abs(uy || 1e-9));
    var x = cx + ux * s, y = cy + uy * s, ang = Math.atan2(uy, ux) * 180 / Math.PI;
    var g = el("g", { transform: "translate(" + x.toFixed(1) + " " + y.toFixed(1) + ")", class: "base" }, svg);
    el("path", { d: "M14 0L-10 -13V13z", fill: "var(--muted)", transform: "rotate(" + ang.toFixed(1) + ")" }, g);
    text(g, 0, -24, "Robot", { "font-size": 22, fill: "var(--muted)", "font-weight": 600 });
  }

  window.drawLiveMap = function (svg, map) {
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (!map) { svg.setAttribute("aria-label", "Tray"); return; }
    var v = view(map.tray), m = 70;
    var x0 = -v.W / 2, x1 = v.W / 2, y0 = -v.H / 2, y1 = v.H / 2;
    map.tools.forEach(function (t) {
      var p = v.pt(t.x, t.y), r = Math.max.apply(null, size(t)) / 2 + 10;
      x0 = Math.min(x0, p[0] - r); x1 = Math.max(x1, p[0] + r); y0 = Math.min(y0, p[1] - r); y1 = Math.max(y1, p[1] + r);
      if (t.state === "next") y0 = Math.min(y0, p[1] - r - 150);      // room for the arrow and the name
    });
    var box = { x: x0 - m, y: y0 - m, w: x1 - x0 + 2 * m, h: y1 - y0 + 2 * m };
    svg.setAttribute("viewBox", [box.x, box.y, box.w, box.h].map(function (n) { return n.toFixed(1); }).join(" "));
    svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
    el("rect", { x: -v.W / 2, y: -v.H / 2, width: v.W, height: v.H, rx: 16, fill: "var(--surface)",
                 stroke: "var(--line)", "stroke-width": 4, "vector-effect": "non-scaling-stroke" }, svg);
    base(svg, v, box);
    var r = Math.max(15, Math.min(box.w, box.h) / 22), desc = [];
    var order = map.tools.slice().sort(function (a, b) { return (a.state === "next") - (b.state === "next"); });
    order.forEach(function (t) {
      var st = STATE[t.state] || STATE.waiting, p = v.pt(t.x, t.y);
      var g = el("g", { transform: "translate(" + p[0].toFixed(1) + " " + p[1].toFixed(1) + ")",
                        opacity: st.faded ? 0.55 : 1 }, svg);
      var ta = Object.assign({}, t, { angle: t.angle === null ? null : v.ang(t.angle) });
      t._reach = shape(g, ta, st);
      desc.push((t.order ? t.order + ". " : "") + "#" + t.id + " " + t.name + ": " + t.state);
    });
    // removed tools first and small (a tick, no name), so they never cover a tool still on the tray
    var ranked = order.slice().sort(function (a, b) { return (b.state === "removed") - (a.state === "removed"); });
    ranked.forEach(function (t) {
      var st = STATE[t.state] || STATE.waiting, p = v.pt(t.x, t.y);
      if (t.state === "removed") { badge(svg, p[0], p[1], r * 0.55, t, st); return; }
      badge(svg, p[0], p[1], r, t, st);
      if (t.state !== "next") {
        var lab = text(svg, p[0], p[1] + r + r * 1.05, t.name, { "font-size": r * 0.85, "font-weight": 600, fill: st.c });
        lab.setAttribute("paint-order", "stroke");
        lab.setAttribute("stroke", "var(--black)");
        lab.setAttribute("stroke-width", r * 0.25);
      }
    });
    order.forEach(function (t) {
      if (t.state === "next") { var p = v.pt(t.x, t.y); arrow(svg, p[0], p[1], t._reach, r, t.name); }
    });
    svg.setAttribute("aria-label", desc.length ? desc.join(". ") : "Tray, no tools");
  };

  // ---- robot mm -> the picture's own orientation. With a calibration: exactly the picture pixels.
  // Without one: the lab camera's orientation (right = robot +y, down = robot +x), 1.34 px per mm.
  function projector(H) {
    if (H) return function (x, y) {
      var w = H[2][0] * x + H[2][1] * y + H[2][2];
      return [(H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w];
    };
    return function (x, y) { return [1.34 * y, 1.34 * x]; };
  }
  function scaleOf(P) {                       // pixels per mm near the tray
    var a = P(-350, 0), b = P(-350, 100);
    return Math.hypot(b[0] - a[0], b[1] - a[1]) / 100;
  }
  function outline(g, t, P, k, st, add) {
    // the brain's own outline (capsules); a tool without a size: a circle of 30 mm
    var caps = t.caps && t.caps.length ? t.caps : [[t.x, t.y, t.x, t.y, 30]];
    caps.forEach(function (c) {
      var a = P(c[0], c[1]), b = P(c[2], c[3]);
      el("line", Object.assign({ x1: a[0].toFixed(1), y1: a[1].toFixed(1), x2: b[0].toFixed(1), y2: b[1].toFixed(1),
        stroke: st.c, "stroke-width": (Math.max(2 * c[4] * k, 3) + (add || 0)).toFixed(1), "stroke-linecap": "round",
        opacity: st.faded ? 0.45 : 1 }), g);
    });
  }

  // Small map in the side column: same orientation as the picture, real outlines, secondary colours.
  window.drawSmallMap = function (svg, map) {
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (!map || !map.tools.length) return false;
    var P = projector(map.H), k = scaleOf(P);
    var x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    map.tools.forEach(function (t) {
      (t.caps && t.caps.length ? t.caps : [[t.x, t.y, t.x, t.y, 30]]).forEach(function (c) {
        [[c[0], c[1]], [c[2], c[3]]].forEach(function (q) {
          var p = P(q[0], q[1]), r = c[4] * k;
          x0 = Math.min(x0, p[0] - r); y0 = Math.min(y0, p[1] - r); x1 = Math.max(x1, p[0] + r); y1 = Math.max(y1, p[1] + r);
        });
      });
    });
    var m = 40 * k;                              // the tray rectangle: fitted around the tools, 40 mm margin
    var box = [x0 - m, y0 - m, x1 - x0 + 2 * m, y1 - y0 + 2 * m];
    svg.setAttribute("viewBox", box.map(function (n) { return n.toFixed(1); }).join(" "));
    svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
    el("rect", { x: box[0] + 4, y: box[1] + 4, width: box[2] - 8, height: box[3] - 8, rx: 12 * k, fill: "none",
                 stroke: "var(--line)", "stroke-width": 3, "vector-effect": "non-scaling-stroke" }, svg);
    var r = Math.max(box[2], box[3]) / 16, desc = [];
    var calm = { c: "var(--muted)" }, ST = { next: { c: "var(--blue)" }, removed: { c: "var(--dim)", faded: true },
                                             unsure: { c: "var(--orange)" }, lost: { c: "var(--red)" } };
    map.tools.forEach(function (t) { outline(svg, t, P, k, ST[t.state] || calm); });
    map.tools.forEach(function (t) {
      if (t.state === "removed" || !t.order) return;          // monitor mode: no numbers, outlines only
      var p = P(t.x, t.y), st = ST[t.state] || calm, nx = t.state === "next";
      el("circle", { cx: p[0], cy: p[1], r: r, fill: nx ? "var(--blue)" : "var(--surface)", stroke: st.c, "stroke-width": 2,
                     "vector-effect": "non-scaling-stroke" }, svg);
      if (t.order) text(svg, p[0], p[1] + r * 0.36, String(t.order), { "font-size": r * 1.05, "font-weight": 700,
                        fill: nx ? "var(--ground)" : "var(--ink)" });
      desc.push((t.order ? t.order + ". " : "") + t.name);
    });
    svg.setAttribute("aria-label", "Tray map: " + desc.join(", "));
    return true;
  };

  // On the picture of the last look (calibrated): highlight + arrow + name on the next tool, numbers on all.
  window.drawOverlay = function (svg, map, overlay) {
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (!overlay || !map) { svg.hidden = true; return; }
    svg.hidden = false;
    var P = projector(overlay.H), k = scaleOf(P), r = 480 / 24;
    map.tools.forEach(function (t) {
      if (t.state !== "next") return;
      outline(svg, t, P, k, { c: "rgba(90,170,255,.35)" }, 18);    // a wide soft glow around the tool
    });
    map.tools.forEach(function (t) {
      if (t.state === "removed") return;
      var p = P(t.x, t.y), nx = t.state === "next", rr = nx ? r * 1.2 : r;
      if (nx) arrow(svg, p[0], p[1], rr * 1.6, rr, t.name);
      el("circle", { cx: p[0], cy: p[1], r: rr, fill: nx ? "var(--blue)" : "var(--ground)", stroke: "var(--ink)",
                     "stroke-width": nx ? 0 : 2.5 }, svg);
      if (t.order) text(svg, p[0], p[1] + rr * 0.36, String(t.order), { "font-size": rr * 1.05, "font-weight": 700,
                        fill: nx ? "var(--ground)" : "var(--ink)" });
    });
  };
})();
