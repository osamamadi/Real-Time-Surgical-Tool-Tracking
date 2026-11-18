// Draws the tray and the tools from their robot coordinates (millimetres).
// No camera image yet: when one exists, drawTray() is where the mm -> pixel calibration plugs in
// (state.image = {url, H}, H = 3x3 matrix from four known points; see LAB_CHECKLIST.md).
"use strict";

const SVGNS = "http://www.w3.org/2000/svg";

// Line shape per status, so the difference never depends on colour alone.
const STYLES = {
  next:    { stroke: "#1c5bbd", width: 5,   dash: "",           fill: "rgba(28,91,189,.10)" },
  covered: { stroke: "#2b3138", width: 3,   dash: "11 7",       fill: "none" },
  free:    { stroke: "#2b3138", width: 1.8, dash: "",           fill: "none" },
  unseen:  { stroke: "#6b737d", width: 3,   dash: "1.5 5",      fill: "none", cap: "round" },
  check:   { stroke: "#e07a1f", width: 4,   dash: "13 5 2.5 5", fill: "rgba(224,122,31,.10)" },
};

function el(name, attrs, parent) {
  const e = document.createElementNS(SVGNS, name);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (parent) parent.appendChild(e);
  return e;
}

function applyStyle(e, st) {
  e.setAttribute("stroke", st.stroke);
  e.setAttribute("stroke-width", st.width);
  if (st.dash) e.setAttribute("stroke-dasharray", st.dash);
  if (st.cap) e.setAttribute("stroke-linecap", st.cap);
  e.setAttribute("fill", st.fill);
}

// robot (x, y) -> drawing (u, v). Robot +y is drawn upwards; "rotate" turns the view in 90 degree steps.
function makeView(tray) {
  const k = (((tray.rotate || 0) / 90) | 0) % 4;
  const odd = k % 2 === 1;
  const W = odd ? tray.h : tray.w, H = odd ? tray.w : tray.h;
  function rot(mx, my) { for (let i = 0; i < k; i++) { const t = mx; mx = -my; my = t; } return [mx, my]; }
  return {
    W, H,
    pt(x, y) { const r = rot(x - tray.cx, y - tray.cy); return [r[0], -r[1]]; },
    ang(a) { return -(a + 90 * k); },
  };
}

function legendSample(style) {
  const s = document.createElementNS(SVGNS, "svg");
  s.setAttribute("viewBox", "0 0 46 18");
  const r = el("rect", { x: 3, y: 3, width: 40, height: 12, rx: 2 }, s);
  applyStyle(r, Object.assign({}, STYLES[style], { width: Math.min(STYLES[style].width, 3) }));
  return s;
}

function drawTray(svg, state, opts) {
  opts = opts || {};
  const tray = state.tray;
  const v = makeView(tray);
  // the view holds the tray and every tool, also one that hangs over the edge
  const m = 34;
  let x0 = -v.W / 2, x1 = v.W / 2, y0 = -v.H / 2, y1 = v.H / 2;
  for (const t of state.tools.concat(state.marks || [])) {
    const [u, w] = v.pt(t.x, t.y);
    const r = (t.kind === "round" ? t.diameter : (t.length || 40)) / 2 + 12;
    x0 = Math.min(x0, u - r - 40); x1 = Math.max(x1, u + r + 40); y0 = Math.min(y0, w - r - 30); y1 = Math.max(y1, w + r + 30);
  }
  svg.setAttribute("viewBox", `${x0 - m} ${y0 - m} ${x1 - x0 + 2 * m} ${y1 - y0 + 2 * m}`);
  svg.setAttribute("role", "img");
  while (svg.firstChild) svg.removeChild(svg.firstChild);
  const desc = [];
  el("rect", { x: -v.W / 2, y: -v.H / 2, width: v.W, height: v.H, rx: 12, fill: "#ffffff",
               stroke: "#9aa3ad", "stroke-width": 3 }, svg);

  if (!state.tools.length && !(state.marks || []).length) {
    const t = el("text", { x: 0, y: 6, "text-anchor": "middle", "font-size": 18, fill: "#555e69" }, svg);
    t.textContent = state.phase === "idle" ? "No run yet" : "No tools seen on the tray";
  }
  // draw "next" last so it sits on top
  const order = state.tools.slice().sort((a, b) => (a.style === "next") - (b.style === "next"));
  const labels = [];
  for (const tool of order) {
    const st = STYLES[tool.style] || STYLES.free;
    const [u, w] = v.pt(tool.x, tool.y);
    const g = el("g", { transform: `translate(${u.toFixed(1)} ${w.toFixed(1)})` }, svg);
    let L, B;
    if (tool.kind === "round") { L = B = tool.diameter; }
    else if (tool.kind === "unknown") { L = B = 60; }
    else { L = tool.length; B = Math.max(tool.width, tool.ring || 0); }
    const pad = 7;
    const a = tool.angle === null ? 0 : v.ang(tool.angle);
    const body = el("g", { transform: `rotate(${a.toFixed(1)})` }, g);
    // a faint outline of the tool itself, so a person recognises it
    const ghost = { stroke: "#8b939c", "stroke-width": 2.2, fill: "none", "stroke-linecap": "round" };
    if (tool.kind === "round") el("circle", Object.assign({ r: tool.diameter / 2 }, ghost), body);
    else if (tool.kind === "ring_handle") {
      const ringR = (tool.ring - 2) / 4;
      el("line", Object.assign({ x1: -L / 2 + 2 * ringR, y1: 0, x2: L / 2, y2: 0 }, ghost), body);
      el("circle", Object.assign({ cx: -L / 2 + ringR, cy: ringR, r: ringR }, ghost), body);
      el("circle", Object.assign({ cx: -L / 2 + ringR, cy: -ringR, r: ringR }, ghost), body);
    } else if (tool.kind === "straight") {
      el("line", Object.assign({ x1: -L / 2, y1: 0, x2: L / 2, y2: 0 }, ghost), body);
    }
    const box = el("rect", { x: -L / 2 - pad, y: -B / 2 - pad, width: L + 2 * pad, height: B + 2 * pad, rx: 6 }, body);
    applyStyle(box, st);
    // labels are placed after all boxes, so none hides another
    const rad = (a * Math.PI) / 180;
    const hx = Math.abs((L / 2 + pad) * Math.cos(rad)) + Math.abs((B / 2 + pad) * Math.sin(rad));
    const hy = Math.abs((L / 2 + pad) * Math.sin(rad)) + Math.abs((B / 2 + pad) * Math.cos(rad));
    labels.push({ tool, st, u, w, hx, hy });
    desc.push(`#${tool.id} ${tool.name}: ${tool.style_word}`);
  }
  // number + name, kept upright. "Next" chooses first; the others take the nearest free spot above or below.
  const fs = 15, lh = fs * 1.45, placed = [];
  labels.sort((p, q) => (q.tool.style === "next") - (p.tool.style === "next"));
  for (const lb of labels) {
    const text = `#${lb.tool.id} ${lb.tool.name}`;
    const lw = text.length * fs * 0.56 + 14;
    const cands = [];
    for (let k = 0; k < 6; k++) {
      cands.push(lb.w - lb.hy - 12 - k * (lh + 4));
      cands.push(lb.w + lb.hy + 12 + k * (lh + 4));
    }
    const free = (y) => placed.every((r) => Math.abs(r.u - lb.u) > (r.lw + lw) / 2 + 2 || Math.abs(r.y - y) > lh + 2);
    const y = cands.find(free);
    const ly = y === undefined ? cands[0] : y;
    placed.push({ u: lb.u, y: ly, lw });
    const lab = el("g", { transform: `translate(${lb.u.toFixed(1)} ${ly.toFixed(1)})` }, svg);
    const pill = el("rect", { x: -lw / 2, y: -lh / 2, width: lw, height: lh, rx: 7, fill: "#fff" }, lab);
    applyStyle(pill, Object.assign({}, lb.st, { width: Math.min(lb.st.width, 2.5), fill: lb.tool.style === "next" ? "#1c5bbd" : "#fff" }));
    const t = el("text", { x: 0, y: fs * 0.36, "text-anchor": "middle", "font-size": fs, "font-weight": 700,
                           fill: lb.tool.style === "next" ? "#fff" : (lb.tool.style === "check" ? "#8a3f00" : "#161a1f") }, lab);
    t.textContent = text;
  }
  for (const mk of state.marks || []) {
    const [u, w] = v.pt(mk.x, mk.y);
    const c = el("circle", { cx: u, cy: w, r: 18 }, svg);
    applyStyle(c, STYLES.check);
    const t = el("text", { x: u, y: w + 8, "text-anchor": "middle", "font-size": 24, "font-weight": 800, fill: "#8a3f00" }, svg);
    t.textContent = "?";
    desc.push(`Please check: something like a ${mk.name} was seen here once`);
  }
  for (const d of opts.raw || []) {            // engineer page: raw detections of the last look
    const [u, w] = v.pt(d.x, d.y);
    el("circle", { cx: u, cy: w, r: 3, fill: "#c0392b", opacity: 0.6 }, svg);
  }
  if (opts.ids) {
    for (const tool of state.tools) {
      const [u, w] = v.pt(tool.x, tool.y);
      el("circle", { cx: u, cy: w, r: 3.5, fill: "#161a1f" }, svg);
    }
  }
  svg.setAttribute("aria-label", desc.length ? desc.join(". ") : "Tray, no tools");
}
