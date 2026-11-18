"use strict";
const $ = (id) => document.getElementById(id);
let eng = null;
let trayLoaded = false;

function table(el, head, rows) {
  el.replaceChildren();
  const thead = document.createElement("tr");
  for (const c of head) { const th = document.createElement("th"); th.textContent = c; thead.appendChild(th); }
  el.appendChild(thead);
  for (const r of rows) {
    const tr = document.createElement("tr");
    for (const c of r) { const td = document.createElement("td"); td.textContent = c === null || c === undefined ? "" : c; tr.appendChild(td); }
    el.appendChild(tr);
  }
}

const pct = (p) => (p === null || p === undefined ? "" : Math.round(p * 100) + "%");

async function post(action, body) {
  const r = await fetch("/api/" + action, { method: "POST", headers: { "Content-Type": "application/json" },
                                           body: JSON.stringify(body || {}) });
  const j = await r.json();
  if (!j.ok && j.error) alert(j.error);
  refresh();
}

function render() {
  const e = eng;
  $("source").textContent = e.source;
  $("phase").textContent = e.phase;
  $("look").textContent = e.look || "-";
  $("run").textContent = e.run_id || "-";
  $("robotWord").textContent = e.robot.word;
  $("robotDetail").textContent = e.robot.detail ? "(" + e.robot.detail + ")" : "";
  $("message").textContent = e.message || "";
  $("updated").textContent = e.updated ? e.updated + " (" + e.age + " s ago" + (e.stale ? ", STALE" : "") + ")" : "none yet";
  if (!trayLoaded) {
    $("cx").value = e.tray.cx; $("cy").value = e.tray.cy; $("tw").value = e.tray.w; $("th").value = e.tray.h;
    $("rot").value = e.tray.rotate || 0;
    trayLoaded = true;
  }
  const raw = (e.shots || []).flat();
  if (!(e.map && window.drawSmallMap && drawSmallMap($("traySvg"), e.map))) drawTray($("traySvg"), e, { raw, ids: true });

  table($("tracks"), ["id", "tool", "type", "status", "x", "y", "z", "yaw", "seen", "misses", "notes"],
    (e.tracks || []).filter((t) => t.status !== "gone" || true).map((t) => [
      "#" + t.id, t.name, t.type, t.status, t.x, t.y, t.z, t.yaw, t.seen, t.misses,
      [t.tentative ? "tentative" : "", t.maybe_taken ? "maybe taken" : "", t.reach !== "ok" ? "reach: " + t.reach : "",
       t.taught ? "" : "shape not taught"].filter(Boolean).join(", ")]));

  const sh = $("shots");
  sh.replaceChildren();
  (e.shots || []).forEach((shot, k) => {
    const t = document.createElement("table");
    table(t, ["shot " + (k + 1), "type", "x", "y", "z", "yaw", "reach"],
      shot.length ? shot.map((d, i) => [i + 1, d.type, d.x, d.y, d.z, d.yaw, d.reach]) : [["(nothing)"]]);
    t.style.marginBottom = "8px";
    sh.appendChild(t);
  });

  table($("pairs"), ["pair", "A on B", "B on A", "interlocked", "clues (vote A on B)"],
    (e.pairs || []).map((p) => ["#" + p.a + " / #" + p.b, pct(p.a_on_b), pct(p.b_on_a), pct(p.interlocked),
      Object.entries(p.cues).map(([k, v]) => k + " " + v).join(", ")]));

  const plan = e.plan;
  $("planHead").textContent = plan ? `status ${plan.status}, minimum ${plan.minimum} steps, expected ${plan.expected}` +
    (e.action ? `  |  next: ${e.action.kind} #${e.action.id || "-"} ${pct(e.action.p)}` : "") : "no plan yet";
  table($("plan"), ["#", "step", "tool", "chance", "why"],
    plan ? plan.steps.map((s, i) => [i + 1, s.kind, "#" + s.id + " " + s.name, pct(s.p), s.why]) : []);

  const led = $("ledger");
  led.replaceChildren();
  const p1 = document.createElement("p");
  p1.textContent = "Moved out (dashboard ledger): " + ((e.ledger || []).map((l) => `#${l.track || "-"} type ${l.type} by ${l.how} (look ${l.look})`).join("; ") || "none");
  const p2 = document.createElement("p");
  p2.textContent = "brain.removed: " + JSON.stringify(e.removed_brain || {}) + "   unaccounted: " +
    JSON.stringify(e.unaccounted || []) + "   glimpsed: " + JSON.stringify(e.glimpsed || []);
  led.append(p1, p2);
  $("report").textContent = (e.report || "") + (e.summary ? "\n\n" + e.summary.join("\n") : "");
  $("events").textContent = e.events.map((x) => `${x.time}  [${x.kind}] ${x.text}`).join("\n");
  $("log").textContent = e.log.slice().reverse().join("\n");
  $("logFile").textContent = e.log_file ? "file: " + e.log_file : "";
  const P = e.priority;
  const f1 = (v) => (v === null || v === undefined ? "" : Number(v).toFixed(1));
  if (P) {
    table($("items"), ["shot", "idx", "type", "name", "x", "y", "z", "yaw", "dist", "zone", "reach"],
      P.items.map((r) => [r.shot, r.idx, r.type, r.name, f1(r.x), f1(r.y), f1(r.z), f1(r.yaw), f1(r.dist), r.zone, r.reach]));
    table($("fused"), ["type", "name", "x", "y", "z", "yaw", "seen", "last shot"],
      P.fused.map((d) => [d.type, d.name, f1(d.x), f1(d.y), f1(d.z), f1(d.yaw), d.hits + "/" + d.shots, d.last ? "yes" : "MISSED"]));
    table($("world"), ["id", "type", "name", "state", "x", "y", "z", "rise", "yaw", "seen"],
      P.world.tracks.map((t) => ["#" + t.id, t.type, t.name, t.states.join(", ") || "-", f1(t.x), f1(t.y), f1(t.z),
        t.rise === null ? "?" : f1(t.rise), f1(t.yaw), t.hits + "/" + t.shots + (t.taught ? "" : " (shape not taught)")]));
    $("worldLists").textContent = P.world.lists.map((l) => l.label + ": " + l.text).join("  |  ");
    $("rankNext").textContent = P.next.text + "   |   main screen: " + P.plain[0];
    table($("ranking"), ["#", "tool", "cost", "action", "works", "why", "also"],
      P.ranking.rows.map((r) => [r.rank, r.label, r.cost.toFixed(2), r.action, pct(r.p), r.why,
        r.also.map((a) => a.action + " " + a.cost.toFixed(2)).join(", ")])
        .concat(P.ranking.unranked.map((u) => ["-", u.label, "", "", "", "not ranked: " + u.why, ""])));
    $("rankFlags").textContent = [P.ranking.tie ? P.ranking.tie.text : "", P.ranking.low].filter(Boolean).join("   ");
    $("notesEng").textContent = (P.notes || []).map((n) => n.text).join("\n") || "(nothing to check)";
    $("countLine").textContent = P.count_line + (P.count_consistent ? "" : "   !! ledger and brain count differ");
    table($("history"), ["look", "you removed before it", "camera: removed", "next"],
      P.history.map((h) => [h.look, h.said, h.removed.join(", ") || "-", h.next]));
  }
  const cal = e.calib;
  const sel = $("calTrack");
  const opts = (e.calib_tracks || []).map((t) => "#" + t.id + " " + t.name + " (" + t.x + ", " + t.y + ")").join("|");
  if (sel.dataset.k !== opts) {
    sel.replaceChildren();
    for (const t of e.calib_tracks || []) {
      const o = document.createElement("option"); o.value = t.id; o.textContent = "#" + t.id + " " + t.name; sel.appendChild(o);
    }
    sel.dataset.k = opts;
  }
  $("calInfo").textContent = !cal ? "No camera in this mode." :
    "picture: " + (e.picture ? e.picture.word || e.picture.state : "-") + " | points being collected: " + cal.pending.length +
    (cal.valid ? " | saved " + cal.saved_at + ", worst point " + cal.error_px + " px, " + cal.points.length + " points" : " | not calibrated yet");
  const img = $("calImg");
  if (e.image && img.dataset.src !== e.image) { img.src = e.image; img.dataset.src = e.image; img.style.display = "block"; }
  renderShapes(e.shapes);
  table($("runs"), ["run", "label", "source", "started", "ended", "status"],
    e.runs.map((r) => [r.id, r.label, r.source, r.started_at, r.ended_at, r.status]));
}

async function refresh() {
  try {
    eng = await (await fetch("/api/engineer", { cache: "no-store" })).json();
    render();
  } catch (err) {
    $("message").textContent = "No connection to the dashboard process.";
  }
}

$("look").addEventListener("click", () => post("look"));
$("recount").addEventListener("click", () => post("recount"));
$("abandon").addEventListener("click", () => { if (confirm("Abandon this run? Nothing will be counted or saved as final.")) post("abandon"); });
$("trayForm").addEventListener("submit", (ev) => {
  ev.preventDefault();
  post("tray", { tray: { cx: $("cx").value, cy: $("cy").value, w: $("tw").value, h: $("th").value, rotate: $("rot").value } });
  trayLoaded = false;
});
$("calImg").addEventListener("click", (ev) => {
  const img = ev.target, r = img.getBoundingClientRect();
  const u = (ev.clientX - r.left) * img.naturalWidth / r.width, v = (ev.clientY - r.top) * img.naturalHeight / r.height;
  post("calib/point", { id: Number($("calTrack").value), u, v, image: [img.naturalWidth, img.naturalHeight] });
});
$("calSave").addEventListener("click", () => post("calib/save"));

function renderShapes(shapes) {
  const t = $("shapes");
  const key = JSON.stringify(shapes || {});
  if (t.dataset.k === key || $("shapesBox").contains(document.activeElement)) return;
  t.dataset.k = key;
  t.replaceChildren();
  const head = document.createElement("tr");
  for (const c of ["type", "name", "kind", "length", "width", "diameter", "ring", "", ""]) {
    const th = document.createElement("th"); th.textContent = c; head.appendChild(th);
  }
  t.appendChild(head);
  for (const [typ, s] of Object.entries(shapes || {})) {
    const tr = document.createElement("tr");
    const cell = (node) => { const td = document.createElement("td"); td.appendChild(node); tr.appendChild(td); return node; };
    cell(document.createTextNode(typ));
    cell(document.createTextNode(s.name));
    const inp = (v) => { const i = document.createElement("input"); i.value = v === undefined ? "" : v; i.size = 7; return cell(i); };
    const kind = inp(s.kind), len = inp(s.length), wid = inp(s.width), dia = inp(s.diameter), ring = inp(s.ring_d);
    cell(document.createTextNode(s.estimated ? "estimated" : ""));
    const b = document.createElement("button"); b.className = "btn plain"; b.type = "button"; b.textContent = "Save";
    b.addEventListener("click", () => post("shape", { type: Number(typ), shape: { kind: kind.value, length: len.value,
      width: wid.value, diameter: dia.value, ring_d: ring.value } }));
    cell(b);
    t.appendChild(tr);
  }
}
$("calClear").addEventListener("click", () => post("calib/clear"));
refresh();
setInterval(refresh, 1000);
