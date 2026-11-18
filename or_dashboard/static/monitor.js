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

  function countLine() {
    var line = $("mline");
    line.textContent = "";
    var parts = [];
    if ((S.out || []).length) parts.push(["out", "Out: " + S.out.join(", ")]);
    (S.missing || []).forEach(function (m) { parts.push(["miss", "MISSING: " + m.name + (m.since ? " since " + m.since : "")]); });
    if ((S.unsure || []).length) parts.push(["unsure", "Not sure: " + S.unsure.join(", ")]);
    parts.forEach(function (p, i) {
      if (i) line.appendChild(document.createTextNode(" · "));
      line.appendChild(el("span", p[0], p[1]));
    });
  }

  function planList(moving) {
    var ol = $("plan");
    ol.textContent = "";
    var rows = S.plan || [];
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
      if (i === 0) {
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

  function marks(hasCam) {
    var m = $("marks");
    m.textContent = "";
    if (!hasCam || !S.H) return;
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

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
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
    if (S.message && !$("notice").dataset.local) $("notice").textContent = S.message;

    var stopped = S.phase === "stopped" && !S.press;
    $("btnStart").hidden = !stopped;
    $("btnStop").hidden = stopped;
    $("btnStart").disabled = !S.can_start || sending;
    $("btnStop").disabled = sending;
    var p = S.press;
    $("countdown").hidden = !p;
    if (p) {
      $("cdN").textContent = p.n > 0 ? p.n : "";
      $("cdWhat").textContent = "then: " + String(p.where || "").replace("->", "→");
    }
  }

  function post(path) {
    sending = true;
    $("notice").textContent = "";
    fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}", cache: "no-store" })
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
