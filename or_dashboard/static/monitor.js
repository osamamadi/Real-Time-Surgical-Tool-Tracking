/* Monitor screen: polls /api/state once a second. Start / Stop only. Text from the API is set with textContent. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var SVGNS = "http://www.w3.org/2000/svg";
  var S = null, sending = false;
  var TAG = { on: ["i-tick", "On tray"], back: ["i-back", "Back"], missing: ["i-missing", "MISSING"],
              unsure: ["i-unsure", "Not sure"] };
  var CHIP = { watching: "watching", taking: "taking", stopped: "stopped", notready: "notready", safety: "safety",
               moved: "moved", countdown: "countdown" };

  function icon(id) {
    var s = document.createElementNS(SVGNS, "svg"), u = document.createElementNS(SVGNS, "use");
    s.setAttribute("aria-hidden", "true"); u.setAttribute("href", "#" + id); s.appendChild(u); return s;
  }
  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined && text !== null) e.textContent = String(text);
    return e;
  }

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
    var chip = CHIP[S.chip.state] || "stopped";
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
    if (big) drawSmallMap($("bigMap"), S.map);
    $("mapBox").hidden = big || !drawSmallMap($("trayMap"), S.map);

    var c = S.count || {};
    $("nOn").textContent = S.phase === "stopped" && !S.updated ? "–" : c.on;
    $("nKit").textContent = c.kit;
    $("mcount").dataset.ok = S.phase === "stopped" && !S.updated ? "none" : (c.ok ? "yes" : (c.on < c.kit ? "no" : "none"));

    var list = $("mkit");
    list.textContent = "";
    (S.tools || []).forEach(function (t) {
      var row = el("li", "mrow"), name = el("span", "mname", t.name);
      row.dataset.s = t.state;
      if (t.state === "missing" && t.since) name.appendChild(el("span", "msince", "since " + t.since));
      row.appendChild(name);
      var tg = TAG[t.state] || TAG.unsure, tag = el("span", "mtag");
      tag.dataset.s = TAG[t.state] ? t.state : "unsure";
      tag.appendChild(icon(tg[0]));
      tag.appendChild(document.createTextNode(tg[1]));
      row.appendChild(tag);
      list.appendChild(row);
    });

    $("btnStart").disabled = !S.can_start || sending;
    $("btnStop").disabled = !S.can_stop || sending;
    var p = S.press;
    $("countdown").hidden = !p;
    if (p) $("cdN").textContent = p.n > 0 ? p.n : "";
  }

  function post(path) {
    sending = true;
    $("notice").textContent = "";
    fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}", cache: "no-store" })
      .then(function (r) { return r.json(); })
      .then(function (r) { sending = false; if (!r.ok) $("notice").textContent = r.error || "Not done"; poll(); })
      .catch(function () { sending = false; $("notice").textContent = "No connection"; });
  }
  $("btnStart").addEventListener("click", function () { post("/api/start"); });
  $("btnStop").addEventListener("click", function () { post("/api/stop"); });
  $("btnCancel").addEventListener("click", function () { post("/api/stop"); });
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });

  function poll() {
    fetch("/api/state", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (d) { S = d; render(); })
      .catch(function () { $("notice").textContent = "No connection to the dashboard"; });
  }
  setInterval(poll, 1000);
  setInterval(function () { if (S && S.press) poll(); }, 250);
  poll();
})();
