/* /arm Robot demo. Opening the page stops watching (POST /api/arm/enter). Every button = a countdown on the
   server first. Closing the page moves nothing. Text from the API is set with textContent. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var NS = "http://www.w3.org/2000/svg";
  var S = null, sending = false;
  var CHIP = { ready: "watching", taking: "taking", moving: "taking", pose: "moved", stopped: "stopped", safety: "safety" };

  function post(path, body) {
    sending = true;
    $("notice").textContent = "";
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" },
                         body: JSON.stringify(body || {}), cache: "no-store" })
      .then(function (r) { return r.json(); })
      .then(function (r) { sending = false; if (!r.ok && r.error) $("notice").textContent = r.error; poll(); return r; })
      .catch(function () { sending = false; $("notice").textContent = "No connection"; });
  }
  function proj(H, x, y) {
    var w = H[2][0] * x + H[2][1] * y + H[2][2];
    return [(H[0][0] * x + H[0][1] * y + H[0][2]) / w, (H[1][0] * x + H[1][1] * y + H[1][2]) / w];
  }

  function render() {
    if (!S) return;
    $("app").classList.remove("is-booting");
    if (S.unavailable) { $("notice").textContent = "The Robot demo works with the real robot only."; }
    $("status").dataset.s = CHIP[S.chip.state] || "stopped";
    $("statusWord").textContent = S.chip.word.replace("->", "→");
    var hasCam = typeof S.image === "string" && /^\/(?!\/)/.test(S.image);
    var img = $("camImg");
    if (hasCam && img.dataset.url !== S.image) { img.dataset.url = S.image; img.src = S.image; }
    $("empty").hidden = hasCam;
    $("cam").dataset.s = S.chip.state === "taking" ? "taking" : (hasCam ? "ready" : "never");
    $("statusNote").hidden = !(hasCam && S.picture && S.picture.taken);
    $("statusNote").textContent = S.picture && S.picture.taken ? "Picture " + S.picture.taken : "";

    // rings on the picture: thin for a tool you can choose, blue for the chosen one (needs the calibration)
    var svg = $("marks");
    while (svg.firstChild) svg.removeChild(svg.firstChild);
    if (S.H) (S.tools || []).forEach(function (t) {
      if (!t.ok) return;
      var p = proj(S.H, t.x, t.y), on = S.chosen === t.type;
      var c = document.createElementNS(NS, "circle");
      c.setAttribute("cx", p[0]); c.setAttribute("cy", p[1]); c.setAttribute("r", on ? 46 : 40);
      c.setAttribute("fill", "none"); c.setAttribute("stroke", on ? "#5aaaff" : "rgba(235,243,242,.8)");
      c.setAttribute("stroke-width", on ? 7 : 3);
      svg.appendChild(c);
    });

    var box = $("tbtns"), key = JSON.stringify([S.tools, S.chosen]);
    if (box.dataset.key !== key) {
      box.textContent = "";
      (S.tools || []).forEach(function (t) {
        var b = document.createElement("button");
        b.type = "button"; b.className = "tbtn"; b.disabled = !t.ok;
        b.setAttribute("aria-pressed", String(S.chosen === t.type));
        b.appendChild(document.createTextNode((S.chosen === t.type ? "✓ " : "") + t.name));
        if (!t.ok) { var sm = document.createElement("small"); sm.textContent = t.why || "not seen clearly"; b.appendChild(sm); }
        b.addEventListener("click", function () { post("/api/arm/choose", { type: t.type }); });
        box.appendChild(b);
      });
      box.dataset.key = key;
    }
    var chosen = (S.tools || []).filter(function (t) { return t.type === S.chosen; })[0];
    $("btnPick").textContent = chosen ? "Simulate pick: " + chosen.name : "Simulate pick";
    $("btnPick").disabled = !S.can_pick || sending;
    $("btnLook").disabled = !S.can_look || sending;
    $("btnBack").disabled = !S.can_back || sending;
    if (S.message) $("notice").textContent = S.message;
    var p = S.press;
    $("countdown").hidden = !p;
    if (p) {
      $("cdN").textContent = p.n > 0 ? p.n : "";
      $("cdWhat").textContent = "then: " + p.where.replace("->", "→");
    }
  }

  // tap a tool on the picture
  $("pic").addEventListener("click", function (ev) {
    if (!S || !S.H) return;
    var r = this.getBoundingClientRect(), u = (ev.clientX - r.left) * 853 / r.width, v = (ev.clientY - r.top) * 480 / r.height;
    var best = null;
    (S.tools || []).forEach(function (t) {
      if (!t.ok) return;
      var p = proj(S.H, t.x, t.y), d = Math.hypot(p[0] - u, p[1] - v);
      if (d < 70 && (!best || d < best.d)) best = { d: d, t: t };
    });
    if (best) post("/api/arm/choose", { type: best.t.type });
  });
  $("btnPick").addEventListener("click", function () { post("/api/arm/pick"); });
  $("btnLook").addEventListener("click", function () { post("/api/arm/look"); });
  $("btnBack").addEventListener("click", function () {
    post("/api/arm/back");
  });
  $("btnStop").addEventListener("click", function () { post("/api/arm/stop"); });
  $("btnCancel").addEventListener("click", function () { post("/api/arm/stop"); });
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });

  // The page tells the dashboard it is open (this stops watching) - again on every poll until it is, so a page
  // loaded before the dashboard started, or a lost request, can never leave the demo "closed" while you use it.
  var wasActive = false, leaving = false, entering = false;
  function enter() {
    if (entering || leaving) return;
    entering = true;
    fetch("/api/arm/enter", { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}",
                              cache: "no-store" })
      .then(function () { entering = false; }).catch(function () { entering = false; });
  }
  function poll() {
    fetch("/api/arm", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (d) {
        S = d;
        if (!S.active && !S.unavailable && !leaving) {
          enter();
          $("notice").textContent = "Opening the Robot demo (watching stops)...";
        }
        render();
        if (S.active) wasActive = true;
        else if (leaving && wasActive && !S.away && !S.press) location.href = "/";   // Back to camera done
      })
      .catch(function () { $("notice").textContent = "No connection to the dashboard"; });
  }
  $("btnBack").addEventListener("click", function () { leaving = true; });
  enter();
  setInterval(poll, 700);
})();
