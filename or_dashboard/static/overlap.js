/* /collect "Overlap" mode: scene card (tools only), Capture / Next scene / Skip, counters, last-shot thumbnail, export. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var app = $("app"), S = null, mode = "standard", sending = false, timer = null;

  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text) e.textContent = text; return e; }

  function setMode(m) {
    mode = m;
    app.dataset.mode = m;
    $("modeStd").setAttribute("aria-pressed", String(m === "standard"));
    $("modeOv").setAttribute("aria-pressed", String(m === "overlap"));
    $("ov").hidden = $("ovCam").hidden = m !== "overlap";
    if (m === "overlap") { poll(); timer = timer || setInterval(poll, 400); }
    else if (timer) { clearInterval(timer); timer = null; }
  }
  $("modeStd").addEventListener("click", function () { setMode("standard"); });
  $("modeOv").addEventListener("click", function () { setMode("overlap"); });

  function render() {
    if (!S) return;
    var off = !S.available;
    $("ovOff").hidden = !off;
    $("ovOff").textContent = S.why || "";
    ["ovPose", "ovCard", "ovCapture", "ovCount", "ovPairs", "ovCls", "ovExport"].forEach(function (id) { $(id).hidden = off; });
    $("ovNext").parentNode.hidden = off;
    if (off) return;
    var p = S.pose;
    $("ovPose").dataset.ok = p.at_pose ? "1" : "0";
    $("ovPose").textContent = p.at_pose ? "Arm at the capture pose - ready" : "Arm NOT at the capture pose: " + (p.reason || "unknown");
    var c = S.card;
    $("ovCardK").textContent = "Scene " + c.scene + " · shot " + c.shot + "/" + c.shots + " · " + c.tools.length + " tools";
    var ul = $("ovTools");
    ul.textContent = "";
    c.tools.forEach(function (t) { var li = el("li", "", t.tool); li.style.setProperty("--c", t.color); ul.appendChild(li); });
    $("ovCapture").disabled = !p.at_pose || S.busy_elsewhere || sending;
    $("ovCount").textContent = S.scenes + (S.scenes === 1 ? " scene" : " scenes") + " · " + S.shots + (S.shots === 1 ? " shot" : " shots") + " this session";
    var cv = S.coverage;
    $("ovPairs").textContent = "Pairs covered " + cv.pairs_covered + "/" + cv.pairs_total + " · each pair seen " + cv.pair_min + "-" + cv.pair_max + " times";
    $("ovCls").textContent = Object.keys(cv.classes).map(function (k) { return k + " " + cv.classes[k]; }).join(" · ");
    $("ovExport").disabled = !S.shots;
    if (S.busy_elsewhere) say("The standard collection is running: press STOP there first.");
    else if (!$("ovNotice").dataset.local) $("ovNotice").textContent = S.message || "";
    $("ovLastBox").hidden = !S.has_last;
    var n = S.shots + ":" + S.last;
    if (S.has_last && $("ovLast").dataset.n !== n) { $("ovLast").dataset.n = n; $("ovLast").src = "/overlap/last.jpg?n=" + encodeURIComponent(n); }
    $("ovLive").src = "/usb/color.jpg?n=" + Date.now();
  }

  function say(t) {
    $("ovNotice").textContent = t;
    $("ovNotice").dataset.local = "1";
    setTimeout(function () { delete $("ovNotice").dataset.local; }, 4000);
  }

  function post(action) {
    if (sending) return;
    sending = true;
    $("ovCapture").disabled = true;
    fetch("/api/overlap/" + action, { method: "POST", headers: { "Content-Type": "application/json" }, body: "{}", cache: "no-store" })
      .then(function (r) { return r.json(); })
      .then(function (r) { sending = false; say(r.ok ? (r.message || "") : r.error); poll(); })
      .catch(function () { sending = false; say("No connection"); });
  }
  // blur after a click: a focused button would also "click" on Space and take a second picture
  [["ovCapture", "capture"], ["ovNext", "next"], ["ovSkip", "skip"], ["ovExport", "export"]].forEach(function (p) {
    $(p[0]).addEventListener("click", function () { this.blur(); post(p[1]); });
  });

  document.addEventListener("keydown", function (e) {
    if (mode !== "overlap" || e.ctrlKey || e.metaKey || e.altKey || e.target.tagName === "INPUT") return;
    var k = e.code === "Space" ? "capture" : e.code === "KeyN" ? "next" : e.code === "KeyS" ? "skip" : null;
    if (!k) return;
    e.preventDefault();
    if (k === "capture" && (!S || !S.available || !S.pose.at_pose)) return;
    post(k);
  });

  function poll() {
    fetch("/api/overlap/state", { cache: "no-store" }).then(function (r) {
      if (!r.ok) throw new Error("x");
      return r.json();
    }).then(function (d) { S = d; render(); }).catch(function () { say("No connection"); });
  }
})();
