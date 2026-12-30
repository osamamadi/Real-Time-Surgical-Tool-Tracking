/* /collect "Tray" mode: Go to TRAY, switch on what lies there, Space saves. While the arm moves the big button and Space are STOP. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var app = $("app"), S = null, on = false, sending = false, timer = null, local = 0;
  function el(tag, cls, text) { var e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; }
  function say(t) { $("trNotice").textContent = t; local = Date.now() + 4000; }
  function place(tray) {
    if (tray && !$("modeOv").disabled) $("modeStd").click();             // the table's own modes rest
    on = tray;
    if (tray) app.dataset.place = "tray"; else delete app.dataset.place;
    $("placeTable").setAttribute("aria-pressed", String(!tray));
    $("placeTray").setAttribute("aria-pressed", String(tray));
    $("tr").hidden = $("trCam").hidden = !tray;
    if (tray) { poll(); timer = timer || setInterval(poll, 400); } else if (timer) { clearInterval(timer); timer = null; }
  }
  $("placeTable").addEventListener("click", function () { place(false); });
  $("placeTray").addEventListener("click", function () { place(true); });
  function post(path, body) {
    return fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body || {}), cache: "no-store" }).then(function (r) { return r.json(); });
  }
  function act(name, body) {
    if (sending) return;
    sending = true; render();
    post("/api/traycollect/" + name, body).then(function (r) { sending = false; if (!r.ok || r.message) say(r.ok ? r.message : r.error); poll(); })
      .catch(function () { sending = false; say("No connection"); });
  }
  function stop() {
    post("/api/arm/stop").then(function (r) { say(r.ok ? "Stopped" : "STOP not sent - use the e-stop on the tablet"); })
      .catch(function () { say("STOP not sent - use the e-stop on the tablet"); });
  }
  function main() { if (S && S.moving) stop(); else act("capture"); }
  function render() {
    if (!S) return;
    var off = !S.available;
    $("trOff").hidden = !off; $("trOff").textContent = S.why || "";
    ["trPose", "trGo", "trTools", "trShot", "trCount", "trExport"].forEach(function (id) { $(id).hidden = off; });
    if (off) return;
    $("trPose").dataset.ok = S.pose.at_pose ? "1" : "0";
    $("trPose").textContent = S.pose.at_pose ? "At the tray - arrange the tools" : S.moving ? "The arm is moving - hands away" : S.blocked || "Not at the tray - " + S.pose.reason;
    $("trGo").disabled = S.pose.at_pose || S.moving || sending || !!S.blocked;
    $("trShot").classList.toggle("stop", S.moving);
    $("trShot").firstChild.textContent = S.moving ? "STOP " : "Save picture ";
    $("trShot").disabled = !S.moving && (!S.pose.at_pose || sending || S.busy_elsewhere);
    var ul = $("trTools");
    ul.textContent = "";
    S.tools.forEach(function (t) {
      var li = el("li"), b = el("button", "tr-tool", null);
      b.type = "button"; b.setAttribute("aria-pressed", String(t.on)); b.style.setProperty("--c", t.color);
      b.appendChild(el("span", "nm", t.tool.replace("_", " "))); b.appendChild(el("span", "n", String(t.n)));
      b.addEventListener("click", function () { this.blur(); act("tool", { tool: t.tool }); });
      li.appendChild(b); ul.appendChild(li);
    });
    $("trCount").textContent = S.shots + (S.shots === 1 ? " picture" : " pictures") + " of the tray";
    $("trExport").disabled = !S.has_last;
    if (Date.now() > local) $("trNotice").textContent = S.message || "";
    $("trLastBox").hidden = !S.has_last;
    if (S.has_last && $("trLast").dataset.n !== S.last) { $("trLast").dataset.n = S.last; $("trLast").src = "/traycollect/last.jpg?n=" + encodeURIComponent(S.last); }
    $("trLive").src = "/usb/color.jpg?n=" + Date.now();
  }
  function poll() {
    fetch("/api/traycollect/state", { cache: "no-store" }).then(function (r) { if (!r.ok) throw new Error("x"); return r.json(); })
      .then(function (d) { S = d; render(); }).catch(function () { say("No connection"); });
  }
  [["trGo", function () { act("go"); }], ["trShot", main], ["trExport", function () { act("export"); }]].forEach(function (p) {
    $(p[0]).addEventListener("click", function () { this.blur(); p[1](); });
  });
  document.addEventListener("keydown", function (e) {                    // before the other modes' own keys
    if (!on || e.code !== "Space" || e.ctrlKey || e.metaKey || e.altKey) return;
    e.preventDefault(); e.stopImmediatePropagation();
    if (!e.repeat && S && S.available && (S.moving || S.pose.at_pose)) main();
  }, true);
})();
