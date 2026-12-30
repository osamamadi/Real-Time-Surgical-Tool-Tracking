/* The start menu. Polls /api/menu/state every second: why a mode cannot move the arm now, and what is going on.
   The 4 links always open. This page sends nothing to the robot. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var EVERY_MS = 1000, TIMEOUT_MS = 4000;

  function put(el, text) {                       // only when it changed: a screen reader reads the line once
    if (el.textContent !== text) { el.textContent = text; }
  }

  function line(text, kind) {
    put($("line"), text);
    $("line").dataset.kind = kind;
  }

  function show(state) {
    var byKey = {};
    (state && state.modes || []).forEach(function (m) { byKey[m.key] = m; });
    document.querySelectorAll(".mode").forEach(function (a) {
      var m = byKey[a.dataset.mode], blocked = !!m && m.ok === false, why = a.querySelector(".mode-why");
      a.dataset.ok = blocked ? "no" : "yes";
      put(why, blocked ? String(m.why || "Not available now") : "");
      why.hidden = !blocked;
    });
    var robot = state && state.robot ? String(state.robot) : "";
    put($("robot-text"), robot);
    $("robot").hidden = !robot;
  }

  async function poll() {
    var ctl = new AbortController(), timer = setTimeout(function () { ctl.abort(); }, TIMEOUT_MS);
    try {
      var r = await fetch("/api/menu/state", { cache: "no-store", signal: ctl.signal });
      if (!r.ok) { throw new Error("http"); }
      var s = await r.json();
      show(s);
      if (s.busy) { line(String(s.busy), "busy"); } else { line("Choose what to do", "quiet"); }
    } catch (e) {
      show(null);                                // an old reason would be a guess
      line(e.message === "http" ? "The dashboard runs, but it cannot say what the robot is doing."
        : "The dashboard does not answer. Is its window still open?", "bad");
    } finally {
      clearTimeout(timer);
      setTimeout(poll, EVERY_MS);
    }
  }
  poll();
})();
