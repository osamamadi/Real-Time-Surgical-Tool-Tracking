/* OR live screen. Polls GET /api/state about once per second (contract: dev/live_contract.md).
   Text from the API is only ever set with textContent. No framework, no internet. */
(function () {
  "use strict";

  var POLL_MS = 1000, FETCH_TIMEOUT_MS = 3000, STALE_AFTER_S = 10, BOOT_GRACE_MS = 2500, SAVED_LOCAL_MS = 6000;
  var SVGNS = "http://www.w3.org/2000/svg";

  var $ = function (id) { return document.getElementById(id); };
  var reduceMotion = window.matchMedia ? window.matchMedia("(prefers-reduced-motion: reduce)") : { matches: false };

  var S = null;             // last good state
  var fetchedAt = 0;        // Date.now() when S arrived
  var fetchFailed = false;
  var bootAt = Date.now();
  var answering = null;     // {id, answer, at} while an answer is on its way
  var force = false;        // the next Confirm sends force:true
  var localSaved = null;    // {by, ok, until}: shown right after a Confirm, until the server sends `saved`
  var shownCheckId = null;
  var lastNums = null;
  var lastNext = null;
  var lastKit = {};

  var WORD = { ok: "OK", check: "Check", missing: "Missing", counting: "Counting", waiting: "Waiting" };
  var ICON = { ok: "i-ok", check: "i-check", missing: "i-missing", counting: "i-counting", waiting: "i-waiting" };
  var CHIP = {
    on_tray: ["i-tray", "On tray"], next: ["i-next", "Next"], out: ["i-ok", "Out"],
    check: ["i-check", "Check"], missing: ["i-missing", "Missing"], pending: ["i-pending", ""]
  };
  var HOW = { robot: [["i-robot"], "Robot"], staff: [["i-staff"], "Staff"], both: [["i-robot", "i-staff"], "Both"], none: [[], "–"] };

  // ---------- small helpers ----------
  function icon(id, cls) {
    var svg = document.createElementNS(SVGNS, "svg");
    svg.setAttribute("aria-hidden", "true");
    if (cls) svg.setAttribute("class", cls);
    var use = document.createElementNS(SVGNS, "use");
    use.setAttribute("href", "#" + id);
    svg.appendChild(use);
    return svg;
  }
  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined && text !== null) e.textContent = String(text);
    return e;
  }
  function restart(node, cls) {          // replay a one-shot CSS animation
    node.classList.remove(cls);
    void node.offsetWidth;
    node.classList.add(cls);
  }
  function post(path, body) {
    return fetch(path, {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body), cache: "no-store"
    }).then(function (r) { return r.json(); });
  }
  function isNum(v) { return typeof v === "number" && isFinite(v); }

  // ---------- rolling numbers ----------
  function roll(numEl, value, animate) {
    var box = numEl.querySelector(".roll");
    var cur = box.lastElementChild;
    var text = isNum(value) ? String(value) : "–";
    if (cur && cur.textContent === text && !cur.classList.contains("to-above") && !cur.classList.contains("to-below")) return false;
    // drop anything still leaving
    Array.prototype.slice.call(box.children).forEach(function (c) { if (c !== cur) c.remove(); });
    if (!animate || reduceMotion.matches || !cur) {
      box.textContent = "";
      box.appendChild(el("span", "", text));
      return cur && cur.textContent !== text;
    }
    var old = Number(cur.textContent), up = !isNum(value) || !isFinite(old) || value >= old;
    var next = el("span", up ? "from-below" : "from-above", text);
    box.appendChild(next);
    void next.offsetWidth;
    cur.classList.add(up ? "to-above" : "to-below");
    next.className = "";
    setTimeout(function () { if (cur.parentNode) cur.remove(); }, 700);
    return true;
  }

  // ---------- render ----------
  function render() {
    if (!S) return;
    var app = $("app");
    var phase = S.phase;
    var isEnd = phase === "end" && S.end;
    app.dataset.phase = isEnd ? "end" : phase;
    app.classList.remove("is-booting");

    renderPicture();
    $("liveView").hidden = !!isEnd;
    $("endView").hidden = !isEnd;
    if (isEnd) renderEnd(); else { renderCount(); renderNext(); renderWhy(); renderActs(); renderKit(); resetConfirm(); }
    renderCountdown();
    renderChecks();
    renderStale();
  }

  // ---------- the picture of the last look + the one status chip ----------
  function renderPicture() {
    var pic = S.picture || { state: "never", word: "No picture" }, cam = $("cam");
    var hasCam = typeof S.image === "string" && /^\/(?!\/)/.test(S.image);
    cam.dataset.s = hasCam ? pic.state : (S.manual ? pic.state : "sim");
    $("status").dataset.s = pic.state;
    $("statusWord").textContent = pic.word || "";
    var note = $("statusNote");
    note.hidden = !(hasCam && pic.taken);
    note.textContent = pic.taken ? (pic.state === "nopic" ? "Last picture " : "Picture ") + pic.taken : "";
    $("empty").hidden = hasCam || !S.manual;
    // a new frame only when the server says there is one (it changes once per look): never a placeholder
    var img = $("camImg");
    if (hasCam && img.dataset.url !== S.image) { img.dataset.url = S.image; img.src = S.image; }
    if (!hasCam) { img.hidden = true; img.removeAttribute("src"); img.dataset.url = ""; }
    $("moving").hidden = !S.arm_moving;
    $("moving").textContent = S.where ? S.where.replace("->", "→") : "Arm → camera pose";
    // simulator / replay (no camera): the tray drawn from the data takes the big place
    var big = !S.manual && !hasCam;
    $("bigMap").hidden = !big;
    $("pic").hidden = big;
    if (big) drawLiveMap($("bigMap"), S.map); else drawOverlay($("picOverlay"), S.map, S.overlay);
    $("mapBox").hidden = big || !drawSmallMap($("trayMap"), S.map);
  }
  $("camImg").addEventListener("load", function () { this.hidden = false; });
  $("camImg").addEventListener("error", function () { this.hidden = true; });

  // ---------- one plain reason (all numbers are on /engineer) ----------
  function renderWhy() {
    var w = S.why, line = $("whyLine"), arm = S.arm;
    var text = w ? (w.reason || "") : "";
    if (arm && arm.step === "above") text = "Take the " + arm.name + " from under the arm";
    if (arm && arm.step === "interrupted") text = "Arm stopped: press Look";
    line.textContent = text ? text.charAt(0).toUpperCase() + text.slice(1) : "";
    line.classList.toggle("is-unsure", !!(w && w.unsure) || !!(arm && arm.step === "interrupted"));
    $("notice").textContent = S.notice || "";
    $("nextK").textContent = arm && arm.step === "above" ? "Now" : "Next";
  }

  // ---------- buttons (real robot), each after the "Hands out of the tray" countdown ----------
  //  Hand only: Removed: <tool> / Other tool / Look
  //  Arm guide: Arm -> above <tool> / Look ; arm above a tool: Picked / Back ; interrupted: Look only
  var choosing = false, sending = false, mainKind = null;
  function renderActs() {
    var show = !!S.manual && S.phase !== "end";
    $("acts").hidden = !show;
    $("modes").hidden = !show;
    if (!show) { $("choose").hidden = true; return; }
    var ok = !!S.can_press && !sending && !fetchFailed;
    var arm = S.arm, nextName = S.default ? nameOf(S.default) : null, armMode = S.mode === "arm";
    var main = $("btnRemoved"), other = $("btnOther"), look = $("btnLook");
    if (arm && arm.step === "above") {
      mainKind = "picked"; main.textContent = "Picked: " + arm.name; main.disabled = !ok;
      other.textContent = "Back"; other.disabled = !ok; other.dataset.kind = "home";
      look.disabled = true;
    } else if (arm && arm.step === "interrupted") {
      mainKind = null; main.textContent = "Look"; main.disabled = true;
      other.textContent = "Back"; other.disabled = true; other.dataset.kind = "";
      look.disabled = !ok;
    } else if (armMode) {
      mainKind = "hover"; main.textContent = nextName ? "Arm → above " + nextName : "Arm → above";
      main.disabled = !ok || !nextName;
      other.textContent = "Other tool"; other.dataset.kind = "other";
      other.disabled = !ok || !(S.choices || []).length || S.phase === "waiting";
      look.disabled = !ok;
    } else {
      mainKind = "removed"; main.textContent = nextName ? "Removed: " + nextName : "Removed";
      main.disabled = !ok || !nextName || !(S.phase === "running" || S.phase === "start");
      other.textContent = "Other tool"; other.dataset.kind = "other";
      other.disabled = !ok || !(S.choices || []).length || S.phase === "waiting";
      look.disabled = !ok;
    }
    $("modeHand").setAttribute("aria-pressed", String(!armMode));
    $("modeArm").setAttribute("aria-pressed", String(armMode));
    $("modeArm").disabled = !S.arm_ready || !!arm || !ok;
    $("modeArm").title = S.arm_ready ? "" : "Needs the v3 robot script";
    $("modeHand").disabled = !!arm || !ok;
    var ch = $("choose");
    ch.hidden = !choosing || !ok || other.dataset.kind !== "other";
    if (!ch.hidden && ch.dataset.key !== JSON.stringify(S.choices)) {
      ch.textContent = "";
      (S.choices || []).forEach(function (c) {
        var b = el("button", "btn-choice", c.name);
        b.type = "button";
        b.addEventListener("click", function () { choosing = false; press("removed", c.id); });
        ch.appendChild(b);
      });
      var none = el("button", "btn-choice is-none", "Nothing");
      none.type = "button";
      none.addEventListener("click", function () { choosing = false; press("look", null); });
      ch.appendChild(none);
      ch.dataset.key = JSON.stringify(S.choices);
    }
  }
  function nameOf(id) {
    var c = (S.choices || []).filter(function (x) { return x.id === id; })[0];
    return c ? c.name : "#" + id;
  }
  function press(kind, id) {
    if (sending) return;
    sending = true;
    $("notice").textContent = "";
    post("/api/press", { kind: kind, id: id }).then(function (r) {
      sending = false;
      if (!r || !r.ok) $("notice").textContent = (r && r.error) || "Not sent";
      poll1();
    }).catch(function () { sending = false; $("notice").textContent = "No connection"; });
  }
  $("btnRemoved").addEventListener("click", function () {
    if (mainKind === "removed") press("removed", S && S.default);
    else if (mainKind) press(mainKind, null);
  });
  $("btnOther").addEventListener("click", function () {
    if (this.dataset.kind === "home") { press("home", null); return; }
    choosing = !choosing; if (S) renderActs();
  });
  $("btnLook").addEventListener("click", function () { press("look", null); });
  ["modeHand", "modeArm"].forEach(function (id) {
    $(id).addEventListener("click", function () {
      post("/api/mode", { mode: this.dataset.mode }).then(function (r) {
        if (!r || !r.ok) $("notice").textContent = (r && r.error) || "Not changed";
        poll1();
      }).catch(function () {});
    });
  });
  $("btnCancel").addEventListener("click", function () {
    post("/api/cancel", {}).then(poll1).catch(function () {});
  });

  function renderCountdown() {
    var p = S.press, box = $("countdown");
    box.hidden = !p;
    if (!p) return;
    $("cdN").textContent = p.n > 0 ? p.n : "";
    $("cdWhat").textContent = "then: " + (p.where || "Arm -> camera pose").replace("->", "→");
  }

  function renderCount() {
    var c = S.count;
    var box = $("count");
    var state = c ? (WORD[c.state] ? c.state : "check") : "waiting";
    box.dataset.state = state;
    $("countWord").textContent = WORD[state];
    $("countIcon").setAttribute("href", "#" + ICON[state]);

    var vals = c ? [c.on_tray, c.out, c.kit] : [null, null, null];
    var ids = ["nOn", "nOut", "nKit"];
    ids.forEach(function (id, i) {
      var changed = roll($(id), vals[i], lastNums !== null);
      if (changed && lastNums !== null && isNum(lastNums[i]) && isNum(vals[i])) restart($(id), "is-bumped");
    });
    lastNums = vals;

    var adds = !c || !isNum(c.on_tray) || (c.on_tray + c.out === c.kit);
    $("opEq").textContent = adds ? "=" : "≠";
    $("opEq").classList.toggle("is-off", !adds);
    $("sum").setAttribute("aria-label", c ? (c.on_tray + " on tray, " + c.out + " out, kit " + c.kit) : "Waiting");

    // Saved acknowledgement, from the server or right after our own Confirm
    if (localSaved && Date.now() > localSaved.until) localSaved = null;
    var sv = S.saved || localSaved;
    var show = !!sv && S.phase === "waiting";
    var saved = $("saved");
    if (show) {
      $("savedBy").textContent = sv.by || "";
      saved.classList.toggle("is-problems", sv.ok === false);
      $("savedIcon").setAttribute("href", sv.ok === false ? "#i-check" : "#i-saved");
    }
    saved.hidden = !show;
    box.classList.toggle("is-saved", show);
    box.classList.toggle("is-saved-problems", show && sv.ok === false);
  }

  function renderNext() {
    var n = typeof S.next === "string" && S.next ? S.next : null;
    var box = $("next"), name = $("nextName");
    box.classList.toggle("is-none", !n);
    if (n !== lastNext) {
      name.textContent = n || "–";
      if (n) restart(name, "is-new");
      lastNext = n;
    }
  }

  function renderKit() {
    var list = $("kit");
    var kit = Array.isArray(S.kit) ? S.kit : [];
    var key = kit.map(function (t) { return t.name; }).join("\u0000");
    if (list.dataset.key !== key) {
      list.textContent = "";
      kit.forEach(function (t) {
        var row = el("li", "kit-row");
        var name = el("span", "kit-name", t.name);
        if (isNum(t.count) && t.count > 1) name.appendChild(el("span", "kit-x", "×" + t.count));
        row.appendChild(name);
        row.appendChild(el("span", "chip"));
        list.appendChild(row);
      });
      list.dataset.key = key;
      lastKit = {};
    }
    var rows = list.children;
    kit.forEach(function (t, i) {
      var s = CHIP[t.status] ? t.status : "check";
      var row = rows[i], chip = row.lastElementChild;
      if (chip.dataset.s === s) return;
      chip.dataset.s = s;
      chip.textContent = "";
      chip.appendChild(icon(CHIP[s][0]));
      if (CHIP[s][1]) chip.appendChild(document.createTextNode(CHIP[s][1]));
      chip.setAttribute("aria-label", CHIP[s][1] || "Waiting");
      if (lastKit[i] !== undefined) restart(row, "is-changed");
      lastKit[i] = s;
    });
  }

  // ---------- please check ----------
  function renderChecks() {
    var checks = Array.isArray(S.checks) ? S.checks : [];
    var box = $("check");
    if (!checks.length) {
      box.hidden = true;
      shownCheckId = null;
      answering = null;
      return;
    }
    var c = checks[0];
    if (answering && (answering.id !== c.id && !checks.some(function (x) { return x.id === answering.id; }))) answering = null;
    if (answering && Date.now() - answering.at > 8000) answering = null;      // never lock the buttons for good

    if (c.id !== shownCheckId) {
      $("checkName").textContent = c.name || "";
      $("checkQ").textContent = c.question || "";
      $("checkErr").textContent = "";
      var wrap = $("checkAnswers");
      wrap.textContent = "";
      (c.answers || []).forEach(function (a) {
        var b = el("button", "btn-answer", a.label || a.id);
        b.type = "button";
        b.dataset.answer = a.id;
        b.addEventListener("click", function () { answer(c.id, a.id, b); });
        wrap.appendChild(b);
      });
      var wasHidden = box.hidden;
      box.hidden = false;
      if (!wasHidden) restart(box, "is-new");
      shownCheckId = c.id;
    }
    box.hidden = false;
    var more = $("checkMore");
    more.hidden = checks.length < 2;
    more.textContent = "1 of " + checks.length;

    var lock = !!answering || fetchFailed;
    Array.prototype.forEach.call($("checkAnswers").children, function (b) {
      b.disabled = lock;
      b.classList.toggle("is-chosen", !!answering && answering.id === c.id && answering.answer === b.dataset.answer);
    });
  }

  function answer(id, ans, btn) {
    if (answering) return;
    answering = { id: id, answer: ans, at: Date.now() };
    $("checkErr").textContent = "";
    renderChecks();
    post("/api/answer", { id: id, answer: ans }).then(function (r) {
      if (!r || !r.ok) {
        answering = null;
        $("checkErr").textContent = (r && r.error) || "Not sent";
        if (S) renderChecks();
      }
      // on success the box goes away when the next state no longer has this check
    }).catch(function () {
      answering = null;
      $("checkErr").textContent = "No connection";
      if (S) renderChecks();
    });
    if (btn) btn.blur();
  }

  // ---------- end of run ----------
  function renderEnd() {
    var e = S.end;
    var state = S.count && WORD[S.count.state] ? S.count.state : (e.ok ? "ok" : "missing");
    if (state === "counting" || state === "waiting") state = e.ok ? "ok" : "missing";
    $("endView").dataset.state = state;
    $("endCounted").textContent = isNum(e.counted) ? e.counted : "–";
    $("endOf").textContent = isNum(e.total) ? e.total : "–";
    $("endTotal").setAttribute("aria-label", e.counted + " of " + e.total);
    $("endWord").textContent = WORD[state];
    $("endIcon").setAttribute("href", "#" + ICON[state]);

    var list = $("endRows");
    list.textContent = "";
    (e.rows || []).forEach(function (r) {
      var row = el("li", "end-row");
      row.dataset.ok = r.ok ? "true" : "false";
      row.appendChild(icon(r.ok ? "i-ok" : "i-missing"));
      row.appendChild(el("span", "end-name", r.name));
      var n = el("span", "end-n", r.counted);
      n.appendChild(el("span", "of", " / " + r.in_kit));
      row.appendChild(n);
      var h = HOW[r.how] || HOW.none, how = el("span", "how");
      h[0].forEach(function (id) { how.appendChild(icon(id)); });
      how.appendChild(document.createTextNode(h[1]));
      row.appendChild(how);
      list.appendChild(row);
    });
    $("confirmBtn").disabled = fetchFailed;
  }

  function setForce(on) {
    force = on;
    var b = $("confirmBtn");
    b.classList.toggle("is-force", on);
    $("confirmText").textContent = on ? "Confirm with problems" : "Confirm";
    $("confirmIcon").setAttribute("href", on ? "#i-missing" : "#i-saved");
  }
  function resetConfirm() {
    if (force) setForce(false);
    $("confirmErr").textContent = "";
  }

  $("who").addEventListener("input", function () {
    this.classList.remove("is-needed");
    if ($("confirmErr").textContent === "Initials") $("confirmErr").textContent = "";
  });

  $("confirmForm").addEventListener("submit", function (ev) {
    ev.preventDefault();
    var input = $("who"), who = input.value.trim().toUpperCase(), btn = $("confirmBtn");
    if (!who) {
      input.classList.add("is-needed");
      $("confirmErr").textContent = "Initials";
      input.focus();
      return;
    }
    btn.disabled = true;
    $("confirmErr").textContent = "";
    post("/api/confirm", { who: who, force: force }).then(function (r) {
      btn.disabled = false;
      if (r && r.ok) {
        localSaved = { by: who, ok: !force && !!(S && S.end && S.end.ok), until: Date.now() + SAVED_LOCAL_MS };
        input.value = "";
        setForce(false);
        return;
      }
      if (r && r.error === "problems") { setForce(true); return; }
      $("confirmErr").textContent = (r && r.error) || "Not saved";
    }).catch(function () {
      btn.disabled = false;
      $("confirmErr").textContent = "No connection";
    });
  });

  // ---------- stale ----------
  function isStale() {
    if (!S) return Date.now() - bootAt > BOOT_GRACE_MS;
    if (fetchFailed || S.stale === true || S.age === null || !isNum(S.age)) return true;
    if (S.manual) return false;     // real robot: looks only on a press; the age is shown in the Why panel
    return S.age + (Date.now() - fetchedAt) / 1000 > STALE_AFTER_S;
  }
  function renderStale() {
    var stale = isStale(), app = $("app");
    if (!S && stale) app.classList.remove("is-booting");
    app.classList.toggle("is-stale", stale);
    app.classList.toggle("is-offline", fetchFailed || !S);
    var pill = $("stale");
    pill.hidden = !stale;
    if (stale) $("staleText").textContent = S && S.updated ? "Updated " + S.updated : "No data";
  }

  // ---------- polling ----------
  function poll1() {          // one extra poll right after a button, so the countdown shows at once
    fetch("/api/state", { cache: "no-store" }).then(function (r) { return r.json(); })
      .then(function (d) { S = d; fetchedAt = Date.now(); fetchFailed = false; render(); }).catch(function () {});
  }

  function poll() {
    var ctl = window.AbortController ? new AbortController() : null;
    var timer = ctl ? setTimeout(function () { ctl.abort(); }, FETCH_TIMEOUT_MS) : null;
    fetch("/api/state", { cache: "no-store", signal: ctl ? ctl.signal : undefined })
      .then(function (r) { if (!r.ok) throw new Error("http " + r.status); return r.json(); })
      .then(function (data) {
        S = data;
        fetchedAt = Date.now();
        fetchFailed = false;
        render();
      })
      .catch(function () {
        fetchFailed = true;
        if (S) render(); else renderStale();
      })
      .then(function () {
        if (timer) clearTimeout(timer);
        setTimeout(poll, POLL_MS);
      });
  }

  setInterval(renderStale, 500);
  setInterval(function () { if (S && S.press) poll1(); }, 250);      // the countdown ticks smoothly
  poll();
})();
