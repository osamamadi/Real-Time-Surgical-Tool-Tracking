/* USB camera check: colour + depth side by side, fps, and whether the camera looks straight down. Text from the API: textContent only. */
(function () {
  "use strict";
  var $ = function (id) { return document.getElementById(id); };
  var n = 0, S = null;
  function row(parent, k, v, cls) {
    var d = document.createElement("div");
    var a = document.createElement("span"); a.className = "k"; a.textContent = k;
    var b = document.createElement("span"); if (cls) b.className = cls; b.textContent = v;
    d.appendChild(a); d.appendChild(b); parent.appendChild(d);
  }
  function crop() {
    var svg = $("cropSvg"); svg.textContent = "";
    if (!S || !S.crop || !S.width) return;
    svg.setAttribute("viewBox", "0 0 " + S.width + " " + S.height);
    svg.setAttribute("preserveAspectRatio", "xMidYMid meet");
    var r = document.createElementNS("http://www.w3.org/2000/svg", "rect");
    r.setAttribute("x", S.crop[0]); r.setAttribute("y", S.crop[1]);
    r.setAttribute("width", S.crop[2] - S.crop[0]); r.setAttribute("height", S.crop[3] - S.crop[1]);
    r.setAttribute("fill", "none"); r.setAttribute("stroke", "#ffa23a"); r.setAttribute("stroke-width", "3");
    r.setAttribute("stroke-dasharray", "10 6");
    svg.appendChild(r);
  }
  function render() {
    if (!S) return;
    $("fps").textContent = (S.fps || 0) + " fps";
    $("age").textContent = S.age_s !== undefined ? "frame " + S.age_s + " s old" : "no frame yet";
    $("size").textContent = S.width ? S.width + " × " + S.height : "";
    $("err").hidden = !(S.error || !S.ok);
    $("err").textContent = S.error || "The camera is not streaming.";
    var f = $("facts"); f.textContent = "";
    row(f, "Camera", S.camera + "  serial " + S.serial + "  firmware " + S.firmware);
    row(f, "USB", S.usb, /^3/.test(S.usb) ? "good" : "warn");
    row(f, "Colour", S.color ? S.color.join(" × ").replace(/ × (\d+)$/, " @ $1 fps") : "?");
    row(f, "Depth", S.has_depth ? (S.depth ? S.depth.join(" × ").replace(/ × (\d+)$/, " @ $1 fps") + ", aligned to colour" : "?") : "NOT streaming", S.has_depth ? "good" : "bad");
    row(f, "Depth filters", S.filters);
    row(f, "Depth readings", S.depth_valid_share !== undefined ? Math.round(100 * S.depth_valid_share) + " % of the picture have a distance" : "-");
    row(f, "Distance at the centre", S.centre_mm ? S.centre_mm + " mm" : "-");
    var m = $("mount"); m.textContent = "";
    var p = S.plane;
    if (!p) { row(m, "Mounting", "needs depth readings of a flat surface in the middle of the picture", "warn"); return; }
    row(m, "Height above the table", p.height_mm + " mm");
    row(m, "Tilt from straight down", p.tilt_deg + "°", p.tilt_deg <= 2 ? "good" : (p.tilt_deg <= 5 ? "warn" : "bad"));
    row(m, "Table slopes along x / y", p.tilt_x_deg + "° / " + p.tilt_y_deg + "°");
    row(m, "Plane fitted on", p.points + " depth points");
    row(m, "Saved crop", S.crop ? "x " + S.crop[0] + "…" + S.crop[2] + ", y " + S.crop[1] + "…" + S.crop[3] + "  (orange frame on the colour picture)" : "none yet (draw it on the Collect data page)");
    crop();
  }
  function pics() {
    n++;
    $("color").src = "/usb/color.jpg?n=" + n;
    $("depth").src = "/usb/depth.jpg?lo=" + (Number($("lo").value) || 300) + "&hi=" + (Number($("hi").value) || 700) + "&n=" + n;
  }
  function poll() {
    fetch("/api/usb/state", { cache: "no-store" }).then(function (r) { if (!r.ok) throw new Error("x"); return r.json(); })
      .then(function (d) { S = d; render(); })
      .catch(function () { $("err").hidden = false; $("err").textContent = "The dashboard has no USB camera (start it with --source usb)."; });
  }
  setInterval(poll, 700);
  setInterval(pics, 250);
  poll(); pics();
})();
