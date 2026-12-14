"use strict";
const $ = (id) => document.getElementById(id);

function input(type, value, label, attrs) {
  const i = document.createElement("input");
  i.type = type;
  i.value = value;
  i.setAttribute("aria-label", label);
  for (const k in attrs || {}) i.setAttribute(k, attrs[k]);
  return i;
}

function addRow(it) {
  const tr = document.createElement("tr");
  const cells = [input("text", it.name, "Tool name", { maxlength: 40 }),
                 input("number", it.type, "Camera number", { min: 0, step: 1 }),
                 input("number", it.count, "How many", { min: 1, max: 20, step: 1 })];
  for (const c of cells) { const td = document.createElement("td"); td.appendChild(c); tr.appendChild(td); }
  const td = document.createElement("td");
  const del = document.createElement("button");
  del.type = "button";
  del.className = "btn plain";
  del.textContent = "✕";
  del.setAttribute("aria-label", "Remove this tool");
  del.addEventListener("click", () => tr.remove());
  td.appendChild(del);
  tr.appendChild(td);
  $("rows").appendChild(tr);
}

function read() {
  return [...$("rows").children].map((tr) => {
    const [n, t, c] = tr.querySelectorAll("input");
    return { name: n.value.trim(), type: t.value === "" ? null : Number(t.value), count: c.value === "" ? null : Number(c.value) };
  });
}

function toast(msg) {
  const t = $("toast");
  t.textContent = msg;
  t.hidden = false;
  setTimeout(() => { t.hidden = true; }, 3000);
}

async function load() {
  const s = await (await fetch("/api/state", { cache: "no-store" })).json();
  $("rows").replaceChildren();
  s.kit.forEach(addRow);
  const locked = s.phase !== "waiting";
  $("save").disabled = locked;
  if (locked) { $("err").textContent = "A run is going: the kit list can be changed after it is confirmed and the tray is empty."; $("err").hidden = false; }
}

// the 9-tool set of the data collection: same names and camera numbers as tray_brain/tools.json (number = YOLO class id + 1)
const NEW_TOOLS = [["scissors_large", 4], ["scissors_small", 5], ["tweezers", 6], ["gauze_ball", 7], ["dressing_pack", 8],
                   ["sterile_wrap_blue", 9]];
$("addNine").addEventListener("click", () => {
  const have = new Set(read().map((x) => x.type));
  for (const [name, type] of NEW_TOOLS) if (!have.has(type)) addRow({ name, type, count: 1 });
});
$("add").addEventListener("click", () => addRow({ name: "", type: "", count: 1 }));
$("save").addEventListener("click", async () => {
  const r = await fetch("/api/kit", { method: "POST", headers: { "Content-Type": "application/json" },
                                     body: JSON.stringify({ kit: read() }) });
  const j = await r.json();
  $("err").hidden = j.ok;
  $("err").textContent = j.error || "";
  if (j.ok) toast("Kit list saved.");
});
load();
