// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// The page itself. All the work is in worker.js, so the page stays responsive.

const $ = (id) => document.getElementById(id);
const KG_PER_LB = 0.45359237;
const LEAN = 2; // degrees; less than this is the robot settling on its wheels

let worker = null;
let lastId = 0;
const waiting = new Map();

function startWorker() {
  worker = new Worker("worker.js", { type: "module" });
  worker.onmessage = ({ data: msg }) => {
    const job = waiting.get(msg.id);
    if (!job) return;
    if (msg.type === "stage") return job.stage(msg.text);
    waiting.delete(msg.id);
    if (msg.type === "done") return job.resolve(msg);
    if (msg.fatal) stopWorker();
    job.reject(new Error(msg.message));
  };
  worker.onerror = (e) => {
    const error = new Error(e.message || "This browser could not start the builder. Try a current Chrome, Edge, Firefox or Safari.");
    stopWorker();
    for (const job of waiting.values()) job.reject(error);
    waiting.clear();
  };
}

function stopWorker() {
  if (worker) worker.terminate();
  worker = null;
}

function ask(cmd, fields = {}, stage = () => {}) {
  if (!worker) startWorker();
  const id = ++lastId;
  return new Promise((resolve, reject) => {
    waiting.set(id, { resolve, reject, stage });
    worker.postMessage({ id, cmd, ...fields });
  });
}

let exportFile = null;
let configText = "";
let mates = [];
let look = 0; // the newest look at an export; older answers are ignored
let busy = false;

const el = (tag, props = {}, ...children) => {
  const e = Object.assign(document.createElement(tag), props);
  e.append(...children);
  return e;
};

function showError(error) {
  $("error-text").textContent = error.message;
  $("error").hidden = false;
  $("error").scrollIntoView({ behavior: "smooth", block: "nearest" });
}

function refresh() {
  $("build").disabled = busy || !exportFile || !mates.ready;
}

async function lookAtExport() {
  const mine = ++look;
  mates = [];
  $("parts").hidden = $("error").hidden = $("result").hidden = true;
  $("leave-out-row").hidden = $("name-row").hidden = !!configText;
  $("config-clear").hidden = !configText;
  refresh();
  if (!exportFile) return;
  try {
    const zip = await exportFile.arrayBuffer();
    const { found } = await ask("inspect", { zip, zipName: exportFile.name, config: configText }, (text) => {
      if (mine === look) $("inspect-status").textContent = `${text}. The first time takes a little while.`;
    });
    if (mine !== look) return;
    showParts(found);
  } catch (e) {
    if (mine === look) showError(e);
  } finally {
    if (mine === look) $("inspect-status").textContent = "";
    refresh();
  }
}

function showParts(found) {
  mates = found.mates;
  mates.ready = true;
  $("parts").hidden = false;
  $("parts").classList.toggle("from-config", found.from_config);
  $("parts-hint").hidden = found.from_config || !mates.length;
  if (!mates.length) {
    $("rows").replaceChildren(el("tr", {}, el("td", { colSpan: 5, textContent: "Nothing moves in this export. To make a mate move, start its name with j_ in Onshape and export again." })));
  } else {
    $("rows").replaceChildren(...mates.map(row));
  }
  $("suggestions").replaceChildren(
    ...found.suggestions.map((s) => {
      const label = s.name.replace(/^j_/, "");
      const button = el("button", { type: "button", className: "secondary", textContent: `Move all ${s.joints.length} ${label} parts together` });
      button.onclick = () => {
        const [leader, ...rest] = s.joints;
        for (const m of mates) {
          if (m.joint === leader) m.link.value = "";
          if (rest.includes(m.joint)) m.link.value = leader;
        }
        followLeaders();
        button.remove();
      };
      return button;
    }),
  );
  followLeaders();
}

function row(m) {
  m.link = el("select", { ariaLabel: `${m.label} moves with` }, el("option", { value: "", textContent: "on its own" }));
  for (const other of mates) {
    if (other !== m && other.units === m.units) m.link.append(el("option", { value: other.joint, textContent: other.label }));
  }
  m.link.value = m.with;
  m.reverse = el("input", { type: "checkbox", ariaLabel: `${m.label} is reversed` });
  m.spin = el("input", { type: "checkbox", checked: m.spins, ariaLabel: `${m.label} spins` });
  m.link.onchange = followLeaders;
  m.spin.onchange = followLeaders;
  const cell = (child, className = "") => el("td", { className }, child);
  return el("tr", {}, cell(m.label), cell(m.units === "m" ? "slides" : "turns"), cell(m.link, "link"), cell(m.reverse, "link"), cell(m.spin));
}

function followLeaders() {
  // A linked part has no command of its own, so its Spins box shows its leader's.
  for (const m of mates) {
    const leader = mates.find((o) => o.joint === m.link.value);
    m.spin.disabled = !!leader;
    if (leader) m.spin.checked = leader.spin.checked;
  }
}

function options() {
  const links = {};
  if (!configText) for (const m of mates) links[m.joint] = { with: m.link.value, reverse: m.reverse.checked };
  const mass = $("mass").value.trim();
  if (!$("mass").validity.valid || (mass && !(Number(mass) > 0))) throw new Error("The robot's weight must be a number above 0. Leave it empty to use the CAD's.");
  return {
    config: configText,
    name: $("name").value,
    links,
    spin: mates.filter((m) => m.spin.checked && !m.spin.disabled).map((m) => m.joint),
    leave_out: $("leave-out").value.split(",").map((s) => s.trim()).filter(Boolean),
    robot_mass: mass ? Number(mass) * Number($("mass-unit").value) : null,
  };
}

async function build() {
  $("error").hidden = $("result").hidden = true;
  let timer = null;
  try {
    const chosen = options();
    busy = true;
    $("inputs").inert = true;
    refresh();
    $("stage").textContent = "Starting";
    $("elapsed").textContent = "A full robot can take a minute.";
    $("progress").hidden = false;
    $("progress").scrollIntoView({ behavior: "smooth", block: "nearest" });
    const start = Date.now();
    timer = setInterval(() => ($("elapsed").textContent = `${Math.round((Date.now() - start) / 1000)} s. A full robot can take a minute.`), 1000);
    const zip = await exportFile.arrayBuffer();
    const done = await ask("build", { zip, zipName: exportFile.name, options: chosen }, (text) => ($("stage").textContent = text));
    showResult(done);
  } catch (e) {
    showError(e);
  } finally {
    clearInterval(timer);
    busy = false;
    $("inputs").inert = false;
    $("progress").hidden = true;
    refresh();
  }
}

let urls = [];
function url(data, type) {
  urls.push(URL.createObjectURL(new Blob([data], { type })));
  return urls.at(-1);
}

function showResult({ job, name, data, picture }) {
  urls.forEach((u) => URL.revokeObjectURL(u));
  urls = [];
  $("result-title").textContent = `${job.robot_name} is ready`;
  const n = job.signals.length;
  const facts = [
    [`It weighs ${job.mass_kg.toFixed(1)} kg (${Math.round(job.mass_kg / KG_PER_LB)} lb).`],
    [n ? `It has ${n} ${n === 1 ? "slider" : "sliders"}: ${job.signals.map((s) => s.signal).join(", ")}.` : "Nothing on it moves."],
    job.check.lean < LEAN
      ? ["MuJoCo opened it, and it stands level."]
      : [`MuJoCo opened it, but it leans ${job.check.lean.toFixed(0)}°. Something in the CAD may stick out below the wheels, such as a helper cube. Add its name under More settings, Parts to leave out, and build again.`, "warn"],
    ...job.notes.map((note) => [note.replace("pass --robot-mass", "enter it under More settings"), note.startsWith("Changed") ? "" : "warn"]),
  ];
  $("facts").replaceChildren(...facts.map(([textContent, className = ""]) => el("li", { textContent, className })));
  $("download").href = url(data, "application/zip");
  $("download").download = name;
  $("picture").src = url(picture, "image/png");
  $("picture").alt = `${job.robot_name}, as exported`;
  $("result").hidden = false;
  $("result").scrollIntoView({ behavior: "smooth", block: "start" });
}

function choose(file) {
  exportFile = file;
  $("name").value = file ? file.name.replace(/\.zip$/i, "").slice(0, 60) : "";
  $("drop").classList.toggle("has-file", !!exportFile);
  $("drop-text").textContent = exportFile ? exportFile.name : "Choose the export zip, or drop it here";
  lookAtExport();
}
$("zip-file").onchange = (e) => choose(e.target.files[0] || null);
$("sample").onclick = async () => {
  try {
    const r = await fetch("sample.zip");
    if (!r.ok) throw new Error("The sample robot could not be downloaded. Check the network, then try again.");
    $("zip-file").value = "";
    choose(new File([await r.blob()], "sample.zip"));
  } catch (e) {
    showError(e);
  }
};
for (const [type, over] of [["dragenter", true], ["dragover", true], ["dragleave", false], ["drop", false]]) {
  $("drop").addEventListener(type, () => $("drop").classList.toggle("over", over));
}
$("config-file").onchange = async (e) => {
  configText = e.target.files[0] ? await e.target.files[0].text() : "";
  lookAtExport();
};
$("config-clear").onclick = () => {
  $("config-file").value = "";
  configText = "";
  lookAtExport();
};
$("build").onclick = build;

fetch("site-info.json").then((r) => r.json()).then((info) => {
  $("version").textContent = `cad2yaps ${info.cad2yaps} (${info.commit}).`;
}).catch(() => {});
ask("load").catch(() => {}); // start downloading while the person finds their file; a failure shows up when they build
