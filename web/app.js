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
    const error = Object.assign(new Error(msg.message), { download: msg.download });
    job.reject(error);
    if (msg.fatal) stopWorker(error);
  };
  worker.onerror = (e) => {
    // Without a message, one of the worker's own files did not load.
    const text = e.message || "Could not download the builder. Check the network, then try again. If it keeps happening, use a current Chrome, Edge, Firefox or Safari.";
    stopWorker(Object.assign(new Error(text), { download: !e.message }));
  };
}

// Whatever still waits for this worker would never get an answer, so it fails too.
function stopWorker(error) {
  if (worker) worker.terminate();
  worker = null;
  for (const job of waiting.values()) job.reject(error);
  waiting.clear();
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
let sample = false; // whether it is the sample robot
const count = (what, ...about) => window.cad2Count?.[what](...about); // count.js
let configText = "";
const list = window.cad2Mechanisms($("mechanisms"), { spins: true, ratios: true }); // mechanisms.js
let found = null; // what the export says about its mechanisms
const motors = new Map(); // joint -> what was typed for its motors: { count, model, reduction, diameter, unit }
const opened = new Set(); // the joints whose parts keep their openings, and FRAME
const FRAME = ""; // no joint has this name
let driveModel = null; // the drive motor that the person chose, or null while it is the guess
let unread = ""; // what to do first, when the files chosen now could not be read
let looked = false; // whether the list shows the export that is chosen now
let look = 0; // the newest look at an export; older answers are ignored
let busy = false;
let settled = null; // what was typed for the last robot, so that another robot can start over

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

// A file that can't be read is explained under the box it was chosen in. An export problem can also come from the
// config, so the box is the one that changed last.
function showFileError(error, box) {
  box.after($("file-error"));
  $("file-error").after($("retry"));
  $("retry").hidden = !error.download;
  $("retry").onclick = () => lookAtExport(box);
  $("file-error").textContent = error.message;
  $("file-error").hidden = false;
  $("file-error").scrollIntoView({ behavior: "smooth", block: "nearest" });
}

function refresh() {
  $("build").disabled = busy || !exportFile || !looked;
  $("build-hint").textContent = unread || (exportFile ? "Reading the export first." : "Choose an export zip first.");
}

const typed = () => ({ mass: $("mass").value, "leave-out": $("leave-out").value });

// Clear what belongs to the last robot. What was typed since then is for this one, so it stays.
function startOver() {
  for (const [id, value] of Object.entries(settled || {})) {
    if ($(id).value === value) $(id).value = $(id).defaultValue;
  }
}

async function lookAtExport(box) {
  const mine = ++look;
  looked = false;
  unread = "";
  $("error").hidden = $("file-error").hidden = $("retry").hidden = true;
  $("mechanisms").hidden = $("openings-box").hidden = $("motors-step").hidden = true;
  $("leave-out-row").hidden = $("name-row").hidden = !!configText;
  $("config-clear").hidden = !configText;
  refresh();
  $("inspect-status").hidden = false;
  $("inspect-status").textContent = "Your robot's mechanisms will be listed here.";
  if (!exportFile) return;
  try {
    const zip = await exportFile.arrayBuffer();
    const { found: answer } = await ask("inspect", { zip, zipName: exportFile.name, config: configText }, (text) => {
      if (mine === look) $("inspect-status").textContent = `${text}. The first time takes a little while.`;
    });
    if (mine !== look) return;
    found = answer;
    if (list.show(found)) {
      startOver();
      motors.clear();
      opened.clear();
      $("openings-box").open = false;
      driveModel = null;
      $("drive-kind").value = $("drive-reduction").value = "";
      $("drive-per-side").value = 2;
    }
    drawMotors();
    drawOpenings();
    settled = typed();
    looked = true;
    count("listed");
    $("mechanisms").hidden = $("openings-box").hidden = false;
    $("motors-step").hidden = false;
    $("mechanism-motors").hidden = !found.mates.length;
    $("inspect-status").hidden = true;
    $("parts-hint").hidden = found.from_config;
  } catch (e) {
    if (mine !== look) return;
    unread = e.download ? "Click Try again first." : `Choose another ${box === $("drop") ? "export zip" : "config"} first.`;
    $("inspect-status").textContent = "The mechanisms could not be read.";
    showFileError(e, box);
    count("unreadable", e.message);
  } finally {
    refresh();
  }
}

// One row for each mechanism that has a motor of its own. A mate that moves with another has none.
function drivers() {
  const links = list.links(); // empty with a config, which has one mate for each signal
  return found.mates.filter((m) => !links[m.joint]?.with);
}

const motorChoices = () => [...found.motor_models.map(([value, text]) => new Option(text, value)), new Option("Other, or not sure", "")];

function drawDrive() {
  const kind = $("drive-kind").value;
  for (const e of document.querySelectorAll("#motors-box :is(.swerve, .tank)")) e.hidden = !e.classList.contains(kind);
}
$("drive-kind").onchange = drawDrive;
$("drive-model").onchange = () => (driveModel = $("drive-model").value);

function chosenDrive() {
  const kind = $("drive-kind").value;
  if (!kind) return null;
  const reduction = Number($("drive-reduction").value);
  if (!(reduction > 0)) throw new Error("The drivetrain needs its gear reduction, a number above 0. Or set the drivetrain to Not set.");
  const drive = { kind, reduction, model: $("drive-model").value || null };
  if (kind === "tank") drive.per_side = Number($("drive-per-side").value);
  return drive;
}

function drawMotors() {
  const guessed = found.drive_motor || drivers().some((m) => m.motor);
  $("drive-model").replaceChildren(...motorChoices());
  $("drive-model").value = driveModel ?? found.drive_motor;
  if (found.tank) Object.assign($("drive-tank"), { disabled: false, textContent: "Tank" });
  drawDrive();
  $("motors-found").hidden = !found.motors_found;
  $("motors-found").textContent = `Found in your CAD: ${found.motors_found}. ${guessed ? "The motors below are guessed from that. Change them if they're wrong." : "That isn't enough to guess which motor is where, so choose them below."}`;
  $("motor-rows").replaceChildren(...drivers().map((m) => {
    if (!motors.has(m.joint)) motors.set(m.joint, { count: "", reduction: "", diameter: "", unit: "in" });
    const typed = motors.get(m.joint);
    const box = (key, about, step) => {
      const input = el("input", { type: "number", min: "0", step, value: typed[key], inputMode: "decimal" });
      input.setAttribute("aria-label", `${m.label}: ${about}`);
      input.oninput = () => (typed[key] = input.validity.badInput ? "?" : input.value);
      return input;
    };
    const unit = el("select", {}, new Option("in", "in"), new Option("mm", "mm"));
    unit.setAttribute("aria-label", `${m.label}: unit of the diameter`);
    unit.value = typed.unit;
    unit.onchange = () => (typed.unit = unit.value);
    const model = el("select", {}, ...motorChoices());
    model.setAttribute("aria-label", `${m.label}: which motor`);
    model.value = typed.model ?? m.motor; // the guess, until the person chooses
    model.onchange = () => (typed.model = model.value);
    return el("tr", {},
      el("th", { scope: "row", textContent: m.label }),
      el("td", {}, box("count", "how many motors", "1")),
      el("td", {}, model),
      el("td", {}, box("reduction", "gear reduction", "any")),
      el("td", {}, ...(m.units === "m" ? [box("diameter", "spool, sprocket or pulley diameter", "any"), " ", unit] : ["Not needed"])));
  }));
}

// One box for each mechanism, with everything that moves with it, and one for the frame.
function drawOpenings() {
  const places = [...drivers().map((m) => [m.joint, m.label]), [FRAME, "The frame, with the wheels"]];
  $("openings").replaceChildren(...places.map(([joint, text]) => {
    const box = el("input", { type: "checkbox", checked: opened.has(joint) });
    box.onchange = () => (box.checked ? opened.add(joint) : opened.delete(joint));
    return el("label", {}, box, el("span", { textContent: text }));
  }));
}

// Linking mates changes which ones have a motor. The list draws itself first, then the event gets here.
for (const type of ["click", "change"]) $("mechanisms").addEventListener(type, () => { drawMotors(); drawOpenings(); });

function chosenMotors() {
  const chosen = {};
  for (const m of drivers()) {
    const { count, model = m.motor, reduction, diameter, unit } = motors.get(m.joint);
    const slides = m.units === "m";
    if (!count && !reduction && !(slides && diameter)) continue; // a guessed motor doesn't fill in a row
    const values = [count, reduction, ...(slides ? [diameter] : [])].map(Number);
    if (!values.every((v) => v > 0) || !Number.isInteger(values[0])) {
      throw new Error(`The motors of ${m.label} need a whole number of motors${slides ? ", the gear reduction and the diameter, all" : " and the gear reduction, both"} above 0. Or leave the row without numbers.`);
    }
    chosen[m.joint] = { count: values[0], reduction: values[1], model: model || null };
    if (slides) {
      const meters = values[2] * (unit === "in" ? 0.0254 : 0.001);
      if (meters > 0.3) throw new Error(`The spool, sprocket or pulley of ${m.label} is too big: ${diameter} ${unit}. Check the number and its unit.`);
      chosen[m.joint].radius = meters / 2;
    }
  }
  return chosen;
}

function options() {
  const mass = $("mass").value.trim();
  if (!$("mass").validity.valid || (mass && !(Number(mass) > 0))) throw new Error("The robot's weight must be a number above 0. Leave it empty to use the CAD's.");
  return {
    config: configText,
    name: $("name").value,
    links: list.links(),
    spin: list.spinning(),
    leave_out: $("leave-out").value.split(",").map((s) => s.trim()).filter(Boolean),
    robot_mass: mass ? Number(mass) * Number($("mass-unit").value) : null,
    openings: drivers().map((m) => m.joint).filter((joint) => opened.has(joint)),
    open_frame: opened.has(FRAME),
    drive: chosenDrive(),
    motors: chosenMotors(),
  };
}

async function build() {
  $("error").hidden = true;
  count("started", sample);
  let timer = null;
  try {
    const chosen = options();
    settled = typed();
    busy = true;
    $("inputs").inert = true;
    refresh();
    $("stage").textContent = "Starting";
    const patience = chosen.open_frame ? "With the frame's openings, this can take a few minutes." : "A full robot can take a minute.";
    $("elapsed").textContent = patience;
    $("build").hidden = $("back").hidden = true;
    $("progress").hidden = false;
    $("progress").scrollIntoView({ behavior: "smooth", block: "nearest" });
    const start = Date.now();
    timer = setInterval(() => ($("elapsed").textContent = `${Math.round((Date.now() - start) / 1000)} s. ${patience}`), 1000);
    const zip = await exportFile.arrayBuffer();
    const done = await ask("build", { zip, zipName: exportFile.name, options: chosen }, (text) => ($("stage").textContent = text));
    showResult(done);
    count("finished", sample, (Date.now() - start) / 1000, exportFile.size);
  } catch (e) {
    $("build").hidden = false;
    $("back").hidden = !urls.length; // the last result is still there
    showError(e);
    count("failed", e.message);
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
  const pounds = Math.round(job.mass_kg / KG_PER_LB);
  const facts = [
    [`It weighs ${job.mass_kg.toFixed(1)} kg (${pounds} lb).`],
    [n ? `It has ${n} ${n === 1 ? "slider" : "sliders"}.` : "Nothing on it moves."],
    job.check.lean < LEAN
      ? ["MuJoCo opened it, and it stands level."]
      : [`MuJoCo opened it, but it leans ${job.check.lean.toFixed(0)}°. Something in the CAD may stick out below the wheels, such as a helper cube. Add its name to Parts to leave out, then build again.`, "warn"],
    ...job.notes.map((note) => [note.replace("pass --robot-mass", "enter it in step 3").replace(/^chassis keeps/, "The frame keeps"), note.startsWith("Changed") || note.includes("keeps its openings") ? "" : "warn"]),
  ];
  $("facts").replaceChildren(...facts.map(([textContent, className = ""]) => el("li", { textContent, className })));
  $("download").href = url(data, "application/zip");
  $("download").download = name;
  $("drive").textContent = job.drive;
  $("yaps-height-part").hidden = !job.yaps_height;
  $("yaps-height").textContent = job.yaps_height;
  $("yaps-drivetrain-part").hidden = !job.drivetrain;
  $("yaps-drivetrain-change").hidden = !job.drivetrain.includes("(MOTOR)");
  $("yaps-drivetrain").textContent = job.drivetrain;
  $("yaps-drivetrain-config").textContent = job.tank ? "TankRobotSimConfig" : "RobotSimConfig";
  $("yaps-tank").hidden = !job.tank;
  $("yaps-motors-part").hidden = !job.motors.length;
  $("yaps-motor-change").hidden = !job.motors.some((line) => line.includes(" MOTOR, "));
  $("yaps-motors").textContent = job.motors.join(",\n");
  $("yaps").hidden = !job.yaps_height && !job.drivetrain && !job.motors.length;
  $("copy-drive").textContent = $("copy-yaps-height").textContent = $("copy-yaps-drivetrain").textContent = $("copy-yaps-motors").textContent = "Copy";
  $("picture").src = url(picture, "image/png");
  $("picture").alt = `${job.robot_name}, as exported`;
  $("weighed").textContent = $("mass-unit").value === "1" ? `${job.mass_kg.toFixed(1)} kg` : `${pounds} lb`;
  $("sliders").hidden = !n;
  $("slider-rows").replaceChildren(...job.signals.map((s) => el("tr", {},
    el("th", { scope: "row", textContent: s.signal }),
    el("td", { textContent: s.command === "velocity" ? "Speed" : "Position" }),
    el("td", { textContent: sliderRange(s) }))));
  show("result");
  $("result-title").focus({ preventScroll: true });
}

for (const id of ["drive", "yaps-height", "yaps-drivetrain", "yaps-motors"]) {
  $(`copy-${id}`).onclick = async () => {
    try {
      await navigator.clipboard.writeText($(id).textContent);
      $(`copy-${id}`).textContent = "Copied";
    } catch {
      getSelection().selectAllChildren($(id)); // copying was refused, so select it for the person to copy
    }
  };
}

// The numbers as MuJoCo's viewer shows them: meters, radians, or those per second.
function sliderRange({ range, units }) {
  if (!range || range.includes(null)) return `No limits, in ${units}`;
  return `${range.map((v) => String(Number(v.toFixed(2))).replace("-", "−")).join(" to ")} ${units}`;
}

// The page shows either the steps or the finished robot. Going back keeps every choice.
function show(what) {
  const done = what === "result";
  $("result").hidden = !done;
  $("inputs").hidden = $("cover").hidden = $("build").hidden = done;
  window.scrollTo(0, 0);
}
$("again").onclick = () => {
  show("inputs");
  $("back").hidden = false;
  $("back").focus({ preventScroll: true });
};
$("back").onclick = () => {
  show("result");
  $("result-title").focus({ preventScroll: true });
};

function choose(file, isSample = false) {
  exportFile = file;
  sample = isSample;
  if (file) count("file");
  $("name").value = file ? file.name.replace(/\.zip$/i, "").slice(0, 60) : "";
  $("drop").classList.toggle("has-file", !!exportFile);
  $("drop-text").textContent = exportFile ? `${exportFile.name}, ${Math.max(0.1, exportFile.size / 1e6).toFixed(1)} MB` : "Drop the export zip here, or choose it";
  lookAtExport($("drop"));
}
$("zip-file").onchange = (e) => choose(e.target.files[0] || null);
$("sample").onclick = async () => {
  try {
    const r = await fetch("sample.zip", { cache: "no-cache" });
    if (!r.ok) throw new Error("The sample robot could not be downloaded. Check the network, then try again.");
    $("zip-file").value = "";
    choose(new File([await r.blob()], "sample.zip"), true);
  } catch (e) {
    showFileError(e, $("drop"));
  }
};
for (const [type, over] of [["dragenter", true], ["dragover", true], ["dragleave", false], ["drop", false]]) {
  $("drop").addEventListener(type, () => $("drop").classList.toggle("over", over));
}
$("config-file").onchange = async (e) => {
  configText = e.target.files[0] ? await e.target.files[0].text() : "";
  lookAtExport($("config-field"));
};
$("config-clear").onclick = () => {
  $("config-file").value = "";
  configText = "";
  lookAtExport($("drop"));
};
$("build").onclick = build;
$("download").addEventListener("click", () => count("used", "model"));
$("copy-drive").addEventListener("click", () => count("used", "copy-drive"));
document.querySelector('#result a[href*="/mujoco/"]').addEventListener("click", () => count("used", "get-mujoco"));

fetch("site-info.json", { cache: "no-cache" }).then((r) => r.json()).then((info) => {
  $("version").textContent = `cad2yaps ${info.cad2yaps} (${info.commit}).`;
}).catch(() => {});
ask("load").catch(() => {}); // start downloading while the person finds their file; a failure shows up when they build
