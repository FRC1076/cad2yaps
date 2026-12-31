// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// The page's worker: loads Python (Pyodide), cad2ascope, cad2yaps and MuJoCo once, then builds robots.
//
// The page sends {id, cmd, ...}. It gets back {id, type: "stage", text} while this works, then {id, type: "done", ...}
// or {id, type: "error", message, fatal, download}. After a fatal error the page starts a new worker. With download,
// this worker could not start, so trying again may be all it takes.
import { tryRobot } from "./robot-check.js";

const site = new URL(".", import.meta.url).href;
const TOO_BIG =
  "The browser ran out of memory. Export again with Coarse chosen in Onshape's export dialog, close other tabs, and try again.";
const NO_DOWNLOAD =
  "Could not download everything this page needs. Check the network, then try again. If it keeps happening, use a current Chrome, Edge, Firefox or Safari.";
let loading = null;
let ready = null;
let stageTo = () => {};

async function get(path) {
  const r = await fetch(site + path, { cache: "no-cache" }); // ask if it changed: a saved one can be older than this page
  if (!r.ok) throw new Error(`Could not download ${path} (HTTP ${r.status}). Check the network, then try again.`);
  return r;
}

// When Pyodide's main file fails to download, loadPyodide only writes a warning and never answers. That file goes
// through WebAssembly.instantiateStreaming, so a failure there ends the wait.
function startPyodide(loadPyodide, options) {
  const real = WebAssembly.instantiateStreaming;
  return new Promise((resolve, reject) => {
    WebAssembly.instantiateStreaming = (...args) => {
      const started = real.apply(WebAssembly, args);
      started.catch(reject);
      return started;
    };
    loadPyodide(options).then(resolve, reject);
  }).finally(() => (WebAssembly.instantiateStreaming = real));
}

async function load() {
  const info = await (await get("site-info.json")).json();
  stageTo("Loading Python");
  const { loadPyodide } = await import(site + "pyodide/pyodide.mjs");
  const py = await startPyodide(loadPyodide, { indexURL: site + "pyodide/" });
  stageTo("Loading the math libraries");
  // Pyodide goes on without a package that fails to download, and only says so here.
  const failed = [];
  await py.loadPackage(info.pyodide_packages, { messageCallback: () => {}, errorCallback: (text) => failed.push(text) });
  if (failed.length) throw new Error(failed.join("\n"));
  stageTo("Loading cad2ascope, cad2yaps and MuJoCo");
  const micropip = py.pyimport("micropip");
  await micropip.install([site + info.wheels.trimesh, site + info.wheels.fast_simplification]);
  micropip.destroy();
  // Both wheels ask for Python 3.12 and Pyodide's is newer, so unpack them instead of installing them.
  for (const name of ["cad2ascope", "cad2yaps"]) {
    py.unpackArchive(await (await get(info.wheels[name])).arrayBuffer(), "zip", { extractDir: "/lib/wheels" });
  }
  py.runPython("import sys; sys.path.insert(0, '/lib/wheels')");
  const web = py.pyimport("cad2yaps.web");
  py.FS.mkdirTree("/work/in");
  const { default: loadMujoco } = await import(site + "mujoco/mujoco.js");
  const mujoco = await loadMujoco();
  return { py, web, mujoco };
}

function call(fn, ...args) {
  const out = JSON.parse(fn(...args));
  if (out.error) throw Object.assign(new Error(out.error), { fatal: !!out.fatal });
  return out;
}

function withExport(py, msg, use) {
  const path = "/work/in/" + msg.zipName.replace(/[\\/]/g, "_");
  py.FS.writeFile(path, new Uint8Array(msg.zip));
  try {
    return use(path);
  } finally {
    try { py.FS.unlink(path); } catch (_) { /* already gone */ }
  }
}

const commands = {
  load: () => ({}),
  inspect: ({ py, web }, msg) => ({ found: withExport(py, msg, (p) => call(web.inspect, p, msg.config || "")) }),
  build({ py, web, mujoco }, msg, stage) {
    const job = withExport(py, msg, (p) => call(web.build, p, JSON.stringify(msg.options), stage));
    stage("Opening it in MuJoCo");
    const meshes = py.FS.readdir(job.folder + "/meshes")
      .filter((n) => n.endsWith(".stl"))
      .map((n) => ["meshes/" + n, py.FS.readFile(`${job.folder}/meshes/${n}`)]);
    const xml = py.FS.readFile(job.folder + "/robot.xml", { encoding: "utf8" });
    try {
      job.check = tryRobot(mujoco, xml, meshes, job.signals);
      if (job.motors.length) tryRobot(mujoco, py.FS.readFile(job.folder + "/robot-motors.xml", { encoding: "utf8" }), meshes, []); // hangs loose without robot code
    } catch (e) {
      const why = typeof e === "number" ? "an internal error" : (e && e.message) || e;
      throw Object.assign(new Error(`MuJoCo could not open this robot: ${why}`), { fatal: true });
    }
    stage("Zipping");
    const pair = web.download();
    const [name, data] = pair.toJs();
    pair.destroy();
    return { job, name, data, picture: py.FS.readFile(job.picture) };
  },
};

onmessage = async ({ data: msg }) => {
  const stage = (text) => postMessage({ id: msg.id, type: "stage", text: String(text) });
  stageTo = stage;
  try {
    loading = loading || load();
    ready = await loading;
    postMessage({ id: msg.id, type: "done", ...commands[msg.cmd](ready, msg, stage) });
  } catch (err) {
    const text = String((err && err.message) || err);
    // While they start, MuJoCo and Pyodide also say "Aborted(" when a file of theirs fails to download.
    const oom = /out of memory|Aborted\(OOM|memory access out of bounds|allocation failed/i.test(text) || (!!ready && text.includes("Aborted("));
    const download = !ready && !oom;
    if (download) console.error(err); // the page shows no details
    const message = oom ? TOO_BIG : download ? NO_DOWNLOAD : text;
    postMessage({ id: msg.id, type: "error", message, fatal: oom || !!(err && err.fatal) || !ready, download });
  }
};
