// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// Builds one robot from a finished site (scripts/build-web.py) in Node, the way web/worker.js does in a browser.
//
// Usage: node tests/pyodide_runner.mjs <site folder> <export.zip> <options JSON> <zip to write>
// Prints the page's job as JSON.

import { readFileSync, writeFileSync } from "node:fs";
import { basename, resolve } from "node:path";
import { pathToFileURL } from "node:url";

const [site, zip, options, out] = process.argv.slice(2);
const at = (path) => resolve(site, path);
const load = (path) => import(pathToFileURL(at(path)).href);
const info = JSON.parse(readFileSync(at("site-info.json"), "utf8"));
const { loadPyodide } = await load("pyodide/pyodide.mjs");
const py = await loadPyodide({ indexURL: at("pyodide") + "/" });
await py.loadPackage(info.pyodide_packages, { messageCallback: () => {} });
py.FS.mkdirTree("/whl");
const wheels = ["trimesh", "fast_simplification"].map((name) => {
  const path = "/whl/" + basename(info.wheels[name]);
  py.FS.writeFile(path, new Uint8Array(readFileSync(at(info.wheels[name]))));
  return "emfs:" + path;
});
await py.pyimport("micropip").install(wheels);
for (const name of ["cad2ascope", "cad2yaps"]) {
  py.unpackArchive(new Uint8Array(readFileSync(at(info.wheels[name]))), "zip", { extractDir: "/lib/wheels" });
}
py.runPython("import sys; sys.path.insert(0, '/lib/wheels')");
const web = py.pyimport("cad2yaps.web");
py.FS.mkdirTree("/work/in");
const path = "/work/in/" + basename(zip);
py.FS.writeFile(path, new Uint8Array(readFileSync(zip)));
const job = JSON.parse(web.build(path, options));
if (!job.error) {
  const { default: loadMujoco } = await load("mujoco/mujoco.js");
  const { tryRobot } = await load("robot-check.js");
  const meshes = py.FS.readdir(job.folder + "/meshes")
    .filter((n) => n.endsWith(".stl"))
    .map((n) => ["meshes/" + n, py.FS.readFile(`${job.folder}/meshes/${n}`)]);
  const xml = py.FS.readFile(job.folder + "/robot.xml", { encoding: "utf8" });
  job.check = tryRobot(await loadMujoco(), xml, meshes, job.signals);
  if (job.motors.length) tryRobot(await loadMujoco(), py.FS.readFile(job.folder + "/robot-motors.xml", { encoding: "utf8" }), meshes, []);
  let refused = "";
  try {
    tryRobot(await loadMujoco(), xml, meshes.slice(1), job.signals); // a mesh is missing
  } catch (e) {
    refused = String(e.message || e);
  }
  job.refused = refused;
  writeFileSync(out, web.download().toJs()[1]);
}
console.log(JSON.stringify(job));
