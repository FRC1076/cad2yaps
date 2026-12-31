// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// Starts the page's own worker, web/worker.js, in Node and prints its answer to {cmd: "load"} as JSON.
//
// Usage: node tests/worker_runner.mjs <site folder>

import { readFile } from "node:fs/promises";
import { resolve } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const site = pathToFileURL(resolve(process.argv[2])).href + "/";
const realFetch = globalThis.fetch;
globalThis.fetch = async (url, options) =>
  String(url).startsWith("file:") ? new Response(await readFile(fileURLToPath(url))) : realFetch(url, options);
globalThis.onmessage = null;
globalThis.postMessage = (msg) => {
  if (msg.type === "stage") return;
  console.log(JSON.stringify(msg));
  process.exit(0);
};
await import(site + "worker.js");
globalThis.onmessage({ data: { id: 1, cmd: "load", site } });
