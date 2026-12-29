// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// Runs count.js with a made-up browser, and prints what it would have sent. See test_count.py.
// Input: {script, host, gpc, dnt, saved, storage, fetch, calls: [[name, ...arguments]]}
import { readFileSync } from "node:fs";
import vm from "node:vm";

const { script, host, gpc, dnt, saved, storage = true, fetch = "works", calls = [] } = JSON.parse(readFileSync(0, "utf8"));
const sent = [];
const scripts = [];
const kept = new Map(saved ? [["counting", saved]] : []);
const element = () => ({ dataset: {}, textContent: "", hidden: true, listen: [], addEventListener(_, f) { this.listen.push(f); } });
const line = element();
const button = element();
const page = {
  location: { hostname: host },
  navigator: { globalPrivacyControl: gpc, doNotTrack: dnt },
  document: {
    getElementById: (id) => ({ counting: line, "counting-switch": button })[id],
    createElement: element,
    head: { append: (s) => scripts.push([s.src, JSON.parse(s.dataset.cfBeacon).send.to]) },
  },
  fetch(url, options) {
    if (fetch === "throws") throw new Error("no fetch");
    sent.push({ url, credentials: options.credentials, referrer: options.referrerPolicy, ...JSON.parse(options.body) });
    return fetch === "fails" ? Promise.reject(new Error("blocked")) : Promise.resolve();
  },
};
Object.defineProperty(page, "localStorage", {
  get() {
    if (!storage) throw new Error("no storage");
    return { getItem: (k) => kept.get(k) ?? null, setItem: (k, v) => kept.set(k, v), removeItem: (k) => kept.delete(k) };
  },
});
page.window = page;
vm.runInNewContext(readFileSync(script, "utf8"), page);
for (const [name, ...about] of calls) {
  if (name === "switch") button.listen.forEach((f) => f());
  else page.cad2Count[name](...about);
}
await new Promise((done) => setTimeout(done)); // a request that failed must not crash the page
console.log(JSON.stringify({ sent, scripts, line: line.textContent, button: button.hidden ? null : button.textContent, saved: [...kept] }));
