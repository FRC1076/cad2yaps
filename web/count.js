// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// Counts how the tool gets used. https://cad2tools.org/privacy lists everything that is counted, for everyone to read.
//
// It sends only fixed words, such as "build:finished", and only from the address below. It never sends the text of a
// message, a name or a file. The counter adds 1 to a total for each word. It refuses words that aren't on its list.
// Nothing here can stop the tool: if the counter is blocked or down, the page works the same.
(function () {
  "use strict";
  const PAGE = "yaps.cad2tools.org"; // the only address that counts
  const COUNTER = "https://count.cad2tools.org/add";
  const VISITS = "24ed6d4ebf414eafb328110bd064eab8"; // Cloudflare Web Analytics' public number for cad2tools.org
  const OFF = "counting"; // saved in this browser only when someone turns counting off
  const here = location.hostname === PAGE;
  const asked = navigator.globalPrivacyControl === true || navigator.doNotTrack === "1";
  const done = new Set(); // the steps already counted since the page was opened

  let off = false;
  try {
    off = localStorage.getItem(OFF) === "off";
  } catch (e) {
    off = true; // the browser won't say what was chosen, so don't count
  }
  const counting = () => here && !asked && !off;

  // The counter checks which site a message is from, so the policy has to let the site's address through. "no-referrer"
  // makes browsers hide it. "strict-origin" sends the site's address and not the page.
  function send(...words) {
    try {
      if (!counting() || !words.length) return;
      fetch(COUNTER, {
        method: "POST", mode: "no-cors", credentials: "omit", referrerPolicy: "strict-origin", keepalive: true,
        body: JSON.stringify({ tool: PAGE.split(".")[0], add: words }),
      }).catch(() => {});
    } catch (e) { /* counting never gets in the way */ }
  }

  // A step counts once, however often it happens, so the totals show how far people get.
  const step = (name) => {
    if (done.has(name)) return [];
    done.add(name);
    return [`step:${name}`];
  };

  // Which known problem a message is about. Only the word on the left is sent.
  const PROBLEMS = [
    ["crash", /^Something went wrong inside/],
    ["memory", /ran out of memory/],
    ["network", /could not (be downloaded|download)|config was not found in/i],
    ["mujoco", /^MuJoCo could not open/],
    ["several-robots", /\.urdf files \(/],
    ["not-urdf", /no \.urdf file|not a URDF robot file/],
    ["not-a-zip", /not a (readable )?zip|can't be unzipped|is damaged\.|can't be opened|unsafe path/],
    ["no-origin", /robot origin frame .* is not in the export/],
    ["origin-moves", /origin frame .* is on a moving mechanism/],
    ["loop", /closed loop|mates form a loop/],
    ["loose-parts", /separate pieces that are not mated/],
    ["no-parts", /has no parts in it/],
    ["same-name", /Two (parts|mates) are both named/],
    ["no-mass", /has no mass in it|gives no mass/],
    ["mesh", /mesh file|format this page can't read/i],
    ["links", /cannot be linked|cannot move with|is set to move with|ratio must be|ratio of 0/],
    ["setting", /must be a (whole )?number|must be between|name is too long|needs at least one letter/],
    ["config", /problem\(s\)|config/i],
  ];
  const problem = (text) => `problem:${(PROBLEMS.find(([, words]) => words.test(text)) || ["other"])[0]}`;

  const range = (n, ranges, over) => (ranges.find(([most]) => n < most) || [0, over])[1];
  const time = (s) => `time:${range(s, [[15, "under-15s"], [30, "15-30s"], [60, "30-60s"], [120, "1-2min"], [300, "2-5min"]], "over-5min")}`;
  const size = (bytes) => `size:${range(bytes / 1e6, [[5, "under-5mb"], [20, "5-20mb"], [50, "20-50mb"], [100, "50-100mb"]], "over-100mb")}`;

  const counters = {
    file: () => send(...step("file")),
    listed: () => send(...step("listed")),
    unreadable: (text) => send(problem(text)),
    // A build can start without the list of moving parts, so starting one counts as having got that far too.
    started: (sample) => send(...step("listed"), ...step("started"), `robot:${sample ? "sample" : "own"}`),
    // `season` is only for a tool that asks for one.
    finished(sample, seconds, bytes, season) {
      send(...step("finished"), "build:finished", ...(sample ? [] : [time(seconds), size(bytes), ...(season ? [`season:${season}`] : [])]));
    },
    failed: (text) => send("build:failed", problem(text)),
    used: (what) => send(...(what === "model" ? step("saved") : []), `use:${what}`),
  };
  window.cad2Count = {};
  for (const [name, count] of Object.entries(counters)) {
    window.cad2Count[name] = (...about) => {
      try { count(...about); } catch (e) { /* counting never gets in the way */ }
    };
  }

  // ---- the line at the bottom of the page ----
  const line = document.getElementById("counting");
  const button = document.getElementById("counting-switch");
  function say(more = "") {
    line.textContent = asked ? "Your browser asks sites not to track you, so nothing is counted." : (off ? "Counting is off in this browser." : "Counting is on.") + more;
    button.textContent = off ? "Turn it on" : "Turn it off";
    button.hidden = asked;
  }
  if (here && line && button) {
    say();
    button.addEventListener("click", () => {
      off = !off;
      let more = "";
      try {
        if (off) localStorage.setItem(OFF, "off");
        else localStorage.removeItem(OFF);
      } catch (e) {
        more = " Your browser can't save that, so it lasts until you close the page.";
      }
      if (off && visits) more += " Cloudflare may get one last report when you leave the page.";
      say(more);
    });
  }

  // ---- visits ----
  // Cloudflare's own script. It is added here, and not by Cloudflare, so that turning counting off stops it too.
  // The report has to go to this page's own address: Cloudflare's general one answers 404 for this site.
  // Its report names the slowest part of the page by its id and class. So never put a name from someone's CAD in one.
  let visits = false;
  if (counting()) {
    visits = true;
    const script = document.createElement("script");
    script.type = "module";
    script.src = "https://static.cloudflareinsights.com/beacon.min.js";
    script.dataset.cfBeacon = JSON.stringify({ token: VISITS, spa: false, send: { to: "/cdn-cgi/rum" } });
    document.head.append(script);
  }
  send(...step("opened"));
})();
