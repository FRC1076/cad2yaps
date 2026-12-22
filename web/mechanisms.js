// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// The list of a robot's mechanisms: what the CAD says about each one, and what the person can set.
// The cad2 tools share this file. Keep the copies in cad2ascope and cad2yaps the same.
//
// A robot can have any number of mechanisms of any kind, so the list has one row per mechanism, not one per mate.
// A row is a mate and the mates that move with it, or a set of copies such as six grabber wheels. It opens to show
// every mate in it.
//
// const list = cad2Mechanisms(element, { spins: true });
// list.show(found)   Returns true if this is another robot than before; then the choices start over.
//                    found = { robot, mates, suggestions, still }. robot is the assembly's name. With a config, which
//                    does not list every mate, joints names all the mates that can move. Each mate is { joint, units: "m" | "rad", with, limits,
//                    endless, rides_on, ratio, parts }, and may have label and spins. Everything after "with" is optional.
// list.links()       { joint: { with, reverse } }, as cad2ascope's init_text takes it
// list.spinning()    the joints that spin at a speed, without the ones that follow another
(function () {
  "use strict";

  const el = (tag, props = {}, ...children) => {
    const e = document.createElement(tag);
    for (const [key, value] of Object.entries(props)) {
      // As attributes, because older browsers ignore the properties: ariaLabel is aria-label.
      if (key === "role" || key.startsWith("aria")) e.setAttribute(key.replace("aria", "aria-").toLowerCase(), value);
      else e[key] = value;
    }
    e.append(...children.filter((c) => c !== null && c !== ""));
    return e;
  };
  const plural = (n, one, many = one + "s") => `${n} ${n === 1 ? one : many}`;
  const title = (name) => {
    const words = name.replace(/^j_/, "").replace(/_/g, " ").trim() || name;
    return words[0].toUpperCase() + words.slice(1);
  };
  const number = (v, places) => String(Number(v.toFixed(places)) + 0).replace("-", "−");

  function range(m) {
    if (m.endless) return "Spins freely";
    const verb = m.units === "m" ? "Slides" : "Turns";
    if (!m.limits) return "limits" in m ? `${verb}, no limits set` : verb;
    const [lo, hi] = m.limits;
    if (m.units === "m") return `${verb} ${number(lo, 3)} to ${number(hi, 3)} m`;
    return `${verb} ${number((lo * 180) / Math.PI, 1)}° to ${number((hi * 180) / Math.PI, 1)}°`;
  }

  // What to fix in Onshape, in the same cases where cad2ascope warns.
  function problem(m) {
    if (m.endless || !("limits" in m)) return "";
    if (!m.limits) return `${m.joint} has no limits. Set them on the mate in Onshape, so that its range is known.`;
    const [lo, hi] = m.limits;
    if (lo > hi) return `${m.joint} has its lower limit above its upper limit. Fix the limits in Onshape.`;
    if (lo > 1e-9 || hi < -1e-9) return `${m.joint} was exported outside its own limits. Put the robot in its zero position in Onshape, then export again.`;
    return "";
  }

  window.cad2Mechanisms = function (root, { spins = false } = {}) {
    let mates = [];
    let sets = []; // copies of one mechanism: { name, joints, answered }
    let still = [];
    let linkable = true;
    let robot = null; // the robot shown last: { name, joints }
    const reversed = new Set();
    const spinning = new Set();
    const open = new Set();
    let kept = {}; // the choices made without a config (true) and with one (false), so neither changes the other

    const mate = (joint) => mates.find((m) => m.joint === joint);
    const leaderOf = (m) => m.with || m.joint;
    const setOf = (joint) => sets.find((s) => s.joints.includes(joint));
    const together = (s) => s.joints.slice(1).every((j) => mate(j).with === s.joints[0]);
    const asking = (s) => linkable && !s.answered && s.joints.every((j) => !mate(j).with);

    function moveWith(joint, other) {
      mate(joint).with = other;
      // The mates that moved with this one now move with the mate it joined, so nothing follows a follower.
      if (other) mates.forEach((m) => { if (m.with === joint) m.with = other; });
    }

    // Many teams give every assembly the same name, so the mates must be mostly the same too.
    function sameRobot(a, b) {
      const shared = a.joints.filter((j) => b.joints.includes(j)).length;
      return a.name === b.name && shared * 2 >= Math.max(a.joints.length, b.joints.length);
    }

    // One row per mechanism, in the order of the robot's tree.
    function rows() {
      const byKey = new Map();
      for (const m of mates) {
        const set = setOf(leaderOf(m));
        const key = set ? "set " + set.joints[0] : leaderOf(m); // two sets can have the same name
        if (!byKey.has(key)) byKey.set(key, { key, set, members: [] });
        byKey.get(key).members.push(m);
      }
      for (const row of byKey.values()) {
        const first = row.set ? row.set.joints[0] : row.key;
        row.members.sort((a, b) => (b.joint === first) - (a.joint === first));
        row.problems = row.members.map(problem).filter(Boolean);
        row.asks = !!row.set && asking(row.set);
      }
      return [...byKey.values()];
    }

    function control(key, node) {
      node.dataset.key = key;
      return node;
    }

    function memberRow(m) {
      const follows = !!m.with;
      const cells = [el("th", { scope: "row" }, el("code", { textContent: linkable ? m.joint : m.label || m.joint })), el("td", { textContent: range(m) })];
      if (linkable) {
        const pick = control("with " + m.joint, el("select", { ariaLabel: `${m.joint} moves with` }, new Option("On its own", "")));
        for (const o of mates) {
          if (o !== m && !o.with && o.units === m.units) pick.append(new Option(o.joint, o.joint));
        }
        pick.value = m.with;
        pick.onchange = () => {
          moveWith(m.joint, pick.value);
          open.add(rows().find((r) => r.members.includes(m)).key); // the mate can move to another row; keep it in view
          draw();
        };
        const ratio = m.ratio && m.ratio !== 1 && m.with && m.with === m.related;
        cells.push(el("td", {}, pick, ratio ? el("small", { textContent: ` moves ${number(m.ratio, 3)} times as far, from Onshape` }) : ""));
        const box = control("reverse " + m.joint, el("input", { type: "checkbox", checked: reversed.has(m.joint), ariaLabel: `Reverse ${m.joint}` }));
        box.onchange = () => { box.checked ? reversed.add(m.joint) : reversed.delete(m.joint); draw(); };
        cells.push(el("td", {}, box));
      }
      if (spins) {
        const box = control("spins " + m.joint, el("input", { type: "checkbox", checked: spinning.has(leaderOf(m)), disabled: follows, ariaLabel: `${m.joint} spins` }));
        box.onchange = () => { box.checked ? spinning.add(m.joint) : spinning.delete(m.joint); draw(); };
        cells.push(el("td", {}, box));
      }
      return el("tr", {}, ...cells);
    }

    function question(set) {
      const n = set.joints.length;
      const answer = (yes) => () => {
        set.answered = true;
        set.joints.forEach((j) => moveWith(j, ""));
        if (yes) set.joints.slice(1).forEach((j) => moveWith(j, set.joints[0]));
        draw();
      };
      const joined = together(set);
      const button = (yes, text) => {
        const chosen = (yes && joined) || (!yes && set.answered && !joined);
        const b = control(`${yes ? "join" : "split"} ${set.joints[0]}`, el("button", { type: "button", textContent: text, ariaPressed: String(chosen) }));
        b.onclick = answer(yes);
        return b;
      };
      return el("div", { className: joined || set.answered ? "ask answered" : "ask", role: "group", ariaLabel: `Does one motor drive all ${n}?` },
        el("p", {}, el("b", { textContent: `Does one motor drive all ${n}?` })),
        button(true, "Yes, move them together"), button(false, "No, each has its own motor"));
    }

    function drawRow(row) {
      const { key, set, members } = row;
      const [first] = members;
      const others = members.length - 1;
      const ranges = new Set(members.map(range));
      const name = title(set ? set.name : first.label || first.joint);
      let moves = ranges.size === 1 ? range(first) : members.every((m) => m.units === "m") ? "Slides, different ranges" : "Turns, different ranges";
      if (spins && spinning.has(leaderOf(first)) && !first.endless) moves += ", used as a spinning part";
      let how = "";
      if (set && row.asks) how = "One motor or several?";
      else if (set) how = together(set) ? "Move together" : "Set one by one";
      else if (others) how = `${plural(others, "mate")} ${others === 1 ? "moves" : "move"} with it`;
      const turned = members.filter((m) => reversed.has(m.joint)).length;
      if (turned) how += `${how ? ", " : ""}${plural(turned, "reversed", "reversed")}`;
      const flag = row.problems.length ? "Check the CAD" : row.asks ? "Question" : "";

      const facts = [];
      if ("rides_on" in first) {
        const carriers = new Set(members.filter((m) => !members.some((o) => o.joint === m.rides_on)).map((m) => m.rides_on));
        if (carriers.size > 1) facts.push(`Each rides on its own part, such as ${[...carriers].find(Boolean)}`);
        else facts.push(first.rides_on ? `Rides on ${first.rides_on}` : "Mounted on the drivetrain");
      }
      const parts = members.reduce((sum, m) => sum + (m.parts || 0), 0);
      if ("parts" in first) facts.push(parts ? `${plural(parts, "part")} in the CAD` : "No parts in the CAD move with it");

      const head = ["Mate", "From the CAD", ...(linkable ? ["Moves with", "Reverse"] : []), ...(spins ? ["Spins"] : [])];
      const box = el("details", { className: flag ? "mech flagged" : "mech", open: open.has(key) },
        control("row " + key, el("summary", {},
          el("span", { className: "mech-name", textContent: set ? `${name} ×${members.length}` : name }),
          el("span", { textContent: moves }), el("span", { textContent: how }),
          flag ? el("span", { className: "flag", textContent: flag }) : "")),
        el("div", { className: "mech-body" },
          ...row.problems.map((text) => el("p", { className: "problem", textContent: text })),
          set && linkable ? question(set) : "",
          facts.length ? el("p", { textContent: facts.join(". ") + "." }) : "",
          el("div", { className: "table" }, el("table", {},
            el("thead", {}, el("tr", {}, ...head.map((h) => el("th", { scope: "col", textContent: h })))),
            el("tbody", {}, ...members.map(memberRow))))));
      box.ontoggle = () => (box.open ? open.add(key) : open.delete(key));
      return box;
    }

    function draw() {
      const focused = root.contains(document.activeElement) ? document.activeElement.dataset.key : null;
      const all = rows();
      const count = (what) => all.filter(what).length;
      const todo = [];
      const asks = count((r) => r.asks);
      const problems = count((r) => r.problems.length);
      if (asks) todo.push(plural(asks, "question"));
      if (problems) todo.push(`${problems} to check in the CAD`);
      const summary = mates.length
        ? `${plural(all.length, "mechanism")} from ${plural(mates.length, linkable ? "moving mate" : "signal")}. ${todo.length ? `${todo.join(" and ")}. You can build without changing anything.` : "Open one to see or change it."}`
        : "Nothing moves in this export. To make a mate move, start its name with j_ in Onshape, such as j_arm, and export again.";
      const stays = (joints, why) => {
        if (!joints.length) return "";
        const names = joints.slice(0, 12).join(", ") + (joints.length > 12 ? ` and ${joints.length - 12} more` : "");
        return el("p", { className: "mech-still", textContent: `${plural(joints.length, "mate")} will stay still, because ${why}: ${names}.` });
      };
      root.replaceChildren(
        el("p", { className: "mech-count", role: "status", textContent: summary }),
        ...all.map(drawRow),
        stays(still.filter((j) => !j.startsWith("j_")), "the name doesn't start with j_"),
        stays(still.filter((j) => j.startsWith("j_")), "the name can have only letters, numbers and underscores after j_"));
      if (focused) {
        const again = [...root.querySelectorAll("[data-key]")].find((n) => n.dataset.key === focused);
        if (again) again.focus();
      }
    }

    return {
      // A new export of the same robot keeps the choices made for mates that are still there. Another robot starts over.
      show(found) {
        kept[linkable] = { mates, sets, reversed: [...reversed], spinning: new Set(spinning) };
        const now = { name: found.robot, joints: found.joints || found.mates.map((m) => m.joint) };
        const another = !!robot && !sameRobot(robot, now);
        robot = now;
        if (another) kept = {};
        linkable = !found.from_config;
        const was = kept[linkable] || { mates: [], sets: [], reversed: [], spinning: new Set() };
        const before = new Map(was.mates.map((m) => [m.joint, m]));
        const answered = new Set(was.sets.filter((s) => s.answered).map((s) => s.joints[0]));
        const units = new Map(found.mates.map((m) => [m.joint, m.units]));
        mates = found.mates.map((m) => {
          const old = before.get(m.joint);
          const keep = linkable && old && old.units === m.units && (!old.with || units.get(old.with) === m.units);
          return { ...m, related: m.with, with: keep ? old.with : m.with };
        });
        // A new mate can follow one that the person linked to another. Nothing may follow a follower.
        for (const m of mates) {
          const seen = new Set([m.joint]);
          while (m.with && mate(m.with).with && !seen.has(m.with)) {
            seen.add(m.with);
            m.with = mate(m.with).with;
          }
          if (m.with === m.joint) m.with = "";
        }
        sets = found.suggestions.map((s) => ({ ...s, answered: answered.has(s.joints[0]) }));
        still = found.still || [];
        reversed.clear();
        for (const j of was.reversed) if (units.has(j)) reversed.add(j);
        spinning.clear();
        for (const m of mates) if (before.has(m.joint) ? was.spinning.has(m.joint) : m.spins) spinning.add(m.joint);
        open.clear();
        const flagged = rows().filter((r) => r.asks || r.problems.length);
        if (flagged.length <= 3) flagged.forEach((r) => open.add(r.key));
        draw();
        return another;
      },
      links: () => (linkable ? Object.fromEntries(mates.map((m) => [m.joint, { with: m.with, reverse: reversed.has(m.joint) }])) : {}),
      spinning: () => mates.filter((m) => !m.with && spinning.has(m.joint)).map((m) => m.joint),
    };
  };
})();
