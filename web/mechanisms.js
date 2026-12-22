// SPDX-License-Identifier: BSD-3-Clause
// Copyright (c) 2026, The Pioneer Robotics Developers
// The list of a robot's mechanisms: what the CAD says about each one, and what the person can set.
// The cad2 tools share this file. Keep the copies in cad2ascope and cad2yaps the same.
//
// A robot can have any number of mechanisms of any kind, so the list has one row per mechanism, not one per mate.
// A row is a mate and the mates that move with it, or a set of copies such as six grabber wheels. It opens to show
// every mate in it.
//
// const list = cad2Mechanisms(element, { spins: true, ratios: true });
//                    spins adds a box for parts that spin at a speed. ratios lets a mate move further than the one it
//                    follows, and asks about stages; the config must then be made with links() ratios.
// list.show(found)   Returns true if this is another robot than before; then the choices start over.
//                    found = { robot, mates, suggestions, still }. robot is the assembly's name. With a config, which
//                    does not list every mate, joints names all the mates that can move. Each mate is { joint, units: "m" | "rad", with, limits,
//                    endless, rides_on, ratio, parts }, and may have label and spins. Everything after "with" is optional.
//                    With ratios, found.stages lists slides that ride on each other: { name, joints, opposite }.
// list.links()       { joint: { with, reverse, ratio } }, as cad2ascope's init_text takes it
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

  window.cad2Mechanisms = function (root, { spins = false, ratios = false } = {}) {
    let mates = [];
    let sets = []; // copies of one mechanism, or its stages: { name, joints, answered, stages, opposite, total }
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
    // Stages move together only once the person says so, because that also makes the signal the whole distance.
    const together = (s) => (!s.stages || s.total) && !mate(s.joints[0]).with && s.joints.slice(1).every((j) => mate(j).with === s.joints[0]);
    const asking = (s) => linkable && !s.answered && (!!s.stages || s.joints.every((j) => !mate(j).with));

    // How many times as far a mate moves as the one it follows.
    const times = (m) => m.times || (m.with && m.with === m.related && Math.abs(m.ratio)) || 1;

    // How far a mate moves for each unit of its signal. Stages split the whole distance.
    function ratio(m) {
      const set = sets.find((s) => s.stages && s.joints[0] === leaderOf(m) && together(s));
      return times(m) / (set ? set.joints.reduce((sum, j) => sum + times(mate(j)), 0) : 1);
    }

    function moveWith(joint, other) {
      const moved = mate(joint);
      if (moved.with === other) return;
      moved.with = other;
      delete moved.times;
      // The mates that moved with this one now move with the mate it joined, so nothing follows a follower.
      if (other) mates.forEach((m) => { if (m.with === joint) Object.assign(m, { times: times(m), with: other }); });
    }

    function link(m) {
      const choice = { with: m.with, reverse: reversed.has(m.joint) };
      // Without a ratio, the config takes the one from the Onshape relation.
      if (ratios && (m.times || m.ratio < 0 || (m.with && m.with !== m.related) || ratio(m) !== times(m))) choice.ratio = ratio(m);
      return choice;
    }

    // How far stages move in all, as far as every one of them can go along.
    function wholeRange(set) {
      const ends = set.joints.map(mate).map((m) => m.limits && m.limits.map((v) => v / ratio(m) / (reversed.has(m.joint) ? -1 : 1)).sort((a, b) => a - b));
      if (!ends.every(Boolean)) return "";
      const [lo, hi] = [Math.max(...ends.map((e) => e[0])), Math.min(...ends.map((e) => e[1]))];
      return lo < hi ? `Slides ${number(lo, 3)} to ${number(hi, 3)} m in all` : "";
    }
    const shares = (set) => `The signal is the whole distance. For each meter, ${set.joints.map((j) => `${j} moves ${number(ratio(mate(j)), 3)} m`).join(" and ")}.`;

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
        const fromCad = !ratios && m.ratio && m.ratio !== 1 && m.with && m.with === m.related;
        cells.push(el("td", {}, pick, ratios && follows ? timesBox(m) : "", fromCad ? el("small", { textContent: ` moves ${number(m.ratio, 3)} times as far, from Onshape` }) : ""));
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

    function timesBox(m) {
      const box = control("times " + m.joint, el("input", { type: "number", min: "0", step: "any", value: String(Number(times(m).toFixed(6))), ariaLabel: `How many times as far ${m.joint} moves as ${m.with}` }));
      const wrong = el("small", { role: "alert", className: "times-wrong", hidden: true, textContent: "Enter a number above 0. To move it the other way, tick Reverse." });
      // The list is not drawn again here: that would lose the click that ended the typing.
      box.oninput = () => {
        const ok = Number(box.value) > 0;
        wrong.hidden = ok;
        if (ok) m.times = Number(box.value);
        const set = setOf(leaderOf(m));
        if (!set || !set.stages || !together(set)) return;
        const row = box.closest(".mech");
        row.querySelector(".shares").textContent = shares(set);
        row.querySelector(".moves").textContent = wholeRange(set) || range(mate(set.joints[0]));
      };
      box.onchange = () => { if (!(Number(box.value) > 0)) box.value = String(Number(times(m).toFixed(6))); };
      return el("div", { className: "times" }, box, " times as far", wrong);
    }

    function question(set) {
      const n = set.joints.length;
      const ask = set.stages ? `Does one motor move ${n === 2 ? "both" : `all ${n}`} stages at the same time?` : `Does one motor drive all ${n}?`;
      const answer = (yes) => () => {
        const [first, ...others] = set.joints;
        moveWith(first, "");
        others.forEach((j) => moveWith(j, yes ? first : ""));
        if (set.stages && (yes || set.total)) {
          // All stages must go the same way, even if a mate's own direction points back.
          for (const j of others) {
            const back = yes && reversed.has(first) !== set.opposite.includes(j);
            back ? reversed.add(j) : reversed.delete(j);
          }
          set.total = yes;
        }
        set.answered = true;
        draw();
      };
      const joined = together(set);
      const button = (yes, text) => {
        const chosen = (yes && joined) || (!yes && set.answered && !joined);
        const b = control(`${yes ? "join" : "split"} ${set.joints[0]}`, el("button", { type: "button", textContent: text, ariaPressed: String(chosen) }));
        b.onclick = answer(yes);
        return b;
      };
      return el("div", { className: joined || set.answered ? "ask answered" : "ask", role: "group", ariaLabel: ask },
        el("p", {}, el("b", { textContent: ask }), set.stages ? " If they move one after another, choose No." : ""),
        button(true, "Yes, move them together"), button(false, set.stages ? "No, set each one" : "No, each has its own motor"),
        set.stages && joined ? el("p", { className: "shares", textContent: shares(set) }) : "");
    }

    function drawRow(row) {
      const { key, set, members } = row;
      const [first] = members;
      const others = members.length - 1;
      const ranges = new Set(members.map(range));
      const name = title(set ? set.name : first.label || first.joint);
      let moves = ranges.size === 1 ? range(first) : members.every((m) => m.units === "m") ? "Slides, different ranges" : "Turns, different ranges";
      if (set && set.stages && together(set)) moves = wholeRange(set) || moves;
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
          el("span", { className: "mech-name", textContent: !set ? name : set.stages ? `${name}, ${set.joints.length} stages` : `${name} ×${members.length}` }),
          el("span", { className: "moves", textContent: moves }), el("span", { textContent: how }),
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
        const answered = new Map(was.sets.filter((s) => s.answered).map((s) => [s.joints[0], s]));
        const units = new Map(found.mates.map((m) => [m.joint, m.units]));
        mates = found.mates.map((m) => {
          const old = before.get(m.joint);
          const keep = linkable && old && old.units === m.units && (!old.with || units.get(old.with) === m.units);
          return { ...m, related: m.with, with: keep ? old.with : m.with, ...(keep && old.times ? { times: old.times } : {}) };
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
        const stages = ratios && found.stages ? found.stages.map((s) => ({ ...s, stages: true })) : [];
        sets = [...found.suggestions, ...stages].map((s) => {
          const old = answered.get(s.joints[0]);
          return { ...s, answered: !!old, total: !!old && !!old.total };
        });
        still = found.still || [];
        reversed.clear();
        for (const j of was.reversed) if (units.has(j)) reversed.add(j);
        // A relation with a ratio below 0 shows as Reverse, because the number box takes only numbers above 0.
        if (ratios) for (const m of mates) if (!before.has(m.joint) && m.ratio < 0) reversed.add(m.joint);
        spinning.clear();
        for (const m of mates) if (before.has(m.joint) ? was.spinning.has(m.joint) : m.spins) spinning.add(m.joint);
        open.clear();
        const flagged = rows().filter((r) => r.asks || r.problems.length);
        if (flagged.length <= 3) flagged.forEach((r) => open.add(r.key));
        draw();
        return another;
      },
      links: () => (linkable ? Object.fromEntries(mates.map((m) => [m.joint, link(m)])) : {}),
      spinning: () => mates.filter((m) => !m.with && spinning.has(m.joint)).map((m) => m.joint),
    };
  };
})();
