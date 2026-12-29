# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""The web page's counter (web/count.js), run in Node. It must send only fixed words, and only when it may."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
from pathlib import Path

import cad2ascope
import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / "web" / "count.js"
HOST = "yaps.cad2tools.org"
BUILD = [["file"], ["file"], ["listed"], ["started", False], ["finished", False, 21, 8_700_000], ["used", "model"]]
SOURCE = "".join(
    p.read_text(encoding="utf-8")
    for f in (ROOT / "src", ROOT / "web", Path(cad2ascope.__file__).parent)
    for p in f.rglob("*.*")
    if p.suffix in (".py", ".js")
)
# A word the page can send, a message it is for, and a piece of that message as the source writes it.
PROBLEMS = [
    (
        "crash",
        "Something went wrong inside cad2ascope (KeyError: 'j_arm'). Please report it",
        "Something went wrong inside cad2ascope (",
    ),
    ("memory", "The browser ran out of memory building this export.", "The browser ran out of memory"),
    ("network", "Could not download wheels/a.whl (HTTP 404).", "Could not download "),
    (
        "not-urdf",
        "bot.zip has no .urdf file in it. In Onshape, export the assembly as URDF",
        "has no .urdf file in it.",
    ),
    ("several-robots", "bot.zip has 2 .urdf files (a.urdf, b.urdf). Export one assembly at a time.", " .urdf files ("),
    (
        "not-a-zip",
        "bot.zip is not a readable zip file. Download the export again from Onshape.",
        " is not a readable zip file.",
    ),
    (
        "no-origin",
        "The robot origin frame 'ascope_origin' is not in the export. Add a mate connector",
        "The robot origin frame ",
    ),
    (
        "origin-moves",
        "The origin frame 'ascope_origin' is on a moving mechanism (j_arm). ",
        "is on a moving mechanism (",
    ),
    (
        "loop",
        "Part 'a' is attached to two moving paths. That is a closed loop, like a four-bar linkage",
        "That is a closed loop, like a four-bar linkage",
    ),
    (
        "loose-parts",
        "The export has 3 separate pieces that are not mated to each other: 'a'",
        " separate pieces that are not mated to each other",
    ),
    ("no-parts", "robot.urdf has no parts in it. Check that the export", " has no parts in it."),
    ("same-name", "Two mates are both named 'j_arm'. Rename one of them in Onshape", "Two mates are both named "),
    ("mesh", "Mesh file arm.stl could not be read (ValueError). Re-export from Onshape.", " could not be read ("),
    ("links", "j_a cannot move with j_b, because one slides and the other turns.", " cannot move with "),
    ("config", "2 problem(s) with the joints in the config:\n  - j_arm", " problem(s) with the joints in "),
    (
        "no-mass",
        "The export has no mass in it. Give the parts materials in Onshape and export again.",
        "The export has no mass in it.",
    ),
    ("mujoco", "MuJoCo could not open this robot: an internal error", "MuJoCo could not open this robot: "),
    ("setting", "The robot's weight must be a number above 0.", "The robot's weight must be a number above 0."),
]

if not shutil.which("node") and not os.environ.get("CI"):
    pytest.skip("needs Node", allow_module_level=True)


def use(*calls, host=HOST, **browser) -> dict:
    r = subprocess.run(
        ["node", str(ROOT / "tests" / "count_runner.mjs")],
        input=json.dumps({"script": str(SCRIPT), "host": host, "calls": calls, **browser}),
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def test_a_build_sends_only_fixed_words():
    page = use(*BUILD)
    assert [s["add"] for s in page["sent"]] == [
        ["step:opened"],
        ["step:file"],  # once, though a file was chosen twice
        ["step:listed"],
        ["step:started", "robot:own"],
        ["step:finished", "build:finished", "time:15-30s", "size:5-20mb"],
        ["step:saved", "use:model"],
    ]
    for message in page["sent"]:
        assert message.keys() == {"url", "credentials", "referrer", "tool", "add"}
        assert (message["url"], message["credentials"]) == ("https://count.cad2tools.org/add", "omit")
        # Not "no-referrer": browsers then hide which site it is from, and the counter refuses it.
        assert message["referrer"] == "strict-origin"
        assert message["tool"] == "yaps"
    assert page["scripts"] == [["https://static.cloudflareinsights.com/beacon.min.js", "/cdn-cgi/rum"]]
    assert page["saved"] == []


@pytest.mark.parametrize(
    "browser",
    [
        {"host": "frc1076.github.io"},
        {"host": "localhost"},
        {"host": "127.0.0.1"},
        {"host": HOST + ".example.com"},
        {"gpc": True},
        {"dnt": "1"},
        {"saved": "off"},
        {"storage": False},  # then it can't know whether someone turned counting off
    ],
    ids=str,
)
def test_counts_nothing(browser):
    page = use(*BUILD, **browser)
    assert page["sent"] == [] and page["scripts"] == []


def test_the_switch():
    page = use(["switch"], *BUILD)
    assert [s["add"] for s in page["sent"]] == [["step:opened"]]
    assert page["line"].startswith("Counting is off") and page["button"] == "Turn it on"
    assert page["saved"] == [["counting", "off"]]
    page = use(["switch"], ["used", "model"], saved="off")
    assert [s["add"] for s in page["sent"]] == [["step:saved", "use:model"]]
    assert page["saved"] == []


@pytest.mark.parametrize("fetch", ["fails", "throws"])
def test_a_broken_counter_never_stops_the_page(fetch):
    use(*BUILD, ["failed", None], ["finished"], fetch=fetch)


@pytest.mark.parametrize(("word", "message", "piece"), PROBLEMS, ids=[p[0] for p in PROBLEMS])
def test_known_problems(word, message, piece):
    assert piece in message and piece in SOURCE, "The message changed. Update PROBLEMS in count.js too."
    page = use(["failed", message])
    assert page["sent"][1]["add"] == ["build:failed", f"problem:{word}"]


def test_an_unknown_problem_sends_none_of_its_text():
    assert use(["failed", "Robot 1076 fell over"])["sent"][1]["add"] == ["build:failed", "problem:other"]
