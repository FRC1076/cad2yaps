# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""The web page's Python: natively, and under Pyodide in Node when CAD2YAPS_SITE names a built site."""

from __future__ import annotations

import dataclasses
import importlib.util
import io
import json
import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
import zipfile
from collections import Counter
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml

from cad2yaps import web
from cad2yaps.convert import convert
from cad2yaps.drive import Driver

EXPORT = Path(__file__).parent / "data" / "coupled.zip"
OPTIONS = {"name": "Test Robot", "leave_out": ["origin_cube*"], "robot_mass": 50}


@pytest.fixture(autouse=True)
def work(tmp_path, monkeypatch):
    monkeypatch.setattr(web, "WORK", tmp_path / "work")


def build(**options) -> dict:
    return json.loads(web.build(str(EXPORT), json.dumps(options)))


def unzip(data: bytes, to: Path) -> Path:
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        z.extractall(to)
    (folder,) = to.iterdir()
    return folder


def test_the_zip_opens_wherever_it_is_unzipped(tmp_path):
    job = build(**OPTIONS)
    assert "error" not in job, job
    name, data = web.download()
    assert name == "Test_Robot-mujoco.zip"
    robot = unzip(data, tmp_path / "somewhere else")
    model = mujoco.MjModel.from_xml_path(str(robot / "robot.xml"))
    assert model.body_mass.sum() == pytest.approx(50)
    # The pinned cad2ascope and convert.py agree on what its files say about color.
    assert model.geom("base_visual_0").rgba * 255 == pytest.approx([97, 73, 148, 255], abs=0.01)
    assert {p.name for p in robot.iterdir()} == {
        "README.txt", "advantagescope.yaml", "meshes", "report.md", "robot.xml", "signals.json",
    }  # fmt: skip
    assert str(tmp_path) not in (robot / "robot.xml").read_text(encoding="utf-8")
    assert "origin_cube*" in yaml.safe_load((robot / "advantagescope.yaml").read_text())["mesh"]["exclude_names"]
    Driver(robot)  # cad2yaps-drive opens it too
    assert job["drive"].endswith(f'cad2yaps-drive "~/Downloads/{name}"')
    assert job["drive"] in (robot / "README.txt").read_text(encoding="utf-8")
    assert web.download() == (name, data)


def test_the_page_and_the_zip_give_the_height_for_yaps(monkeypatch):
    job = build(**OPTIONS)
    assert job["yaps_height"] == ".withOriginHeightMeters(-0.1000)"
    assert f"   {job['yaps_height']}\n" in (Path(job["folder"]) / "README.txt").read_text(encoding="utf-8")

    def at_zero(*args, **kwargs):
        return dataclasses.replace(convert(*args, **kwargs), origin_height=0.0)

    monkeypatch.setattr(web, "convert", at_zero)
    job = build(**OPTIONS)
    assert job["yaps_height"] == ""
    assert "YAPS" not in (Path(job["folder"]) / "README.txt").read_text(encoding="utf-8")


def test_motors_get_a_robot_file_of_their_own(tmp_path):
    first, second = json.loads(web.inspect(str(EXPORT)))["stages"][0]["joints"]
    links = {first: {"with": "", "ratio": 0.5}, second: {"with": first, "ratio": 0.5}, "j_wrist": {"with": ""}}
    linked = Path(build(**OPTIONS, links=links, spin=["j_wrist"])["folder"])
    before = (linked / "robot.xml").read_bytes(), (linked / "signals.json").read_bytes()
    motors = {
        first: {"count": 2, "reduction": 10, "radius": 1.8 / 2 * 0.0254, "model": "KrakenX60"},
        "j_wrist": {"count": 1, "reduction": 3, "model": None},
    }
    job = build(**OPTIONS, links=links, spin=["j_wrist"], motors=motors)
    assert job["motors"] == [  # the diameter is of the spool that moves the whole elevator, and one stage moves half
        f'MechanismMotor.slide("elevator", "{first}", DCMotor::getKrakenX60, 2, 10, Meters.of(0.01143))',
        'MechanismMotor.hinge("wrist", "j_wrist", MOTOR, 1, 3)',
    ]
    robot = unzip(web.download()[1], tmp_path / "zip")
    assert ((robot / "robot.xml").read_bytes(), (robot / "signals.json").read_bytes()) == before
    Driver(robot)  # so cad2yaps-drive still works
    model = mujoco.MjModel.from_xml_path(str(robot / "robot-motors.xml"))
    assert model.body_mass.sum() == pytest.approx(50)
    assert not model.actuator_biasprm.any() and (model.actuator_gear[:, 0] == 1).all()
    readme = (robot / "README.txt").read_text(encoding="utf-8")
    assert "- robot-motors.xml" in readme and ",\n".join(f"   {line}" for line in job["motors"]) in readme
    assert "change MOTOR to your motor" in readme  # the wrist's
    motors["j_wrist"]["model"] = "Neo"
    readme = Path(build(**OPTIONS, links=links, motors=motors)["folder"]) / "README.txt"
    assert "withMechanisms(...):\n" in (text := readme.read_text(encoding="utf-8")) and "MOTOR" not in text


def test_the_chosen_parts_keep_their_openings(tmp_path):
    first, second = json.loads(web.inspect(str(EXPORT)))["stages"][0]["joints"]
    links = {first: {"with": "", "ratio": 0.5}, second: {"with": first, "ratio": 0.5}, "j_wrist": {"with": ""}}

    def opened(name="robot.xml", **options):
        job = build(**OPTIONS, links=links, **options)
        assert "error" not in job, job
        robot = unzip(web.download()[1], tmp_path / str(len(list(tmp_path.iterdir()))))
        model = mujoco.MjModel.from_xml_path(str(robot / name))
        names = [model.geom(i).name for i in range(model.ngeom)]
        return {n.split("_open_")[0] for n in names if "_open_" in n}, job["notes"]

    assert opened()[0] == opened(openings=[], open_frame=False)[0] == set()
    assert opened(openings=["j_wrist"])[0] == {"component_2"}
    parts, notes = opened(openings=[first])  # everything that moves with it
    assert parts == {"component_0", "component_1"} and any("keeps its openings" in n for n in notes)
    assert opened(open_frame=True)[0] == {"base_above_wheels"}
    motors = {"j_wrist": {"count": 1, "reduction": 3, "model": None}}
    assert opened("robot-motors.xml", openings=["j_wrist"], motors=motors)[0] == {"component_2"}


def with_parts(path: Path, parts: list[tuple[str, str]]) -> str:
    """The test robot with more parts on it: (link that carries it, name). A name with "!" is one of Onshape's empty links."""
    shape = '<visual><geometry><mesh filename="meshes/wrist.glb"/></geometry></visual>'
    more = "".join(
        f'<link name="{name.strip("!")}">{"" if "!" in name else shape}</link><joint name="f{i}" type="fixed">'
        f'<parent link="{on}"/><child link="{name.strip("!")}"/></joint>'
        for i, (on, name) in enumerate(parts)
    )
    with zipfile.ZipFile(EXPORT) as old, zipfile.ZipFile(path, "w") as new:
        for name in old.namelist():
            data = old.read(name)
            new.writestr(
                name, data.replace(b"</robot>", f"{more}</robot>".encode()) if name.endswith(".urdf") else data
            )
    return str(path)


X60, NEO = "kraken_x60_brushless_motor", "neo_brushless_motor"


@pytest.mark.parametrize(
    ("parts", "says", "guesses"),
    [
        ([], "", ["", "", ""]),
        ([("drivetrain", "kraken_x60_back_cap__wcp_")], "", ["", "", ""]),
        (  # one kind on the whole robot. The empty link isn't a second motor.
            [("drivetrain", X60), (X60, f"!{X60}__1_"), ("drivetrain", f"{X60}_1")],
            "2 Kraken X60 on the frame",
            ["KrakenX60"] * 3,
        ),
        (  # two kinds: what carries the first stage has both, and nothing carries the last mate but a part with one kind
            [("drivetrain", X60), ("drivetrain", NEO), ("CARRIER", f"{NEO}_1")],
            "1 Kraken X60 on the frame, 1 REV NEO (V1 or V1.1) on the frame, 1 REV NEO (V1 or V1.1) on PLACE",
            ["", "", "Neo"],
        ),
    ],
)
def test_the_motor_is_guessed_from_the_cad(tmp_path, parts, says, guesses):
    plain = json.loads(web.inspect(str(EXPORT)))
    last = plain["mates"][-1]
    with zipfile.ZipFile(EXPORT) as z:
        urdf = ET.fromstring(z.read(next(n for n in z.namelist() if n.endswith(".urdf"))))
    carrier = next(j.find("child").get("link") for j in urdf.iter("joint") if j.get("name") == last["rides_on"])
    export = with_parts(tmp_path / "e.zip", [(on.replace("CARRIER", carrier), name) for on, name in parts])
    found = json.loads(web.inspect(export))
    assert found["motors_found"] == says.replace("PLACE", last["rides_on"].removeprefix("j_"))
    assert [m["motor"] for m in found["mates"]] == guesses
    assert ["KrakenX60Foc", "Kraken X60 with FOC"] in found["motor_models"]
    config = web.starter_config(export, "", {}, [])
    again = json.loads(web.inspect(export, config))
    assert again["from_config"] and again["motors_found"] == found["motors_found"]
    assert all(m["motor"] == guesses[found["joints"].index(m["joint"])] for m in again["mates"])


def test_without_motors_nothing_mentions_them():
    job = build(**OPTIONS, motors={})
    folder = Path(job["folder"])
    assert job["motors"] == [] and not (folder / "robot-motors.xml").exists()
    assert "robot-motors" not in (folder / "README.txt").read_text(encoding="utf-8")


def test_the_drive_motors_get_a_line():
    plain = build(**OPTIONS)
    before = (Path(plain["folder"]) / "robot.xml").read_bytes()
    assert plain["drivetrain"] == "" and "drivetrain in YAPS" not in readme_of(plain)
    job = build(**OPTIONS, drive={"kind": "swerve", "reduction": 6.75, "model": "KrakenX60"})
    assert job["drivetrain"] == ".withDriveMotor(DCMotor.getKrakenX60(1)).withGearing(6.75)"
    assert f"to your RobotSimConfig:\n   {job['drivetrain']}\n" in readme_of(job)
    assert (Path(job["folder"]) / "robot.xml").read_bytes() == before
    job = build(**OPTIONS, drive={"kind": "swerve", "reduction": 6.75, "model": None})
    assert job["drivetrain"] in readme_of(job) and "change MOTOR to your motor" in readme_of(job)
    assert not job["tank"]


def test_a_tank_drive_gets_its_line_once_yaps_has_it(monkeypatch):
    drive = {"kind": "tank", "reduction": 8.45, "model": "CIM", "per_side": 2}
    assert "no tank drive yet" in build(**OPTIONS, drive=drive)["error"]
    assert json.loads(web.inspect(str(EXPORT)))["tank"] is False  # so the page leaves it greyed out
    monkeypatch.setattr("cad2yaps.convert.YAPS_HAS_TANK", True)
    job = build(**OPTIONS, drive=drive)
    assert job["tank"]
    assert job["drivetrain"] == ".withDriveMotor(DCMotor.getCIM(1)).withGearing(8.45).withMotorsPerSide(2)"
    assert f"to your TankRobotSimConfig:\n   {job['drivetrain']}\n" in readme_of(job)
    assert "turning motors" not in readme_of(job)
    for wrong in (0, 1.5, None):  # what an empty or odd number field sends
        assert "whole number above 0" in build(**OPTIONS, drive=drive | {"per_side": wrong})["error"]


@pytest.mark.parametrize(
    ("in_cad", "model"),
    [
        ({}, ""),
        ({"": Counter(KrakenX60=4), "j_wrist": Counter(Neo=5)}, "KrakenX60"),
        ({"": Counter(KrakenX60=11, KrakenX44=1), "j_elevator": Counter(KrakenX60=1)}, "KrakenX60"),  # a real robot
        ({"": Counter(KrakenX60=4, KrakenX44=4)}, ""),  # one drives and one turns, but which?
        ({"": Counter(KrakenX60=3)}, ""),
        ({"j_wrist": Counter(KrakenX60=4)}, ""),
    ],
)
def test_the_drive_motor_is_guessed(in_cad, model):
    assert web._guess_drive(in_cad) == model


def readme_of(job: dict) -> str:
    return (Path(job["folder"]) / "README.txt").read_text(encoding="utf-8")


def test_a_drivetrain_is_not_a_rivet():
    folder = Path(build()["folder"])
    assert (folder / "meshes" / "base.stl").is_file()
    assert "*[!d]rivet*" in (folder / "advantagescope.yaml").read_text(encoding="utf-8")


def test_misplaced_parts_are_put_back_and_named(tmp_path):
    """Onshape can write a subassembly's meshes in robot coordinates and then move them again with the link's frame."""
    place = '<origin xyz="0.2 0.3 0.1" rpy="0 0 0"/>'
    mesh = '<geometry><mesh filename="meshes/wrist.glb"/></geometry>'
    wheel = (
        f'<link name="gearbox">{f"<visual>{place}{mesh}</visual>" * 2}</link>'
        f'<joint name="f" type="fixed">{place}<parent link="drivetrain"/><child link="gearbox"/></joint></robot>'
    )
    export = tmp_path / "moved.zip"
    with zipfile.ZipFile(EXPORT) as old, zipfile.ZipFile(export, "w") as new:
        for name in old.namelist():
            data = old.read(name)
            new.writestr(name, data.replace(b"</robot>", wheel.encode()) if name.endswith(".urdf") else data)
    job = json.loads(web.build(str(export), "{}"))
    assert [n for n in job["notes"] if "'gearbox'" in n and "moved it back" in n and "in the picture" in n], job
    assert not [n for n in build()["notes"] if web.MOVED_BACK in n]


def test_a_moved_camera_is_not_worth_a_note_but_a_moved_origin_is():
    """In cad2ascope's own words, so a new release that changes them fails here."""
    from cad2ascope.connectors import _notes

    (camera,) = _notes([("cam_front", 0.4)], [], "ascope_origin")
    (origin,) = _notes([("cam_front", 0.4), ("ascope_origin", 0.4)], [], "ascope_origin")
    assert web.MOVED_BACK in camera and not web.worth_showing(camera)
    assert web.worth_showing(origin)


def test_the_parts_table_becomes_signals():
    found = json.loads(web.inspect(str(EXPORT)))
    joints = [m["joint"] for m in found["mates"]]
    slides = [m["joint"] for m in found["mates"] if m["units"] == "m"]
    assert set(joints) == {"j_elevator_stage1", "j_elevator_carriage", "j_wrist"}
    links = {j: {"with": "", "reverse": False} for j in joints}
    links[slides[1]] = {"with": slides[0], "reverse": False}
    job = build(links=links, spin=["j_wrist"])
    by_command = {s["command"]: s for s in job["signals"]}
    assert by_command["velocity"]["joints"] == ["j_wrist"]
    assert by_command["position"]["joints"] == slides


def test_stages_that_share_one_motor_split_the_distance():
    """What the page sends when the student says that one motor moves both stages of the elevator."""
    (stages,) = json.loads(web.inspect(str(EXPORT)))["stages"]
    first, second = stages["joints"]
    job = build(links={first: {"with": "", "ratio": 0.5}, second: {"with": first, "ratio": 0.5}})
    lift = next(s for s in job["signals"] if s["signal"] == "elevator")
    assert lift["joints"] == [first, second] and lift["range"] == pytest.approx([0, 1.4])

    model = mujoco.MjModel.from_xml_path(str(Path(job["folder"]) / "robot.xml"))
    data = mujoco.MjData(model)
    top = model.jnt_bodyid[model.joint(second).id]
    mujoco.mj_forward(model, data)
    low = data.xpos[top][2]
    for name in (first, second):
        data.joint(name).qpos[0] = model.joint(name).range[1]
    mujoco.mj_forward(model, data)
    assert data.xpos[top][2] - low == pytest.approx(1.4)  # the whole distance, as the signal says


def _demo(path: Path) -> Path:
    """An export with several kinds of mechanism: an elevator that carries an arm, whose grabber has wheels, and a climber."""

    def joint(name, kind, parent, child, limits=""):
        mesh = f'<visual><geometry><mesh filename="{child}.glb"/></geometry></visual>'
        return (
            f'<link name="{child}">{mesh}</link><joint name="{name}" type="{kind}"><parent link="{parent}"/>'
            f'<child link="{child}"/><axis xyz="0 0 1"/>{limits}</joint>'
        )

    def limit(low, high):
        return f'<limit lower="{low}" upper="{high}" effort="1" velocity="1"/>'

    links = [
        joint("j_elevator", "prismatic", "base", "carriage", limit(0, 0.75)),
        joint("j_arm", "revolute", "carriage", "arm", limit(-0.5, 1.5)),
        joint("grabber_fixed", "fixed", "arm", "grabber"),
        joint("j_grabber_wheel", "continuous", "grabber", "wheel"),
        joint("j_grabber_wheel_1", "continuous", "grabber", "wheel_1"),
        joint("j_climber", "prismatic", "base", "climber"),
        joint("battery door", "revolute", "base", "door", limit(0, 1)),
    ]
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("demo/urdf/demo.urdf", '<robot name="demo"><link name="base"/>' + "".join(links) + "</robot>")
    return path


def test_the_page_gets_what_the_cad_says_about_each_mechanism(tmp_path):
    found = json.loads(web.inspect(str(_demo(tmp_path / "demo.zip"))))
    keys = ("limits", "endless", "rides_on", "parts", "spins")
    assert {m["joint"]: tuple(m[k] for k in keys) for m in found["mates"]} == {
        "j_elevator": ([0, 0.75], False, "", 1, False),
        "j_arm": ([-0.5, 1.5], False, "j_elevator", 2, False),  # the grabber is fixed to the arm
        "j_grabber_wheel": (None, True, "j_arm", 1, True),
        "j_grabber_wheel_1": (None, True, "j_arm", 1, True),
        "j_climber": (None, False, "", 1, False),
    }
    assert found["suggestions"] == [{"name": "j_grabber_wheel", "joints": ["j_grabber_wheel", "j_grabber_wheel_1"]}]
    assert found["still"] == ["battery door"]


def _script(path: Path):
    spec = importlib.util.spec_from_file_location(path.stem.replace("-", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_page_has_everything_its_script_and_styles_use():
    root = Path(__file__).parent.parent
    page = root / "web"
    html = (page / "index.html").read_text(encoding="utf-8")
    ids = set(re.findall(r'\$\("([a-z0-9-]+)"\)', (page / "app.js").read_text(encoding="utf-8")))
    assert not [i for i in ids if f'id="{i}"' not in html]
    files = re.findall(r'(?:src|href)="([\w./-]+\.(?:js|css|svg))"', html)
    # The build copies the shared look from the pinned cad2ascope, which is also the one installed here.
    static = Path(importlib.util.find_spec("cad2ascope").origin).parent / "app_static"
    look = _script(root / "scripts" / "build-web.py").shared_look(static)
    assert {"theme.css", "mechanisms.js", "fonts/lexend-latin-300-normal.woff2"} <= set(look)
    assert not [f for f in look if (page / f).exists()]  # no copies to keep the same by hand
    assert not [f for f in files if f not in look and not (page / f).is_file()]


def test_the_shared_look_follows_its_css_and_stops_at_a_missing_file(tmp_path):
    build_web = _script(Path(__file__).parent.parent / "scripts" / "build-web.py")
    (tmp_path / "fonts").mkdir()
    for name in build_web.LOOK:
        (tmp_path / name).write_text("", encoding="utf-8")
    (tmp_path / "theme.css").write_text(
        '/* @import "old.css"; */ @import url("tokens.css");\n@import \'more.css\' screen;\n'
        "a { background: url(data:image/png;base64,AA==) }",
        encoding="utf-8",
    )
    (tmp_path / "more.css").write_text("", encoding="utf-8")
    (tmp_path / "tokens.css").write_text('@font-face { src: url("fonts/a.woff2") format("woff2"); }', encoding="utf-8")
    with pytest.raises(SystemExit, match=r"no fonts/a\.woff2"):
        build_web.shared_look(tmp_path)
    (tmp_path / "fonts" / "a.woff2").write_bytes(b"")
    assert set(build_web.shared_look(tmp_path)) == {*build_web.LOOK, "tokens.css", "more.css", "fonts/a.woff2"}
    (tmp_path / "tokens.css").unlink()
    with pytest.raises(SystemExit, match=r"no tokens\.css"):
        build_web.shared_look(tmp_path)


def test_the_pages_own_files_are_loaded_by_version(tmp_path):
    root = Path(__file__).parent.parent
    build_web = _script(root / "scripts" / "build-web.py")
    static = Path(importlib.util.find_spec("cad2ascope").origin).parent / "app_static"
    shutil.copytree(root / "web", tmp_path, dirs_exist_ok=True)
    for name in build_web.shared_look(static):
        (tmp_path / name).parent.mkdir(exist_ok=True)
        shutil.copy(static / name, tmp_path / name)
    build_web.add_version(tmp_path, "abc1234")
    text = {f.name: f.read_text(encoding="utf-8") for f in tmp_path.iterdir() if f.is_file()}
    for page, names in {
        "index.html": ("icon.svg", "theme.css", "style.css", "cover.svg", "mechanisms.js", "app.js"),
        "app.js": ("worker.js",),
        "worker.js": ("./robot-check.js",),
        "theme.css": ("tokens.css",),
    }.items():
        for name in names:
            assert f'"{name}?v=abc1234"' in text[page]
            assert f'"{name}"' not in text[page]


def test_an_uploaded_config_is_used():
    first = build(links={"j_wrist": {"with": "", "reverse": True}})
    config = (Path(first["folder"]) / "advantagescope.yaml").read_text(encoding="utf-8")
    assert "direction: -1" in config
    found = json.loads(web.inspect(str(EXPORT), config))
    assert found["from_config"]
    # Every mate, not only the config's, so the page can tell another robot from a new export of this one.
    plain = json.loads(web.inspect(str(EXPORT)))
    assert (found["robot"], found["joints"]) == (plain["robot"], [m["joint"] for m in plain["mates"]])
    assert [m["label"] for m in found["mates"]] == [s["signal"] for s in first["signals"]]
    job = build(config=config)
    assert job["signals"] == first["signals"]


@pytest.mark.parametrize(
    ("name", "spins"),
    [("j_grabberwheel_3", True), ("j_intake_roller", True), ("j_intake_roller_pivot", False), ("j_wrist", False)],
)
def test_spinning_parts_are_guessed_from_their_names(name, spins):
    assert web._spins(name) is spins


@pytest.mark.parametrize(
    ("options", "message"),
    [
        ({"config": "robot: ["}, "not valid YAML"),
        ({"config": "robot: 5"}, "the config"),
        ({"robot_mass": -1}, "more than 0"),
        ({"motors": {"j_wrist": {"count": 0, "reduction": 3}}}, "more than 0"),
        ({"motors": {"j_elevator_stage1": {"count": 1, "reduction": 3, "radius": 1.8}}}, "too big"),
        ({"drive": {"kind": "swerve", "reduction": 0}}, "more than 0"),
        ({"drive": {"kind": "tank", "reduction": 8.45}}, "no tank drive yet"),
        ({"links": {"j_nope": {"with": ""}}}, "j_nope"),
    ],
)
def test_problems_come_back_as_messages(options, message):
    job = build(**options)
    assert message in job["error"]
    assert "Something went wrong" not in job["error"]


def test_a_file_that_is_not_an_export(tmp_path):
    bad = tmp_path / "notes.zip"
    bad.write_bytes(b"hello")
    for reply in (web.inspect(str(bad)), web.build(str(bad))):
        assert "not a readable zip" in json.loads(reply)["error"]


def numbers(folder: Path, name: str) -> list[tuple]:
    """A robot file as (tag, key, words), with numbers as floats."""
    out = []
    for e in ET.parse(folder / name).iter():
        for key, value in e.attrib.items():
            try:
                out.append((e.tag, key, [float(v) for v in value.split()]))
            except ValueError:
                out.append((e.tag, key, value))
    return out


@pytest.mark.skipif("CAD2YAPS_SITE" not in os.environ, reason="needs a site from scripts/build-web.py")
def test_the_browser_makes_the_same_robot(tmp_path):
    options = OPTIONS | {
        "motors": {"j_wrist": {"count": 1, "reduction": 50}},
        "openings": ["j_wrist"],
        "open_frame": True,
    }
    options["drive"] = {"kind": "swerve", "reduction": 6.75, "model": "Neo"}
    native = build(**options)
    ours = unzip(web.download()[1], tmp_path / "native")
    runner = Path(__file__).with_name("pyodide_runner.mjs")
    site = Path(os.environ["CAD2YAPS_SITE"]).resolve()
    args = ["node", runner, site, EXPORT, json.dumps(options), tmp_path / "web.zip"]
    job = json.loads(subprocess.run(args, check=True, stdout=subprocess.PIPE, text=True).stdout)
    assert "error" not in job, job
    assert job["signals"] == native["signals"] and job["motors"] == native["motors"]
    assert job["drivetrain"] == native["drivetrain"] != ""
    assert "meshes/" in job["refused"]  # MuJoCo's web build does refuse a broken robot
    theirs = unzip((tmp_path / "web.zip").read_bytes(), tmp_path / "web")
    names = [sorted(p.relative_to(f).as_posix() for p in f.rglob("*")) for f in (ours, theirs)]
    assert names[0] == names[1]
    files = ("robot.xml", "robot-motors.xml")
    ours, both = ([row for name in files for row in numbers(f, name)] for f in (ours, theirs))
    for (tag, key, a), (tag2, key2, b) in zip(ours, both, strict=True):
        assert (tag, key) == (tag2, key2)
        if isinstance(a, str):
            assert a == b
        else:
            np.testing.assert_allclose(a, b, rtol=1e-6, atol=1e-7, err_msg=f"{tag} {key}")
    mujoco.MjModel.from_xml_path(str(theirs / "robot.xml"))


@pytest.mark.skipif("CAD2YAPS_SITE" not in os.environ, reason="needs a site from scripts/build-web.py")
def test_a_failed_download_gets_a_clear_message(tmp_path):
    site = tmp_path / "site"
    shutil.copytree(os.environ["CAD2YAPS_SITE"], site)
    (package,) = (site / "pyodide").glob("referencing-*.whl")  # jsonschema needs it; nothing asks for it by name
    package.write_bytes(b"half a file")
    # In Node, Pyodide takes a folder, not the address that the worker gives it.
    (site / "pyodide" / "pyodide.mjs").rename(site / "pyodide" / "real.mjs")
    (site / "pyodide" / "pyodide.mjs").write_text(
        'import { fileURLToPath } from "node:url";\n'
        'import { loadPyodide as load } from "./real.mjs";\n'
        "export const loadPyodide = ({ indexURL }) => load({ indexURL: fileURLToPath(indexURL) });\n"
    )
    args = ["node", Path(__file__).with_name("worker_runner.mjs"), site]
    done = subprocess.run(args, check=True, capture_output=True, text=True, timeout=120)
    answer = json.loads(done.stdout.splitlines()[-1])
    assert answer["type"] == "error" and answer["fatal"] and answer["download"]
    assert answer["message"].startswith("Could not download everything this page needs. Check the network")
    assert "referencing" in done.stderr  # the details, for whoever looks into it


def test_every_uvx_command_names_the_python():
    """uv does not read requires-python from a zip's address, so without this it takes the newest Python."""
    readme = (Path(__file__).parent.parent / "README.md").read_text(encoding="utf-8")
    commands = re.findall(r"uvx [^`\n]*--from[^\n]*", readme) + [web.DRIVE]
    assert len(commands) > 1
    assert [c for c in commands if not c.startswith("uvx --python 3.12 --from ")] == []
