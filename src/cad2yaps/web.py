# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""What the web page's worker (web/worker.js) calls under Pyodide: an Onshape export in, a zip for MuJoCo out.

This is the only module that runs cad2ascope. It uses cad2ascope the way cad2ascope's own page does, and hands the
finished robot folder to ``convert``. Each call takes and returns plain values (JSON text and bytes), and everything
stays in Pyodide's in-memory file system. The tests run it natively too.
"""

from __future__ import annotations

import fnmatch
import io
import json
import re
import shutil
import traceback
import zipfile
from collections import Counter, defaultdict
from pathlib import Path, PurePosixPath

from cad2yaps import __version__
from cad2yaps.convert import CHASSIS, YAPS_HAS_TANK, ConvertError, Motor, convert, drive_line
from cad2yaps.motors import MODELS, part_model

WORK = Path("/work/out")
MOVED_BACK = "in the wrong place"  # in cad2ascope's warnings about parts and connectors that Onshape's export misplaced
ZIP_TIME = (1980, 1, 1, 0, 0, 0)  # fixed, so the same robot always zips to the same bytes
SPINS = ("*wheel*", "*roller*", "*spindexer*")  # names that usually mean a part that spins freely
SPIN_NOT = ("*pivot*", "*arm*", "*hood*", "*turret*", "*deploy*")

DRIVE = (
    'uvx --python 3.12 --from "cad2yaps[drive] @ https://github.com/FRC1076/cad2yaps/archive/main.zip" cad2yaps-drive'
)
README = """\
{name}: a MuJoCo robot made from an Onshape export by cad2yaps {version}.

To open it
1. Unzip this file first. The viewer can't open a robot that is still inside a zip.
2. Open MuJoCo's viewer. Either:
   - download MuJoCo from https://github.com/google-deepmind/mujoco/releases and start it
     (Windows: bin\\simulate.exe. Mac: the MuJoCo app. Linux: bin/simulate), or
   - with uv installed, run: uv run --with mujoco python -m mujoco.viewer
3. Drag robot.xml onto the viewer's window. Keep the meshes folder next to robot.xml.

To drive it, with a gamepad or the keyboard
1. Install uv, once per computer: https://docs.astral.sh/uv/getting-started/installation/
2. In a terminal, run this. It is one line, and it reads the zip, so nothing needs to be unzipped:
   {drive} "~/Downloads/{file}"
   If the zip is somewhere else, change the part in the last quotes. For a tank drive, such as the Kitbot's, add --tank.
   The first run needs the internet. To drive without it later, put --offline right after uvx.

In MuJoCo's viewer, the sliders under Control move the mechanisms. Press 3 to show or hide the collision shapes, and 2 for the CAD shapes.

What is in here
- robot.xml: the robot, {mass:.1f} kg ({pounds:.0f} lb), on a flat floor{robot_for}
{motors_file}- meshes: its shapes
- signals.json: for each mechanism, its actuator number, units, range and starting value
- advantagescope.yaml: the settings used, which you can edit and use again on the page
- report.md: cad2ascope's report on the export

Motor strength in robot.xml is a placeholder: every mechanism follows its slider about equally fast. robot.xml has no drivetrain:
cad2yaps-drive adds a simple one that pushes the robot around.
{height}{drivetrain}{motors}This file holds your team's CAD, so share it only with people who may see it.
"""

YAPS_HEIGHT = """\

In YAPS
YAPS doesn't read the robot's height from robot.xml. In your robot code, add this right after RobotModel.fromMjcf(...):
   {line}
Without it the robot sits too low or too high, and may drag on the carpet. The number is measured from the wheels in
your CAD, so it is wrong if you left them out.

"""
MOTORS_FILE = """\
- robot-motors.xml: the same robot, for your robot code in YAPS. A mechanism with motors has no slider that holds it, so
  it falls until your code runs the motors
"""
MOTORS = """\

To run your own mechanism code in YAPS
Give RobotModel.fromMjcf(...) robot-motors.xml instead of robot.xml. Pass these to withMechanisms(...){change}:
{lines}
The rotor inertia is a guess, 0.00005 kg m^2 for each motor. The whole example is at
https://github.com/FRC1076/cad2yaps#run-your-own-mechanism-code

"""
DRIVETRAIN = """\

Your drivetrain in YAPS
Add this to your {config}{change}:
   {line}
{about}

"""
_name = ""


def _error(e: BaseException) -> str:
    from cad2ascope.errors import CadError

    if isinstance(e, CadError | ConvertError):
        return json.dumps({"error": str(e)})
    detail = "".join(traceback.format_exception_only(type(e), e)).strip()
    if isinstance(e, MemoryError):
        return json.dumps({"error": "out of memory", "fatal": True})
    return json.dumps({"error": f"Something went wrong inside cad2yaps ({detail}).", "fatal": True})


def _spins(name: str) -> bool:
    """Whether to tick "Spins" to begin with. Only a guess from the name: the person can change it."""
    name = name.lower()
    return any(fnmatch.fnmatch(name, p) for p in SPINS) and not any(fnmatch.fnmatch(name, p) for p in SPIN_NOT)


def inspect(zip_path: str, config_text: str = "") -> str:
    """The robot's mechanisms, for the page's list (web/mechanisms.js).

    What cad2ascope's mechanisms() gives, with a label for each mate and whether it starts as a spinning part. "joints" is
    every j_ mate, so the page can tell another robot from a new export.
    With a config, there is one mate per signal and nothing to link, because the config already says so.
    """
    from cad2ascope.export import load_export
    from cad2ascope.inspect_cmd import mechanisms

    try:
        data = _yaml(config_text) if config_text else None
        with load_export(Path(zip_path)) as export:
            found = mechanisms(export.robot)
            in_cad = _motors_in(export.robot, {m["joint"] for m in found["mates"]})
        carrier = {m["joint"]: m["rides_on"] for m in found["mates"]}
        found["joints"] = list(carrier)
        found["motor_models"] = list(MODELS.items())
        found["drive_motor"] = _guess_drive(in_cad)
        found["tank"] = YAPS_HAS_TANK
        if data:
            mates, seen = [], set()
            for joint, entry in (data.get("joints") or {}).items():
                signal = entry["signal"]
                if signal in seen:
                    continue
                seen.add(signal)
                units = data["signals"][signal]["units"]
                mates.append({"joint": joint, "label": signal, "units": units, "with": "", "spins": _spins(signal)})
                mates[-1]["motor"] = _guess(in_cad, carrier.get(joint, ""))
            found["motors_found"] = _say(in_cad)
            return json.dumps(
                found | {"mates": mates, "suggestions": [], "stages": [], "still": [], "from_config": True}
            )
        for m in found["mates"]:
            m["label"] = m["joint"].removeprefix("j_")
            m["spins"] = m["units"] == "rad" and _spins(m["joint"])
            m["motor"] = _guess(in_cad, m["rides_on"])
        found["motors_found"] = _say(in_cad)
        return json.dumps(found | {"from_config": False})
    except BaseException as e:  # noqa: BLE001 (every failure goes back to the page as a message)
        return _error(e)


def _motors_in(robot, listed: set[str]) -> dict[str, Counter]:
    """The motors in the CAD, by the mate that carries them, or "" for the frame: {place: {model: how many}}.

    Onshape also exports empty links that are named after a part, so only links with a shape count.
    """
    place, found = {robot.root: ""}, defaultdict(Counter)
    for joint in robot.walk():
        place[joint.child] = joint.name if joint.name in listed else place[joint.parent]
    for name, link in robot.links.items():
        if link.visuals:
            meshes = [part_model(PurePosixPath(v.mesh).stem) for v in link.visuals]
            model = part_model(name)
            found[place[name]].update([model] if model else filter(None, meshes))
    return {where: motors for where, motors in found.items() if motors}


def _guess(in_cad: dict[str, Counter], carrier: str) -> str:
    """The motor that a mechanism probably has, or "". The person can change it.

    It is the only kind on the robot, or else the only kind on the part that carries the mechanism.
    """
    for kinds in (set().union(*in_cad.values()), set(in_cad.get(carrier, ()))):
        if len(kinds) == 1:
            return kinds.pop()
    return ""


def _guess_drive(in_cad: dict[str, Counter]) -> str:
    """The motor that probably drives the wheels, or "". A swerve has four of them on its frame, and so has a
    tank drive with two on each side, so a kind with fewer isn't it. The turning motors can be of another kind, so with two kinds left nobody can tell."""
    kinds = [model for model, count in in_cad.get("", Counter()).items() if count >= 4]
    return kinds[0] if len(kinds) == 1 else ""


def _say(in_cad: dict[str, Counter]) -> str:
    """Like "8 Kraken X60 on the frame, 4 Kraken X60 on wrist", or "" if no motor was recognized."""
    return ", ".join(
        f"{count} {MODELS[model]} on {where.removeprefix('j_') or 'the frame'}"
        for where, motors in sorted(in_cad.items())  # the frame first
        for model, count in motors.items()
    )


def _yaml(text: str) -> dict:
    """The config, checked by cad2ascope so that its mistakes are explained in its words."""
    import yaml
    from cad2ascope.config import parse_config
    from cad2ascope.errors import CadError

    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as e:
        raise CadError(f"The config is not valid YAML: {e}") from None
    parse_config(data, source="the config")
    return data


def worth_showing(warning: str) -> bool:
    """Whether cad2ascope moved something that changes this robot. The cameras and frames aren't in it, but the origin
    places all of it."""
    return MOVED_BACK in warning and ("mate connector" not in warning or "places the whole robot" in warning)


def starter_config(zip_path: str, name: str, links: dict, leave_out: list[str]) -> str:
    """cad2ascope's starter config for this export, with more parts left out of the shapes."""
    from cad2ascope.export import load_export
    from cad2ascope.inspect_cmd import init_text

    with load_export(Path(zip_path)) as export:
        text = init_text(export.robot, name=name or None, links=links)
    extra = "".join(f", {json.dumps(p)}" for p in leave_out)
    text, count = re.subn(r"(?m)^(  exclude_names: \[.*)\]$", lambda m: f"{m[1]}{extra}]", text)
    if count != 1:
        raise RuntimeError("cad2ascope's starter config no longer has one exclude_names line")
    return text


def build(zip_path: str, options: str = "{}", progress=None) -> str:
    """Build the robot into ``WORK``. Returns JSON: what the page shows, or {"error": ...}.

    ``options`` is JSON: ``config`` (text of an uploaded config, or ""), ``name``, ``links`` (cad2ascope's init_text), ``spin``
    (joints whose signal is a speed), ``leave_out`` (name patterns), ``robot_mass`` (kg, or null), ``openings`` (joints
    whose parts keep their openings), ``open_frame`` (whether the chassis does), ``drive`` (``kind``, ``reduction``,
    maybe ``model`` and, for a tank drive, ``per_side``, or null) and ``motors`` (joint -> ``count``, ``reduction``, maybe ``model`` and, for one that slides, ``radius`` in meters).
    """
    global _name
    from cad2ascope.build import build as build_folder
    from cad2ascope.check import without_baseline

    o, stage = json.loads(options), progress or (lambda _msg: None)
    try:
        shutil.rmtree(WORK, ignore_errors=True)
        drivetrain = drive_line(**o["drive"]) if o.get("drive") else ""
        tank = bool(drivetrain) and o["drive"]["kind"] == "tank"
        text = o.get("config") or starter_config(
            zip_path, (o.get("name") or "").strip(), o.get("links") or {}, o.get("leave_out") or []
        )
        joints = _yaml(text).get("joints") or {}
        text, _ = without_baseline(text)  # it names a file in the robot repo, which the page can't see
        robot = WORK / "robot"
        robot.mkdir(parents=True)
        config = robot / "advantagescope.yaml"
        config.write_text(text, encoding="utf-8", newline="\n")
        built = build_folder(zip_path, config, WORK / "ascope", WORK, progress=stage, sweep_log=None)
        ascope = built.folder
        # The page shows one picture, not cad2ascope's preview images. Its other warnings stay in report.md.
        moved = [w.replace("the preview images", "the picture") for w in built.warnings if worth_showing(w)]
        manifest = json.loads((ascope / "manifest.json").read_text(encoding="utf-8"))
        stage("Making the MuJoCo robot")
        velocity = {joints[j]["signal"] for j in o.get("spin") or [] if j in joints}
        openings = {joints[j]["signal"] for j in o.get("openings") or [] if j in joints}
        if o.get("open_frame"):
            openings.add(CHASSIS)
        if openings:
            stage("Making the MuJoCo robot, and keeping its openings")
        result = convert(
            ascope, robot, o.get("robot_mass"), velocity=velocity, visual=True, portable=True, openings=openings
        )
        motors = {joints[j]["signal"]: Motor(**m) for j, m in (o.get("motors") or {}).items() if j in joints}
        lines = _with_motors(ascope, robot, o.get("robot_mass"), velocity, motors, openings) if motors else []
        shutil.copy(ascope / "report.md", robot / "report.md")
        _name = re.sub(r"[^A-Za-z0-9_-]+", "_", ascope.name.removeprefix("Robot_")).strip("_") or "robot"
        readme = README.format(
            name=manifest["robot"]["name"],
            version=__version__,
            mass=result.mass_kg,
            pounds=result.mass_kg / 0.45359237,
            drive=DRIVE,
            file=f"{_name}-mujoco.zip",
            height=YAPS_HEIGHT.format(line=result.yaps_height) if result.yaps_height else "",
            robot_for=". For MuJoCo's viewer and cad2yaps-drive" if lines else "",
            drivetrain=_drivetrain_help(drivetrain, tank) if drivetrain else "",
            motors_file=MOTORS_FILE if lines else "",
            motors=_motors_help(lines) if lines else "",
        )
        (robot / "README.txt").write_text(readme, encoding="utf-8", newline="\n")
        stage("Drawing a picture of it")
        _picture(ascope, manifest)
        return json.dumps(
            {
                "robot_name": manifest["robot"]["name"],
                "mass_kg": result.mass_kg,
                "signals": result.signals,
                "notes": moved + result.notes,
                "yaps_height": result.yaps_height,
                "drivetrain": drivetrain,
                "tank": tank,
                "motors": lines,
                "picture": str(WORK / "picture.png"),
                "folder": str(robot),
                "drive": f'{DRIVE} "~/Downloads/{_name}-mujoco.zip"',
            }
        )
    except BaseException as e:  # noqa: BLE001
        return _error(e)


def _drivetrain_help(line: str, tank: bool) -> str:
    change = ", and change MOTOR to your motor, such as DCMotor.getKrakenX60(1)" if "(MOTOR)" in line else ""
    about = (
        "TankRobotSimConfig is for a tank drive. Use it in place of RobotSimConfig."
        if tank
        else "YAPS doesn't simulate the turning motors. It turns the wheels to their angles at once."
    )
    config = "TankRobotSimConfig" if tank else "RobotSimConfig"
    return DRIVETRAIN.format(line=line, change=change, config=config, about=about)


def _motors_help(lines: list[str]) -> str:
    change = any(" MOTOR, " in line for line in lines)
    return MOTORS.format(
        lines=",\n".join(f"   {line}" for line in lines),
        change=",\nand change MOTOR to your motor, such as DCMotor::getKrakenX60" if change else "",
    )


def _with_motors(
    ascope: Path,
    robot: Path,
    robot_mass: float | None,
    velocity: set[str],
    motors: dict[str, Motor],
    openings: set[str],
) -> list[str]:
    """Add robot-motors.xml, which shares its meshes with robot.xml. Returns the Java line for each motor.

    robot.xml keeps its sliders, because MuJoCo's viewer and cad2yaps-drive can't hold a mechanism up with a motor.
    """
    out = WORK / "motors"
    result = convert(
        ascope, out, robot_mass, velocity - set(motors), visual=True, portable=True, motors=motors, openings=openings
    )
    shutil.copy(out / "robot.xml", robot / "robot-motors.xml")
    return [s["yaps_motor"] for s in result.signals if "yaps_motor" in s]


def _picture(ascope: Path, manifest: dict) -> None:
    """The robot as exported, standing on a scale."""
    import numpy as np
    from cad2ascope.render import Mesh, load_glb, png_bytes, render
    from trimesh.creation import box

    files = [manifest["base"]["file"], *(c["file"] for c in manifest["components"])]
    meshes = [mesh for f in files for mesh in load_glb(ascope / f)]
    if meshes:
        points = np.vstack([m.vertices for m in meshes])
        low, high = points.min(axis=0), points.max(axis=0)
        side = 1.25 * max(high[0] - low[0], high[1] - low[1])
        x, y = (low[:2] + high[:2]) / 2
        # The scale touches the robot's lowest point, so a part that hangs below the wheels shows up as a gap.
        for top, thick, rgba in ((0.0, 0.02, (1, 1, 1, 1)), (0.02, 0.04, (0.38, 0.286, 0.58, 1))):
            plate = box(extents=(side, side, side * thick))
            plate.apply_translation((x, y, low[2] - side * (top + thick / 2) - 1e-4))
            meshes.append(Mesh(np.asarray(plate.vertices), np.asarray(plate.faces), np.array(rgba, dtype=float)))
    picture = render(meshes, 960, 720)
    (WORK / "picture.png").write_bytes(png_bytes(picture))


def download() -> tuple[str, bytes]:
    """The built robot as one zip, inside a folder of its own: (file name, bytes)."""
    robot, buf = WORK / "robot", io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for path in sorted(p for p in robot.rglob("*") if p.is_file()):
            info = zipfile.ZipInfo(f"{_name}/{path.relative_to(robot).as_posix()}", ZIP_TIME)
            info.compress_type, info.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
            z.writestr(info, path.read_bytes())
    return f"{_name}-mujoco.zip", buf.getvalue()
