# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""cad2ascope robot folder -> MuJoCo model (MJCF) for YAPS.

Reads only cad2ascope's published output: manifest.json and the .glb files it names. The model has one body per
cad2ascope component, nested the same way, inside a free-floating body named ``robot``.

**Signals.** Robot code thinks in signals (elevator height, arm angle), and cad2ascope defines how a signal moves a
joint: ``q = direction * ratio * (signal - zero_offset)``. Here every joint coordinate is shifted by
``gain * zero_offset`` (MuJoCo's ``ref``) and every actuator gets ``gear = 1 / gain``, so an actuator's length IS the
signal. YAPS writes a command straight to ``ctrl[actuator_id]``, so robot code can send signal values unchanged.

A signal with a ``Motor`` gets a plain ``<motor>`` instead, because YAPS's MechanismMotor works on the joint and wants a
gear of 1. There the ratio goes into the Java line that ``_yaps_motor`` writes.
"""

from __future__ import annotations

import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from cad2yaps.motors import MODELS
from cad2yaps.openings import MAX_SHAPES, MIN_SIZE, shapes

# How fast a mechanism answers a position command, in rad/s. The gains follow from it and the mechanism's inertia, so
# a heavy arm and a light hood respond alike. A placeholder for the real motor and controller, like the armatures.
RESPONSE = 40.0
ARMATURE = {"slide": 0.1, "hinge": 0.01}  # kg or kg m^2: a motor's own inertia, as the joint feels it
ROTOR_INERTIA = 5e-5  # kg m^2 for one motor. A guess: we found no published number for any FRC motor.
MAX_RADIUS = 0.15  # m. No FRC spool, sprocket or pulley is bigger, so a bigger number was typed in inches.
FLOOR_GAP = 0.001  # m, how far above the floor the robot starts
WHEEL_HEIGHT = 0.02  # m, the bottom slice of the chassis that is only wheels, so that nothing but our floor touches it
# TankRobotSimConfig is in YAPS's main branch, but not in 0.12.0. Make this True once a published YAPS has it. The page
# and the command then offer it, and the README should say so.
YAPS_HAS_TANK = False
WHEEL_CLEARANCE = 0.004  # m, how far above the lowest wheel the others may sit, like the outer wheels of a tank drive
WHEEL_GAP = 0.06  # m, more than the two edges of one wheel are apart, less than two wheels
MIN_WHEEL_LENGTH = 0.04  # m, how long a wheel is where WHEEL_HEIGHT cuts it; a corner or a bolt is shorter
CHASSIS = "chassis"  # what ``openings`` calls the part without a signal
GRAY, WHITE = (180, 180, 180, 255), (255, 255, 255, 255)  # a part with no material, and one with no color
MIN_MASS = 0.001  # kg, the least a body may weigh, so that MuJoCo does not refuse a massless group


class ConvertError(Exception):
    """A problem the person running the tool can fix. The message says how."""


@dataclass(frozen=True)
class Motor:
    """The motors that move one signal, which the CAD doesn't say."""

    count: int
    reduction: float  # motor turns per turn of the spool, arm or roller
    radius: float | None = None  # m, of the spool, sprocket or pulley, for a signal in meters
    rotor_inertia: float | None = None  # kg m^2, of one motor
    model: str | None = None  # a key of motors.MODELS, or None if it isn't known

    @property
    def turns(self) -> float:
        """Motor radians per unit of the signal."""
        return self.reduction / (self.radius or 1.0)


@dataclass
class Result:
    xml: str
    signals: list[dict]  # one per actuator, in actuator_id order
    mass_kg: float
    notes: list[str] = field(default_factory=list)
    wheels: list[tuple[float, float]] = field(default_factory=list)  # x and y of each, in the robot frame
    origin_height: float = 0.0  # m, the robot's origin above the floor when the CAD's wheels touch it

    @property
    def yaps_height(self) -> str:
        """The call that tells YAPS the height, which it doesn't read from robot.xml. Empty when the height is 0."""
        height = f"{self.origin_height:.4f}"
        return f".withOriginHeightMeters({height})" if float(height) else ""


@dataclass
class _Group:
    """The base (no joint) or one component, with its mass in its own joint frame."""

    name: str
    file: str
    T0: np.ndarray
    mass: float
    center: np.ndarray
    inertia: np.ndarray
    volume_without_material: float
    # The parts with no material as one body, as heavy as they plausibly are: (mass, center, inertia about it)
    without_material: tuple[float, np.ndarray, np.ndarray] | None = None
    component: dict | None = None


def _text(values: Iterable[float]) -> str:
    return " ".join(f"{float(v) + 0.0:.9g}" for v in values)


def _quat(r: np.ndarray) -> np.ndarray:
    return Rotation.from_matrix(r).as_quat(canonical=True, scalar_first=True)


def _gain(c: dict) -> float:
    return float(c["direction"]) * float(c["ratio"])


def _forward(c: dict) -> dict:
    """The same joint, turned around if needed so that it moves in its positive direction when the signal rises."""
    if _gain(c) > 0:
        return c
    limits = c["limits"] and [None if v is None else -v for v in reversed(c["limits"])]
    return c | {"axis": [-v for v in c["axis"]], "ratio": -c["ratio"], "limits": limits}


def _offset(c: dict) -> float:
    """What to add to the CAD's joint position (0 as exported) so that dividing by the gain gives the signal."""
    return _gain(c) * float(c.get("zero_offset") or 0.0)


def _group(entry: dict, name: str, T0: np.ndarray) -> _Group:
    mass = entry.get("mass")
    if mass is None:
        raise ConvertError(
            "manifest.json has no mass in it. Build the robot folder again with a cad2ascope that writes mass "
            "(0.5.0 or newer)."
        )
    r = T0[:3, :3]

    def local(body: dict) -> tuple[np.ndarray, np.ndarray]:
        """The center and inertia in the group's own frame, as a MuJoCo body wants. The manifest gives robot frame."""
        # The manifest's numbers are rounded, which can push a thin shaft's smallest inertia to 0 or below.
        size, axes = np.linalg.eigh(r.T @ np.array(body["inertia"]) @ r)
        return r.T @ (np.array(body["center_of_mass"]) - T0[:3, 3]), axes @ np.diag(np.maximum(size, 1e-9)) @ axes.T

    center, inertia = np.zeros(3), np.zeros((3, 3))
    if mass["center_of_mass"] is not None:
        center, inertia = local(mass)
    group = _Group(name, entry["file"], T0, mass["mass_kg"], center, inertia, mass["volume_without_material_m3"])
    if light := mass.get("without_material"):  # cad2ascope after 0.10.2
        group.without_material = (light["plausible_kg"], *local(light))
    return group


def _add(g: _Group, share: float) -> None:
    """Fill a group's parts with no material to this share of what they plausibly weigh."""
    mass, center, inertia = g.without_material
    bodies = [(g.mass, g.center, g.inertia), (mass * share, center, inertia * share)]
    g.mass = sum(m for m, _, _ in bodies)
    g.center = sum(m * c for m, c, _ in bodies) / g.mass
    g.inertia = np.zeros((3, 3))
    for m, c, own in bodies:
        d = c - g.center
        g.inertia += own + m * (float(d @ d) * np.eye(3) - np.outer(d, d))  # parallel axis theorem


def _set_robot_mass(groups: list[_Group], target: float) -> str:
    """Bring the robot to its real weight. Returns a note that says how.

    The missing mass is mostly in the parts with no material, so it goes there first, up to what they plausibly weigh.
    Without that limit, one small bracket could get the weight of all the wiring. Whatever is still missing, or extra,
    scales every group alike. cad2ascope's robot numbers do the same.

    A folder from cad2ascope 0.10.2 or older does not say where those parts are. Then each group gets a share by their
    volume, and its center of mass stays put.
    """
    total = sum(g.mass for g in groups)
    plausible = sum(g.without_material[0] for g in groups if g.without_material and g.mass > 0)
    if target > total and plausible > 0:
        share = min((target - total) / plausible, 1.0)
        for g in groups:
            if g.without_material and g.mass > 0:
                _add(g, share)
        rest = target / sum(g.mass for g in groups)
        for g in groups:
            g.mass *= rest
            g.inertia = g.inertia * rest
        return f"Changed the robot's mass from {total:.1f} kg in the CAD to {target:.1f} kg, in the parts with no material."
    volume = sum(g.volume_without_material for g in groups)
    share_by_volume = target > total and volume > 0
    for g in groups:
        if g.mass <= 0:
            continue
        extra = g.volume_without_material / volume * (target - total) if share_by_volume else 0.0
        factor = (g.mass + extra) / g.mass if share_by_volume else target / total
        g.mass *= factor
        g.inertia = g.inertia * factor
    how = "in the parts with no material" if share_by_volume else "by scaling every part alike"
    return f"Changed the robot's mass from {total:.1f} kg in the CAD to {target:.1f} kg, {how}."


def _check_manifest(components: list[dict], velocity: set[str]) -> None:
    signals = {c["signal"] for c in components}
    unknown = sorted(velocity - signals)
    if unknown:
        raise ConvertError(f"No signal named {', '.join(unknown)}. This robot has: {', '.join(sorted(signals))}.")
    for c in components:
        if _gain(c) == 0:
            raise ConvertError(f"{c['joint']} has a ratio of 0, so its signal cannot move it. Fix the ratio.")
        limits = c["limits"]
        if limits and None not in limits and not limits[0] < limits[1]:
            raise ConvertError(f"{c['joint']} has no room to move (limits {limits[0]} to {limits[1]}). Fix its limits.")


def _check_motors(components: list[dict], velocity: set[str], motors: dict[str, Motor]) -> None:
    kinds = {}
    for c in components:
        kinds.setdefault(c["signal"], c["type"])  # of the joint that gets the motor
    for signal, m in motors.items():
        if signal not in kinds:
            raise ConvertError(f"No signal named {signal}. This robot has: {', '.join(sorted(kinds))}.")
        if signal in velocity:
            raise ConvertError(f"{signal} has both --motor and --velocity. A motor can spin too, so use only --motor.")
        if kinds[signal] == "prismatic" and m.radius is None:
            raise ConvertError(f"{signal} slides, so its motor also needs the radius of the spool, sprocket or pulley.")
        if kinds[signal] != "prismatic" and m.radius is not None:
            raise ConvertError(f"{signal} turns, so its motor needs no radius. Leave it out.")
        if m.model is not None and m.model not in MODELS:
            raise ConvertError(f"{signal} has the motor {m.model!r}. Choose one of these: {', '.join(MODELS)}.")
        sizes = [v for v in (m.reduction, m.radius, m.rotor_inertia) if v is not None]
        if m.count < 1 or not all(math.isfinite(v) and v > 0 for v in sizes):
            raise ConvertError(f"The numbers for the motor of {signal} must all be more than 0.")
        if m.radius and m.radius > MAX_RADIUS:
            raise ConvertError(
                f"The spool, sprocket or pulley of {signal} would have a radius of {m.radius:g} m, which is too big. Give the "
                "radius, not the diameter, in meters or with a unit, like 0.9in."
            )


def _check_openings(components: list[dict], openings: Iterable[str]) -> set[str]:
    openings, signals = set(openings), {c["signal"] for c in components}
    if unknown := sorted(openings - signals - {CHASSIS}):
        raise ConvertError(
            f"No signal named {', '.join(unknown)}. This robot has: {', '.join(sorted(signals))}. For the part that "
            f"carries the wheels, use {CHASSIS}."
        )
    return openings


def drive_line(kind: str, reduction: float, model: str | None = None, per_side: int | None = None) -> str:
    """The Java that gives YAPS the drivetrain's motors. It isn't part of robot.xml, so ``convert`` doesn't need it.

    For a ``swerve``, YAPS puts the same motor on all four modules, and turns the wheels to their angles at once, without
    motors. A ``tank`` has ``per_side`` motors on the gearbox of each side.
    """
    if kind == "tank" and not YAPS_HAS_TANK:
        raise ConvertError(
            "The published YAPS has no tank drive yet, only four-wheel swerve. Leave the drivetrain out."
        )
    if kind not in ("swerve", "tank"):
        raise ConvertError(f"The drivetrain is {kind!r}, but YAPS has only swerve{' and tank' * YAPS_HAS_TANK}.")
    if model is not None and model not in MODELS:
        raise ConvertError(f"The drivetrain has the motor {model!r}. Choose one of these: {', '.join(MODELS)}.")
    if not (math.isfinite(reduction) and reduction > 0):
        raise ConvertError("The gear reduction of the drivetrain must be more than 0.")
    if kind == "tank" and not (isinstance(per_side, int) and per_side > 0):
        raise ConvertError("A tank drive needs the number of motors on each side, a whole number above 0.")
    motor = f"DCMotor.get{model}(1)" if model else "MOTOR"
    side = f".withMotorsPerSide({per_side})" if kind == "tank" else ""
    return f".withDriveMotor({motor}).withGearing({reduction:.9g}){side}"


def _not_a_robot_folder(folder: Path) -> str:
    """Why ``folder`` has no manifest.json that can be read, and what to pass instead."""
    if not folder.exists():
        return f"{folder}: there is no such folder. Check the spelling, and which folder your terminal is in."
    if folder.is_file() and folder.suffix.lower() == ".zip":
        return (
            f"{folder} is a zip file. cad2yaps needs the Robot_... folder that cad2ascope makes. "
            "If this is the export from Onshape, run it through cad2ascope first."
        )
    if robots := sorted(p.parent.name for p in folder.glob("Robot_*/manifest.json")):
        return f"{folder} holds robot folders. Pass one of them, not the folder around them: {', '.join(robots)}"
    return f"{folder} has no readable manifest.json. Pass the Robot_... folder cad2ascope made."


def convert(
    folder: Path,
    out: Path,
    robot_mass: float | None = None,
    velocity: Iterable[str] = (),
    visual: bool = False,
    portable: bool = False,
    motors: dict[str, Motor] | None = None,
    openings: Iterable[str] = (),
) -> Result:
    """Write ``robot.xml``, ``signals.json`` and the collision meshes into ``out``.

    ``robot_mass`` is the robot's real mass in kg, if the CAD's total is wrong. ``velocity`` names the signals that
    are spun at a speed (rollers, flywheels) instead of moved to a position. ``visual`` adds the colored CAD shapes for
    MuJoCo's viewer; YAPS does not draw anything, so it does not need them. ``portable`` puts the meshes in a
    ``meshes`` folder and names them from robot.xml's own folder, so the result can be moved or zipped. ``motors`` gives
    signals a motor that robot code runs with a voltage in YAPS, instead of an actuator that follows a command.
    ``openings`` names the signals, or ``chassis``, whose parts keep their real openings instead of being one solid shape.

    Under Pyodide there is no ``mujoco`` package, so there the web page opens the model with MuJoCo's own web build.
    """
    folder, out, velocity, motors = Path(folder), Path(out).resolve(), set(velocity), motors or {}
    try:
        manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        raise ConvertError(_not_a_robot_folder(folder)) from None
    components = manifest["components"]
    _check_manifest(components, velocity)
    _check_motors(components, velocity, motors)
    openings = _check_openings(components, openings)
    components = [_forward(c) if c["signal"] in motors else c for c in components]

    base = _group(manifest["base"], "robot", np.eye(4))
    groups = [base]
    for c in components:
        g = _group(c, c["joint"], np.array(c["T0"], dtype=float))
        g.component = c
        groups.append(g)
    if sum(g.mass for g in groups) <= 0:
        raise ConvertError("The export has no mass in it. Give the parts materials in Onshape and export again.")

    notes = []
    massless = [g for g in groups if g.mass <= 0 and (g.component or manifest["base"])["mass"]["parts_without_mass"]]
    if massless and (robot_mass is not None or massless[0] is base):  # cannot tell how heavy it should be
        raise ConvertError(
            f"The export gives no mass for {', '.join('the chassis' if g is base else g.name for g in massless)}. "
            "Give its parts materials in Onshape, export again and build the robot folder again."
        )
    if missing := manifest["mass"]["parts_without_mass"]:
        notes.append(f"Parts the export gives no mass for: {missing}. They weigh nothing here.")
    light = manifest["mass"]["parts_without_material"]
    if robot_mass is not None:
        if not (math.isfinite(robot_mass) and robot_mass > 0):
            raise ConvertError("The robot's mass must be more than 0 kg.")
        notes.append(_set_robot_mass(groups, robot_mass))
    elif light:
        notes.append(
            f"Parts with no material in Onshape: {light}. They weigh almost nothing here, so the robot is too light at "
            f"{sum(g.mass for g in groups):.1f} kg. Weigh the robot and pass --robot-mass."
        )

    meshes = out / "meshes" if portable else out
    meshes.mkdir(parents=True, exist_ok=True)
    root = ET.Element("mujoco", model="cad2yaps_robot")
    # boundmass and boundinertia: a tiny or massless group would make MuJoCo refuse the whole robot.
    ET.SubElement(
        root, "compiler", angle="degree", boundmass=_text([MIN_MASS]), boundinertia="1e-7", balanceinertia="true"
    )
    ET.SubElement(root, "option", integrator="implicitfast")
    asset = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", size="20 20 0.1", conaffinity="3")
    if visual:
        add_scene(root)
    elements: list[ET.Element] = []
    lowest = real_lowest = math.inf  # of the simplified shapes, and with the chassis's wheels as they are in the CAD
    measured = manifest.get("wheels")  # by cad2ascope, before it simplified them. Older folders don't have it.
    wheels: list[tuple[float, float]] = []

    for i, g in enumerate(groups):
        c = g.component
        if c is None:
            element = ET.SubElement(world, "body", name="robot")
            ET.SubElement(element, "freejoint", name="robot")
        else:
            above = 0 if c["parent_component"] is None else c["parent_component"] + 1
            local = np.linalg.inv(groups[above].T0) @ g.T0
            element = ET.SubElement(
                elements[above], "body", name=g.name, pos=_text(local[:3, 3]), quat=_text(_quat(local[:3, :3]))
            )
            _joint(element, c, notes)
            if c["signal"] in motors:  # _actuators gives the joint with the motor its rotors
                element.find("joint").set("armature", "0")
        elements.append(element)
        i6 = g.inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]
        ET.SubElement(element, "inertial", pos=_text(g.center), mass=_text([g.mass]), fullinertia=_text(i6))
        stem = "base" if c is None else f"component_{i - 1}"
        if visual:
            _visual_meshes(asset, element, folder / g.file, g.T0, meshes, stem)
        mesh = _solid(folder / g.file)
        bottom = mesh and _write_hull(mesh, g.T0, meshes / f"{stem}.stl")
        if bottom is None:
            notes.append(f"{g.name} has no solid shape, so nothing can touch it.")
            continue
        lowest = min(lowest, bottom)
        real_lowest = min(real_lowest, measured["lowest"] if measured and c is None else bottom)
        ET.SubElement(asset, "mesh", name=stem, file=str(meshes / f"{stem}.stl"), maxhullvert="64")
        geom = ET.SubElement(element, "geom", name=stem, type="mesh", mesh=stem)
        if visual:
            geom.set("group", "3")  # the viewer hides group 3 until asked
        if c is None:
            _keep_wheels_off_other_floors(asset, element, geom, mesh, bottom, meshes)
            wheels = [(x, y) for x, y in measured["positions"]] if measured else _wheels(mesh, bottom)
        else:  # touches the floor and other objects, but not other mechanisms: the hulls are too crude
            geom.set("contype", "0")
        if (CHASSIS if c is None else c["signal"]) in openings:
            solid = geom if c is not None else element.find("geom[@name='base_above_wheels']")
            above = bottom + WHEEL_HEIGHT if c is None else None
            if solid is not None:
                notes.append(
                    _open(asset, element, solid, folder / g.file, g.T0, above, CHASSIS if c is None else g.name)
                )
    # Start from the simplified shapes, which are what stands on the floor here, or they would begin inside it.
    elements[0].set("pos", _text([0, 0, FLOOR_GAP - lowest if math.isfinite(lowest) else 0]))
    origin_height = -real_lowest if math.isfinite(real_lowest) else 0.0
    if components:
        contact = ET.SubElement(root, "contact")
        for c in components:  # and not its own chassis
            ET.SubElement(contact, "exclude", body1="robot", body2=c["joint"])

    by_signal: dict[str, list[dict]] = {}
    for c in components:
        by_signal.setdefault(c["signal"], []).append(c)
    _couple(root, by_signal)
    inertias = _signal_inertias(groups, by_signal)
    signals = _actuators(root, by_signal, inertias, velocity, motors)
    if guessed := [s for s, m in motors.items() if m.rotor_inertia is None]:
        notes.append(
            f"The rotor inertia for {', '.join(guessed)} is a guess, {ROTOR_INERTIA:g} kg m^2 for each motor. It changes "
            "how fast the mechanism speeds up. If you know the real number, pass --rotor-inertia."
        )

    if portable:
        for mesh in asset.iter("mesh"):
            mesh.set("file", f"meshes/{Path(mesh.get('file')).name}")
    ET.indent(root)
    xml = ET.tostring(root, encoding="unicode") + "\n"
    if sys.platform != "emscripten":
        import mujoco

        files = {f"meshes/{p.name}": p.read_bytes() for p in meshes.glob("*.stl")} if portable else None
        mujoco.MjModel.from_xml_string(xml, files)  # raises if MuJoCo rejects it
    (out / "robot.xml").write_text(xml, encoding="utf-8", newline="\n")
    (out / "signals.json").write_text(json.dumps(signals, indent=2) + "\n", encoding="utf-8", newline="\n")
    return Result(xml, signals, float(sum(max(g.mass, MIN_MASS) for g in groups)), notes, wheels, origin_height)


def _joint(element: ET.Element, c: dict, notes: list[str]) -> None:
    kind = "slide" if c["type"] == "prismatic" else "hinge"
    unit = 1.0 if kind == "slide" else math.degrees(1.0)
    joint = ET.SubElement(element, "joint", name=c["joint"], type=kind, axis=_text(c["axis"]))
    joint.set("ref", _text([_offset(c) * unit]))
    joint.set("armature", _text([ARMATURE[kind]]))
    limits = c["limits"]
    if limits and None not in limits:
        joint.set("limited", "true")
        joint.set("range", _text([(v + _offset(c)) * unit for v in limits]))
    elif limits and limits != [None, None]:
        notes.append(f"{c['joint']} has only one limit in Onshape, so it is not limited. Set both.")


def add_scene(root: ET.Element) -> None:
    """Light, and a floor with 1 m squares, so motion is easy to see. A robot.xml that has them is left alone."""
    asset, world = root.find("asset"), root.find("worldbody")
    floor = world.find("geom[@name='floor']")
    if floor.get("material"):
        return
    look = ET.SubElement(root, "visual")
    ET.SubElement(look, "headlight", ambient="0.4 0.4 0.4", diffuse="0.5 0.5 0.5", specular="0 0 0")
    ET.SubElement(look, "global", offwidth="1920", offheight="1080")
    ET.SubElement(world, "light", pos="2 -2 5", dir="-0.4 0.4 -1", directional="true", diffuse="0.5 0.5 0.5")
    sky = {"type": "skybox", "builtin": "gradient", "rgb1": "0.75 0.83 0.92", "rgb2": "0.95 0.97 1"}
    ET.SubElement(asset, "texture", sky | {"width": "256", "height": "1536"})
    squares = {"type": "2d", "builtin": "checker", "rgb1": "0.42 0.44 0.47", "rgb2": "0.48 0.5 0.53"}
    ET.SubElement(asset, "texture", squares | {"name": "floor", "width": "256", "height": "256"})
    ET.SubElement(asset, "material", name="floor", texture="floor", texrepeat="0.5 0.5", texuniform="true")
    floor.set("material", "floor")


def _visual_meshes(asset: ET.Element, body: ET.Element, glb: Path, T0: np.ndarray, out: Path, stem: str) -> None:
    """The CAD shapes, one mesh per color, which nothing can touch and which add no mass."""
    if not glb.is_file():
        return  # _solid explains
    by_color: dict[tuple[int, ...], list[trimesh.Trimesh]] = {}
    for part in trimesh.load(glb, force="scene").dump(concatenate=False):
        if isinstance(part, trimesh.Trimesh) and len(part.faces):
            color = _color(part)
            by_color.setdefault(color, []).append(trimesh.Trimesh(part.vertices, part.faces, process=False))
    for i, (color, parts) in enumerate(by_color.items()):
        mesh = trimesh.util.concatenate(parts)
        mesh.apply_transform(np.linalg.inv(T0))
        name = f"{stem}_visual_{i}"
        mesh.export(out / f"{name}.stl")
        # shell: MuJoCo works out a volume for every mesh, and refuses a flat or open one without this
        ET.SubElement(asset, "mesh", name=name, file=str(out / f"{name}.stl"), inertia="shell")
        rgba = _text(v / 255 for v in color)
        look = {"name": name, "type": "mesh", "mesh": name, "rgba": rgba, "group": "2", "mass": "0"}
        ET.SubElement(body, "geom", look | {"contype": "0", "conaffinity": "0"})


def _color(part: trimesh.Trimesh) -> tuple[int, ...]:
    """The part's color as it is on screen (sRGB and alpha, 0 to 255), which is what MuJoCo's ``rgba`` wants.

    cad2ascope puts that color in the material's name. The base color next to it is linear light since cad2ascope
    0.10.4, and was the screen color before. A file from another program has no such name, and then the base color
    is linear light, as glTF defines it.
    """
    material = getattr(part.visual, "material", None)
    if named := re.fullmatch(r"color_([0-9a-f]{8})", getattr(material, "name", None) or ""):
        return tuple(bytes.fromhex(named[1]))
    if material is None:
        return GRAY
    base = getattr(material, "baseColorFactor", None)
    if base is None:  # glTF's default
        return WHITE
    light = np.asarray(base, dtype=float)[:3] / 255  # trimesh keeps it in 8 bits
    screen = np.where(light <= 0.0031308, light * 12.92, 1.055 * light ** (1 / 2.4) - 0.055)
    return (*(round(float(v) * 255) for v in screen), int(base[3]))


def _solid(glb: Path) -> trimesh.Trimesh | None:
    if not glb.is_file():
        raise ConvertError(f"{glb} is missing. Build the robot folder again with cad2ascope.")
    mesh = trimesh.load(glb, force="mesh")
    return mesh if isinstance(mesh, trimesh.Trimesh) and len(mesh.faces) else None


def _write_hull(mesh: trimesh.Trimesh, T0: np.ndarray, stl: Path) -> float | None:
    """Write the part's convex hull in its joint frame. Returns its lowest point in robot frame, None if not solid."""
    try:
        hull = mesh.convex_hull
    except Exception:  # scipy's QhullError: every point in one plane
        return None
    if hull.volume < 1e-9:  # 1 mm^3
        return None
    bottom = float(hull.bounds[0][2])
    hull.apply_transform(np.linalg.inv(T0))
    hull.export(stl)
    return bottom


def _wheels(mesh: trimesh.Trimesh, bottom: float) -> list[tuple[float, float]]:
    """Where the chassis stands on the floor, front to back and then left to right. Empty unless it looks like wheels.

    Only for a folder in which cad2ascope didn't measure the wheels. The simplified shapes are good to about a
    centimeter, so this can't tell a wheel's radius or a lowered middle wheel.
    """
    cut = _cut(mesh, bottom + WHEEL_HEIGHT)
    low = np.vstack([cut, mesh.vertices[mesh.vertices[:, 2] < bottom + WHEEL_HEIGHT]])
    wheels = []
    for group in trimesh.grouping.clusters(low[:, :2], WHEEL_GAP):
        p = low[group]
        most, least = p[:, :2].max(axis=0), p[:, :2].min(axis=0)
        if p[:, 2].min() < bottom + WHEEL_CLEARANCE and np.hypot(*(most - least)) > MIN_WHEEL_LENGTH:
            wheels.append(tuple(float(v) for v in (most + least) / 2))
    left = sum(y > 0 for _, y in wheels)
    return sorted(wheels, reverse=True) if len(wheels) >= 4 and 2 * left == len(wheels) else []


def _cut(mesh: trimesh.Trimesh, height: float) -> np.ndarray:
    """The points where the mesh's edges cross this height."""
    v = mesh.vertices
    low, high = v[mesh.edges[:, 0]], v[mesh.edges[:, 1]]  # every edge is listed in both directions
    crossing = (low[:, 2] < height) & (high[:, 2] > height)
    low, high = low[crossing], high[crossing]
    return low + (high - low) * ((height - low[:, 2]) / (high[:, 2] - low[:, 2]))[:, None]


def _keep_wheels_off_other_floors(
    asset: ET.Element, body: ET.Element, geom: ET.Element, mesh: trimesh.Trimesh, bottom: float, out: Path
) -> None:
    """Let the chassis stand on its wheels only on the floor in robot.xml.

    A simulator that adds its own wheels, like YAPS, needs the CAD's wheels out of the way or they drag. So the whole
    chassis touches only our floor (contact bit 2), and a copy without the wheels touches everything else.
    """
    v, cut = mesh.vertices, bottom + WHEEL_HEIGHT
    above = trimesh.Trimesh(np.vstack([v[v[:, 2] >= cut], _cut(mesh, cut)]), process=False)
    if _write_hull(above, np.eye(4), out / "base_above_wheels.stl") is None:
        return
    geom.set("contype", "2")
    geom.set("conaffinity", "0")
    name = "base_above_wheels"
    ET.SubElement(asset, "mesh", name=name, file=str(out / f"{name}.stl"), maxhullvert="64")
    copy = ET.SubElement(body, "geom", name=name, type="mesh", mesh=name)
    if geom.get("group"):
        copy.set("group", geom.get("group"))


def _open(
    asset: ET.Element, body: ET.Element, solid: ET.Element, glb: Path, T0: np.ndarray, above: float | None, label: str
) -> str:
    """Put many small shapes in the place of one solid one. Returns a note that says what was left out."""
    found = shapes(glb, above)
    if not found.soups:
        return f"{label} has only small pieces, so it stays one solid shape."
    stem, mesh = solid.get("name"), asset.find(f"mesh[@name='{solid.get('name')}']")
    at, folder = list(body).index(solid), Path(mesh.get("file")).parent
    asset.remove(mesh)
    body.remove(solid)
    Path(mesh.get("file")).unlink()
    for i, soup in enumerate(found.soups):
        name = f"{stem}_open_{i}"
        _write_hull(trimesh.Trimesh(soup.reshape(-1, 3), process=False), T0, folder / f"{name}.stl")
        ET.SubElement(asset, "mesh", name=name, file=str(folder / f"{name}.stl"), maxhullvert="64")
        body.insert(at + i, ET.Element("geom", solid.attrib | {"name": name, "mesh": name}))

    def count(n: int, thing: str) -> str:
        return f"{n} {thing}{'' if n == 1 else 's'}"

    note = f"{label} keeps its openings: {count(len(found.soups), 'shape')} from {count(found.pieces, 'piece')} of CAD."
    if found.small:
        note += f" Left out {count(found.small, 'piece')} shorter than {MIN_SIZE * 100:.0f} cm, like screws."
    if found.over:
        note += f" Also left out the {found.over} smallest others, because {MAX_SHAPES} is the limit."
    if found.full:
        note += (
            f" It reached the limit of {MAX_SHAPES} shapes, so a piece with an opening of its own may still be filled."
        )
    return note


def _couple(root: ET.Element, by_signal: dict[str, list[dict]]) -> None:
    """Joints that share a signal move together, like the stages of a cascade elevator."""
    equality = None
    for leader, *followers in by_signal.values():
        for c in followers:
            equality = ET.SubElement(root, "equality") if equality is None else equality
            # MuJoCo couples movement away from ``ref``, so different zero offsets leave a constant.
            constant = _gain(c) * (float(leader.get("zero_offset") or 0.0) - float(c.get("zero_offset") or 0.0))
            poly = [constant, _gain(c) / _gain(leader), 0, 0, 0]
            ET.SubElement(equality, "joint", joint1=c["joint"], joint2=leader["joint"], polycoef=_text(poly))


def _signal_inertias(groups: list[_Group], by_signal: dict[str, list[dict]]) -> dict[str, float]:
    """The mass (or inertia) each signal has to move, from the kinetic energy at a signal speed of 1.

    Everything is in robot frame at the pose the CAD was exported in, with the chassis held still.
    """
    out = {}
    for signal, comps in by_signal.items():
        turning = [np.zeros(3) for _ in groups]  # each group's angular velocity
        moving = [np.zeros(3) for _ in groups]  # and the velocity of its point at the robot's origin
        energy = 0.0
        for i, g in enumerate(groups):
            c = g.component
            if c is None:
                continue
            above = 0 if c["parent_component"] is None else c["parent_component"] + 1
            turning[i], moving[i] = turning[above], moving[above]
            r, at = g.T0[:3, :3], g.T0[:3, 3]
            if any(c is other for other in comps):
                speed = _gain(c) * (r @ np.array(c["axis"], dtype=float))
                if c["type"] == "prismatic":
                    moving[i] = moving[i] + speed
                else:
                    turning[i], moving[i] = turning[i] + speed, moving[i] - np.cross(speed, at)
                energy += ARMATURE["slide" if c["type"] == "prismatic" else "hinge"] * _gain(c) ** 2
            v = moving[i] + np.cross(turning[i], at + r @ g.center)
            w = r.T @ turning[i]
            energy += max(g.mass, MIN_MASS) * float(v @ v) + float(w @ g.inertia @ w)
        out[signal] = energy
    return out


def _signal_range(comps: list[dict]) -> list[float] | None:
    """The signal values that keep every joint inside its limits, None if nothing limits it."""
    lo, hi = -math.inf, math.inf
    for c in comps:
        if c["limits"] and None not in c["limits"]:
            ends = sorted(v / _gain(c) + float(c.get("zero_offset") or 0.0) for v in c["limits"])
            lo, hi = max(lo, ends[0]), min(hi, ends[1])
    if not math.isfinite(lo):
        return None
    if lo >= hi:
        raise ConvertError(
            f"The joints that share {comps[0]['signal']} have limits that do not overlap. Fix the limits."
        )
    return [lo, hi]


def _actuators(
    root: ET.Element,
    by_signal: dict[str, list[dict]],
    inertias: dict[str, float],
    velocity: set[str],
    motors: dict[str, Motor],
) -> list[dict]:
    if not by_signal:
        return []
    actuator = ET.SubElement(root, "actuator")
    signals = []
    for actuator_id, (signal, comps) in enumerate(by_signal.items()):
        leader = comps[0]
        if signal in motors:
            signals.append(_motor(root, actuator, actuator_id, signal, comps, motors[signal]))
            continue
        inertia, spin = inertias[signal], signal in velocity
        common = {"name": signal, "joint": leader["joint"], "gear": _text([1 / _gain(leader)])}
        limits = None if spin else _signal_range(comps)
        if spin:
            ET.SubElement(actuator, "velocity", common, kv=_text([inertia * RESPONSE]))
        else:  # critically damped
            gains = {"kp": _text([inertia * RESPONSE**2]), "kv": _text([2 * inertia * RESPONSE])}
            position = ET.SubElement(actuator, "position", common | gains)
            if limits:
                position.set("ctrllimited", "true")
                position.set("ctrlrange", _text(limits))
        units = "m" if leader["type"] == "prismatic" else "rad"
        signals.append(
            {
                "actuator_id": actuator_id,
                "signal": signal,
                "command": "velocity" if spin else "position",
                "units": f"{units}/s" if spin else units,
                "range": limits,
                "start": 0.0 if spin else float(leader.get("zero_offset") or 0.0),  # where the CAD was exported
                "joints": [c["joint"] for c in comps],
            }
        )
    return signals


def _motor(
    root: ET.Element, actuator: ET.Element, actuator_id: int, signal: str, comps: list[dict], motor: Motor
) -> dict:
    """A plain <motor> on the signal's first joint, with the rotors' inertia as that joint feels it.

    Without the rotors, YAPS's 1 ms steps are too long for a strong motor on a light mechanism, and it shakes.
    """
    leader = comps[0]
    ET.SubElement(actuator, "motor", name=signal, joint=leader["joint"])
    turns = motor.turns / _gain(leader)  # motor radians per meter or radian of this joint
    rotors = motor.count * (motor.rotor_inertia or ROTOR_INERTIA) * turns**2
    root.find(f".//joint[@name='{leader['joint']}'][@armature]").set("armature", _text([rotors]))
    return {
        "actuator_id": actuator_id,
        "signal": signal,
        "command": "motor",
        "units": "N" if leader["type"] == "prismatic" else "N m",
        "range": None,
        "start": 0.0,
        "joints": [c["joint"] for c in comps],
        "yaps_motor": _yaps_motor(signal, leader, motor),
    }


def _yaps_motor(signal: str, leader: dict, motor: Motor) -> str:
    """The Java that connects the motor in YAPS. Without a model it says MOTOR, for the student to fill in.

    YAPS counts in this joint's movement. If the signal moves it by only part of its own, like one stage of a cascade
    elevator, that ratio is in the last number.
    """
    model = f"DCMotor::get{motor.model}" if motor.model else "MOTOR"
    names = f"{json.dumps(signal)}, {json.dumps(leader['joint'])}, {model}, {motor.count}"
    if leader["type"] == "prismatic":
        return f"MechanismMotor.slide({names}, {motor.reduction:.9g}, Meters.of({motor.radius * _gain(leader):.9g}))"
    return f"MechanismMotor.hinge({names}, {motor.reduction / _gain(leader):.9g})"
