# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""Drive a converted robot in MuJoCo: the physics and control, with no window, gamepad or viewer.

The drivetrain is an ideal swerve: a force and a turning torque that chase the speed the driver asks for. The force
acts at floor level under the robot's center of mass, as tires would, so hard driving with the arm up can tip it.

A tank drive is just as ideal, but it only goes the way the robot points, and its tires resist sliding sideways.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from cad2yaps.convert import ConvertError, add_scene

DRIVE_SPEED = 4.0  # m/s at full stick, like cad2ascope's drive
TURN_SPEED = 2 * math.pi  # rad/s at full stick
MAX_ACCELERATION = 6.0  # m/s^2, below what good tires can grip
TURN_ARM = 0.35  # m, about how far the wheels sit from the middle; limits the turning torque
CATCH_UP = 0.1  # s, how quickly the drivetrain closes the gap to the speed asked for
SPEED_RANGES = ((1.0, "Full"), (0.5, "1/2"), (0.25, "1/4"), (0.125, "1/8"))
DEADBAND = 0.10  # stick and trigger values smaller than this count as zero; WPILib 2027's default for sticks
FULL_TRAVEL = 2.0  # s for a mechanism to cross its range at full trigger
UNLIMITED_RATE = {"rad": math.pi, "m": 0.3}  # per second, for a position signal with no range
SPIN = {"rad/s": 60.0, "m/s": 2.0}  # a roller's speed at full trigger
UPRIGHT = 0.7  # cosine of the lean past which the wheels no longer push


@dataclass
class Inputs:
    """What the driver is doing. The sticks and triggers are -1 to 1; the rest are true once per press."""

    forward: float = 0.0  # + is away from the camera, or the way the robot points for a tank drive
    left: float = 0.0  # a tank drive ignores it
    turn: float = 0.0  # + is counterclockwise seen from above
    mechanism: float = 0.0  # + is up
    next_mechanism: bool = False
    previous_mechanism: bool = False
    select: int | None = None  # from 0
    reset_mechanisms: bool = False
    reset_robot: bool = False
    slower: bool = False
    faster: bool = False


def deadband(value: float) -> float:
    size = min(abs(value), 1.0)
    return 0.0 if size < DEADBAND else math.copysign((size - DEADBAND) / (1 - DEADBAND), value)


def _follow_with_light(root: ET.Element) -> None:
    """Move the light along with the robot. MuJoCo draws shadows only near the light, so a robot that drives away from a
    light that stands still loses its shadow.

    Light height and shadow area go together. If the area is too small for the height, the floor is speckled on Linux. A
    bigger area makes the shadow patchy, and a raised elevator above the light has no shadow.
    """
    world, look = root.find("worldbody"), root.find("visual")
    light = world.find("light")
    if light is None or look is None:
        return  # not the scene from add_scene
    world.remove(light)
    light.set("pos", "0.8 -0.8 2")
    light.set("mode", "track")  # keeps its direction when the robot turns
    world.find("body[@name='robot']").append(light)
    ET.SubElement(look, "map", shadowclip="2.5")


def _load(folder: Path) -> mujoco.MjModel:
    """robot.xml with a light and a checkered floor, which it only has itself when converted with --visual."""
    root = ET.fromstring((folder / "robot.xml").read_text(encoding="utf-8"))
    root.find("compiler").set("meshdir", str(folder.resolve()))  # for --portable, which names meshes from here
    add_scene(root)
    _follow_with_light(root)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Driver:
    def __init__(self, folder: Path, tank: bool = False):
        folder = Path(folder)
        self.tank = tank
        try:
            self.signals = json.loads((folder / "signals.json").read_text(encoding="utf-8"))
            self.model = _load(folder)
        except (OSError, ValueError, ET.ParseError) as e:
            raise ConvertError(
                f"cad2yaps can't open the robot in {folder}. Pass the folder it was converted into, and convert the "
                f"robot again if that folder was moved. ({e})"
            ) from None
        if motors := [s["signal"] for s in self.signals if s["command"] == "motor"]:
            raise ConvertError(
                f"This robot has motors that only robot code in YAPS can run: {', '.join(motors)}. To drive it here, "
                "convert it into another folder without --motor."
            )
        self.data = mujoco.MjData(self.model)
        self.robot = self.model.body("robot").id
        # The model's only bodies are the robot's. The wheels do the pushing, so its hulls slide freely.
        mine = self.model.geom_bodyid > 0
        self.model.geom_friction[mine] = [0.001, 0.0001, 0.00001]
        self.model.geom_priority[mine] = 1
        self.mass = float(self.model.body_mass.sum())

        # One pick per mechanism, but every roller together: nobody wants to start eight rollers one at a time.
        rollers = [s for s in self.signals if s["command"] == "velocity"]
        self.picks = [(s["signal"], [s]) for s in self.signals if s["command"] == "position"]
        if rollers:
            self.picks.append((rollers[0]["signal"] if len(rollers) == 1 else f"{len(rollers)} rollers", rollers))
        self.selected = 0
        self.speed_range = 0
        self.homing: set[int] = set()
        self.data.ctrl[:] = [s["start"] for s in self.signals]
        self.start = self.data.qpos[:7].copy()
        mujoco.mj_forward(self.model, self.data)

    def press(self, inp: Inputs) -> None:
        """Act on the buttons. Call once for each new input, not once per physics step."""
        self.speed_range += bool(inp.slower) - bool(inp.faster)
        self.speed_range = min(max(self.speed_range, 0), len(SPEED_RANGES) - 1)
        if self.picks:
            before = self.selected
            self.selected = (self.selected + bool(inp.next_mechanism) - bool(inp.previous_mechanism)) % len(self.picks)
            if inp.select is not None and 0 <= inp.select < len(self.picks):
                self.selected = inp.select
            if self.selected != before:
                self._stop_rollers()
        if inp.reset_mechanisms:
            self.homing = {s["actuator_id"] for s in self.signals if s["command"] == "position"}
            self._stop_rollers()
        if inp.reset_robot:
            self.data.qpos[:7] = self.start
            self.data.qvel[:6] = 0

    def _stop_rollers(self) -> None:
        for s in self.signals:
            if s["command"] == "velocity":
                self.data.ctrl[s["actuator_id"]] = 0

    def step(self, inp: Inputs, camera_azimuth: float = 0.0) -> None:
        """One physics step. ``camera_azimuth`` is the viewer's, in degrees: pushing the stick drives away from it."""
        self._move_mechanisms(inp, self.model.opt.timestep)
        self._push(inp, math.radians(camera_azimuth))
        mujoco.mj_step(self.model, self.data)

    def _move_mechanisms(self, inp: Inputs, dt: float) -> None:
        move = deadband(inp.mechanism)
        picked = self.picks[self.selected][1] if self.picks else []
        for s in self.signals:
            i, held = s["actuator_id"], s in picked
            if s["command"] == "velocity":
                if held:
                    self.data.ctrl[i] = move * SPIN[s["units"]]
                continue
            span = s["range"]
            rate = (span[1] - span[0]) / FULL_TRAVEL if span else UNLIMITED_RATE[s["units"]]
            value = float(self.data.ctrl[i])
            if held and move:
                self.homing.discard(i)
                value += move * rate * dt
            elif i in self.homing:  # move there, don't jump: a jump would throw the robot over
                gap = s["start"] - value
                value += math.copysign(min(abs(gap), rate * dt), gap)
                if value == s["start"]:
                    self.homing.discard(i)
            self.data.ctrl[i] = min(max(value, span[0]), span[1]) if span else value

    def _push(self, inp: Inputs, azimuth: float) -> None:
        d, m = self.data, self.model
        d.xfrc_applied[self.robot] = 0
        if d.xmat[self.robot][8] < UPRIGHT or not d.ncon:
            return  # tipped over or in the air, so the wheels have nothing to push on
        scale = SPEED_RANGES[self.speed_range][0]
        left = 0.0 if self.tank else inp.left
        stick = math.hypot(inp.forward, left)
        k = deadband(stick) / stick * DRIVE_SPEED * scale if stick else 0.0
        angle = self._heading() if self.tank else azimuth
        c, s = math.cos(angle), math.sin(angle)
        # A tank drive asks for no sideways speed, so the same push that drives it also stops a slide.
        want = k * np.array([c * inp.forward - s * left, s * inp.forward + c * left])
        push = self.mass * (want - d.qvel[:2]) / CATCH_UP
        size, most = float(np.hypot(*push)), self.mass * MAX_ACCELERATION
        push *= min(1.0, most / size) if size else 0.0

        com = d.subtree_com[self.robot]
        away = d.xipos[1:, :2] - com[:2]
        turning = d.ximat[1:].reshape(-1, 3, 3)[:, 2, :] ** 2 * m.body_inertia[1:]
        inertia = float((m.body_mass[1:] * (away**2).sum(1)).sum() + turning.sum())
        spin = self._spin()
        torque = inertia * (deadband(inp.turn) * TURN_SPEED * scale - spin) / CATCH_UP
        torque = min(max(torque, -most * TURN_ARM), most * TURN_ARM)

        force = np.array([push[0], push[1], 0.0])
        at_floor = np.array([com[0], com[1], 0.0]) - d.xipos[self.robot]  # MuJoCo applies it at the body's center
        d.xfrc_applied[self.robot] = [*force, *(np.cross(at_floor, force) + [0, 0, torque])]

    def _spin(self) -> float:
        """How fast the robot turns about the vertical, in rad/s, counterclockwise seen from above."""
        return float(self.data.xmat[self.robot].reshape(3, 3)[2] @ self.data.qvel[3:6])

    def _heading(self) -> float:
        """The way the robot's front points, in radians, counterclockwise seen from above."""
        ahead = self.data.xmat[self.robot].reshape(3, 3)[:, 0]
        return math.atan2(ahead[1], ahead[0])

    def status(self) -> dict:
        d = self.data
        out = {
            "speed_range": SPEED_RANGES[self.speed_range][1],
            "speed": float(np.hypot(*d.qvel[:2])),
            "heading_deg": math.degrees(self._heading()),
            "turning_deg": math.degrees(self._spin()),
            "tipped": bool(d.xmat[self.robot][8] < UPRIGHT),
            "mechanism": None,
        }
        if self.picks:
            name, signals = self.picks[self.selected]
            s = signals[0]
            now = d.actuator_velocity if s["command"] == "velocity" else d.actuator_length
            out["mechanism"] = {
                "number": self.selected + 1,
                "count": len(self.picks),
                "name": name,
                "value": float(now[s["actuator_id"]]),
                "units": s["units"],
            }
        return out
