# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""``cad2yaps <robot folder> -o <out folder>``."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from cad2yaps.convert import ConvertError, Motor, convert


def _meters(text: str) -> float:
    """``0.0229``, ``0.0229m``, ``22.9mm`` or ``0.9in``."""
    for unit, size in (("in", 0.0254), ("mm", 0.001), ("m", 1.0)):
        if text.strip().endswith(unit):
            return float(text.strip().removesuffix(unit)) * size
    return float(text)


def _motors(specs: list[str], rotors: list[str]) -> dict[str, Motor]:
    """``elevator=2,10,0.0229`` and ``elevator=6e-5``, by signal."""
    inertia, motors = {}, {}
    for spec in rotors:
        signal, _, value = spec.rpartition("=")
        try:
            inertia[signal] = float(value)
        except ValueError:
            raise ConvertError(f"--rotor-inertia {spec}: write it like elevator=6e-5, in kg m^2.") from None
    for spec in specs:
        signal, _, values = spec.rpartition("=")
        try:
            count, reduction, *radius = values.split(",")
            if not signal or len(radius) > 1:
                raise ValueError
            motor = Motor(
                int(count), float(reduction), _meters(radius[0]) if radius else None, inertia.pop(signal, None)
            )
        except ValueError:
            raise ConvertError(
                f"--motor {spec}: write it like elevator=2,10,0.9in (motors, motor turns per turn of the drum, drum "
                "radius), or wrist=1,50 for something that turns."
            ) from None
        if signal in motors:
            raise ConvertError(f"{signal} has two --motor options. Motors on one gearbox are one, with a higher count.")
        motors[signal] = motor
    if inertia:
        raise ConvertError(f"--rotor-inertia is only for a signal with --motor, and {', '.join(inertia)} has none.")
    return motors


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="cad2yaps", description="Turn a cad2ascope robot folder into a MuJoCo robot.")
    p.add_argument("folder", type=Path, help="the Robot_... folder cad2ascope made")
    p.add_argument(
        "-o", "--out", type=Path, required=True, help="where to write robot.xml, signals.json and the meshes"
    )
    p.add_argument("--robot-mass", type=float, metavar="KG", help="the robot's real mass, if the CAD's total is wrong")
    p.add_argument(
        "--velocity", action="append", default=[], metavar="SIGNAL", help="a signal that spins at a speed (repeatable)"
    )
    p.add_argument(
        "--motor",
        action="append",
        default=[],
        metavar="SIGNAL=COUNT,REDUCTION[,RADIUS]",
        help="give this signal real motors for robot code in YAPS: how many, motor turns per turn of the drum or arm, "
        "and for a signal in meters the drum's radius, in meters or like 0.9in (repeatable)",
    )
    p.add_argument(
        "--rotor-inertia",
        action="append",
        default=[],
        metavar="SIGNAL=KG_M2",
        help="the inertia of one motor's rotor, for a signal with --motor (repeatable)",
    )
    p.add_argument("--visual", action="store_true", help="add the colored CAD shapes, to look at in MuJoCo's viewer")
    p.add_argument("--portable", action="store_true", help="make a folder you can move or zip")
    a = p.parse_args(argv)
    try:
        motors = _motors(a.motor, a.rotor_inertia)
        result = convert(a.folder, a.out, a.robot_mass, a.velocity, a.visual, a.portable, motors)
    except ConvertError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    for note in result.notes:
        print(f"Note: {note}")
    print(f"Wrote {a.out / 'robot.xml'}: {len(result.signals)} actuator(s), {result.mass_kg:.1f} kg.")
    for s in result.signals:
        print(f"  {s['actuator_id']}: {s['signal']} ({s['command']}, {s['units']})")
    if lines := [s["yaps_motor"] for s in result.signals if "yaps_motor" in s]:
        print("Motors: for YAPS, copy this and change MOTOR to yours, such as DCMotor::getKrakenX60Foc")
        for line in lines:
            print(f"  {line}")
    if result.wheels:
        wide = sum(abs(y) for _, y in result.wheels) / len(result.wheels) * 2
        long = max(x for x, _ in result.wheels) - min(x for x, _ in result.wheels)
        print(
            f"Wheels: {len(result.wheels)}, about {wide:.2f} m apart left to right and {long:.2f} m from front to back."
        )
        print(f"  In YAPS: .withTrackWidth(Meters.of({wide:.2f}))")
        if abs(wide - long) > 0.02:
            print("  YAPS puts its wheels in a square, so front to back won't match your robot.")
        if len(result.wheels) > 4:
            print("  More than four wheels is usually a tank drive. To drive it here: cad2yaps-drive --tank")
    if result.yaps_height:
        print(f"Height: YAPS doesn't read it from robot.xml. After RobotModel.fromMjcf(...), add {result.yaps_height}")
        print("  It is measured from the wheels in your CAD, so it is wrong if you left them out.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
