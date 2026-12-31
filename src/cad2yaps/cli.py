# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""``cad2yaps <robot folder> -o <out folder>``."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from cad2yaps.convert import YAPS_HAS_TANK, ConvertError, Motor, convert, drive_line
from cad2yaps.motors import MODELS, find_model


def _meters(text: str) -> float:
    """``0.0229``, ``0.0229m``, ``22.9mm`` or ``0.9in``."""
    for unit, size in (("in", 0.0254), ("mm", 0.001), ("m", 1.0)):
        if text.strip().endswith(unit):
            return float(text.strip().removesuffix(unit)) * size
    return float(text)


def _motors(specs: list[str], rotors: list[str]) -> dict[str, Motor]:
    """``elevator=2xKrakenX60,10,0.0229`` and ``elevator=6e-5``, by signal."""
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
            count, _, name = count.partition("x")
            model = find_model(name) if name else None
            motor = Motor(
                int(count), float(reduction), _meters(radius[0]) if radius else None, inertia.pop(signal, None), model
            )
        except ValueError:
            raise ConvertError(
                f"--motor {spec}: write it like elevator=2xKrakenX60,10,0.9in (motors, gear reduction, and radius of the "
                "spool, sprocket or pulley), or wrist=1xNeo,50 for something that turns."
            ) from None
        if name and not model:
            raise ConvertError(
                f"--motor {spec}: cad2yaps doesn't know the motor {name.strip()!r}. Use one of these, or only the number of "
                f"motors: {', '.join(MODELS)}."
            )
        if signal in motors:
            raise ConvertError(f"{signal} has two --motor options. Motors on one gearbox are one, with a higher count.")
        motors[signal] = motor
    if inertia:
        raise ConvertError(f"--rotor-inertia is only for a signal with --motor, and {', '.join(inertia)} has none.")
    return motors


def _drive(spec: str) -> str:
    """``swerve=KrakenX60Foc,6.75``, ``swerve=6.75``, ``tank=2xCIM,8.45`` or ``tank=2,8.45``, as the line for YAPS."""
    kind, equals, values = spec.partition("=")
    if equals:
        drive_line(kind, 1.0, per_side=1)  # which says so if YAPS doesn't have this kind
    *motor, reduction = values.split(",")
    try:
        if len(motor) > 1:
            raise ValueError
        name, turns, per_side = motor[0] if motor else "", float(reduction), None
        if kind == "tank":
            count, _, name = name.partition("x")
            per_side = int(count)
    except ValueError:
        how = "tank=2xCIM,8.45 (motors on each side," if kind == "tank" else "swerve=KrakenX60,6.75 (the drive motor,"
        raise ConvertError(f"--drive {spec}: write it like {how} and motor turns for one turn of the wheel).") from None
    if name and not find_model(name):
        raise ConvertError(
            f"--drive {spec}: cad2yaps doesn't know the motor {name.strip()!r}. Use one of these, or leave out its name: "
            f"{', '.join(MODELS)}."
        )
    return drive_line(kind, turns, find_model(name) if name else None, per_side)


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
        metavar="SIGNAL=COUNT[xMOTOR],REDUCTION[,RADIUS]",
        help="give this signal real motors for robot code in YAPS, like elevator=2xKrakenX60,10,0.9in: how many and which, "
        "the gear reduction (motor turns for one turn of the spool, arm or wheel), and for a signal in meters the radius "
        "of the spool, sprocket or pulley, in meters or with a unit (repeatable). "
        f"Motors: {', '.join(MODELS)}. For another motor, give only how many",
    )
    p.add_argument(
        "--rotor-inertia",
        action="append",
        default=[],
        metavar="SIGNAL=KG_M2",
        help="the inertia of one motor's rotor, for a signal with --motor (repeatable)",
    )
    p.add_argument(
        "--drive",
        metavar="swerve=[MOTOR,]REDUCTION",
        help="print the line that gives YAPS your swerve's drive motors, like swerve=KrakenX60,6.75: the motor of one "
        "module, and motor turns for one turn of the wheel"
        + ". For a tank drive, like tank=2xCIM,8.45: the motors on each side, and the same"
        * YAPS_HAS_TANK,
    )
    p.add_argument(
        "--openings",
        action="append",
        default=[],
        metavar="SIGNAL",
        help="keep the real openings of this signal's parts, so that a hook can go around a bar. Without it, they are one "
        "solid shape. Use chassis for the part with the wheels (repeatable)",
    )
    p.add_argument("--visual", action="store_true", help="add the colored CAD shapes, to look at in MuJoCo's viewer")
    p.add_argument("--portable", action="store_true", help="make a folder you can move or zip")
    a = p.parse_args(argv)
    try:
        motors = _motors(a.motor, a.rotor_inertia)
        drive = _drive(a.drive) if a.drive else ""
        result = convert(a.folder, a.out, a.robot_mass, a.velocity, a.visual, a.portable, motors, a.openings)
    except ConvertError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    for note in result.notes:
        print(f"Note: {note}")
    print(f"Wrote {a.out / 'robot.xml'}: {len(result.signals)} actuator(s), {result.mass_kg:.1f} kg.")
    for s in result.signals:
        print(f"  {s['actuator_id']}: {s['signal']} ({s['command']}, {s['units']})")
    if lines := [s["yaps_motor"] for s in result.signals if "yaps_motor" in s]:
        change = any(" MOTOR, " in line for line in lines)
        print(
            f"Motors: for YAPS, copy this{' and change MOTOR to yours, such as DCMotor::getKrakenX60' if change else ''}"
        )
        for line in lines:
            print(f"  {line}")
    if drive:
        change = " and change MOTOR to yours, such as DCMotor.getKrakenX60(1)" if "(MOTOR)" in drive else ""
        tank = a.drive.startswith("tank")
        print(f"Drivetrain: in YAPS, add this to your {'TankRobotSimConfig' if tank else 'RobotSimConfig'}{change}")
        print(f"  {drive}")
        if tank:
            print("  TankRobotSimConfig is for a tank drive. Use it in place of RobotSimConfig.")
        else:
            print("  YAPS doesn't simulate the turning motors. It turns the wheels to their angles at once.")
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
