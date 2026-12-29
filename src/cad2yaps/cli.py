# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""``cad2yaps <robot folder> -o <out folder>``."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from cad2yaps.convert import ConvertError, convert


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
    p.add_argument("--visual", action="store_true", help="add the colored CAD shapes, to look at in MuJoCo's viewer")
    p.add_argument("--portable", action="store_true", help="make a folder you can move or zip")
    a = p.parse_args(argv)
    try:
        result = convert(a.folder, a.out, a.robot_mass, a.velocity, a.visual, a.portable)
    except ConvertError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    for note in result.notes:
        print(f"Note: {note}")
    print(f"Wrote {a.out / 'robot.xml'}: {len(result.signals)} actuator(s), {result.mass_kg:.1f} kg.")
    for s in result.signals:
        print(f"  {s['actuator_id']}: {s['signal']} ({s['command']}, {s['units']})")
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
        print("  It is measured from the robot's lowest part, so it is wrong if you left the wheels out of the CAD.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
