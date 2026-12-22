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
    p.add_argument("--portable", action="store_true", help="make a folder you can move or zip (not for YAPS)")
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
