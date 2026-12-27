# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""The MuJoCo viewer half of cad2yaps-drive, in a process of its own.

macOS lets only a program's main thread own windows, and both MuJoCo's viewer and pygame want it. So drive_window runs
pygame and starts this one, under MuJoCo's ``mjpython`` on a Mac. Inputs arrive on stdin and the status leaves on
stdout, one JSON object per line. Either side closing its end stops the other.
"""

from __future__ import annotations

import json
import sys
import threading
import time
from dataclasses import fields
from pathlib import Path

import mujoco
import mujoco.viewer

from cad2yaps.convert import ConvertError
from cad2yaps.drive import Driver, Inputs

FRAME = 1 / 60  # s
PRESSES = [f.name for f in fields(Inputs) if f.type == "bool"]


class Inbox:
    """The newest stick positions, plus every press since the last look, read from stdin on a thread."""

    def __init__(self, stream):
        self.lock, self.latest, self.closed = threading.Lock(), Inputs(), False
        threading.Thread(target=self._read, args=(stream,), daemon=True).start()

    def _read(self, stream) -> None:
        for line in stream:
            new = Inputs(**json.loads(line))
            with self.lock:
                for name in PRESSES:
                    setattr(new, name, getattr(new, name) or getattr(self.latest, name))
                if new.select is None:
                    new.select = self.latest.select
                self.latest = new
        self.closed = True

    def take(self) -> Inputs:
        with self.lock:
            out = self.latest
            self.latest = Inputs(out.forward, out.left, out.turn, out.mechanism)
            return out


def main() -> int:
    try:
        driver = Driver(Path(sys.argv[1]), tank="--tank" in sys.argv[2:])
    except ConvertError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    inbox = Inbox(sys.stdin)
    with mujoco.viewer.launch_passive(driver.model, driver.data, show_left_ui=False, show_right_ui=False) as viewer:
        with viewer.lock():
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            viewer.cam.trackbodyid = driver.robot
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 4.0, 0.0, -25.0
        last, owed, frames = time.perf_counter(), 0.0, 0
        while viewer.is_running() and not inbox.closed:
            now = time.perf_counter()
            owed += min(now - last, 0.1)  # after a stall, carry on from here instead of racing to catch up
            last = now
            inputs = inbox.take()
            with viewer.lock():
                driver.press(inputs)
                while owed >= driver.model.opt.timestep:
                    driver.step(inputs, viewer.cam.azimuth)
                    owed -= driver.model.opt.timestep
            viewer.sync()
            frames += 1
            if frames % 6 == 0:
                try:
                    print(json.dumps(driver.status()), flush=True)
                except BrokenPipeError:
                    break
            time.sleep(max(0.0, FRAME - (time.perf_counter() - now)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
