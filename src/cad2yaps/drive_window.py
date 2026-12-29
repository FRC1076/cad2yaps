# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""``cad2yaps-drive <robot>``: the control window, which reads the gamepad and keyboard. Needs the ``drive`` extra."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import threading
import zipfile
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import asdict
from pathlib import Path

from cad2yaps.convert import ConvertError
from cad2yaps.drive import Inputs

# Before pygame starts: keep reading the gamepad while the viewer's window is in front.
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

BUTTON_TURN = 0.5  # how hard X, Y and the keys turn, as a share of full stick, which is a whole turn a second

CONTROLS = (
    ("Drive away from camera", "Left stick", "W A S D"),
    ("Turn left or right", "Right stick or X / Y", "Q E or Left / Right"),
    ("Pick a mechanism", "Bumpers", "1 to 9"),
    ("Move it, or spin rollers", "Triggers", "Down / Up"),
    ("Reset the mechanisms", "A", "Z"),
    ("Reset the robot, upright", "B", "R"),
    ("Slower or faster", "D-pad left / right", "- and ="),
)
TANK_DRIVING = ("Drive the way it points", "Left stick", "W S")

SIZE = (480, 420)  # of the control window. Narrow, because the robot is in the middle of the screen, behind it
FONT = 20
COLUMNS = (16, 198, 338)


@contextmanager
def robot_folder(path: Path) -> Iterator[Path]:
    """The folder with robot.xml in it. ``path`` is that folder, one around it, or the zip from the web page."""
    path = path.expanduser()  # Windows shells pass ~ on as it is
    if not path.exists():
        raise ConvertError(f"There is no {path}. Check the name, and which folder the file is in.")
    with tempfile.TemporaryDirectory(prefix="cad2yaps-drive-") as unzipped:
        folder = path
        if path.is_file():
            try:
                with zipfile.ZipFile(path) as z:
                    z.extractall(unzipped)
            except (zipfile.BadZipFile, NotImplementedError, RuntimeError):
                raise ConvertError(f"{path} is not a zip that cad2yaps can read. Download it again.") from None
            folder = Path(unzipped)
        # The web page's zip holds one folder, and unzipping can put another one around it.
        for pattern in ("robot.xml", "*/robot.xml", "*/*/robot.xml"):
            robots = sorted(x.parent for x in folder.glob(pattern))
            if robots:
                break
        if not robots:
            raise ConvertError(
                f"{path} has no robot.xml. Convert the robot with cad2yaps first, on the web page or with the command."
            )
        if len(robots) > 1:
            names = ", ".join(str(r.relative_to(folder)) for r in robots)
            raise ConvertError(f"{path} has more than one robot: {names}. Pass the folder of the one to drive.")
        yield robots[0]


def viewer_command(folder: Path, tank: bool = False) -> list[str]:
    python = Path(sys.executable)
    if sys.platform == "darwin":
        python = python.with_name("mjpython")  # installed with mujoco; its viewer needs it on a Mac
    return [str(python), "-m", "cad2yaps.drive_viewer", str(folder), *(["--tank"] if tank else [])]


class Gamepad:
    """The first gamepad SDL knows, in Xbox layout, found again when one is plugged in or wakes up."""

    def __init__(self):
        from pygame._sdl2 import controller

        self.sdl, self.pad, self.held, self.silent = controller, None, set(), False
        controller.init()
        self.find()

    def find(self) -> None:
        known = [i for i in range(self.sdl.get_count()) if self.sdl.is_controller(i)]
        self.pad = self.sdl.Controller(known[0]) if known else None
        self.held = set()

    @property
    def name(self) -> str | None:
        return self.pad.name if self.pad else None

    def read(self, inp: Inputs) -> None:
        import pygame as pg

        self.silent = False
        if self.pad and not self.pad.attached():
            self.find()
        if not self.pad:
            return

        def axis(which: int) -> float:
            return max(-1.0, self.pad.get_axis(which) / 32767)

        sticks = (
            pg.CONTROLLER_AXIS_LEFTX,
            pg.CONTROLLER_AXIS_LEFTY,
            pg.CONTROLLER_AXIS_RIGHTX,
            pg.CONTROLLER_AXIS_RIGHTY,
        )
        left_x, left_y, right_x, right_y = (axis(a) for a in sticks)
        # Until a gamepad's first report, Linux has every axis at 0. For an Xbox controller over Bluetooth that is one end
        # of the stick, not the middle, and the robot would drive off. A round stick can't be at both ends like this.
        self.silent = left_x == left_y == right_x == right_y == -1.0
        if not self.silent:
            inp.forward -= left_y  # up is negative
            inp.left -= left_x
            inp.turn -= right_x
        inp.mechanism += axis(pg.CONTROLLER_AXIS_TRIGGERRIGHT) - axis(pg.CONTROLLER_AXIS_TRIGGERLEFT)
        inp.turn += BUTTON_TURN * self.pad.get_button(pg.CONTROLLER_BUTTON_X)
        inp.turn -= BUTTON_TURN * self.pad.get_button(pg.CONTROLLER_BUTTON_Y)
        buttons = {
            "next_mechanism": pg.CONTROLLER_BUTTON_RIGHTSHOULDER,
            "previous_mechanism": pg.CONTROLLER_BUTTON_LEFTSHOULDER,
            "reset_mechanisms": pg.CONTROLLER_BUTTON_A,
            "reset_robot": pg.CONTROLLER_BUTTON_B,
            "slower": pg.CONTROLLER_BUTTON_DPAD_LEFT,
            "faster": pg.CONTROLLER_BUTTON_DPAD_RIGHT,
        }
        down = {name for name, b in buttons.items() if self.pad.get_button(b)}
        for name in down - self.held:
            setattr(inp, name, True)
        self.held = down


def corner(screen: tuple[int, int], size: tuple[int, int] = SIZE) -> tuple[int, int]:
    """Where the control window goes: the bottom right of the screen, clear of a taskbar and of the robot in the middle."""
    return max(0, screen[0] - size[0] - 20), max(40, screen[1] - size[1] - 80)


def read_keyboard(inp: Inputs, pressed: list[int]) -> None:
    import pygame as pg

    k = pg.key.get_pressed()
    inp.forward += k[pg.K_w] - k[pg.K_s]
    inp.left += k[pg.K_a] - k[pg.K_d]
    inp.turn += BUTTON_TURN * ((k[pg.K_q] or k[pg.K_LEFT]) - (k[pg.K_e] or k[pg.K_RIGHT]))
    inp.mechanism += k[pg.K_UP] - k[pg.K_DOWN]
    once = {pg.K_z: "reset_mechanisms", pg.K_r: "reset_robot", pg.K_MINUS: "slower", pg.K_EQUALS: "faster"}
    for key in pressed:
        if key in once:
            setattr(inp, once[key], True)
        elif pg.K_1 <= key <= pg.K_9:
            inp.select = key - pg.K_1


def draw(
    screen,
    font,
    status: dict | None,
    pad: str | None,
    tank: bool = False,
    focused: bool = False,
    silent: bool = False,
) -> None:
    screen.fill((28, 30, 36))
    white, dim, good, warn = (232, 232, 236), (150, 153, 162), (120, 210, 130), (240, 190, 90)

    def put(x: int, y: int, text: str, color=white) -> None:
        screen.blit(font.render(text, True, color), (x, y))

    left, middle, _ = COLUMNS
    if silent:
        put(left, 14, "Gamepad: nothing from it yet. Press a button, or reconnect it.", warn)
    elif pad:
        put(left, 14, f"Gamepad: {pad}", good)
    elif focused:
        put(left, 14, "No gamepad found. Connect one, or use the keyboard.", good)
    else:
        put(left, 14, "No gamepad found. To use the keyboard, click this window.", warn)
    if status is None:
        put(left, 42, "Opening the MuJoCo viewer...", dim)
    else:
        # "+ 0" after rounding, so a robot at rest never shows -0
        heading, turning = (round(status[k]) + 0 for k in ("heading_deg", "turning_deg"))
        put(left, 42, f"Speed: {status['speed']:.1f} m/s")
        put(middle, 42, f"Speed range: {status['speed_range']}")
        put(left, 66, f"Heading: {heading}°")
        put(middle, 66, f"Turning: {turning}°/s")
        m = status["mechanism"]
        if m:
            put(left, 90, f"Mechanism {m['number']} of {m['count']}: {m['name']} = {m['value']:.2f} {m['units']}")
        if status["tipped"]:
            put(left, 118, "The robot tipped over. Press B, or R on the keyboard.", warn)
    controls = (TANK_DRIVING, *CONTROLS[1:]) if tank else CONTROLS
    for row, texts in enumerate((("", "Gamepad", "Keyboard"), *controls)):
        for x, text in zip(COLUMNS, texts, strict=True):
            put(x, 154 + 27 * row, text, dim if row == 0 or x == left else white)
    put(left, 386, "Close this window or press Esc to stop.", dim)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="cad2yaps-drive", description="Drive a converted robot in MuJoCo's viewer.")
    p.add_argument("robot", type=Path, help="the zip from the cad2yaps web page, or the folder with robot.xml in it")
    p.add_argument("--tank", action="store_true", help="drive like a tank drive, such as the Kitbot, and not a swerve")
    a = p.parse_args(argv)
    try:
        with robot_folder(a.robot) as folder:
            return drive(folder, a.tank)
    except ConvertError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1


def drive(folder: Path, tank: bool) -> int:
    try:
        import pygame as pg
    except ImportError:
        print("Error: driving needs the drive extra. Run: uv run --extra drive cad2yaps-drive <robot>", file=sys.stderr)
        return 1

    viewer = subprocess.Popen(
        viewer_command(folder.resolve(), tank),
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    status: list[dict | None] = [None]

    def listen() -> None:
        for line in viewer.stdout:
            status[0] = json.loads(line)

    threading.Thread(target=listen, daemon=True).start()
    try:
        pg.init()
        # The viewer opens later and is bigger, so without always_on_top it hides this window and its list of controls.
        window = pg.Window("cad2yaps drive", SIZE, corner(pg.display.get_desktop_sizes()[0]), always_on_top=True)
        screen, focused = window.get_surface(), False
        font, clock, pad = pg.font.Font(None, FONT), pg.time.Clock(), Gamepad()
        while viewer.poll() is None:
            events = pg.event.get()
            if any(e.type == pg.QUIT or (e.type == pg.KEYDOWN and e.key == pg.K_ESCAPE) for e in events):
                break
            if any(e.type in (pg.JOYDEVICEADDED, pg.JOYDEVICEREMOVED) for e in events):
                pad.find()
            if status[0] and not focused:  # the viewer just opened and took the keyboard; take it back
                window.focus()
                focused = True
            inp = Inputs()
            pad.read(inp)
            read_keyboard(inp, [e.key for e in events if e.type == pg.KEYDOWN])
            for name in ("forward", "left", "turn", "mechanism"):
                setattr(inp, name, max(-1.0, min(1.0, getattr(inp, name))))
            try:
                viewer.stdin.write(json.dumps(asdict(inp)) + "\n")
                viewer.stdin.flush()
            except OSError:
                break  # the viewer was closed
            draw(screen, font, status[0], pad.name, tank, window.focused, pad.silent)
            window.flip()
            clock.tick(60)
    except KeyboardInterrupt:
        pass
    finally:
        pg.quit()
        try:
            viewer.stdin.close()  # tells the viewer to finish
        except OSError:
            pass
        try:
            code = viewer.wait(timeout=5)
        except subprocess.TimeoutExpired:
            viewer.kill()
            code = 0
    return 1 if code else 0


if __name__ == "__main__":
    sys.exit(main())
