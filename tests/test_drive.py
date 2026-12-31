# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""Driving, with made-up input and no window."""

from __future__ import annotations

import io
import json
import math
import shutil
from collections import defaultdict
from pathlib import Path

import mujoco
import numpy as np
import pytest
from test_convert import COUPLED, edited

from cad2yaps.convert import ConvertError, Motor, convert
from cad2yaps.drive import DRIVE_SPEED, MAX_ACCELERATION, TURN_SPEED, Driver, Inputs, deadband
from cad2yaps.drive_viewer import Inbox
from cad2yaps.drive_window import FONT, SIZE, Gamepad, corner, draw, main, read_keyboard, robot_folder


@pytest.fixture
def driver(tmp_path):
    convert(COUPLED, tmp_path, robot_mass=50)
    d = Driver(tmp_path)
    hold(d, 0.5)
    return d


def hold(d, seconds, azimuth=0.0, **inputs):
    inp = Inputs(**inputs)
    for _ in range(round(seconds / d.model.opt.timestep)):
        d.step(inp, azimuth)


@pytest.mark.parametrize(
    ("azimuth", "stick", "way"),
    [(0, {"forward": 1}, (1, 0)), (0, {"left": 1}, (0, 1)), (90, {"forward": 1}, (0, 1)), (90, {"left": 1}, (-1, 0))],
)
def test_the_stick_drives_away_from_the_camera(driver, azimuth, stick, way):
    hold(driver, 2, azimuth, **stick)
    np.testing.assert_allclose(driver.data.qvel[:2], np.array(way) * DRIVE_SPEED, atol=0.1)
    hold(driver, 2, azimuth)
    np.testing.assert_allclose(driver.data.qvel[:2], 0, atol=0.02)
    assert driver.data.xmat[driver.robot][8] > 0.99


def test_a_resting_stick_does_not_move_the_robot():
    assert deadband(0.09) == deadband(-0.09) == 0.0 < deadband(0.11)  # WPILib 2027 ignores a stick's first 10% too


def test_diagonals_are_no_faster(driver):
    hold(driver, 2, forward=1, left=1)
    assert np.hypot(*driver.data.qvel[:2]) == pytest.approx(DRIVE_SPEED, abs=0.1)


def test_acceleration_is_limited(driver):
    hold(driver, 0.25, forward=1)
    assert driver.data.qvel[0] == pytest.approx(MAX_ACCELERATION * 0.25, rel=0.1)


def test_turning_is_counterclockwise_and_stays_put(driver):
    before = driver.data.subtree_com[driver.robot][:2].copy()
    hold(driver, 1.5, turn=1)
    assert driver.data.qvel[5] == pytest.approx(TURN_SPEED, rel=0.05)
    assert np.hypot(*(driver.data.subtree_com[driver.robot][:2] - before)) < 0.3


@pytest.fixture
def tank(tmp_path):
    convert(COUPLED, tmp_path, robot_mass=50)
    d = Driver(tmp_path, tank=True)
    hold(d, 0.5)
    return d


def test_a_tank_drives_the_way_it_points_whatever_the_camera_does(tank):
    hold(tank, 0.12, turn=1)
    hold(tank, 1)
    heading = math.radians(tank.status()["heading_deg"])
    assert 0.3 < heading < 1.5
    hold(tank, 2, azimuth=90, forward=1)
    way = DRIVE_SPEED * np.array([math.cos(heading), math.sin(heading)])
    np.testing.assert_allclose(tank.data.qvel[:2], way, atol=0.15)


def test_a_tank_does_not_move_sideways(tank):
    hold(tank, 1, left=1)
    np.testing.assert_allclose(tank.data.qvel[:2], 0, atol=0.02)


def test_a_tank_stops_sliding_sideways_as_fast_as_its_tires_allow(tank):
    tank.data.qvel[1] = 2.0
    hold(tank, 0.1)
    assert tank.data.qvel[1] == pytest.approx(2.0 - MAX_ACCELERATION * 0.1, rel=0.1)
    hold(tank, 1)
    assert tank.data.qvel[1] == pytest.approx(0, abs=0.02)


def test_the_status_shows_the_turn(driver):
    hold(driver, 0.25, turn=1)
    status = driver.status()
    assert 0 < status["heading_deg"] < 90
    assert status["turning_deg"] == pytest.approx(math.degrees(driver.data.qvel[5]), rel=0.01)


class Pad:
    """An SDL controller with these buttons held and axes moved."""

    def __init__(self, buttons=(), axes=None):
        self.buttons, self.axes, self.name = buttons, axes or {}, "test"

    def attached(self):
        return True

    def get_button(self, b):
        return b in self.buttons

    def get_axis(self, a):
        return self.axes.get(a, 0)


def test_gamepad_turns_with_the_stick_or_the_buttons():
    pg = pytest.importorskip("pygame")

    def turn(**held):
        pad, inp = object.__new__(Gamepad), Inputs()
        pad.pad, pad.held = Pad(**held), set()
        pad.read(inp)
        assert inp == Inputs(turn=inp.turn)  # nothing else happens
        return inp.turn

    assert turn(axes={pg.CONTROLLER_AXIS_RIGHTX: -32767}) == 1  # left is counterclockwise
    assert turn(axes={pg.CONTROLLER_AXIS_RIGHTX: 32767}) == -1
    assert turn(buttons=[pg.CONTROLLER_BUTTON_X]) == 0.5
    assert turn(buttons=[pg.CONTROLLER_BUTTON_Y]) == -0.5


def test_a_gamepad_that_has_sent_nothing_does_not_drive():
    """Over Bluetooth on Linux, an Xbox controller's sticks read as fully pushed until its first report."""
    pg = pytest.importorskip("pygame")
    lx, ly, rx, ry = (getattr(pg, f"CONTROLLER_AXIS_{a}") for a in ("LEFTX", "LEFTY", "RIGHTX", "RIGHTY"))

    def read(axes):
        pad, inp = object.__new__(Gamepad), Inputs()
        pad.pad, pad.held = Pad(axes=axes), set()
        pad.read(inp)
        return pad.silent, inp

    low = -32768
    assert read({lx: low, ly: low, rx: low, ry: low}) == (True, Inputs())

    # Real input still drives, also with one stick at an end, or both held far into the same corner.
    assert read({}) == (False, Inputs())
    assert read({ly: low}) == (False, Inputs(forward=1))
    assert read({lx: low, rx: low}) == (False, Inputs(left=1, turn=1))
    silent, inp = read(dict.fromkeys((lx, ly, rx, ry), -29000))
    assert not silent and min(inp.forward, inp.left, inp.turn) > 0.8


def test_keyboard_turns_with_either_pair_of_keys(monkeypatch):
    pg = pytest.importorskip("pygame")
    for key, way in ((pg.K_q, 0.5), (pg.K_LEFT, 0.5), (pg.K_e, -0.5), (pg.K_RIGHT, -0.5)):
        held = defaultdict(bool, {key: True})
        monkeypatch.setattr(pg.key, "get_pressed", lambda held=held: held)
        inp = Inputs()
        read_keyboard(inp, [])
        assert inp == Inputs(turn=way)


@pytest.mark.parametrize("screen", [(1280, 720), (1366, 768), (1470, 956), (1920, 1080)])
def test_the_control_window_leaves_the_robot_in_view(screen):
    x, y = corner(screen)
    assert x >= 0.6 * screen[0]  # the viewer opens in the middle, and the robot is in the middle of that
    assert y >= 40  # its title bar can be reached
    assert x + SIZE[0] <= screen[0] and y + SIZE[1] <= screen[1]


def test_the_control_window_stays_on_a_tiny_screen():
    assert corner((400, 300)) == (0, 40)


@pytest.mark.parametrize("tank", [False, True])
@pytest.mark.parametrize("focused", [False, True])
@pytest.mark.parametrize("silent", [False, True])
def test_every_text_fits_in_the_control_window(tank, focused, silent):
    pg = pytest.importorskip("pygame")
    pg.font.init()
    font, spots = pg.font.Font(None, FONT), []

    class Screen:
        def fill(self, color): ...

        def blit(self, text, at):
            spots.append(pg.Rect(at, text.get_size()))

    mechanism = {"number": 10, "count": 12, "name": "climber_left_winch_position", "value": -12.34, "units": "rad"}
    status = {"heading_deg": -179, "turning_deg": -360, "speed": 4.0, "speed_range": "Full", "tipped": True}
    draw(Screen(), font, status | {"mechanism": mechanism}, None, tank, focused, silent)
    window = pg.Rect((0, 0), SIZE)
    for i, spot in enumerate(spots):
        assert window.contains(spot)
        assert spot.inflate(16, 0).collidelist(spots[:i]) == -1  # with a gap between columns


def test_speed_ranges_stop_at_both_ends(driver):
    driver.press(Inputs(faster=True))
    assert driver.status()["speed_range"] == "Full"
    for _ in range(6):
        driver.press(Inputs(slower=True))
    hold(driver, 1.5, forward=1)
    assert driver.data.qvel[0] == pytest.approx(DRIVE_SPEED / 8, abs=0.03)


def test_triggers_move_the_picked_mechanism_and_a_brings_it_back(driver):
    hold(driver, 3, mechanism=1)
    assert driver.data.actuator("elevator").length[0] == pytest.approx(1.4, abs=0.03)  # its top
    assert driver.data.ctrl[1] == pytest.approx(math.radians(10))  # the wrist stays at its start
    driver.press(Inputs(reset_mechanisms=True))
    hold(driver, 0.5)
    assert 0.8 < driver.data.ctrl[0] < 1.2  # on its way, not there in one jump
    hold(driver, 3)
    assert driver.data.actuator("elevator").length[0] == pytest.approx(0, abs=0.03)


def test_picking_goes_around(driver):
    names = []
    for _ in range(3):
        names.append(driver.status()["mechanism"]["name"])
        driver.press(Inputs(next_mechanism=True))
    assert names == ["elevator", "wrist", "elevator"]
    driver.press(Inputs(select=0))
    driver.press(Inputs(select=7))  # no such mechanism
    assert driver.selected == 0


def test_rollers_are_one_pick_and_stop_when_released(tmp_path):
    def rollers(m):
        for i in (1, 2):
            m["components"][i] |= {"type": "continuous", "limits": None, "signal": f"roller{i}"}

    folder = edited(tmp_path, rollers)
    convert(folder, tmp_path / "out", velocity=["roller1", "roller2"])
    d = Driver(tmp_path / "out")
    d.press(Inputs(next_mechanism=True))
    assert d.status()["mechanism"]["name"] == "2 rollers"
    hold(d, 0.1, mechanism=1)
    assert (d.data.ctrl[1:] == 60).all()
    hold(d, 0.1)
    assert (d.data.ctrl[1:] == 0).all()


def test_a_tipped_robot_cannot_drive_until_it_is_reset(driver):
    driver.data.qpos[3:7] = [math.sqrt(0.5), math.sqrt(0.5), 0, 0]  # on its side
    hold(driver, 0.01)
    assert driver.status()["tipped"]
    assert not driver.data.xfrc_applied.any()
    driver.press(Inputs(reset_robot=True))
    hold(driver, 1)
    assert not driver.status()["tipped"]


def test_no_press_is_lost_between_frames():
    lines = [{"slower": True}, {"select": 2, "forward": 0.5}, {"forward": 1.0}]
    inbox = Inbox(io.StringIO("".join(json.dumps(x) + "\n" for x in lines)))
    while not inbox.closed:
        pass
    assert inbox.take() == Inputs(forward=1.0, slower=True, select=2)
    assert inbox.take() == Inputs(forward=1.0)


def test_a_folder_without_a_robot_is_explained(tmp_path, capsys):
    assert main([str(tmp_path)]) == 1
    assert "Convert the robot with cad2yaps first" in capsys.readouterr().err
    assert main([str(tmp_path / "missing.zip")]) == 1
    assert "There is no" in capsys.readouterr().err
    (tmp_path / "half.zip").write_bytes(b"PK, but not all of it")
    assert main([str(tmp_path / "half.zip")]) == 1
    assert "Download it again" in capsys.readouterr().err
    with pytest.raises(ConvertError, match="can't open the robot"):
        Driver(tmp_path)


def test_a_robot_opens_from_its_zip_or_any_folder_around_it(tmp_path, monkeypatch):
    downloads = tmp_path / "Downloads"
    convert(COUPLED, downloads / "extracted" / "My_Robot", portable=True)
    shutil.make_archive(str(downloads / "My_Robot-mujoco"), "zip", downloads / "extracted")
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("USERPROFILE", str(tmp_path))
    for path in (
        downloads / "My_Robot-mujoco.zip",
        Path("~/Downloads/My_Robot-mujoco.zip"),  # as the web page writes it
        downloads / "extracted" / "My_Robot",
        downloads / "extracted",
        downloads,  # Windows can unzip into a folder inside a folder
    ):
        with robot_folder(path) as folder:
            assert Driver(folder).model.nu == 2
    convert(COUPLED, downloads / "extracted" / "Old_Robot", portable=True)
    with (
        pytest.raises(ConvertError, match="more than one robot: My_Robot, Old_Robot"),
        robot_folder(downloads / "extracted"),
    ):
        pass
    with robot_folder(downloads / "My_Robot-mujoco.zip") as folder:
        pass
    assert not folder.exists()  # it holds the team's CAD, so don't leave a copy behind


@pytest.mark.parametrize("options", [{}, {"visual": True}, {"portable": True}])
def test_every_robot_gets_a_light_and_a_checkered_floor(tmp_path, options):
    convert(COUPLED, tmp_path, **options)
    before = (tmp_path / "robot.xml").read_bytes()
    model = Driver(tmp_path).model
    assert model.nlight == 1
    assert model.mat_texid[model.geom("floor").matid[0]].max() >= 0
    assert (tmp_path / "robot.xml").read_bytes() == before  # YAPS reads this file


def test_the_light_follows_the_robot(tmp_path):
    """MuJoCo draws shadows only near the light."""
    convert(COUPLED, tmp_path)
    driver = Driver(tmp_path)
    offset = driver.data.light_xpos[0] - driver.data.xpos[driver.robot]
    direction = driver.data.light_xdir[0].copy()
    for inp, seconds in ((Inputs(forward=1), 3), (Inputs(turn=1), 1.3)):
        for _ in range(round(seconds / driver.model.opt.timestep)):
            driver.step(inp)
    assert driver.data.xpos[driver.robot][0] > 7
    assert abs(driver.status()["heading_deg"]) > 30
    assert driver.data.light_xpos[0] - driver.data.xpos[driver.robot] == pytest.approx(offset, abs=0.02)
    assert driver.data.light_xdir[0] == pytest.approx(direction)


def test_the_raised_elevator_stays_in_its_frame(tmp_path):
    convert(COUPLED, tmp_path)
    model = mujoco.MjModel.from_xml_path(str(tmp_path / "robot.xml"))
    data = mujoco.MjData(model)
    for name in ("j_elevator_stage1", "j_elevator_carriage"):
        data.joint(name).qpos = model.joint(name).range[1]
    mujoco.mj_kinematics(model, data)

    def heights(name):
        mesh = model.mesh(name)
        points = model.mesh_vert[mesh.vertadr[0] :][: mesh.vertnum[0]]
        return (points @ data.geom(name).xmat.reshape(3, 3).T + data.geom(name).xpos)[:, 2]

    assert heights("component_0").min() < heights("base").max() - 0.1


@pytest.mark.parametrize(("mass_up_high", "tips"), [(2, False), (60, True)])
def test_a_top_heavy_robot_tips_when_driven_hard(tmp_path, mass_up_high, tips):
    def top_heavy(m):
        m["components"][0]["mass"] |= {"mass_kg": mass_up_high, "center_of_mass": [0, 0, 1.2]}

    convert(edited(tmp_path, top_heavy), tmp_path / "out")
    d = Driver(tmp_path / "out")
    hold(d, 0.5)
    hold(d, 1, forward=1)
    hold(d, 1, forward=-1)
    assert d.status()["tipped"] is tips


def test_a_robot_with_motors_says_how_to_drive_it(tmp_path):
    convert(COUPLED, tmp_path, motors={"wrist": Motor(1, 50)})
    with pytest.raises(ConvertError, match="wrist.*without --motor"):
        Driver(tmp_path)
