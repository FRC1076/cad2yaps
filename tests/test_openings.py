# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""A hook that goes around a bar with ``openings``, and is one solid shape without."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
import trimesh
from test_convert import COUPLED, edited, load, on_wheels

from cad2yaps import openings
from cad2yaps.cli import main
from cad2yaps.convert import convert

# The hook in the robot frame, next to the robot: a square C, open to the front, for a bar along y.
BACK, TOP, BOTTOM = ((0.0, 0.02), (0.0, 0.14)), ((0.0, 0.1), (0.12, 0.14)), ((0.0, 0.1), (0.0, 0.02))
AT = np.array([0.0, 0.6, 0.8])
WIDTH = 0.01
INSIDE, IN_THE_TOP, IN_THE_BACK = (0.06, 0.07), (0.06, 0.13), (0.01, 0.07)  # x and z of a bar


def bars_of_the_hook() -> list[trimesh.Trimesh]:
    """Three pieces of CAD that touch, each in its own color or not."""
    out = []
    for (x0, x1), (z0, z1) in (BACK, TOP, BOTTOM):
        low, high = np.array([x0, 0, z0]), np.array([x1, WIDTH, z1])
        out.append(trimesh.creation.box(bounds=[AT + low, AT + high]))
    return out


def one_plate(turn: float = 0.0) -> trimesh.Trimesh:
    """The same hook as one piece: its outline, pulled out to a plate."""
    outline = [(0, 0), (0.1, 0), (0.1, 0.02), (0.02, 0.02), (0.02, 0.12), (0.1, 0.12), (0.1, 0.14), (0, 0.14)]
    n, sides = len(outline), []
    points = [(x, y, z) for y in (0, WIDTH) for x, z in outline]
    for i in range(n):
        j = (i + 1) % n
        sides += [(i, j, n + j), (i, n + j, n + i)]
    face = [(0, 1, 2), (0, 2, 3), (0, 3, 4), (0, 4, 7), (4, 5, 6), (4, 6, 7)]
    mesh = trimesh.Trimesh(points, sides + face + [(n + c, n + b, n + a) for a, b, c in face], process=False)
    assert mesh.is_watertight
    middle = [0.05, 0, 0.07]
    mesh.apply_transform(trimesh.transformations.rotation_matrix(turn, [0, 1, 0], middle))
    mesh.apply_translation(AT)
    return mesh


def hook_robot(tmp_path, parts):
    """The test robot with this hook for a wrist."""
    folder = edited(tmp_path, lambda m: None)
    trimesh.Scene(parts).export(folder / "model_2.glb")
    return folder


def touches(result, xz, radius=0.02) -> bool:
    """Whether the hook touches a bar here, in the pose the CAD was exported in."""
    root = ET.fromstring(result.xml)
    height = float(root.find("worldbody/body").get("pos").split()[2])
    x, z = AT[0] + xz[0], AT[2] + xz[1] + height
    bar = {"name": "bar", "type": "capsule", "size": str(radius), "fromto": f"{x} 0.5 {z} {x} 0.7 {z}"}
    ET.SubElement(root.find("worldbody"), "geom", bar)
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return any(model.geom("bar").id in c.geom for c in data.contact)


HOOKS = {"three pieces": bars_of_the_hook, "one plate": lambda: [one_plate()]}


@pytest.mark.parametrize("hook", HOOKS)
def test_a_bar_goes_into_the_hook(tmp_path, hook):
    folder = hook_robot(tmp_path, HOOKS[hook]())
    solid = convert(folder, tmp_path / "a")
    opened = convert(folder, tmp_path / "b", openings=["wrist"])
    assert touches(solid, INSIDE) and not touches(opened, INSIDE)
    for place in (IN_THE_TOP, IN_THE_BACK):  # the hook itself is still there
        assert touches(solid, place) and touches(opened, place)


@pytest.mark.parametrize("degrees", [20, 45, 70])
def test_a_hook_that_is_not_level_opens_too(tmp_path, degrees):
    folder = hook_robot(tmp_path, [one_plate(np.radians(degrees))])
    a = np.radians(degrees)
    x, z = INSIDE[0] - 0.05, INSIDE[1] - 0.07
    inside = (0.05 + x * np.cos(a) + z * np.sin(a), 0.07 - x * np.sin(a) + z * np.cos(a))
    assert touches(convert(folder, tmp_path / "a"), inside)
    assert not touches(convert(folder, tmp_path / "b", openings=["wrist"]), inside)


def frame(hole, turn=0.0) -> trimesh.Trimesh:
    """A closed frame in one piece, 0.3 by 0.3 m and 2 cm thick, with a hole from these x and z to those."""
    outer, thick = [(0, 0), (0.3, 0), (0.3, 0.3), (0, 0.3)], 0.02
    (x0, z0), (x1, z1) = hole
    inner = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
    points = [(x, y, z) for y in (0, thick) for ring in (outer, inner) for x, z in ring]
    faces = []
    for i in range(4):
        j = (i + 1) % 4
        for a, b, c, d in (
            (i, j, 4 + j, 4 + i),
            (8 + i, 12 + i, 12 + j, 8 + j),
            (i, 8 + i, 8 + j, j),
            (4 + i, 4 + j, 12 + j, 12 + i),
        ):
            faces += [(a, b, c), (a, c, d)]
    mesh = trimesh.Trimesh(points, faces, process=False)
    assert mesh.is_watertight and mesh.body_count == 1
    mesh.apply_transform(trimesh.transformations.rotation_matrix(turn, [0, 1, 0], [0.15, 0, 0.15]))
    mesh.apply_translation(AT)
    return mesh


@pytest.mark.parametrize(
    ("hole", "turn"),
    [(((0.03, 0.03), (0.27, 0.27)), 0), (((0.03, 0.03), (0.27, 0.27)), 0.6), (((0.17, 0.17), (0.27, 0.27)), 0)],
)
def test_a_bar_goes_through_a_closed_loop(tmp_path, hole, turn):
    """One cut through a loop frees nothing, so it needs the second one in mind."""
    folder = hook_robot(tmp_path, [frame(hole, turn)])
    middle = tuple((a + b) / 2 for a, b in zip(*hole, strict=True))
    solid, opened = convert(folder, tmp_path / "a"), convert(folder, tmp_path / "b", openings=["wrist"])
    assert touches(solid, middle) and not touches(opened, middle)


def test_a_round_ring_opens(tmp_path):
    ring = trimesh.creation.annulus(0.05, 0.07, 0.02)
    ring.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    ring.apply_translation(AT)
    folder = hook_robot(tmp_path, [ring])
    assert touches(convert(folder, tmp_path / "a"), (0, 0))
    opened = convert(folder, tmp_path / "b", openings=["wrist"])
    assert not touches(opened, (0, 0)) and touches(opened, (0.06, 0), 0.005)


def test_a_plate_without_openings_stays_one_shape(tmp_path):
    folder = hook_robot(tmp_path, [trimesh.creation.box((0.3, 0.02, 0.3)), trimesh.creation.cylinder(0.1, 0.05)])
    assert len(openings.shapes(folder / "model_2.glb").soups) == 2


def test_only_the_shapes_of_the_chosen_part_change(tmp_path):
    before, after = (convert(COUPLED, tmp_path / str(i), openings=o) for i, o in enumerate(([], ["wrist"])))
    a, b = load(before)[0], load(after)[0]
    names = [{m.geom(i).name for i in range(m.ngeom)} for m in (a, b)]
    assert names[0] - names[1] == {"component_2"}
    assert all(n.startswith("component_2_open_") for n in names[1] - names[0])
    for field in ("body_mass", "body_inertia", "body_ipos", "body_pos", "qpos0", "actuator_gainprm"):
        np.testing.assert_array_equal(getattr(a, field), getattr(b, field))
    assert before.signals == after.signals and before.origin_height == after.origin_height
    for name in names[1] - names[0]:  # touches what the solid shape touched
        assert b.geom(name).contype == a.geom("component_2").contype
        assert b.geom(name).conaffinity == a.geom("component_2").conaffinity
    assert not (tmp_path / "1" / "component_2.stl").exists()


def test_an_elevator_opens_every_stage(tmp_path):
    model = load(convert(COUPLED, tmp_path, openings=["elevator"]))[0]
    names = {model.geom(i).name.split("_open_")[0] for i in range(model.ngeom) if "_open_" in model.geom(i).name}
    assert names == {"component_0", "component_1"}


def test_the_chassis_opens_above_its_wheels(tmp_path):
    folder = on_wheels(tmp_path, [(x, y, 0) for x in (0.28, -0.28) for y in (0.28, -0.28)])
    before, after = convert(folder, tmp_path / "a"), convert(folder, tmp_path / "b", openings=["chassis"])
    assert before.wheels == after.wheels and before.yaps_height == after.yaps_height
    (a, da), (b, db) = load(before), load(after)
    assert a.body("robot").pos[2] == b.body("robot").pos[2]
    mujoco.mj_forward(a, da)
    mujoco.mj_forward(b, db)

    def bottom(model, data, geom):
        mesh = model.mesh(model.geom(geom).dataid[0])
        points = model.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]]
        return (points @ data.geom(geom).xmat.reshape(3, 3).T + data.geom(geom).xpos)[:, 2].min()

    opened = [b.geom(i).name for i in range(b.ngeom) if "_open_" in b.geom(i).name]
    assert len(opened) == 5  # a plate and four wheels
    assert min(bottom(b, db, g) for g in opened) == pytest.approx(bottom(a, da, "base_above_wheels"), abs=1e-5)
    b.geom("floor").conaffinity = 1  # like a floor that isn't ours: the CAD's wheels must not drag on it
    mujoco.mj_forward(b, db)
    assert db.ncon == 0


def test_small_and_flat_pieces_are_left_out(tmp_path):
    flat = trimesh.Trimesh([[0, 0, 1], [1, 0, 1], [0, 1, 1]], [[0, 1, 2]])
    screw = trimesh.creation.cylinder(0.003, 0.02)
    result = convert(hook_robot(tmp_path, [one_plate(), flat, screw]), tmp_path / "out", openings=["wrist"])
    note = next(n for n in result.notes if "openings" in n)
    assert "from 1 piece of CAD" in note and "Left out 2 pieces" in note
    only = convert(hook_robot(tmp_path / "b", [screw]), tmp_path / "b" / "out", openings=["wrist"])
    assert any("stays one solid shape" in n for n in only.notes)
    assert load(only)[0].geom("component_2")


def test_the_limit_is_explained(tmp_path, monkeypatch):
    folder = hook_robot(tmp_path, bars_of_the_hook() + [one_plate()])
    monkeypatch.setattr(openings, "MAX_SHAPES", 4)
    openings._shapes.cache_clear()
    found = openings.shapes(folder / "model_2.glb")
    assert (len(found.soups), found.pieces, found.over, found.full) == (4, 4, 0, True)
    monkeypatch.setattr(openings, "MAX_SHAPES", 2)
    openings._shapes.cache_clear()
    assert openings.shapes(folder / "model_2.glb").over == 2
    openings._shapes.cache_clear()


def test_the_shapes_never_leave_the_solid_one(tmp_path):
    """Cutting must not lose any of the piece or make it bigger."""
    folder = hook_robot(tmp_path, [one_plate(0.5)])
    found = openings.shapes(folder / "model_2.glb")
    hulls = [trimesh.convex.convex_hull(s.reshape(-1, 3)) for s in found.soups]
    whole = one_plate(0.5)
    assert len(hulls) > 1
    assert sum(h.volume for h in hulls) == pytest.approx(0.32 * 0.02 * WIDTH, rel=0.06)
    everything = np.vstack([h.vertices for h in hulls])
    np.testing.assert_allclose([everything.min(0), everything.max(0)], whole.bounds, atol=1e-6)


def test_the_command_line(tmp_path, capsys):
    out = tmp_path / "out"
    assert main([str(COUPLED), "-o", str(out), "--portable", "--openings", "wrist", "--openings", "chassis"]) == 0
    printed = capsys.readouterr().out
    assert "chassis keeps its openings" in printed and "j_wrist keeps its openings" in printed
    mujoco.MjModel.from_xml_path(str(out / "robot.xml"))
    assert json.loads((out / "signals.json").read_text(encoding="utf-8"))
    assert main([str(COUPLED), "-o", str(out), "--openings", "hook"]) == 1
    error = capsys.readouterr().err
    assert "No signal named hook" in error and "elevator, wrist" in error and "use chassis" in error
