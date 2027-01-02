# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""The MuJoCo model against the manifest it came from, with kinematics worked out here on their own."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import mujoco
import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation
from trimesh.visual.material import PBRMaterial

from cad2yaps.cli import main
from cad2yaps.convert import YAPS_HAS_TANK, ConvertError, Motor, convert

COUPLED = Path(__file__).parent / "data" / "Robot_coupled"


def edited(tmp_path, edit) -> Path:
    folder = tmp_path / "robot"
    shutil.copytree(COUPLED, folder)
    m = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    edit(m)
    (folder / "manifest.json").write_text(json.dumps(m), encoding="utf-8")
    return folder


def awkward(m):
    """Everything that is easy to get wrong at once: different zero offsets on one signal, and reversed joints."""
    stage, carriage, wrist = m["components"]
    stage["zero_offset"], carriage["zero_offset"] = 0.1, 0.04
    carriage["ratio"], wrist["ratio"], wrist["direction"] = 0.25, 0.5, -1
    tilt = np.eye(4)
    tilt[:3, :3] = Rotation.from_euler("xyz", [0.3, -0.4, 0.5]).as_matrix()
    wrist["T0"] = (np.array(wrist["T0"]) @ tilt).tolist()
    turn = Rotation.from_euler("xyz", [0.7, 0.2, -0.9]).as_matrix()
    for c in m["components"]:  # no axis lines up with the robot's
        c["mass"]["inertia"] = (turn @ np.diag([0.02, 0.05, 0.06]) @ turn.T).tolist()


def expected_poses(manifest: dict, signals: dict[str, float]) -> list[np.ndarray]:
    """Each component in robot frame, straight from the meaning of the manifest's fields."""
    poses = []
    for c in manifest["components"]:
        q = c["direction"] * c["ratio"] * (signals[c["signal"]] - c["zero_offset"])
        move = np.eye(4)
        if c["type"] == "prismatic":
            move[:3, 3] = np.array(c["axis"]) * q
        else:
            move[:3, :3] = Rotation.from_rotvec(np.array(c["axis"]) * q).as_matrix()
        T0, p = np.array(c["T0"]), c["parent_component"]
        rides = np.eye(4) if p is None else poses[p] @ np.linalg.inv(manifest["components"][p]["T0"])
        poses.append(rides @ T0 @ move)
    return poses


def body_poses(model, data, manifest) -> list[np.ndarray]:
    def pose(name):
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = data.body(name).xmat.reshape(3, 3), data.body(name).xpos
        return t

    robot = np.linalg.inv(pose("robot"))
    return [robot @ pose(c["joint"]) for c in manifest["components"]]


def load(result):
    model = mujoco.MjModel.from_xml_string(result.xml)
    return model, mujoco.MjData(model)


@pytest.mark.parametrize("edit", [lambda m: None, awkward])
def test_joints_put_every_component_where_the_signal_says(tmp_path, edit):
    folder = edited(tmp_path, edit)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    model, data = load(convert(folder, tmp_path / "out"))
    signals = {"elevator": 0.6, "wrist": -0.7}
    for c in manifest["components"]:
        data.qpos[model.joint(c["joint"]).qposadr[0]] = c["direction"] * c["ratio"] * signals[c["signal"]]
    mujoco.mj_forward(model, data)
    for got, want in zip(body_poses(model, data, manifest), expected_poses(manifest, signals), strict=True):
        np.testing.assert_allclose(got, want, atol=1e-6)
    for name, value in signals.items():  # an actuator's length is its signal
        assert data.actuator(name).length[0] == pytest.approx(value)
    np.testing.assert_allclose(data.efc_pos[: model.neq], 0, atol=1e-6)  # the coupling agrees


@pytest.mark.parametrize("edit", [lambda m: None, awkward])
def test_commands_in_signal_units_are_reached(tmp_path, edit):
    folder = edited(tmp_path, edit)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    model, data = load(convert(folder, tmp_path / "out"))
    signals = {"elevator": 0.6, "wrist": 0.5}
    for name, value in signals.items():
        data.ctrl[model.actuator(name).id] = value
    while data.time < 3:
        mujoco.mj_step(model, data)
    for got, want in zip(body_poses(model, data, manifest), expected_poses(manifest, signals), strict=True):
        np.testing.assert_allclose(got, want, atol=0.02)  # gravity pulls a little off target
    assert np.abs(data.qvel).max() < 0.01


def test_export_pose_is_the_start(tmp_path):
    manifest = json.loads((COUPLED / "manifest.json").read_text(encoding="utf-8"))
    result = convert(COUPLED, tmp_path)
    model, data = load(result)
    mujoco.mj_forward(model, data)
    for got, c in zip(body_poses(model, data, manifest), manifest["components"], strict=True):
        np.testing.assert_allclose(got, c["T0"], atol=1e-6)
    for s in result.signals:
        assert data.actuator(s["signal"]).length[0] == pytest.approx(s["start"])


@pytest.mark.parametrize("edit", [lambda m: None, awkward])
def test_mass_center_and_inertia_come_from_the_manifest(tmp_path, edit):
    folder = edited(tmp_path, edit)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    model, data = load(convert(folder, tmp_path / "out"))
    mujoco.mj_forward(model, data)
    robot = data.body("robot").xpos
    for name, entry in [("robot", manifest["base"]), *((c["joint"], c) for c in manifest["components"])]:
        body, want = data.body(name), entry["mass"]
        assert model.body(name).mass[0] == pytest.approx(want["mass_kg"])
        np.testing.assert_allclose(body.xipos - robot, want["center_of_mass"], atol=1e-6)
        axes = body.ximat.reshape(3, 3)
        np.testing.assert_allclose(axes @ np.diag(model.body(name).inertia) @ axes.T, want["inertia"], atol=1e-6)


def test_missing_mass_goes_to_parts_without_material(tmp_path):
    before = convert(COUPLED, tmp_path / "a")
    after = convert(COUPLED, tmp_path / "b", robot_mass=50)
    assert "too light" in before.notes[0]
    assert after.mass_kg == pytest.approx(50)
    a, b = load(before)[0], load(after)[0]
    assert b.body("robot").mass == pytest.approx(a.body("robot").mass)  # every part here has a material
    assert b.body("j_wrist").mass[0] - a.body("j_wrist").mass[0] == pytest.approx(50 - before.mass_kg)


def test_missing_mass_goes_where_those_parts_are(tmp_path):
    """A light launcher high up has a material, and the battery under it does not, like FIRST's 2026 Kitbot."""
    battery = {"plausible_kg": 6.0, "center_of_mass": [-0.2, 0.0, 0.1], "inertia": (np.eye(3) * 0.03).tolist()}

    def edit(m):
        m["base"]["mass"] |= {"parts_without_material": 1, "volume_without_material_m3": 0.002}
        m["base"]["mass"]["without_material"] = battery
        m["components"][2]["mass"] |= {"parts_without_material": 0, "volume_without_material_m3": 0.0}

    folder = edited(tmp_path / "a", edit)
    base = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))["base"]["mass"]
    before = convert(folder, tmp_path / "b")
    after = convert(folder, tmp_path / "c", robot_mass=before.mass_kg + 3)  # half of what fits there
    model = load(after)[0]
    was, center = base["mass_kg"], np.array(base["center_of_mass"])
    want = (was * center + 3 * np.array(battery["center_of_mass"])) / (was + 3)
    body = model.body("robot")
    assert after.mass_kg == pytest.approx(before.mass_kg + 3) and body.mass[0] == pytest.approx(was + 3)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.body("robot").xipos - data.body("robot").xpos, want, atol=1e-6)
    d1, d2 = center - want, np.array(battery["center_of_mass"]) - want
    parallel = [m * (d @ d * np.eye(3) - np.outer(d, d)) for m, d in ((was, d1), (3, d2))]
    inertia = np.array(base["inertia"]) + np.eye(3) * 0.015 + sum(parallel)
    axes = data.body("robot").ximat.reshape(3, 3)
    np.testing.assert_allclose(axes @ np.diag(body.inertia) @ axes.T, inertia, atol=1e-6)

    # More than fits there makes everything else heavier too, by the same factor.
    heavy = convert(folder, tmp_path / "d", robot_mass=2 * (before.mass_kg + 6))
    model = load(heavy)[0]
    wrist = load(before)[0].body("j_wrist").mass[0]
    assert model.body("robot").mass[0] == pytest.approx(2 * (was + 6))
    assert model.body("j_wrist").mass[0] == pytest.approx(2 * wrist)


def test_a_lighter_robot_is_scaled_alike(tmp_path):
    model = load(convert(COUPLED, tmp_path, robot_mass=10))[0]
    manifest = json.loads((COUPLED / "manifest.json").read_text(encoding="utf-8"))
    share = manifest["base"]["mass"]["mass_kg"] / manifest["mass"]["total_kg"]
    assert model.body("robot").mass[0] == pytest.approx(10 * share)


def test_velocity_signal_spins(tmp_path):
    def roller(m):
        m["components"][2] |= {"type": "continuous", "limits": None}

    result = convert(edited(tmp_path, roller), tmp_path / "out", velocity=["wrist"])
    model, data = load(result)
    data.ctrl[model.actuator("elevator").id] = 1.2  # lift the 30 cm bar clear of the floor
    while data.time < 1:
        mujoco.mj_step(model, data)
    data.ctrl[model.actuator("wrist").id] = 20
    while data.time < 3:
        mujoco.mj_step(model, data)
    assert data.actuator("wrist").velocity[0] == pytest.approx(20, abs=1)
    assert result.signals[1]["units"] == "rad/s"


def test_signal_ids_match_the_model(tmp_path):
    result = convert(COUPLED, tmp_path)
    model, _ = load(result)
    assert json.loads((tmp_path / "signals.json").read_text(encoding="utf-8")) == result.signals
    for s in result.signals:
        assert model.actuator(s["signal"]).id == s["actuator_id"]


@pytest.mark.parametrize(
    ("edit", "message"),
    [
        (lambda m: m["base"].pop("mass"), "0.5.0 or newer"),
        (lambda m: m["components"][2].update(limits=[1, 1]), "no room to move"),
        (lambda m: m["components"][2].update(ratio=0), "ratio of 0"),
        (lambda m: m["components"][1].update(limits=[0.8, 0.9]), "do not overlap"),
    ],
)
def test_problems_are_explained(tmp_path, capsys, edit, message):
    assert main([str(edited(tmp_path, edit)), "-o", str(tmp_path / "out")]) == 1
    assert message in capsys.readouterr().err


def test_unknown_velocity_signal_lists_the_real_ones(tmp_path):
    with pytest.raises(ConvertError, match="elevator, wrist"):
        convert(COUPLED, tmp_path, velocity=["rollers"])


def test_limits_and_ranges_leave_the_cad_limits_alone(tmp_path):
    folder = edited(tmp_path, awkward)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    result = convert(folder, tmp_path / "out")
    model, _ = load(result)
    for c in manifest["components"]:
        joint = model.joint(c["joint"])
        np.testing.assert_allclose(joint.range - joint.qpos0, c["limits"], atol=1e-6)
    # elevator: stage 1 reaches 0.7 at 0.1 + 0.7 / 0.5 = 1.5, before the carriage does; wrist: 0.1745 -+ 1.5 / 0.5
    np.testing.assert_allclose(model.actuator("elevator").ctrlrange, [0.1, 1.5], atol=1e-6)
    np.testing.assert_allclose(model.actuator("wrist").ctrlrange, [0.174533 - 3, 0.174533 + 3], atol=1e-6)


def test_gains_follow_the_inertia_each_signal_moves(tmp_path):
    folder = edited(tmp_path, awkward)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    model, _ = load(convert(folder, tmp_path / "out"))
    stage, carriage, wrist = (c["mass"]["mass_kg"] for c in manifest["components"])
    # At a signal speed of 1, stage 1 rises at 0.5 m/s and the carriage and wrist at 0.5 + 0.25. 0.1 kg is the motor.
    moving = 0.5**2 * (stage + 0.1) + 0.75**2 * (carriage + wrist) + 0.25**2 * 0.1
    actuator = model.actuator("elevator")
    assert actuator.gainprm[0] == pytest.approx(moving * 40**2, rel=1e-6)
    assert -actuator.biasprm[2] == pytest.approx(2 * moving * 40, rel=1e-6)


def test_collision_shapes_sit_where_the_cad_is(tmp_path):
    folder = edited(tmp_path, awkward)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    model, data = load(convert(folder, tmp_path / "out"))
    mujoco.mj_forward(model, data)
    lowest = np.inf
    for geom, entry in zip(
        ["base", "component_0", "component_1", "component_2"], [manifest["base"], *manifest["components"]], strict=True
    ):
        g = data.geom(geom)
        mesh = model.mesh(model.geom(geom).dataid[0])
        points = model.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]] @ g.xmat.reshape(3, 3).T + g.xpos
        lowest = min(lowest, points[:, 2].min())
        want = trimesh.load(folder / entry["file"], force="mesh").bounds
        np.testing.assert_allclose([points.min(0), points.max(0)] - data.body("robot").xpos, want, atol=1e-5)
    assert lowest == pytest.approx(0.001, abs=1e-5)


def test_only_our_floor_touches_the_wheels(tmp_path):
    """A simulator that adds its own wheels must not have the CAD's wheels dragging on its carpet."""
    model, data = load(convert(COUPLED, tmp_path))
    mujoco.mj_forward(model, data)
    height = data.body("robot").xpos[2]
    while data.time < 1:
        mujoco.mj_step(model, data)
    assert data.body("robot").xpos[2] == pytest.approx(height, abs=0.003)  # stands on the wheels here

    model.geom("floor").conaffinity = 1  # like any other floor
    lowest = {}
    for name in ("base", "base_above_wheels"):
        g = data.geom(name)
        mesh = model.mesh(model.geom(name).dataid[0])
        points = model.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]] @ g.xmat.reshape(3, 3).T + g.xpos
        lowest[name] = points[:, 2].min()
    assert lowest["base_above_wheels"] - lowest["base"] == pytest.approx(0.02, abs=1e-4)
    mujoco.mj_forward(model, data)
    assert data.ncon == 0
    while data.time < 2:
        mujoco.mj_step(model, data)
    assert data.body("robot").xpos[2] == pytest.approx(height - 0.02, abs=0.003)  # down to the chassis itself


def test_no_mechanism_can_hit_its_own_chassis(tmp_path):
    model, _ = load(convert(COUPLED, tmp_path))
    excluded = {(int(s) >> 16, int(s) & 0xFFFF) for s in model.exclude_signature}
    robot = model.body("robot").id
    assert excluded == {(robot, model.body(n).id) for n in ("j_elevator_stage1", "j_elevator_carriage", "j_wrist")}


def without_mass(*names):
    def edit(m):
        for entry in [m["base"], *m["components"]]:
            if entry.get("joint", "base") in names:
                entry["mass"] |= {"mass_kg": 0.0, "center_of_mass": None, "inertia": None, "parts_without_mass": 1}
                m["mass"]["parts_without_mass"] += 1

    return edit


def test_parts_without_mass_are_noted_or_refused(tmp_path):
    result = convert(edited(tmp_path / "a", without_mass("j_wrist")), tmp_path / "a" / "out")
    assert any("no mass for: 1" in n for n in result.notes)
    with pytest.raises(ConvertError, match="no mass for j_wrist"):
        convert(tmp_path / "a" / "robot", tmp_path / "a" / "out", robot_mass=50)
    with pytest.raises(ConvertError, match="no mass for the chassis"):
        convert(edited(tmp_path / "b", without_mass("base")), tmp_path / "b" / "out")


def test_inertia_that_rounding_made_impossible_still_loads(tmp_path):
    def edit(m):
        m["components"][2]["mass"]["inertia"] = [[-2e-10, 0, 0], [0, 6e-7, 0], [0, 0, 6e-7]]

    convert(edited(tmp_path, edit), tmp_path / "out")


def test_missing_mesh_is_explained(tmp_path):
    folder = edited(tmp_path, lambda m: None)
    (folder / "model_2.glb").unlink()
    with pytest.raises(ConvertError, match="model_2.glb is missing"):
        convert(folder, tmp_path / "out")


def test_visual_shapes_change_only_the_looks(tmp_path):
    folder = edited(tmp_path, awkward)
    plain, _ = load(convert(folder, tmp_path / "a"))
    model, data = load(convert(folder, tmp_path / "b", visual=True))
    for field in ("body_mass", "body_inertia", "body_ipos", "actuator_gainprm", "qpos0"):
        np.testing.assert_allclose(getattr(model, field), getattr(plain, field), atol=1e-12)
    mujoco.mj_forward(model, data)
    entries = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    for stem, entry in zip(["base", "component_0"], [entries["base"], entries["components"][0]], strict=True):
        g = data.geom(f"{stem}_visual_0")
        geom = model.geom(f"{stem}_visual_0")
        assert geom.contype[0] == geom.conaffinity[0] == 0
        mesh = model.mesh(geom.dataid[0])
        points = model.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]] @ g.xmat.reshape(3, 3).T + g.xpos
        want = trimesh.load(folder / entry["file"], force="mesh").bounds
        np.testing.assert_allclose([points.min(0), points.max(0)] - data.body("robot").xpos, want, atol=1e-5)
    np.testing.assert_allclose(model.geom("base_visual_0").rgba, np.array([97, 73, 148, 255]) / 255, atol=0.01)


def colored(tmp_path, colors, named=True, linear=True) -> list[np.ndarray]:
    """The colors MuJoCo shows for a chassis with one box in each of these sRGB colors, in the same order.

    ``linear`` writes the base color as cad2ascope 0.10.4 does, in linear light. Before, it was the sRGB color.
    """
    folder = edited(tmp_path, lambda m: None)
    scene = trimesh.Scene()
    for i, color in enumerate(colors):
        box = trimesh.creation.box((0.1, 0.1, 0.1), trimesh.transformations.translation_matrix((0.2 * i, 0, 0.1)))
        name = f"color_{bytes(color).hex()}" if named else f"paint {i}"
        box.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(name=name, baseColorFactor=color))
        scene.add_geometry(box)

    def base_colors(tree):  # trimesh would round these to 8 bits
        for material, color in zip(tree["materials"], colors, strict=True):
            c = [v / 255 for v in color]
            if linear:
                c[:3] = [v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in c[:3]]
            material["pbrMetallicRoughness"]["baseColorFactor"] = c

    (folder / "model.glb").write_bytes(scene.export(file_type="glb", tree_postprocessor=base_colors))
    model, _ = load(convert(folder, tmp_path / "out", visual=True))
    shapes = [model.geom(i) for i in range(model.ngeom) if model.geom(i).name.startswith("base_visual_")]
    return [g.rgba * 255 for g in sorted(shapes, key=lambda g: g.pos[0])]  # the boxes stand in a row


# A dark gray, its neighbor, black, the darkest step, team purple, white, and polycarbonate you can see through.
CAD_COLORS = [
    (0x37, 0x37, 0x37, 255), (0x38, 0x38, 0x38, 255), (0, 0, 0, 255), (1, 1, 1, 255),
    (97, 73, 148, 255), (255, 255, 255, 255), (200, 220, 240, 77),
]  # fmt: skip


@pytest.mark.parametrize("linear", [False, True], ids=["up to 0.10.3", "0.10.4"])
def test_robots_have_their_cad_colors(tmp_path, linear):
    """With a folder from any cad2ascope. Each color keeps its own shape, even next to one that is nearly the same."""
    np.testing.assert_allclose(colored(tmp_path, CAD_COLORS, linear=linear), CAD_COLORS, atol=0.01)


def test_a_model_from_another_program_has_its_colors(tmp_path):
    """glTF says that a base color is linear light. Dark ones are less exact, because trimesh keeps them in 8 bits."""
    bright = [(97, 73, 148, 255), (255, 255, 255, 255), (200, 220, 240, 77)]
    np.testing.assert_allclose(colored(tmp_path / "a", bright, named=False), bright, atol=2)
    np.testing.assert_allclose(colored(tmp_path / "b", [CAD_COLORS[0]], named=False), [CAD_COLORS[0]], atol=6)


def test_a_model_without_colors_is_gray(tmp_path):
    folder = edited(tmp_path, lambda m: None)
    trimesh.creation.box((0.1, 0.1, 0.1)).export(folder / "model.glb")
    model, _ = load(convert(folder, tmp_path / "out", visual=True))
    rgb = model.geom("base_visual_0").rgba[:3]
    assert rgb[0] == rgb[1] == rgb[2] == pytest.approx(180 / 255, abs=0.01)


def test_a_material_without_a_color_is_white(tmp_path):
    """Which is what glTF says it means."""
    folder = edited(tmp_path, lambda m: None)
    box = trimesh.creation.box((0.1, 0.1, 0.1))
    box.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(name="plain", metallicFactor=0.0))
    (folder / "model.glb").write_bytes(trimesh.Scene(box).export(file_type="glb"))
    model, _ = load(convert(folder, tmp_path / "out", visual=True))
    np.testing.assert_allclose(model.geom("base_visual_0").rgba, 1)


def on_wheels(tmp_path, places, measured="not in the file") -> Path:
    """The test robot on a plate with 6 in wheels at these x, y and heights.

    ``measured`` is what cad2ascope says about the wheels in the CAD.
    """
    folder = edited(tmp_path, lambda m: m.update({"wheels": measured} if measured != "not in the file" else {}))
    parts = [trimesh.creation.box((0.7, 0.6, 0.05), trimesh.transformations.translation_matrix((0, 0, 0.1)))]
    for x, y, z in places:
        wheel = trimesh.creation.cylinder(0.0762, 0.0254, sections=48)
        wheel.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, (1, 0, 0)))
        wheel.apply_translation((x, y, 0.0762 + z))
        parts.append(wheel)
    trimesh.Scene(parts).export(folder / "model.glb")
    return folder


def test_it_finds_the_wheels_of_a_tank_drive_with_a_lowered_middle(tmp_path, capsys):
    places = [(x, y, 0.0 if x == 0 else 0.0018) for x in (0.22, 0, -0.22) for y in (0.275, -0.275)]
    folder = on_wheels(tmp_path, places)
    found = convert(folder, tmp_path / "out").wheels
    np.testing.assert_allclose(sorted(found), sorted(p[:2] for p in places), atol=0.005)
    assert main([str(folder), "-o", str(tmp_path / "out")]) == 0
    out = capsys.readouterr().out
    assert "Wheels: 6, about 0.55 m apart left to right and 0.44 m from front to back" in out
    assert "withTrackWidth(Meters.of(0.55))" in out and "square" in out and "--tank" in out


def test_four_wheels_are_not_called_a_tank_drive(tmp_path, capsys):
    folder = on_wheels(tmp_path, [(x, y, 0) for x in (0.28, -0.28) for y in (0.28, -0.28)])
    assert main([str(folder), "-o", str(tmp_path / "out")]) == 0
    out = capsys.readouterr().out
    assert "Wheels: 4" in out and "--tank" not in out and "square" not in out


@pytest.mark.parametrize(("lift", "line"), [(-0.0228, "0.0228"), (0.03, "-0.0300"), (0, ""), (0.00004, "")])
def test_it_gives_the_height_that_yaps_needs(tmp_path, capsys, lift, line):
    """YAPS doesn't read the height from robot.xml. It is what puts the wheels on the floor, without our 1 mm gap."""
    folder = on_wheels(tmp_path, [(x, y, lift) for x in (0.28, -0.28) for y in (0.28, -0.28)])
    model, _ = load(convert(folder, tmp_path / "out"))
    assert model.body("robot").pos[2] == pytest.approx(-lift + 0.001, abs=1e-6)
    assert main([str(folder), "-o", str(tmp_path / "out")]) == 0
    out = capsys.readouterr().out
    assert f".withOriginHeightMeters({line})" in out if line else "withOriginHeightMeters" not in out


@pytest.mark.parametrize("off", [-0.0043, 0.012])
def test_the_real_wheels_give_the_height_and_the_track_width(tmp_path, capsys, off):
    """The simplified wheels can sit lower or higher than the real ones, and closer together or farther apart."""
    simplified = [(x, y, -0.003 + off) for x in (0.31, -0.31) for y in (0.275, -0.275)]
    real = [[x, y] for x in (0.2925, -0.2925) for y in (0.2671, -0.2671)]
    folder = on_wheels(tmp_path, simplified, {"lowest": -0.003, "positions": real})
    result = convert(folder, tmp_path / "out")
    assert result.yaps_height == ".withOriginHeightMeters(0.0030)"
    np.testing.assert_allclose(result.wheels, real)
    model, _ = load(result)  # which still starts with its own shapes just above the floor
    assert model.body("robot").pos[2] == pytest.approx(0.003 - off + 0.001, abs=1e-6)
    assert main([str(folder), "-o", str(tmp_path / "out")]) == 0
    out = capsys.readouterr().out
    assert "withTrackWidth(Meters.of(0.53))" in out and "withOriginHeightMeters(0.0030)" in out


def test_a_mechanism_below_the_wheels_still_counts(tmp_path):
    """Such as an intake that was exported on the floor. Without this, it would start inside YAPS's carpet."""
    places = [(x, y, 0.25) for x in (0.28, -0.28) for y in (0.28, -0.28)]
    folder = on_wheels(tmp_path, places, {"lowest": 0.25, "positions": [p[:2] for p in places]})
    m = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    low = min(trimesh.load(folder / c["file"], force="mesh").bounds[0][2] for c in m["components"])
    assert low < 0.24
    assert convert(folder, tmp_path / "out").origin_height == pytest.approx(-low, abs=1e-6)


def test_folders_without_measured_wheels_work_as_before(tmp_path):
    """Made by cad2ascope 0.10.1 or older, or a robot whose wheels it could not find."""
    places = [(x, y, -0.02) for x in (0.28, -0.28) for y in (0.28, -0.28)]
    old = convert(on_wheels(tmp_path / "old", places), tmp_path / "a")
    unsure = convert(on_wheels(tmp_path / "unsure", places, None), tmp_path / "b")
    assert old.yaps_height == unsure.yaps_height == ".withOriginHeightMeters(0.0200)"
    np.testing.assert_allclose(old.wheels, [p[:2] for p in places], atol=0.005)
    assert unsure.wheels == old.wheels


def test_a_robot_without_wheels_says_nothing_about_them(tmp_path, capsys):
    assert main([str(COUPLED), "-o", str(tmp_path)]) == 0
    assert "Wheels" not in capsys.readouterr().out


MOTORS = {"elevator": Motor(2, 10, 0.0229, 6e-5), "wrist": Motor(1, 50)}


def run_motors(result, goals, seconds=3.0, powered=True):
    """Robot code with a position controller on each motor, and YAPS's sums for the motor, every 1 ms.

    Reads and moves only what MechanismMotor does: the joint and the numbers in the line for YAPS.
    Returns the signals at the end, and the most current that any motor took in the last half second.
    """
    ohms, volts_per_speed, torque_per_amp = 12 / 476.1, 0.0198, 0.0197  # about a Kraken X60
    model, data = load(result)
    model.opt.timestep = 0.001
    mujoco.mj_forward(model, data)
    ends, most = {}, 0.0
    while data.time < seconds:
        for s in result.signals:
            name, line = s["signal"], s["yaps_motor"].rstrip(")").replace("Meters.of(", "").split(", ")
            joint, count, reduction = line[1].strip('"'), int(line[3]), float(line[4])
            turns = reduction / float(line[5]) if ".slide(" in line[0] else reduction
            rotor, speed = data.joint(joint).qpos[0] * turns, data.joint(joint).qvel[0] * turns
            volts = np.clip((goals[name] * MOTORS[name].turns - rotor) * 3 - speed * 0.005, -12, 12) * powered
            amps = np.clip((volts - speed * volts_per_speed) / ohms, -120, 120) * count
            data.ctrl[s["actuator_id"]] = amps * torque_per_amp * turns
            ends[name] = rotor / MOTORS[name].turns  # what the robot code reads
            if data.time > seconds - 0.5:
                most = max(most, abs(amps))
        mujoco.mj_step(model, data)
    return ends, most, lambda manifest: body_poses(model, data, manifest)


def reversed_stages(m):
    """Both stages point down in the CAD, and the elevator is exported at 0.1 m."""
    for c in m["components"][:2]:
        c |= {"axis": [0, 0, -1], "direction": -1, "limits": [-0.7, 0.0], "zero_offset": 0.1}


@pytest.mark.parametrize("edit", [lambda m: None, awkward, reversed_stages])
def test_motors_reach_signal_values(tmp_path, edit):
    folder = edited(tmp_path, edit)
    manifest = json.loads((folder / "manifest.json").read_text(encoding="utf-8"))
    result = convert(folder, tmp_path / "out", motors=MOTORS)
    goals = {"elevator": 0.6, "wrist": 0.5}
    ends, most, poses = run_motors(result, goals)
    assert ends == pytest.approx(goals, abs=0.01)
    for got, want in zip(poses(manifest), expected_poses(manifest, goals), strict=True):
        np.testing.assert_allclose(got, want, atol=0.02)
    assert 1 < most < 20  # against gravity, and steady. Without the rotors the motors shake at their limit.

    ends, _, _ = run_motors(result, goals, powered=False)
    assert abs(ends["elevator"] - goals["elevator"]) > 0.3


def test_a_motor_is_what_yaps_accepts(tmp_path):
    folder = edited(tmp_path, awkward)
    result = convert(folder, tmp_path / "out", motors=MOTORS)
    model, _ = load(result)
    for name, joint in (("elevator", "j_elevator_stage1"), ("wrist", "j_wrist")):
        a = model.actuator(name)
        assert a.trnid[0] == model.joint(joint).id
        assert a.gear[0] == a.gainprm[0] == 1
        assert not a.biasprm.any()
        assert a.ctrllimited[0] == 0
    # The first stage moves half as far as the signal, and the wrist half as far and backwards.
    assert [s["yaps_motor"] for s in result.signals] == [
        'MechanismMotor.slide("elevator", "j_elevator_stage1", MOTOR, 2, 10, Meters.of(0.01145))',
        'MechanismMotor.hinge("wrist", "j_wrist", MOTOR, 1, 100)',
    ]
    assert model.joint("j_elevator_stage1").armature[0] == pytest.approx(2 * 6e-5 * (10 / 0.01145) ** 2)
    assert model.joint("j_elevator_carriage").armature[0] == 0  # counted once
    assert model.joint("j_wrist").armature[0] == pytest.approx(5e-5 * 100**2)
    assert [n for n in result.notes if "guess" in n and "wrist" in n and "elevator" not in n]
    stage, wrist = model.joint("j_elevator_stage1"), model.joint("j_wrist")
    np.testing.assert_allclose(stage.range - stage.qpos0, [0, 0.7], atol=1e-6)
    np.testing.assert_allclose(wrist.range - wrist.qpos0, [-1.5, 1.5], atol=1e-6)


def test_uneven_limits_turn_around_with_a_reversed_joint(tmp_path):
    folder = edited(tmp_path, lambda m: m["components"][2].update(direction=-1, limits=[-0.2, 1.5]))
    joint = load(convert(folder, tmp_path / "out", motors={"wrist": MOTORS["wrist"]}))[0].joint("j_wrist")
    np.testing.assert_allclose(joint.range - joint.qpos0, [-1.5, 0.2], atol=1e-6)


def test_other_signals_keep_their_actuators(tmp_path):
    before = load(convert(COUPLED, tmp_path / "a"))[0]
    result = convert(COUPLED, tmp_path / "b", motors={"elevator": MOTORS["elevator"]})
    after = load(result)[0]
    for part in ("gainprm", "biasprm", "gear", "ctrlrange"):
        np.testing.assert_allclose(getattr(after.actuator("wrist"), part), getattr(before.actuator("wrist"), part))
    assert [s["command"] for s in result.signals] == ["motor", "position"]


@pytest.mark.parametrize("radius", ["0.02286", "0.02286m", "22.86mm", "0.9in", "0.9 in"])
def test_a_radius_can_have_a_unit(tmp_path, capsys, radius):
    assert main([str(COUPLED), "-o", str(tmp_path), "--motor", f"elevator=2,10,{radius}"]) == 0
    assert "MOTOR, 2, 10, Meters.of(0.01143))" in capsys.readouterr().out


def test_motors_from_the_command_line(tmp_path, capsys):
    args = [str(COUPLED), "-o", str(tmp_path), "--motor", "elevator=2,10,0.0229", "--rotor-inertia", "elevator=6e-5"]
    assert main(args) == 0
    out = capsys.readouterr().out
    assert '  MechanismMotor.slide("elevator", "j_elevator_stage1", MOTOR, 2, 10, Meters.of(0.01145))' in out
    assert "guess" not in out and "change MOTOR to yours" in out


def test_the_command_can_name_the_motor(tmp_path, capsys):
    args = ["--motor", "elevator=2xKrakenX60Foc,10,0.9in", "--motor", "wrist=1 x NEO 1.1,50"]
    assert main([str(COUPLED), "-o", str(tmp_path), *args]) == 0
    out = capsys.readouterr().out
    assert '"j_elevator_stage1", DCMotor::getKrakenX60Foc, 2, 10, Meters.of(0.01143))' in out
    assert 'MechanismMotor.hinge("wrist", "j_wrist", DCMotor::getNeo, 1, ' in out
    assert "MOTOR" not in out


@pytest.mark.parametrize(
    ("spec", "line"),
    [
        ("swerve=KrakenX60Foc,6.75", ".withDriveMotor(DCMotor.getKrakenX60Foc(1)).withGearing(6.75)"),
        ("swerve=neo 1.1,5.9", ".withDriveMotor(DCMotor.getNeo(1)).withGearing(5.9)"),
        ("swerve=6.75", ".withDriveMotor(MOTOR).withGearing(6.75)"),
    ],
)
def test_the_drive_motors_get_a_line(tmp_path, capsys, spec, line):
    assert main([str(COUPLED), "-o", str(tmp_path), "--drive", spec]) == 0
    out = capsys.readouterr().out
    assert f"  {line}\n" in out and ("change MOTOR to yours" in out) == ("MOTOR" in line)


@pytest.mark.parametrize(
    ("spec", "message"),
    [
        ("swerve", "write it like"),
        ("swerve=KrakenX60", "write it like"),
        ("swerve=KrakenX60,6.75,2", "write it like"),
        ("swerve=Neo3,6.75", "doesn't know the motor 'Neo3'"),
        ("swerve=0", "more than 0"),
        ("swerve=nan", "more than 0"),
        ("tank=CIM,8.45", "no tank drive yet"),
        ("tank=2xCIM,8.45", "no tank drive yet"),
        ("mecanum=6", "only swerve"),
    ],
)
def test_drive_mistakes_are_explained(tmp_path, capsys, spec, message):
    assert main([str(COUPLED), "-o", str(tmp_path / "out"), "--drive", spec]) == 1
    assert message in capsys.readouterr().err
    assert not (tmp_path / "out").exists()


def test_students_do_not_see_the_tank_drive_before_yaps_has_it(capsys):
    assert not YAPS_HAS_TANK  # when a published YAPS has it: delete this test, and say it in the README
    with pytest.raises(SystemExit):
        main(["--help"])
    assert "tank" not in capsys.readouterr().out


@pytest.mark.parametrize(
    ("spec", "line"),
    [
        ("tank=2xCIM,8.45", ".withDriveMotor(DCMotor.getCIM(1)).withGearing(8.45).withMotorsPerSide(2)"),
        ("tank=1 x NEO 1.1,10.71", ".withDriveMotor(DCMotor.getNeo(1)).withGearing(10.71).withMotorsPerSide(1)"),
        ("tank=3,6", ".withDriveMotor(MOTOR).withGearing(6).withMotorsPerSide(3)"),
    ],
)
def test_a_tank_drive_gets_a_line_once_yaps_has_it(tmp_path, capsys, monkeypatch, spec, line):
    monkeypatch.setattr("cad2yaps.convert.YAPS_HAS_TANK", True)
    assert main([str(COUPLED), "-o", str(tmp_path), "--drive", spec]) == 0
    out = capsys.readouterr().out
    assert f"  {line}\n" in out and ("change MOTOR to yours" in out) == ("MOTOR" in line)
    assert "to your TankRobotSimConfig" in out and "turning motors" not in out


@pytest.mark.parametrize(
    ("spec", "message"),
    [
        ("tank", "write it like tank=2xCIM"),
        ("tank=8.45", "write it like tank=2xCIM"),
        ("tank=CIM,8.45", "write it like tank=2xCIM"),
        ("tank=2.5xCIM,8.45", "write it like tank=2xCIM"),
        ("tank=2xCIM,8.45,3", "write it like tank=2xCIM"),
        ("tank=0xCIM,8.45", "whole number above 0"),
        ("tank=2xCIM,0", "more than 0"),
        ("tank=2xNeo3,8.45", "doesn't know the motor 'Neo3'"),
        ("mecanum=6", "only swerve and tank"),
    ],
)
def test_tank_mistakes_are_explained(tmp_path, capsys, monkeypatch, spec, message):
    monkeypatch.setattr("cad2yaps.convert.YAPS_HAS_TANK", True)
    assert main([str(COUPLED), "-o", str(tmp_path / "out"), "--drive", spec]) == 1
    assert message in capsys.readouterr().err
    assert not (tmp_path / "out").exists()


def test_only_a_known_motor_gets_into_the_java():
    with pytest.raises(ConvertError, match="Choose one of these: KrakenX60, "):
        convert(COUPLED, Path("unused"), motors={"wrist": Motor(1, 50, model="Neo3")})


@pytest.mark.parametrize(
    ("args", "message"),
    [
        (["--motor", "elevator"], "write it like"),
        (["--motor", "elevator=two,10,0.02"], "write it like"),
        (["--motor", "elevator=1,10,0.02,3"], "write it like"),
        (["--motor", "elevator=1,10"], "needs the radius"),
        (["--motor", "wrist=1,10,0.02"], "needs no radius"),
        (["--motor", "elevator=2,10,1.8"], "too big"),  # inches, or a diameter
        (["--motor", "elevator=2,10,1ft"], "write it like"),
        (["--motor", "wrist=0,10"], "more than 0"),
        (["--motor", "wrist=1xNeo3,10"], "doesn't know the motor 'Neo3'. Use one of these, or only"),
        (["--motor", "wrist=KrakenX60,10"], "write it like"),
        (["--motor", "wrist=1,nan"], "more than 0"),
        (["--motor", "wrist=1,10", "--rotor-inertia", "wrist=0"], "more than 0"),
        (["--motor", "hood=1,10"], "elevator, wrist"),
        (["--motor", "wrist=1,10", "--velocity", "wrist"], "only --motor"),
        (["--motor", "wrist=1,10", "--motor", "wrist=1,10"], "two --motor"),
        (["--rotor-inertia", "wrist=6e-5"], "has none"),
        (["--motor", "wrist=1,10", "--rotor-inertia", "wrist"], "write it like"),
    ],
)
def test_motor_mistakes_are_explained(tmp_path, capsys, args, message):
    assert main([str(COUPLED), "-o", str(tmp_path / "out"), *args]) == 1
    assert message in capsys.readouterr().err


@pytest.mark.parametrize(
    "make, says",
    [
        (lambda d: d / "nowhere", "there is no such folder"),
        (lambda d: shutil.copy(COUPLED.parent / "coupled.zip", d / "export.zip"), "run it through cad2ascope first"),
        (lambda d: shutil.copytree(COUPLED, d / "all" / "Robot_B").parent, "not the folder around them: Robot_B"),
        (lambda d: d, "has no readable manifest.json"),
    ],
    ids=["missing", "zip", "parent", "other"],
)
def test_the_error_says_what_is_wrong_with_the_folder(tmp_path, capsys, make, says):
    assert main([str(make(tmp_path)), "-o", str(tmp_path / "out")]) == 1
    assert says in capsys.readouterr().err
    assert not (tmp_path / "out").exists()


def test_the_error_names_every_robot_folder(tmp_path):
    for name in ("Robot_B", "Robot_A"):
        shutil.copytree(COUPLED, tmp_path / name)
    with pytest.raises(ConvertError, match="Robot_A, Robot_B$"):
        convert(tmp_path, tmp_path / "out")
