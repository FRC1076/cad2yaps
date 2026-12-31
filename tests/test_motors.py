# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
import pytest

from cad2yaps.motors import MODELS, PARTS, find_model, part_model


@pytest.mark.parametrize(
    ("name", "model"),
    [
        # Seen in real exports, with the endings that Onshape adds to copies.
        ("kraken_x60_brushless_motor", "KrakenX60"),
        ("kraken_x60_brushless_motor_12", "KrakenX60"),
        ("kraken_x60_brushless_motor__2__1", "KrakenX60"),
        ("Kraken_X60_Brushless_Motor", "KrakenX60"),
        ("cim_motor__1_", "CIM"),
        ("cim_motor_5", "CIM"),
        # Not seen yet. These are written like the vendors' own names.
        ("kraken_x60", "KrakenX60"),
        ("wcp_0940_kraken_x60_powered_by_talon_fx", "KrakenX60"),
        ("kraken_x44_brushless_motor_1", "KrakenX44"),
        ("falcon_500", "Falcon500"),
        ("minion_brushless_motor", "Minion"),
        ("neo_brushless_motor", "Neo"),
        ("neo_brushless_motor_2", "Neo"),
        ("rev_21_1650_neo_brushless_motor_v1_1", "Neo"),
        ("neo_v1_1_brushless_motor_1", "Neo"),
        ("neo_2_0_brushless_motor", "Neo2"),
        ("neo_550", "Neo550"),
        ("rev_21_1651_neo_550_brushless_motor_3", "Neo550"),
        ("neo_vortex", "NeoVortex"),
        ("mini_cim_motor", "MiniCIM"),
        # Real parts that aren't motors, or that could be anything.
        ("kraken_x60_back_cap__wcp__1", None),
        ("kraken_spline_maxplanetary_input_coupler", None),
        ("cim_shaft_clip", None),
        ("spark_max_brushless_motor_controller__1__3", None),
        ("falcon_500_spacer", None),
        ("neo_pinion_12t", None),
        ("neoprene_foam", None),
        ("neo_2", None),
        ("brushless_motor", None),
        ("motor_mount", None),
        ("_", None),
    ],
)
def test_motors_are_recognized_by_their_whole_name(name, model):
    assert part_model(name) == model


@pytest.mark.parametrize(
    ("text", "model"),
    [
        ("KrakenX60", "KrakenX60"),
        ("kraken x60 foc", "KrakenX60Foc"),
        ("NEO 1.1", "Neo"),
        ("Neo2", "Neo2"),
        ("neo3", None),
    ],
)
def test_a_typed_motor_is_found(text, model):
    assert find_model(text) == model


def test_a_guess_is_never_foc():
    assert set(PARTS) == {m for m in MODELS if not m.endswith("Foc")}
