# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""The motors to choose from, and how to recognize them by their part names in the CAD."""

from __future__ import annotations

import re

# WPILib's name for each, as in DCMotor::getKrakenX60, and what people call it. REV says that the NEO V1 and V1.1 differ
# only on the outside, and publishes the same numbers for both (docs.revrobotics.com/brushless/neo/v1.1/neo-v1).
MODELS = {
    "KrakenX60": "Kraken X60",
    "KrakenX60Foc": "Kraken X60 with FOC",
    "KrakenX44": "Kraken X44",
    "KrakenX44Foc": "Kraken X44 with FOC",
    "Falcon500": "Falcon 500",
    "Falcon500Foc": "Falcon 500 with FOC",
    "Minion": "Minion",
    "Neo": "REV NEO (V1 or V1.1)",
    "Neo2": "REV NEO 2.0",
    "Neo550": "REV NEO 550",
    "NeoVortex": "REV NEO Vortex",
    "CIM": "CIM",
    "MiniCIM": "Mini CIM",
}
OTHER_NAMES = {"neov1": "Neo", "neov11": "Neo", "neo11": "Neo", "neo20": "Neo2", "vortex": "NeoVortex"}

# Whole names, because a robot also has "kraken_x60_back_cap", "cim_shaft_clip" and motor controllers. Only the names of
# the Kraken X60, the Kraken X44 and the CIM were seen in real exports. The others are what vendors call their parts.
_MOTOR = "(_brushless)?(_dc)?_motor"
PARTS = {
    model: re.compile(rf"((ctre?|wcp|vex(pro)?|rev(_robotics)?|am|andymark|\d+)_)*({names})")
    for model, names in {
        "KrakenX60": rf"kraken_?x_?60({_MOTOR})?(_powered_by_talon_?fx)?",
        "KrakenX44": rf"kraken_?x_?44({_MOTOR})?(_powered_by_talon_?fx)?",
        "Falcon500": rf"(talon_?fx_)?falcon_?500({_MOTOR})?(_powered_by_talon_?fx)?",
        "Minion": rf"minion{_MOTOR}",
        "Neo550": rf"neo_?550({_MOTOR})?|neo{_MOTOR}_550",
        "NeoVortex": rf"neo_vortex({_MOTOR})?|vortex{_MOTOR}",
        "Neo2": rf"neo_(v2|v?2_0)({_MOTOR})?|neo{_MOTOR}_(v2|v?2_0)",
        "Neo": rf"neo{_MOTOR}(_v1|_v?1_1)?|neo_(v1|v?1_1)({_MOTOR})?",
        "MiniCIM": rf"mini_?cim({_MOTOR})?",
        "CIM": rf"cim{_MOTOR}",
    }.items()
}
COPY = re.compile(r"(__\d+_)?(_\d+)?$")  # what Onshape's export adds to the second part of the same name


def find_model(text: str) -> str | None:
    """The motor that someone typed, like ``KrakenX60``, ``kraken x60`` or ``NEO 1.1``."""
    typed = re.sub(r"[^a-z0-9]", "", text.lower())
    return {m.lower(): m for m in MODELS}.get(typed) or OTHER_NAMES.get(typed)


def part_model(name: str) -> str | None:
    """Which motor a part is, by its name in the export, or None. FOC is a setting in code, so it is never the answer."""
    for text in (name, COPY.sub("", name)):
        plain = re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")
        for model, pattern in PARTS.items():
            if pattern.fullmatch(plain):
                return model
    return None
