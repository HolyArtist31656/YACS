# SPDX-License-Identifier: LGPL-3.0-or-later
"""Tests of the mate connector schema. These need no optional packages."""

import pytest

from mate_schema import classify_connector_name, pair_loop_closures, parse_connectors


def assembly(*names):
    features = [
        {
            "id": f"f{i}",
            "featureType": "mateConnector",
            "featureData": {"name": name, "mateConnectorCS": {"origin": [i, 0.0, 0.5]}},
        }
        for i, name in enumerate(names)
    ]
    return {"rootAssembly": {"instances": [], "occurrences": [], "features": features}}


@pytest.mark.parametrize(
    ("raw", "expected"),
    [
        ("roller_intake", ("roller", "intake")),
        ("belt_hopper", ("belt", "hopper")),
        ("beambreak_feed 1", ("beambreak", "feed_1")),
        ("tof_chute", ("tof", "chute")),
        ("loop_fourbar_1", ("loop", "fourbar_1")),
        ("closing_fourbar_2", ("loop", "fourbar_2")),
        ("piston_hood", ("piston", "hood")),
        ("Cam_Front", ("cam", "Front")),
        ("camera-rear", ("cam", "rear")),
        ("swerve_FL", ("swerve", "FL")),
        ("Revolute 1", None),
        ("rollercoaster", None),
        ("roller_", None),
    ],
)
def test_name_prefix_selects_the_connector_kind(raw, expected):
    assert classify_connector_name(raw) == expected


def test_connectors_keep_their_cad_position_and_ignore_other_names():
    found = parse_connectors(assembly("roller_a", "yacsim_origin", "tof_b"))
    assert [c.name for c in found] == ["roller_a", "tof_b"]
    assert [c.transform[3] for c in found] == [0.0, 2.0]


def test_duplicate_connector_names_are_an_error():
    with pytest.raises(ValueError, match="roller_a"):
        parse_connectors(assembly("roller_a", "roller_a"))


def test_loop_ends_are_paired():
    found = parse_connectors(assembly("loop_x_1", "loop_x_2"))
    assert pair_loop_closures(found) == {"loop_x": ("loop_x_1", "loop_x_2")}


@pytest.mark.parametrize("name", ["loop_x_1", "loop_x"])
def test_loop_with_a_missing_end_is_an_error(name):
    with pytest.raises(ValueError, match="_1"):
        pair_loop_closures(parse_connectors(assembly(name)))
