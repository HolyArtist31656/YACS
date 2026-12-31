# SPDX-License-Identifier: LGPL-3.0-or-later
"""Tests of the mate connector schema. These need no optional packages."""

import pytest

from mate_schema import classify_connector_name, group_numbered, parse_connectors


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
        ("tof_chute", ("canrange", "chute")),
        ("canrange_chute", ("canrange", "chute")),
        ("colorsensor_feed", ("colorsensor", "feed")),
        ("channel_feed_1", ("channel", "feed_1")),
        ("loop_fourbar_1", ("closing", "fourbar_1")),
        ("closing_fourbar_2", ("closing", "fourbar_2")),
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
    assert [c.name for c in found] == ["roller_a", "canrange_b"]
    assert [c.transform[3] for c in found] == [0.0, 2.0]


def test_duplicate_connector_names_are_an_error():
    with pytest.raises(ValueError, match="roller_a"):
        parse_connectors(assembly("roller_a", "roller_a"))


def test_loop_ends_are_paired_in_order():
    found = parse_connectors(assembly("closing_x_2", "closing_x_1"))
    groups = group_numbered(found, "closing")
    assert {k: [c.name for c in v] for k, v in groups.items()} == {
        "closing_x": ["closing_x_1", "closing_x_2"]
    }


@pytest.mark.parametrize("names", [["closing_x_1"], ["closing_x"], ["closing_x_1", "closing_x_3"]])
def test_loop_with_a_missing_end_is_an_error(names):
    with pytest.raises(ValueError, match="_1"):
        group_numbered(parse_connectors(assembly(*names)), "closing")


def test_channel_can_have_more_than_two_waypoints():
    found = parse_connectors(assembly("channel_x_1", "channel_x_2", "channel_x_3"))
    assert len(group_numbered(found, "channel", count=None)["channel_x"]) == 3
    with pytest.raises(ValueError, match="numbered"):
        group_numbered(found[:1], "channel", count=None)
