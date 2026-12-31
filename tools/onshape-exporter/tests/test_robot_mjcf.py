# SPDX-License-Identifier: LGPL-3.0-or-later
"""Tests of the robot MJCF for YAPS. Only the tests at the end need MuJoCo."""

import copy
import json
import math
import re
import xml.etree.ElementTree as ET

import pytest

import yacsim_onshape_exporter as exporter
from mate_schema import CONNECTOR_KINDS
from robot_mjcf import build_robot_mjcf, validate_robot_mjcf

URL = "https://cad.onshape.com/documents/abc/w/def/e/123"
LOW_Z = -0.04
AXIS_Y = {"xAxis": [1, 0, 0], "zAxis": [0, 1, 0]}
TILT = math.radians(30)


def mate(name, parent, child, origin, axes=AXIS_Y, mate_type="REVOLUTE", **limits):
    cs = {"origin": origin, **axes}
    ends = [{"matedOccurrence": [p], "matedCS": cs} for p in (parent, child)]
    data = {"name": name, "mateType": mate_type, "matedEntities": ends, **limits}
    return {"featureType": "mate", "featureData": data}


def connector(name, owner, origin, x=(1, 0, 0), z=(0, 0, 1)):
    cs = {"origin": list(origin), "xAxis": list(x), "zAxis": list(z)}
    data = {"name": name, "occurrence": [owner], "mateConnectorCS": cs}
    return {"featureType": "mateConnector", "featureData": data}


def robot_assembly():
    """A four-bar intake with a roller, a tilted hood on a cylinder, a slider, and a belt."""
    parts = ("frame", "arm", "coupler", "rocker", "roller", "hood", "hook")
    features = [
        # The robot faces +Y of the CAD frame.
        connector("yacsim_origin", "frame", (1, 2, 0), x=(0, 1, 0)),
        mate("Arm", "frame", "arm", [1, 2, 0.3], minLimit=-0.5, maxLimit=1.0),
        mate("Rocker", "frame", "rocker", [1.2, 2, 0.3]),
        mate("Coupler", "arm", "coupler", [1, 2, 0.5]),
        mate("IntakeWheel", "coupler", "roller", [1.1, 2, 0.6]),
        mate("Hood", "frame", "hood", [0.8, 2, 0.6], minLimit=0.0,
             axes={"xAxis": [1, 0, 0], "zAxis": [0, math.cos(TILT), math.sin(TILT)]}),
        mate("Climb", "frame", "hook", [1, 1.8, 0.4], {"xAxis": [1, 0, 0], "zAxis": [0, 0, 1]},
             "SLIDER", minLimit=0.0, maxLimit=0.4),
        connector("roller_intake", "roller", (1.1, 2, 0.6), z=(0, 1, 0)),
        connector("belt_feed_1", "frame", (1, 1.9, 0.2)),
        connector("belt_feed_2", "frame", (1, 2.3, 0.2)),
        connector("beambreak_feed", "frame", (0.9, 2, 0.25), x=(0, 1, 0), z=(1, 0, 0)),
        connector("colorsensor_feed", "frame", (1, 2, 0.1)),
        connector("canrange_front", "frame", (1, 2.4, 0.2), z=(0, 1, 0)),
        connector("closing_fourbar_1", "coupler", (1.2, 2, 0.5)),
        connector("closing_fourbar_2", "rocker", (1.2, 2, 0.5)),
        connector("piston_hood_1", "frame", (0.8, 2, 0.3)),
        connector("piston_hood_2", "hood", (0.7, 2, 0.6)),
        connector("piston_climb", "hook", (1, 1.8, 0.4)),
        connector("channel_feed_1", "frame", (1, 1.9, 0.25)),
        connector("channel_feed_2", "frame", (1, 2.1, 0.25)),
        connector("channel_feed_3", "hood", (0.8, 2.1, 0.6)),
        connector("cam_front", "frame", (1, 2.4, 0.5)),
        connector("swerve_FL", "frame", (0.7, 2.3, 0.01)),
    ]
    return {"rootAssembly": {"instances": [{"id": p, "name": p} for p in parts], "features": features}}


def part_mass(_):
    return {"mass": [2.0], "volume": [0.001], "centroid": [1.0, 2.0, 0.4],
            "inertia": [0.02, 0.001, 0, 0.001, 0.02, 0, 0, 0, 0.02]}


def export(assembly, masses=part_mass, **options):
    manifest = exporter.build_manifest_from_onshape_payloads(
        "TestBot", URL, assembly, bboxes={"lowZ": LOW_Z}, generate_roller_meshes=False,
        link_mass_props=masses,
    )
    return build_robot_mjcf(manifest, exporter.resolve_layout(assembly), **options)


def with_connectors(*features):
    assembly = robot_assembly()
    assembly["rootAssembly"]["features"] += features
    return assembly


def without_connector(name):
    assembly = robot_assembly()
    root = assembly["rootAssembly"]
    root["features"] = [f for f in root["features"] if f["featureData"]["name"] != name]
    return assembly


@pytest.fixture(scope="module")
def xml():
    return export(robot_assembly())


@pytest.fixture(scope="module")
def tree(xml):
    return ET.fromstring(xml)


@pytest.mark.parametrize(
    ("path", "expected"),
    [
        (".//body[@name='IntakeWheel']/geom[@name='roller_intake']", {"type": "cylinder"}),
        ("actuator/motor[@name='roller_intake']", {"joint": "IntakeWheel", "gear": "1"}),
        ("worldbody/body/geom[@name='belt_feed']", {"type": "box"}),
        ("sensor/rangefinder[@name='beambreak_feed']", {"site": "beambreak_feed", "cutoff": "0.5"}),
        ("sensor/rangefinder[@name='colorsensor_feed']", {"site": "colorsensor_feed", "cutoff": "0.1"}),
        ("sensor/rangefinder[@name='canrange_front']", {"site": "canrange_front", "cutoff": "3.0"}),
        ("equality/connect[@name='closing_fourbar']",
         {"site1": "closing_fourbar_1", "site2": "closing_fourbar_2"}),
        ("actuator/motor[@name='piston_hood']", {"tendon": "piston_hood"}),
        ("actuator/motor[@name='piston_climb']", {"joint": "Climb"}),
        ("tendon/spatial[@name='channel_feed']", {}),
        (".//body[@name='robot']/site[@name='cam_front']", {}),
        (".//body[@name='robot']/site[@name='swerve_FL']", {}),
    ],
)
def test_each_connector_becomes_its_mjcf_element(tree, path, expected):
    element = tree.find(path)
    assert element is not None
    assert expected.items() <= element.attrib.items()


def test_the_example_robot_covers_every_connector_kind(tree):
    sites = {site.get("name").split("_")[0] for site in tree.iter("site") if site.get("name")}
    assert sites == set(CONNECTOR_KINDS)


def test_every_joint_has_one_motor(tree):
    joints = sorted(m.get("joint") for m in tree.iter("motor") if m.get("joint"))
    assert joints == sorted(j.get("name") for j in tree.iter("joint"))
    assert tree.find("actuator/motor[@name='Arm_motor']") is not None


def test_channel_visits_its_waypoints_in_order(tree):
    sites = [s.get("site") for s in tree.find("tendon/spatial[@name='channel_feed']")]
    assert sites == ["channel_feed_1", "channel_feed_2", "channel_feed_3"]


def test_belt_runs_between_its_connectors_with_the_chosen_speed_and_width():
    belt = ET.fromstring(export(robot_assembly(), belt_width_meters=0.1, belt_speed_mps=2.0)).find(
        ".//geom[@name='belt_feed']"
    )
    values = {k: [float(v) for v in belt.get(k).split()] for k in ("size", "pos", "xyaxes", "surfacevel")}
    assert values["size"] == pytest.approx([0.2, 0.05, 0.002])
    # The CAD belt runs along +Y, which is forward. The floor is 0.04 m below the CAD origin.
    assert values["pos"] == pytest.approx([0.1, 0, 0.238], abs=1e-6)
    assert values["xyaxes"] == pytest.approx([1, 0, 0, 0, 1, 0], abs=1e-6)
    assert values["surfacevel"] == [2, 0, 0, 0, 0, 0]


def test_open_limit_and_tilted_axis_are_kept(tree):
    hood = tree.find(".//joint[@name='Hood']")
    assert [float(v) for v in hood.get("range").split()] == [0.0, 1000.0]
    axis = [float(v) for v in hood.get("axis").split()]
    assert axis == pytest.approx([math.cos(TILT), 0, math.sin(TILT)], abs=1e-6)


def test_output_is_repeatable_and_has_no_local_paths(xml):
    assert export(copy.deepcopy(robot_assembly())) == xml
    assert not re.search(r"[A-Za-z]:[\\/]|\\|/Users/|/home/|file=|https?:", xml)


@pytest.mark.parametrize(
    ("assembly", "message"),
    [
        (without_connector("belt_feed_2"), "belt_feed"),
        (without_connector("closing_fourbar_1"), "closing_fourbar"),
        (without_connector("piston_hood_1"), "piston_hood"),
        (without_connector("channel_feed_2"), "channel_feed"),
        (with_connectors(connector("roller_x", "frame", (0, 0, 0))), "revolute mate"),
        (with_connectors(connector("roller_x", "hook", (0, 0, 0))), "revolute mate"),
        (with_connectors(connector("roller_x", "roller", (0, 0, 0))), "both drive"),
        (with_connectors(connector("piston_x", "arm", (0, 0, 0))), "slider mate"),
        (with_connectors(connector("closing_x_1", "arm", (0, 0, 0)),
                         connector("closing_x_2", "arm", (0, 0, 0))), "different links"),
        (with_connectors(connector("belt_x_1", "arm", (0, 0, 0)),
                         connector("belt_x_2", "frame", (1, 0, 0))), "same link"),
        (with_connectors(connector("belt_x_1", "arm", (0, 0, 0)),
                         connector("belt_x_2", "arm", (0, 0, 1))), "Z axis"),
        (with_connectors(connector("belt_x_1", "arm", (0, 0, 0)),
                         connector("belt_x_2", "arm", (0, 0, 0))), "same point"),
    ],
)
def test_connector_that_does_not_fit_is_an_error(assembly, message):
    with pytest.raises(ValueError, match=message):
        export(assembly)


def test_link_without_mass_is_an_error():
    with pytest.raises(ValueError, match="Rocker has no mass"):
        export(robot_assembly(), lambda i: None if i["name"] == "rocker" else part_mass(i))


@pytest.mark.parametrize("options", [{"belt_width_meters": 0.0}, {"belt_speed_mps": math.nan}])
def test_bad_belt_options_are_an_error(options):
    with pytest.raises(ValueError, match="belt"):
        export(robot_assembly(), **options)


def test_open_loop_in_cad_prints_a_warning(capsys):
    assembly = without_connector("closing_fourbar_2")
    assembly["rootAssembly"]["features"].append(connector("closing_fourbar_2", "rocker", (1.2, 2, 0.51)))
    export(assembly)
    assert "10.0 mm apart" in capsys.readouterr().err


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ('gear="1"', 'gear="1" kp="3"', "unknown attributes"),
        ('site1="closing_fourbar_1"', 'site1="missing"', "does not exist"),
        ('name="Arm" type', 'name="Rocker" type', "unique name"),
        ('cutoff="3.0"', 'cutoff="nan"', "finite"),
        ("<sensor>", "<sensor><gyro/>", "not allowed"),
        ('<freejoint name="robot" />', "", "freejoint"),
        ('range="0.00000000 0.40000000"', 'range="1 0"', "empty"),
    ],
)
def test_validation_rejects_broken_files(xml, old, new, message):
    assert old in xml
    with pytest.raises(ValueError, match=message):
        validate_robot_mjcf(xml.replace(old, new, 1))


# --- Command line ---


@pytest.fixture
def run_cli(monkeypatch, tmp_path):
    def run(folder, *args, assembly=None):
        for key in ("ONSHAPE_ACCESS_KEY", "ONSHAPE_SECRET_KEY"):
            monkeypatch.setenv(key, "test")
        client = exporter.OnshapeRestClient
        replies = {
            "get_assembly_definition": assembly or robot_assembly(),
            "get_assembly_mass_properties": {},
            "get_assembly_bounding_boxes": {"lowZ": LOW_Z},
        }
        for name, reply in replies.items():
            monkeypatch.setattr(client, name, lambda self, reply=reply: reply)
        monkeypatch.setattr(client, "get_link_mass_properties", lambda self, inst: part_mass(inst))
        out = tmp_path / folder
        code = exporter.main(["--url", URL, "--out", str(out), "--skip-glb-export", *args])
        return code, {p.name: p.read_bytes() for p in out.iterdir()}

    return run


def test_cli_adds_the_mjcf_and_changes_no_other_file(run_cli, tmp_path):
    code, plain = run_cli("plain")
    assert code == 0 and "yacsim-robot.json" in plain and any(n.endswith(".glb") for n in plain)
    target = tmp_path / "deploy" / "robot.xml"
    assert run_cli("with_mjcf", "--emit-mjcf", str(target), "--belt-speed", "1.5") == (0, plain)
    text = target.read_text(encoding="utf-8")
    validate_robot_mjcf(text)
    assert 'surfacevel="1.500000 ' in text
    assert tmp_path.name not in text


def test_cli_reports_a_bad_connector_and_writes_no_mjcf(run_cli, tmp_path, capsys):
    target = tmp_path / "robot.xml"
    code, files = run_cli("bad", "--emit-mjcf", str(target), assembly=without_connector("belt_feed_2"))
    assert code == 1 and not target.exists() and "yacsim-robot.json" not in files
    assert "belt_feed" in capsys.readouterr().err


# --- MuJoCo ---


@pytest.fixture(scope="module")
def mujoco():
    return pytest.importorskip("mujoco")


def test_mujoco_places_connectors_masses_and_axes_as_in_cad(mujoco, xml):
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert model.body_subtreemass[0] == pytest.approx(14.0)
    for feature in robot_assembly()["rootAssembly"]["features"]:
        name = feature["featureData"]["name"]
        if feature["featureType"] == "mateConnector" and name != "yacsim_origin":
            cs = feature["featureData"]["mateConnectorCS"]
            x, y, z = cs["origin"]
            assert data.site(name).xpos == pytest.approx([y - 2, 1 - x, z - LOW_Z], abs=2e-6), name
            zx, zy, zz = cs["zAxis"]
            assert data.site(name).xmat.reshape(3, 3)[:, 2] == pytest.approx([zy, -zx, zz], abs=1e-6)
    # Every part has its center of mass at (1, 2, 0.4) in CAD, which is on the robot axis.
    assert data.subtree_com[0] == pytest.approx([0, 0, 0.44], abs=1e-5)


def test_mujoco_attaches_the_robot_to_an_arena_as_yaps_does(mujoco, xml):
    alone = mujoco.MjModel.from_xml_string(xml)
    arena, robot = mujoco.MjSpec(), mujoco.MjSpec.from_string(xml)
    wall = arena.worldbody.add_geom(name="wall", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.1, 2, 2])
    wall.pos = [1.5, 0, 0]
    arena.worldbody.add_frame().attach_body(robot.body("robot"), "robot0_", "")
    model = arena.compile()
    for count in ("nu", "nsensor", "neq", "ntendon", "nsite", "njnt", "nexclude"):
        assert getattr(model, count) == getattr(alone, count), count
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    # The sensor is at x = 0.4 and looks forward at the wall, whose face is at x = 1.4.
    assert data.sensor("robot0_canrange_front").data[0] == pytest.approx(1.0, abs=1e-5)
    assert data.sensor("robot0_colorsensor_feed").data[0] < 0.0


def simulate(mujoco, text, motors, seconds=0.3, gravity=-9.81):
    # Holds the chassis, as YAPS does with its wheels.
    held = text.replace('<freejoint name="robot" />', "")
    model = mujoco.MjModel.from_xml_string(held)
    model.opt.timestep = 0.001
    model.opt.gravity[2] = gravity
    data = mujoco.MjData(model)
    for name, command in motors.items():
        data.actuator(name).ctrl[0] = command
    for _ in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, data)
    return data


def test_four_bar_stays_closed_while_it_moves(mujoco, xml):
    data = simulate(mujoco, xml, {"Arm_motor": 15.0})
    assert abs(data.joint("Arm").qpos[0]) > 0.1
    gap = data.site("closing_fourbar_1").xpos - data.site("closing_fourbar_2").xpos
    assert math.hypot(*gap) < 0.002


def test_positive_commands_spin_the_roller_and_extend_the_pistons(mujoco, xml):
    commands = {"roller_intake": 0.5, "piston_climb": 20.0, "piston_hood": 20.0}
    start = simulate(mujoco, xml, {}, seconds=0.002, gravity=0.0)
    data = simulate(mujoco, xml, commands, seconds=0.1, gravity=0.0)
    assert start.joint("IntakeWheel").qvel[0] == pytest.approx(0.0, abs=1e-6)
    assert data.joint("IntakeWheel").qvel[0] > 0.3
    # 20 N on 2 kg for 0.1 s.
    assert data.joint("Climb").qpos[0] == pytest.approx(0.05, rel=0.05)
    # 20 N on a lever arm of 0.082 m turn 0.16 kg m^2 for 0.1 s.
    extension = data.tendon("piston_hood").length[0] - start.tendon("piston_hood").length[0]
    assert extension == pytest.approx(0.0042, rel=0.1)


def test_belt_carries_a_piece_from_its_first_to_its_second_connector(mujoco):
    text = export(robot_assembly(), belt_speed_mps=1.0)
    piece = ('<body name="piece" pos="0 0 0.271"><freejoint/>'
             '<geom type="box" size=".03 .02 .03" mass=".2"/></body></worldbody>')
    data = simulate(mujoco, text.replace("</worldbody>", piece), {}, seconds=0.12)
    assert data.body("piece").xpos[0] > 0.03
