# SPDX-License-Identifier: LGPL-3.0-or-later
"""Tests that decomposed collision hulls stay under the cap and keep channels open."""

import json
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
from functools import lru_cache
from importlib import metadata
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("coacd")
mujoco = pytest.importorskip("mujoco")

import channel_meshes as shapes
from mate_schema import NamedConnector
from mjcf_exporter import (
    ChannelBlockedError,
    DecompositionConfig,
    Mesh,
    MeshError,
    build_mjcf,
    check_watertight,
    decompose,
    is_convex,
    main,
    max_intrusion,
    read_glb,
    signed_volume,
    sphere_path_clearance,
    validate_mjcf,
    weld,
)
from roller_glb_generator import generate_striped_roller_glb

EXPORTER_DIR = Path(__file__).resolve().parents[1]
BALL_RADIUS = 0.08
CONFIG = DecompositionConfig()
CHANNELS = {
    "u_channel": (shapes.u_channel, shapes.STRAIGHT_PATH),
    "closed_tunnel": (shapes.closed_tunnel, shapes.STRAIGHT_PATH),
    "curved_chute": (shapes.curved_chute, shapes.curved_path()),
}


@lru_cache(maxsize=None)
def decomposed(name):
    return tuple(decompose(CHANNELS[name][0](), CONFIG))


def single_hull(mesh):
    """One hull with the vertices of the whole mesh. MuJoCo closes it when it compiles the model."""
    return [mesh]


def ball_passes(hulls, start, velocity, gravity, has_exited, seconds=2.0):
    """Launches a ball in MuJoCo and reports whether it reaches the exit."""
    root = ET.fromstring(build_mjcf({"chute": hulls}))
    ET.SubElement(root, "option", timestep="0.001", gravity=f"0 0 {gravity}")
    ball = ET.SubElement(root.find("worldbody"), "body", name="ball", pos=" ".join(map(str, start)))
    ET.SubElement(ball, "freejoint")
    ET.SubElement(ball, "geom", type="sphere", size=str(BALL_RADIUS), mass="0.2", friction="0.1")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    data.qvel[:3] = velocity
    for _ in range(int(seconds / 0.001)):
        mujoco.mj_step(model, data)
        if has_exited(data.qpos[:3]):
            return True
    return False


def write_glb(path, mesh, translation=(0.0, 0.0, 0.0)):
    """Writes unshared vertices, as CAD exports do."""
    points = mesh.vertices[mesh.faces].reshape(-1, 3).astype("<f4")
    binary = points.tobytes()
    doc = {
        "asset": {"version": "2.0"},
        "scenes": [{"nodes": [0]}],
        "nodes": [{"translation": list(translation), "children": [1]}, {"mesh": 0}],
        "meshes": [{"primitives": [{"attributes": {"POSITION": 0}}]}],
        "accessors": [{"bufferView": 0, "componentType": 5126, "count": len(points), "type": "VEC3"}],
        "bufferViews": [{"buffer": 0, "byteLength": len(binary)}],
        "buffers": [{"byteLength": len(binary)}],
    }
    text = json.dumps(doc).encode()
    text += b" " * (-len(text) % 4)
    path.write_bytes(
        struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(binary))
        + struct.pack("<I4s", len(text), b"JSON") + text
        + struct.pack("<I4s", len(binary), b"BIN\0") + binary
    )


@pytest.mark.parametrize("name", CHANNELS)
def test_decomposed_channel_is_capped_watertight_and_open(name):
    make, path = CHANNELS[name]
    mesh, hulls = make(), decomposed(name)
    assert 1 < len(hulls) <= CONFIG.max_hulls
    for hull in hulls:
        check_watertight(hull)
        assert is_convex(hull, 1e-4)
    assert sum(map(signed_volume, hulls)) >= 0.99 * signed_volume(mesh)
    assert max_intrusion(mesh, hulls) <= CONFIG.max_intrusion_meters
    assert sphere_path_clearance(hulls, path) > BALL_RADIUS


@pytest.mark.parametrize("name", ["u_channel", "closed_tunnel"])
def test_ball_flies_through_decomposed_channel_but_not_single_hull(name):
    def passes(hulls):
        start = (0.0, -0.2, shapes.HEIGHT / 2)
        return ball_passes(hulls, start, (0, 2, 0), 0.0, lambda p: p[1] > shapes.LENGTH + 0.1)

    assert passes(decomposed(name))
    assert not passes(single_hull(CHANNELS[name][0]()))


def test_ball_slides_down_decomposed_curved_chute_but_not_single_hull():
    top, below_top = shapes.curved_path()[-1], shapes.curved_path()[-2]
    downhill = (below_top - top) / np.linalg.norm(below_top - top)

    def passes(hulls):
        def has_exited(p):
            return p[1] < -0.05 and 0.0 < p[2] < shapes.HEIGHT and abs(p[0]) < shapes.HALF_WIDTH

        return ball_passes(hulls, top - 0.12 * downhill, downhill, -9.81, has_exited)

    assert passes(decomposed("curved_chute"))
    assert not passes(single_hull(shapes.curved_chute()))


def test_ray_passes_through_the_exported_tunnel_and_hits_its_wall():
    model = mujoco.MjModel.from_xml_string(build_mjcf({"tunnel": decomposed("closed_tunnel")}))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    def ray(origin, direction):
        geom = np.zeros(1, dtype=np.int32)
        args = [np.array(v, dtype=float) for v in (origin, direction)]
        return mujoco.mj_ray(model, data, *args, None, 1, -1, geom)

    middle = shapes.HEIGHT / 2
    assert ray((0, -0.1, middle), (0, 1, 0)) == -1
    assert ray((0, 0.25, middle), (1, 0, 0)) == pytest.approx(
        shapes.HALF_WIDTH - shapes.WALL, abs=CONFIG.max_intrusion_meters
    )


def test_same_seed_gives_identical_xml():
    again = decompose(shapes.u_channel(), CONFIG)
    assert build_mjcf({"chute": again}) == build_mjcf({"chute": decomposed("u_channel")})


def test_cap_that_would_seal_the_channel_is_an_error():
    with pytest.raises(ChannelBlockedError, match="max_hulls"):
        decompose(shapes.u_channel(), DecompositionConfig(max_hulls=2))


def test_thin_walls_reach_the_minimum_thickness():
    hulls = decompose(shapes.u_channel(), DecompositionConfig(min_wall_meters=0.008))
    assert min(np.ptp(h.vertices, axis=0).min() for h in hulls) == pytest.approx(0.008, abs=1e-5)
    assert sphere_path_clearance(hulls, shapes.STRAIGHT_PATH) > BALL_RADIUS


def test_open_or_inverted_mesh_is_an_error():
    box = shapes.box()
    with pytest.raises(MeshError, match="open"):
        decompose(Mesh(box.vertices, box.faces[1:]))
    with pytest.raises(MeshError, match="inside out"):
        decompose(Mesh(box.vertices, box.faces[:, ::-1]))


@pytest.mark.parametrize(
    "bad", [{"max_hulls": 0}, {"threshold": 0.001}, {"max_intrusion_meters": float("nan")}]
)
def test_bad_settings_are_an_error(bad):
    with pytest.raises(ValueError):
        DecompositionConfig(**bad)


def test_convex_mesh_exports_one_hull_without_loading_coacd(tmp_path):
    glb, xml = tmp_path / "roller.glb", tmp_path / "roller.xml"
    generate_striped_roller_glb(glb, radius_meters=0.05)
    code = (
        "import sys, mjcf_exporter as m; "
        "code = m.main(sys.argv[1:]); "
        "sys.exit(code or ('coacd' in sys.modules))"
    )
    subprocess.run(
        [sys.executable, "-c", code, "--emit-mjcf", str(xml), "--mesh", str(glb)],
        cwd=EXPORTER_DIR, check=True, timeout=60,
    )
    assert mujoco.MjModel.from_xml_path(str(xml)).ngeom == 1


def test_glb_reader_applies_node_transforms_and_welds_vertices(tmp_path):
    write_glb(tmp_path / "box.glb", shapes.box(), translation=(1.0, 2.0, 3.0))
    mesh = read_glb(tmp_path / "box.glb")
    check_watertight(mesh)
    assert len(mesh.vertices) == 8
    assert mesh.vertices.min(axis=0) == pytest.approx([1.0, 2.0, 3.0])


def test_cli_exports_chute_and_connector_sites(tmp_path):
    write_glb(tmp_path / "chute.glb", shapes.u_channel())
    connector = {"name": "tof_chute", "mateConnectorCS": {"origin": [0.0, 0.25, 0.1]}}
    feature = {"id": "a", "featureType": "mateConnector", "featureData": connector}
    (tmp_path / "asm.json").write_text(json.dumps({"rootAssembly": {"features": [feature]}}))
    xml = tmp_path / "chute.xml"
    args = ["--mesh", str(tmp_path / "chute.glb"), "--assembly-json", str(tmp_path / "asm.json")]
    assert main(["--emit-mjcf", str(xml), *args, "--max-hulls", "8"]) == 0
    validate_mjcf(xml.read_text(), max_hulls=8)
    model = mujoco.MjModel.from_xml_path(str(xml))
    assert 1 < model.ngeom <= 8
    assert model.site("canrange_chute").pos == pytest.approx([0.0, 0.25, 0.1])


def test_cli_writes_no_file_when_the_channel_is_blocked(tmp_path, capsys):
    write_glb(tmp_path / "chute.glb", shapes.u_channel())
    xml = tmp_path / "chute.xml"
    args = ["--emit-mjcf", str(xml), "--mesh", str(tmp_path / "chute.glb"), "--max-hulls", "1"]
    assert main(args) == 1
    assert not xml.exists()
    assert "open space" in capsys.readouterr().err


def test_site_orientation_matches_the_connector_frame():
    angle = 2.5
    c, s = np.cos(angle), np.sin(angle)
    transform = (c, 0, s, 0.1, 0, 1, 0, 0.2, -s, 0, c, 0.3, 0, 0, 0, 1)
    box = weld(shapes.box().vertices, shapes.box().faces)
    text = build_mjcf({"box": [box]}, [NamedConnector("cam", "cam_a", transform)])
    model = mujoco.MjModel.from_xml_string(text)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    expected = np.reshape(transform, (4, 4))[:3, :3]
    assert data.site("cam_a").xmat.reshape(3, 3) == pytest.approx(expected, abs=1e-6)


def test_validation_rejects_too_many_hulls_and_unused_meshes():
    text = build_mjcf({"box": [shapes.box(), shapes.box()]})
    with pytest.raises(ValueError, match="cap"):
        validate_mjcf(text, max_hulls=1)
    with pytest.raises(ValueError, match="exactly one geom"):
        validate_mjcf(text.replace('mesh="box_hull_001"', 'mesh="box_hull_000"'))


def test_coacd_is_pinned_and_mit_licensed():
    pin = f'"coacd=={metadata.version("coacd")}"'
    assert pin in (EXPORTER_DIR / "pyproject.toml").read_text(encoding="utf-8")
    assert "License :: OSI Approved :: MIT License" in metadata.metadata("coacd").get_all("Classifier")
