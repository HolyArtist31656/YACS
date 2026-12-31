#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Prototype export of GLB meshes to MJCF collision hulls.

MuJoCo collides a mesh geom as its convex hull, which closes the inside of a hopper, hood, or chute.
This module splits a concave mesh into convex hulls with CoACD and writes one geom per hull. A
convex mesh stays a single geom and never loads CoACD.

The export stops with an error instead of writing hulls that block a channel.

Needs the optional packages of the ``mjcf`` extra in pyproject.toml.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

from mate_schema import NamedConnector, group_numbered, parse_connectors

GLTF_COMPONENT_TYPES = {5121: "<u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
GLTF_TRIANGLES = 4
SITE_RADIUS_METERS = 0.005
# Point-triangle pairs evaluated at once. Limits the temporary arrays to a few hundred megabytes.
PAIRS_PER_CHUNK = 500_000


class MeshError(ValueError):
    """The input mesh or a generated hull is not usable as collision geometry."""


class ChannelBlockedError(MeshError):
    """The hulls fill space that is open in the CAD mesh."""


@dataclass(frozen=True)
class Mesh:
    vertices: np.ndarray  # (n, 3) meters
    faces: np.ndarray  # (m, 3) counterclockwise from outside


@dataclass(frozen=True)
class DecompositionConfig:
    """Settings for the convex decomposition. Equal settings and input give equal hulls."""

    max_hulls: int = 24
    threshold: float = 0.02  # CoACD concavity limit. Lower follows the CAD more closely.
    seed: int = 42
    min_wall_meters: float = 0.002  # Thinner hulls are thickened, so game pieces do not tunnel.
    max_intrusion_meters: float = 0.005  # Deepest allowed reach of a hull into open space.
    search_iterations: int = 40
    sample_resolution: int = 1000

    def __post_init__(self) -> None:
        if self.max_hulls < 1:
            raise ValueError(f"max_hulls must be at least 1, got {self.max_hulls}")
        if not 0.01 <= self.threshold <= 1.0:
            raise ValueError(f"threshold must be from 0.01 to 1, got {self.threshold}")
        if not (self.min_wall_meters >= 0.0 and self.max_intrusion_meters > 0.0):
            raise ValueError("min_wall_meters must be >= 0 and max_intrusion_meters must be > 0")


# --- Mesh input and checks ---


def weld(vertices: np.ndarray, faces: np.ndarray, tolerance_meters: float = 1e-6) -> Mesh:
    """Merges the vertices that glTF repeats for each normal, and drops collapsed triangles."""
    vertices = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    faces = np.asarray(faces, dtype=np.int64).reshape(-1, 3)
    if not len(faces) or not np.isfinite(vertices).all():
        raise MeshError("Mesh has no triangles or has non-finite vertices.")
    keys = np.round(vertices / tolerance_meters).astype(np.int64)
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    faces = inverse.reshape(-1)[faces]
    a, b, c = faces.T
    return Mesh(vertices[first], faces[(a != b) & (b != c) & (c != a)])


def signed_volume(mesh: Mesh) -> float:
    a, b, c = (mesh.vertices[mesh.faces[:, i]] for i in range(3))
    return float(np.einsum("ij,ij->", a, np.cross(b, c)) / 6.0)


def check_watertight(mesh: Mesh, label: str = "mesh") -> None:
    """Raises MeshError unless each edge joins two consistently wound faces facing outward."""
    edges = np.concatenate([mesh.faces[:, [0, 1]], mesh.faces[:, [1, 2]], mesh.faces[:, [2, 0]]])
    count = len(mesh.vertices)
    forward = np.sort(edges[:, 0] * count + edges[:, 1])
    backward = np.sort(edges[:, 1] * count + edges[:, 0])
    repeated = int((np.diff(forward) == 0).sum())
    unmatched = int((~np.isin(forward, backward)).sum())
    if repeated or unmatched or not len(edges):
        raise MeshError(
            f"{label} is not watertight: {unmatched} open or misoriented edges, {repeated} repeated edges."
        )
    if signed_volume(mesh) <= 0.0:
        raise MeshError(f"{label} is inside out or has no volume.")


def _face_planes(mesh: Mesh) -> Tuple[np.ndarray, np.ndarray]:
    a, b, c = (mesh.vertices[mesh.faces[:, i]] for i in range(3))
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 1e-14
    normals = normals[keep] / lengths[keep, None]
    return normals, np.einsum("ij,ij->i", normals, a[keep])


def is_convex(mesh: Mesh, relative_tolerance: float = 1e-5) -> bool:
    """Tests that no vertex is in front of any face. Stops at the first concave block of faces."""
    tolerance = relative_tolerance * float(np.ptp(mesh.vertices, axis=0).max())
    normals, offsets = _face_planes(mesh)
    block = max(1, PAIRS_PER_CHUNK // len(mesh.vertices))
    for i in range(0, len(normals), block):
        heights = normals[i : i + block] @ mesh.vertices.T - offsets[i : i + block, None]
        if heights.max() > tolerance:
            return False
    return True


def read_glb(path: Path) -> Mesh:
    """Reads all triangles of the default scene of a GLB 2.0 file, in the frame of the scene."""
    data = Path(path).read_bytes()
    if len(data) < 20 or data[:4] != b"glTF":
        raise MeshError(f"{Path(path).name} is not a binary glTF file.")
    json_length = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20 : 20 + json_length])
    binary = data[20 + json_length + 8 :]

    def accessor(index: int) -> np.ndarray:
        acc = doc["accessors"][index]
        if "sparse" in acc or "bufferView" not in acc:
            raise MeshError("Sparse glTF accessors are not supported.")
        view = doc["bufferViews"][acc["bufferView"]]
        dtype = np.dtype(GLTF_COMPONENT_TYPES[acc["componentType"]])
        width = 3 if acc["type"] == "VEC3" else 1
        return np.ndarray(
            (acc["count"], width),
            dtype,
            binary,
            view.get("byteOffset", 0) + acc.get("byteOffset", 0),
            (view.get("byteStride") or width * dtype.itemsize, dtype.itemsize),
        )

    vertices: List[np.ndarray] = []
    faces: List[np.ndarray] = []
    total = 0

    def visit(node_index: int, parent: np.ndarray) -> None:
        nonlocal total
        node = doc["nodes"][node_index]
        world = parent @ _node_matrix(node)
        primitives = doc["meshes"][node["mesh"]]["primitives"] if "mesh" in node else []
        for primitive in primitives:
            if primitive.get("mode", GLTF_TRIANGLES) != GLTF_TRIANGLES:
                raise MeshError("Only glTF triangle lists are supported.")
            points = accessor(primitive["attributes"]["POSITION"]).astype(np.float64)
            if "indices" in primitive:
                triangles = accessor(primitive["indices"]).astype(np.int64).reshape(-1, 3)
            else:
                triangles = np.arange(len(points)).reshape(-1, 3)
            if np.linalg.det(world[:3, :3]) < 0.0:
                triangles = triangles[:, ::-1]
            vertices.append(points @ world[:3, :3].T + world[:3, 3])
            faces.append(triangles + total)
            total += len(points)
        for child in node.get("children", []):
            visit(child, world)

    for root in doc["scenes"][doc.get("scene", 0)].get("nodes", []):
        visit(root, np.eye(4))
    if not faces:
        raise MeshError(f"{Path(path).name} has no triangles.")
    mesh = weld(np.concatenate(vertices), np.concatenate(faces))
    # Double-sided exports, such as Y-axis striped rollers, can be wound inward throughout.
    return mesh if signed_volume(mesh) >= 0.0 else Mesh(mesh.vertices, mesh.faces[:, ::-1])


def _node_matrix(node: Dict[str, Any]) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], dtype=np.float64).reshape(4, 4).T
    x, y, z, w = node.get("rotation", (0.0, 0.0, 0.0, 1.0))
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    out = np.eye(4)
    out[:3, :3] = rotation * np.array(node.get("scale", (1.0, 1.0, 1.0)))
    out[:3, 3] = node.get("translation", (0.0, 0.0, 0.0))
    return out


# --- Clearance ---


def _distance_and_winding(points: np.ndarray, mesh: Mesh) -> Tuple[np.ndarray, np.ndarray]:
    """Returns the distance of each point to the surface, and its winding number (1 is inside)."""
    a, b, c = (mesh.vertices[mesh.faces[:, i]] for i in range(3))
    distances = np.empty(len(points))
    windings = np.empty(len(points))
    block = max(1, PAIRS_PER_CHUNK // len(a))
    for i in range(0, len(points), block):
        p = points[i : i + block, None, :]
        ap, bp, cp = p - a, p - b, p - c
        squared = np.full(ap.shape[:2], np.inf)
        for start, edge, offset in ((a, b - a, ap), (b, c - b, bp), (c, a - c, cp)):
            t = np.clip((offset * edge).sum(-1) / (edge * edge).sum(-1), 0.0, 1.0)
            squared = np.minimum(squared, ((offset - t[..., None] * edge) ** 2).sum(-1))
        normal = np.cross(b - a, c - a)
        normal_squared = np.maximum((normal * normal).sum(-1), 1e-300)
        over_face = np.ones(squared.shape, dtype=bool)
        for edge, offset in ((b - a, ap), (c - b, bp), (a - c, cp)):
            over_face &= (np.cross(normal, edge) * offset).sum(-1) >= 0.0
        plane = (ap * normal).sum(-1) ** 2 / normal_squared
        squared = np.where(over_face, np.minimum(squared, plane), squared)
        distances[i : i + block] = np.sqrt(squared.min(axis=1))

        la, lb, lc = (np.linalg.norm(v, axis=-1) for v in (ap, bp, cp))
        numerator = -(ap * np.cross(bp, cp)).sum(-1)
        denominator = (
            la * lb * lc + (ap * bp).sum(-1) * lc + (bp * cp).sum(-1) * la + (cp * ap).sum(-1) * lb
        )
        windings[i : i + block] = np.arctan2(numerator, denominator).sum(axis=1) / (2.0 * math.pi)
    return distances, windings


def _hull_samples(hull: Mesh, per_axis: int = 10) -> np.ndarray:
    low, high = hull.vertices.min(axis=0), hull.vertices.max(axis=0)
    axes = [np.linspace(lo, hi, per_axis + 2)[1:-1] for lo, hi in zip(low, high)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    normals, offsets = _face_planes(hull)
    inside = (grid @ normals.T <= offsets).all(axis=1)
    centers = hull.vertices[hull.faces].mean(axis=1)
    return np.concatenate([grid[inside], centers, hull.vertices.mean(axis=0, keepdims=True)])


def max_intrusion(mesh: Mesh, hulls: Sequence[Mesh]) -> float:
    """Estimates how far the hulls reach into space that is open in the mesh, in meters.

    Samples a grid in each hull, so the true depth can be larger by up to one grid cell.
    """
    distances, windings = _distance_and_winding(
        np.concatenate([_hull_samples(hull) for hull in hulls]), mesh
    )
    outside = np.abs(windings) < 0.5
    return float(distances[outside].max()) if outside.any() else 0.0


def sphere_path_clearance(
    hulls: Sequence[Mesh], path: Sequence[Sequence[float]], step_meters: float = 0.001
) -> float:
    """Returns a lower bound on the largest sphere radius that can follow the path.

    The result is 0 if the path enters a hull. The distance to a hull changes by at most the distance
    travelled, so subtracting half a step covers the points between samples.
    """
    corners = np.asarray(path, dtype=np.float64)
    pieces = [corners[:1]]
    for start, end in zip(corners[:-1], corners[1:]):
        count = max(1, math.ceil(float(np.linalg.norm(end - start)) / step_meters))
        pieces.append(start + (end - start) * (np.arange(1, count + 1) / count)[:, None])
    points = np.concatenate(pieces)
    clearance = math.inf
    for hull in hulls:
        distances, windings = _distance_and_winding(points, hull)
        if (np.abs(windings) >= 0.5).any():
            return 0.0
        clearance = min(clearance, float(distances.min()))
    return max(0.0, clearance - 0.5 * step_meters)


# --- Decomposition ---


def _thicken(hull: Mesh, min_wall_meters: float) -> Mesh:
    """Moves the two sides of a thin hull apart, equally, to reach the minimum wall."""
    normals, _ = _face_planes(hull)
    heights = hull.vertices @ normals.T
    widths = np.ptp(heights, axis=0)
    thinnest = int(widths.argmin())
    missing = min_wall_meters - float(widths[thinnest])
    if missing <= 0.0:
        return hull
    height = heights[:, thinnest]
    middle = 0.5 * (height.min() + height.max())
    side = np.where(height > middle, 0.5, -0.5)
    return Mesh(hull.vertices + (side * missing)[:, None] * normals[thinnest], hull.faces)


def _run_coacd(mesh: Mesh, config: DecompositionConfig) -> List[Mesh]:
    try:
        import coacd
    except ImportError as e:
        raise RuntimeError(
            "This mesh is concave and needs CoACD. Install the 'mjcf' extra of tools/onshape-exporter."
        ) from e
    coacd.set_log_level("error")
    parts = coacd.run_coacd(
        coacd.Mesh(mesh.vertices, mesh.faces),
        threshold=config.threshold,
        max_convex_hull=config.max_hulls,
        mcts_iterations=config.search_iterations,
        resolution=config.sample_resolution,
        seed=config.seed,
    )
    hulls = [weld(vertices, faces) for vertices, faces in parts]
    # A fixed order keeps the XML stable if CoACD returns the same hulls in another order.
    return sorted(hulls, key=lambda h: tuple(np.round(h.vertices.mean(axis=0), 6)))


def decompose(mesh: Mesh, config: DecompositionConfig = DecompositionConfig()) -> List[Mesh]:
    """Returns convex, watertight hulls that cover the mesh and leave its channels open.

    Raises:
        MeshError: If the mesh or a hull is not watertight, or the hull count exceeds the cap.
        ChannelBlockedError: If a hull reaches too far into open space.
    """
    check_watertight(mesh)
    if is_convex(mesh):
        return [mesh]
    hulls = [_thicken(hull, config.min_wall_meters) for hull in _run_coacd(mesh, config)]
    if not 1 <= len(hulls) <= config.max_hulls:
        raise MeshError(f"CoACD returned {len(hulls)} hulls, but the cap is {config.max_hulls}.")
    for i, hull in enumerate(hulls):
        check_watertight(hull, f"hull {i}")
        if not is_convex(hull, 1e-4):
            raise MeshError(f"hull {i} is not convex.")
    intrusion = max_intrusion(mesh, hulls)
    if intrusion > config.max_intrusion_meters:
        raise ChannelBlockedError(
            f"{len(hulls)} hulls reach {intrusion * 1000:.1f} mm into open space, but the limit is "
            f"{config.max_intrusion_meters * 1000:.1f} mm. Raise max_hulls or lower threshold."
        )
    return hulls


# --- MJCF ---


def _numbers(values: Sequence[float], decimals: int = 6) -> str:
    return " ".join(f"{round(float(v), decimals) + 0.0:.{decimals}f}" for v in values)


def _site_quaternion(t: Sequence[float]) -> List[float]:
    """Converts the rotation of a row-major 4x4 transform to a w, x, y, z quaternion."""
    r = np.array(t, dtype=np.float64).reshape(4, 4)[:3, :3]
    # The largest of the four candidates is numerically safe for every rotation.
    k = np.array([
        [r[0, 0] + r[1, 1] + r[2, 2], r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]],
        [r[2, 1] - r[1, 2], r[0, 0] - r[1, 1] - r[2, 2], r[1, 0] + r[0, 1], r[0, 2] + r[2, 0]],
        [r[0, 2] - r[2, 0], r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], r[2, 1] + r[1, 2]],
        [r[1, 0] - r[0, 1], r[0, 2] + r[2, 0], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1]],
    ])
    row = k[int(np.diag(k).argmax())] + np.eye(4)[int(np.diag(k).argmax())]
    return list(row / np.linalg.norm(row))


def build_mjcf(
    bodies: Dict[str, Sequence[Mesh]],
    connectors: Sequence[NamedConnector] = (),
    model_name: str = "yacsim_collision",
) -> str:
    """Writes one fixed body per mesh, with one collision geom per hull, and a site per connector."""
    group_numbered(connectors, "closing")
    root = ET.Element("mujoco", model=model_name)
    ET.SubElement(root, "compiler", angle="radian")
    asset = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    for body_name, hulls in bodies.items():
        body = ET.SubElement(world, "body", name=body_name)
        for i, hull in enumerate(hulls):
            name = f"{body_name}_hull_{i:03d}"
            # MuJoCo builds the convex hull of a mesh that has vertices only.
            ET.SubElement(asset, "mesh", name=name, vertex=_numbers(hull.vertices.reshape(-1)))
            ET.SubElement(body, "geom", name=name, type="mesh", mesh=name, group="3")
    for connector in connectors:
        t = connector.transform
        ET.SubElement(
            world,
            "site",
            name=connector.name,
            pos=_numbers((t[3], t[7], t[11])),
            quat=_numbers(_site_quaternion(t), 9),
            size=str(SITE_RADIUS_METERS),
        )
    ET.indent(root)
    text = ET.tostring(root, encoding="unicode") + "\n"
    validate_mjcf(text)
    return text


def validate_mjcf(text: str, max_hulls: Optional[int] = None) -> None:
    """Checks names, mesh references, vertex data, and the hull count of each body.

    This needs no MuJoCo install. The tests also compile the output with MuJoCo.
    """
    root = ET.fromstring(text)
    if root.tag != "mujoco":
        raise ValueError(f"Root element must be mujoco, got {root.tag}")
    for tag in ("mesh", "body", "geom", "site"):
        names = [e.get("name") for e in root.iter(tag)]
        if None in names or len(set(names)) != len(names):
            raise ValueError(f"Every {tag} needs a unique name.")
    meshes = {}
    for mesh in root.iter("mesh"):
        values = [float(v) for v in mesh.get("vertex", "").split()]
        if len(values) < 12 or len(values) % 3 or not all(map(math.isfinite, values)):
            raise ValueError(f"Mesh {mesh.get('name')} needs at least 4 finite vertices.")
        meshes[mesh.get("name")] = values
    used = [geom.get("mesh") for geom in root.iter("geom")]
    if sorted(map(str, used)) != sorted(map(str, meshes)):
        raise ValueError("Each mesh asset must be used by exactly one geom.")
    for body in root.iter("body"):
        count = len(body.findall("geom"))
        if count < 1 or (max_hulls is not None and count > max_hulls):
            raise ValueError(f"Body {body.get('name')} has {count} hulls; the cap is {max_hulls}.")


def main(argv: Optional[List[str]] = None) -> int:
    defaults = DecompositionConfig()
    parser = argparse.ArgumentParser(description="Export GLB meshes as MJCF collision hulls.")
    parser.add_argument("--emit-mjcf", type=Path, required=True, metavar="XML", help="Output file")
    parser.add_argument("--mesh", type=Path, action="append", required=True, metavar="GLB",
                        help="Watertight GLB mesh. Repeat for more meshes.")
    parser.add_argument("--assembly-json", type=Path,
                        help="Saved Onshape assembly definition. Its named mate connectors become sites.")
    parser.add_argument("--max-hulls", type=int, default=defaults.max_hulls, help="Hull cap per mesh")
    parser.add_argument("--threshold", type=float, default=defaults.threshold)
    parser.add_argument("--seed", type=int, default=defaults.seed)
    parser.add_argument("--min-wall", type=float, default=defaults.min_wall_meters, metavar="M")
    parser.add_argument("--max-intrusion", type=float, default=defaults.max_intrusion_meters, metavar="M")
    args = parser.parse_args(argv)
    try:
        config = DecompositionConfig(
            max_hulls=args.max_hulls, threshold=args.threshold, seed=args.seed,
            min_wall_meters=args.min_wall, max_intrusion_meters=args.max_intrusion,
        )
        if len({path.stem for path in args.mesh}) != len(args.mesh):
            raise ValueError("Each --mesh file needs a different name.")
        connectors = []
        if args.assembly_json:
            connectors = parse_connectors(json.loads(args.assembly_json.read_text(encoding="utf-8")))
        bodies = {path.stem: decompose(read_glb(path), config) for path in args.mesh}
        text = build_mjcf(bodies, connectors)
        validate_mjcf(text, config.max_hulls)
    except (OSError, ValueError, RuntimeError) as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    args.emit_mjcf.parent.mkdir(parents=True, exist_ok=True)
    args.emit_mjcf.write_text(text, encoding="utf-8")
    for name, hulls in bodies.items():
        print(f"{name}: {len(hulls)} hull(s), cap {config.max_hulls}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
