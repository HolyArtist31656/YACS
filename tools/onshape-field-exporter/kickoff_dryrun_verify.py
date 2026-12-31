#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Offline Kickoff dry run: exports a field and checks every file that field_exporter.py writes.

The input is a field spec (a file with "parts") or a saved Onshape assembly: the assembly definition
("rootAssembly", "subAssemblies") with a "partBoundingBoxes" table in meters, keyed by partId.
This script never opens a network connection. It exits 0 if all checks pass, 1 if one fails, and 2
if it cannot read the input.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import re
import sys
import tempfile
import time
from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from field_exporter import FIELD_DIMENSIONS_METERS, export_all

DEFAULT_FIXTURE = Path(__file__).resolve().parent / "fixtures" / "mock_2026_field_assembly.json"

# Written out again on purpose, so that a wrong edit in field_exporter.py is noticed.
EXPECTED_2026_DIMENSIONS = {"ANDYMARK": (16.513048, 8.042656), "WELDED": (16.540480, 8.069580)}
TOWER_REACH_METERS = 1.14
# AprilTag 31 (blue) and 15 (red) of the welded field, rounded to 1 mm.
WELDED_TOWER_CENTER_Y = {"blue": 3.746, "red": 4.324}
TOWER_TOLERANCE_METERS = 0.0005

# Names of yaps.core.scene.FieldMaterialPreset in YAPS.
YAPS_MATERIALS = {"POLYCARBONATE", "HDPE", "ALUMINUM", "PLYWOOD_BUMP", "FRC_CARPET", "NETTING"}
CATEGORIES = {"OBSTACLE", "NO_ENTRY", "TRENCH", "SCORING_TARGET"}

# The files round to 0.1 mm, and the YAPS Bumps are drawn to 1 cm.
MATCH_TOLERANCE_METERS = 0.001

Bounds = tuple[tuple[float, ...], tuple[float, ...]]
Named = tuple[str, Bounds]


@dataclass(frozen=True)
class Options:
    symmetry: str = "rotational"  # rotational: half turn. mirror: reflected across the center line.
    rebuilt_2026: bool = True
    bounds_tolerance: float = MATCH_TOLERANCE_METERS
    min_connected: float = 1.0


# --- Input ---------------------------------------------------------------------------------------


def assembly_to_spec(assembly: dict[str, Any]) -> dict[str, Any]:
    """Turns a saved Onshape assembly into the spec that field_exporter.py reads."""
    instances = {
        inst["id"]: inst
        for scope in [assembly["rootAssembly"], *assembly.get("subAssemblies", [])]
        for inst in scope.get("instances", [])
    }
    boxes = assembly["partBoundingBoxes"]
    parts = []
    for occ in assembly["rootAssembly"]["occurrences"]:
        path = [instances[i] for i in occ["path"]]
        leaf = path[-1]
        if leaf.get("type") != "Part" or any(inst.get("suppressed") for inst in path):
            continue
        box = boxes[leaf["partId"]]
        tf = occ["transform"]  # 4x4, row by row, translation in meters
        corners = [
            [sum(tf[4 * row + k] * corner[k] for k in range(3)) + tf[4 * row + 3] for row in range(3)]
            for corner in itertools.product(*((box["low" + a], box["high" + a]) for a in "XYZ"))
        ]
        axes = list(zip(*corners))
        parts.append({
            "name": re.sub(r"\s*<\d+>$", "", leaf["name"]),  # Onshape adds " <1>" to instances
            "minMeters": [round(min(a), 6) for a in axes],
            "maxMeters": [round(max(a), 6) for a in axes],
        })
    spec = {"seasonName": assembly.get("seasonName", "FIELD"), "parts": parts}
    if "fieldType" in assembly:
        spec["fieldType"] = assembly["fieldType"]
    return spec


# --- Shared checks -------------------------------------------------------------------------------


def non_finite_numbers(node: Any, where: str = "file") -> list[str]:
    if isinstance(node, dict):
        return [p for k, v in node.items() for p in non_finite_numbers(v, f"{where}.{k}")]
    if isinstance(node, list):
        return [p for i, v in enumerate(node) for p in non_finite_numbers(v, f"{where}[{i}]")]
    if isinstance(node, float) and not math.isfinite(node):
        return [f"{where} is {node}, not a finite number"]
    return []


def check_boxes(items: Iterable[Named], size: tuple[float, float], opts: Options) -> list[str]:
    """Each box needs a positive size, a unique name, and a place inside the field."""
    problems, seen = [], set()
    for name, (low, high) in items:
        if name in seen:
            problems.append(f"{name}: name is used twice")
        seen.add(name)
        if any(a >= b for a, b in zip(low, high, strict=True)):
            problems.append(f"{name}: size is not positive (min {low}, max {high})")
        tol = opts.bounds_tolerance
        if any(low[i] < -tol or high[i] > size[i] + tol for i in (0, 1)):
            problems.append(f"{name}: outside the {size[0]} x {size[1]} m field (min {low}, max {high})")
    return problems


def alliance_of(name: str) -> str | None:
    words = re.split(r"[^a-z]+", name.lower())
    return next((a for a in ("blue", "red") if a in words), None)


def check_symmetry(items: list[Named], size: tuple[float, float], opts: Options) -> list[str]:
    """Each box needs a partner of the other alliance at its mirrored position."""
    other = {"blue": "red", "red": "blue", None: None}
    problems = []
    for name, (low, high) in items:
        want_low, want_high = list(low), list(high)
        for axis in (0, 1) if opts.symmetry == "rotational" else (0,):
            want_low[axis], want_high[axis] = size[axis] - high[axis], size[axis] - low[axis]
        if not any(
            alliance_of(n) == other[alliance_of(name)]
            and all(
                abs(a - b) <= MATCH_TOLERANCE_METERS
                for a, b in zip([*lo, *hi], [*want_low, *want_high], strict=True)
            )
            for n, (lo, hi) in items
        ):
            problems.append(f"{name}: no {opts.symmetry} partner on the other alliance side")
    return problems


def check_towers(items: Iterable[Named], field_type: str) -> list[str]:
    """2026 only: Tower reach from each alliance wall, and center on its AprilTag."""
    length, width = EXPECTED_2026_DIMENSIONS[field_type]
    towers: dict[str | None, list[Bounds]] = {}
    for name, bounds in items:
        if "tower" in name.lower():
            towers.setdefault(alliance_of(name), []).append(bounds)
    problems = []
    for alliance, welded_y in WELDED_TOWER_CENTER_Y.items():
        found = towers.get(alliance, [])
        if len(found) != 1:
            problems.append(f"expected one {alliance} Tower, found {len(found)}")
            continue
        low, high = found[0]
        want_x = (0.0, TOWER_REACH_METERS) if alliance == "blue" else (length - TOWER_REACH_METERS, length)
        # Towers keep their distance to the middle of the field on both variants.
        want_y = welded_y + 0.5 * (width - EXPECTED_2026_DIMENSIONS["WELDED"][1])
        center_y = 0.5 * (low[1] + high[1])
        if any(abs(a - b) > TOWER_TOLERANCE_METERS for a, b in zip((low[0], high[0]), want_x)):
            problems.append(
                f"{alliance} Tower spans x {low[0]:.4f} to {high[0]:.4f} m, "
                f"expected {want_x[0]:.4f} to {want_x[1]:.4f} m ({TOWER_REACH_METERS} m reach)"
            )
        if abs(center_y - want_y) > TOWER_TOLERANCE_METERS:
            problems.append(f"{alliance} Tower center is y = {center_y:.4f} m, expected {want_y:.4f} m")
    return problems


def check_size(actual: tuple[float, float], field_type: str, opts: Options) -> list[str]:
    source = EXPECTED_2026_DIMENSIONS if opts.rebuilt_2026 else FIELD_DIMENSIONS_METERS
    want = source[field_type]
    if any(abs(a - b) > 1e-4 for a, b in zip(actual, want, strict=True)):
        return [f"field is {actual[0]} x {actual[1]} m, expected {want[0]} x {want[1]} m"]
    return []


# --- One check per file --------------------------------------------------------------------------


def check_yaece(cfg: dict[str, Any], field_type: str, opts: Options) -> list[str]:
    size = (cfg["fieldLengthMeters"], cfg["fieldWidthMeters"])
    problems = check_size(size, field_type, opts)
    if cfg["fieldType"] != field_type:
        problems.append(f"fieldType is {cfg['fieldType']}, expected {field_type}")

    def flat(item: dict[str, Any], z: tuple[float, ...] = (), z_top: tuple[float, ...] = ()) -> Named:
        xs, ys = zip(*item["polygonMeters"], strict=True)
        return item["id"], ((min(xs), min(ys), *z), (max(xs), max(ys), *z_top))

    obstacles = [flat(o, (o["minZMeters"],), (o["maxZMeters"],)) for o in cfg["staticObstacles"]]
    sites = [
        (s["id"], (tuple(s["boundsMinMeters"]), tuple(s["boundsMaxMeters"]))) for s in cfg["scoringSites"]
    ]
    groups = {
        "staticObstacles": obstacles,
        "noEntryZones": [flat(z) for z in cfg["noEntryZones"]],
        "trenchZones": [flat(z) for z in cfg["trenchZones"]],
        "scoringSites": sites,
    }
    for name in ("staticObstacles", "scoringSites"):
        if not groups[name]:
            problems.append(f"{name} is empty")
    for zone in cfg["trenchZones"]:
        if zone["clearanceHeightMeters"] <= 0:
            problems.append(f"{zone['id']}: clearanceHeightMeters is not positive")
    for site, (_, (low, high)) in zip(cfg["scoringSites"], sites, strict=True):
        if not all(a <= t <= b for a, t, b in zip(low, site["targetMeters"], high, strict=True)):
            problems.append(f"{site['id']}: targetMeters is outside its own bounds")
    for items in groups.values():
        problems += check_boxes(items, size, opts) + check_symmetry(items, size, opts)
    if opts.rebuilt_2026:
        problems += check_towers(obstacles, field_type)
    return problems


def walkable_regions(grid: list[list[bool]]) -> list[set[tuple[int, int]]]:
    """Returns the groups of open cells that touch along an edge, largest first."""
    unseen = {(r, c) for r, row in enumerate(grid) for c, blocked in enumerate(row) if not blocked}
    regions = []
    while unseen:
        start = unseen.pop()
        region, queue = {start}, deque([start])
        while queue:
            r, c = queue.popleft()
            for cell in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if cell in unseen:
                    unseen.remove(cell)
                    region.add(cell)
                    queue.append(cell)
        regions.append(region)
    return sorted(regions, key=len, reverse=True)


def check_navgrid(nav: dict[str, Any], opts: Options) -> list[str]:
    size, node, grid = (nav["field_size"]["x"], nav["field_size"]["y"]), nav["nodeSizeMeters"], nav["grid"]
    problems = check_size(size, "ANDYMARK", opts)
    if node <= 0:
        return [*problems, f"nodeSizeMeters is {node}"]
    rows, cols = math.ceil(size[1] / node), math.ceil(size[0] / node)
    if len(grid) != rows or any(len(row) != cols for row in grid):
        return [*problems, f"grid is not {rows} rows x {cols} columns"]
    if any(not isinstance(cell, bool) for row in grid for cell in row):
        return [*problems, "grid has cells that are not true or false"]
    if not any(cell for row in grid for cell in row):
        problems.append("grid has no blocked cells, so the obstacles are missing")
    regions = walkable_regions(grid)
    if not regions:
        return [*problems, "grid has no walkable cells"]
    walkable = sum(len(region) for region in regions)
    if len(regions[0]) / walkable < opts.min_connected:
        row, col = min(regions[1])
        problems.append(
            f"{walkable - len(regions[0])} of {walkable} walkable cells are cut off, "
            f"for example at x = {(col + 0.5) * node:.2f}, y = {(row + 0.5) * node:.2f} m"
        )
    columns = {c for _, c in regions[0]}
    if min(columns) >= cols / 4 or max(columns) < cols * 3 / 4:
        problems.append("the largest walkable region does not reach both alliance sides")
    return problems


def rotate_rpy(point: tuple[float, ...], rpy: list[float]) -> tuple[float, float, float]:
    """Rotates by roll, pitch, then yaw about the fixed axes, like WPILib Rotation3d."""
    x, y, z = point
    (sr, sp, sy), (cr, cp, cy) = map(math.sin, rpy), map(math.cos, rpy)
    y, z = y * cr - z * sr, y * sr + z * cr
    x, z = x * cp + z * sp, -x * sp + z * cp
    return x * cy - y * sy, x * sy + y * cy, z


def check_yacsim(field: dict[str, Any], opts: Options) -> list[str]:
    size = (EXPECTED_2026_DIMENSIONS if opts.rebuilt_2026 else FIELD_DIMENSIONS_METERS)["WELDED"]
    problems, placed = [], []
    for o in field["obstacles"]:
        low, high = o["minMeters"], o["maxMeters"]
        if any(len(o[key]) != 3 for key in ("minMeters", "maxMeters", "poseMeters", "rpyRadians")):
            problems.append(f"{o['name']}: bounds, pose and rpy need three values each")
            continue
        if any(a >= b for a, b in zip(low, high)):
            problems.append(f"{o['name']}: size is not positive (min {low}, max {high})")
        if o["category"] not in CATEGORIES:
            problems.append(f"{o['name']}: unknown category {o['category']}")
        corners = [
            [v + t for v, t in zip(rotate_rpy(corner, o["rpyRadians"]), o["poseMeters"])]
            for corner in itertools.product(*zip(low, high))
        ]
        axes = list(zip(*corners))
        placed.append((o["name"], (tuple(map(min, axes)), tuple(map(max, axes)))))
    if not any(o["scoringTarget"] for o in field["obstacles"]):
        problems.append("no scoring target")
    if all(o["scoringTarget"] for o in field["obstacles"]):
        problems.append("no solid obstacle")
    problems += check_boxes(placed, size, opts) + check_symmetry(placed, size, opts)
    if opts.rebuilt_2026:
        problems += check_towers(placed, "WELDED")
    return problems


def check_yaps(field: dict[str, Any], opts: Options) -> list[str]:
    size = (field["fieldLengthMeters"], field["fieldWidthMeters"])
    problems = check_size(size, "WELDED", opts)
    ramps, funnels = field["ramps"], field["funnels"]
    if field["variant"] != "WELDED":
        problems.append(f"variant is {field['variant']}, expected WELDED")

    # Every measurement in these blocks has to be above zero. That includes the positions.
    blocks = [("perimeter", field["perimeter"]), ("fuelStaging", field["fuelStaging"])]
    blocks += [(part["name"], part) for part in ramps + funnels]
    for name, block in blocks:
        for key, value in block.items():
            if isinstance(value, (int, float)) and value <= 0:
                problems.append(f"{name}: {key} is {value}, expected more than 0")
    for name, block in blocks:
        if name != "fuelStaging" and block["material"] not in YAPS_MATERIALS:
            problems.append(f"{name}: {block['material']} is not a FieldMaterialPreset")
    for f in funnels:
        if f["rimHeightMeters"] <= f["throatHeightMeters"] or f["topRadiusMeters"] <= f["throatRadiusMeters"]:
            problems.append(f"{f['name']}: the rim has to be higher and wider than the throat")

    def centered(part: dict[str, Any], half_x: float, half_y: float, z: tuple[float, float]) -> Named:
        x, y = part["xCenter"], part["yCenter"]
        return part["name"], ((x - half_x, y - half_y, z[0]), (x + half_x, y + half_y, z[1]))

    obstacles = [(o["name"], (tuple(o["minMeters"]), tuple(o["maxMeters"]))) for o in field["obstacles"]]
    for items in (
        [centered(r, r["lengthX"] / 2, r["widthY"] / 2, (0.0, r["crestHeightMeters"])) for r in ramps],
        [
            centered(f, f["topRadiusMeters"], f["topRadiusMeters"], (f["throatHeightMeters"], f["rimHeightMeters"]))
            for f in funnels
        ],
        obstacles,
    ):
        problems += check_boxes(items, size, opts) + check_symmetry(items, size, opts)
    if opts.rebuilt_2026:
        problems += check_towers(obstacles, "WELDED")
        if len(ramps) != 4 or any(r["material"] != "HDPE" for r in ramps):
            problems.append("expected four HDPE Bumps")
        if len(funnels) != 2:
            problems.append(f"expected two Hub funnels, found {len(funnels)}")
    return problems


CHECKS: dict[str, Callable[[dict[str, Any], Options], list[str]]] = {
    "yaece-season-welded.json": lambda data, opts: check_yaece(data, "WELDED", opts),
    "yaece-season-andymark.json": lambda data, opts: check_yaece(data, "ANDYMARK", opts),
    "navgrid.json": check_navgrid,
    "yacsim-field.json": check_yacsim,
    "yaps-field.json": check_yaps,
}


def verify_artifacts(out_dir: Path, opts: Options = Options()) -> dict[str, list[str]]:
    """Returns the problems found in each exported file."""
    results = {}
    for name, check in CHECKS.items():
        try:
            data = json.loads((out_dir / name).read_text(encoding="utf-8"))
            results[name] = non_finite_numbers(data) or check(data, opts)
        except (OSError, KeyError, TypeError, ValueError, IndexError) as error:
            results[name] = [f"missing or malformed: {type(error).__name__}: {error}"]
    return results


def run(source: Path, out_dir: Path, opts: Options = Options(), **export_args: float) -> dict[str, list[str]]:
    """Exports the field twice, checks that both exports match, and verifies the files."""
    raw = json.loads(source.read_text(encoding="utf-8"))
    spec = raw if "parts" in raw else assembly_to_spec(raw)
    with tempfile.TemporaryDirectory() as tmp:
        spec_path = Path(tmp) / "field_spec.json"
        spec_path.write_text(json.dumps(spec), encoding="utf-8")
        export_all(spec_path, out_dir, **export_args)
        export_all(spec_path, Path(tmp) / "again", **export_args)
        results = verify_artifacts(out_dir, opts)
        for name, problems in results.items():
            if (out_dir / name).read_bytes() != (Path(tmp) / "again" / name).read_bytes():
                problems.append("a second export gave a different file")
    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Export a field offline and check every exported file.")
    parser.add_argument("--input", type=Path, default=DEFAULT_FIXTURE,
                        help="Field spec or saved Onshape assembly. Default: the 2026 mock field.")
    parser.add_argument("--out", type=Path, help="Keep the exported files here. Default: a temporary folder.")
    parser.add_argument("--symmetry", choices=("rotational", "mirror"), default="rotational")
    parser.add_argument("--new-season", action="store_true",
                        help="Skip the checks that only fit 2026 (field size, Towers, Bumps, Hubs).")
    parser.add_argument("--bounds-tolerance", type=float, default=MATCH_TOLERANCE_METERS,
                        help="How far a part may stick out of the field (m). Default: 0.001.")
    parser.add_argument("--min-connected", type=float, default=1.0,
                        help="Share of walkable cells that must be reachable, 0 to 1. Default: 1.")
    parser.add_argument("--node-size", type=float, default=0.25, help="PathPlanner cell size (m).")
    parser.add_argument("--robot-radius", type=float, default=0.45, help="Distance to obstacles (m).")
    args = parser.parse_args(argv)
    opts = Options(args.symmetry, not args.new_season, args.bounds_tolerance, args.min_connected)

    started = time.perf_counter()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            results = run(args.input, args.out or Path(tmp), opts,
                          node_size_meters=args.node_size, robot_radius_meters=args.robot_radius)
    except (OSError, KeyError, TypeError, ValueError, IndexError, ZeroDivisionError) as error:
        print(f"ERROR cannot export {args.input}: {type(error).__name__}: {error}", file=sys.stderr)
        return 2
    for name, problems in results.items():
        print(f"{'FAIL' if problems else 'PASS'} {name}")
        for problem in problems:
            print(f"     {problem}")
    failed = sum(bool(p) for p in results.values())
    print(f"{len(results) - failed} of {len(results)} files passed in {time.perf_counter() - started:.2f} s")
    print("NOTE yaece-season-*.json holds geometry only. YAECE SeasonConfig cannot load it as it is.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
