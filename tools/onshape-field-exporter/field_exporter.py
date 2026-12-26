#!/usr/bin/env python3
"""Onshape / CAD-to-Field Exporter for YACSim, YAECE, and PathPlanner.

Single CAD source of truth producing:
  1. YAECE SeasonConfig JSON (both ANDYMARK and WELDED field dimension variants)
  2. PathPlanner deploy/pathplanner/navgrid.json (2D inflated occupancy grid)
  3. YACSim 3D Field OBB manifest (yacsim-field.json) for ProjectilePhysicsSim

The spec is measured from the blue corner unless it says "fieldOrigin": "CENTER_RED".
yacsim-field.json is written from the center of the field, as in WPILib 2027. The files
for YAECE, PathPlanner and YAPS are always written from the blue corner.

Zero third-party Python dependencies required (pure Python 3.10+ stdlib).
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

# Verified 2026 REBUILT Andymark vs. Welded field dimensions (in meters)
FIELD_DIMENSIONS_METERS: dict[str, tuple[float, float]] = {
    "ANDYMARK": (16.513048, 8.042656),  # 54 ft + 2.12 in x 26 ft + 4.64 in
    "WELDED": (16.540480, 8.069580),    # 54 ft + 3.20 in x 26 ft + 5.70 in
}

# CENTER_RED: center of the field, +X toward the blue wall (WPILib 2027).
# BLUE: right-hand corner of the blue wall, +X toward the red wall (WPILib up to 2026).
FIELD_ORIGINS = ("CENTER_RED", "BLUE")


@dataclass(frozen=True)
class FieldBox3d:
    name: str
    category: str  # OBSTACLE | NO_ENTRY | TRENCH | SCORING_TARGET
    min_xyz: tuple[float, float, float]
    max_xyz: tuple[float, float, float]
    scoring_target: bool = False


def inflate_rect_2d(
    min_x: float, min_y: float, max_x: float, max_y: float, margin: float
) -> list[list[float]]:
    """Returns a CCW 2D rectangle polygon inflated by `margin` meters on each side."""
    x0 = min_x - margin
    y0 = min_y - margin
    x1 = max_x + margin
    y1 = max_y + margin
    return [[round(x0, 4), round(y0, 4)], [round(x1, 4), round(y0, 4)],
            [round(x1, 4), round(y1, 4)], [round(x0, 4), round(y1, 4)]]


def intersects_height_band(box: FieldBox3d, z_min: float, z_max: float) -> bool:
    return box.max_xyz[2] >= z_min and box.min_xyz[2] <= z_max


def require_choice(value: Any, choices: tuple[str, ...] | dict[str, Any], what: str) -> str:
    if value not in choices:
        raise ValueError(f"Unknown {what} {value!r}. Use one of: {', '.join(choices)}.")
    return str(value)


def swap_field_origin(boxes: list[FieldBox3d], field_type: str) -> list[FieldBox3d]:
    """Converts boxes between BLUE and CENTER_RED. The same half turn works in both directions."""
    length_m, width_m = FIELD_DIMENSIONS_METERS[field_type]
    mid_x, mid_y = length_m / 2.0, width_m / 2.0
    return [
        replace(
            b,
            min_xyz=(mid_x - b.max_xyz[0], mid_y - b.max_xyz[1], b.min_xyz[2]),
            max_xyz=(mid_x - b.min_xyz[0], mid_y - b.min_xyz[1], b.max_xyz[2]),
        )
        for b in boxes
    ]


def classify_part_name(name: str) -> tuple[str, bool]:
    upper = name.upper()
    if upper.startswith("SCORING_SITE_") or "TARGET" in upper or "HUB_OPENING" in upper:
        return ("SCORING_TARGET", True)
    if upper.startswith("NO_ENTRY_") or "RESTRICTED" in upper:
        return ("NO_ENTRY", False)
    if upper.startswith("TRENCH_") or "OVERHEAD" in upper:
        return ("TRENCH", False)
    return ("OBSTACLE", False)


def load_field_spec(spec_path: Path) -> tuple[str, str, list[FieldBox3d]]:
    """Loads a field geometry JSON spec. Returns the season name, the origin and the boxes."""
    raw = json.loads(spec_path.read_text(encoding="utf-8"))
    season_name = str(raw.get("seasonName", spec_path.stem))
    origin = require_choice(raw.get("fieldOrigin", "BLUE"), FIELD_ORIGINS, "fieldOrigin")
    boxes: list[FieldBox3d] = []
    for item in raw.get("parts", []):
        name = str(item["name"])
        default_cat, default_target = classify_part_name(name)
        cat = str(item.get("category", default_cat)).upper()
        is_target = bool(item.get("scoringTarget", default_target or cat == "SCORING_TARGET"))
        mn = tuple(float(v) for v in item["minMeters"])
        mx = tuple(float(v) for v in item["maxMeters"])
        boxes.append(FieldBox3d(name=name, category=cat, min_xyz=mn, max_xyz=mx, scoring_target=is_target))
    return season_name, origin, boxes


def build_yaece_season_config(
    season_name: str,
    field_type: str,
    boxes: list[FieldBox3d],
    chassis_z_band: tuple[float, float] = (0.05, 1.20),
    trench_z_band: tuple[float, float] = (0.55, 1.50),
    robot_radius_meters: float = 0.0,
) -> dict[str, Any]:
    length_m, width_m = FIELD_DIMENSIONS_METERS[field_type]
    static_obstacles = []
    no_entry_zones = []
    trench_zones = []
    scoring_sites = []

    for b in boxes:
        if b.scoring_target:
            cx = (b.min_xyz[0] + b.max_xyz[0]) * 0.5
            cy = (b.min_xyz[1] + b.max_xyz[1]) * 0.5
            cz = (b.min_xyz[2] + b.max_xyz[2]) * 0.5
            scoring_sites.append({
                "id": b.name,
                "targetMeters": [round(cx, 4), round(cy, 4), round(cz, 4)],
                "boundsMinMeters": [round(v, 4) for v in b.min_xyz],
                "boundsMaxMeters": [round(v, 4) for v in b.max_xyz],
            })
        elif b.category == "NO_ENTRY":
            no_entry_zones.append({
                "id": b.name,
                "polygonMeters": inflate_rect_2d(
                    b.min_xyz[0], b.min_xyz[1], b.max_xyz[0], b.max_xyz[1], robot_radius_meters
                ),
            })
        elif b.category == "TRENCH" and intersects_height_band(b, trench_z_band[0], trench_z_band[1]):
            trench_zones.append({
                "id": b.name,
                "clearanceHeightMeters": round(b.min_xyz[2], 4),
                "polygonMeters": inflate_rect_2d(
                    b.min_xyz[0], b.min_xyz[1], b.max_xyz[0], b.max_xyz[1], 0.0
                ),
            })
        elif intersects_height_band(b, chassis_z_band[0], chassis_z_band[1]):
            static_obstacles.append({
                "id": b.name,
                "polygonMeters": inflate_rect_2d(
                    b.min_xyz[0], b.min_xyz[1], b.max_xyz[0], b.max_xyz[1], robot_radius_meters
                ),
                "minZMeters": round(b.min_xyz[2], 4),
                "maxZMeters": round(b.max_xyz[2], 4),
            })

    return {
        "schemaVersion": "1.0",
        "seasonName": season_name,
        "fieldType": field_type,
        "fieldLengthMeters": round(length_m, 6),
        "fieldWidthMeters": round(width_m, 6),
        "staticObstacles": static_obstacles,
        "noEntryZones": no_entry_zones,
        "trenchZones": trench_zones,
        "scoringSites": scoring_sites,
    }


def build_pathplanner_navgrid(
    field_type: str,
    boxes: list[FieldBox3d],
    node_size_meters: float = 0.25,
    robot_radius_meters: float = 0.45,
    chassis_z_band: tuple[float, float] = (0.05, 1.20),
) -> dict[str, Any]:
    length_m, width_m = FIELD_DIMENSIONS_METERS[field_type]
    cols = int(math.ceil(length_m / node_size_meters))
    rows = int(math.ceil(width_m / node_size_meters))

    blocking = [
        b for b in boxes
        if not b.scoring_target
        and b.category in {"OBSTACLE", "NO_ENTRY"}
        and intersects_height_band(b, chassis_z_band[0], chassis_z_band[1])
    ]

    grid: list[list[bool]] = []
    for r in range(rows):
        cy = (r + 0.5) * node_size_meters
        row_cells: list[bool] = []
        for c in range(cols):
            cx = (c + 0.5) * node_size_meters
            blocked = False
            for b in blocking:
                if (
                    b.min_xyz[0] - robot_radius_meters <= cx <= b.max_xyz[0] + robot_radius_meters
                    and b.min_xyz[1] - robot_radius_meters <= cy <= b.max_xyz[1] + robot_radius_meters
                ):
                    blocked = True
                    break
            row_cells.append(blocked)
        grid.append(row_cells)

    return {
        "field_size": {"x": round(length_m, 4), "y": round(width_m, 4)},
        "nodeSizeMeters": node_size_meters,
        "grid": grid,
    }


def build_yacsim_field_manifest(
    season_name: str,
    blue_boxes: list[FieldBox3d],
    field_origin: str = "CENTER_RED",
    field_type: str = "WELDED",
) -> dict[str, Any]:
    require_choice(field_origin, FIELD_ORIGINS, "fieldOrigin")
    length_m, width_m = FIELD_DIMENSIONS_METERS[field_type]
    boxes = blue_boxes if field_origin == "BLUE" else swap_field_origin(blue_boxes, field_type)
    return {
        "schemaVersion": "1.0",
        "seasonName": season_name,
        "fieldOrigin": field_origin,
        "fieldLengthMeters": round(length_m, 6),
        "fieldWidthMeters": round(width_m, 6),
        "obstacles": [
            {
                "name": b.name,
                "category": b.category,
                "scoringTarget": b.scoring_target,
                "minMeters": [round(v, 4) for v in b.min_xyz],
                "maxMeters": [round(v, 4) for v in b.max_xyz],
                "poseMeters": [0.0, 0.0, 0.0],
                "rpyRadians": [0.0, 0.0, 0.0],
            }
            for b in boxes
        ],
    }



def build_yaps_field_manifest(season_name: str, boxes: list[FieldBox3d], variant: str = "WELDED") -> dict[str, Any]:
    L, W = FIELD_DIMENSIONS_METERS[variant]
    ramps = [
        {"name": "blue_south_bump", "xCenter": 4.62, "yCenter": 2.38, "lengthX": 1.12, "widthY": 1.85, "crestHeightMeters": 0.165, "material": "PLYWOOD_BUMP"},
        {"name": "blue_north_bump", "xCenter": 4.62, "yCenter": 5.69, "lengthX": 1.12, "widthY": 1.85, "crestHeightMeters": 0.165, "material": "PLYWOOD_BUMP"},
        {"name": "red_south_bump", "xCenter": round(L - 4.62, 3), "yCenter": 2.38, "lengthX": 1.12, "widthY": 1.85, "crestHeightMeters": 0.165, "material": "PLYWOOD_BUMP"},
        {"name": "red_north_bump", "xCenter": round(L - 4.62, 3), "yCenter": 5.69, "lengthX": 1.12, "widthY": 1.85, "crestHeightMeters": 0.165, "material": "PLYWOOD_BUMP"},
    ]
    funnels = [
        {"name": "blue_hub_funnel", "alliance": "BLUE", "xCenter": 4.62, "yCenter": round(W * 0.5, 3), "rimHeightMeters": 1.83, "throatHeightMeters": 1.25, "topRadiusMeters": 0.54, "throatRadiusMeters": 0.26, "panelStiffnessNmPerRad": 220.0, "panelDampingNmsPerRad": 12.0, "material": "POLYCARBONATE"},
        {"name": "red_hub_funnel", "alliance": "RED", "xCenter": round(L - 4.62, 3), "yCenter": round(W * 0.5, 3), "rimHeightMeters": 1.83, "throatHeightMeters": 1.25, "topRadiusMeters": 0.54, "throatRadiusMeters": 0.26, "panelStiffnessNmPerRad": 220.0, "panelDampingNmsPerRad": 12.0, "material": "POLYCARBONATE"},
    ]
    return {
        "schemaVersion": "1.0", "seasonName": season_name, "variant": variant,
        "fieldLengthMeters": L, "fieldWidthMeters": W,
        "perimeter": {"allianceWallHeightMeters": 2.13, "sideWallHeightMeters": 0.51, "panelStiffnessNPerM": 18000.0, "panelDampingNsPerM": 900.0, "maxFlexMeters": 0.06, "material": "POLYCARBONATE"},
        "ramps": ramps, "funnels": funnels,
        "fuelStaging": {"neutralCols": 10, "neutralRows": 12, "spacingMeters": 0.165, "blueDepotCount": 24, "redDepotCount": 24},
        "obstacles": [{"name": b.name, "minMeters": list(b.min_xyz), "maxMeters": list(b.max_xyz)} for b in boxes if b.category == "OBSTACLE"],
    }

def export_all(
    spec_path: Path,
    out_dir: Path,
    node_size_meters: float = 0.25,
    robot_radius_meters: float = 0.45,
    field_origin: str = "CENTER_RED",
    field_type: str = "WELDED",
) -> dict[str, Path]:
    require_choice(field_origin, FIELD_ORIGINS, "fieldOrigin")
    require_choice(field_type, FIELD_DIMENSIONS_METERS, "field type")
    season_name, spec_origin, spec_boxes = load_field_spec(spec_path)
    # The two field sizes have different centers, so convert a centered spec once per size.
    blue_boxes = {
        t: spec_boxes if spec_origin == "BLUE" else swap_field_origin(spec_boxes, t)
        for t in FIELD_DIMENSIONS_METERS
    }
    out_dir.mkdir(parents=True, exist_ok=True)
    outputs: dict[str, Path] = {}

    for variant, boxes in blue_boxes.items():
        season_cfg = build_yaece_season_config(
            season_name, variant, boxes, robot_radius_meters=0.0
        )
        p_season = out_dir / f"yaece-season-{variant.lower()}.json"
        p_season.write_text(json.dumps(season_cfg, indent=2) + "\n", encoding="utf-8")
        outputs[f"yaece_{variant.lower()}"] = p_season

    navgrid = build_pathplanner_navgrid(
        "ANDYMARK", blue_boxes["ANDYMARK"], node_size_meters=node_size_meters, robot_radius_meters=robot_radius_meters
    )
    p_nav = out_dir / "navgrid.json"
    p_nav.write_text(json.dumps(navgrid, indent=2) + "\n", encoding="utf-8")
    outputs["navgrid"] = p_nav

    yacsim_field = build_yacsim_field_manifest(
        season_name, blue_boxes[field_type], field_origin, field_type
    )
    p_field = out_dir / "yacsim-field.json"
    p_field.write_text(json.dumps(yacsim_field, indent=2) + "\n", encoding="utf-8")
    outputs["yacsim_field"] = p_field
    p_yaps = out_dir / "yaps-field.json"
    p_yaps.write_text(json.dumps(build_yaps_field_manifest(season_name, blue_boxes["WELDED"]), indent=2) + "\n", encoding="utf-8")
    outputs["yaps_field"] = p_yaps
    return outputs


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Export Onshape/CAD field geometry to YAECE SeasonConfig, PathPlanner navgrid.json, and YACSim 3D field OBBs."
    )
    parser.add_argument("--spec", required=True, type=Path, help="Input field geometry JSON spec.")
    parser.add_argument("--out", required=True, type=Path, help="Output directory.")
    parser.add_argument("--node-size", type=float, default=0.25, help="PathPlanner navgrid cell size (m).")
    parser.add_argument("--robot-radius", type=float, default=0.45, help="Robot inflation radius for navgrid (m).")
    parser.add_argument("--field-origin", choices=FIELD_ORIGINS, default="CENTER_RED", help="Origin of yacsim-field.json.")
    parser.add_argument("--field-type", choices=tuple(FIELD_DIMENSIONS_METERS), default="WELDED", help="Field size of yacsim-field.json.")
    args = parser.parse_args()
    outputs = export_all(
        args.spec, args.out, args.node_size, args.robot_radius, args.field_origin, args.field_type
    )
    for k, v in outputs.items():
        print(f"Wrote {k}: {v}")


if __name__ == "__main__":
    main()
