# SPDX-License-Identifier: LGPL-3.0-or-later
"""Unit tests for tools/onshape-field-exporter/field_exporter.py."""

import json
import tempfile
import unittest
from pathlib import Path

from field_exporter import (
    FIELD_DIMENSIONS_METERS,
    FieldBox3d,
    build_yaps_field_manifest,
    export_all,
)


class YapsFieldParityTest(unittest.TestCase):
    def test_bumps_are_hdpe(self) -> None:
        ramps = build_yaps_field_manifest("REBUILT_2026", [])["ramps"]
        self.assertEqual([r["material"] for r in ramps], ["HDPE"] * 4)

    def test_welded_field_has_exact_size_and_symmetric_parts(self) -> None:
        field = build_yaps_field_manifest("REBUILT_2026", [])
        self.assertEqual((field["fieldLengthMeters"], field["fieldWidthMeters"]), (16.540480, 8.069580))
        for blue, red in (field["funnels"], field["ramps"][0::2], field["ramps"][1::2]):
            self.assertAlmostEqual(blue["xCenter"] + red["xCenter"], 16.540480, places=6)
        self.assertAlmostEqual(field["funnels"][0]["yCenter"], 8.069580 / 2, places=6)

    def test_towers_have_the_size_of_the_yaece_season_file(self) -> None:
        blue, red = build_yaps_field_manifest("REBUILT_2026", [])["obstacles"]
        # blue_tower_structure in season_2026_rebuilt.json: 1.14 m reach, 1.25 m wide, 1.988 m high.
        for tower in (blue, red):
            size = [high - low for low, high in zip(tower["minMeters"], tower["maxMeters"])]
            for actual, expected in zip(size, [1.14, 1.25, 1.988], strict=True):
                self.assertAlmostEqual(actual, expected, places=6)
            self.assertEqual(tower["minMeters"][2], 0.0)
        self.assertEqual(blue["minMeters"][0], 0.0)
        self.assertAlmostEqual(red["minMeters"][0], 16.540480 - 1.14, places=6)
        self.assertEqual(red["maxMeters"][0], 16.540480)

    def test_towers_are_centered_on_their_april_tags(self) -> None:
        blue, red = build_yaps_field_manifest("REBUILT_2026", [])["obstacles"]
        # Distance to the middle of the field in the official 2026 welded tag table, in inches:
        # tag 31 (blue) 11.369582677165 and tag 15 (red) 11.380417322835.
        tag_31_y = 8.069580 / 2 - 11.369582677165 * 0.0254
        tag_15_y = 8.069580 / 2 + 11.380417322835 * 0.0254
        for tower, tag_y, rounded_y in ((blue, tag_31_y, 3.746), (red, tag_15_y, 4.324)):
            center_y = (tower["minMeters"][1] + tower["maxMeters"][1]) / 2
            self.assertAlmostEqual(center_y, tag_y, delta=0.0002)
            self.assertAlmostEqual(center_y, rounded_y, delta=0.0005)

    def test_towers_are_half_turn_images_of_each_other(self) -> None:
        blue, red = build_yaps_field_manifest("REBUILT_2026", [])["obstacles"]
        for axis, size in enumerate((16.540480, 8.069580)):
            self.assertAlmostEqual(blue["minMeters"][axis] + red["maxMeters"][axis], size, places=6)
            self.assertAlmostEqual(blue["maxMeters"][axis] + red["minMeters"][axis], size, places=6)

    def test_towers_of_the_cad_spec_replace_the_default_ones(self) -> None:
        cad = FieldBox3d("OBSTACLE_blue_tower", "OBSTACLE", (0.0, 3.4, 0.0), (1.1, 4.6, 2.0))
        obstacles = build_yaps_field_manifest("REBUILT_2026", [cad])["obstacles"]
        self.assertEqual([o["name"] for o in obstacles], ["OBSTACLE_blue_tower"])


class FieldExporterTest(unittest.TestCase):
    def test_exports_andymark_welded_navgrid_and_yacsim_field(self) -> None:
        spec = {
            "seasonName": "REBUILT_2026",
            "parts": [
                {
                    "name": "OBSTACLE_blue_hub_base",
                    "minMeters": [4.0, 3.5, 0.0],
                    "maxMeters": [5.2, 4.7, 1.1],
                },
                {
                    "name": "SCORING_SITE_blue_hub_opening",
                    "minMeters": [4.2, 3.7, 2.0],
                    "maxMeters": [5.0, 4.5, 2.4],
                },
                {
                    "name": "TRENCH_overhead_bar",
                    "minMeters": [7.5, 0.0, 0.70],
                    "maxMeters": [8.5, 1.5, 0.90],
                },
                {
                    "name": "NO_ENTRY_opponent_zone",
                    "minMeters": [14.0, 0.0, 0.0],
                    "maxMeters": [16.5, 3.0, 1.0],
                },
            ],
        }
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            spec_path = tmp_path / "field_spec.json"
            spec_path.write_text(json.dumps(spec), encoding="utf-8")
            out_dir = tmp_path / "out"

            outputs = export_all(spec_path, out_dir, node_size_meters=0.5, robot_radius_meters=0.4)
            self.assertEqual(
                set(outputs.keys()),
                {"yaece_andymark", "yaece_welded", "navgrid", "yacsim_field", "yaps_field"},
            )

            am = json.loads(outputs["yaece_andymark"].read_text(encoding="utf-8"))
            wd = json.loads(outputs["yaece_welded"].read_text(encoding="utf-8"))
            self.assertAlmostEqual(am["fieldLengthMeters"], FIELD_DIMENSIONS_METERS["ANDYMARK"][0], places=4)
            self.assertAlmostEqual(wd["fieldLengthMeters"], FIELD_DIMENSIONS_METERS["WELDED"][0], places=4)
            self.assertEqual(len(am["staticObstacles"]), 1)
            self.assertEqual(len(am["scoringSites"]), 1)
            self.assertEqual(len(am["trenchZones"]), 1)
            self.assertEqual(len(am["noEntryZones"]), 1)

            nav = json.loads(outputs["navgrid"].read_text(encoding="utf-8"))
            self.assertEqual(nav["nodeSizeMeters"], 0.5)
            # Cell covering blue_hub_base center (4.6, 4.1) must be blocked
            self.assertTrue(nav["grid"][8][9])
            # Open midfield cell (1.0, 1.0) must be clear
            self.assertFalse(nav["grid"][2][2])

            yf = json.loads(outputs["yacsim_field"].read_text(encoding="utf-8"))
            self.assertEqual(len(yf["obstacles"]), 4)
            targets = [o for o in yf["obstacles"] if o["scoringTarget"]]
            self.assertEqual(len(targets), 1)
            self.assertEqual(targets[0]["name"], "SCORING_SITE_blue_hub_opening")


if __name__ == "__main__":
    unittest.main()
