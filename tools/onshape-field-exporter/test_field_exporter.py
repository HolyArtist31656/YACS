"""Unit tests for tools/onshape-field-exporter/field_exporter.py."""

import json
import tempfile
import unittest
from pathlib import Path

from field_exporter import (
    FIELD_DIMENSIONS_METERS,
    export_all,
)


HUB_SPEC = {
    "parts": [
        {
            "name": "OBSTACLE_hub",
            "minMeters": [4.0, 3.5, 0.1],
            "maxMeters": [5.2, 4.7, 1.1],
        }
    ],
}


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

    def export(self, spec: dict, **options: object) -> dict[str, dict]:
        with tempfile.TemporaryDirectory() as tmp:
            spec_path = Path(tmp) / "field_spec.json"
            spec_path.write_text(json.dumps(spec), encoding="utf-8")
            outputs = export_all(spec_path, Path(tmp) / "out", **options)
            return {k: json.loads(p.read_text(encoding="utf-8")) for k, p in outputs.items()}

    def test_yacsim_field_is_centered_with_x_toward_the_blue_wall(self) -> None:
        field = self.export(HUB_SPEC)["yacsim_field"]
        length, width = FIELD_DIMENSIONS_METERS["WELDED"]
        self.assertEqual(field["fieldOrigin"], "CENTER_RED")
        self.assertEqual((field["fieldLengthMeters"], field["fieldWidthMeters"]), (length, width))
        hub = field["obstacles"][0]
        self.assertEqual(
            hub["minMeters"], [round(length / 2 - 5.2, 4), round(width / 2 - 4.7, 4), 0.1]
        )
        self.assertEqual(
            hub["maxMeters"], [round(length / 2 - 4.0, 4), round(width / 2 - 3.5, 4), 1.1]
        )
        self.assertGreater(hub["minMeters"][0], 0.0)  # the blue half has X above 0

    def test_field_type_moves_the_center(self) -> None:
        length, _ = FIELD_DIMENSIONS_METERS["ANDYMARK"]
        field = self.export(HUB_SPEC, field_type="ANDYMARK")["yacsim_field"]
        self.assertEqual(field["fieldLengthMeters"], length)
        self.assertEqual(field["obstacles"][0]["maxMeters"][0], round(length / 2 - 4.0, 4))

    def test_blue_option_keeps_the_numbers_of_the_spec(self) -> None:
        field = self.export(HUB_SPEC, field_origin="BLUE")["yacsim_field"]
        self.assertEqual(field["fieldOrigin"], "BLUE")
        self.assertEqual(field["obstacles"][0]["minMeters"], [4.0, 3.5, 0.1])
        self.assertEqual(field["obstacles"][0]["maxMeters"], [5.2, 4.7, 1.1])

    def test_centered_spec_gives_the_same_files_as_the_blue_spec(self) -> None:
        length, width = FIELD_DIMENSIONS_METERS["WELDED"]
        centered = {
            "fieldOrigin": "CENTER_RED",
            "parts": [
                {
                    "name": "OBSTACLE_hub",
                    "minMeters": [length / 2 - 5.2, width / 2 - 4.7, 0.1],
                    "maxMeters": [length / 2 - 4.0, width / 2 - 3.5, 1.1],
                }
            ],
        }
        blue_files, centered_files = self.export(HUB_SPEC), self.export(centered)
        for name in ("yacsim_field", "yaece_welded"):
            self.assertEqual(
                blue_files[name].get("obstacles", blue_files[name].get("staticObstacles")),
                centered_files[name].get("obstacles", centered_files[name].get("staticObstacles")),
            )
        yaps_box = centered_files["yaps_field"]["obstacles"][0]
        for got, expected in zip(yaps_box["minMeters"], [4.0, 3.5, 0.1]):
            self.assertAlmostEqual(got, expected, places=9)

    def test_unknown_origins_are_refused(self) -> None:
        with self.assertRaisesRegex(ValueError, "fieldOrigin"):
            self.export({**HUB_SPEC, "fieldOrigin": "CENTER"})
        with self.assertRaisesRegex(ValueError, "fieldOrigin"):
            self.export(HUB_SPEC, field_origin="blue")


if __name__ == "__main__":
    unittest.main()
