# SPDX-License-Identifier: LGPL-3.0-or-later
"""Tests for kickoff_dryrun_verify.py. CI runs them with unittest, and pytest finds them too."""

import copy
import json
import math
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

import field_exporter
import kickoff_dryrun_verify as dryrun

HERE = Path(__file__).resolve().parent


class DryRunCase(unittest.TestCase):
    def setUp(self) -> None:
        # Any attempt to open a connection fails the test.
        for target in ("socket.socket.connect", "socket.create_connection", "socket.getaddrinfo"):
            patcher = mock.patch(target, side_effect=AssertionError("network access in a dry run"))
            patcher.start()
            self.addCleanup(patcher.stop)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.assembly = json.loads(dryrun.DEFAULT_FIXTURE.read_text(encoding="utf-8"))

    def run_on(self, source: dict, opts: dryrun.Options = dryrun.Options()) -> dict[str, list[str]]:
        path = self.tmp / "input.json"
        path.write_text(json.dumps(source), encoding="utf-8")
        return dryrun.run(path, self.tmp / "out", opts)

    def exported(self, name: str) -> dict:
        return json.loads((self.tmp / "out" / name).read_text(encoding="utf-8"))

    def assert_problem(self, problems: list[str], text: str) -> None:
        self.assertTrue(any(text in p for p in problems), f"{text!r} not in {problems}")


class MockFieldTest(DryRunCase):
    def test_mock_2026_field_passes_every_check(self) -> None:
        results = self.run_on(self.assembly)
        self.assertEqual(results, {name: [] for name in dryrun.CHECKS})
        self.assertEqual({p.name for p in (self.tmp / "out").iterdir()}, set(dryrun.CHECKS))

    def test_command_line_passes_in_under_ten_seconds(self) -> None:
        started = time.perf_counter()
        done = subprocess.run(
            [sys.executable, str(HERE / "kickoff_dryrun_verify.py"), "--out", str(self.tmp / "kept")],
            capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertLess(time.perf_counter() - started, 10)
        self.assertIn("5 of 5 files passed", done.stdout)
        self.assertTrue((self.tmp / "kept" / "navgrid.json").is_file())

    def test_field_sizes_of_both_variants(self) -> None:
        self.run_on(self.assembly)
        for variant, size in (("welded", (16.540480, 8.069580)), ("andymark", (16.513048, 8.042656))):
            cfg = self.exported(f"yaece-season-{variant}.json")
            self.assertEqual((cfg["fieldLengthMeters"], cfg["fieldWidthMeters"]), size)

    def test_towers_are_at_3_746_and_4_324_with_1_14_reach(self) -> None:
        self.run_on(self.assembly)
        for name in ("yaps-field.json", "yacsim-field.json"):
            towers = {
                dryrun.alliance_of(o["name"]): o
                for o in self.exported(name)["obstacles"] if "tower" in o["name"]
            }
            for alliance, center_y in (("blue", 3.746), ("red", 4.324)):
                low, high = towers[alliance]["minMeters"], towers[alliance]["maxMeters"]
                self.assertAlmostEqual((low[1] + high[1]) / 2, center_y, delta=0.0005)
                self.assertAlmostEqual(high[0] - low[0], 1.14, delta=0.0002)
            self.assertEqual(towers["blue"]["minMeters"][0], 0.0)
            self.assertAlmostEqual(towers["red"]["maxMeters"][0], 16.540480, delta=0.0001)

    def test_default_towers_of_the_exporter_pass_too(self) -> None:
        field = field_exporter.build_yaps_field_manifest("REBUILT_2026", [])
        self.assertEqual(dryrun.check_yaps(field, dryrun.Options()), [])


class InputTest(DryRunCase):
    def test_nested_and_suppressed_instances(self) -> None:
        turn = [0, -1, 0, 5, 1, 0, 0, 2, 0, 0, 1, 0, 0, 0, 0, 1]
        spec = dryrun.assembly_to_spec({
            "rootAssembly": {
                "instances": [{"id": "sub", "type": "Assembly", "name": "Hub <1>"},
                              {"id": "off", "type": "Part", "partId": "p", "name": "x <1>", "suppressed": True}],
                "occurrences": [{"path": ["sub"], "transform": turn}, {"path": ["off"], "transform": turn},
                                {"path": ["sub", "leaf"], "transform": turn}],
            },
            "subAssemblies": [{"instances": [{"id": "leaf", "type": "Part", "partId": "p", "name": "base <12>"}]}],
            "partBoundingBoxes": {"p": {"lowX": 0, "lowY": 0, "lowZ": 0, "highX": 1, "highY": 2, "highZ": 3}},
        })
        self.assertEqual(spec["parts"], [{"name": "base", "minMeters": [3, 2, 0], "maxMeters": [5, 3, 3]}])

    def test_spec_and_assembly_give_the_same_result(self) -> None:
        self.assertEqual(self.run_on(dryrun.assembly_to_spec(self.assembly)), {n: [] for n in dryrun.CHECKS})

    def test_spec_without_field_type_is_off_the_andymark_field(self) -> None:
        del self.assembly["fieldType"]
        results = self.run_on(self.assembly)
        self.assertEqual(results["yaece-season-welded.json"], [])
        self.assert_problem(results["yaece-season-andymark.json"], "outside the")

    def test_andymark_drawing_gives_the_same_welded_field(self) -> None:
        spec = dryrun.assembly_to_spec(self.assembly)
        path = self.tmp / "welded.json"
        path.write_text(json.dumps(spec), encoding="utf-8")
        _, boxes = field_exporter.load_field_spec(path)
        andymark = field_exporter.fit_boxes_to_field(boxes, "WELDED", "ANDYMARK")
        back = field_exporter.fit_boxes_to_field(andymark, "ANDYMARK", "WELDED")
        for before, after in zip(boxes, back, strict=True):
            for a, b in zip(before.min_xyz + before.max_xyz, after.min_xyz + after.max_xyz, strict=True):
                self.assertAlmostEqual(a, b, places=5)

    def test_unknown_field_type_and_missing_file_exit_with_2(self) -> None:
        self.assembly["fieldType"] = "CARPET"
        path = self.tmp / "bad.json"
        path.write_text(json.dumps(self.assembly), encoding="utf-8")
        with mock.patch("sys.stderr"):
            self.assertEqual(dryrun.main(["--input", str(path)]), 2)
            self.assertEqual(dryrun.main(["--input", str(self.tmp / "none.json")]), 2)


class BrokenFieldTest(DryRunCase):
    """The checks have to fail when an exported file is wrong."""

    def setUp(self) -> None:
        super().setUp()
        self.run_on(self.assembly)

    def problems_after(self, name: str, edit) -> list[str]:
        data = copy.deepcopy(self.exported(name))
        edit(data)
        (self.tmp / "out" / name).write_text(json.dumps(data), encoding="utf-8")
        return dryrun.verify_artifacts(self.tmp / "out")[name]

    def test_centered_towers_fail(self) -> None:
        def center(field: dict) -> None:
            for o in field["obstacles"]:
                if "tower" in o["name"]:
                    o["minMeters"][1], o["maxMeters"][1] = 3.40979, 4.65979

        problems = self.problems_after("yaps-field.json", center)
        self.assert_problem(problems, "blue Tower center is y = 4.0348 m, expected 3.7460 m")
        self.assert_problem(problems, "red Tower center is y = 4.0348 m, expected 4.3240 m")

    def test_wrong_tower_reach_fails(self) -> None:
        def shorten(field: dict) -> None:
            next(o for o in field["obstacles"] if "blue_alliance_tower" in o["name"])["maxMeters"][0] = 1.10

        self.assert_problem(self.problems_after("yaps-field.json", shorten), "1.14 m reach")

    def test_unknown_material_fails(self) -> None:
        problems = self.problems_after("yaps-field.json", lambda f: f["ramps"][0].update(material="hdpe"))
        self.assert_problem(problems, "hdpe is not a FieldMaterialPreset")

    def test_zero_size_fails(self) -> None:
        problems = self.problems_after("yaps-field.json", lambda f: f["funnels"][0].update(topRadiusMeters=0))
        self.assert_problem(problems, "topRadiusMeters is 0")

    def test_not_a_number_fails(self) -> None:
        for name in ("yaece-season-welded.json", "yaece-season-andymark.json"):
            problems = self.problems_after(
                name, lambda c: c["staticObstacles"][0]["polygonMeters"][0].__setitem__(0, math.nan))
            self.assert_problem(problems, "not a finite number")

    def test_moved_red_obstacle_fails(self) -> None:
        def move(cfg: dict) -> None:
            for point in next(o for o in cfg["staticObstacles"] if "red_hub" in o["id"])["polygonMeters"]:
                point[1] += 0.01

        self.assert_problem(self.problems_after("yaece-season-andymark.json", move), "no rotational partner")

    def test_wall_across_the_field_fails(self) -> None:
        def wall(nav: dict) -> None:
            for row in nav["grid"]:
                row[33] = True

        self.assert_problem(self.problems_after("navgrid.json", wall), "are cut off")

    def test_inverted_box_and_box_turned_off_the_field_fail(self) -> None:
        def flip(field: dict) -> None:
            o = field["obstacles"][0]
            o["minMeters"], o["maxMeters"] = o["maxMeters"], o["minMeters"]

        self.assert_problem(self.problems_after("yacsim-field.json", flip), "size is not positive")
        turned = self.problems_after(
            "yacsim-field.json", lambda f: f["obstacles"][2].update(rpyRadians=[0, 0, math.pi]))
        self.assert_problem(turned, "outside the")

    def test_missing_file_and_missing_key_fail(self) -> None:
        self.assert_problem(self.problems_after("navgrid.json", lambda n: n.pop("grid")), "KeyError")
        (self.tmp / "out" / "yaps-field.json").unlink()
        self.assert_problem(dryrun.verify_artifacts(self.tmp / "out")["yaps-field.json"], "missing")


class NewSeasonTest(DryRunCase):
    def test_new_season_skips_only_the_2026_checks(self) -> None:
        root = self.assembly["rootAssembly"]
        for inst in root["instances"]:
            inst["name"] = inst["name"].replace("tower", "station")
        opts = dryrun.Options(rebuilt_2026=False)
        self.assertEqual(self.run_on(self.assembly, opts), {name: [] for name in dryrun.CHECKS})
        self.assert_problem(self.run_on(self.assembly)["yacsim-field.json"], "expected one blue Tower, found 0")

    def test_mirror_symmetry(self) -> None:
        items = [("blue_box", ((1.0, 1.0, 0.0), (2.0, 2.0, 1.0))), ("red_box", ((8.0, 1.0, 0.0), (9.0, 2.0, 1.0)))]
        self.assertEqual(dryrun.check_symmetry(items, (10.0, 5.0), dryrun.Options(symmetry="mirror")), [])
        self.assertEqual(len(dryrun.check_symmetry(items, (10.0, 5.0), dryrun.Options())), 2)


if __name__ == "__main__":
    unittest.main()
