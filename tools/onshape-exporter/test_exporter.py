# SPDX-License-Identifier: LGPL-3.0-or-later
"""Unit tests for YACSim Phase 2 Onshape Exporter, SE(3) Anchor Solver & Roller GLB Generator."""

from __future__ import annotations

import contextlib
import io
import json
import math
import struct
import tempfile
import unittest
from pathlib import Path

from se3_math import (
    GLTF_YUP_TO_NWU_R,
    compose_advantagescope_rotations,
    compute_zeroed_transform,
    mat3_from_mat4,
    mat3_to_rpy_radians,
    mat3_mul,
    mat4_mul,
    rot_axis_deg,
)
from yacsim_onshape_exporter import (
    OnshapeRestClient,
    augment_manifest_with_roller_meshes,
    build_manifest_from_onshape_payloads,
    list_actuated_mates,
    parse_onshape_url,
    parse_rename_map,
    validate_inertia_tensor,
)

DARWIN_URL = (
    "https://cad.onshape.com/documents/2da573df9d139d7a1e0f08a8/"
    "w/5266e52966df9f56fcb472f0/e/15a6a42133f059b818ad5264"
)


def pose(x: float, y: float, z: float, r: list | None = None) -> list[float]:
    r = r or [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    return [*r[0], x, *r[1], y, *r[2], z, 0, 0, 0, 1]


def revolute(name: str, parent: list[str], child: list[str], origin: list[float]) -> dict:
    return {
        "id": name,
        "featureType": "mate",
        "featureData": {
            "name": name,
            "mateType": "REVOLUTE",
            "minLimit": -1.0,
            "maxLimit": 1.0,
            "matedEntities": [
                {"matedOccurrence": parent, "matedCS": {"origin": origin, "zAxis": [0, 0, 1]}},
                {"matedOccurrence": child},
            ],
        },
    }


def assembly_instance(inst_id: str, name: str, element: str) -> dict:
    return {"id": inst_id, "name": name, "type": "Assembly", "documentId": "doc", "elementId": element}


def turret_robot() -> dict:
    """Chassis -> Turret subassembly -> Hood subassembly -> Flap, each mate in its own assembly."""
    return {
        "rootAssembly": {
            "instances": [{"id": "c", "name": "Frame"}, assembly_instance("t", "TurretAsm <1>", "turret")],
            "occurrences": [
                {"path": ["c"], "transform": pose(0, 0, 0)},
                {"path": ["t"], "transform": pose(0.1, 0, 0.4)},
                {"path": ["t", "plate"], "transform": pose(0.1, 0, 0.4)},
                {"path": ["t", "h"], "transform": pose(0.2, 0, 0.5)},
                {"path": ["t", "h", "side"], "transform": pose(0.2, 0, 0.5)},
                {"path": ["t", "h", "flap"], "transform": pose(0.2, 0.05, 0.6)},
            ],
            "features": [revolute("Turret", ["c"], ["t", "plate"], [0.1, 0, 0.4])],
        },
        "subAssemblies": [
            {
                "documentId": "doc",
                "elementId": "turret",
                "instances": [{"id": "plate", "name": "Plate"}, assembly_instance("h", "HoodAsm", "hood")],
                "features": [revolute("Hood", ["plate"], ["h"], [0.1, 0, 0.1])],
            },
            {
                "documentId": "doc",
                "elementId": "hood",
                "instances": [{"id": "side", "name": "Side"}, {"id": "flap", "name": "Flap"}],
                "features": [revolute("Flap", ["side"], ["flap"], [0, 0.05, 0.1])],
            },
        ],
    }


def swerve_robot() -> dict:
    """Two placements of one module assembly, each with a Steer mate and a camera."""
    instances = [assembly_instance("fl", "Module FL", "module"), assembly_instance("fr", "Module FR", "module")]
    occurrences = []
    for inst_id, y in (("fl", 0.3), ("fr", -0.3)):
        occurrences += [
            {"path": [inst_id], "transform": pose(0.3, y, 0)},
            {"path": [inst_id, "base"], "transform": pose(0.3, y, 0)},
            {"path": [inst_id, "fork"], "transform": pose(0.3, y, 0.05)},
            {"path": [inst_id, "cam"], "transform": pose(0.3, y, 0.2)},
        ]
    return {
        "rootAssembly": {"instances": instances, "occurrences": occurrences, "features": []},
        "subAssemblies": [
            {
                "documentId": "doc",
                "elementId": "module",
                "instances": [
                    {"id": "base", "name": "Base"},
                    {"id": "fork", "name": "Fork"},
                    {"id": "cam", "name": "cam_ov9281"},
                ],
                "features": [
                    revolute("Steer", ["base"], ["fork"], [0, 0, 0.05]),
                    {
                        "featureType": "mateConnector",
                        "featureData": {
                            "name": "cam_ov9281",
                            "occurrence": ["cam"],
                            "mateConnectorCS": {"origin": [0.01, 0, 0], "xAxis": [1, 0, 0], "zAxis": [0, 0, 1]},
                        },
                    },
                ],
            }
        ],
    }


def build(asm_def: dict, **options: object) -> dict:
    return build_manifest_from_onshape_payloads(
        "TestBot", DARWIN_URL, asm_def, generate_roller_meshes=False, **options
    )


class NestedSubassemblyTest(unittest.TestCase):
    def test_finds_mates_at_every_depth_and_chains_their_parents(self) -> None:
        joints = {j["name"]: j for j in build(turret_robot())["joints"]}
        self.assertEqual(
            {name: j["parentLink"] for name, j in joints.items()},
            {"Turret": "Chassis", "Hood": "Turret", "Flap": "Hood"},
        )

    def test_nested_joint_origins_are_relative_to_the_parent_joint(self) -> None:
        joints = {j["name"]: j for j in build(turret_robot())["joints"]}
        self.assertEqual(joints["Turret"]["originMeters"], [0.1, 0.0, 0.4])
        # Hood pivot: (0.2, 0, 0.5) on the robot. Flap pivot: (0.2, 0.05, 0.6).
        self.assertEqual(joints["Hood"]["originMeters"], [0.1, 0.0, 0.1])
        self.assertEqual(joints["Flap"]["originMeters"], [0.0, 0.05, 0.1])

    def test_repeated_subassembly_gets_unique_links_at_its_own_position(self) -> None:
        joints = {j["name"]: j["originMeters"] for j in build(swerve_robot())["joints"]}
        self.assertEqual(
            joints,
            {"Module_FL_Steer": [0.3, 0.3, 0.05], "Module_FR_Steer": [0.3, -0.3, 0.05]},
        )

    def test_rename_accepts_the_name_with_its_subassembly(self) -> None:
        manifest = build(swerve_robot(), rename_map=parse_rename_map("Module_FR_Steer=FrontRight"))
        self.assertEqual({j["name"] for j in manifest["joints"]}, {"Steer", "FrontRight"})

    def test_repeated_subassembly_exports_one_camera_per_placement(self) -> None:
        cameras = {c["name"]: c["position"] for c in build(swerve_robot())["cameras"]}
        self.assertEqual(
            cameras, {"ov9281": [0.31, 0.3, 0.2], "Module_FR_ov9281": [0.31, -0.3, 0.2]}
        )

    def test_suppressed_subassembly_and_mate_are_skipped(self) -> None:
        asm_def = swerve_robot()
        asm_def["rootAssembly"]["instances"][1]["suppressed"] = True
        self.assertEqual([j["name"] for j in build(asm_def)["joints"]], ["Steer"])
        asm_def["subAssemblies"][0]["features"][0]["suppressed"] = True
        self.assertEqual(build(asm_def)["joints"], [])

    def test_closed_linkage_does_not_create_a_parent_loop(self) -> None:
        asm_def = {
            "rootAssembly": {
                "instances": [{"id": "a", "name": "A"}, {"id": "b", "name": "B"}],
                "features": [
                    revolute("First", ["b"], ["a"], [0, 0, 0]),
                    revolute("Second", ["a"], ["b"], [0, 0, 0]),
                ],
            }
        }
        parents = {j["name"]: j["parentLink"] for j in build(asm_def)["joints"]}
        self.assertEqual(parents, {"First": "Second", "Second": "Chassis"})

    def test_subassembly_name_does_not_turn_an_arm_into_a_roller(self) -> None:
        asm_def = swerve_robot()
        for inst in asm_def["rootAssembly"]["instances"]:
            inst["name"] = inst["name"].replace("Module", "Shooter")
        self.assertEqual({j["type"] for j in build(asm_def)["joints"]}, {"revolute"})

    def test_mate_list_includes_nested_mates_with_their_assembly(self) -> None:
        rows = {r["mateName"]: r for r in list_actuated_mates(turret_robot())}
        self.assertEqual(rows["Turret"]["assemblyPath"], "")
        self.assertEqual(rows["Flap"]["assemblyPath"], "TurretAsm_1_HoodAsm")
        self.assertEqual(rows["Flap"]["originMeters"], [0.2, 0.05, 0.6])


TENSOR = {"ixxKgM2": 0.02, "iyyKgM2": 0.03, "izzKgM2": 0.04, "ixyKgM2": -0.004, "ixzKgM2": 0.002, "iyzKgM2": -0.001}


def mass_properties(tensor: dict = TENSOR) -> dict:
    xx, yy, zz, xy, xz, yz = (tensor[k] for k in TENSOR)
    return {
        "mass": [2.0],
        "volume": [0.001],
        "centroid": [0.1, 0.0, 0.02],
        "inertia": [xx, xy, xz, xy, yy, yz, xz, yz, zz],
    }


class InertiaExportTest(unittest.TestCase):
    def test_links_and_chassis_keep_six_signed_components(self) -> None:
        manifest = build(turret_robot(), mass_props=mass_properties(), link_mass_props=lambda _: mass_properties())
        for link in [manifest["chassis"], *manifest["links"]]:
            for key, expected in TENSOR.items():
                self.assertAlmostEqual(link["massProperties"][key], expected, places=12, msg=link["name"])

    def test_mass_belongs_to_the_instance_that_moves(self) -> None:
        measured = []
        build(turret_robot(), link_mass_props=lambda inst: measured.append(inst["name"]))
        # Only parts are measured. A subassembly would include the links that it carries.
        self.assertEqual(sorted(measured), ["Flap", "Frame", "Plate", "Side"])

    def test_tensor_and_center_of_mass_are_turned_into_robot_axes(self) -> None:
        asm_def = turret_robot()
        for occurrence in asm_def["rootAssembly"]["occurrences"][1:3]:
            occurrence["transform"] = pose(0.1, 0, 0.4, rot_axis_deg("z", 90.0))
        props = build(asm_def, link_mass_props=lambda _: mass_properties())["links"][0]["massProperties"]
        # A turn of +90 deg about Z maps X to Y and Y to -X.
        self.assertEqual(props["centerOfMassMeters"], [0.0, 0.1, 0.02])
        expected = {"ixxKgM2": 0.03, "iyyKgM2": 0.02, "izzKgM2": 0.04, "ixyKgM2": 0.004, "ixzKgM2": 0.001, "iyzKgM2": 0.002}
        for key, value in expected.items():
            self.assertAlmostEqual(props[key], value, places=12, msg=key)

    def test_small_part_inertia_is_not_rounded_to_zero(self) -> None:
        tiny = {k: v * 1e-6 for k, v in TENSOR.items()}
        props = build(turret_robot(), link_mass_props=lambda _: mass_properties(tiny))["links"][0]["massProperties"]
        self.assertAlmostEqual(props["ixxKgM2"], 2e-8, places=12)

    def test_validation_rejects_impossible_tensors(self) -> None:
        validate_inertia_tensor(3.2, 3.8, 5.6, 0.12, -0.05, 0.08)
        bad = {
            "triangle inequality": (1.0, 1.0, 2.5, 0.0, 0.0, 0.0),
            "Sylvester": (2.0, 2.0, 3.0, 2.5, 0.0, 0.0),
            "strictly positive": (-1.0, 1.0, 1.0, 0.0, 0.0, 0.0),
            "finite": (math.nan, 1.0, 1.0, 0.0, 0.0, 0.0),
        }
        for message, tensor in bad.items():
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                validate_inertia_tensor(*tensor)

    def test_export_stops_and_names_the_link_with_a_bad_tensor(self) -> None:
        bad = mass_properties({**TENSOR, "izzKgM2": 0.2})
        with self.assertRaisesRegex(ValueError, "Turret: Plate: .*triangle"):
            build(turret_robot(), link_mass_props=lambda i: bad if i["name"] == "Plate" else mass_properties())
        lopsided = mass_properties()
        lopsided["inertia"][1] *= -1.0
        with self.assertRaisesRegex(ValueError, "not symmetric"):
            build(turret_robot(), link_mass_props=lambda _: lopsided)


Box = tuple[float, list[float], list[float]]  # Mass, center, and edge lengths.


def boxes_to_mass_properties(boxes: list[Box]) -> dict:
    """Exact Onshape-style mass properties of welded boxes with edges along the axes."""
    mass = sum(m for m, _, _ in boxes)
    com = [sum(m * c[k] for m, c, _ in boxes) / mass for k in range(3)]
    tensor = [[0.0] * 3 for _ in range(3)]
    for m, center, size in boxes:
        d = [center[k] - com[k] for k in range(3)]
        for i in range(3):
            for j in range(3):
                if i == j:
                    a, b = (k for k in range(3) if k != i)
                    tensor[i][i] += m * ((size[a] ** 2 + size[b] ** 2) / 12 + d[a] ** 2 + d[b] ** 2)
                else:
                    tensor[i][j] -= m * d[i] * d[j]
    return {"mass": [mass], "volume": [mass / 2700], "centroid": com, "inertia": sum(tensor, [])}


def tensor_matrix(props: dict) -> list[list[float]]:
    xx, yy, zz, xy, xz, yz = (props[k] for k in TENSOR)
    return [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]


def symmetric_eigenvalues(matrix: list[list[float]]) -> list[float]:
    """Eigenvalues in ascending order, from cyclic Jacobi rotations."""
    a = [row[:] for row in matrix]
    for _ in range(12):
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if a[p][q] == 0.0:
                continue
            theta = 0.5 * math.atan2(2 * a[p][q], a[q][q] - a[p][p])
            j = [[float(r == c) for c in range(3)] for r in range(3)]
            j[p][p] = j[q][q] = math.cos(theta)
            j[p][q], j[q][p] = math.sin(theta), -math.sin(theta)
            a = mat3_mul(mat3_mul([list(col) for col in zip(*j)], a), j)
    return sorted(a[k][k] for k in range(3))


# Two aluminum legs and a tab. All three products of inertia differ from zero.
L_BRACKET: list[Box] = [
    (0.60, [0.10, 0.02, 0.005], [0.20, 0.04, 0.01]),
    (0.30, [0.005, 0.03, 0.06], [0.01, 0.06, 0.10]),
    (0.12, [0.18, 0.07, 0.02], [0.03, 0.05, 0.01]),
]
# Roots of the characteristic polynomial of the bracket, from 50-digit arithmetic.
L_BRACKET_PRINCIPAL_INERTIA = [0.00102646148131419, 0.00573498500256278, 0.00612767116318185]


class LBracketInertiaTest(unittest.TestCase):
    def export(self, rotation: list) -> dict:
        asm_def = turret_robot()
        for occurrence in asm_def["rootAssembly"]["occurrences"][1:3]:
            occurrence["transform"] = pose(0.1, 0, 0.4, rotation)
        bracket = boxes_to_mass_properties(L_BRACKET)
        return build(asm_def, link_mass_props=lambda _: bracket)["links"][0]["massProperties"]

    def assert_principal(self, matrix: list[list[float]]) -> None:
        for actual, expected in zip(symmetric_eigenvalues(matrix), L_BRACKET_PRINCIPAL_INERTIA):
            self.assertAlmostEqual(actual, expected, delta=1e-11)

    def test_rotated_bracket_keeps_the_principal_inertia(self) -> None:
        tilted = mat3_mul(rot_axis_deg("z", 32.0), mat3_mul(rot_axis_deg("y", -18.5), rot_axis_deg("x", 71.0)))
        for rotation in (rot_axis_deg("x", 0.0), tilted):
            self.assert_principal(tensor_matrix(self.export(rotation)))

    def test_principal_inertia_exposes_a_wrong_off_diagonal_sign(self) -> None:
        props = self.export(rot_axis_deg("x", 0.0))
        products = ("ixyKgM2", "ixzKgM2", "iyzKgM2")
        # One flipped sign, or all three from the opposite sign convention, is a different body.
        for flipped in [(key,) for key in products] + [products]:
            wrong = {**props, **{key: -props[key] for key in flipped}}
            with self.subTest(flipped), self.assertRaises(AssertionError):
                self.assert_principal(tensor_matrix(wrong))

    def test_quarter_turn_matches_a_bracket_modeled_in_the_turned_pose(self) -> None:
        # Eigenvalues cannot show two flipped signs, so this compares the entries.
        turned = [(m, [-c[1], c[0], c[2]], [s[1], s[0], s[2]]) for m, c, s in L_BRACKET]
        expected = boxes_to_mass_properties(turned)
        props = self.export(rot_axis_deg("z", 90.0))
        for actual, value in zip(sum(tensor_matrix(props), []), expected["inertia"]):
            self.assertAlmostEqual(actual, value, delta=1e-11)
        for actual, value in zip(props["centerOfMassMeters"], expected["centroid"]):
            self.assertAlmostEqual(actual, value, delta=1e-6)


def fastened(parent: list[str], child: list[str]) -> dict:
    mated = [{"matedOccurrence": parent}, {"matedOccurrence": child}]
    return {"featureType": "mate", "featureData": {"mateType": "FASTENED", "matedEntities": mated}}


TURRET_PARTS: dict[str, list[Box]] = {
    "Frame": [(40.0, [0.0, 0.01, 0.1], [0.7, 0.6, 0.2])],
    "Plate": [(5.0, [0.02, 0.0, 0.01], [0.3, 0.3, 0.02])],
    "Side": [(1.5, [0.05, 0.03, 0.04], [0.2, 0.01, 0.15])],
    "Flap": L_BRACKET,
}


class LeafMassTest(unittest.TestCase):
    """The bodies of a MuJoCo tree have to add up to the robot, so no part may count twice."""

    def link_masses(self, asm_def: dict, **options: object) -> dict[str, float]:
        manifest = build(asm_def, link_mass_props=lambda _: mass_properties(), **options)
        bodies = [manifest["chassis"], *manifest["links"]]
        return {b["name"]: b["massProperties"]["massKilograms"] for b in bodies if "massProperties" in b}

    def test_a_link_does_not_include_the_links_it_carries(self) -> None:
        manifest = build(
            turret_robot(), link_mass_props=lambda i: boxes_to_mass_properties(TURRET_PARTS[i["name"]])
        )
        masses = {b["name"]: b["massProperties"]["massKilograms"] for b in [manifest["chassis"], *manifest["links"]]}
        self.assertEqual(masses, {"Chassis": 40.0, "Turret": 5.0, "Hood": 1.5, "Flap": 1.02})

        def subtree_mass(link: str) -> float:
            children = [j["childLink"] for j in manifest["joints"] if j["parentLink"] == link]
            return masses[link] + sum(subtree_mass(child) for child in children)

        self.assertAlmostEqual(subtree_mass("Chassis"), 47.52, places=9)
        self.assertAlmostEqual(subtree_mass("Turret"), 7.52, places=9)

    def test_links_add_up_to_the_whole_robot_with_the_parallel_axis_theorem(self) -> None:
        manifest = build(
            turret_robot(), link_mass_props=lambda i: boxes_to_mass_properties(TURRET_PARTS[i["name"]])
        )
        # The parts are not rotated here, so the robot is one list of boxes.
        at = {"Frame": [0, 0, 0], "Plate": [0.1, 0, 0.4], "Side": [0.2, 0, 0.5], "Flap": [0.2, 0.05, 0.6]}
        robot = boxes_to_mass_properties([
            (m, [c + o for c, o in zip(center, at[name])], size)
            for name, boxes in TURRET_PARTS.items() for m, center, size in boxes
        ])
        origins = {"Chassis": [0.0, 0.0, 0.0]}
        for j in manifest["joints"]:
            origins[j["childLink"]] = [a + b for a, b in zip(origins[j["parentLink"]], j["originMeters"])]
        bodies = []
        for body in [manifest["chassis"], *manifest["links"]]:
            p = body["massProperties"]
            com = [a + b for a, b in zip(origins[body["name"]], p["centerOfMassMeters"])]
            bodies.append((p["massKilograms"], com, tensor_matrix(p)))

        mass = sum(m for m, _, _ in bodies)
        com = [sum(m * c[k] for m, c, _ in bodies) / mass for k in range(3)]
        self.assertAlmostEqual(mass, robot["mass"][0], places=6)
        for k in range(3):
            self.assertAlmostEqual(com[k], robot["centroid"][k], places=5)
        for i in range(3):
            for j in range(3):
                total = 0.0
                for m, c, tensor in bodies:
                    d = [c[k] - com[k] for k in range(3)]
                    total += tensor[i][j] + m * (sum(v * v for v in d) * (i == j) - d[i] * d[j])
                self.assertAlmostEqual(total, robot["inertia"][3 * i + j], places=4)

    def test_repeated_subassembly_counts_every_placement(self) -> None:
        # Each module has a base and a camera on the chassis, and a fork that steers.
        self.assertEqual(
            self.link_masses(swerve_robot()), {"Chassis": 8.0, "Module_FL_Steer": 2.0, "Module_FR_Steer": 2.0}
        )

    def test_fastened_and_grouped_parts_join_the_link_and_carry_its_children(self) -> None:
        def robot() -> dict:
            names = ("frame", "arm", "bracket", "motor", "claw")
            features = [
                {"featureType": "mateGroup", "featureData": {
                    "occurrences": [{"occurrence": ["motor"]}, {"occurrence": ["bracket"]}]}},
                fastened(["bracket"], ["arm"]),
                revolute("Arm", ["frame"], ["arm"], [0, 0, 0.5]),
                revolute("Claw", ["bracket"], ["claw"], [0.4, 0, 0.5]),
            ]
            return {"rootAssembly": {"instances": [{"id": n, "name": n} for n in names], "features": features}}

        self.assertEqual(self.link_masses(robot()), {"Chassis": 2.0, "Arm": 6.0, "Claw": 2.0})
        parents = {j["name"]: j["parentLink"] for j in build(robot())["joints"]}
        self.assertEqual(parents, {"Arm": "Chassis", "Claw": "Arm"})

        separate = robot()
        separate["rootAssembly"]["features"][1]["suppressed"] = True
        self.assertEqual(self.link_masses(separate), {"Chassis": 6.0, "Arm": 2.0, "Claw": 2.0})

    def test_a_joint_that_is_not_exported_stays_on_its_parent_link(self) -> None:
        asm_def = turret_robot()
        asm_def["subAssemblies"][1]["features"][0]["featureData"]["name"] = "Revolute 7"
        self.assertEqual(
            self.link_masses(asm_def, only_named_mates=True), {"Chassis": 2.0, "Turret": 2.0, "Hood": 4.0}
        )
        root = asm_def["rootAssembly"]
        root["instances"].append({"id": "roller", "name": "Roller"})
        root["features"].append(revolute("Revolute 8", ["t", "h", "side"], ["roller"], [0, 0, 0]))
        self.assertEqual(self.link_masses(asm_def, only_named_mates=True)["Hood"], 6.0)

    def test_warns_when_the_links_do_not_add_up_to_the_robot(self) -> None:
        for whole, warned in ((8.0, False), (9.0, True)):
            err = io.StringIO()
            with self.subTest(whole), contextlib.redirect_stderr(err):
                self.link_masses(turret_robot(), mass_props={**mass_properties(), "mass": [whole]})
                self.assertEqual("links weigh" in err.getvalue(), warned)


class FakeClient(OnshapeRestClient):
    def __init__(self) -> None:
        super().__init__(parse_onshape_url(DARWIN_URL), "key", "secret")
        self.calls: list[tuple] = []

    def _request(self, method, path, query=None, body=None, accept="application/json") -> bytes:
        self.calls.append((path, query))
        if "broken" in path:
            raise RuntimeError("404")
        reply = {"bodies": {"JHD": {"mass": [1.0]}}} if "/parts/" in path else {"mass": [2.0]}
        return json.dumps(reply).encode("utf-8")


class LinkMassRequestTest(unittest.TestCase):
    def test_part_request_uses_version_and_configuration_once(self) -> None:
        client = FakeClient()
        part = {
            "type": "Part", "documentId": "other", "documentVersion": "v9", "elementId": "e1",
            "partId": "JHD", "fullConfiguration": "Length=2",
        }
        self.assertEqual(client.get_link_mass_properties(part), {"mass": [1.0]})
        self.assertEqual(client.get_link_mass_properties(dict(part)), {"mass": [1.0]})
        self.assertEqual(
            client.calls,
            [("/api/v6/parts/d/other/v/v9/e/e1/partid/JHD/massproperties", {"configuration": "Length=2"})],
        )

    def test_subassembly_in_the_same_document_uses_its_workspace(self) -> None:
        client = FakeClient()
        ref = client.ref
        inst = {"type": "Assembly", "documentId": ref.did, "elementId": "hood", "configuration": "default"}
        self.assertEqual(client.get_link_mass_properties(inst), {"mass": [2.0]})
        self.assertEqual(
            client.calls, [(f"/api/v6/assemblies/d/{ref.did}/w/{ref.wvmid}/e/hood/massproperties", None)]
        )

    def test_failed_request_leaves_the_link_without_mass(self) -> None:
        client = FakeClient()
        inst = {"type": "Assembly", "documentId": client.ref.did, "elementId": "broken"}
        self.assertIsNone(client.get_link_mass_properties(inst))


class OnshapeExporterTest(unittest.TestCase):
    def test_parses_darwin_onshape_url(self) -> None:
        ref = parse_onshape_url(DARWIN_URL)
        self.assertEqual(ref.host, "cad.onshape.com")
        self.assertEqual(ref.did, "2da573df9d139d7a1e0f08a8")
        self.assertEqual(ref.wvm, "w")
        self.assertEqual(ref.wvmid, "5266e52966df9f56fcb472f0")
        self.assertEqual(ref.eid, "15a6a42133f059b818ad5264")

    def test_rejects_invalid_onshape_url(self) -> None:
        with self.assertRaises(ValueError):
            parse_onshape_url("https://example.com/not-onshape")

    def test_se3_zeroed_transform_round_trips_arbitrary_3d_pose(self) -> None:
        # Arbitrary joint pivot at (-0.273, 0.05, 0.486)
        t_joint = [
            1.0, 0.0, 0.0, -0.273,
            0.0, 1.0, 0.0,  0.050,
            0.0, 0.0, 1.0,  0.486,
            0.0, 0.0, 0.0,  1.0,
        ]
        # Arbitrary subassembly occurrence rotated 25 deg around Y and 180 deg around Z, placed at (-0.15, 0.02, 0.52)
        r_link = mat3_mul(rot_axis_deg("z", 180.0), rot_axis_deg("y", 25.0))
        t_link = [
            r_link[0][0], r_link[0][1], r_link[0][2], -0.150,
            r_link[1][0], r_link[1][1], r_link[1][2],  0.020,
            r_link[2][0], r_link[2][1], r_link[2][2],  0.520,
            0.0,          0.0,          0.0,           1.0,
        ]

        zero_pos, zero_rots = compute_zeroed_transform(t_joint, t_link, include_gltf_yup_to_nwu=True)
        # Reconstruct R_zero * R_gltf_to_nwu from AdvantageScope ordered rotations
        r_reconstructed = compose_advantagescope_rotations(zero_rots)
        r_expected = mat3_mul(r_link, GLTF_YUP_TO_NWU_R)
        for row in range(3):
            for col in range(3):
                self.assertAlmostEqual(r_reconstructed[row][col], r_expected[row][col], places=4)

        # Verify T_joint * T_zero_pos == T_link translation
        self.assertAlmostEqual(-0.273 + zero_pos[0], -0.150, places=5)
        self.assertAlmostEqual(0.050 + zero_pos[1], 0.020, places=5)
        self.assertAlmostEqual(0.486 + zero_pos[2], 0.520, places=5)

    def test_auto_computes_anchors_grounding_and_subassembly_export_plan(self) -> None:
        r_hood = rot_axis_deg("z", 180.0)
        hood_tf = [
            r_hood[0][0], r_hood[0][1], r_hood[0][2], -0.151,
            r_hood[1][0], r_hood[1][1], r_hood[1][2],  0.0,
            r_hood[2][0], r_hood[2][1], r_hood[2][2],  0.486,
            0.0,          0.0,          0.0,           1.0,
        ]
        asm_def = {
            "rootAssembly": {
                "instances": [
                    {"id": "inst_chassis", "name": "Chassis", "type": "Assembly"},
                    {
                        "id": "inst_hood",
                        "name": "Hood",
                        "type": "Assembly",
                        "documentId": "doc123",
                        "elementId": "elem_hood",
                    },
                ],
                "occurrences": [
                    {"path": ["inst_chassis"], "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
                    {"path": ["inst_hood"], "transform": hood_tf},
                ],
                "features": [
                    {
                        "id": "m1",
                        "featureType": "mate",
                        "featureData": {
                            "name": "Hood",
                            "mateType": "REVOLUTE",
                            "minLimit": 0.157,
                            "maxLimit": 0.733,
                            "matedEntities": [
                                {
                                    "matedOccurrence": ["inst_chassis"],
                                    "matedCS": {"origin": [-0.273, 0.0, 0.486], "zAxis": [0.0, -1.0, 0.0]},
                                },
                                {"matedOccurrence": ["inst_hood"]},
                            ],
                        },
                    }
                ],
            }
        }
        bboxes = {"lowX": -0.35, "highX": 0.35, "lowY": -0.35, "highY": 0.35, "lowZ": -0.05, "highZ": 0.65}
        sub_plan = []
        manifest = build_manifest_from_onshape_payloads(
            robot_name="AutoAnchorBot",
            source_url=DARWIN_URL,
            assembly_def=asm_def,
            bboxes=bboxes,
            generate_roller_meshes=False,
            subassembly_export_plan=sub_plan,
        )
        # Chassis grounded by -lowZ = +0.05 m
        self.assertAlmostEqual(manifest["chassis"]["zeroedPosition"][2], 0.05, places=5)
        # Hood anchor solved automatically: -0.151 - (-0.273) = +0.122 m!
        hood_link = manifest["links"][0]
        self.assertAlmostEqual(hood_link["zeroedPosition"][0], 0.122, places=5)
        self.assertAlmostEqual(hood_link["zeroedPosition"][2], 0.0, places=5)
        self.assertTrue(manifest["joints"][0]["inverted"])
        # Subassembly export plan captured Hood's own elementId
        self.assertEqual(len(sub_plan), 1)
        self.assertEqual(sub_plan[0]["elementId"], "elem_hood")

    def test_yacsim_origin_mate_connector_reorients_robot_frame(self) -> None:
        # Origin connector shifted by +1.0 m in CAD X -> robot origin shifts by -1.0 m
        asm_def = {
            "rootAssembly": {
                "instances": [{"id": "c", "name": "Chassis"}],
                "occurrences": [{"path": ["c"], "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]}],
                "features": [
                    {
                        "id": "orig",
                        "featureType": "mateConnector",
                        "featureData": {
                            "name": "YACSIM_ORIGIN",
                            "mateConnectorCS": {
                                "origin": [1.0, 0.0, 0.0],
                                "xAxis": [1.0, 0.0, 0.0],
                                "zAxis": [0.0, 0.0, 1.0],
                            },
                        },
                    }
                ],
            }
        }
        manifest = build_manifest_from_onshape_payloads(
            robot_name="OriginBot",
            source_url=DARWIN_URL,
            assembly_def=asm_def,
            generate_roller_meshes=False,
        )
        self.assertAlmostEqual(manifest["chassis"]["zeroedPosition"][0], -1.0, places=5)

    def test_builds_manifest_from_mock_onshape_payloads_with_roller(self) -> None:
        asm_def = {
            "rootAssembly": {
                "instances": [
                    {"id": "inst_chassis", "name": "Chassis"},
                    {"id": "inst_flywheel", "name": "LauncherFlywheel"},
                ],
                "occurrences": [],
                "features": [
                    {
                        "id": "m3",
                        "featureType": "mate",
                        "featureData": {
                            "name": "Flywheel",
                            "mateType": "REVOLUTE",
                            "matedEntities": [
                                {
                                    "matedOccurrence": ["inst_chassis"],
                                    "matedCS": {"origin": [-0.151, 0.0, 0.486], "zAxis": [0.0, 1.0, 0.0]},
                                },
                                {"matedOccurrence": ["inst_flywheel"]},
                            ],
                        },
                    }
                ],
            }
        }
        mass_props = {
            "volume": [0.022],
            "mass": [52.0],
            "centroid": [0.0, 0.0, 0.22],
            "inertia": [3.5, 0, 0, 0, 4.2, 0, 0, 0, 5.8],
        }
        bboxes = {"lowX": -0.0508, "highX": 0.0508, "lowY": -0.15, "highY": 0.15, "lowZ": -0.0508, "highZ": 0.0508}

        with tempfile.TemporaryDirectory() as td:
            out_dir = Path(td)
            manifest = build_manifest_from_onshape_payloads(
                robot_name="DarwinOnshape",
                source_url=DARWIN_URL,
                assembly_def=asm_def,
                mass_props=mass_props,
                bboxes=bboxes,
                generate_roller_meshes=True,
                output_dir=out_dir,
            )
            self.assertEqual(manifest["chassis"]["massProperties"]["massKilograms"], 52.0)
            glb_path = out_dir / "model_0.glb"
            self.assertTrue(glb_path.exists())
            magic, version, length = struct.unpack("<III", glb_path.read_bytes()[:12])
            self.assertEqual((magic, version, length), (0x46546C67, 2, glb_path.stat().st_size))

    def test_augment_manifest_generates_valid_glb_with_normals(self) -> None:
        sample = {
            "schemaVersion": "1.0",
            "robotName": "RollerTest",
            "links": [{"name": "Slamtake", "meshFile": "model_0.glb"}],
            "joints": [
                {
                    "name": "IntakeRoller",
                    "type": "continuous",
                    "parentLink": "Slamtake",
                    "childLink": "IntakeRollerVirtual",
                    "originMeters": [0.32, 0.0, 0.0],
                    "axis": "Y",
                    "wheelRadiusMeters": 0.0254,
                }
            ],
        }
        with tempfile.TemporaryDirectory() as td:
            mp = Path(td) / "yacsim-robot.json"
            mp.write_text(json.dumps(sample), encoding="utf-8")
            updated = augment_manifest_with_roller_meshes(mp)
            self.assertEqual(updated["joints"][0]["childLink"], "IntakeRollerMesh")
            glb = Path(td) / "model_1.glb"
            raw = glb.read_bytes()
            json_len = struct.unpack("<I", raw[12:16])[0]
            gltf = json.loads(raw[20:20 + json_len].decode("utf-8"))
            self.assertIn("NORMAL", gltf["meshes"][0]["primitives"][0]["attributes"])



    def test_skips_planar_mates_and_applies_rename_map(self) -> None:
        from yacsim_onshape_exporter import parse_rename_map
        asm_def = {
            "rootAssembly": {
                "instances": [
                    {"id": "c", "name": "Chassis"},
                    {"id": "p", "name": "StaticPlate"},
                    {"id": "t", "name": "TurretSub"},
                ],
                "occurrences": [],
                "features": [
                    {
                        "id": "f1",
                        "featureType": "mate",
                        "featureData": {
                            "name": "Planar 1",
                            "mateType": "PLANAR",
                            "matedEntities": [{"matedOccurrence": ["c"]}, {"matedOccurrence": ["p"]}],
                        },
                    },
                    {
                        "id": "f2",
                        "featureType": "mate",
                        "featureData": {
                            "name": "Revolute 1",
                            "mateType": "REVOLUTE",
                            "matedEntities": [
                                {"matedOccurrence": ["c"], "matedCS": {"origin": [0.13335, 0.13335, 0.417], "zAxis": [0, 0, 1]}},
                                {"matedOccurrence": ["t"]},
                            ],
                        },
                    },
                ],
            }
        }
        # Whole-robot bbox (0.8 m wide) must NOT leak into roller radius
        big_bbox = {"lowX": -0.4, "highX": 0.4, "lowY": -0.4, "highY": 0.4, "lowZ": 0.0, "highZ": 0.7}
        manifest = build_manifest_from_onshape_payloads(
            robot_name="CleanBot",
            source_url=DARWIN_URL,
            assembly_def=asm_def,
            bboxes=big_bbox,
            generate_roller_meshes=False,
            only_named_mates=True,
            rename_map=parse_rename_map("Revolute_1=Turret:revolute"),
        )
        self.assertEqual(len(manifest["joints"]), 1)
        self.assertEqual(manifest["joints"][0]["name"], "Turret")
        self.assertEqual(manifest["joints"][0]["type"], "revolute")



    def test_prefix_filter_selects_and_strips_yacsim_prefix(self) -> None:
        asm_def = {
            "rootAssembly": {
                "instances": [{"id": "c", "name": "Chassis"}, {"id": "a", "name": "IntakeArm"}],
                "occurrences": [],
                "features": [
                    {
                        "id": "m1",
                        "featureType": "mate",
                        "featureData": {
                            "name": "Revolute 99",
                            "mateType": "REVOLUTE",
                            "matedEntities": [{"matedOccurrence": ["c"]}, {"matedOccurrence": ["a"]}],
                        },
                    },
                    {
                        "id": "m2",
                        "featureType": "mate",
                        "featureData": {
                            "name": "yacsim_IntakeArm",
                            "mateType": "REVOLUTE",
                            "minLimit": -0.1,
                            "maxLimit": 2.2,
                            "matedEntities": [
                                {"matedOccurrence": ["c"], "matedCS": {"origin": [0.3, 0.0, 0.2], "zAxis": [0, 1, 0]}},
                                {"matedOccurrence": ["a"]},
                            ],
                        },
                    },
                ],
            }
        }
        manifest = build_manifest_from_onshape_payloads(
            robot_name="PrefixBot",
            source_url=DARWIN_URL,
            assembly_def=asm_def,
            generate_roller_meshes=False,
            mate_prefix="yacsim_",
        )
        self.assertEqual(len(manifest["joints"]), 1)
        self.assertEqual(manifest["joints"][0]["name"], "IntakeArm")
        self.assertEqual(manifest["links"][0]["name"], "IntakeArm")



    def test_mat3_to_rpy_radians_round_trips_camera_mount_angles(self) -> None:
        roll_deg, pitch_deg, yaw_deg = 5.0, -18.5, 32.0
        r = mat3_mul(
            rot_axis_deg("z", yaw_deg),
            mat3_mul(rot_axis_deg("y", pitch_deg), rot_axis_deg("x", roll_deg)),
        )
        roll, pitch, yaw = mat3_to_rpy_radians(r)
        self.assertAlmostEqual(math.degrees(roll), roll_deg, places=3)
        self.assertAlmostEqual(math.degrees(pitch), pitch_deg, places=3)
        self.assertAlmostEqual(math.degrees(yaw), yaw_deg, places=3)

    def test_extracts_cameras_from_mate_connectors_and_instances_with_ground_shift(self) -> None:
        r_pitch_up = rot_axis_deg("y", -15.0)
        r_rear = rot_axis_deg("z", 180.0)
        asm_def = {
            "rootAssembly": {
                "instances": [
                    {"id": "inst_chassis", "name": "Chassis", "type": "Assembly"},
                    {"id": "inst_ll4", "name": "Limelight4_Rear", "type": "Part"},
                    {"id": "inst_front_dup", "name": "cam_front_ov9281", "type": "Part"},
                ],
                "occurrences": [
                    {"path": ["inst_chassis"], "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
                    {
                        "path": ["inst_ll4"],
                        "transform": [
                            r_rear[0][0], r_rear[0][1], r_rear[0][2], -0.31,
                            r_rear[1][0], r_rear[1][1], r_rear[1][2], 0.0,
                            r_rear[2][0], r_rear[2][1], r_rear[2][2], 0.42,
                            0.0, 0.0, 0.0, 1.0,
                        ],
                    },
                    {"path": ["inst_front_dup"], "transform": [1, 0, 0, 0.99, 0, 1, 0, 0, 0, 0, 1, 0.99, 0, 0, 0, 1]},
                ],
                "features": [
                    {
                        "id": "mc_front",
                        "featureType": "mateConnector",
                        "featureData": {
                            "name": "cam_front_ov9281",
                            "occurrence": ["inst_chassis"],
                            "mateConnectorCS": {
                                "origin": [0.28, 0.14, 0.35],
                                "xAxis": [r_pitch_up[0][0], r_pitch_up[1][0], r_pitch_up[2][0]],
                                "zAxis": [r_pitch_up[0][2], r_pitch_up[1][2], r_pitch_up[2][2]],
                            },
                        },
                    }
                ],
            }
        }
        bboxes = {"lowX": -0.35, "highX": 0.35, "lowY": -0.35, "highY": 0.35, "lowZ": -0.04, "highZ": 0.65}
        manifest = build_manifest_from_onshape_payloads(
            robot_name="CameraBot",
            source_url=DARWIN_URL,
            assembly_def=asm_def,
            bboxes=bboxes,
            generate_roller_meshes=False,
        )
        cams = {c["name"]: c for c in manifest["cameras"]}
        self.assertEqual(len(cams), 2)
        self.assertIn("front_ov9281", cams)
        self.assertIn("Limelight4_Rear", cams)

        front = cams["front_ov9281"]
        self.assertAlmostEqual(front["position"][0], 0.28, places=5)
        self.assertAlmostEqual(front["position"][1], 0.14, places=5)
        # Ground shift +0.04 applied to Z
        self.assertAlmostEqual(front["position"][2], 0.39, places=5)
        self.assertAlmostEqual(math.degrees(front["rpyRadians"][1]), -15.0, places=3)
        self.assertAlmostEqual(front["fovDegrees"], 70.0, places=3)
        self.assertEqual(front["resolution"], [1280, 800])

        rear = cams["Limelight4_Rear"]
        self.assertAlmostEqual(rear["position"][0], -0.31, places=5)
        self.assertAlmostEqual(rear["position"][2], 0.46, places=5)
        self.assertAlmostEqual(abs(math.degrees(rear["rpyRadians"][2])), 180.0, places=3)
        self.assertAlmostEqual(rear["fovDegrees"], 82.0, places=3)
        self.assertEqual(rear["resolution"], [1280, 800])

if __name__ == "__main__":
    unittest.main()
