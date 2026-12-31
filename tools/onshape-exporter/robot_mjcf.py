# SPDX-License-Identifier: LGPL-3.0-or-later
"""Writes an exported robot as one MJCF file for ``RobotModel`` of YAPS.

The links, joints, and masses come from the exported manifest. The mate connectors of
``mate_schema`` add motors, sensors, belts, and loop closures. Needs the standard library only.
"""

from __future__ import annotations

import itertools
import math
import sys
import xml.etree.ElementTree as ET
from typing import Any, Dict, List, Sequence, Tuple

from mate_schema import NamedConnector, group_numbered, read_connectors, split_number
from se3_math import mat4_mul, mat4_transform_point, mat4_translation
from yacsim_onshape_exporter import RobotLayout

ROOT_BODY = "robot"
SITE_RADIUS_METERS = 0.005
BELT_THICKNESS_METERS = 0.004
LOOP_GAP_WARNING_METERS = 0.001
# Longest distance that each sensor reports. The reading is negative if the ray hits nothing.
RANGE_CUTOFF_METERS = {"beambreak": 0.5, "colorsensor": 0.1, "canrange": 3.0}

# Elements that this module writes: required attributes, then optional attributes.
_ELEMENTS: Dict[str, Tuple[str, str]] = {
    "mujoco": ("model", ""),
    "mujoco/compiler": ("angle", ""),
    "mujoco/worldbody": ("", ""),
    "body": ("name", "pos"),
    "body/freejoint": ("name", ""),
    "body/inertial": ("pos mass fullinertia", ""),
    "body/joint": ("name type axis", "range"),
    "body/geom/box": ("name type size pos xyaxes surfacevel", ""),
    "body/geom/cylinder": ("name type size fromto", ""),
    "body/site": ("name pos xyaxes size", ""),
    "mujoco/contact": ("", ""),
    "contact/exclude": ("name body1 body2", ""),
    "mujoco/tendon": ("", ""),
    "tendon/spatial": ("name", ""),
    "spatial/site": ("site", ""),
    "mujoco/equality": ("", ""),
    "equality/connect": ("name site1 site2", ""),
    "mujoco/actuator": ("", ""),
    "actuator/motor": ("name gear", "joint tendon"),
    "mujoco/sensor": ("", ""),
    "sensor/rangefinder": ("name site cutoff", ""),
}
_VECTOR_LENGTHS = {
    "pos": 3, "axis": 3, "range": 2, "mass": 1, "fullinertia": 6, "xyaxes": 6, "surfacevel": 6,
    "fromto": 6, "gear": 1, "cutoff": 1,
}
_REFERENCES = {
    "site": "site", "site1": "site", "site2": "site", "joint": "joint", "tendon": "spatial",
    "body1": "body", "body2": "body",
}


def _numbers(values: Sequence[float], decimals: int = 6) -> str:
    return " ".join(f"{round(float(v), decimals) + 0.0:.{decimals}f}" for v in values)


def _unit(v: Sequence[float]) -> List[float]:
    length = math.sqrt(sum(x * x for x in v))
    return [x / length for x in v]


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def _column(t: Sequence[float], i: int) -> List[float]:
    return [t[i], t[4 + i], t[8 + i]]


class _RobotWriter:
    def __init__(self, manifest: Dict[str, Any], layout: RobotLayout):
        self.root = ET.Element("mujoco", model=manifest["robotName"])
        ET.SubElement(self.root, "compiler", angle="radian")
        world = ET.SubElement(self.root, "worldbody")
        self.sections = {
            tag: ET.Element(tag) for tag in ("contact", "tendon", "equality", "actuator", "sensor")
        }
        self.layout = layout
        self.joints = {joint["name"]: joint for joint in manifest["joints"]}
        # The manifest measures joints from the robot origin, but the floor is at the lowest part.
        origin_height = mat4_translation(layout.t_cad_to_robot)[2]
        self.ground_shift = manifest["chassis"]["zeroedPosition"][2] - origin_height
        self.root_frame = list(layout.t_cad_to_robot)
        self.root_frame[11] += self.ground_shift

        masses = {link["name"]: link.get("massProperties") for link in manifest["links"]}
        self.bodies = {"Chassis": ET.SubElement(world, "body", name=ROOT_BODY)}
        ET.SubElement(self.bodies["Chassis"], "freejoint", name=ROOT_BODY)
        self._add_inertia("Chassis", manifest["chassis"].get("massProperties"))
        pending = list(self.joints.values())
        while pending:
            # Parents come first, so that each body is nested in its parent.
            ready = [joint for joint in pending if joint["parentLink"] in self.bodies]
            if not ready:
                raise ValueError(f"Joint {pending[0]['name']!r} has no path to the chassis.")
            for joint in ready:
                self._add_link(joint, masses[joint["name"]])
            pending = [joint for joint in pending if joint["name"] not in self.bodies]

    def _add_link(self, joint: Dict[str, Any], mass: Any) -> None:
        name, parent = joint["name"], joint["parentLink"]
        x, y, z = joint["originMeters"]
        if parent == "Chassis":
            z += self.ground_shift
        self.bodies[name] = ET.SubElement(
            self.bodies[parent], "body", name=name, pos=_numbers((x, y, z))
        )
        if joint["type"] != "fixed" or mass:
            self._add_inertia(name, mass)
        if joint["type"] == "fixed":
            return
        element = ET.SubElement(
            self.bodies[name], "joint", name=name,
            type="slide" if joint["type"] == "prismatic" else "hinge",
            axis=_numbers(self._axis(name), 9),
        )
        if joint["type"] != "continuous" and ("minLimit" in joint or "maxLimit" in joint):
            # MuJoCo needs both ends of a range, so an open end is out of reach.
            limits = joint.get("minLimit", -1000.0), joint.get("maxLimit", 1000.0)
            element.set("range", _numbers(limits, 8))

    def _add_inertia(self, link: str, mass: Any) -> None:
        if not mass or "ixxKgM2" not in mass:
            raise ValueError(
                f"{link} has no mass and inertia. Give at least one of its parts a material in Onshape."
            )
        keys = ("ixxKgM2", "iyyKgM2", "izzKgM2", "ixyKgM2", "ixzKgM2", "iyzKgM2")
        ET.SubElement(
            self.bodies[link], "inertial",
            pos=_numbers(mass["centerOfMassMeters"]),
            mass=_numbers([mass["massKilograms"]]),
            fullinertia=_numbers([mass[key] for key in keys], 12),
        )

    def _axis(self, link: str) -> List[float]:
        return _unit(_column(self.layout.joint_transforms[link], 2))

    def owner(self, connector: NamedConnector) -> str:
        return self.layout.ownership.owner(connector.owner)

    def local_transform(self, connector: NamedConnector) -> List[float]:
        link = self.owner(connector)
        frame = self.root_frame if link == "Chassis" else self.layout.link_frame(link)
        return mat4_mul(frame, connector.transform)

    def add_site(self, connector: NamedConnector) -> None:
        t = self.local_transform(connector)
        ET.SubElement(
            self.bodies[self.owner(connector)], "site", name=connector.name,
            pos=_numbers(_column(t, 3)), xyaxes=_numbers(_column(t, 0) + _column(t, 1), 9),
            size=str(SITE_RADIUS_METERS),
        )

    def add_motor(self, name: str, **target: str) -> None:
        # MechanismMotor of YAPS accepts only motors with a gear of 1.
        ET.SubElement(self.sections["actuator"], "motor", name=name, gear="1", **target)

    def add_tendon(self, name: str, connectors: Sequence[NamedConnector]) -> None:
        tendon = ET.SubElement(self.sections["tendon"], "spatial", name=name)
        for connector in connectors:
            ET.SubElement(tendon, "site", site=connector.name)

    def driven_joint(self, connector: NamedConnector, joint_type: str, mate: str) -> str:
        link = self.owner(connector)
        if self.joints.get(link, {}).get("type") != joint_type:
            raise ValueError(f"{connector.name!r} is on {link}, but it needs a part that moves on a {mate}.")
        return link

    def add_roller(self, connector: NamedConnector) -> str:
        link = self.driven_joint(connector, "continuous", "revolute mate without limits")
        axis, radius = self._axis(link), self.joints[link]["wheelRadiusMeters"]
        # The striped roller GLB has the same width.
        half_width = max(0.12, radius * 4.0) / 2.0
        middle = _dot(_column(self.local_transform(connector), 3), axis)
        ends = [a * (middle + side * half_width) for side in (-1, 1) for a in axis]
        ET.SubElement(
            self.bodies[link], "geom", name=connector.name, type="cylinder",
            size=_numbers([radius]), fromto=_numbers(ends),
        )
        return link

    def add_belt(self, name: str, ends: Sequence[NamedConnector], width: float, speed: float) -> None:
        link = self.owner(ends[0])
        if self.owner(ends[1]) != link:
            raise ValueError(f"Both connectors of {name!r} must be on the same link.")
        first, second = (self.local_transform(end) for end in ends)
        start, stop = _column(first, 3), _column(second, 3)
        length = math.dist(start, stop)
        if length < 1e-3:
            raise ValueError(f"The connectors of {name!r} are at the same point.")
        travel = [(b - a) / length for a, b in zip(start, stop)]
        z = _column(first, 2)
        up = [a - _dot(z, travel) * b for a, b in zip(z, travel)]
        if math.hypot(*up) < 0.5:
            raise ValueError(f"The Z axis of {ends[0].name!r} must point out of the belt, not along it.")
        up = _unit(up)
        side = [
            up[1] * travel[2] - up[2] * travel[1],
            up[2] * travel[0] - up[0] * travel[2],
            up[0] * travel[1] - up[1] * travel[0],
        ]
        # The top of the box passes through both connectors.
        center = [(a + b - u * BELT_THICKNESS_METERS) / 2 for a, b, u in zip(start, stop, up)]
        ET.SubElement(
            self.bodies[link], "geom", name=name, type="box",
            size=_numbers((length / 2, width / 2, BELT_THICKNESS_METERS / 2)),
            pos=_numbers(center), xyaxes=_numbers(travel + side, 9),
            surfacevel=_numbers((speed, 0, 0, 0, 0, 0)),
        )

    def add_loop_closure(self, name: str, ends: Sequence[NamedConnector]) -> None:
        if self.owner(ends[0]) == self.owner(ends[1]):
            raise ValueError(f"The connectors of {name!r} must be on two different links.")
        gap = math.dist(*(mat4_transform_point(end.transform, (0, 0, 0)) for end in ends))
        if gap > LOOP_GAP_WARNING_METERS:
            print(
                f"[Warning] The connectors of {name!r} are {gap * 1000:.1f} mm apart in CAD. "
                "The simulation pulls them together.",
                file=sys.stderr,
            )
        ET.SubElement(
            self.sections["equality"], "connect", name=name, site1=ends[0].name, site2=ends[1].name
        )

    def add_exclusions(self) -> None:
        """Stops rollers and belts of one robot from touching each other, as they can overlap."""
        solid = [body.get("name", "") for body in self.bodies.values() if body.find("geom") is not None]
        for a, b in itertools.combinations(solid, 2):
            ET.SubElement(self.sections["contact"], "exclude", name=f"{a}__{b}", body1=a, body2=b)

    def finish(self) -> str:
        for section in self.sections.values():
            if len(section):
                self.root.append(section)
        ET.indent(self.root)
        return ET.tostring(self.root, encoding="unicode") + "\n"


def build_robot_mjcf(
    manifest: Dict[str, Any],
    layout: RobotLayout,
    belt_width_meters: float = 0.05,
    belt_speed_mps: float = 0.0,
) -> str:
    """Returns the robot as MJCF. Load it in YAPS with the root body name ``robot``.

    Raises:
        ValueError: If a link has no mass, or a connector does not fit the part that it is on.
    """
    if not (math.isfinite(belt_width_meters) and belt_width_meters > 0.0):
        raise ValueError(f"The belt width must be above 0, got {belt_width_meters}")
    if not math.isfinite(belt_speed_mps):
        raise ValueError(f"The belt speed must be finite, got {belt_speed_mps}")
    writer = _RobotWriter(manifest, layout)
    connectors = read_connectors(layout.tree)
    for connector in connectors:
        writer.add_site(connector)

    driven: Dict[str, str] = {}

    def drive(link: str, motor: str) -> None:
        if link in driven:
            raise ValueError(f"{driven[link]!r} and {motor!r} both drive {link}; keep one of them.")
        driven[link] = motor
        writer.add_motor(motor, joint=link)

    for connector in connectors:
        if connector.kind == "roller":
            drive(writer.add_roller(connector), connector.name)
        elif connector.kind == "piston" and split_number(connector.name)[1] is None:
            drive(writer.driven_joint(connector, "prismatic", "slider mate"), connector.name)
        elif connector.kind in RANGE_CUTOFF_METERS:
            cutoff = str(RANGE_CUTOFF_METERS[connector.kind])
            ET.SubElement(
                writer.sections["sensor"], "rangefinder",
                name=connector.name, site=connector.name, cutoff=cutoff,
            )
    for name, joint in writer.joints.items():
        if joint["type"] != "fixed" and name not in driven:
            writer.add_motor(f"{name}_motor", joint=name)

    for name, ends in group_numbered(connectors, "belt").items():
        writer.add_belt(name, ends, belt_width_meters, belt_speed_mps)
    for name, ends in group_numbered(connectors, "closing").items():
        writer.add_loop_closure(name, ends)
    for name, waypoints in group_numbered(connectors, "channel", count=None).items():
        writer.add_tendon(name, waypoints)
    cylinders = [c for c in connectors if c.kind == "piston" and split_number(c.name)[1] is not None]
    for name, ends in group_numbered(cylinders, "piston").items():
        writer.add_tendon(name, ends)
        writer.add_motor(name, tendon=name)

    writer.add_exclusions()
    text = writer.finish()
    validate_robot_mjcf(text)
    return text


def validate_robot_mjcf(text: str) -> None:
    """Checks elements, attributes, numbers, names, and references, and the YAPS robot rules.

    This needs no MuJoCo install. The tests also compile the output with MuJoCo if it is installed.
    """
    root = ET.fromstring(text)
    names: Dict[str, List[str]] = {}
    elements: List[ET.Element] = []

    def visit(element: ET.Element, parent: str) -> None:
        key = f"{parent}/{element.tag}" if parent else element.tag
        if element.tag == "body" and parent in ("worldbody", "body"):
            key = "body"
        elif element.tag == "geom":
            key += f"/{element.get('type')}"
        if key not in _ELEMENTS:
            raise ValueError(f"Element <{element.tag}> is not allowed in <{parent}>.")
        required, optional = (set(listed.split()) for listed in _ELEMENTS[key])
        present = set(element.attrib)
        if not required <= present <= required | optional:
            raise ValueError(f"<{element.tag} {element.attrib}> has missing or unknown attributes.")
        if "name" in present:
            names.setdefault(element.tag, []).append(element.attrib["name"])
        elements.append(element)
        for child in element:
            visit(child, element.tag)

    visit(root, "")
    for tag, used in names.items():
        if "" in used or len(set(used)) != len(used):
            raise ValueError(f"Every {tag} needs a unique name.")
    joint_names = names.get("joint", []) + names.get("freejoint", [])
    if len(set(joint_names)) != len(joint_names):
        raise ValueError(f"No joint can have the name {ROOT_BODY!r}.")

    for element in elements:
        for attribute, value in element.attrib.items():
            count = _VECTOR_LENGTHS.get(attribute)
            if count is not None:
                numbers = [float(v) for v in value.split()]
                if len(numbers) != count or not all(map(math.isfinite, numbers)):
                    raise ValueError(f"<{element.tag}> needs {count} finite numbers in {attribute}.")
                if attribute == "range" and numbers[0] >= numbers[1]:
                    raise ValueError(f"The range of joint {element.get('name')!r} is empty.")
            if attribute in _REFERENCES and value not in names.get(_REFERENCES[attribute], []):
                raise ValueError(f"<{element.tag}> refers to {attribute} {value!r}, which does not exist.")
        if element.tag == "motor" and (("joint" in element.attrib) == ("tendon" in element.attrib)):
            raise ValueError(f"Motor {element.get('name')!r} needs one joint or one tendon.")

    top_level = root.findall("worldbody/body")
    if [body.get("name") for body in top_level] != [ROOT_BODY] or top_level[0].find("freejoint") is None:
        raise ValueError(f"The world needs exactly one body, {ROOT_BODY!r}, with a freejoint.")
    if len(root.findall(".//freejoint")) != 1:
        raise ValueError("Only the root body can have a freejoint.")
