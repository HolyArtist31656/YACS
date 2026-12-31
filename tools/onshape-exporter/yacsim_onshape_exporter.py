#!/usr/bin/env python3
# SPDX-License-Identifier: LGPL-3.0-or-later
"""YACSim Phase 2: Zero-dependency Onshape-to-YACSim CAD Exporter.

Pulls assembly hierarchy, 4x4 occurrence transforms, mate definitions, exact CAD
mass/inertia tensors, bounding boxes, and per-subassembly glTF/GLB meshes from
an Onshape assembly URL via Onshape REST API v6.

Automatically computes AdvantageScope ``zeroedPosition`` and ``zeroedRotations``
for every articulated link using:
    T_zero = (T_robot_to_joint)^-1 * T_robot_to_link
with zero hand-measured anchor points.
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import os
import re
import struct
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, Iterator, List, Optional, Sequence, Tuple

from roller_glb_generator import generate_striped_roller_glb
from se3_math import (
    GLTF_YUP_TO_NWU_R,
    Mat3,
    compute_zeroed_transform,
    mat3_from_mat4,
    mat3_mul,
    mat3_to_advantagescope_rotations,
    mat3_to_rpy_radians,
    mat3_transform_inertia,
    mat4_from_mated_cs,
    mat4_identity,
    mat4_invert_rigid,
    mat4_mul,
    mat4_transform_point,
    mat4_translation,
)

ONSHAPE_URL_RE = re.compile(
    r"https?://(?P<host>[^/]+)/documents/(?P<did>[0-9a-fA-F]+)/(?P<wvm>[wvm])/(?P<wvmid>[0-9a-fA-F]+)/e/(?P<eid>[0-9a-fA-F]+)"
)

ACTUATED_MATE_TYPES = ("REVOLUTE", "CYLINDRICAL", "SLIDER")
ROLLER_KEYWORDS = ("roller", "wheel", "flywheel", "kicker", "spinner", "intake_bar", "shooter", "spindexer")
ORIGIN_CONNECTOR_NAMES = ("yacsim_origin", "origin_cube", "robot_origin")
DEFAULT_MATE_NAME_RE = re.compile(r"^(revolute|cylindrical|slider|fastened|planar)_?\d+$", re.IGNORECASE)

ROLLER_PALETTE: List[Tuple[Tuple[float, float, float, float], Tuple[float, float, float, float]]] = [
    ((0.92, 0.25, 0.20, 1.0), (0.98, 0.92, 0.20, 1.0)),  # Red / Yellow
    ((0.15, 0.65, 0.95, 1.0), (0.95, 0.95, 0.95, 1.0)),  # Blue / White
    ((0.20, 0.80, 0.45, 1.0), (0.95, 0.95, 0.95, 1.0)),  # Green / White
    ((0.95, 0.55, 0.12, 1.0), (0.15, 0.15, 0.18, 1.0)),  # Orange / Charcoal
    ((0.68, 0.28, 0.92, 1.0), (0.98, 0.88, 0.22, 1.0)),  # Purple / Gold
]


@dataclass(frozen=True)
class OnshapeDocumentRef:
    host: str
    did: str
    wvm: str
    wvmid: str
    eid: str

    @property
    def base_url(self) -> str:
        return f"https://{self.host}"

    @property
    def web_url(self) -> str:
        return f"https://{self.host}/documents/{self.did}/{self.wvm}/{self.wvmid}/e/{self.eid}"


def parse_onshape_url(url: str) -> OnshapeDocumentRef:
    m = ONSHAPE_URL_RE.search(url.strip())
    if not m:
        raise ValueError(
            f"Unrecognized Onshape URL: {url!r}. Expected "
            "https://cad.onshape.com/documents/<did>/<w|v|m>/<wvmid>/e/<eid>"
        )
    return OnshapeDocumentRef(
        host=m.group("host"),
        did=m.group("did"),
        wvm=m.group("wvm"),
        wvmid=m.group("wvmid"),
        eid=m.group("eid"),
    )


def parse_rename_map(raw: Optional[str]) -> Dict[str, Tuple[str, Optional[str]]]:
    """Parses '--rename Revolute_1=Turret:revolute,Slider_1=Climber:prismatic'."""
    out: Dict[str, Tuple[str, Optional[str]]] = {}
    if not raw:
        return out
    for entry in raw.split(","):
        entry = entry.strip()
        if not entry or "=" not in entry:
            continue
        src, dst = entry.split("=", 1)
        src_key = re.sub(r"[^A-Za-z0-9_]+", "_", src.strip()).strip("_")
        if ":" in dst:
            new_name, forced_type = dst.split(":", 1)
            out[src_key] = (new_name.strip(), forced_type.strip().lower())
        else:
            out[src_key] = (dst.strip(), None)
    return out


def _gltf_json_to_glb(gltf_bytes: bytes, bin_bytes: bytes = b"") -> bytes:
    """Converts a text .gltf JSON (with embedded data: URI or separate .bin) into binary GLB 2.0."""
    doc = json.loads(gltf_bytes.decode("utf-8"))
    if not bin_bytes and doc.get("buffers"):
        uri = doc["buffers"][0].get("uri", "")
        if uri.startswith("data:"):
            bin_bytes = base64.b64decode(uri.split(",", 1)[1])
            del doc["buffers"][0]["uri"]
    elif doc.get("buffers") and "uri" in doc["buffers"][0]:
        del doc["buffers"][0]["uri"]
    if doc.get("buffers"):
        doc["buffers"][0]["byteLength"] = len(bin_bytes)
    jb = json.dumps(doc, separators=(",", ":")).encode("utf-8")
    jb += b" " * ((4 - len(jb) % 4) % 4)
    bb = bytearray(bin_bytes)
    bb += b"\x00" * ((4 - len(bb) % 4) % 4)
    total = 12 + 8 + len(jb) + (8 + len(bb) if bb else 0)
    out = bytearray()
    out += struct.pack("<III", 0x46546C67, 2, total)
    out += struct.pack("<II", len(jb), 0x4E4F534A) + jb
    if bb:
        out += struct.pack("<II", len(bb), 0x004E4942) + bb
    return bytes(out)


def _normalize_onshape_gltf_to_glb(blob: bytes, output_path: Path) -> bytes:
    """Ensures Onshape's GLTF translation output (text .gltf, .zip, or .glb) is saved as binary GLB 2.0."""
    if blob[:4] == b"glTF":
        return blob
    if blob[:2] == b"PK":
        import io
        with zipfile.ZipFile(io.BytesIO(blob)) as zf:
            names = zf.namelist()
            glb_name = next((n for n in names if n.lower().endswith(".glb")), None)
            if glb_name:
                return zf.read(glb_name)
            gltf_name = next(n for n in names if n.lower().endswith(".gltf"))
            bin_name = next((n for n in names if n.lower().endswith(".bin")), None)
            return _gltf_json_to_glb(zf.read(gltf_name), zf.read(bin_name) if bin_name else b"")
    if blob.lstrip()[:1] == b"{":
        return _gltf_json_to_glb(blob)
    raise RuntimeError(f"Unexpected Onshape GLTF export format for {output_path.name}: {blob[:16]!r}")


class OnshapeRestClient:
    """Minimal stdlib-only Onshape REST API v6 client using HTTP Basic Auth."""

    def __init__(self, ref: OnshapeDocumentRef, access_key: str, secret_key: str, timeout: float = 60.0):
        self.ref = ref
        self.timeout = timeout
        token = base64.b64encode(f"{access_key}:{secret_key}".encode("utf-8")).decode("ascii")
        self._auth_header = f"Basic {token}"
        self._link_mass_props_cache: Dict[Tuple[Any, ...], Optional[Dict[str, Any]]] = {}

    def _request(
        self,
        method: str,
        path: str,
        query: Optional[Dict[str, str]] = None,
        body: Optional[Dict[str, Any]] = None,
        accept: str = "application/json",
    ) -> bytes:
        url = f"{self.ref.base_url}{path}"
        if query:
            url += "?" + urllib.parse.urlencode(query)
        headers = {"Authorization": self._auth_header, "Accept": accept}
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                return resp.read()
        except urllib.error.HTTPError as e:
            detail = e.read().decode("utf-8", errors="replace")[:500]
            raise RuntimeError(f"Onshape API {method} {path} failed ({e.code}): {detail}") from e

    def get_assembly_definition(self) -> Dict[str, Any]:
        path = f"/api/v6/assemblies/d/{self.ref.did}/{self.ref.wvm}/{self.ref.wvmid}/e/{self.ref.eid}"
        raw = self._request(
            "GET",
            path,
            query={
                "includeMateFeatures": "true",
                "includeMateConnectors": "true",
                "includeNonSolids": "false",
            },
        )
        return json.loads(raw.decode("utf-8"))

    def get_assembly_mass_properties(self) -> Dict[str, Any]:
        path = f"/api/v6/assemblies/d/{self.ref.did}/{self.ref.wvm}/{self.ref.wvmid}/e/{self.ref.eid}/massproperties"
        return json.loads(self._request("GET", path).decode("utf-8"))

    def get_link_mass_properties(self, instance: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        """Fetches mass properties for one part or subassembly instance, in that instance's own frame.

        Repeated instances of the same CAD (such as four swerve modules) share one request.
        """
        did, eid = instance.get("documentId"), instance.get("elementId")
        if not did or not eid:
            return None
        if instance.get("documentVersion"):
            wvm, wvmid = "v", instance["documentVersion"]
        elif did == self.ref.did:
            wvm, wvmid = self.ref.wvm, self.ref.wvmid
        elif instance.get("documentMicroversion"):
            wvm, wvmid = "m", instance["documentMicroversion"]
        else:
            return None
        part_id = None if instance.get("type") == "Assembly" else instance.get("partId")
        if part_id is None and instance.get("type") != "Assembly":
            return None
        configuration = instance.get("fullConfiguration") or instance.get("configuration")
        key = (did, wvm, wvmid, eid, part_id, configuration)
        if key in self._link_mass_props_cache:
            return self._link_mass_props_cache[key]

        location = f"d/{did}/{wvm}/{wvmid}/e/{eid}"
        if part_id is None:
            path = f"/api/v6/assemblies/{location}/massproperties"
        else:
            path = f"/api/v6/parts/{location}/partid/{urllib.parse.quote(part_id, safe='')}/massproperties"
        query = {"configuration": configuration} if configuration and configuration != "default" else None
        result: Optional[Dict[str, Any]]
        try:
            result = json.loads(self._request("GET", path, query=query).decode("utf-8"))
        except RuntimeError as e:
            print(f"[Warning] No mass properties for {instance.get('name', eid)!r}: {e}", file=sys.stderr)
            result = None
        if result is not None and "bodies" in result:
            bodies = result["bodies"] or {}
            result = bodies.get(part_id) or next(iter(bodies.values()), None)
        self._link_mass_props_cache[key] = result
        return result

    def get_assembly_bounding_boxes(self) -> Dict[str, Any]:
        path = f"/api/v6/assemblies/d/{self.ref.did}/{self.ref.wvm}/{self.ref.wvmid}/e/{self.ref.eid}/boundingboxes"
        return json.loads(self._request("GET", path).decode("utf-8"))

    def export_assembly_gltf(
        self,
        output_path: Path,
        did: Optional[str] = None,
        wvm: Optional[str] = None,
        wvmid: Optional[str] = None,
        eid: Optional[str] = None,
        resolution: str = "coarse",
        poll_interval_sec: float = 2.0,
        max_wait_sec: float = 300.0,
    ) -> Path:
        d = did or self.ref.did
        t_wvm = wvm or self.ref.wvm
        t_wvmid = wvmid or self.ref.wvmid
        e = eid or self.ref.eid
        trans_path = f"/api/v6/assemblies/d/{d}/{t_wvm}/{t_wvmid}/e/{e}/translations"
        payload = {
            "formatName": "GLTF",
            "storeInDocument": False,
            "resolution": resolution,
            "flattenAssemblies": False,
            "includeExportIds": True,
        }
        job = json.loads(self._request("POST", trans_path, body=payload).decode("utf-8"))
        job_id = job["id"]

        deadline = time.monotonic() + max_wait_sec
        status = job
        while status.get("requestState") in ("ACTIVE", "QUEUED", None):
            if time.monotonic() > deadline:
                raise TimeoutError(f"Onshape GLTF translation {job_id} timed out after {max_wait_sec}s.")
            time.sleep(poll_interval_sec)
            status = json.loads(self._request("GET", f"/api/v6/translations/{job_id}").decode("utf-8"))

        if status.get("requestState") != "DONE":
            raise RuntimeError(f"Onshape GLTF translation failed: {status.get('failureReason', status)}")

        ext_ids = status.get("resultExternalDataIds") or []
        if not ext_ids:
            raise RuntimeError("Onshape translation completed with no resultExternalDataIds.")

        blob = self._request(
            "GET",
            f"/api/v6/documents/d/{d}/externaldata/{ext_ids[0]}",
            accept="application/octet-stream",
        )
        blob = _normalize_onshape_gltf_to_glb(blob, output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_bytes(blob)
        if len(blob) > 30 * 1024 * 1024:
            print(
                f"[Warning] {output_path.name} is {len(blob) / (1024 * 1024):.1f} MB; "
                "consider suppressing fasteners/bolts in a simplified Onshape Display State or using --resolution coarse.",
                file=sys.stderr,
            )
        return output_path


def _dominant_axis(vec: List[float]) -> Tuple[str, bool]:
    ax, ay, az = abs(vec[0]), abs(vec[1]), abs(vec[2])
    if ax >= ay and ax >= az:
        return ("X", vec[0] < 0.0)
    if ay >= ax and ay >= az:
        return ("Y", vec[1] < 0.0)
    return ("Z", vec[2] < 0.0)


def _is_roller_name(name: str) -> bool:
    low = name.lower()
    return any(kw in low for kw in ROLLER_KEYWORDS)


# Same absolute tolerance as CadPhysicalSpecExtractor.validateInertiaTensor.
TRIANGLE_TOLERANCE_KG_M2 = 1e-9


def validate_inertia_tensor(
    ixx: float, iyy: float, izz: float, ixy: float, ixz: float, iyz: float, label: str = "CAD"
) -> None:
    """Raises ValueError unless the tensor passes the checks of the Java ``validateInertiaTensor``.

    The tensor has to be finite, satisfy the three rigid-body triangle inequalities, and be
    positive-definite by Sylvester's criterion.
    """
    values = (ixx, iyy, izz, ixy, ixz, iyz)
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f"{label}: inertia tensor entries must be finite, got {values}")
    if min(ixx, iyy, izz) <= 0.0:
        raise ValueError(f"{label}: principal inertia moments must be strictly positive, got {values}")
    if 2.0 * max(ixx, iyy, izz) > ixx + iyy + izz + TRIANGLE_TOLERANCE_KG_M2:
        raise ValueError(f"{label}: inertia violates the rigid-body triangle inequality, got {values}")
    det2 = ixx * iyy - ixy * ixy
    det3 = (
        ixx * (iyy * izz - iyz * iyz)
        - ixy * (ixy * izz - iyz * ixz)
        + ixz * (ixy * iyz - iyy * ixz)
    )
    if det2 <= 0.0 or det3 <= 0.0:
        raise ValueError(f"{label}: inertia tensor is not positive-definite (Sylvester), got {values}")


@dataclass(frozen=True)
class RigidMass:
    """Unrounded mass properties. The tensor is about the center of mass."""

    volume: float
    mass: float
    com: List[float]
    inertia: Optional[Mat3]


def _read_rigid_mass(
    raw_mp: Optional[Dict[str, Any]], t_frame_from_cad: Sequence[float], label: str
) -> Optional[RigidMass]:
    """Reads Onshape mass properties and expresses them in the frame that ``t_frame_from_cad`` maps to.

    The signs of the tensor entries are kept. Returns None for a part without mass.
    """
    masses = (raw_mp or {}).get("mass") or []
    mass_kg = float(masses[0]) if masses else 0.0
    if raw_mp is None or mass_kg <= 0.0:
        return None
    volumes = raw_mp.get("volume") or [0.0]
    centroid = [float(c) for c in (raw_mp.get("centroid") or [0.0, 0.0, 0.0])[:3]]
    tensor: Optional[Mat3] = None
    raw_inertia = raw_mp.get("inertia") or []
    if len(raw_inertia) >= 9:
        flat = [float(v) for v in raw_inertia[:9]]
        # Averaging the mirrored entries removes numerical noise only. Real asymmetry is an error.
        scale = max(abs(v) for v in flat)
        if any(abs(flat[a] - flat[b]) > 1e-6 * scale for a, b in ((1, 3), (2, 6), (5, 7))):
            raise ValueError(f"{label}: inertia tensor is not symmetric, got {flat}")
        r = mat3_transform_inertia(mat3_from_mat4(t_frame_from_cad), [flat[0:3], flat[3:6], flat[6:9]])
        tensor = [[0.5 * (r[i][j] + r[j][i]) for j in range(3)] for i in range(3)]
        validate_inertia_tensor(*_tensor_components(tensor), label)
    return RigidMass(float(volumes[0]), mass_kg, mat4_transform_point(t_frame_from_cad, centroid), tensor)


def _tensor_components(i: Mat3) -> Tuple[float, float, float, float, float, float]:
    """Returns (ixx, iyy, izz, ixy, ixz, iyz), the order of MuJoCo ``fullinertia``."""
    return i[0][0], i[1][1], i[2][2], i[0][1], i[0][2], i[1][2]


def _combine_rigid_masses(parts: Sequence[RigidMass]) -> Optional[RigidMass]:
    """Welds parts in one frame together with the parallel-axis theorem."""
    if not parts:
        return None
    mass = sum(p.mass for p in parts)
    com = [sum(p.mass * p.com[k] for p in parts) / mass for k in range(3)]
    tensor: Optional[Mat3] = None
    if all(p.inertia is not None for p in parts):
        tensor = [[0.0] * 3 for _ in range(3)]
        for p in parts:
            d = [p.com[k] - com[k] for k in range(3)]
            d2 = sum(v * v for v in d)
            for i in range(3):
                for j in range(3):
                    steiner = (d2 if i == j else 0.0) - d[i] * d[j]
                    tensor[i][j] += p.inertia[i][j] + p.mass * steiner
    return RigidMass(sum(p.volume for p in parts), mass, com, tensor)


def _mass_entry(body: Optional[RigidMass], label: str) -> Optional[Dict[str, Any]]:
    """Rounds mass properties to manifest form."""
    if body is None:
        return None
    out: Dict[str, Any] = {
        "volumeCubicMeters": round(body.volume, 9),
        "massKilograms": round(body.mass, 6),
        "centerOfMassMeters": [round(c, 6) for c in body.com],
    }
    if body.inertia is not None:
        # 12 decimals keep the small tensors of parts that weigh a few grams.
        values = [round(v, 12) + 0.0 for v in _tensor_components(body.inertia)]
        validate_inertia_tensor(*values, label)
        out.update(zip(("ixxKgM2", "iyyKgM2", "izzKgM2", "ixyKgM2", "ixzKgM2", "iyzKgM2"), values))
    return out


OccurrencePath = Tuple[str, ...]


@dataclass(frozen=True)
class AssemblyScope:
    """One placed assembly: the root, or a subassembly instance at any depth."""

    path: OccurrencePath  # Occurrence path of this assembly. Empty for the root.
    names: Tuple[str, ...]  # Instance names along the path.
    definition: Dict[str, Any]

    @property
    def prefix(self) -> str:
        return "_".join(filter(None, map(_sanitize_name, self.names)))


def _sanitize_name(raw: str) -> str:
    return re.sub(r"[^A-Za-z0-9_]+", "_", raw.strip()).strip("_")


class AssemblyTree:
    """Placed assemblies, instances, and transforms of an Onshape assembly definition.

    Onshape lists the features of a nested assembly once in ``subAssemblies``, with occurrence paths
    relative to that assembly. ``rootAssembly.occurrences`` holds the full paths of all instances.
    """

    def __init__(self, assembly_def: Dict[str, Any]):
        self.root = assembly_def.get("rootAssembly", {})
        self._sub_definitions = assembly_def.get("subAssemblies") or []
        self.transforms: Dict[OccurrencePath, List[float]] = {}
        self._transform_by_leaf: Dict[str, List[float]] = {}
        for occ in self.root.get("occurrences", []):
            path = tuple(occ.get("path") or [])
            tf = occ.get("transform")
            if path and tf and len(tf) == 16:
                self.transforms[path] = [float(v) for v in tf]
                self._transform_by_leaf[path[-1]] = self.transforms[path]

        self.instances: Dict[OccurrencePath, Dict[str, Any]] = {}
        self.scopes: List[AssemblyScope] = [AssemblyScope((), (), self.root)]
        # The list grows while it is read, so parents always come before their children.
        for scope in self.scopes:
            for inst in scope.definition.get("instances", []):
                if "id" not in inst or inst.get("suppressed"):
                    continue
                path = scope.path + (inst["id"],)
                self.instances[path] = inst
                definition = self._find_definition(inst) if inst.get("type") == "Assembly" else None
                if definition is not None:
                    names = scope.names + (inst.get("name") or inst["id"],)
                    self.scopes.append(AssemblyScope(path, names, definition))

    def _find_definition(self, inst: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        if not inst.get("elementId"):
            return None
        same_element = [
            d for d in self._sub_definitions
            if d.get("elementId") == inst["elementId"] and d.get("documentId") == inst.get("documentId")
        ]
        # One element can appear in several configurations or microversions.
        keys = ("documentMicroversion", "fullConfiguration", "configuration")
        return max(
            same_element,
            key=lambda d: sum(d.get(k) == inst.get(k) for k in keys),
            default=None,
        )

    def find_transform(self, path: OccurrencePath) -> Optional[List[float]]:
        if not path:
            return mat4_identity()
        return self.transforms.get(path) or self._transform_by_leaf.get(path[-1])

    def transform(self, path: OccurrencePath) -> List[float]:
        return self.find_transform(path) or mat4_identity()

    def features(self, feature_type: str) -> Iterator[Tuple[AssemblyScope, Dict[str, Any]]]:
        for scope in self.scopes:
            for feat in scope.definition.get("features", []):
                if feat.get("featureType") == feature_type and not feat.get("suppressed"):
                    yield scope, feat

    def mate_connectors(self) -> Iterator[Tuple[AssemblyScope, str, List[float], OccurrencePath]]:
        """Yields the assembly, name, CAD-frame transform, and owning instance of each mate connector."""
        for scope, feat in self.features("mateConnector"):
            fd = feat.get("featureData", {})
            cs = fd.get("mateConnectorCS") or fd.get("matedCS")
            if cs:
                owner = scope.path + tuple(fd.get("occurrence") or [])
                name = (fd.get("name") or "").strip()
                yield scope, name, mat4_mul(self.transform(owner), mat4_from_mated_cs(cs)), owner


CAMERA_NAME_PREFIXES = (
    "cam_",
    "cam-",
    "camera_",
    "camera-",
    "yacsim_cam_",
    "yacsim_camera_",
)
CAMERA_NAME_KEYWORDS = (
    "limelight",
    "photon",
    "arducam",
    "ov9281",
    "ov2311",
    "questnav",
    "apriltag_cam",
    "vision_cam",
)
# Ordered from most specific to least specific so "limelight4" matches before "limelight3"/"limelight".
CAMERA_MODEL_PRESETS: Tuple[Tuple[str, float, Tuple[int, int]], ...] = (
    ("limelight4", 82.0, (1280, 800)),
    ("limelight_4", 82.0, (1280, 800)),
    ("ll4", 82.0, (1280, 800)),
    ("limelight3g", 82.0, (1280, 960)),
    ("limelight_3g", 82.0, (1280, 960)),
    ("ll3g", 82.0, (1280, 960)),
    ("limelight3", 63.3, (1280, 960)),
    ("limelight_3", 63.3, (1280, 960)),
    ("ll3", 63.3, (1280, 960)),
    ("limelight2", 59.6, (960, 720)),
    ("limelight_2", 59.6, (960, 720)),
    ("ll2", 59.6, (960, 720)),
    ("ov9281", 70.0, (1280, 800)),
    ("ov2311", 70.0, (1600, 1200)),
    ("questnav", 110.0, (1280, 720)),
)
DEFAULT_CAMERA_FOV_DEGREES = 70.0
DEFAULT_CAMERA_RESOLUTION = [1280, 720]


def _normalize_lookup_key(raw: str) -> str:
    cleaned = raw.strip().lower()
    for prefix in ("yacsim_camera_", "yacsim_cam_", "yacsim_", "camera_", "camera-", "cam_", "cam-"):
        if cleaned.startswith(prefix):
            cleaned = cleaned[len(prefix):]
            break
    return re.sub(r"[\s_\-]+", "", cleaned)


def _is_camera_name(raw_name: str) -> bool:
    low = (raw_name or "").strip().lower()
    if not low or any(tag in low for tag in ORIGIN_CONNECTOR_NAMES):
        return False
    return low.startswith(CAMERA_NAME_PREFIXES) or any(kw in low for kw in CAMERA_NAME_KEYWORDS)


def _infer_camera_optics(raw_name: str) -> Tuple[float, List[int]]:
    low = (raw_name or "").strip().lower().replace("-", "_")
    compact = low.replace("_", "").replace(" ", "")
    for token, fov_deg, res in CAMERA_MODEL_PRESETS:
        if token in low or token.replace("_", "") in compact:
            return fov_deg, [res[0], res[1]]
    return DEFAULT_CAMERA_FOV_DEGREES, list(DEFAULT_CAMERA_RESOLUTION)


def _clean_camera_name(raw_name: str, fallback_idx: int) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_]+", "_", (raw_name or "").strip()).strip("_")
    for prefix in ("yacsim_camera_", "yacsim_cam_", "yacsim_", "camera_", "cam_"):
        if cleaned.lower().startswith(prefix) and len(cleaned) > len(prefix):
            cleaned = cleaned[len(prefix):].lstrip("_")
            break
    return cleaned or f"Camera_{fallback_idx}"


def _extract_cameras(
    tree: AssemblyTree,
    t_cad_to_robot: List[float],
    ground_shift_z: float = 0.0,
) -> List[Dict[str, Any]]:
    """Extracts robot-to-camera WPILib SE(3) transforms from Onshape camera mate connectors and instances."""
    cameras: List[Dict[str, Any]] = []
    seen: Dict[str, List[AssemblyScope]] = {}
    used_names = set()

    def add_camera(scope: AssemblyScope, raw_name: str, t_cad_to_cam: List[float]) -> None:
        # A connector and a part with the same name are one camera. Two placements of the same
        # subassembly hold two cameras.
        key = _normalize_lookup_key(raw_name)
        owners = seen.setdefault(key, [])
        if any(o.path == scope.path or o.definition is not scope.definition for o in owners):
            return
        owners.append(scope)
        name = _clean_camera_name(raw_name, len(cameras))
        if name in used_names and scope.prefix:
            name = f"{scope.prefix}_{name}"
        used_names.add(name)

        t_robot_to_cam = mat4_mul(t_cad_to_robot, t_cad_to_cam)
        pos = mat4_translation(t_robot_to_cam)
        pos[2] = round(pos[2] + ground_shift_z, 6)
        r_cam = mat3_from_mat4(t_robot_to_cam)
        fov_deg, res = _infer_camera_optics(raw_name)
        cameras.append({
            "name": name,
            "position": pos,
            "rpyRadians": mat3_to_rpy_radians(r_cam),
            "rotations": mat3_to_advantagescope_rotations(r_cam),
            "fovDegrees": fov_deg,
            "resolution": res,
        })

    # Pass 1: Explicit camera mate connectors (highest precision optical frame)
    for scope, raw_name, t_connector, _ in tree.mate_connectors():
        if _is_camera_name(raw_name):
            add_camera(scope, raw_name, t_connector)

    # Pass 2: Camera part/subassembly instances not already covered by a mate connector
    for scope in tree.scopes:
        for inst in scope.definition.get("instances", []):
            raw_name = (inst.get("name") or "").strip()
            if not inst.get("id") or inst.get("suppressed") or not _is_camera_name(raw_name):
                continue
            t_occ = tree.find_transform(scope.path + (inst["id"],))
            if t_occ is not None:
                add_camera(scope, raw_name, t_occ)

    return cameras


def _find_robot_origin_transform(tree: AssemblyTree) -> List[float]:
    for _, name, t_connector, _ in tree.mate_connectors():
        if any(tag in name.lower() for tag in ORIGIN_CONNECTOR_NAMES):
            return mat4_invert_rigid(t_connector)
    return mat4_identity()


@dataclass(frozen=True)
class ActuatedMate:
    """A REVOLUTE, CYLINDRICAL, or SLIDER mate with full occurrence paths from the root."""

    scope: AssemblyScope
    raw_name: str
    mate_type: str
    data: Dict[str, Any]
    parent_path: OccurrencePath
    child_path: OccurrencePath

    @property
    def moving_path(self) -> OccurrencePath:
        """The instance that moves as one piece: the direct child of the assembly with the mate."""
        return self.child_path[: len(self.scope.path) + 1]


def _find_actuated_mates(tree: AssemblyTree) -> List[ActuatedMate]:
    mates = []
    for scope, feat in tree.features("mate"):
        fd = feat.get("featureData", {})
        mate_type = (fd.get("mateType") or "FASTENED").upper()
        mated = fd.get("matedEntities") or []
        if mate_type not in ACTUATED_MATE_TYPES or len(mated) < 2:
            continue
        mates.append(ActuatedMate(
            scope=scope,
            raw_name=(fd.get("name") or feat.get("id") or "").strip(),
            mate_type=mate_type,
            data=fd,
            parent_path=scope.path + tuple(mated[0].get("matedOccurrence") or []),
            child_path=scope.path + tuple(mated[1].get("matedOccurrence") or []),
        ))
    return mates


class LinkOwnership:
    """Assigns every CAD instance to the one link that it is welded to, or to the chassis.

    An instance follows the moving instance that contains it. FASTENED mates and mate groups extend a
    link to instances next to it. A joint that is not exported cannot move, so it also counts as a weld.
    """

    def __init__(self, tree: AssemblyTree, mates: Sequence[ActuatedMate], named: Sequence["NamedMate"]):
        self._tree = tree
        self._link_by_path: Dict[OccurrencePath, str] = {}
        for nm in named:
            if nm.mate.child_path:
                self._link_by_path.setdefault(nm.mate.moving_path, nm.name)

        exported = {id(nm.mate) for nm in named}
        welds = list(_find_welds(tree))
        welds += [(m.scope, m.parent_path, m.child_path) for m in mates if id(m) not in exported]
        # Each pass assigns at least one more instance, so the loop ends.
        while any([self._weld(*weld) for weld in welds]):
            pass

    def owner(self, path: OccurrencePath) -> str:
        for n in range(len(path), 0, -1):
            if path[:n] in self._link_by_path:
                return self._link_by_path[path[:n]]
        return "Chassis"

    def _weld(self, scope: AssemblyScope, a: OccurrencePath, b: OccurrencePath) -> bool:
        """Lets the side that is still part of the surrounding assembly join the link of the other side."""
        surrounding = self.owner(scope.path)
        for free, moving in ((a, b), (b, a)):
            instance = free[: len(scope.path) + 1]
            link = self.owner(moving)
            if (
                len(instance) > len(scope.path)
                and instance not in self._link_by_path
                and self.owner(free) == surrounding != link
            ):
                self._link_by_path[instance] = link
                return True
        return False

    def parts_by_link(self) -> Dict[str, List[OccurrencePath]]:
        """Lists the leaf instances of each link. Every leaf is in exactly one list."""
        assemblies = {scope.path for scope in self._tree.scopes}
        out: Dict[str, List[OccurrencePath]] = {}
        for path in self._tree.instances:
            if path not in assemblies:
                out.setdefault(self.owner(path), []).append(path)
        return out


def _find_welds(tree: AssemblyTree) -> Iterator[Tuple[AssemblyScope, OccurrencePath, OccurrencePath]]:
    for scope, feat in tree.features("mate"):
        fd = feat.get("featureData", {})
        mated = [scope.path + tuple(m.get("matedOccurrence") or []) for m in fd.get("matedEntities") or []]
        if (fd.get("mateType") or "FASTENED").upper() == "FASTENED" and len(mated) >= 2:
            yield scope, mated[0], mated[1]
    for scope, feat in tree.features("mateGroup"):
        members = feat.get("featureData", {}).get("occurrences") or []
        paths = [scope.path + tuple(m.get("occurrence") or []) for m in members]
        for path in paths[1:]:
            yield scope, paths[0], path


def _joint_transform(tree: AssemblyTree, mate: ActuatedMate, t_cad_to_robot: List[float]) -> List[float]:
    t_robot_to_parent = mat4_mul(t_cad_to_robot, tree.transform(mate.parent_path))
    return mat4_mul(t_robot_to_parent, mat4_from_mated_cs(mate.data["matedEntities"][0].get("matedCS") or {}))


def list_actuated_mates(assembly_def: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Returns a concise summary of all 1-DOF actuated mates (REVOLUTE, CYLINDRICAL, SLIDER)."""
    tree = AssemblyTree(assembly_def)
    t_cad_to_robot = _find_robot_origin_transform(tree)
    rows = []
    for mate in _find_actuated_mates(tree):
        child_inst = tree.instances.get(mate.child_path, {})
        t_joint = _joint_transform(tree, mate, t_cad_to_robot)
        axis_name, inverted = _dominant_axis([t_joint[2], t_joint[6], t_joint[10]])
        rows.append({
            "mateName": _sanitize_name(mate.raw_name or "Mate"),
            "assemblyPath": mate.scope.prefix,
            "mateType": mate.mate_type,
            "childInstance": child_inst.get("name", "<unknown>"),
            "childType": child_inst.get("type", "Part"),
            "axis": ("-" if inverted else "+") + axis_name,
            "originMeters": mat4_translation(t_joint),
        })
    return rows


@dataclass(frozen=True)
class NamedMate:
    """An exported mate with its unique link name."""

    mate: ActuatedMate
    name: str
    base_name: str  # Name before the subassembly prefix, which could contain a roller keyword.
    forced_type: Optional[str]


def _select_and_name_mates(
    mates: List[ActuatedMate],
    only_named_mates: bool,
    mate_prefix: Optional[str],
    rename_map: Dict[str, Tuple[str, Optional[str]]],
) -> List[NamedMate]:
    """Applies the name filters and renames, and makes the names of repeated subassemblies unique."""
    selected = []
    for idx, mate in enumerate(mates):
        name = _sanitize_name(mate.raw_name) or f"Link_{idx}"
        if mate_prefix:
            if not name.lower().startswith(mate_prefix.lower()):
                continue
            name = name[len(mate_prefix):].lstrip("_")
        qualified = f"{mate.scope.prefix}_{name}" if mate.scope.prefix else name
        rename = rename_map.get(qualified) or rename_map.get(name)
        if only_named_mates and rename is None and DEFAULT_MATE_NAME_RE.match(name):
            continue
        base_name, forced_type = rename or (name, None)
        selected.append((mate, base_name, forced_type))

    counts = Counter(base_name for _, base_name, _ in selected)
    used = {"Chassis"}
    out = []
    for mate, base_name, forced_type in selected:
        name = base_name
        if mate.scope.prefix and (counts[base_name] > 1 or name in used):
            name = f"{mate.scope.prefix}_{base_name}"
        candidate, n = name, 2
        while candidate in used:
            candidate, n = f"{name}_{n}", n + 1
        used.add(candidate)
        out.append(NamedMate(mate, candidate, base_name, forced_type))
    return out


def _resolve_parents(tree: AssemblyTree, named: List[NamedMate], ownership: LinkOwnership) -> Dict[str, str]:
    """Maps each link to the link that carries it, or to the chassis."""
    names = {nm.name for nm in named}

    parents: Dict[str, str] = {}
    for nm in named:
        path = nm.mate.parent_path
        parent = ownership.owner(path)
        if parent == "Chassis":
            inst_name = tree.instances.get(path, {}).get("name")
            parent = inst_name if inst_name in names else "Chassis"
        # A closed linkage has no tree form, so the mate that would close the loop goes to the chassis.
        ancestor: Optional[str] = parent
        while ancestor is not None and ancestor != nm.name:
            ancestor = parents.get(ancestor)
        parents[nm.name] = "Chassis" if ancestor == nm.name else parent
    return parents


@dataclass(frozen=True)
class RobotLayout:
    """The exported joints of an assembly, and the link that owns each CAD instance."""

    tree: AssemblyTree
    t_cad_to_robot: List[float]
    named_mates: List[NamedMate]
    ownership: LinkOwnership
    parents: Dict[str, str]
    joint_transforms: Dict[str, List[float]]  # Robot frame, without the ground shift.

    def link_frame(self, link: str) -> List[float]:
        """Maps the CAD frame to a joint frame, which has the axes of the robot."""
        x, y, z = mat4_translation(self.joint_transforms[link])
        t_joint = [1.0, 0.0, 0.0, x, 0.0, 1.0, 0.0, y, 0.0, 0.0, 1.0, z, 0.0, 0.0, 0.0, 1.0]
        return mat4_mul(mat4_invert_rigid(t_joint), self.t_cad_to_robot)


def resolve_layout(
    assembly_def: Dict[str, Any],
    only_named_mates: bool = False,
    mate_prefix: Optional[str] = None,
    rename_map: Optional[Dict[str, Tuple[str, Optional[str]]]] = None,
) -> RobotLayout:
    tree = AssemblyTree(assembly_def)
    t_cad_to_robot = _find_robot_origin_transform(tree)
    mates = _find_actuated_mates(tree)
    named_mates = _select_and_name_mates(mates, only_named_mates, mate_prefix, rename_map or {})
    ownership = LinkOwnership(tree, mates, named_mates)
    return RobotLayout(
        tree=tree,
        t_cad_to_robot=t_cad_to_robot,
        named_mates=named_mates,
        ownership=ownership,
        parents=_resolve_parents(tree, named_mates, ownership),
        joint_transforms={
            nm.name: _joint_transform(tree, nm.mate, t_cad_to_robot) for nm in named_mates
        },
    )


def _measure_links(
    tree: AssemblyTree,
    ownership: LinkOwnership,
    measure: Callable[[Dict[str, Any]], Optional[Dict[str, Any]]],
    frames: Dict[str, List[float]],
) -> Dict[str, RigidMass]:
    """Sums the parts of each link. ``frames`` maps the CAD frame of the root to each link frame."""
    out: Dict[str, RigidMass] = {}
    for link, paths in ownership.parts_by_link().items():
        parts = []
        for path in paths:
            inst = tree.instances[path]
            t_link_from_part = mat4_mul(frames[link], tree.transform(path))
            label = f"{link}: {inst.get('name') or path[-1]}"
            part = _read_rigid_mass(measure(inst), t_link_from_part, label)
            if part is not None:
                parts.append(part)
        body = _combine_rigid_masses(parts)
        if body is not None:
            out[link] = body
    return out


def _warn_if_mass_differs(bodies: Dict[str, RigidMass], robot: Optional[RigidMass]) -> None:
    total = sum(body.mass for body in bodies.values())
    if robot is not None and abs(total - robot.mass) > 1e-3 * robot.mass:
        print(
            f"[Warning] The links weigh {total:.3f} kg together, but Onshape reports {robot.mass:.3f} kg for "
            "the robot. Look for failed mass requests and for mass overrides on subassemblies.",
            file=sys.stderr,
        )


def build_manifest_from_onshape_payloads(
    robot_name: str,
    source_url: str,
    assembly_def: Dict[str, Any],
    mass_props: Optional[Dict[str, Any]] = None,
    bboxes: Optional[Dict[str, Any]] = None,
    generate_roller_meshes: bool = True,
    output_dir: Optional[Path] = None,
    subassembly_export_plan: Optional[List[Dict[str, Any]]] = None,
    only_named_mates: bool = False,
    mate_prefix: Optional[str] = None,
    rename_map: Optional[Dict[str, Tuple[str, Optional[str]]]] = None,
    default_roller_radius_meters: float = 0.0508,
    gltf_yup: bool = False,
    link_mass_props: Optional[Callable[[Dict[str, Any]], Optional[Dict[str, Any]]]] = None,
) -> Dict[str, Any]:
    """Transforms Onshape Assembly Definition + Mass Properties + Bounding Boxes into yacsim-robot.json.

    Filters strictly to 1-DOF actuated mates (REVOLUTE, CYLINDRICAL, SLIDER), ignoring static
    FASTENED/PLANAR/PARALLEL/TANGENT constraint mates, and solves exact AdvantageScope anchors via
    ``T_zero = (T_robot_to_joint)^-1 * T_robot_to_link``.

    Mates inside subassemblies are included at any depth. ``link_mass_props`` returns the Onshape mass
    properties of a part instance, in the frame of that part. Each part counts for one link only, so the
    links and the chassis add up to the robot. Without part masses, the chassis gets ``mass_props``.
    """
    layout = resolve_layout(assembly_def, only_named_mates, mate_prefix, rename_map)
    tree, t_cad_to_robot = layout.tree, layout.t_cad_to_robot

    chassis_zero_pos = mat4_translation(t_cad_to_robot)
    ground_shift_z = 0.0
    if bboxes and bboxes.get("lowZ") is not None:
        ground_shift_z = -float(bboxes["lowZ"])
        chassis_zero_pos[2] = round(chassis_zero_pos[2] + ground_shift_z, 6)
    chassis_r = mat3_from_mat4(t_cad_to_robot)
    if gltf_yup:
        chassis_r = mat3_mul(chassis_r, GLTF_YUP_TO_NWU_R)
    chassis_zero_rots = mat3_to_advantagescope_rotations(chassis_r)

    t_cad_to_chassis = list(t_cad_to_robot)
    t_cad_to_chassis[11] += ground_shift_z
    chassis_entry: Dict[str, Any] = {
        "name": "Chassis",
        "meshFile": "model.glb",
        "zeroedPosition": chassis_zero_pos,
        "zeroedRotations": chassis_zero_rots,
        "collisionEnabled": True,
    }

    links: List[Dict[str, Any]] = []
    joints: List[Dict[str, Any]] = []
    roller_color_idx = 0

    parents, joint_transforms = layout.parents, layout.joint_transforms
    link_frames = {"Chassis": t_cad_to_chassis}

    for next_model_idx, nm in enumerate(layout.named_mates):
        mate, child_name, forced_type = nm.mate, nm.name, nm.forced_type
        fd, mate_type = mate.data, mate.mate_type
        child_inst = tree.instances.get(mate.child_path, {})
        parent_name = parents[child_name]
        t_robot_to_link = mat4_mul(t_cad_to_robot, tree.transform(mate.child_path))
        t_robot_to_joint = joint_transforms[child_name]

        origin = mat4_translation(t_robot_to_joint)
        z_axis_robot = [t_robot_to_joint[2], t_robot_to_joint[6], t_robot_to_joint[10]]
        axis_name, inverted = _dominant_axis(z_axis_robot)

        # Joint frames keep the axes of the robot, so only the pivot position matters.
        t_joint_runtime = [
            1.0, 0.0, 0.0, origin[0],
            0.0, 1.0, 0.0, origin[1],
            0.0, 0.0, 1.0, origin[2],
            0.0, 0.0, 0.0, 1.0,
        ]
        link_frames[child_name] = layout.link_frame(child_name)
        if parent_name in joint_transforms:
            parent_origin = mat4_translation(joint_transforms[parent_name])
            joint_origin = [round(o - p, 6) for o, p in zip(origin, parent_origin)]
        else:
            joint_origin = origin

        min_lim = fd.get("minLimit")
        max_lim = fd.get("maxLimit")

        if forced_type in ("revolute", "prismatic", "continuous", "fixed"):
            j_type = forced_type
        elif mate_type == "SLIDER":
            j_type = "prismatic"
        elif _is_roller_name(nm.base_name) or _is_roller_name(child_inst.get("name", "")):
            j_type = "continuous"
        elif mate_type in ("REVOLUTE", "CYLINDRICAL") and min_lim is None and max_lim is None:
            j_type = "continuous"
        else:
            j_type = "revolute"

        mesh_file = f"model_{next_model_idx}.glb"

        wheel_radius = None
        if j_type == "continuous":
            # Never assign the whole-robot root bbox half-width as a wheel radius!
            wheel_radius = default_roller_radius_meters
            if generate_roller_meshes and output_dir is not None:
                c1, c2 = ROLLER_PALETTE[roller_color_idx % len(ROLLER_PALETTE)]
                roller_color_idx += 1
                generate_striped_roller_glb(
                    output_dir / mesh_file,
                    radius_meters=wheel_radius,
                    width_meters=max(0.12, wheel_radius * 4.0),
                    axis=axis_name,
                    primary_rgba=c1,
                    stripe_rgba=c2,
                )
            zeroed_pos = [0.0, 0.0, 0.0]
            zeroed_rots: List[Dict[str, Any]] = []
        else:
            zeroed_pos, zeroed_rots = compute_zeroed_transform(
                t_joint_runtime, t_robot_to_link, include_gltf_yup_to_nwu=gltf_yup
            )
            if (
                subassembly_export_plan is not None
                and child_inst.get("type") == "Assembly"
                and child_inst.get("documentId")
                and child_inst.get("elementId")
            ):
                subassembly_export_plan.append({
                    "meshFile": mesh_file,
                    "documentId": child_inst["documentId"],
                    "elementId": child_inst["elementId"],
                    "documentVersion": child_inst.get("documentVersion"),
                })

        link_entry: Dict[str, Any] = {
            "name": child_name,
            "meshFile": mesh_file,
            "zeroedPosition": zeroed_pos,
            "zeroedRotations": zeroed_rots,
            "collisionEnabled": j_type != "continuous",
        }
        links.append(link_entry)

        joint_entry: Dict[str, Any] = {
            "name": child_name,
            "type": j_type,
            "parentLink": parent_name,
            "childLink": child_name,
            "originMeters": joint_origin,
            "originRpyRadians": [0.0, 0.0, 0.0],
            "axis": axis_name,
        }
        if inverted:
            joint_entry["inverted"] = True
        if min_lim is not None:
            joint_entry["minLimit"] = round(float(min_lim), 8)
        if max_lim is not None:
            joint_entry["maxLimit"] = round(float(max_lim), 8)
        if wheel_radius is not None:
            joint_entry["wheelRadiusMeters"] = wheel_radius
        joints.append(joint_entry)

    robot = _read_rigid_mass(mass_props, t_cad_to_chassis, "Chassis")
    bodies: Dict[str, RigidMass] = {}
    if link_mass_props is not None:
        bodies = _measure_links(tree, layout.ownership, link_mass_props, link_frames)
        _warn_if_mass_differs(bodies, robot)
    if not bodies and robot is not None:
        bodies = {"Chassis": robot}
    for entry in [*links, chassis_entry]:
        link_mp = _mass_entry(bodies.get(entry["name"]), entry["name"])
        if link_mp:
            entry["massProperties"] = link_mp

    return {
        "schemaVersion": "1.0",
        "robotName": robot_name,
        "sourceUrl": source_url,
        "extensionXyMarginMeters": 0.35,
        "extensionMaxHeightMeters": 1.85,
        "ignoreRestingOverlaps": True,
        "autoGroundChassis": False,
        "disableAdvantageScopeSimplification": False,
        "chassis": chassis_entry,
        "links": links,
        "joints": joints,
        "cameras": _extract_cameras(tree, t_cad_to_robot, ground_shift_z),
    }


def augment_manifest_with_roller_meshes(
    manifest_path: Path,
    default_width_meters: float = 0.28,
) -> Dict[str, Any]:
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    out_dir = manifest_path.parent
    links: List[Dict[str, Any]] = manifest.setdefault("links", [])
    existing_link_by_name = {l["name"]: l for l in links}

    used_indices = set()
    for l in links:
        m = re.match(r"model_(\d+)\.glb$", l.get("meshFile", ""))
        if m:
            used_indices.add(int(m.group(1)))
    next_idx = (max(used_indices) + 1) if used_indices else 0

    roller_color_idx = 0
    for joint in manifest.get("joints", []):
        if str(joint.get("type", "")).lower() != "continuous":
            continue
        radius = float(joint.get("wheelRadiusMeters") or 0.0508)
        axis = str(joint.get("axis") or "Y").upper()
        joint_name = joint["name"]
        link_name = f"{joint_name}Mesh"

        if link_name in existing_link_by_name:
            mesh_file = existing_link_by_name[link_name]["meshFile"]
        else:
            mesh_file = f"model_{next_idx}.glb"
            next_idx += 1
            link_entry = {
                "name": link_name,
                "meshFile": mesh_file,
                "zeroedPosition": [0.0, 0.0, 0.0],
                "zeroedRotations": [],
                "collisionEnabled": False,
            }
            links.append(link_entry)
            existing_link_by_name[link_name] = link_entry

        joint["childLink"] = link_name
        c1, c2 = ROLLER_PALETTE[roller_color_idx % len(ROLLER_PALETTE)]
        roller_color_idx += 1
        width = 0.38 if "intake" in joint_name.lower() or "hopper" in joint_name.lower() else default_width_meters
        generate_striped_roller_glb(
            out_dir / mesh_file,
            radius_meters=radius,
            width_meters=width,
            axis=axis,
            primary_rgba=c1,
            stripe_rgba=c2,
        )

    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return manifest


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="YACSim Phase 2 Onshape-to-yacsim-robot.json Exporter & Automatic Anchor Solver"
    )
    parser.add_argument("--url", help="Onshape assembly URL (https://cad.onshape.com/documents/.../e/...)")
    parser.add_argument("--robot-name", default="OnshapeRobot", help="Robot name for yacsim-robot.json")
    parser.add_argument("--out", type=Path, help="Output directory for yacsim-robot.json and model*.glb")
    parser.add_argument("--resolution", default="coarse", choices=("coarse", "medium", "fine"))
    parser.add_argument("--skip-glb-export", action="store_true", help="Export manifest JSON only (skip Onshape GLTF download)")
    parser.add_argument("--list-mates", action="store_true", help="Print all 1-DOF mates (name, child part, axis, origin) without exporting GLBs")
    parser.add_argument("--only-named", action="store_true", help="Skip default Onshape names (Revolute_1, Slider_2, etc.) unless listed in --rename")
    parser.add_argument("--prefix", help="Only export mates starting with this prefix (e.g. yacsim_) and strip it from the manifest name")
    parser.add_argument("--rename", help="Map Onshape mate names to mechanism names/types: e.g. Revolute_1=Turret:revolute,Slider_1=Climber:prismatic")
    parser.add_argument("--roller-radius", type=float, default=0.0508, help="Default wheel/roller radius in meters for continuous joints (default 0.0508 = 2 in)")
    parser.add_argument("--gltf-yup", action="store_true", help="Apply Y-up -> Z-up (x:90, z:90) rotation for Y-up glTF exports (Onshape REST API GLTF is Z-up natively)")
    parser.add_argument("--emit-mjcf", type=Path, metavar="XML", help="Also write the robot as MJCF for the YAPS RobotModel")
    parser.add_argument("--belt-width", type=float, default=0.05, metavar="M", help="Width of belt_* surfaces in the MJCF (default 0.05)")
    parser.add_argument("--belt-speed", type=float, default=0.0, metavar="M/S", help="Surface speed of belt_* from _1 to _2 in the MJCF (default 0)")
    parser.add_argument(
        "--augment-rollers",
        type=Path,
        help="Offline mode: generate striped 3D spinning roller .glb meshes for all continuous joints in an existing yacsim-robot.json",
    )
    args = parser.parse_args(argv)

    if args.augment_rollers:
        manifest = augment_manifest_with_roller_meshes(args.augment_rollers)
        roller_count = sum(1 for j in manifest.get("joints", []) if j.get("type") == "continuous")
        print(f"Augmented {args.augment_rollers} with {roller_count} spinning 3D roller .glb meshes.")
        return 0

    if not args.url:
        parser.error("Provide --url <onshape_url> (or --augment-rollers <manifest.json>).")

    access_key = os.environ.get("ONSHAPE_ACCESS_KEY", "").strip()
    secret_key = os.environ.get("ONSHAPE_SECRET_KEY", "").strip()
    if not access_key or not secret_key:
        print(
            "Error: Set ONSHAPE_ACCESS_KEY and ONSHAPE_SECRET_KEY environment variables first.\n"
            "Create keys in Onshape under My Account -> Developer -> API Keys.",
            file=sys.stderr,
        )
        return 2

    ref = parse_onshape_url(args.url)
    client = OnshapeRestClient(ref, access_key, secret_key)
    print(f"Fetching assembly definition from {ref.web_url} ...")
    asm_def = client.get_assembly_definition()

    if args.list_mates:
        rows = list_actuated_mates(asm_def)
        print(f"Found {len(rows)} actuated 1-DOF mates (excluding FASTENED/PLANAR/etc.):")
        print(f"{'Mate':<18} {'Type':<12} {'Axis':<5} {'Origin (m)':<32} {'Child Instance'}")
        print("-" * 95)
        for r in rows:
            where = f" in {r['assemblyPath']}" if r["assemblyPath"] else ""
            print(f"{r['mateName']:<18} {r['mateType']:<12} {r['axis']:<5} {str(r['originMeters']):<32} {r['childInstance']} ({r['childType']}){where}")
        return 0

    if not args.out:
        parser.error("Provide --out <dir> when exporting (or use --list-mates to inspect mates).")

    print("Fetching exact CAD mass properties & bounding boxes ...")
    mass_props = client.get_assembly_mass_properties()
    bboxes = client.get_assembly_bounding_boxes()

    args.out.mkdir(parents=True, exist_ok=True)
    sub_plan: List[Dict[str, Any]] = []
    manifest = build_manifest_from_onshape_payloads(
        robot_name=args.robot_name,
        source_url=ref.web_url,
        assembly_def=asm_def,
        mass_props=mass_props,
        bboxes=bboxes,
        generate_roller_meshes=True,
        output_dir=args.out,
        subassembly_export_plan=sub_plan,
        only_named_mates=args.only_named,
        mate_prefix=args.prefix,
        rename_map=parse_rename_map(args.rename),
        default_roller_radius_meters=args.roller_radius,
        gltf_yup=args.gltf_yup,
        link_mass_props=client.get_link_mass_properties,
    )

    mjcf = None
    if args.emit_mjcf:
        from robot_mjcf import build_robot_mjcf

        layout = resolve_layout(asm_def, args.only_named, args.prefix, parse_rename_map(args.rename))
        try:
            mjcf = build_robot_mjcf(manifest, layout, args.belt_width, args.belt_speed)
        except ValueError as e:
            print(f"Error: No MJCF for this assembly: {e}", file=sys.stderr)
            return 1

    if not args.skip_glb_export:
        print(f"Exporting root assembly model.glb (resolution={args.resolution}) ...")
        client.export_assembly_gltf(args.out / "model.glb", resolution=args.resolution)
        for item in sub_plan:
            wvm_type = "v" if item.get("documentVersion") else ref.wvm
            wvm_id = item.get("documentVersion") or ref.wvmid
            print(f"Exporting subassembly {item['meshFile']} ...")
            client.export_assembly_gltf(
                args.out / item["meshFile"],
                did=item["documentId"],
                wvm=wvm_type,
                wvmid=wvm_id,
                eid=item["elementId"],
                resolution=args.resolution,
            )

    manifest_file = args.out / "yacsim-robot.json"
    manifest_file.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(
        f"Wrote {manifest_file} ({len(manifest['links'])} links, {len(manifest['joints'])} joints, "
        f"{len(sub_plan)} subassembly GLBs)."
    )
    if mjcf is not None:
        args.emit_mjcf.parent.mkdir(parents=True, exist_ok=True)
        args.emit_mjcf.write_text(mjcf, encoding="utf-8")
        print(f"Wrote {args.emit_mjcf}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
