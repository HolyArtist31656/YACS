# SPDX-License-Identifier: LGPL-3.0-or-later
"""Naming schema for Onshape mate connectors that become MJCF elements.

``roller_intake`` is a ``roller`` connector labelled ``intake``. Some kinds need numbered connectors:
``closing_<name>_1`` and ``closing_<name>_2`` are the two ends that close a linkage.
"""

from __future__ import annotations

import re
from collections import Counter
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from yacsim_onshape_exporter import AssemblyTree, OccurrencePath

CONNECTOR_KINDS = (
    "roller", "belt", "beambreak", "colorsensor", "canrange", "closing", "piston", "channel",
    "cam", "swerve",
)
KIND_ALIASES = {"loop": "closing", "tof": "canrange", "camera": "cam"}
_NAME_RE = re.compile(
    rf"^({'|'.join((*CONNECTOR_KINDS, *KIND_ALIASES))})[_-](.*[A-Za-z0-9].*)$", re.IGNORECASE
)
_NUMBERED_RE = re.compile(r"^(.+)_([1-9][0-9]*)$")


@dataclass(frozen=True)
class NamedConnector:
    kind: str
    name: str  # Unique MJCF name, including the kind.
    transform: Tuple[float, ...]  # Row-major 4x4 in the CAD frame, the frame of model.glb.
    owner: OccurrencePath = ()  # CAD instance that carries the connector. Empty for the root.


def classify_connector_name(raw_name: str) -> Optional[Tuple[str, str]]:
    """Returns the kind and label of a connector name, or None if it is not in the schema."""
    match = _NAME_RE.match(raw_name.strip())
    if not match:
        return None
    kind = match.group(1).lower()
    label = re.sub(r"[^A-Za-z0-9_]+", "_", match.group(2)).strip("_")
    return KIND_ALIASES.get(kind, kind), label


def parse_connectors(assembly_def: Dict[str, Any]) -> List[NamedConnector]:
    """Reads the schema connectors at every subassembly depth.

    Connectors in repeated subassemblies get the subassembly name in front.
    """
    return read_connectors(AssemblyTree(assembly_def))


def read_connectors(tree: AssemblyTree) -> List[NamedConnector]:
    found = []
    for scope, raw_name, transform, owner in tree.mate_connectors():
        classified = classify_connector_name(raw_name)
        if classified:
            found.append((scope.prefix, *classified, tuple(transform), owner))

    counts = Counter((kind, label) for _, kind, label, _, _ in found)
    out: Dict[str, NamedConnector] = {}
    for prefix, kind, label, transform, owner in found:
        if prefix and counts[kind, label] > 1:
            label = f"{prefix}_{label}"
        name = f"{kind}_{label}"
        if name in out:
            raise ValueError(f"Two mate connectors are both named {name!r}; rename one in Onshape.")
        out[name] = NamedConnector(kind, name, transform, owner)
    return list(out.values())


def split_number(name: str) -> Tuple[str, Optional[int]]:
    """Splits ``closing_arm_2`` into ``closing_arm`` and 2. The number is None if there is none."""
    match = _NUMBERED_RE.match(name)
    return (match.group(1), int(match.group(2))) if match else (name, None)


def group_numbered(
    connectors: Sequence[NamedConnector], kind: str, count: Optional[int] = 2
) -> Dict[str, List[NamedConnector]]:
    """Maps each group of a kind to its connectors in order.

    A group has ``count`` connectors, or two or more if ``count`` is None. Raises ValueError if a
    number is missing.
    """
    groups: Dict[str, Dict[int, NamedConnector]] = {}
    for connector in connectors:
        if connector.kind == kind:
            group, number = split_number(connector.name)
            if number is None:
                raise ValueError(f"{connector.name!r} must end in a number, such as {connector.name}_1.")
            groups.setdefault(group, {})[number] = connector
    for group, members in groups.items():
        expected = count or max(2, len(members))
        if sorted(members) != list(range(1, expected + 1)):
            raise ValueError(f"{group!r} needs connectors numbered _1 to _{expected}, found {sorted(members)}.")
    return {group: [members[i] for i in sorted(members)] for group, members in groups.items()}
