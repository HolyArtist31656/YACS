# SPDX-License-Identifier: LGPL-3.0-or-later
"""Naming schema for Onshape mate connectors that become MJCF sites.

``roller_intake`` is a ``roller`` connector labelled ``intake``. A closed linkage uses two
connectors, ``loop_<name>_1`` and ``loop_<name>_2``. The prefix ``closing_`` works like ``loop_``.
"""

from __future__ import annotations

import re
from collections import Counter, defaultdict
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from yacsim_onshape_exporter import AssemblyTree

CONNECTOR_KINDS = ("roller", "belt", "beambreak", "tof", "loop", "piston", "cam", "swerve")
KIND_ALIASES = {"closing": "loop", "camera": "cam"}
_NAME_RE = re.compile(
    rf"^({'|'.join((*CONNECTOR_KINDS, *KIND_ALIASES))})[_-](.*[A-Za-z0-9].*)$", re.IGNORECASE
)
_LOOP_END_RE = re.compile(r"^(.+)_([12])$")


@dataclass(frozen=True)
class NamedConnector:
    kind: str
    name: str  # Unique MJCF name, including the kind.
    transform: Tuple[float, ...]  # Row-major 4x4 in the CAD frame, the frame of model.glb.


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
    found = []
    for scope, raw_name, transform in AssemblyTree(assembly_def).mate_connectors():
        classified = classify_connector_name(raw_name)
        if classified:
            found.append((scope.prefix, *classified, tuple(transform)))

    counts = Counter((kind, label) for _, kind, label, _ in found)
    out: Dict[str, NamedConnector] = {}
    for prefix, kind, label, transform in found:
        if prefix and counts[kind, label] > 1:
            label = f"{prefix}_{label}"
        name = f"{kind}_{label}"
        if name in out:
            raise ValueError(f"Two mate connectors are both named {name!r}; rename one in Onshape.")
        out[name] = NamedConnector(kind, name, transform)
    return list(out.values())


def pair_loop_closures(connectors: Sequence[NamedConnector]) -> Dict[str, Tuple[str, str]]:
    """Maps each loop to its two connector names, and raises ValueError if an end is missing."""
    ends: Dict[str, Dict[str, str]] = defaultdict(dict)
    for connector in connectors:
        if connector.kind == "loop":
            match = _LOOP_END_RE.match(connector.name)
            if not match:
                raise ValueError(f"Loop connector {connector.name!r} must end in _1 or _2.")
            ends[match.group(1)][match.group(2)] = connector.name
    for loop, by_end in ends.items():
        if len(by_end) != 2:
            raise ValueError(f"Loop {loop!r} needs both a _1 and a _2 connector.")
    return {loop: (by_end["1"], by_end["2"]) for loop, by_end in ends.items()}
