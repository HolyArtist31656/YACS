# SPDX-License-Identifier: LGPL-3.0-or-later
"""Synthetic channel meshes with a known open interior. No CAD files are needed."""

import math

import numpy as np

from mjcf_exporter import Mesh, signed_volume

HALF_WIDTH = 0.1
HEIGHT = 0.2
WALL = 0.006
LENGTH = 0.5
BEND_RADIUS = 0.4
BEND_ANGLES = np.linspace(0.0, math.pi / 3, 5)


def _profile(top):
    outer = [(-HALF_WIDTH, HEIGHT), (-HALF_WIDTH, 0), (HALF_WIDTH, 0), (HALF_WIDTH, HEIGHT)]
    half = HALF_WIDTH - WALL
    return outer, [(-half, top), (-half, WALL), (half, WALL), (half, top)]


def _sweep(profile, frames, closed):
    """Sweeps a wall between two profiles. A closed profile is a tube, an open one is a U."""
    outer, inner = profile
    n = len(outer)
    vertices = [
        np.add(origin, np.multiply(p[0], side) + np.multiply(p[1], up))
        for origin, side, up in frames
        for p in (*outer, *inner)
    ]
    faces = []

    def quad(a, b, c, d):
        faces.extend([[a, b, c], [a, c, d]])

    segments = [(i, (i + 1) % n) for i in range(n if closed else n - 1)]
    for s in range(len(frames) - 1):
        a, b = 2 * n * s, 2 * n * (s + 1)
        for i, j in segments:
            quad(a + i, a + j, b + j, b + i)
            quad(a + n + j, a + n + i, b + n + i, b + n + j)
        if not closed:
            quad(a + n, a, b, b + n)
            quad(a + n - 1, a + 2 * n - 1, b + 2 * n - 1, b + n - 1)
    end = 2 * n * (len(frames) - 1)
    for i, j in segments:
        quad(i, n + i, n + j, j)
        quad(end + i, end + j, end + n + j, end + n + i)
    mesh = Mesh(np.array(vertices, dtype=float), np.array(faces))
    return mesh if signed_volume(mesh) > 0 else Mesh(mesh.vertices, mesh.faces[:, ::-1])


def _straight_frames():
    return [((0, y, 0), (1, 0, 0), (0, 0, 1)) for y in (0.0, LENGTH)]


def _arc_frame(angle):
    s, c = math.sin(angle), math.cos(angle)
    return (0, BEND_RADIUS * s, BEND_RADIUS * (1 - c)), (1, 0, 0), (0, -s, c)


def u_channel():
    return _sweep(_profile(HEIGHT), _straight_frames(), closed=False)


def closed_tunnel():
    return _sweep(_profile(HEIGHT - WALL), _straight_frames(), closed=True)


def curved_chute():
    return _sweep(_profile(HEIGHT), [_arc_frame(a) for a in BEND_ANGLES], closed=False)


def box(size=(0.3, 0.2, 0.1)):
    corners = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)]) * size
    faces = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
             [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    return Mesh(corners, np.array(faces))


STRAIGHT_PATH = [(0.0, -0.1, HEIGHT / 2), (0.0, LENGTH + 0.1, HEIGHT / 2)]


def curved_path():
    """Follows the middle of the curved chute at half height."""
    return [np.add(o, np.multiply(HEIGHT / 2, up)) for o, _, up in map(_arc_frame, BEND_ANGLES)]
