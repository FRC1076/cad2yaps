# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026, The Pioneer Robotics Developers
"""Collision shapes that keep a part's openings, so that a hook can go around a bar.

MuJoCo fills every opening of a mesh: it collides with the convex hull. So one mechanism becomes many shapes here. Each
separate piece of CAD gets its own, and a piece with an opening of its own, like a hook cut from one plate, is cut
into simpler pieces.

The CAD's meshes can have cracks, so nothing here needs a closed one. A piece is a "soup": an (n, 3, 3) array of
triangles. The hull of a cut soup is also the hull of the cut solid, because a solid's extreme points are on its surface.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from io import BytesIO
from pathlib import Path

import numpy as np
import trimesh
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import coo_array
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull, QhullError

MAX_SHAPES = 200  # for one mechanism, or for the chassis
MAX_CUT = 12  # shapes from one piece. A hook needs about 4; a big sprocket would use up all the others
MIN_SIZE = 0.04  # m. A piece that is shorter than this, like a screw or a washer, is left out
MIN_OPENING = 0.03  # m. Only a piece at least this big in two directions can go around a bar
MIN_GAIN = 0.03  # A cut has to free this part of the shape it cuts
MIN_GAIN_OF_PIECE = 0.02  # and this part of the whole piece, or round edges would be cut again and again
MIN_VOLUME = 1e-9  # m^3, 1 mm^3. MuJoCo refuses flat shapes
MIN_HOLE = 0.05  # The hole of a closed loop has to be this part of it, seen from the front
STEPS = np.arange(1, 6) / 6  # where to try a cut, from one end of the shape to the other


@dataclass
class Shapes:
    soups: list[np.ndarray]  # their hulls are the collision shapes
    pieces: int  # of CAD that are in it
    small: int  # pieces that were too small
    over: int  # pieces that were left out because of MAX_SHAPES
    full: bool  # whether MAX_SHAPES stopped it from cutting


def shapes(glb: Path, above: float | None = None) -> Shapes:
    """The part as many convex shapes, in the file's own frame. ``above`` leaves out everything below that height."""
    return _shapes(glb.read_bytes(), above)


@lru_cache(maxsize=16)  # the web page converts a robot with motors twice, and people build again with another weight
def _shapes(glb: bytes, above: float | None) -> Shapes:
    up = np.array([0.0, 0.0, 1.0])
    pieces, small = [], 0
    for soup in _pieces(glb):
        if above is not None:
            soup = clip(soup, up, above)
            if not len(soup):
                continue
        volume = _volume(soup)
        if volume < MIN_VOLUME or np.ptp(soup.reshape(-1, 3), axis=0).max() < MIN_SIZE:
            small += 1
        else:
            pieces.append((soup, volume))
    pieces.sort(key=lambda p: -p[1])
    kept, over = pieces[:MAX_SHAPES], len(pieces[MAX_SHAPES:])
    room, out = MAX_SHAPES - len(kept), []
    full = not room
    for soup, volume in kept:
        cut = _cut_up(soup, volume, MAX_CUT) if room else [soup]
        if len(cut) - 1 > room:  # half a hook is no use, so leave this one whole
            cut, full = [soup], True
        room -= len(cut) - 1
        out += cut
        full = full or not room
    return Shapes(out, len(kept), small, over, full)


def clip(soup: np.ndarray, direction: np.ndarray, start: float) -> np.ndarray:
    """The part of the soup that is at least ``start`` along ``direction``."""
    side = soup @ direction - start
    inside = (side >= 0).sum(axis=1)
    out = [soup[inside == 3]]
    for count in (1, 2):  # corners inside. Turn each triangle so that the corner that is alone comes first
        t, s = soup[inside == count], side[inside == count]
        alone = ((s >= 0) if count == 1 else (s < 0)).argmax(axis=1)
        order = (alone[:, None] + np.arange(3)) % 3
        t, s = np.take_along_axis(t, order[:, :, None], axis=1), np.take_along_axis(s, order, axis=1)
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        ab = a + (b - a) * (s[:, 0] / (s[:, 0] - s[:, 1]))[:, None]
        ac = a + (c - a) * (s[:, 0] / (s[:, 0] - s[:, 2]))[:, None]
        if count == 1:
            out.append(np.stack([a, ab, ac], axis=1))
        else:
            out += [np.stack([ab, b, c], axis=1), np.stack([ab, c, ac], axis=1)]
    return np.concatenate(out)


def _pieces(glb: bytes) -> list[np.ndarray]:
    """Each separate piece of CAD: triangles that share corners. Parts of different colors never share any."""
    out = []
    for mesh in trimesh.load(BytesIO(glb), file_type="glb", force="scene").dump(concatenate=False):
        if not isinstance(mesh, trimesh.Trimesh) or not len(mesh.faces):
            continue
        mesh = trimesh.Trimesh(mesh.vertices, mesh.faces, process=False)
        mesh.merge_vertices(merge_norm=True, merge_tex=True)
        a, b, c = np.asarray(mesh.faces).T
        size = len(mesh.vertices)
        links = coo_array((np.ones(2 * len(a)), (np.r_[a, b], np.r_[b, c])), shape=(size, size))
        piece = connected_components(links, directed=False)[1][a]
        order = np.argsort(piece, kind="stable")
        soup = np.asarray(mesh.triangles)[order]
        out += np.split(soup, np.flatnonzero(np.diff(piece[order])) + 1)
    return out


def _volume(soup: np.ndarray) -> float:
    if len(soup) < 2:
        return 0.0
    try:
        return float(ConvexHull(soup.reshape(-1, 3)).volume)
    except QhullError:  # every point in one plane
        return 0.0


def _cut_up(soup: np.ndarray, volume: float, most: int) -> list[np.ndarray]:
    """Cut the piece in two wherever that frees the most space, again and again, until it is hardly worth it."""
    if np.sort(np.ptp(soup.reshape(-1, 3), axis=0))[1] < MIN_OPENING:
        return [soup]
    whole, todo, done = volume, [(soup, volume)], []
    while todo:
        todo.sort(key=lambda t: t[1])  # the biggest one last, which is next
        soup, volume = todo.pop()
        room = most - len(todo) - len(done)
        halves = _best_cut(soup, volume) if room >= 2 else []
        freed = volume - sum(v for _, v in halves)
        if freed <= max(MIN_GAIN * volume, MIN_GAIN_OF_PIECE * whole) or not halves:
            halves = _open_loop(soup) if room >= 4 else []
        if halves:
            todo += [h for h in halves if h[1] >= MIN_VOLUME]
        else:
            done.append(soup)
    return done


def _directions(soup: np.ndarray) -> list[np.ndarray]:
    """Where to cut: three along the robot, and three along the piece itself, for a hook that isn't level."""
    points = soup.reshape(-1, 3)
    own = np.linalg.svd(points - points.mean(axis=0), full_matrices=False)[2]
    return [*np.eye(3), *(own if np.abs(own).max(axis=1).min() < 0.996 else [])]


def _open_loop(soup: np.ndarray) -> list[tuple[np.ndarray, float]]:
    """Cut a closed loop, like a frame or a ring, through the middle of its hole. Nothing if it has no big enough hole.

    One cut makes two C shapes, which fill as much as the loop did, so ``_best_cut`` can't find it. The next cuts can.
    """
    directions, points = _directions(soup), soup.reshape(-1, 3)
    for i, j in ((0, 1), (0, 2), (1, 2), (3, 4), (3, 5), (4, 5)):
        if j >= len(directions):
            break
        axes = np.array([directions[i], directions[j]])
        size = np.ptp(points @ axes.T, axis=0)
        if size.min() < 2 * MIN_OPENING:  # such as a tube
            continue
        middle = _hole(soup @ axes.T)
        if middle is not None:
            k = int(size.argmax())
            return [
                (half, _volume(half)) for half in (clip(soup, axes[k], middle[k]), clip(soup, -axes[k], -middle[k]))
            ]
    return []


def _hole(flat: np.ndarray) -> np.ndarray | None:
    """The middle of the biggest hole in these flat triangles, (n, 3, 2), looked at on a grid. None if all are small."""
    low, size = flat.min(axis=(0, 1)), np.ptp(flat, axis=(0, 1))
    cell = max(size.max() / 60, 0.005)
    x, y = (low[k] + cell * (np.arange(int(np.ceil(size[k] / cell))) + 0.5) for k in (0, 1))
    shadow = np.zeros((len(x), len(y)), bool)
    first = np.maximum(np.floor((flat.min(axis=1) - low) / cell).astype(int) - 1, 0)
    last = np.ceil((flat.max(axis=1) - low) / cell).astype(int) + 1
    for (a, b, c), (x0, y0), (x1, y1) in zip(flat, first, last, strict=True):
        px, py = x[x0:x1, None], y[None, y0:y1]
        sides = [(q[0] - p[0]) * (py - p[1]) - (q[1] - p[1]) * (px - p[0]) for p, q in ((a, b), (b, c), (c, a))]
        shadow[x0:x1, y0:y1] |= np.all([s >= 0 for s in sides], axis=0) | np.all([s <= 0 for s in sides], axis=0)
    holes, count = label(~np.pad(shadow, 1))
    inside = (holes != holes[0, 0]) & (holes > 0)
    room = distance_transform_edt(inside) * cell
    if count < 2 or room.max() < MIN_OPENING / 2 or (inside.sum() < MIN_HOLE * (inside.sum() + shadow.sum())):
        return None
    at = np.argwhere(holes == holes[np.unravel_index(room.argmax(), room.shape)]).mean(axis=0) - 1
    return low + cell * (at + 0.5)


def _best_cut(soup: np.ndarray, volume: float) -> list[tuple[np.ndarray, float]]:
    """The two halves that together fill the least, or nothing if no cut frees anything."""
    points = soup.reshape(-1, 3)
    best, halves, where = 0.0, [], None

    def attempt(direction: np.ndarray, part: float) -> None:
        nonlocal best, halves, where
        along = points @ direction
        at = along.min() + np.ptp(along) * part
        two = [clip(soup, direction, at), clip(soup, -direction, -at)]
        volumes = [_volume(s) for s in two]
        if volume - sum(volumes) > best * 1.01:  # the first of equals, whatever the rounding
            best, halves, where = volume - sum(volumes), list(zip(two, volumes, strict=True)), (direction, part)

    for direction in [*np.eye(3), *(d for d in _directions(soup)[3:] if np.abs(d).max() < 0.996)]:
        for part in STEPS:
            attempt(direction, part)
    for step in (1 / 12, 1 / 24, 1 / 48):  # closer to the edge of the opening
        if where:
            direction, part = where
            attempt(direction, part - step)
            attempt(direction, part + step)
    return halves
