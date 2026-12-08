"""robot pose on the floor (x, y, yaw) from whichever colored dots are visible"""

from dataclasses import dataclass, replace
from itertools import product
from time import perf_counter

import numpy as np

from cozmo_twin.config import Robot
from cozmo_twin.core import geometry as g


@dataclass(frozen=True)
class Camera:
    K: np.ndarray
    R: np.ndarray
    T: np.ndarray

    @property
    def center(self) -> np.ndarray:
        return -self.R.T @ self.T


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float  # radians, 0 = facing world +X, counterclockwise seen from above
    rms_px: float
    matches: dict[str, int]  # marker name -> index of the blob used
    ambiguous: bool = False  # a clearly different pose explains the dots about as well


def _rotation(yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def place(points: np.ndarray, x: float, y: float, yaw: float, z: float = 0.0) -> np.ndarray:
    """robot-frame points into the world."""
    return points @ _rotation(yaw).T + [x, y, z]


def _facing(positions: np.ndarray) -> np.ndarray:
    """outward direction of each dot: sideways if off the center line, else up."""
    side = np.abs(positions[:, 1]) > 1.0
    normals = np.zeros_like(positions)
    normals[side, 1] = np.sign(positions[side, 1])
    normals[~side, 2] = 1.0
    return normals


def _residual(p, points, pixels, camera, z):
    world = place(points, p[0], p[1], p[2], z)
    return (g.project(world, camera.K, camera.R, camera.T) - pixels).ravel()


def _refine(start, points, pixels, camera, z):
    """Levenberg-Marquardt with a numeric Jacobian, 3 unknowns."""
    p, damping = np.array(start, float), 1e-3
    r = _residual(p, points, pixels, camera, z)
    steps = np.array([1e-3, 1e-3, 1e-5])
    for _ in range(30):
        J = np.column_stack(
            [(_residual(p + d, points, pixels, camera, z) - r) / d.sum() for d in np.diag(steps)]
        )
        H = J.T @ J
        delta = np.linalg.solve(H + damping * np.diag(np.diag(H) + 1e-9), -J.T @ r)
        trial = _residual(p + delta, points, pixels, camera, z)
        if trial @ trial < r @ r:
            p, r, damping = p + delta, trial, damping / 3
            if np.abs(delta).max() < 1e-4:
                break
        else:
            damping *= 5
    return p, float(np.sqrt(np.mean(r**2) * 2))


def _floor_point(pixel, camera, z):
    """where the ray through a pixel meets the plane at height z."""
    ray = camera.R.T @ np.linalg.solve(camera.K, [*pixel, 1.0])
    return camera.center + ray * (z - camera.center[2]) / ray[2]


def solve(
    blobs: dict[str, np.ndarray],
    robot: Robot,
    camera: Camera,
    max_rms: float,
    budget_s: float | None = None,
    min_dots: int = 2,
) -> Pose | None:
    """try every way of matching blobs to dots of the same color.

    the winner explains the most blobs with error under max_rms; ties go to the lower error.
    blobs: color -> (N, 2) undistorted pixel centroids.
    budget_s: stop trying matches after this long and answer with the best so far (matches are
    tried largest first). with stray colored blobs the full search can take many seconds, so a
    live loop sets this; leave it None to search everything.
    min_dots: fewest matched dots that make a pose (2 is the least that fixes x, y and yaw).
    """
    deadline = None if budget_s is None else perf_counter() + budget_s
    positions = np.array([m.pos for m in robot.markers])
    normals = _facing(positions)
    z = robot.plate_height_mm
    options = []
    for marker in robot.markers:
        options.append([None, *range(len(blobs.get(marker.color, [])))])

    hypotheses = []
    for choice in product(*options):
        used = [(i, j) for i, j in enumerate(choice) if j is not None]
        keys = {(robot.markers[i].color, j) for i, j in used}
        if len(used) >= min_dots and len(keys) == len(used):
            hypotheses.append(used)
    hypotheses.sort(key=len, reverse=True)

    found: list[Pose] = []
    for used in hypotheses:
        if found and len(used) < len(found[0].matches):
            break
        if deadline is not None and perf_counter() > deadline:
            break
        index = [i for i, _ in used]
        points = positions[index]
        pixels = np.array([blobs[robot.markers[i].color][j] for i, j in used])
        height = z + points[:, 2].mean()
        center = _floor_point(pixels.mean(axis=0), camera, height)
        starts = []
        for yaw in np.linspace(-np.pi, np.pi, 8, endpoint=False):
            offset = _rotation(yaw) @ points.mean(axis=0)
            start = [center[0] - offset[0], center[1] - offset[1], yaw]
            r = _residual(start, points, pixels, camera, z)
            starts.append((r @ r, start))
        for _, start in sorted(starts, key=lambda s: s[0])[:3]:
            p, error = _refine(start, points, pixels, camera, z)
            if error > max_rms:
                continue
            world = place(points, *p, z)
            turned = normals[index] @ _rotation(p[2]).T
            if np.any(np.sum(turned * (camera.center - world), axis=1) <= 0):
                continue  # a matched dot would be facing away from the camera
            yaw = float((p[2] + np.pi) % (2 * np.pi) - np.pi)
            matches = {robot.markers[i].name: j for i, j in used}
            found.append(Pose(float(p[0]), float(p[1]), yaw, error, matches))
    if not found:
        return None
    best = min(found, key=lambda c: c.rms_px)
    rivals = (c for c in found if c.rms_px < 1.5 * best.rms_px + 0.5)
    different = any(
        abs(np.angle(np.exp(1j * (c.yaw - best.yaw)))) > np.radians(25)
        or np.hypot(c.x - best.x, c.y - best.y) > 20
        for c in rivals
    )
    return replace(best, ambiguous=different)


MAX_JUMP_MM = 60.0  # `follow` gives up if the refined pose is farther than this from the prior
MAX_JUMP_DEG = 60.0


def follow(
    blobs: dict[str, np.ndarray],
    robot: Robot,
    camera: Camera,
    max_rms: float,
    prior: Pose,
    gate_px: float = 40.0,
    min_dots: int = 2,
) -> Pose | None:
    """fast path for a video stream: start from the previous pose instead of trying every match.

    each dot is projected at the prior pose and takes the nearest blob of its color within
    gate_px (nearest pairs first, one blob per dot). if the fit is worse than max_rms the dot
    with the largest error is dropped and the rest refined again, down to min_dots. the result
    has to pass the same facing check as `solve` and stay within a plausible jump of the prior.
    returns None when the prior does not explain the blobs; the caller then falls back to the
    full `solve`. the prior also settles the two-dot heading ambiguity, so the result is never
    `ambiguous`.
    """
    positions = np.array([m.pos for m in robot.markers])
    normals = _facing(positions)
    z = robot.plate_height_mm
    predicted = g.project(
        place(positions, prior.x, prior.y, prior.yaw, z), camera.K, camera.R, camera.T
    )

    pairs = []
    for i, marker in enumerate(robot.markers):
        found = blobs.get(marker.color)
        if found is None:
            continue
        for j, pixel in enumerate(found):
            d = float(np.hypot(*(predicted[i] - pixel)))
            if d <= gate_px:
                pairs.append((d, i, j))
    pairs.sort()
    used_dots, used_blobs, chosen = set(), set(), []
    for _, i, j in pairs:
        if i in used_dots or (robot.markers[i].color, j) in used_blobs:
            continue
        used_dots.add(i)
        used_blobs.add((robot.markers[i].color, j))
        chosen.append((i, j))

    while len(chosen) >= min_dots:
        index = [i for i, _ in chosen]
        points = positions[index]
        pixels = np.array([blobs[robot.markers[i].color][j] for i, j in chosen])
        p, error = _refine([prior.x, prior.y, prior.yaw], points, pixels, camera, z)
        if error <= max_rms:
            break
        per_dot = np.linalg.norm(_residual(p, points, pixels, camera, z).reshape(-1, 2), axis=1)
        chosen.pop(int(np.argmax(per_dot)))
    else:
        return None

    turned = normals[index] @ _rotation(p[2]).T
    if np.any(np.sum(turned * (camera.center - place(points, *p, z)), axis=1) <= 0):
        return None
    yaw = float((p[2] + np.pi) % (2 * np.pi) - np.pi)
    moved = np.hypot(p[0] - prior.x, p[1] - prior.y)
    turn = abs(np.degrees(np.angle(np.exp(1j * (yaw - prior.yaw)))))
    if moved > MAX_JUMP_MM or turn > MAX_JUMP_DEG:
        return None
    matches = {robot.markers[i].name: j for i, j in chosen}
    return Pose(float(p[0]), float(p[1]), yaw, error, matches)
