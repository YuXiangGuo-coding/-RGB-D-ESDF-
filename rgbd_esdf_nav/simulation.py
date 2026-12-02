"""Deterministic room geometry, pinhole rendering and differential-drive motion."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Box:
    lo: tuple
    hi: tuple
    rgb: tuple


def room(obstacle=True):
    boxes = [
        Box((-2, -3, -.2), (6, 3, 0), (105, 105, 105)),
        Box((-2, -3.2, 0), (6, -3, 2.4), (75, 100, 145)),
        Box((-2, 3, 0), (6, 3.2, 2.4), (75, 100, 145)),
        Box((6, -3, 0), (6.2, 3, 2.4), (80, 140, 105)),
        Box((-2.2, -3, 0), (-2, 3, 2.4), (80, 140, 105)),
    ]
    if obstacle:
        boxes.append(Box((1.45, -.30, 0), (1.82, .30, .85), (220, 120, 55)))
    return boxes


def blocked(x, y, radius, boxes):
    for box in boxes:
        if box.hi[2] <= 0:
            continue
        dx = max(box.lo[0] - x, 0, x - box.hi[0])
        dy = max(box.lo[1] - y, 0, y - box.hi[1])
        if dx * dx + dy * dy <= radius * radius:
            return True
    return False


def advance(pose, v, w, dt, radius, boxes):
    """Integrate the motion and reject steps entering ground-truth obstacles."""
    x, y, yaw = pose
    heading = yaw + w * dt / 2
    step = x + v * dt * math.cos(heading), y + v * dt * math.sin(heading)
    contact = bool(v) and blocked(*step, radius, boxes)
    return ((x, y) if contact else step) + (math.remainder(yaw + w * dt, math.tau),), contact


class Renderer:
    def __init__(self, width=160, height=120, fov_deg=90, camera_height=.43):
        self.width, self.height = width, height
        self.fx = self.fy = width / (2 * math.tan(math.radians(fov_deg) / 2))
        self.cx, self.cy = (width - 1) / 2, (height - 1) / 2
        self.camera_height = camera_height
        u, v = np.meshgrid(np.arange(width), np.arange(height))
        self.right = (u - self.cx) / self.fx
        self.down = (v - self.cy) / self.fy

    def render(self, pose, boxes, far=5.0):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        origin = (x, y, self.camera_height)
        rays = (c + s * self.right, s - c * self.right, -self.down)
        depth = np.full((self.height, self.width), np.inf)
        rgb = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        for box in boxes:
            enter = np.full_like(depth, -np.inf)
            leave = np.full_like(depth, np.inf)
            for axis, direction in enumerate(rays):
                o, lo, hi = origin[axis], box.lo[axis], box.hi[axis]
                moving = np.abs(direction) > 1e-12
                safe = np.where(moving, direction, 1)
                a, b = (lo - o) / safe, (hi - o) / safe
                inside = lo <= o <= hi
                enter = np.maximum(enter, np.where(moving, np.minimum(a, b),
                                                   -np.inf if inside else np.inf))
                leave = np.minimum(leave, np.where(moving, np.maximum(a, b),
                                                   np.inf if inside else -np.inf))
            hit = np.where(enter > 0, enter, leave)
            mask = (enter <= leave) & (hit > 0.05) & (hit < depth) & (hit <= far)
            depth[mask], rgb[mask] = hit[mask], box.rgb
        return np.where(np.isfinite(depth), depth, 0).astype('<f4'), rgb
