"""Numeric summaries shared by ROS nodes and offline tests."""
import math

import numpy as np


def samples(values):
    data = np.asarray(list(values), dtype=float)
    if not data.size:
        return {'count': 0, 'median': None, 'p95': None, 'max': None}
    if not np.all(np.isfinite(data)):
        raise ValueError('metric samples must be finite')
    return dict(count=int(data.size), median=float(np.median(data)),
                p95=float(np.percentile(data, 95)), max=float(np.max(data)))


def slice_stats(values, width, height, resolution, unknown):
    data = np.asarray(values, dtype=np.float32)
    if width <= 0 or height <= 0 or width * height != data.size:
        raise ValueError('empty slice or malformed grid size')
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('invalid slice resolution')
    known = np.isfinite(data) & (data != np.float32(unknown))
    count = int(known.sum())
    return dict(known_cells=count, total_cells=int(data.size),
                known_area_m2=count * resolution ** 2,
                nonpositive_cells=int((known & (data <= 0)).sum()),
                known_fraction=count / data.size)


class OdometryMetrics:
    def __init__(self, jump_limit=0.5):
        self.previous = None
        self.distance = 0.0
        self.jumps = 0
        self.count = 0
        self.jump_limit = jump_limit

    def add(self, x, y, frame):
        if not math.isfinite(x) or not math.isfinite(y):
            return
        self.count += 1
        if self.previous:
            last_x, last_y, last_frame = self.previous
            step = math.hypot(x - last_x, y - last_y)
            if frame != last_frame or step > self.jump_limit:
                self.jumps += 1
            else:
                self.distance += step
        self.previous = x, y, frame
