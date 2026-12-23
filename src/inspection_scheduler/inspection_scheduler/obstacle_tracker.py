"""Static-map subtraction, scan clustering and constant-velocity Kalman tracking."""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Track:
    key: int
    state: np.ndarray  # map x, y, vx, vy
    cov: np.ndarray
    width: float
    stamp: float
    hits: int = 1
    surface: np.ndarray | None = None

    def predict(self, now):
        dt = now - self.stamp
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        return f @ self.state, f @ self.cov @ f.T + np.diag([.0005, .0005, .015, .015])

    def update(self, point, width, now):
        x, p = self.predict(now)
        gain = np.linalg.solve(p[:2, :2] + .004*np.eye(2), p[:2]).T
        self.state = x + gain @ (point-x[:2])
        self.cov = p - gain @ p[:2]
        self.width = max(.95*self.width, width)
        self.stamp = now
        self.hits += 1

    @property
    def xy(self):
        return self.state[:2]

    @property
    def speed(self):
        return float(np.linalg.norm(self.state[2:])) if self.hits >= 4 else 0.


class Tracker:
    def __init__(self, grid):
        self.grid = grid
        self.tracks = []
        self.serial = 0

    def scan(self, ranges, first, increment, pose, now, minimum=.24, maximum=3.0):
        """Pose must be the laser's map-frame transform at the scan timestamp."""
        self.tracks = [t for t in self.tracks if 0 <= now-t.stamp < .55]
        ids, points = self.project(ranges, first, increment, pose, minimum, maximum)
        valid, clearance = self.map_clearance(self.grid, points)
        ids, points = ids[valid], points[valid]
        # 99th percentile of the third largest residual on the clear Gazebo route.
        free = clearance > .25
        ids, points = ids[free], points[free]
        jumps = np.flatnonzero((np.diff(ids) > 2) |
                               (np.linalg.norm(np.diff(points, axis=0), axis=1) > .15))
        clusters = [p for p in np.split(points, jumps+1) if len(p) >= 3]
        unused = {t.key: t for t in self.tracks}
        for cluster in sorted(clusters, key=len, reverse=True):
            center = cluster.mean(axis=0)
            width = max(.14, float(np.linalg.norm(cluster[-1] - cluster[0])))
            best = None
            error = .38
            for t in unused.values():
                predicted = t.xy + t.state[2:] * (now-t.stamp)
                distance = np.linalg.norm(predicted-center)
                if distance < error:
                    error, best = distance, t
            if best is not None:
                best.update(center, width, now)
                best.surface = cluster.copy()
                del unused[best.key]
            else:
                self.serial += 1
                self.tracks.append(Track(self.serial, np.r_[center, 0., 0.],
                                         np.diag([.01, .01, .5, .5]), width, now, surface=cluster.copy()))

    @staticmethod
    def project(ranges, first, increment, pose, minimum, maximum):
        rr = np.asarray(ranges)
        ids = np.flatnonzero(np.isfinite(rr) & (rr >= minimum) & (rr <= maximum))
        theta = pose[2] + first + ids * increment
        points = np.column_stack((np.cos(theta), np.sin(theta)))*rr[ids, None] + pose[:2]
        return ids, points

    @staticmethod
    def map_clearance(g, points):
        cols = np.floor((points[:, 0]-g.origin_x)/g.resolution).astype(int)
        rows = g.height - 1 - np.floor((points[:, 1]-g.origin_y)/g.resolution).astype(int)
        valid = (cols >= 0) & (rows >= 0) & (cols < g.width) & (rows < g.height)
        return valid, g.clearance[rows[valid], cols[valid]]

    def obstruction(self, path, position, now):
        """Return the closest track intersecting the next 2.5 m of the reference route."""
        if path is None or len(path) < 2:
            return None
        near = int(np.argmin(np.linalg.norm(path-position, axis=1)))
        section = path[near:]
        if len(section) < 2:
            return None
        arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(section, axis=0), axis=1))]
        section = section[arc <= 2.5]
        best, closest = None, 2.5
        for t in self.tracks:
            if not 0 <= now-t.stamp < .4 or t.hits < 3:
                continue
            # Preserve the actual front edge of a long cart. Using half its
            # width as a radius can mark a parallel corridor as blocked too.
            if t.surface is None:
                d = np.linalg.norm(section-t.xy, axis=1) - t.width/2.
            else:
                delta = section[:, None, :] - t.surface
                d = np.sqrt(np.min(np.sum(delta**2, axis=2), axis=1))
            k = int(d.argmin())
            if arc[k] > closest or d[k] > .33:
                continue
            v = section[min(k+3, len(section)-1)] - section[max(0, k-3)]
            v = v / max(np.linalg.norm(v), 1e-6)
            if (t.xy-position) @ v < -.1:
                continue
            lateral = abs(v[0]*t.state[3]-v[1]*t.state[2])
            best = (t, math.dist(t.xy, position), float(lateral))
            closest = arc[k]
        return best


def surface_overlap(previous, current, tolerance=.04):
    """Detect a persistent edge even if one scan sees more of a stationary object."""
    if previous is None or current is None or min(len(previous), len(current)) < 3:
        return False
    delta = previous[:, None, :] - current[None, :, :]
    close = (delta*delta).sum(axis=2) <= tolerance*tolerance
    # A newly visible face can move the cluster centroid. Look for agreement
    # over most of the smaller scan, not just one coincident return.
    smaller_axis = 1 if len(previous) <= len(current) else 0
    return bool(close.any(axis=smaller_axis).mean() >= .60)


def route_blocked(path, track, margin=.30):
    """Test each route segment against the observed surface, including sparse paths."""
    if path is None or len(path) < 2:
        return True
    surface = getattr(track, 'surface', None)
    if surface is None or not len(surface):
        surface = np.asarray([track.xy])
        margin += .5*track.width
    else:
        # Allow for gaps between consecutive lidar rays. At .15 m spacing the
        # extra radius is under 1 cm. Never reduce the requested clearance.
        gaps = np.linalg.norm(np.diff(surface, axis=0), axis=1)
        margin = math.hypot(margin, .5*float(gaps.max(initial=0.)))
    delta = np.diff(path, axis=0)
    rel = surface[:, None, :] - path[None, :-1, :]
    u = (rel*delta).sum(axis=2)/np.maximum((delta*delta).sum(axis=1), 1e-8)
    offset = rel - delta*np.clip(u, 0, 1)[:, :, None]
    return bool(np.any((offset*offset).sum(axis=2) <= margin*margin))


def assess_bypass(path, position, goal, tracks, reference):
    """Check Nav2's proposed path, returning the added distance and diagnostic."""
    if path is None or len(path) < 2 or reference is None or len(reference) < 2:
        return None, 'missing_path'
    if not np.isfinite(path).all() or not np.isfinite(reference).all():
        return None, 'invalid_path'
    if math.dist(path[-1], goal) > .35:
        return None, 'wrong_goal'
    nearest = int(np.argmin(np.linalg.norm(path-position, axis=1)))
    tail = path[nearest:]
    if len(tail) < 2 or math.dist(tail[0], position) > .35:
        return None, 'off_path'
    for track in tracks:
        if route_blocked(tail, track):
            return None, 'insufficient_clearance'
    lengths = np.linalg.norm(np.diff(tail, axis=0), axis=1)
    k = int(np.argmin(np.linalg.norm(reference-position, axis=1)))
    original = np.linalg.norm(np.diff(reference[k:], axis=0), axis=1).sum()
    return float(max(0., lengths.sum()-original)), 'available'


def bypass_extra(path, position, goal, tracks, reference):
    return assess_bypass(path, position, goal, tracks, reference)[0]
