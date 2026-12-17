"""LiDAR monitor of the passages and gates that the knowledge graph observes (states with source 'lidar').

The map gives the opening of every gate / blockable passage (layouts/env_X.json, connections[*]): the free part of
the opening, without its door jambs. The opening is empty in the static map, so a LiDAR return inside it is an
object standing in the passage (a cart, a pallet, a ladder) or a closed gate leaf.

    region       the opening shrunk by `jamb` along the wall (no return from the jambs) and `depth` either side of
                 the wall line (a cart is 0.7 m deep; a gate leaf 0.08 m)
    blocked      at least `min_hits` returns inside the region, spread over at least `min_spread` m along the
                 opening, in `on_scans` consecutive scans. An object in the passage fills the opening across its
                 width; a door jamb seen at a grazing angle with a small localisation error gives a thin line of
                 returns across the wall instead, which the spread test rejects (seen in Gazebo, 3 Dec 2026)
    clear again  the region was seen through (beams that cross it and end beyond it) with no return inside it,
                 in `off_scans` consecutive scans

Only the geometry is here (testable without ROS); the ROS node feeds it with scan points in the map frame.
"""
import math

import numpy as np


class Region:
    def __init__(self, conn, jamb=0.25, depth=0.45):
        self.id = conn["id"]
        lo, hi, c = conn["lo"], conn["hi"], conn["c"]
        self.along = 0 if conn["o"] == "h" else 1          # axis of the opening (0 = x, 1 = y)
        if conn["o"] == "h":         # wall along x, at y = c
            self.box = (lo + jamb, c - depth, hi - jamb, c + depth)
        else:                        # wall along y, at x = c
            self.box = (c - depth, lo + jamb, c + depth, hi - jamb)
        x0, y0, x1, y1 = self.box
        self.centre = ((x0 + x1) / 2, (y0 + y1) / 2)

    def inside(self, px, py):
        x0, y0, x1, y1 = self.box
        return (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)


def scan_points(pose, ranges, angle_min, angle_inc, rmin, rmax):
    """Scan -> (points of the valid returns, all beam end points with their ranges) in the map frame.
    pose = (x, y, yaw) of the LiDAR in the map frame."""
    x, y, yaw = pose
    r = np.asarray(ranges, float)
    a = yaw + angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r >= rmin) & (r <= rmax)
    rr = np.where(np.isfinite(r), np.clip(r, 0, rmax), rmax)
    ex, ey = x + rr * np.cos(a), y + rr * np.sin(a)
    return ex[ok], ey[ok], (a, rr, ok)


def seen_through(pose, beams, region, step=0.05):
    """Number of beams that cross the region and end beyond it (the region is seen to be free)."""
    x, y, _ = pose
    a, rr, ok = beams
    cx, cy = region.centre
    d = math.hypot(cx - x, cy - y)
    if d > 8.0:
        return 0
    bearing = math.atan2(cy - y, cx - x)
    half = math.atan2(1.2, max(d, 0.3))
    da = np.angle(np.exp(1j * (a - bearing)))
    sel = np.abs(da) <= half
    n = 0
    for ang, r in zip(a[sel], rr[sel]):
        s = np.arange(0.0, r, step)
        px, py = x + s * math.cos(ang), y + s * math.sin(ang)
        ins = region.inside(px, py)
        if ins.any() and not ins[-1] and s[ins].max() < r - 0.1:
            n += 1
    return n


class PassageMonitor:
    def __init__(self, layout, gids, min_hits=5, min_spread=0.5, on_scans=3, off_scans=15, max_range=8.0):
        self.regions = {g: Region(layout.conn[g]) for g in gids if g in layout.conn}
        self.min_hits, self.on_scans, self.off_scans, self.max_range = min_hits, on_scans, off_scans, max_range
        self.min_spread = min_spread
        self.state = {g: False for g in self.regions}          # False = clear / open
        self.evidence = {}                                     # gid -> returns and pose of the last change
        self.run = {g: 0 for g in self.regions}
        self.hits_last = {g: 0 for g in self.regions}

    def update(self, pose, ranges, angle_min, angle_inc, rmin, rmax):
        """-> list of (gid, blocked: bool) state changes after this scan."""
        px, py, beams = scan_points(pose, ranges, angle_min, angle_inc, rmin, rmax)
        changes = []
        for g, reg in self.regions.items():
            cx, cy = reg.centre
            if math.hypot(cx - pose[0], cy - pose[1]) > self.max_range:
                self.run[g] = 0
                continue
            ins = reg.inside(px, py)
            hits = int(ins.sum())
            self.hits_last[g] = hits
            if not self.state[g]:
                along = (px if reg.along == 0 else py)[ins]
                spread = float(along.max() - along.min()) if hits else 0.0
                self.run[g] = self.run[g] + 1 if (hits >= self.min_hits and spread >= self.min_spread) else 0
                if self.run[g] >= self.on_scans:
                    self.state[g], self.run[g] = True, 0
                    changes.append((g, True))
                    self.evidence[g] = dict(pose=[round(v, 3) for v in pose], hits=hits, spread=round(spread, 2),
                                            points=[[round(float(a), 2), round(float(b), 2)]
                                                    for a, b in zip(px[ins][:40], py[ins][:40])])
            else:
                free = hits == 0 and seen_through(pose, beams, reg) >= 3
                self.run[g] = self.run[g] + 1 if free else 0
                if self.run[g] >= self.off_scans:
                    self.state[g], self.run[g] = False, 0
                    changes.append((g, False))
        return changes


# ------------------------------------------------------------------ synthetic scans (offline tests)
def raycast(pose, geom, n=720, rmin=0.1, rmax=12.0):
    """Ranges of an ideal 2D LiDAR at pose = (x, y, yaw) against a shapely geometry (walls + objects)."""
    from shapely.geometry import LineString
    x, y, yaw = pose
    a = yaw - math.pi + 2 * math.pi * np.arange(n) / n
    out = np.full(n, np.inf)
    for i, ang in enumerate(a):
        ray = LineString([(x, y), (x + rmax * math.cos(ang), y + rmax * math.sin(ang))])
        hit = ray.intersection(geom)
        if hit.is_empty:
            continue
        pts = []
        for g in getattr(hit, "geoms", [hit]):
            pts += list(g.coords)
        d = min(math.hypot(px - x, py - y) for px, py in pts)
        if d >= rmin:
            out[i] = d
    return out, -math.pi, 2 * math.pi / n
