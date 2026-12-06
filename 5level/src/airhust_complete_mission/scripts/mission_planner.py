#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关二维路径规划：在随机柱子、门和隔墙之间寻找无碰撞航迹。"""

import heapq
import math


START_WORLD = (-9.5, -4.0)
QR_WORLD = (3.5, -4.0)
MAP_LIMITS = (-9.95, 6.95, -7.95, -0.05)

# 固定墙体在 mission.world 中的矩形范围：(xmin, xmax, ymin, ymax)
STATIC_RECTS = (
    (-9.0, -3.0, -6.2, -6.0),
    (-2.0, 2.0, -6.2, -6.0),
    (-2.0, 2.0, -3.1, -2.9),
)


def world_to_local(x, y):
    return x - START_WORLD[0], y - START_WORLD[1]


class GridPlanner(object):
    def __init__(
            self, layout, resolution=0.15, clearance=0.32,
            pillar_clearance=0.55, point_cells=None,
            point_clearance=0.38):
        self.resolution = float(resolution)
        self.clearance = float(clearance)
        self.pillar_clearance = float(pillar_clearance)
        self.point_cells = set(point_cells or ())
        self.point_clearance = float(point_clearance)
        self.xmin, self.xmax, self.ymin, self.ymax = MAP_LIMITS

        self.rects = list(STATIC_RECTS)
        self.circles = []
        for x, y in layout.get("pillars", []):
            self.circles.append((float(x), float(y), 0.10))

        for door in layout.get("doors", []):
            x = float(door["x"])
            for cy, length in door.get("segments", []):
                cy = float(cy)
                length = float(length)
                self.rects.append(
                    (x - 0.10, x + 0.10, cy - length / 2.0, cy + length / 2.0))

        ring = layout.get("ring")
        if ring is not None:
            rx, ry = map(float, ring)
            # 方环左右立柱；中间通道保持可通行。
            self.rects.extend((
                (rx - 0.06, rx + 0.06, ry - 0.61, ry - 0.49),
                (rx - 0.06, rx + 0.06, ry + 0.49, ry + 0.61),
            ))

        self.free_cache = {}

    def is_free(self, x, y):
        if not (self.xmin <= x <= self.xmax and self.ymin <= y <= self.ymax):
            return False

        key = self._index(x, y)
        cached = self.free_cache.get(key)
        if cached is not None:
            return cached

        c = self.clearance
        free = True
        for x1, x2, y1, y2 in self.rects:
            if x1 - c <= x <= x2 + c and y1 - c <= y <= y2 + c:
                free = False
                break
        if free:
            for cx, cy, radius in self.circles:
                if math.hypot(x - cx, y - cy) <= radius + self.pillar_clearance:
                    free = False
                    break
        if free and self.point_cells:
            ix, iy = self._index(x, y)
            radius = int(
                math.ceil(self.point_clearance / self.resolution))
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if (ix + dx, iy + dy) in self.point_cells:
                        free = False
                        break
                if not free:
                    break
        self.free_cache[key] = free
        return free

    def _xy(self, ix, iy):
        return (
            self.xmin + (ix + 0.5) * self.resolution,
            self.ymin + (iy + 0.5) * self.resolution,
        )

    def _index(self, x, y):
        return (
            int(math.floor((x - self.xmin) / self.resolution)),
            int(math.floor((y - self.ymin) / self.resolution)),
        )

    def _nearest_free(self, cell, radius=12):
        if self.is_free(*self._xy(*cell)):
            return cell
        best = None
        best_d = 1e9
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                cand = (cell[0] + dx, cell[1] + dy)
                x, y = self._xy(*cand)
                d = dx * dx + dy * dy
                if d < best_d and self.is_free(x, y):
                    best = cand
                    best_d = d
        return best

    def plan(self, start, goal):
        start_cell = self._nearest_free(self._index(*start))
        goal_cell = self._nearest_free(self._index(*goal))
        if start_cell is None or goal_cell is None:
            raise RuntimeError("start or goal is inside an obstacle")

        dirs = (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
            (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)),
        )
        open_heap = [(0.0, start_cell)]
        g_score = {start_cell: 0.0}
        parent = {}

        while open_heap:
            _, cur = heapq.heappop(open_heap)
            if cur == goal_cell:
                break
            for dx, dy, cost in dirs:
                nxt = (cur[0] + dx, cur[1] + dy)
                nx, ny = self._xy(*nxt)
                if not self.is_free(nx, ny):
                    continue
                # 禁止斜穿障碍直角。
                if dx and dy:
                    ax, ay = self._xy(cur[0] + dx, cur[1])
                    bx, by = self._xy(cur[0], cur[1] + dy)
                    if not self.is_free(ax, ay) or not self.is_free(bx, by):
                        continue
                ng = g_score[cur] + cost
                if ng >= g_score.get(nxt, 1e12):
                    continue
                parent[nxt] = cur
                g_score[nxt] = ng
                h = math.hypot(goal_cell[0] - nxt[0], goal_cell[1] - nxt[1])
                heapq.heappush(open_heap, (ng + h, nxt))
        else:
            raise RuntimeError("no collision-free path")

        cells = [goal_cell]
        while cells[-1] != start_cell:
            cells.append(parent[cells[-1]])
        cells.reverse()
        pts = [self._xy(*c) for c in cells]
        pts[0] = start
        pts[-1] = goal
        return self._simplify(pts)

    def _line_clear(self, a, b):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(length / (self.resolution * 0.5)))
        for i in range(steps + 1):
            t = float(i) / steps
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if not self.is_free(x, y):
                return False
        return True

    def _simplify(self, pts):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._line_clear(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out


class PointCloudMap(object):
    """把一帧世界坐标点云压缩成二维占用网格。"""

    def __init__(
            self, resolution=0.15, z_min=0.20, z_max=1.90,
            xmin=MAP_LIMITS[0], xmax=MAP_LIMITS[1],
            ymin=MAP_LIMITS[2], ymax=MAP_LIMITS[3]):
        self.resolution = float(resolution)
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.xmin = float(xmin)
        self.ymin = float(ymin)
        self.xmax = float(xmax)
        self.ymax = float(ymax)
        self.cells = set()
        self.point_count = 0

    def index(self, x, y):
        return (
            int(math.floor((x - self.xmin) / self.resolution)),
            int(math.floor((y - self.ymin) / self.resolution)),
        )

    def update(self, points):
        cells = set()
        accepted = 0
        for point in points:
            x, y, z = point[0], point[1], point[2]
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if not (self.xmin <= x <= self.xmax
                    and self.ymin <= y <= self.ymax):
                continue
            if not (self.z_min <= z <= self.z_max):
                continue
            cells.add(self.index(x, y))
            accepted += 1
        self.cells = cells
        self.point_count = accepted
        return accepted
