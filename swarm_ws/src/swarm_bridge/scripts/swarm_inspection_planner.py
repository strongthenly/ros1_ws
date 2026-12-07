#!/usr/bin/env python3
"""Pure-Python Multi-UAV Under-Canopy Forest Inspection Planner & Collision Report Tracker.

Extends the single-UAV tree_scan_manager / KB_forest.md (EXPLORE -> SCAN -> RTH) methodology
to 3 cooperative under-canopy UAVs (NO high-altitude or blind snake scanning):
  1. EXPLORE: 3 UAVs fan out to mutually exclusive under-canopy exploration frontiers
              (separated by >= min_frontier_sep) to discover trees across the forest plot.
  2. SCAN:    3 UAVs cooperatively complete uncovered tree-trunk (theta, z) sectors using
              KB_forest.md Eq. (3) scoring:
                score = (gain * (1 + GAIN_CLOSE * frac)) / (dist + COST_SWITCH * switched)
              with line-of-sight checking, mutual exclusion (no two UAVs chase the same
              sector or collide in the same airspace), and no-progress sector abandonment.
  3. RTH:     Safe under-canopy return to home slots.

Also provides CollisionReportTracker:
  - Logs every AirSim collision event (UAV, time, position, hit object, speed, penetration)
  - Tracks per-UAV near-miss episodes (d_obs < 0.70m or d_uav < 1.55m)
  - Audits under-canopy AGL min/max per UAV
  - Exports Markdown + CSV reports and prints a clean terminal summary.
"""
import csv
import heapq
import math
import os
import numpy as np


def _tree_key(tree):
    """Spatial key (0.6m quantized) stable across re-detections of the same physical tree."""
    return (int(round(tree["x"] / 0.6)), int(round(tree["y"] / 0.6)))


class MultiUavTreeInspectionPlanner:
    """Mutually exclusive multi-UAV EXPLORE -> SCAN -> RTH forest inspection planner."""

    def __init__(
        self,
        n_uavs=3,
        bounds=(-45.0, 45.0, -35.0, 45.0),
        cell_size=2.0,
        vis_radius=12.0,
        view_standoff=2.4,
        gain_close=2.0,
        cost_switch=4.0,
        min_frontier_sep=14.0,
        min_viewpoint_sep=3.0,
        max_tries=2,
        n_theta=12,
        n_z=4,
        done_frac=0.95,
    ):
        self.n_uavs = int(n_uavs)
        self.xmin, self.xmax, self.ymin, self.ymax = [float(x) for x in bounds]
        self.cell_size = float(cell_size)
        self.vis_radius = float(vis_radius)
        self.view_standoff = float(view_standoff)
        self.gain_close = float(gain_close)
        self.cost_switch = float(cost_switch)
        self.min_frontier_sep = float(min_frontier_sep)
        self.min_viewpoint_sep = float(min_viewpoint_sep)
        self.max_tries = int(max_tries)
        self.n_theta = int(n_theta)
        self.n_z = int(n_z)
        self.done_frac = float(done_frac)

        self.nx = max(4, int(math.ceil((self.xmax - self.xmin) / self.cell_size)))
        self.ny = max(4, int(math.ceil((self.ymax - self.ymin) / self.cell_size)))
        # 0 = unknown, 1 = explored free, 2 = trunk obstacle
        self.grid = np.zeros((self.nx, self.ny), dtype=np.uint8)

        # Failed / exhausted (tree_key, sector_idx) -> try count
        self.sector_tries = {}
        # Per-tree cumulative failures across sectors -> prevents single-tree ping-pong loops
        self.tree_fail_count = {}
        # Deferred (预存) trees temporarily unreachable from current position -> re-activated when route opens!
        self.deferred_tree_keys = set()
        self.tried_bridge_xy = []
        self.bridge_attempts = 0
        # Physically occluded / unreachable patches: tree_key -> set of (sec, z_layer)
        self.occluded_patches = {}
        # Failed frontier cells -> set of (ix, iy)
        self.bad_frontiers = set()
        # Current assignment per UAV: dict or None
        self.assignments = [None] * self.n_uavs
        self.cur_tree_key = [None] * self.n_uavs

    def _xy_to_ij(self, x, y):
        ix = int(math.floor((x - self.xmin) / self.cell_size))
        iy = int(math.floor((y - self.ymin) / self.cell_size))
        return ix, iy

    def _ij_to_xy(self, ix, iy):
        return (
            self.xmin + (ix + 0.5) * self.cell_size,
            self.ymin + (iy + 0.5) * self.cell_size,
        )

    def _in_bounds_ij(self, ix, iy):
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def update_exploration(self, positions, trees=None):
        """Mark cells around all UAVs as explored, and mark detected trunk footprints."""
        r_cells = int(math.ceil(self.vis_radius / self.cell_size))
        r2 = self.vis_radius * self.vis_radius
        for p in positions:
            ux, uy = float(p[0]), float(p[1])
            cx, cy = self._xy_to_ij(ux, uy)
            for dx in range(-r_cells, r_cells + 1):
                ix = cx + dx
                if ix < 0 or ix >= self.nx:
                    continue
                gx = self.xmin + (ix + 0.5) * self.cell_size
                for dy in range(-r_cells, r_cells + 1):
                    iy = cy + dy
                    if iy < 0 or iy >= self.ny:
                        continue
                    gy = self.ymin + (iy + 0.5) * self.cell_size
                    if (gx - ux) ** 2 + (gy - uy) ** 2 <= r2:
                        if self.grid[ix, iy] == 0:
                            self.grid[ix, iy] = 1
        if trees:
            for tr in trees:
                ix, iy = self._xy_to_ij(tr["x"], tr["y"])
                if self._in_bounds_ij(ix, iy):
                    self.grid[ix, iy] = 2

    def explored_fraction(self):
        return float(np.count_nonzero(self.grid > 0)) / float(self.grid.size)

    def _los_blocked_by_trees(self, vx, vy, target_tree, all_trees):
        """Check if line-of-sight from viewpoint (vx,vy) to target_tree is blocked by another trunk."""
        tx, ty = target_tree["x"], target_tree["y"]
        dx, dy = tx - vx, ty - vy
        L = math.hypot(dx, dy)
        if L < 0.5:
            return True
        stop = L - max(target_tree["radius"] + 0.4, 0.5)
        ux, uy = dx / L, dy / L
        t_key = _tree_key(target_tree)
        for other in all_trees:
            if _tree_key(other) == t_key:
                continue
            ox, oy = other["x"] - vx, other["y"] - vy
            proj = ox * ux + oy * uy
            if 0.0 <= proj <= stop:
                perp = abs(ox * (-uy) + oy * ux)
                if perp < other["radius"] + 0.55:
                    return True
        return False

    def _viewpoint_clear(self, vx, vy, all_trees, margin=1.25, occ_set=None, occ_res=0.5):
        if not (self.xmin + 1.2 <= vx <= self.xmax - 1.2 and self.ymin + 1.2 <= vy <= self.ymax - 1.2):
            return False
        for tr in all_trees:
            if math.hypot(vx - tr["x"], vy - tr["y"]) < tr["radius"] + margin:
                return False
        if occ_set:
            # occ_cells already sit at outer branch surfaces; 0.80m outside foliage prevents clipping without sealing gaps
            occ_m = min(max(margin - 0.35, 0.75), 0.90)
            r_c = int(math.ceil(occ_m / occ_res))
            cx = int(math.floor(vx / occ_res))
            cy = int(math.floor(vy / occ_res))
            occ_m2 = occ_m * occ_m
            for dx in range(-r_c, r_c + 1):
                ox = cx + dx
                wx = (ox + 0.5) * occ_res
                for dy in range(-r_c, r_c + 1):
                    oy = cy + dy
                    if (ox, oy) in occ_set:
                        wy = (oy + 0.5) * occ_res
                        if (vx - wx) ** 2 + (vy - wy) ** 2 < occ_m2:
                            return False
        return True

    def mark_assignment_failed(self, uav_idx, mark_occluded=True):
        """Mark current assignment as failed/unobservable; escalate to occluded ONLY when reached."""
        a = self.assignments[uav_idx]
        if a is None:
            return
        if a["kind"] == "SCAN":
            key = (a["tree_key"], a["sector"])
            tries = self.sector_tries.get(key, 0) + 1
            self.sector_tries[key] = tries
            tfails = self.tree_fail_count.get(a["tree_key"], 0) + 1
            self.tree_fail_count[a["tree_key"]] = tfails
            # On transit blockage or repeated failures (>=2), release sticky bonus so blocked tree cannot ping-pong!
            if (not mark_occluded or tfails >= 2) and self.cur_tree_key[uav_idx] == a["tree_key"]:
                self.cur_tree_key[uav_idx] = None
            if mark_occluded and tries >= self.max_tries:
                occ = self.occluded_patches.setdefault(a["tree_key"], set())
                for zl in a.get("missing_layers", list(range(self.n_z))):
                    occ.add((int(a["sector"]), int(zl)))
        elif a["kind"] == "EXPLORE":
            self.bad_frontiers.add(a["cell"])
        elif a["kind"] == "BRIDGE":
            self.tried_bridge_xy.append((float(a["x"]), float(a["y"])))
            self.bridge_attempts += 1
        self.assignments[uav_idx] = None

    def defer_assignment(self, uav_idx):
        """Defer (预存) a temporarily unreachable SCAN target without permanently penalizing it."""
        a = self.assignments[uav_idx]
        if a is None:
            return
        if a["kind"] == "SCAN":
            self.deferred_tree_keys.add(a["tree_key"])
            if self.cur_tree_key[uav_idx] == a["tree_key"]:
                self.cur_tree_key[uav_idx] = None
        elif a["kind"] == "BRIDGE":
            self.tried_bridge_xy.append((float(a["x"]), float(a["y"])))
            self.bridge_attempts += 1
        elif a["kind"] == "EXPLORE":
            self.bad_frontiers.add(a["cell"])
        self.assignments[uav_idx] = None

    def export_occluded_map(self):
        """Return dict mapping tree_key -> list of (sec, z_layer) for mapper/metrics."""
        return {k: sorted(v) for k, v in self.occluded_patches.items() if v}

    def _build_clearance_grid(
        self,
        start_xy,
        goal_xy,
        trees,
        res=0.75,
        inflate=1.05,
        occ_cells_1m=None,
        occ_res=0.5,
    ):
        """Build shared 2D clearance & hard-block grid over ROI (used by both BFS reachability and A*)."""
        sx, sy = float(start_xy[0]), float(start_xy[1])
        gx, gy = (float(goal_xy[0]), float(goal_xy[1])) if goal_xy is not None else (sx, sy)
        pad = 1.5
        x0 = min(self.xmin, sx, gx) - pad
        x1 = max(self.xmax, sx, gx) + pad
        y0 = min(self.ymin, sy, gy) - pad
        y1 = max(self.ymax, sy, gy) + pad
        nx = max(4, int(math.ceil((x1 - x0) / res)) + 1)
        ny = max(4, int(math.ceil((y1 - y0) / res)) + 1)

        def to_ij(x, y):
            return (
                max(0, min(nx - 1, int(round((x - x0) / res)))),
                max(0, min(ny - 1, int(round((y - y0) / res)))),
            )

        def to_xy(i, j):
            return x0 + i * res, y0 + j * res

        r_hard = max(float(inflate), 0.90)
        r_hard_occ = 0.60
        r_stamp = r_hard + 1.80
        clearance = np.full((nx, ny), 4.0, dtype=np.float32)

        xs = x0 + np.arange(nx, dtype=np.float32) * res
        ys = y0 + np.arange(ny, dtype=np.float32) * res
        out_x = (xs < self.xmin + 0.5) | (xs > self.xmax - 0.5)
        out_y = (ys < self.ymin + 0.5) | (ys > self.ymax - 0.5)
        clearance[out_x, :] = -1.0
        clearance[:, out_y] = -1.0

        if trees:
            rad_c = int(math.ceil((r_stamp + 0.5) / res)) + 1
            for tr in trees:
                tx, ty = float(tr["x"]), float(tr["y"])
                tr_r = float(tr.get("radius", 0.30))
                ci, cj = to_ij(tx, ty)
                i0, i1 = max(0, ci - rad_c), min(nx, ci + rad_c + 1)
                j0, j1 = max(0, cj - rad_c), min(ny, cj + rad_c + 1)
                if i0 >= i1 or j0 >= j1:
                    continue
                dx_g = xs[i0:i1, None] - tx
                dy_g = ys[None, j0:j1] - ty
                d_surf = np.hypot(dx_g, dy_g) - tr_r
                np.minimum(clearance[i0:i1, j0:j1], d_surf, out=clearance[i0:i1, j0:j1])

        if occ_cells_1m:
            half_o = 0.35 * float(occ_res)
            occ_shift = r_hard - r_hard_occ
            rad_o = int(math.ceil((r_hard_occ + 1.80 + half_o) / res)) + 1
            for cell in occ_cells_1m:
                ox = (float(cell[0]) + 0.5) * float(occ_res)
                oy = (float(cell[1]) + 0.5) * float(occ_res)
                ci, cj = to_ij(ox, oy)
                i0, i1 = max(0, ci - rad_o), min(nx, ci + rad_o + 1)
                j0, j1 = max(0, cj - rad_o), min(ny, cj + rad_o + 1)
                if i0 >= i1 or j0 >= j1:
                    continue
                dx_g = xs[i0:i1, None] - ox
                dy_g = ys[None, j0:j1] - oy
                d_occ = np.hypot(dx_g, dy_g) - half_o + occ_shift
                np.minimum(clearance[i0:i1, j0:j1], d_occ, out=clearance[i0:i1, j0:j1])

        blocked = clearance < r_hard
        return {
            "x0": x0, "y0": y0, "nx": nx, "ny": ny, "res": res,
            "r_hard": r_hard, "clearance": clearance, "blocked": blocked,
            "to_ij": to_ij, "to_xy": to_xy,
        }

    def compute_reachable_mask(self, start_xy, trees, res=0.50, inflate=0.95, occ_cells_1m=None, occ_res=0.5):
        """1-pass BFS flood-fill over clearance grid: returns (reachable_bool_2d, grid_meta) in ~1.5 ms."""
        g = self._build_clearance_grid(start_xy, None, trees, res=res, inflate=inflate, occ_cells_1m=occ_cells_1m, occ_res=occ_res)
        nx, ny = g["nx"], g["ny"]
        clearance, blocked = g["clearance"], g["blocked"]
        si, sj = g["to_ij"](float(start_xy[0]), float(start_xy[1]))
        reachable = np.zeros((nx, ny), dtype=bool)
        reachable[si, sj] = True
        q = [(si, sj)]
        head = 0
        nbrs = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))
        while head < len(q):
            ci, cj = q[head]
            head += 1
            c_cur = float(clearance[ci, cj])
            cur_in_margin = bool(blocked[ci, cj])
            for di, dj in nbrs:
                ni, nj = ci + di, cj + dj
                if 0 <= ni < nx and 0 <= nj < ny and not reachable[ni, nj]:
                    if blocked[ni, nj]:
                        if not (cur_in_margin and float(clearance[ni, nj]) >= max(0.0, c_cur - 0.05)):
                            continue
                    reachable[ni, nj] = True
                    q.append((ni, nj))
        return reachable, g

    def plan_astar_lookahead(
        self,
        start_xy,
        goal_xy,
        trees,
        lookahead=3.2,
        res=0.50,
        inflate=0.95,
        occ_cells_1m=None,
        occ_res=1.0,
        hard_block=True,
    ):
        """Hard-blocked, maximum-clearance (corridor-centered) 2D A* inside the ROI box."""
        sx, sy = float(start_xy[0]), float(start_xy[1])
        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        if math.hypot(gx - sx, gy - sy) <= 1.0:
            return (
                float(np.clip(gx, self.xmin + 0.6, self.xmax - 0.6)),
                float(np.clip(gy, self.ymin + 0.6, self.ymax - 0.6)),
            )

        g = self._build_clearance_grid(
            (sx, sy), (gx, gy), trees, res=res, inflate=inflate, occ_cells_1m=occ_cells_1m, occ_res=occ_res
        )
        nx, ny, r_hard = g["nx"], g["ny"], g["r_hard"]
        clearance = g["clearance"]
        blocked = g["blocked"].copy()
        to_ij, to_xy = g["to_ij"], g["to_xy"]
        si, sj = to_ij(sx, sy)
        gi, gj = to_ij(gx, gy)
        if (si, sj) == (gi, gj):
            return (
                float(np.clip(gx, self.xmin + 0.6, self.xmax - 0.6)),
                float(np.clip(gy, self.ymin + 0.6, self.ymax - 0.6)),
            )

        if hard_block and clearance[gi, gj] < r_hard - 0.20:
            return None, None

        margin_arr = np.maximum(clearance - r_hard + 0.30, 0.30)
        cost_grid = 1.0 + np.minimum(3.0 / (margin_arr * margin_arr), 25.0)
        if not hard_block:
            cost_grid = np.where(blocked, 80.0, cost_grid)
        blocked[gi, gj] = False

        # 8-connected A* search with hard obstacle blocking + monotonic escape if starting inside margin
        pq = [(math.hypot(gi - si, gj - sj), 0.0, si, sj)]
        g_score = {(si, sj): 0.0}
        came = {}
        nbrs = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
        )
        found = False
        expansions = 0
        while pq and expansions < 7000:
            _f, gc, ci, cj = heapq.heappop(pq)
            if (ci, cj) == (gi, gj):
                found = True
                break
            if gc > g_score.get((ci, cj), 1e18) + 1e-6:
                continue
            expansions += 1
            c_cur = float(clearance[ci, cj])
            cur_in_margin = bool(blocked[ci, cj])
            for di, dj, step_d in nbrs:
                ni, nj = ci + di, cj + dj
                if 0 <= ni < nx and 0 <= nj < ny:
                    if hard_block and blocked[ni, nj]:
                        # Allow stepping out of margin only via non-worsening clearance inside ROI
                        if not (cur_in_margin and float(clearance[ni, nj]) >= max(0.0, c_cur - 0.05)):
                            continue
                    ng = gc + step_d * float(cost_grid[ni, nj])
                    if ng < g_score.get((ni, nj), 1e18):
                        g_score[(ni, nj)] = ng
                        came[(ni, nj)] = (ci, cj)
                        heapq.heappush(pq, (ng + math.hypot(gi - ni, gj - nj), ng, ni, nj))

        if not found:
            if hard_block:
                return None, None
            return (
                float(np.clip(gx, self.xmin + 0.6, self.xmax - 0.6)),
                float(np.clip(gy, self.ymin + 0.6, self.ymax - 0.6)),
            )

        path = [(gi, gj)]
        cur = (gi, gj)
        while cur in came:
            cur = came[cur]
            path.append(cur)
        path.reverse()

        def _seg_clear(tx, ty):
            dist_s = math.hypot(tx - sx, ty - sy)
            steps = max(2, int(math.ceil(dist_s / (0.4 * res))))
            for k in range(1, steps):
                frac = k / float(steps)
                ci_k, cj_k = to_ij(sx + frac * (tx - sx), sy + frac * (ty - sy))
                if (ci_k, cj_k) != (si, sj) and blocked[ci_k, cj_k]:
                    return False
            return True

        # Walk along safe corridor-centered A* path and pick the furthest LOS-clear waypoint
        chosen = to_xy(path[1][0], path[1][1]) if len(path) > 1 else (gx, gy)
        acc = 0.0
        prev_x, prev_y = sx, sy
        for idx_p, (i, j) in enumerate(path[1:], start=1):
            wx, wy = to_xy(i, j)
            acc += math.hypot(wx - prev_x, wy - prev_y)
            if idx_p > 1 and not _seg_clear(wx, wy):
                break
            chosen = (wx, wy)
            prev_x, prev_y = wx, wy
            if acc >= lookahead:
                break
        return (
            float(np.clip(chosen[0], self.xmin + 0.6, self.xmax - 0.6)),
            float(np.clip(chosen[1], self.ymin + 0.6, self.ymax - 0.6)),
        )

    def _find_clear_viewpoint(self, tr, base_ang, trees, claimed_xy, occ_set=None, occ_res=0.5):
        """Search standoff & small azimuth offsets around base_ang for a clear LOS viewpoint."""
        r_base = float(tr["radius"]) + self.view_standoff
        standoffs = (r_base, r_base + 0.65, r_base + 1.30, max(float(tr["radius"]) + 1.85, r_base - 0.45))
        ang_offsets = (0.0, math.radians(14.0), math.radians(-14.0), math.radians(26.0), math.radians(-26.0))
        for da in ang_offsets:
            ang = base_ang + da
            ca, sa = math.cos(ang), math.sin(ang)
            for rv in standoffs:
                vx = tr["x"] + rv * ca
                vy = tr["y"] + rv * sa
                if not self._viewpoint_clear(vx, vy, trees, margin=1.25, occ_set=occ_set, occ_res=occ_res):
                    continue
                if any(math.hypot(vx - ox, vy - oy) < self.min_viewpoint_sep for ox, oy in claimed_xy):
                    continue
                if self._los_blocked_by_trees(vx, vy, tr, trees):
                    continue
                return vx, vy
        return None

    def mark_assignment_done(self, uav_idx):
        self.assignments[uav_idx] = None

    def reset_retry_state(self):
        """Clear stale frontier/bridge/tree retry blocks when deferred trees still need inspection."""
        self.bad_frontiers.clear()
        self.tried_bridge_xy.clear()
        self.bridge_attempts = 0
        self.tree_fail_count.clear()
        for k in list(self.sector_tries.keys()):
            if self.sector_tries[k] >= self.max_tries:
                self.sector_tries[k] = max(0, self.max_tries - 1)

    def assign_explore_frontiers(self, positions, trees=None, occ_cells=None, occ_res=0.5):
        """Assign mutually exclusive under-canopy frontiers verified clear of trees & LiDAR obstacles."""
        occ_set = {(int(c[0]), int(c[1])) for c in occ_cells} if occ_cells else None
        # Collect frontier cells: explored(1) bordering at least one unknown(0)
        frontiers = []
        for ix in range(1, self.nx - 1):
            for iy in range(1, self.ny - 1):
                if self.grid[ix, iy] != 1 or (ix, iy) in self.bad_frontiers:
                    continue
                if (
                    self.grid[ix - 1, iy] == 0
                    or self.grid[ix + 1, iy] == 0
                    or self.grid[ix, iy - 1] == 0
                    or self.grid[ix, iy + 1] == 0
                ):
                    fx, fy = self._ij_to_xy(ix, iy)
                    frontiers.append(((ix, iy), fx, fy))

        if not frontiers:
            return self.assignments

        # Keep existing active frontier targets so UAVs don't jitter
        claimed_xy = []
        for i in range(self.n_uavs):
            a = self.assignments[i]
            if a is not None and a["kind"] == "EXPLORE":
                ix, iy = a["cell"]
                # Drop if already surrounded by explored cells
                has_unk = (
                    self._in_bounds_ij(ix - 1, iy) and self.grid[ix - 1, iy] == 0
                ) or (
                    self._in_bounds_ij(ix + 1, iy) and self.grid[ix + 1, iy] == 0
                ) or (
                    self._in_bounds_ij(ix, iy - 1) and self.grid[ix, iy - 1] == 0
                ) or (
                    self._in_bounds_ij(ix, iy + 1) and self.grid[ix, iy + 1] == 0
                )
                if has_unk:
                    claimed_xy.append((a["x"], a["y"]))
                else:
                    self.assignments[i] = None

        for i in range(self.n_uavs):
            if self.assignments[i] is not None:
                continue
            ux, uy = float(positions[i, 0]), float(positions[i, 1])
            best = None
            best_score = -1e18
            for cell, fx, fy in frontiers:
                if (trees or occ_set) and not self._viewpoint_clear(
                    fx, fy, trees or [], margin=1.35, occ_set=occ_set, occ_res=occ_res
                ):
                    continue
                d_self = math.hypot(fx - ux, fy - uy)
                if d_self < 3.5:
                    continue
                # Mutual exclusion penalty if too close to another UAV's frontier
                min_other = min((math.hypot(fx - ox, fy - oy) for ox, oy in claimed_xy), default=1e9)
                sep_bonus = 0.0 if min_other >= self.min_frontier_sep else -40.0 * (self.min_frontier_sep - min_other)
                # Prefer reasonably close frontiers while pushing outward into unknown forest
                score = -d_self + sep_bonus
                if score > best_score:
                    best_score = score
                    best = (cell, fx, fy)

            if best is not None:
                cell, fx, fy = best
                claimed_xy.append((fx, fy))
                self.assignments[i] = {
                    "kind": "EXPLORE",
                    "cell": cell,
                    "x": fx,
                    "y": fy,
                    "label": f"frontier({fx:.1f},{fy:.1f})",
                }
        return self.assignments

    def assign_tree_scan_targets(self, positions, trees, occ_cells=None, occ_res=0.5):
        """Assign mutually exclusive uncovered tree-trunk (tree, sector) viewpoints verified clear of foliage."""
        if not trees:
            return self.assignments

        occ_set = {(int(c[0]), int(c[1])) for c in occ_cells} if occ_cells else None
        tree_by_key = {_tree_key(t): t for t in trees}

        # Validate existing SCAN/BRIDGE assignments (release if done, covered, OR newly blocked by LiDAR foliage!)
        claimed_keys = set()
        claimed_xy = []
        for i in range(self.n_uavs):
            a = self.assignments[i]
            if a is None:
                continue
            if a["kind"] == "BRIDGE":
                claimed_xy.append((a["x"], a["y"]))
                continue
            if a["kind"] != "SCAN":
                continue
            tr = tree_by_key.get(a["tree_key"])
            if (
                tr is None
                or tr["done"]
                or (a["sector"] not in tr["missing_sectors"])
                or (occ_set and not self._viewpoint_clear(a["x"], a["y"], trees, margin=1.10, occ_set=occ_set, occ_res=occ_res))
            ):
                self.assignments[i] = None
            else:
                claimed_keys.add((a["tree_key"], a["sector"]))
                claimed_xy.append((a["x"], a["y"]))

        # Drop done trees from deferred pool
        for tkey, tr in tree_by_key.items():
            if tr["done"]:
                self.deferred_tree_keys.discard(tkey)

        # Assign idle UAVs greedily by highest marginal coverage gain / flight cost among REACHABLE viewpoints;
        # temporarily unreachable trees stay DEFERRED (预存) and auto-reactivate once a corridor opens!
        for i in range(self.n_uavs):
            if self.assignments[i] is not None and self.assignments[i]["kind"] in ("SCAN", "BRIDGE"):
                continue
            ux, uy = float(positions[i, 0]), float(positions[i, 1])
            reachable, gmeta = self.compute_reachable_mask(
                (ux, uy), trees, res=0.50, inflate=0.95, occ_cells_1m=occ_cells, occ_res=occ_res
            )
            to_ij, to_xy = gmeta["to_ij"], gmeta["to_xy"]
            nx_g, ny_g = gmeta["nx"], gmeta["ny"]
            clr_g, r_h = gmeta["clearance"], gmeta["r_hard"]

            def _is_vp_reachable(vx, vy):
                vi, vj = to_ij(vx, vy)
                if clr_g[vi, vj] < r_h - 0.20:
                    return False
                if reachable[vi, vj]:
                    return True
                for ddi, ddj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    ni, nj = vi + ddi, vj + ddj
                    if 0 <= ni < nx_g and 0 <= nj < ny_g and reachable[ni, nj]:
                        return True
                return False

            best = None
            best_score = -1.0
            deferred_vps = []
            reachable_tkeys = set()

            for tr in trees:
                if tr["done"] or not tr["missing_sectors"]:
                    continue
                tkey = _tree_key(tr)
                tree_fails = self.tree_fail_count.get(tkey, 0)
                if tree_fails >= 3:
                    continue
                frac = float(tr.get("cov_reachable", tr["cov_joint"]))
                switched = 0.0 if self.cur_tree_key[i] == tkey else 1.0
                miss_layers_map = tr.get("missing_layers_by_sec", {})
                status_mult = 1.25 if tr.get("status") == "candidate" else 1.0

                for sec in tr["missing_sectors"]:
                    if (tkey, sec) in claimed_keys:
                        continue
                    if self.sector_tries.get((tkey, sec), 0) >= self.max_tries:
                        continue
                    ang = -math.pi + (sec + 0.5) * (2.0 * math.pi / self.n_theta)
                    vp = self._find_clear_viewpoint(tr, ang, trees, claimed_xy, occ_set=occ_set, occ_res=occ_res)
                    if vp is None:
                        # NEVER mark a tree sector physically occluded remotely before flying there!
                        # Occlusion may ONLY be recorded when the UAV physically arrives & dwells with no progress.
                        continue
                    vx, vy = vp

                    # Reachability gate: if currently disconnected, DEFER (预存) instead of discarding!
                    if not _is_vp_reachable(vx, vy):
                        deferred_vps.append((tkey, vx, vy))
                        continue
                    reachable_tkeys.add(tkey)

                    # Multi-sector joint visibility gain: one forward-facing stop covers sec and neighbors
                    miss_cur = miss_layers_map.get(str(sec), list(range(self.n_z)))
                    n_gain_patches = len(miss_cur)
                    for nb_off in (-1, 1):
                        nb_sec = (sec + nb_off) % self.n_theta
                        if nb_sec in tr["missing_sectors"]:
                            n_gain_patches += 0.65 * len(miss_layers_map.get(str(nb_sec), list(range(self.n_z))))

                    # Adaptive AGL for missing height layers under tilted MID-360S (-29.5..+29.5 deg front FOV)
                    if miss_cur and max(miss_cur) <= 1:
                        target_agl = 1.65
                    elif miss_cur and min(miss_cur) >= max(1, self.n_z - 2):
                        target_agl = 2.40
                    else:
                        target_agl = 2.00

                    dist = math.hypot(vx - ux, vy - uy)
                    # KB_forest.md Eq. (3) generalized to 2D (theta, z) patch gain (+ fail penalty anti-ping-pong)
                    gain = (n_gain_patches / float(self.n_theta * self.n_z)) * (1.0 + self.gain_close * frac) * status_mult
                    cost = max(dist, 0.5) + self.cost_switch * switched + 10.0 * max(0, tree_fails - 1)
                    score = gain / cost
                    if score > best_score:
                        best_score = score
                        target_yaw = math.atan2(tr["y"] - vy, tr["x"] - vx)
                        best = {
                            "kind": "SCAN",
                            "tree_id": tr["id"],
                            "tree_key": tkey,
                            "tree_xy": (tr["x"], tr["y"]),
                            "tree_cov": frac,
                            "tree_synergy": float(tr.get("synergy_gain", 0.0)),
                            "sector": int(sec),
                            "missing_layers": list(miss_cur),
                            "target_agl": target_agl,
                            "target_yaw": target_yaw,
                            "x": vx,
                            "y": vy,
                            "ground_z": float(tr["ground_z"]),
                            "init_bins": int(tr["bins"][sec]) if sec < len(tr["bins"]) else 0,
                            "label": f"T{tr['id']:02d}-S{sec:02d}",
                        }

            # Update deferred pool: reactivate any tree that became reachable; store still-disconnected trees
            for tk in reachable_tkeys:
                self.deferred_tree_keys.discard(tk)
            def_tkeys = {tk for tk, _vx, _vy in deferred_vps if tk not in reachable_tkeys}
            self.deferred_tree_keys.update(def_tkeys)

            if best is not None:
                # Re-opening new reachable trees resets bridge attempt budget for future pockets
                if len(reachable_tkeys) > 0:
                    self.bridge_attempts = 0
                self.assignments[i] = best
                self.cur_tree_key[i] = best["tree_key"]
                claimed_keys.add((best["tree_key"], best["sector"]))
                claimed_xy.append((best["x"], best["y"]))
            elif deferred_vps and self.bridge_attempts < 8:
                # All locally reachable trees are DONE, but deferred (预存) trees exist across a gap!
                # Fly to the reachable stepping-stone cell closest to the deferred trees to scan & open the route.
                def_pts = np.array([[vx, vy] for _tk, vx, vy in deferred_vps], dtype=float)
                best_bridge = None
                best_bdist = 1e18
                rc_i, rc_j = np.where(reachable & (clr_g >= r_h + 0.12))
                for bi, bj in zip(rc_i.tolist(), rc_j.tolist()):
                    bx, by = to_xy(bi, bj)
                    if not (self.xmin + 1.2 <= bx <= self.xmax - 1.2 and self.ymin + 1.2 <= by <= self.ymax - 1.2):
                        continue
                    if math.hypot(bx - ux, by - uy) < 2.2:
                        continue
                    if any(math.hypot(bx - tx, by - ty) < 4.5 for tx, ty in self.tried_bridge_xy):
                        continue
                    d_to_def = float(np.min(np.hypot(def_pts[:, 0] - bx, def_pts[:, 1] - by)))
                    if d_to_def < best_bdist:
                        best_bdist = d_to_def
                        best_bridge = (bx, by)
                if best_bridge is not None:
                    bx, by = best_bridge
                    # Aim yaw toward the nearest deferred viewpoint so tilted LiDAR scans the passage!
                    j_near = int(np.argmin(np.hypot(def_pts[:, 0] - bx, def_pts[:, 1] - by)))
                    dx_d, dy_d = float(def_pts[j_near, 0]), float(def_pts[j_near, 1])
                    self.assignments[i] = {
                        "kind": "BRIDGE",
                        "x": bx,
                        "y": by,
                        "look_xy": (dx_d, dy_d),
                        "n_deferred": len(def_tkeys),
                        "label": f"BRIDGE({bx:.1f},{by:.1f})->激活{len(def_tkeys)}棵",
                    }
                    claimed_xy.append((bx, by))
                else:
                    self.assignments[i] = None
            else:
                self.assignments[i] = None

        return self.assignments


class CollisionReportTracker:
    """Tracks AirSim collisions, near-miss clearance episodes, and under-canopy AGL audit."""

    def __init__(self, namespaces=("uav1", "uav2", "uav3"), near_obs_m=0.70, near_uav_m=1.55):
        self.namespaces = list(namespaces)
        self.near_obs_m = float(near_obs_m)
        self.near_uav_m = float(near_uav_m)
        self.collisions = []
        self.near_misses = []  # finalized episodes
        self._active_obs_nm = {ns: None for ns in self.namespaces}
        self._active_uav_nm = {ns: None for ns in self.namespaces}
        self.per_uav_min_obs = {ns: float("inf") for ns in self.namespaces}
        self.per_uav_min_pair = {ns: float("inf") for ns in self.namespaces}
        self.per_uav_min_agl = {ns: float("inf") for ns in self.namespaces}
        self.per_uav_max_agl = {ns: float("-inf") for ns in self.namespaces}
        self.per_uav_min_z = {ns: float("inf") for ns in self.namespaces}
        self.per_uav_max_z = {ns: float("-inf") for ns in self.namespaces}

    def add_collision(self, evt, elapsed_sec, phase="", target=""):
        rec = {
            "t_sec": round(float(elapsed_sec), 2),
            "uav": str(evt.get("uav", "unknown")),
            "object_name": str(evt.get("object_name", "")),
            "pos": evt.get("pos", [0.0, 0.0, 0.0]),
            "speed_mps": float(evt.get("speed_mps", 0.0)),
            "penetration_depth": float(evt.get("penetration_depth", 0.0)),
            "phase": str(phase),
            "target": str(target),
        }
        self.collisions.append(rec)
        return rec

    def _update_episode(self, store, ns, active, t_sec, dist, pos, kind, phase, target):
        ep = store[ns]
        if active:
            if ep is None:
                store[ns] = {
                    "kind": kind,
                    "uav": ns,
                    "start_t": float(t_sec),
                    "end_t": float(t_sec),
                    "min_dist": float(dist),
                    "pos": [round(float(x), 2) for x in pos],
                    "phase": str(phase),
                    "target": str(target),
                }
            else:
                ep["end_t"] = float(t_sec)
                if dist < ep["min_dist"]:
                    ep["min_dist"] = float(dist)
                    ep["pos"] = [round(float(x), 2) for x in pos]
        elif ep is not None:
            ep["duration"] = round(ep["end_t"] - ep["start_t"], 2)
            self.near_misses.append(ep)
            store[ns] = None

    def update_tick(self, elapsed_sec, positions, grounds, obs_dists, pair_dists, phase="", targets=None):
        for i, ns in enumerate(self.namespaces):
            p = positions[i]
            pz = float(p[2])
            agl = pz - float(grounds[i])
            self.per_uav_min_z[ns] = min(self.per_uav_min_z[ns], pz)
            self.per_uav_max_z[ns] = max(self.per_uav_max_z[ns], pz)
            self.per_uav_min_agl[ns] = min(self.per_uav_min_agl[ns], agl)
            self.per_uav_max_agl[ns] = max(self.per_uav_max_agl[ns], agl)

            d_obs = float(obs_dists[i])
            d_uav = float(pair_dists[i])
            self.per_uav_min_obs[ns] = min(self.per_uav_min_obs[ns], d_obs)
            self.per_uav_min_pair[ns] = min(self.per_uav_min_pair[ns], d_uav)

            tgt = targets[i] if targets and i < len(targets) else ""
            self._update_episode(
                self._active_obs_nm, ns, d_obs < self.near_obs_m, elapsed_sec, d_obs, p, "OBS_NEAR_MISS", phase, tgt
            )
            self._update_episode(
                self._active_uav_nm, ns, d_uav < self.near_uav_m, elapsed_sec, d_uav, p, "UAV_NEAR_MISS", phase, tgt
            )

    def finalize(self):
        for store in (self._active_obs_nm, self._active_uav_nm):
            for ns, ep in list(store.items()):
                if ep is not None:
                    ep["duration"] = round(ep["end_t"] - ep["start_t"], 2)
                    self.near_misses.append(ep)
                    store[ns] = None

    def format_markdown(self, run_duration_sec, tree_summary=None):
        self.finalize()
        lines = [
            "# 多机林下协同巡检 — 碰撞与安全报告",
            "",
            f"- 巡检时长：`{run_duration_sec:.1f} s`",
            f"- **AirSim 真实碰撞总次数：`{len(self.collisions)}`**",
            f"- 近距险情（Near-Miss，障碍 `<{self.near_obs_m:.2f}m` 或机间 `<{self.near_uav_m:.2f}m`）：`{len(self.near_misses)}` 段",
        ]
        if tree_summary:
            lines.append(
                f"- 林下树干巡检汇总：检出 `{tree_summary.get('n_trees', 0)}` 棵，"
                f"达标(>=83%) `{tree_summary.get('n_done', 0)}` 棵，"
                f"三机联合均值 `{tree_summary.get('mean_cov_joint', 0.0)*100:.1f}%`"
                f"（单机最佳 `{tree_summary.get('mean_cov_best_single', 0.0)*100:.1f}%`，"
                f"三机协同 `+{tree_summary.get('mean_synergy_gain', 0.0)*100:.1f}%`）"
            )

        lines += [
            "",
            "## 1. 各机安全与林下高度审计",
            "",
            "| 机型 | 碰撞次数 | 最小障碍距离 (m) | 最小机间距 (m) | 世界高度 Z 范围 (m) | 真实林下 AGL 范围 (m) |",
            "|---|---:|---:|---:|---|---|",
        ]
        canopy_breach = []
        for ns in self.namespaces:
            c_cnt = sum(1 for c in self.collisions if c["uav"] == ns)
            mo = f"{self.per_uav_min_obs[ns]:.2f}" if math.isfinite(self.per_uav_min_obs[ns]) else ">2.1"
            mp = f"{self.per_uav_min_pair[ns]:.2f}" if math.isfinite(self.per_uav_min_pair[ns]) else "N/A"
            if math.isfinite(self.per_uav_min_z[ns]):
                z_s = f"{self.per_uav_min_z[ns]:.2f} ~ {self.per_uav_max_z[ns]:.2f}"
            else:
                z_s = "N/A"
            if math.isfinite(self.per_uav_min_agl[ns]):
                agl_s = f"{self.per_uav_min_agl[ns]:.2f} ~ {self.per_uav_max_agl[ns]:.2f}"
                if self.per_uav_max_agl[ns] > 3.5:
                    canopy_breach.append(f"{ns}(max_AGL={self.per_uav_max_agl[ns]:.2f}m)")
            else:
                agl_s = "N/A"
            lines.append(f"| `{ns}` | **{c_cnt}** | {mo} | {mp} | {z_s} | {agl_s} |")
        if canopy_breach:
            lines.append("")
            lines.append(f"> ⚠️ **林下高度超限警告**：{', '.join(canopy_breach)} 曾高于 3.5 m AGL，请检查地形高程或护栏。")

        lines += ["", "## 2. 碰撞事件明细（AirSim CollisionInfo）", ""]
        if not self.collisions:
            lines.append("本次运行 **0 次碰撞**。")
        else:
            lines += [
                "| 时刻 (s) | 机型 | 碰撞物体 | 位置 (x, y, z) | 速度 (m/s) | 穿透深度 (m) | 阶段 / 目标 |",
                "|---:|---|---|---|---:|---:|---|",
            ]
            for c in self.collisions:
                p = c["pos"]
                lines.append(
                    f"| {c['t_sec']:.1f} | `{c['uav']}` | `{c['object_name'] or 'unknown'}` | "
                    f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) | {c['speed_mps']:.2f} | "
                    f"{c['penetration_depth']:.3f} | {c['phase']} / {c['target']} |"
                )

        lines += ["", "## 3. 近距险情明细（Near-Miss）", ""]
        if not self.near_misses:
            lines.append("本次运行无近距险情。")
        else:
            lines += [
                "| 类型 | 机型 | 起始~结束 (s) | 持续 (s) | 最小净距 (m) | 位置 (x, y, z) | 阶段 / 目标 |",
                "|---|---|---|---:|---:|---|---|",
            ]
            for nm in sorted(self.near_misses, key=lambda x: x["start_t"]):
                p = nm["pos"]
                lines.append(
                    f"| {nm['kind']} | `{nm['uav']}` | {nm['start_t']:.1f}~{nm['end_t']:.1f} | "
                    f"{nm['duration']:.2f} | {nm['min_dist']:.2f} | "
                    f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) | {nm['phase']} / {nm['target']} |"
                )
        return "\n".join(lines) + "\n"

    def save_reports(self, md_path, csv_path, run_duration_sec, tree_summary=None):
        md_text = self.format_markdown(run_duration_sec, tree_summary)
        os.makedirs(os.path.dirname(os.path.abspath(md_path)), exist_ok=True)
        with open(md_path, "w", encoding="utf-8") as f:
            f.write(md_text)
        with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(["event_type", "uav", "t_start_s", "t_end_s", "min_dist_or_pen_m", "speed_mps", "object", "x", "y", "z", "phase", "target"])
            for c in self.collisions:
                p = c["pos"]
                w.writerow(["COLLISION", c["uav"], c["t_sec"], c["t_sec"], c["penetration_depth"], c["speed_mps"], c["object_name"], p[0], p[1], p[2], c["phase"], c["target"]])
            for nm in self.near_misses:
                p = nm["pos"]
                w.writerow([nm["kind"], nm["uav"], nm["start_t"], nm["end_t"], nm["min_dist"], "", "", p[0], p[1], p[2], nm["phase"], nm["target"]])
        return md_text
