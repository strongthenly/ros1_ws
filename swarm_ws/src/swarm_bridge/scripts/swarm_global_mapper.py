#!/usr/bin/env python3
"""Real-time M2 3-UAV Forest Fusion Mapper + Online Trunk Detection & (theta, z) Coverage.

Fuses /uav1..3/lidar into a shared 3D voxel map in `world` NWU frame while tracking per-UAV
bitmasks (uav1=1, uav2=2, uav3=4), then runs 3D multi-slice trunk detection & cylindrical
(theta, z) coverage evaluation (KB_forest.md) live!

Publishes:
  /swarm/trunk_cloud  (PointCloud2: ONLY clean trunk band AGL 0.8-3.2m -> clutter-free RViz!)
  /swarm/tree_markers (MarkerArray: green/amber/red trunk cylinders + coverage % labels)
  /swarm/global_map   (PointCloud2: full 3D fused voxels with intensity=1/2/3 UAV count)

Services:
  /swarm/save_map     (Trigger: exports global_map_<ts>.pcd AND trees_coverage_<ts>.csv)
"""
import datetime
import json
import math
import os
import sys
import threading
import time

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import numpy as np
from swarm_safety_core import quat_to_rot_matrix
from swarm_forest_core import detect_trunks_and_coverage, export_trees_csv


class VoxelFusionMap:
    """Thread-safe 3D voxel fusion map with per-UAV bitmask tracking (pure Python + NumPy)."""

    def __init__(
        self,
        voxel_size=0.20,
        min_range=0.6,
        max_range=28.0,
        z_min=-25.0,
        z_max=70.0,
        roi_bounds=None,
        roi_pad=5.0,
        max_rel_z=None,
    ):
        self.voxel_size = float(voxel_size)
        self.inv_v = 1.0 / self.voxel_size
        self.min_r2 = float(min_range) ** 2
        self.max_r2 = float(max_range) ** 2
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.roi_bounds = tuple(float(v) for v in roi_bounds) if roi_bounds is not None else None
        self.roi_pad = float(roi_pad)
        self.max_rel_z = float(max_rel_z) if max_rel_z is not None else None
        self.lock = threading.Lock()
        self.voxels = {}  # (ix, iy, iz) -> int bitmask (bit0=uav1, bit1=uav2, bit2=uav3)
        self.dirty = False

    def insert_world_scan(self, uav_idx, world_xyz, sensor_pos_world=None):
        """Insert already-registered world-frame points (e.g. FAST-LIVO2 /cloud_registered) directly."""
        if world_xyz is None or len(world_xyz) == 0:
            return 0
        world_pts = np.asarray(world_xyz, dtype=np.float32)
        if world_pts.ndim != 2 or world_pts.shape[1] < 3:
            return 0
        world_pts = world_pts[np.isfinite(world_pts[:, :3]).all(axis=1), :3]
        if world_pts.shape[0] == 0:
            return 0

        if sensor_pos_world is not None:
            pos = np.asarray(sensor_pos_world, dtype=np.float32)
            diff = world_pts - pos
            r2 = diff[:, 0] ** 2 + diff[:, 1] ** 2 + diff[:, 2] ** 2
            rmask = (r2 >= self.min_r2) & (r2 <= self.max_r2)
            world_pts = world_pts[rmask]
            if world_pts.shape[0] == 0:
                return 0
            z_hi_eff = min(self.z_max, float(pos[2]) + self.max_rel_z) if self.max_rel_z is not None else self.z_max
        else:
            z_hi_eff = self.z_max

        z_mask = (world_pts[:, 2] >= self.z_min) & (world_pts[:, 2] <= z_hi_eff)
        if self.roi_bounds is not None:
            rx0, rx1, ry0, ry1 = self.roi_bounds
            p = self.roi_pad
            z_mask &= (
                (world_pts[:, 0] >= rx0 - p)
                & (world_pts[:, 0] <= rx1 + p)
                & (world_pts[:, 1] >= ry0 - p)
                & (world_pts[:, 1] <= ry1 + p)
            )
        world_pts = world_pts[z_mask]
        if world_pts.shape[0] == 0:
            return 0

        idx = np.floor(world_pts * self.inv_v).astype(np.int32)
        uniq = np.unique(idx, axis=0)
        bit = 1 << int(uav_idx)

        added = 0
        with self.lock:
            vmap = self.voxels
            for ix, iy, iz in uniq.tolist():
                key = (ix, iy, iz)
                prev = vmap.get(key, 0)
                new_val = prev | bit
                if new_val != prev:
                    vmap[key] = new_val
                    if prev == 0:
                        added += 1
            if added > 0 or len(uniq) > 0:
                self.dirty = True
        return added

    def insert_scan(self, uav_idx, lidar_local_xyz, pos_world, quat_world):
        if lidar_local_xyz is None or len(lidar_local_xyz) == 0:
            return 0
        pts = np.asarray(lidar_local_xyz, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 3:
            return 0

        r2 = pts[:, 0] ** 2 + pts[:, 1] ** 2 + pts[:, 2] ** 2
        mask = (r2 >= self.min_r2) & (r2 <= self.max_r2) & np.isfinite(pts[:, :3]).all(axis=1)
        pts = pts[mask, :3]
        if pts.shape[0] == 0:
            return 0

        rot = quat_to_rot_matrix(*quat_world).astype(np.float32)
        pos = np.asarray(pos_world, dtype=np.float32)
        world_pts = pts @ rot.T + pos

        z_hi_eff = min(self.z_max, float(pos[2]) + self.max_rel_z) if self.max_rel_z is not None else self.z_max
        z_mask = (world_pts[:, 2] >= self.z_min) & (world_pts[:, 2] <= z_hi_eff)
        if self.roi_bounds is not None:
            rx0, rx1, ry0, ry1 = self.roi_bounds
            p = self.roi_pad
            z_mask &= (
                (world_pts[:, 0] >= rx0 - p)
                & (world_pts[:, 0] <= rx1 + p)
                & (world_pts[:, 1] >= ry0 - p)
                & (world_pts[:, 1] <= ry1 + p)
            )
        world_pts = world_pts[z_mask]
        if world_pts.shape[0] == 0:
            return 0

        idx = np.floor(world_pts * self.inv_v).astype(np.int32)
        uniq = np.unique(idx, axis=0)
        bit = 1 << int(uav_idx)

        added = 0
        with self.lock:
            vmap = self.voxels
            for ix, iy, iz in uniq.tolist():
                key = (ix, iy, iz)
                prev = vmap.get(key, 0)
                new_val = prev | bit
                if new_val != prev:
                    vmap[key] = new_val
                    if prev == 0:
                        added += 1
            if added > 0 or len(uniq) > 0:
                self.dirty = True
        return added

    def export_xyz_masks(self):
        """Return (centers_xyz float32 Nx3, uav_masks uint8 N, coverage_counts float32 N, stats)."""
        with self.lock:
            n = len(self.voxels)
            if n == 0:
                return (
                    np.zeros((0, 3), dtype="<f4"),
                    np.zeros(0, dtype=np.uint8),
                    np.zeros(0, dtype="<f4"),
                    {"total": 0, "multi_uav": 0, "overlap_ratio": 0.0},
                )
            keys = np.fromiter(
                (c for k in self.voxels.keys() for c in k), dtype=np.int32, count=n * 3
            ).reshape(n, 3)
            masks = np.fromiter(self.voxels.values(), dtype=np.uint8, count=n)
            self.dirty = False

        pop_lut = np.array([0, 1, 1, 2, 1, 2, 2, 3], dtype="<f4")
        counts = pop_lut[masks & 7]
        centers = (keys.astype("<f4") + 0.5) * np.float32(self.voxel_size)
        multi = int(np.count_nonzero(counts >= 2.0))
        stats = {
            "total": n,
            "multi_uav": multi,
            "overlap_ratio": float(multi) / float(n) if n > 0 else 0.0,
        }
        return centers, masks, counts, stats

    def export_xyzi_array(self):
        centers, _masks, counts, stats = self.export_xyz_masks()
        n = centers.shape[0]
        if n == 0:
            return np.zeros((0, 4), dtype="<f4"), stats
        xyzi = np.empty((n, 4), dtype="<f4")
        xyzi[:, :3] = centers
        xyzi[:, 3] = counts
        return xyzi, stats

    def save_pcd(self, filepath):
        xyzi, stats = self.export_xyzi_array()
        n = xyzi.shape[0]
        os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z intensity\n"
            "SIZE 4 4 4 4\n"
            "TYPE F F F F\n"
            "COUNT 1 1 1 1\n"
            f"WIDTH {n}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {n}\n"
            "DATA binary\n"
        )
        with open(filepath, "wb") as f:
            f.write(header.encode("ascii"))
            if n > 0:
                f.write(xyzi.tobytes())
        return n, stats


class PersistentTreeRegistry:
    """Maintains stable tree IDs & frozen (x, y, ground_z, radius) across mapping frames.

    Fixes three real-world forest issues:
      1. Prevents tree positions & IDs from jumping/renumbering as new pine-needle voxels arrive.
      2. Requires multi-frame confirmation (`confirm_obs=3`) and minimum trunk separation
         (`min_sep_new=2.1m`) so transient pine side-branch peaks NEVER bloat into phantom trees!
      3. Never drops an already-confirmed tree for 1-2 frames (preventing A* obstacle map holes!).
    """

    def __init__(self, match_radius=1.8, min_sep_new=2.1, confirm_obs=3, freeze_obs=5, done_frac=0.95):
        self.match_radius = float(match_radius)
        self.min_sep_new = float(min_sep_new)
        self.confirm_obs = max(1, int(confirm_obs))
        self.freeze_obs = int(freeze_obs)
        self.done_frac = float(done_frac)
        self.next_id = 1
        self.tracks = {}  # permanent tid -> dict

    def update(self, detected_trees):
        matched_tids = set()
        for det in detected_trees:
            dx_c, dy_c = float(det["x"]), float(det["y"])
            best_tid = None
            best_d = self.match_radius
            for tid, tr in self.tracks.items():
                if tid in matched_tids:
                    continue
                d = math.hypot(dx_c - tr["x"], dy_c - tr["y"])
                if d < best_d:
                    best_d = d
                    best_tid = tid

            if best_tid is not None:
                matched_tids.add(best_tid)
                tr = self.tracks[best_tid]
                tr["obs"] += 1
                tr["missed"] = 0
                # Smooth position/radius for first few frames, then FREEZE permanently!
                if tr["obs"] <= self.freeze_obs:
                    a = 0.25
                    tr["x"] = (1.0 - a) * tr["x"] + a * dx_c
                    tr["y"] = (1.0 - a) * tr["y"] + a * dy_c
                    tr["ground_z"] = (1.0 - a) * tr["ground_z"] + a * float(det["ground_z"])
                    tr["radius"] = (1.0 - a) * tr["radius"] + a * float(det["radius"])
                if det.get("status") == "confirmed":
                    tr["status"] = "confirmed"

                # Monotonic coverage & done latch: never downgrade an already-done tree
                was_done = bool(tr.get("done", False))
                new_done = bool(det.get("done", False))
                tr["cov_2d_raw"] = max(float(tr.get("cov_2d_raw", 0.0)), float(det.get("cov_2d_raw", det["cov_joint"]))) if was_done else float(det.get("cov_2d_raw", det["cov_joint"]))
                tr["cov_reachable"] = max(float(tr.get("cov_reachable", 0.0)), float(det.get("cov_reachable", det["cov_joint"]))) if was_done else float(det.get("cov_reachable", det["cov_joint"]))
                tr["cov_joint"] = tr["cov_reachable"]
                tr["cov_fine"] = max(float(tr.get("cov_fine", 0.0)), float(det.get("cov_fine", 0.0))) if was_done else float(det.get("cov_fine", 0.0))
                for k in ("cov_uav1", "cov_uav2", "cov_uav3", "cov_best_single", "synergy_gain", "occluded_ratio", "max_gap_deg", "n_slices", "ring_pts", "bins", "sec_layers"):
                    if k in det:
                        tr[k] = det[k]
                if was_done or new_done:
                    tr["done"] = True
                    tr["missing_sectors"] = []
                    tr["missing_layers_by_sec"] = {}
                else:
                    tr["done"] = False
                    tr["missing_sectors"] = list(det.get("missing_sectors", []))
                    tr["missing_layers_by_sec"] = dict(det.get("missing_layers_by_sec", {}))
            else:
                # Reject side-branch ghost peaks within min_sep_new of ANY confirmed trunk!
                near_confirmed = any(
                    tr["obs"] >= self.confirm_obs and math.hypot(dx_c - tr["x"], dy_c - tr["y"]) < self.min_sep_new
                    for tr in self.tracks.values()
                )
                if near_confirmed:
                    continue
                tid = self.next_id
                self.next_id += 1
                rec = dict(det)
                rec["id"] = tid
                rec["obs"] = 1
                rec["missed"] = 0
                self.tracks[tid] = rec
                matched_tids.add(tid)

        # Retain multi-frame confirmed trees permanently; expire unconfirmed transient ghosts quickly
        to_del = []
        for tid, tr in self.tracks.items():
            if tid not in matched_tids:
                tr["missed"] = tr.get("missed", 0) + 1
                if tr["obs"] < self.confirm_obs and tr["missed"] >= 2:
                    to_del.append(tid)
        for tid in to_del:
            del self.tracks[tid]

        # Only export tracks that survived multi-frame confirmation (eliminates 1-2 frame branch ghosts!)
        out = [dict(self.tracks[tid]) for tid in sorted(self.tracks.keys()) if self.tracks[tid]["obs"] >= self.confirm_obs]
        return out


def _extract_occ_cells_1m(band_xyz, cell=0.5, min_pts=10, gnd_grid=None, gnd_fb=0.0, gnd_cell=2.0, agl_lo=1.15, agl_hi=2.15):
    """Build compact list of [ix, iy] flight-altitude obstacle cells for clearance-based planning.

    Filters to actual under-canopy flight height (AGL 0.95..2.35m) so overhanging high pine
    needles do not falsely block open corridors, while catching real trunks and low branches.
    """
    if band_xyz is None or len(band_xyz) == 0:
        return []
    pts = np.asarray(band_xyz, dtype=float)
    if gnd_grid:
        inv_g = 1.0 / float(gnd_cell)
        gx = np.floor(pts[:, 0] * inv_g).astype(np.int32)
        gy = np.floor(pts[:, 1] * inv_g).astype(np.int32)
        gz = np.fromiter((gnd_grid.get((int(a), int(b)), gnd_fb) for a, b in zip(gx, gy)), dtype=float, count=len(pts))
        agl = pts[:, 2] - gz
        pts = pts[(agl >= agl_lo) & (agl <= agl_hi)]
        if len(pts) == 0:
            return []
    ix = np.floor(pts[:, 0] / cell).astype(np.int32)
    iy = np.floor(pts[:, 1] / cell).astype(np.int32)
    keys = np.column_stack([ix, iy])
    uniq, cnts = np.unique(keys, axis=0, return_counts=True)
    occ = uniq[cnts >= min_pts]
    return occ.tolist()


def _make_xyzi_pc2(points_xyzi, world_frame, stamp, fields):
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Header

    n = points_xyzi.shape[0]
    pc = PointCloud2()
    pc.header = Header(stamp=stamp, frame_id=world_frame)
    pc.height = 1
    pc.width = n
    pc.fields = fields
    pc.is_bigendian = False
    pc.point_step = 16
    pc.row_step = 16 * n
    pc.is_dense = True
    pc.data = points_xyzi.astype("<f4").tobytes()
    return pc


def _build_tree_markers(trees, world_frame, summary=None, prev_ids=None):
    import math
    import rospy
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA, Header
    from visualization_msgs.msg import Marker, MarkerArray

    arr = MarkerArray()
    zero_stamp = rospy.Time(0)  # Never dropped by RViz TF timing on dense maps
    cur_ids = {int(tr["id"]) for tr in trees}

    # Delete ONLY stale IDs from previous cycle (avoids ROS1 RViz DELETEALL+ADD flicker/vanish bug!)
    if prev_ids:
        for old_id in sorted(prev_ids - cur_ids):
            for ns in ("tree_trunk", "tree_label", "tree_cov_ring"):
                dm = Marker()
                dm.header = Header(stamp=zero_stamp, frame_id=world_frame)
                dm.ns = ns
                dm.id = old_id
                dm.action = Marker.DELETE
                arr.markers.append(dm)

    for tr in trees:
        tid = int(tr["id"])
        cov = float(tr.get("cov_reachable", tr["cov_joint"]))
        cov_raw = float(tr.get("cov_2d_raw", cov))
        status = tr.get("status", "confirmed")
        if tr["done"]:
            col = ColorRGBA(0.10, 0.95, 0.25, 0.88)  # Bright Green: >=95% 2D complete
        elif status == "candidate":
            col = ColorRGBA(1.00, 0.88, 0.15, 0.82)  # Yellow: candidate needing flank visit
        elif cov >= 0.50:
            col = ColorRGBA(0.10, 0.80, 1.00, 0.85)  # Cyan: confirmed >=50%
        else:
            col = ColorRGBA(1.00, 0.25, 0.20, 0.85)  # Red: low coverage

        cyl = Marker()
        cyl.header = Header(stamp=zero_stamp, frame_id=world_frame)
        cyl.ns = "tree_trunk"
        cyl.id = tid
        cyl.type = Marker.CYLINDER
        cyl.action = Marker.ADD
        cyl.pose.position.x = tr["x"]
        cyl.pose.position.y = tr["y"]
        cyl.pose.position.z = tr["ground_z"] + 1.9
        cyl.pose.orientation.w = 1.0
        diam = max(tr["radius"] * 2.2, 0.48)
        cyl.scale.x = diam
        cyl.scale.y = diam
        cyl.scale.z = 3.0
        cyl.color = col
        arr.markers.append(cyl)

        # 12-sector coverage ring floating above trunk: Green=full(4/4), Yellow=partial, Red=missing(0/4)
        ring = Marker()
        ring.header = Header(stamp=zero_stamp, frame_id=world_frame)
        ring.ns = "tree_cov_ring"
        ring.id = tid
        ring.type = Marker.LINE_LIST
        ring.action = Marker.ADD
        ring.pose.orientation.w = 1.0
        ring.scale.x = 0.14
        sec_layers = tr.get("sec_layers", [0] * 12)
        n_sec = max(len(sec_layers), 12)
        r_ring = max(tr["radius"] + 0.60, 0.85)
        z_ring = tr["ground_z"] + 3.45
        for s in range(n_sec):
            a0 = -math.pi + s * (2.0 * math.pi / n_sec) + 0.04
            a1 = -math.pi + (s + 1) * (2.0 * math.pi / n_sec) - 0.04
            lv = int(sec_layers[s]) if s < len(sec_layers) else 0
            if lv >= 4:
                c_seg = ColorRGBA(0.10, 0.95, 0.25, 0.95)
            elif lv >= 1:
                c_seg = ColorRGBA(1.00, 0.82, 0.10, 0.92)
            else:
                c_seg = ColorRGBA(1.00, 0.18, 0.18, 0.92)
            ring.points.append(Point(tr["x"] + r_ring * math.cos(a0), tr["y"] + r_ring * math.sin(a0), z_ring))
            ring.points.append(Point(tr["x"] + r_ring * math.cos(a1), tr["y"] + r_ring * math.sin(a1), z_ring))
            ring.colors.append(c_seg)
            ring.colors.append(c_seg)
        arr.markers.append(ring)

        # High-visibility coverage % label floating clearly above trunk ring
        lbl = Marker()
        lbl.header = Header(stamp=zero_stamp, frame_id=world_frame)
        lbl.ns = "tree_label"
        lbl.id = tid
        lbl.type = Marker.TEXT_VIEW_FACING
        lbl.action = Marker.ADD
        lbl.pose.position.x = tr["x"]
        lbl.pose.position.y = tr["y"]
        lbl.pose.position.z = tr["ground_z"] + 4.45
        lbl.pose.orientation.w = 1.0
        lbl.scale.z = 1.15
        lbl.color = ColorRGBA(0.25, 1.0, 0.35, 1.0) if tr["done"] else ColorRGBA(1.0, 1.0, 1.0, 1.0)
        prefix = "T" if status == "confirmed" else "C"
        ok_tag = " OK" if tr["done"] else ""
        lbl.text = f"{prefix}{tid:02d} {cov_raw*100:.0f}%{ok_tag}"
        arr.markers.append(lbl)

    # Global coverage HUD banner floating high at forest center
    if summary:
        hud = Marker()
        hud.header = Header(stamp=zero_stamp, frame_id=world_frame)
        hud.ns = "tree_hud"
        hud.id = 0
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = 0.0
        hud.pose.position.y = 0.0
        hud.pose.position.z = float(summary.get("ground_z_median", 0.0)) + 13.0
        hud.pose.orientation.w = 1.0
        hud.scale.z = 2.0
        hud.color = ColorRGBA(0.95, 0.98, 1.0, 1.0)
        hud.text = (
            f"Trees: {summary.get('n_trees', 0)} (Conf:{summary.get('n_confirmed', 0)}) | "
            f"Done(>=95%): {summary.get('n_done', 0)} ({summary.get('done_rate', 0.0)*100:.1f}%) | "
            f"2D Cov: {summary.get('mean_cov_2d_raw', 0.0)*100:.1f}% "
            f"(Reach:{summary.get('mean_cov_joint', 0.0)*100:.1f}%)"
        )
        arr.markers.append(hud)

    return arr, cur_ids


def run_ros_node():
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from std_srvs.srv import Trigger, TriggerResponse
    from visualization_msgs.msg import MarkerArray

    rospy.init_node("swarm_global_mapper")
    voxel_size = float(rospy.get_param("~voxel_size", 0.20))
    pub_rate = float(rospy.get_param("~pub_rate", 0.5))
    world_frame = str(rospy.get_param("~world_frame", "world"))
    done_frac = float(rospy.get_param("~done_frac", 0.95))
    patch_min = int(rospy.get_param("~patch_min", 2))
    n_z = int(rospy.get_param("~n_z", 4))
    max_gap_deg = float(rospy.get_param("~max_gap_deg", 30.0))
    # Full PineForest v5 bounds in ROS world NWU (230 trees, ~130m x 115m + margin)
    roi_xmin = float(rospy.get_param("~roi_xmin", -115.0))
    roi_xmax = float(rospy.get_param("~roi_xmax", 115.0))
    roi_ymin = float(rospy.get_param("~roi_ymin", -115.0))
    roi_ymax = float(rospy.get_param("~roi_ymax", 115.0))
    roi_bounds = (roi_xmin, roi_xmax, roi_ymin, roi_ymax)
    ns_param = str(rospy.get_param("~uav_namespaces", "uav1,uav2,uav3"))
    namespaces = [s.strip() for s in ns_param.split(",") if s.strip()] or ["uav1"]
    world_cloud_topic = str(rospy.get_param("~world_cloud_topic", "")).strip()

    fmap = VoxelFusionMap(voxel_size=voxel_size, roi_bounds=roi_bounds, roi_pad=5.0, max_rel_z=5.5)
    pose_lock = threading.Lock()
    poses = {ns: None for ns in namespaces}
    occ_lock = threading.Lock()
    occluded_map = {}
    last_trees_lock = threading.Lock()
    last_trees = []
    last_summary = {}

    fields = [
        PointField("x", 0, PointField.FLOAT32, 1),
        PointField("y", 4, PointField.FLOAT32, 1),
        PointField("z", 8, PointField.FLOAT32, 1),
        PointField("intensity", 12, PointField.FLOAT32, 1),
    ]

    def make_odom_cb(ns):
        def cb(msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            with pose_lock:
                poses[ns] = (
                    (float(p.x), float(p.y), float(p.z)),
                    (float(q.x), float(q.y), float(q.z), float(q.w)),
                )
        return cb

    def make_lidar_cb(idx, ns):
        def cb(msg):
            with pose_lock:
                pose = poses[ns]
            if pose is None:
                return
            n_pts = msg.width * msg.height
            if n_pts <= 0 or not msg.data:
                return
            step_f = msg.point_step // 4
            arr = np.frombuffer(msg.data, dtype="<f4")
            if step_f < 3 or arr.size < n_pts * step_f:
                return
            pts = arr[: n_pts * step_f].reshape(n_pts, step_f)[:, :3]
            fmap.insert_scan(idx, pts, pose[0], pose[1])
        return cb

    def on_occluded(msg):
        try:
            raw = json.loads(msg.data)
            parsed = {}
            for k_str, pairs in raw.items():
                kx, ky = [int(x) for x in k_str.split(",")]
                parsed[(kx, ky)] = [(int(p[0]), int(p[1])) for p in pairs]
            with occ_lock:
                occluded_map.clear()
                occluded_map.update(parsed)
        except Exception:
            pass

    def make_world_cloud_cb(idx, ns):
        def cb(msg):
            with pose_lock:
                pose = poses[ns]
            n_pts = msg.width * msg.height
            if n_pts <= 0 or not msg.data:
                return
            step_f = msg.point_step // 4
            arr = np.frombuffer(msg.data, dtype="<f4")
            if step_f < 3 or arr.size < n_pts * step_f:
                return
            pts = arr[: n_pts * step_f].reshape(n_pts, step_f)[:, :3]
            fmap.insert_world_scan(idx, pts, sensor_pos_world=(pose[0] if pose is not None else None))
        return cb

    for idx, ns in enumerate(namespaces):
        rospy.Subscriber(f"/{ns}/odom", Odometry, make_odom_cb(ns), queue_size=5)
        if world_cloud_topic and len(namespaces) == 1:
            rospy.Subscriber(world_cloud_topic, PointCloud2, make_world_cloud_cb(idx, ns), queue_size=2)
            rospy.loginfo("swarm_global_mapper using deskewed SLAM world cloud: %s", world_cloud_topic)
        else:
            rospy.Subscriber(f"/{ns}/lidar", PointCloud2, make_lidar_cb(idx, ns), queue_size=1)
    rospy.Subscriber("/swarm/occluded_patches", String, on_occluded, queue_size=2)

    map_pub = rospy.Publisher("/swarm/global_map", PointCloud2, queue_size=2)
    trunk_pub = rospy.Publisher("/swarm/trunk_cloud", PointCloud2, queue_size=2)
    tree_marker_pub = rospy.Publisher("/swarm/tree_markers", MarkerArray, queue_size=2)
    trees_json_pub = rospy.Publisher("/swarm/trees_json", String, queue_size=2)

    def handle_save(_req):
        out_dir = os.path.expanduser("~/swarm_ws/output")
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        pcd_path = os.path.join(out_dir, f"global_map_{ts}.pcd")
        csv_path = os.path.join(out_dir, f"trees_coverage_{ts}.csv")
        try:
            n_pts, stats = fmap.save_pcd(pcd_path)
            centers, masks, _counts, _ = fmap.export_xyz_masks()
            with occ_lock:
                occ_snap = dict(occluded_map)
            trees, _band, summ = detect_trunks_and_coverage(
                centers,
                uav_masks=masks,
                n_z=n_z,
                patch_min=patch_min,
                done_frac=done_frac,
                max_gap_deg_lim=max_gap_deg,
                roi_bounds=roi_bounds,
                occluded_map=occ_snap,
            )
            export_trees_csv(csv_path, trees)
            msg = (
                f"Saved {n_pts} voxels (overlap={stats['overlap_ratio']*100:.1f}%) -> {pcd_path} | "
                f"trees={summ['n_trees']} done={summ['n_done']} "
                f"mean_joint={summ['mean_cov_joint']*100:.1f}% "
                f"(best_single={summ['mean_cov_best_single']*100:.1f}%, "
                f"synergy=+{summ['mean_synergy_gain']*100:.1f}%) -> {csv_path}"
            )
            rospy.loginfo("%s", msg)
            return TriggerResponse(success=True, message=msg)
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    rospy.Service("/swarm/save_map", Trigger, handle_save)
    rospy.loginfo(
        "swarm_global_mapper (M2) ready: voxel=%.2fm rate=%.1fHz ROI=[%.0f..%.0f, %.0f..%.0f]",
        voxel_size,
        pub_rate,
        roi_xmin,
        roi_xmax,
        roi_ymin,
        roi_ymax,
    )

    rate = rospy.Rate(max(pub_rate, 0.3))
    last_log = 0.0
    prev_marker_ids = set()
    registry = PersistentTreeRegistry(match_radius=1.8, min_sep_new=2.1, confirm_obs=3, freeze_obs=5, done_frac=done_frac)
    while not rospy.is_shutdown():
        centers, masks, counts, stats = fmap.export_xyz_masks()
        n = centers.shape[0]
        if n > 0:
            stamp = rospy.Time.now()
            # Skip serializing 40MB+ global_map when no RViz/subscriber is listening (5x faster loop!)
            if map_pub.get_num_connections() > 0:
                xyzi = np.empty((n, 4), dtype="<f4")
                xyzi[:, :3] = centers
                xyzi[:, 3] = counts
                map_pub.publish(_make_xyzi_pc2(xyzi, world_frame, stamp, fields))

            with occ_lock:
                occ_snap = dict(occluded_map)
            trees, band_xyz, summ, gnd_info = detect_trunks_and_coverage(
                centers,
                uav_masks=masks,
                n_z=n_z,
                patch_min=patch_min,
                done_frac=done_frac,
                max_gap_deg_lim=max_gap_deg,
                roi_bounds=roi_bounds,
                occluded_map=occ_snap,
                return_ground=True,
            )
            # Stabilize tree IDs & freeze confirmed tree coordinates so markers & A* never jump or flicker!
            trees = registry.update(trees)
            if trees:
                n_trees_r = len(trees)
                n_conf_r = sum(1 for tr in trees if tr.get("status") == "confirmed")
                n_done_r = sum(1 for tr in trees if tr["done"])
                summ["n_trees"] = n_trees_r
                summ["n_confirmed"] = n_conf_r
                summ["n_candidates"] = n_trees_r - n_conf_r
                summ["n_done"] = n_done_r
                summ["done_rate"] = float(n_done_r) / float(n_trees_r)
                summ["mean_cov_2d_raw"] = float(np.mean([tr.get("cov_2d_raw", tr["cov_joint"]) for tr in trees]))
                summ["mean_cov_joint"] = float(np.mean([tr["cov_joint"] for tr in trees]))
                summ["mean_cov_fine"] = float(np.mean([tr.get("cov_fine", 0.0) for tr in trees]))
                summ["mean_cov_best_single"] = float(np.mean([tr.get("cov_best_single", tr["cov_joint"]) for tr in trees]))

            with last_trees_lock:
                last_trees[:] = trees
                last_summary.clear()
                last_summary.update(summ)

            if len(band_xyz) > 0:
                band_xyzi = np.empty((len(band_xyz), 4), dtype="<f4")
                band_xyzi[:, :3] = band_xyz
                band_xyzi[:, 3] = band_xyz[:, 2]  # intensity = height for clean trunk shading
                trunk_pub.publish(_make_xyzi_pc2(band_xyzi, world_frame, stamp, fields))

            m_arr, prev_marker_ids = _build_tree_markers(trees, world_frame, summary=summ, prev_ids=prev_marker_ids)
            tree_marker_pub.publish(m_arr)
            # Publish compact fused ground terrain grid alongside trees so inspector stays strictly under canopy
            gnd_cells = [[gx, gy, round(float(gz), 2)] for (gx, gy), gz in gnd_info["grid"].items()]
            gnd_payload = {
                "cell_size": gnd_info["cell_size"],
                "fallback_z": round(float(gnd_info["fallback_z"]), 2),
                "cells": gnd_cells,
            }
            occ_res = 0.5
            occ_cells = _extract_occ_cells_1m(
                band_xyz,
                cell=occ_res,
                min_pts=7,
                gnd_grid=gnd_info["grid"],
                gnd_fb=gnd_info["fallback_z"],
                gnd_cell=gnd_info["cell_size"],
            )
            trees_json_pub.publish(
                String(
                    json.dumps(
                        {
                            "trees": trees,
                            "summary": summ,
                            "ground_map": gnd_payload,
                            "occ_cells_1m": occ_cells,
                            "occ_res": occ_res,
                        },
                        ensure_ascii=False,
                    )
                )
            )

            now = time.monotonic()
            if now - last_log >= 3.0:
                last_log = now
                rospy.loginfo(
                    "[M2 forest] voxels=%d (overlap=%.1f%%) | trees=%d done=%d (%.0f%%) | "
                    "cov_joint=%.1f%% vs best_single=%.1f%% (synergy=+%.1f%%)",
                    stats["total"],
                    stats["overlap_ratio"] * 100.0,
                    summ["n_trees"],
                    summ["n_done"],
                    summ["done_rate"] * 100.0,
                    summ["mean_cov_joint"] * 100.0,
                    summ["mean_cov_best_single"] * 100.0,
                    summ["mean_synergy_gain"] * 100.0,
                )
        rate.sleep()


if __name__ == "__main__":
    run_ros_node()
