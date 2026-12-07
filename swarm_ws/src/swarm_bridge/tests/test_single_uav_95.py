#!/usr/bin/env python3
"""Offline Synthetic Calibration & Realistic Ray-Cast Single-UAV >=95% Verification.

Validates all three layers (KB_forest.md):
  1. Sensor Extrinsic: MID-360S forward tilt Pitch=-22.5 deg leveling into base_link FLU.
  2. Metric Calibration (Pitfall #41): Full / half-height / 1-side / solid-bush / slanted-branch / occluded.
  3. Realistic Single-UAV A/B Ray-Cast Forest Sim (real PineForest v5 tree positions + shrub distractors):
     - Baseline: Level MID-360S (Pitch=0 deg, FOV -7..+52 deg, fixed yaw)
     - Upgraded: Actual X8 MID-360S (Pitch=-22.5 deg -> Front -29.5..+29.5 deg) + Active Yaw + 2D 95% Planner
"""
import csv
import math
import os
import sys
import time
import numpy as np

SCRIPT_DIR = os.path.realpath(os.path.join(os.path.dirname(__file__), "..", "scripts"))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from airsim_rpc import airsim_rpy_deg_to_rot_ned, transform_sensor_ned_to_body_flu
from px4_offboard_adapter import enu_to_nwu_quat, enu_to_nwu_vec, nwu_to_enu_vec
from sim_realism import BatteryModel, RealisticLidarDegrader, SoftCollisionEnvelope, WindAndActuatorModel
from slam_odom_bridge import SlamDriftAuditor, SyntheticSlamDriftModel
from swarm_forest_core import detect_trunks_and_coverage
from swarm_global_mapper import PersistentTreeRegistry, VoxelFusionMap, _extract_occ_cells_1m
from swarm_inspection_planner import MultiUavTreeInspectionPlanner, _tree_key
from swarm_safety_core import LocalObstacleMemory, compute_independent_safe_cmd


def test_mid360s_extrinsic_leveling():
    """Verify Pitch=-22.5 deg SensorLocalFrame -> base_link FLU leveling is exact (<1e-5m)."""
    pos_ned = (0.094, 0.0, -0.064)
    rpy_ned_deg = (0.0, -22.5, 0.0)
    R = np.asarray(airsim_rpy_deg_to_rot_ned(*rpy_ned_deg), dtype=float)  # R_body_from_sensor
    t = np.asarray(pos_ned, dtype=float)

    # Create ground points in body FRD at z_frd = +2.0m (i.e. 2m below drone => z_flu = -2.0m)
    rng = np.random.default_rng(42)
    pts_body_frd = np.column_stack([rng.uniform(-8, 8, 200), rng.uniform(-8, 8, 200), np.full(200, 2.0)])
    # Inverse transform to get what AirSim SensorLocalFrame reports
    pts_sensor_ned = (pts_body_frd - t) @ R
    leveled_flu = transform_sensor_ned_to_body_flu(pts_sensor_ned, pos_ned=pos_ned, rpy_ned_deg=rpy_ned_deg)

    err_x = np.max(np.abs(leveled_flu[:, 0] - pts_body_frd[:, 0]))
    err_y = np.max(np.abs(leveled_flu[:, 1] + pts_body_frd[:, 1]))
    err_z = np.max(np.abs(leveled_flu[:, 2] + pts_body_frd[:, 2]))
    assert max(err_x, err_y, err_z) < 1e-5, f"Extrinsic leveling error: {(err_x, err_y, err_z)}"
    print(f"[PASS] MID-360S Pitch=-22.5deg leveling exact (max_err={max(err_x, err_y, err_z):.2e}m)")


def test_2d_95_synthetic_calibration():
    """Hand-calculated synthetic calibration (KB_forest.md pitfall #41)."""
    pts = []
    # Ground plane z=0
    gx, gy = np.meshgrid(np.linspace(-2, 24, 52), np.linspace(-8, 8, 32))
    for x, y in zip(gx.ravel(), gy.ravel()):
        pts.append((x, y, 0.0))

    # 1. Tree Full at (4, 0), r=0.25, AGL 0.8..3.2m, 360 deg -> 100% done
    for z in np.linspace(0.85, 3.15, 24):
        for ang in np.linspace(-math.pi + 0.05, math.pi - 0.05, 36):
            pts.append((4.0 + 0.25 * math.cos(ang), 0.0 + 0.25 * math.sin(ang), z))

    # 2. Tree Half-Height at (9, 0), r=0.25, ONLY upper half AGL 2.05..3.15m, 360 deg
    #    Old 1D metric falsely reported 100% done! New 2D metric MUST report ~50% and done=False!
    for z in np.linspace(2.05, 3.15, 16):
        for ang in np.linspace(-math.pi + 0.05, math.pi - 0.05, 36):
            pts.append((9.0 + 0.25 * math.cos(ang), 0.0 + 0.25 * math.sin(ang), z))

    # 3. Tree 1-Sided Partial Arc at (14, 0), r=0.25, ONLY 60 deg arc -> candidate, done=False
    for z in np.linspace(0.85, 3.15, 24):
        for ang in np.linspace(-0.5, 0.5, 10):
            pts.append((14.0 + 0.25 * math.cos(ang), 0.0 + 0.25 * math.sin(ang), z))

    # 4. Solid Volumetric Bush at (4, 5), r=0.55 filled sphere/cylinder -> MUST BE REJECTED
    rng = np.random.default_rng(7)
    for _ in range(900):
        u = rng.uniform(-0.55, 0.55, 3)
        if np.linalg.norm(u) <= 0.55:
            pts.append((4.0 + u[0], 5.0 + u[1], 1.6 + u[2] * 1.4))

    # 5. Slanted Branch (45 deg tilt) at (10, 5) -> MUST BE REJECTED
    for t in np.linspace(0.0, 2.2, 30):
        for ang in np.linspace(0, 2 * math.pi, 12):
            pts.append((10.0 + t * 0.72 + 0.12 * math.cos(ang), 5.0 + 0.12 * math.sin(ang), 0.85 + t * 0.72))

    # 6. Occluded Denominator Test Tree at (19, 0): 8 of 12 sectors covered (32/48 patches)
    for z in np.linspace(0.85, 3.15, 24):
        for ang in np.linspace(-math.pi + 0.05, math.pi / 3.0 - 0.05, 24):
            pts.append((19.0 + 0.25 * math.cos(ang), 0.0 + 0.25 * math.sin(ang), z))

    pts_arr = np.asarray(pts, dtype=float)
    # Mark the 4 missing sectors (8,9,10,11) of tree (19,0) as physically occluded
    occ_key = (int(round(19.0 / 0.6)), int(round(0.0 / 0.6)))
    occ_map = {occ_key: [(s, zl) for s in (8, 9, 10, 11) for zl in range(4)]}

    trees, _band, summ = detect_trunks_and_coverage(pts_arr, done_frac=0.95, occluded_map=occ_map)
    by_x = {round(t["x"]): t for t in trees}
    assert len(trees) == 4, f"Expected 4 trees (bush & slanted branch rejected), got {len(trees)}: {[(round(t['x'],1),round(t['y'],1),t['status']) for t in trees]}"

    # Check Tree 1: Full
    t1 = by_x[4]
    assert t1["status"] == "confirmed" and abs(t1["cov_2d_raw"] - 1.0) < 1e-6 and t1["done"] is True
    # Check Tree 2: Half-height (MUST NOT be done!)
    t2 = by_x[9]
    assert 0.45 <= t2["cov_2d_raw"] <= 0.55 and t2["done"] is False, f"Half-height failed: {t2}"
    # Check Tree 3: 1-sided partial arc (MUST be candidate & NOT done!)
    t3 = by_x[14]
    assert t3["status"] == "candidate" and t3["done"] is False, f"1-sided arc failed: {t3}"
    # Check Tree 6: Occluded reachable denominator == 1.0 while raw == 8/12 (66.7%)
    t6 = by_x[19]
    assert abs(t6["cov_reachable"] - 1.0) < 1e-6, f"Reachable cov expected 1.0, got {t6['cov_reachable']}"
    assert 0.62 <= t6["cov_2d_raw"] <= 0.70, f"Raw cov expected ~0.667, got {t6['cov_2d_raw']}"

    print(
        f"[PASS] Synthetic 2D 95% calibration OK: full={t1['cov_2d_raw']*100:.0f}%(done) | "
        f"half_h={t2['cov_2d_raw']*100:.0f}%(not_done) | 1side={t3['status']} | "
        f"occluded: raw={t6['cov_2d_raw']*100:.1f}% reach={t6['cov_reachable']*100:.1f}% | "
        f"bush&branch=0 FP"
    )


def _load_pineforest_roi_trees(bounds=(-18.0, 18.0, -14.0, 18.0)):
    """Load real PineForest v5 tree positions (converted to ROS world NWU) or fallback layout."""
    candidates = [
        "/mnt/c/Users/liyan/Desktop/1225松树林/ue_assets_v5/trees_v5.csv",
        r"C:\Users\liyan\Desktop\1225松树林\ue_assets_v5\trees_v5.csv",
    ]
    csv_p = next((p for p in candidates if os.path.exists(p)), None)
    pad_x, pad_y = 13.76, 42.62
    xmin, xmax, ymin, ymax = bounds
    trees = []
    if csv_p is not None:
        with open(csv_p, "r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                # Convert LAS XY to AirSim/ROS NWU relative to pad
                wx = float(row["x"]) - pad_x
                wy = -(float(row["y"]) - pad_y)
                h = float(row["height"])
                if xmin + 2.5 <= wx <= xmax - 2.5 and ymin + 2.5 <= wy <= ymax - 2.5:
                    # Keep minimum realistic trunk spacing >= 2.2m to avoid fused double trunks
                    if any(math.hypot(wx - t[0], wy - t[1]) < 2.2 for t in trees):
                        continue
                    r = float(np.clip(0.0155 * h, 0.14, 0.34))
                    trees.append((wx, wy, r))
    if len(trees) < 10:
        rng = np.random.default_rng(123)
        for _ in range(200):
            wx = float(rng.uniform(xmin + 3.0, xmax - 3.0))
            wy = float(rng.uniform(ymin + 3.0, ymax - 3.0))
            if all(math.hypot(wx - t[0], wy - t[1]) >= 3.2 for t in trees):
                trees.append((wx, wy, float(rng.uniform(0.16, 0.30))))
            if len(trees) >= 18:
                break
    return trees[:18]


def _sim_lidar_scan(pos, yaw, pitch_deg, trees_gt, shrubs_gt, max_range=22.0, n_az=180, n_el=36):
    """Fast vectorized analytical ray-cylinder + ray-sphere + ray-ground first-return LiDAR."""
    az = np.linspace(-math.pi, math.pi, n_az, endpoint=False)
    el = np.radians(np.linspace(-7.0, 52.0, n_el))
    AZ, EL = np.meshgrid(az, el)
    # Sensor-frame unit rays (FLU: x=fwd, y=left, z=up)
    ce = np.cos(EL).ravel()
    sx = ce * np.cos(AZ).ravel()
    sy = ce * np.sin(AZ).ravel()
    sz = np.sin(EL).ravel()

    # Apply sensor forward pitch (pitch_deg < 0 tilts sensor nose DOWN => +pitch_flu around +Y_left)
    p_flu = math.radians(-pitch_deg)
    cp, sp = math.cos(p_flu), math.sin(p_flu)
    bx = cp * sx + sp * sz
    by = sy
    bz = -sp * sx + cp * sz

    # Rotate by vehicle yaw into world NWU
    cy, syaw = math.cos(yaw), math.sin(yaw)
    dx = cy * bx - syaw * by
    dy = syaw * bx + cy * by
    dz = bz

    n_rays = dx.size
    t_best = np.full(n_rays, max_range + 1.0, dtype=float)
    ux, uy, uz = float(pos[0]), float(pos[1]), float(pos[2])

    # Ground plane z = 0
    g_mask = dz < -1e-4
    t_g = -uz / np.where(g_mask, dz, -1.0)
    valid_g = g_mask & (t_g >= 0.5) & (t_g < t_best)
    t_best = np.where(valid_g, t_g, t_best)

    # Trunk cylinders (z in [0, 5.0])
    a_xy = dx * dx + dy * dy
    a_safe = np.where(a_xy > 1e-8, a_xy, 1.0)
    for tx, ty, tr in trees_gt:
        if math.hypot(tx - ux, ty - uy) > max_range + tr:
            continue
        ox, oy = ux - tx, uy - ty
        b_xy = ox * dx + oy * dy
        c_xy = ox * ox + oy * oy - tr * tr
        disc = b_xy * b_xy - a_xy * c_xy
        hit = (a_xy > 1e-8) & (disc >= 0.0)
        if not np.any(hit):
            continue
        sd = np.sqrt(np.maximum(disc, 0.0))
        t0 = (-b_xy - sd) / a_safe
        z0 = uz + t0 * dz
        valid = hit & (t0 >= 0.4) & (t0 < t_best) & (z0 >= 0.0) & (z0 <= 5.0)
        t_best = np.where(valid, t0, t_best)

    # Shrub spheres (distractors)
    for sx_c, sy_c, sz_c, sr in shrubs_gt:
        if math.hypot(sx_c - ux, sy_c - uy) > max_range + sr:
            continue
        ox, oy, oz = ux - sx_c, uy - sy_c, uz - sz_c
        b = ox * dx + oy * dy + oz * dz
        c = ox * ox + oy * oy + oz * oz - sr * sr
        disc = b * b - c
        hit = disc >= 0.0
        if not np.any(hit):
            continue
        t0 = -b - np.sqrt(np.maximum(disc, 0.0))
        valid = hit & (t0 >= 0.4) & (t0 < t_best)
        t_best = np.where(valid, t0, t_best)

    m = t_best <= max_range
    if not np.any(m):
        return np.zeros((0, 3), dtype=np.float32)
    return np.column_stack([ux + t_best[m] * dx[m], uy + t_best[m] * dy[m], uz + t_best[m] * dz[m]]).astype(np.float32)


def run_single_uav_sim(pitch_deg, active_yaw, trees_gt, shrubs_gt, bounds, max_steps=160):
    """Run closed-loop single-UAV EXPLORE -> SCAN simulation with 0.10m voxel map."""
    voxel_sz = 0.10
    inv_v = 1.0 / voxel_sz
    voxels = set()

    def add_scan(p, yaw):
        pts = _sim_lidar_scan(p, yaw, pitch_deg, trees_gt, shrubs_gt)
        if len(pts) == 0:
            return
        idx = np.floor(pts * inv_v).astype(np.int32)
        uniq = np.unique(idx, axis=0)
        for row in uniq.tolist():
            voxels.add((row[0], row[1], row[2]))

    def vox_array():
        arr = np.array(list(voxels), dtype=np.float32)
        return (arr + 0.5) * voxel_sz

    planner = MultiUavTreeInspectionPlanner(
        n_uavs=1,
        bounds=bounds,
        cell_size=2.0,
        vis_radius=12.0,
        view_standoff=2.5,
        gain_close=2.5,
        cost_switch=5.0,
        max_tries=2,
        done_frac=0.95,
    )

    pos = np.array([0.0, 0.0, 2.0], dtype=float)
    yaw = 0.0
    # Initial 360-deg hover sweep
    for k in range(4):
        add_scan(pos, k * math.pi / 2.0 if active_yaw else 0.0)

    phase = "EXPLORE"
    path_len = 0.0
    trees = []
    summ = {}

    for step in range(max_steps):
        pts = vox_array()
        trees, _band, summ = detect_trunks_and_coverage(
            pts, done_frac=0.95, roi_bounds=bounds, occluded_map=planner.export_occluded_map()
        )
        planner.update_exploration(pos.reshape(1, 3), trees)

        if phase == "EXPLORE":
            planner.assign_explore_frontiers(pos.reshape(1, 3), trees)
            if planner.assignments[0] is None or planner.explored_fraction() >= 0.88 or step >= 35:
                planner.assignments[0] = None
                phase = "SCAN"

        if phase == "SCAN":
            planner.assign_tree_scan_targets(pos.reshape(1, 3), trees)
            if planner.assignments[0] is None:
                break

        a = planner.assignments[0]
        if a is None:
            break
        gx, gy = float(a["x"]), float(a["y"])
        gz = float(a.get("target_agl", 2.0)) if a["kind"] == "SCAN" else 2.0
        goal = np.array([gx, gy, gz], dtype=float)
        diff = goal - pos
        dist = float(np.linalg.norm(diff))
        n_sub = max(1, int(math.ceil(dist / 1.5)))
        for s in range(1, n_sub + 1):
            p_sub = pos + diff * (float(s) / float(n_sub))
            if active_yaw:
                if a["kind"] == "SCAN":
                    tx, ty = a["tree_xy"]
                    yaw = math.atan2(ty - p_sub[1], tx - p_sub[0])
                elif dist > 0.2:
                    yaw = math.atan2(diff[1], diff[0])
            add_scan(p_sub, yaw)
        path_len += dist
        pos = goal

        if a["kind"] == "EXPLORE":
            planner.mark_assignment_done(0)
        else:
            # Dwell scan facing trunk + check progress
            if active_yaw:
                tx, ty = a["tree_xy"]
                yaw = math.atan2(ty - pos[1], tx - pos[0])
            add_scan(pos, yaw)
            pts_after = vox_array()
            trees_after, _, _ = detect_trunks_and_coverage(
                pts_after, done_frac=0.95, roi_bounds=bounds, occluded_map=planner.export_occluded_map()
            )
            tmap = {_tree_key(t): t for t in trees_after}
            tr_a = tmap.get(a["tree_key"])
            if tr_a is None or tr_a["done"] or (a["sector"] not in tr_a["missing_sectors"]):
                planner.mark_assignment_done(0)
            else:
                planner.mark_assignment_failed(0)

    pts_final = vox_array()
    trees, _band, summ = detect_trunks_and_coverage(
        pts_final, done_frac=0.95, roi_bounds=bounds, occluded_map=planner.export_occluded_map()
    )
    # Independent GT matching audit (check precision & recall against frozen GT!)
    matched_gt = set()
    fp = 0
    for tr in trees:
        dists = [math.hypot(tr["x"] - gx, tr["y"] - gy) for gx, gy, _ in trees_gt]
        j = int(np.argmin(dists))
        if dists[j] <= 0.65:
            matched_gt.add(j)
        else:
            fp += 1
    return {
        "n_gt": len(trees_gt),
        "n_det": len(trees),
        "tp": len(matched_gt),
        "fp": fp,
        "n_done": summ["n_done"],
        "done_rate": summ["done_rate"],
        "mean_cov_reach": summ["mean_cov_joint"],
        "mean_cov_raw": summ["mean_cov_2d_raw"],
        "mean_cov_fine": summ["mean_cov_fine"],
        "path_m": path_len,
        "voxels": len(voxels),
    }


def test_single_uav_ab_forest_sim():
    bounds = (-18.0, 18.0, -14.0, 18.0)
    trees_gt = _load_pineforest_roi_trees(bounds)
    # Place 6 solid shrub distractors away from real trees
    shrubs_gt = []
    rng = np.random.default_rng(99)
    for _ in range(100):
        sx = float(rng.uniform(-14.0, 14.0))
        sy = float(rng.uniform(-10.0, 14.0))
        if all(math.hypot(sx - tx, sy - ty) >= 2.5 for tx, ty, _ in trees_gt):
            shrubs_gt.append((sx, sy, 0.55, 0.55))
        if len(shrubs_gt) >= 6:
            break

    t0 = time.monotonic()
    res_base = run_single_uav_sim(pitch_deg=0.0, active_yaw=False, trees_gt=trees_gt, shrubs_gt=shrubs_gt, bounds=bounds)
    res_tilt = run_single_uav_sim(pitch_deg=-22.5, active_yaw=True, trees_gt=trees_gt, shrubs_gt=shrubs_gt, bounds=bounds)
    dt = time.monotonic() - t0

    print(
        f"[A/B BASELINE  Pitch=0.0  fixed-yaw] GT={res_base['n_gt']} TP={res_base['tp']} FP={res_base['fp']} | "
        f"cov_raw={res_base['mean_cov_raw']*100:.1f}% cov_reach={res_base['mean_cov_reach']*100:.1f}% "
        f"fine={res_base['mean_cov_fine']*100:.1f}% done={res_base['n_done']}/{res_base['n_det']} "
        f"({res_base['done_rate']*100:.1f}%) path={res_base['path_m']:.0f}m"
    )
    print(
        f"[A/B UPGRADED  Pitch=-22.5 active-yaw] GT={res_tilt['n_gt']} TP={res_tilt['tp']} FP={res_tilt['fp']} | "
        f"cov_raw={res_tilt['mean_cov_raw']*100:.1f}% cov_reach={res_tilt['mean_cov_reach']*100:.1f}% "
        f"fine={res_tilt['mean_cov_fine']*100:.1f}% done={res_tilt['n_done']}/{res_tilt['n_det']} "
        f"({res_tilt['done_rate']*100:.1f}%) path={res_tilt['path_m']:.0f}m ({dt:.1f}s)"
    )

    assert res_tilt["fp"] == 0, f"Shrub/false-positive leaked: FP={res_tilt['fp']}"
    assert res_tilt["mean_cov_raw"] >= 0.95, f"Expected raw 2D cov >= 95%, got {res_tilt['mean_cov_raw']*100:.1f}%"
    assert res_tilt["done_rate"] >= 0.90, f"Expected >=90% trees done, got {res_tilt['done_rate']*100:.1f}%"
    assert res_tilt["mean_cov_raw"] >= res_base["mean_cov_raw"], (
        f"Tilted+yaw should beat or match level baseline: {res_tilt['mean_cov_raw']:.3f} vs {res_base['mean_cov_raw']:.3f}"
    )
    print("[PASS] Single-UAV tilted MID-360S (-22.5deg) + active yaw achieves >=95% true 2D (theta,z) coverage!")


def test_rear_blind_zone_memory_canopy_and_occluded_guard():
    """Regression test for live collision root causes: rear blind-zone memory, canopy push-down, escape, occluded guard."""
    # 1. Rear blind-zone memory: drone sees trunk ahead at (+1.0, 0, 0), then turns around 180 deg
    #    so trunk is now directly behind at (-1.0, 0, 0) in tilted MID-360S blind zone (current scan empty!).
    mem = LocalObstacleMemory(voxel_size=0.20, ttl_sec=8.0, keep_radius=6.5)
    pos = np.array([0.0, 0.0, 2.0])
    q_fwd = (0.0, 0.0, 0.0, 1.0)
    trunk_pts_world_x = np.array([[1.0, y, z] for y in (-0.2, 0.0, 0.2) for z in (-0.4, 0.0, 0.4)], dtype=float)
    mem.update(trunk_pts_world_x, pos, q_fwd, now_sec=1.0)

    # Drone turns 180 deg (yaw=pi) and tries to reverse toward (+2, 0, 2) through the trunk with EMPTY live scan!
    q_rev = (0.0, 0.0, 1.0, 0.0)  # yaw=pi
    mem_local = mem.get_local_points(pos, q_rev, max_dist=3.0)
    cmd, info = compute_independent_safe_cmd(
        positions=pos.reshape(1, 3),
        velocities=np.zeros((1, 3)),
        quats=[q_rev],
        lidar_list=[mem_local],
        goals=np.array([[3.0, 0.0, 2.0]]),
        r_obs_safe=1.05,
        r_obs_influence=2.40,
        r_lidar_min=0.22,
    )
    assert info["obs_dists"][0] < 1.25, f"Memory failed to recall rear trunk: d={info['obs_dists'][0]}"
    assert cmd[0, 0] <= 0.05, f"CBF allowed backing into rear blind-zone trunk! cmd={cmd[0]}"

    # 2. Overhead pine branch push-down: low branch +0.55m above drone while goal is +1.0m higher
    branch_pts = np.array([[0.1, 0.0, 0.55], [-0.1, 0.1, 0.60], [0.0, -0.1, 0.58]], dtype=float)
    cmd_c, _ = compute_independent_safe_cmd(
        positions=pos.reshape(1, 3),
        velocities=np.zeros((1, 3)),
        quats=[q_fwd],
        lidar_list=[branch_pts],
        goals=np.array([[0.0, 0.0, 3.0]]),
        r_obs_safe=1.05,
        z_min=[1.15],
        z_max=[2.65],
        r_lidar_min=0.22,
    )
    assert cmd_c[0, 2] < -0.2, f"Overhead canopy ceiling failed to push drone down: vz={cmd_c[0, 2]:.2f}"

    # 3. Pocket escape direction: surrounded on +X, -X, -Y -> MUST pick +Y corridor!
    mem_esc = LocalObstacleMemory(voxel_size=0.20, ttl_sec=8.0, keep_radius=6.5)
    box_pts = []
    for t in np.linspace(-1.2, 1.2, 13):
        box_pts.append([0.8, t, 0.0])
        box_pts.append([-0.8, t, 0.0])
        box_pts.append([t, -0.8, 0.0])
    mem_esc.update(np.array(box_pts), pos, q_fwd, now_sec=1.0)
    esc = mem_esc.best_escape_direction(pos)
    assert esc[1] > 0.75, f"Expected +Y open escape corridor, got {esc}"

    # 4. Occluded guard: transit failure (mark_occluded=False) MUST NOT mark occluded_patches
    pl = MultiUavTreeInspectionPlanner(n_uavs=1, max_tries=2)
    pl.assignments[0] = {"kind": "SCAN", "tree_key": (1, 2), "sector": 3, "missing_layers": [0, 1, 2, 3]}
    pl.mark_assignment_failed(0, mark_occluded=False)
    pl.assignments[0] = {"kind": "SCAN", "tree_key": (1, 2), "sector": 3, "missing_layers": [0, 1, 2, 3]}
    pl.mark_assignment_failed(0, mark_occluded=False)
    assert not pl.export_occluded_map(), f"Transit timeout polluted occluded_map: {pl.export_occluded_map()}"

    # 5. A* U-shaped tree-pocket RTH navigation: drone at (0, -10) returning to (0, 0) blocked by U-wall at y=-5
    u_trees = [
        {"x": -3.0, "y": -5.0, "radius": 0.4},
        {"x": -1.0, "y": -5.0, "radius": 0.4},
        {"x": 1.0, "y": -5.0, "radius": 0.4},
        {"x": 3.0, "y": -5.0, "radius": 0.4},
        {"x": -3.0, "y": -7.0, "radius": 0.4},
        {"x": 3.0, "y": -7.0, "radius": 0.4},
    ]
    pl_a = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-15, 15, -15, 15))
    cur = np.array([0.0, -9.0], dtype=float)
    for _ in range(30):
        wx, wy = pl_a.plan_astar_lookahead(cur, (0.0, 0.0), u_trees, lookahead=3.0)
        step = np.array([wx - cur[0], wy - cur[1]])
        nrm = float(np.linalg.norm(step))
        if nrm < 0.8:
            cur = np.array([wx, wy])
            break
        cur = cur + step / nrm * min(nrm, 1.0)
        for ut in u_trees:
            assert math.hypot(cur[0] - ut["x"], cur[1] - ut["y"]) > 0.85, f"A* clipped U-pocket tree: {cur} vs {ut}"
    assert math.hypot(cur[0], cur[1]) < 1.5, f"A* failed to escape U-pocket and reach home: final={cur}"
    print("[PASS] Anti-collision + A* U-pocket RTH regression OK!")


def test_persistent_tree_registry_occ_astar_and_cbf_escape():
    """Regression test for tree-position stability, LiDAR-occupancy A*, and CBF-safe escape."""
    # 1. PersistentTreeRegistry: permanent IDs, frozen coords after 5 obs, monotonic done latch, no drop on miss
    reg = PersistentTreeRegistry(match_radius=1.5, freeze_obs=5, done_frac=0.95)
    base_tree = {
        "x": 5.0, "y": -3.0, "ground_z": 0.2, "radius": 0.28, "status": "confirmed",
        "cov_joint": 0.60, "cov_2d_raw": 0.60, "cov_reachable": 0.60, "cov_fine": 0.55,
        "done": False, "missing_sectors": [1, 2], "missing_layers_by_sec": {"1": [0, 1], "2": [0, 1]},
    }
    for k in range(5):
        det = dict(base_tree)
        det["x"] += 0.05 * ((-1) ** k)
        det["y"] += 0.04 * ((-1) ** (k + 1))
        out = reg.update([det])
    assert len(out) == 1 and out[0]["id"] == 1
    frozen_xy = (out[0]["x"], out[0]["y"], out[0]["radius"])

    # Subsequent noisy +/-0.35m jitter MUST NOT move frozen coordinates; done=True latches monotonically
    det_noisy = dict(base_tree, x=5.35, y=-2.65, radius=0.45, cov_joint=0.98, cov_2d_raw=0.98, cov_reachable=0.98, done=True, missing_sectors=[])
    out = reg.update([det_noisy])
    assert (out[0]["x"], out[0]["y"], out[0]["radius"]) == frozen_xy, f"Frozen tree drifted! {out[0]} vs {frozen_xy}"
    assert out[0]["done"] is True

    # Missed frame MUST NOT drop confirmed tree or un-latch done=True
    out_miss = reg.update([])
    assert len(out_miss) == 1 and out_miss[0]["id"] == 1 and out_miss[0]["done"] is True

    # Downgraded detection MUST NOT revert done=True
    out_down = reg.update([dict(base_tree, cov_joint=0.70, cov_2d_raw=0.70, cov_reachable=0.70, done=False)])
    assert out_down[0]["done"] is True and out_down[0]["cov_reachable"] >= 0.98

    # Side-branch ghost within 2.1m of confirmed trunk + 1-frame transient ghost MUST NOT bloat tree count!
    side_branch = dict(base_tree, x=6.8, y=-3.0)  # 1.8m away from (5.0, -3.0) -> side branch!
    transient = dict(base_tree, x=-8.0, y=8.0)    # appears only 1 frame
    out_ghost = reg.update([base_tree, side_branch, transient])
    assert len(out_ghost) == 1, f"Ghost/side-branch leaked into confirmed output: {len(out_ghost)}"
    reg.update([base_tree])
    reg.update([base_tree])
    assert len(reg.tracks) == 1, f"1-frame transient ghost was not pruned: {len(reg.tracks)}"

    # VoxelFusionMap ROI + max_rel_z clipping prevents 12M high-canopy voxel bloat
    vmap = VoxelFusionMap(voxel_size=0.20, roi_bounds=(-10, 10, -10, 10), roi_pad=2.0, max_rel_z=5.0)
    scan_pts = np.array([[1.0, 0.0, 0.0], [1.0, 0.0, 8.0], [18.0, 0.0, 0.0]], dtype=np.float32)
    added = vmap.insert_scan(0, scan_pts, (0.0, 0.0, 2.0), (0.0, 0.0, 0.0, 1.0))
    assert added == 1, f"Expected only 1 in-ROI low-altitude voxel, got {added}"

    # 2. A* with real 1m LiDAR occupancy cells (even when trees=[]!) MUST route around unmodeled obstacle wall
    wall_pts = np.array([[0.2, y, 1.5] for y in np.linspace(-2.5, 2.5, 40) for _ in range(5)], dtype=float)
    occ_cells = _extract_occ_cells_1m(wall_pts, cell=1.0, min_pts=4)
    assert len(occ_cells) >= 5
    pl_occ = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-12, 12, -12, 12))
    cur = np.array([-4.0, 0.0], dtype=float)
    for _ in range(30):
        wx, wy = pl_occ.plan_astar_lookahead(cur, (4.0, 0.0), trees=[], lookahead=3.0, occ_cells_1m=occ_cells)
        step = np.array([wx - cur[0], wy - cur[1]])
        nrm = float(np.linalg.norm(step))
        if nrm < 0.7:
            cur = np.array([wx, wy])
            break
        cur = cur + step / nrm * min(nrm, 0.8)
        # Never enter inside wall band x in [-0.5, 1.0], y in [-2.5, 2.5]
        assert not (-0.4 < cur[0] < 0.9 and -2.3 < cur[1] < 2.3), f"A* flew through LiDAR occ wall at {cur}!"
    assert math.hypot(cur[0] - 4.0, cur[1]) < 1.5, f"A* failed to route around occ wall: final={cur}"

    # 3. Escape waypoint routed through CBF MUST obey z_hi ceiling & obstacle clearance (no canopy shoot or fly-through!)
    pos = np.array([[0.0, 0.0, 2.65]], dtype=float)
    obs_pts = np.array([[0.75, 0.0, 0.0], [0.75, 0.1, 0.2], [0.75, -0.1, -0.2]], dtype=float)
    # Even if an L2 escape waypoint asks for +X (into obstacle) and higher Z (above z_hi=2.65), CBF MUST clamp both!
    esc_goal = np.array([[2.5, 0.0, 3.5]], dtype=float)
    cmd_e, _ = compute_independent_safe_cmd(
        positions=pos,
        velocities=np.zeros((1, 3)),
        quats=[(0.0, 0.0, 0.0, 1.0)],
        lidar_list=[obs_pts],
        goals=esc_goal,
        v_max=1.25,
        r_obs_safe=1.15,
        r_obs_influence=2.60,
        z_min=[1.15],
        z_max=[2.65],
        z_band=1.05,
        r_lidar_min=0.22,
    )
    assert cmd_e[0, 2] <= 1e-6, f"CBF failed to hold z_hi during escape! vz={cmd_e[0, 2]:.3f}"
    assert cmd_e[0, 0] < 0.0, f"CBF failed to push away from close obstacle during escape! vx={cmd_e[0, 0]:.3f}"

    # 3b. Prevention-first: viewpoint inside real LiDAR foliage is REJECTED up front, and unreachable
    #     walled-off goal returns (None, None) instead of flying blindly through obstacles!
    pl_prev = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-12, 12, -12, 12))
    foliage_occ = {(int(math.floor(x / 0.5)), int(math.floor(y / 0.5))) for x in (2.0, 2.5) for y in (0.0, 0.5)}
    assert not pl_prev._viewpoint_clear(2.2, 0.2, [], margin=1.30, occ_set=foliage_occ, occ_res=0.5), (
        "Viewpoint inside LiDAR foliage should be rejected!"
    )
    ring_occ = []
    for ang in np.linspace(0, 2 * math.pi, 32, endpoint=False):
        ring_occ.append([int(math.floor((5.0 + 1.5 * math.cos(ang)) / 0.5)), int(math.floor((0.0 + 1.5 * math.sin(ang)) / 0.5))])
    wx_u, wy_u = pl_prev.plan_astar_lookahead((-5.0, 0.0), (5.0, 0.0), [], occ_cells_1m=ring_occ, occ_res=0.5, hard_block=True)
    assert wx_u is None and wy_u is None, f"Sealed unreachable goal must return (None, None), got {(wx_u, wy_u)}"

    # 3c. Clearance-coupled speed scaling slows approach smoothly when approaching an obstacle
    cmd_far, _ = compute_independent_safe_cmd(
        positions=np.array([[0.0, 0.0, 2.0]]), velocities=np.zeros((1, 3)), quats=[(0.0, 0.0, 0.0, 1.0)],
        lidar_list=[None], goals=np.array([[5.0, 0.0, 2.0]]), v_max=1.30, r_obs_safe=1.05, r_obs_influence=2.60,
    )
    cmd_mid, _ = compute_independent_safe_cmd(
        positions=np.array([[0.0, 0.0, 2.0]]), velocities=np.zeros((1, 3)), quats=[(0.0, 0.0, 0.0, 1.0)],
        lidar_list=[np.array([[1.6, 0.0, 0.0]])], goals=np.array([[5.0, 0.0, 2.0]]), v_max=1.30, r_obs_safe=1.05, r_obs_influence=2.60,
    )
    assert cmd_mid[0, 0] < cmd_far[0, 0] * 0.75, f"Clearance speed scaling did not slow approach: far={cmd_far[0]} mid={cmd_mid[0]}"

    # 4. ROI geofence in A*: obstacle near +X border MUST NOT push path outside xmax!
    pl_geo = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-10, 10, -10, 10))
    edge_trees = [{"x": 8.5, "y": 0.0, "radius": 0.35}, {"x": 8.5, "y": 2.0, "radius": 0.35}]
    wx, wy = pl_geo.plan_astar_lookahead((9.2, -3.0), (9.2, 4.0), edge_trees, lookahead=3.5)
    assert -9.5 <= wx <= 9.5 and -9.5 <= wy <= 9.5, f"A* routed outside ROI box: {(wx, wy)}"

    # 5. Anti-ping-pong: 3 failures on same tree MUST abandon that tree and release cur_tree_key!
    pl_pp = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-15, 15, -15, 15))
    t_blocked = {
        "id": 1, "x": 5.0, "y": 0.0, "radius": 0.25, "ground_z": 0.0, "status": "confirmed",
        "done": False, "cov_joint": 0.4, "cov_reachable": 0.4, "bins": [0] * 12,
        "missing_sectors": list(range(12)), "missing_layers_by_sec": {str(s): [0, 1, 2, 3] for s in range(12)},
    }
    for s in (0, 1, 2):
        pl_pp.assignments[0] = {"kind": "SCAN", "tree_key": _tree_key(t_blocked), "sector": s, "missing_layers": [0, 1, 2, 3]}
        pl_pp.cur_tree_key[0] = _tree_key(t_blocked)
        pl_pp.mark_assignment_failed(0, mark_occluded=False)
        assert pl_pp.cur_tree_key[0] is None, "Failed tree kept sticky cur_tree_key bonus!"
    pl_pp.assign_tree_scan_targets(np.array([[0.0, 0.0, 2.0]]), [t_blocked])
    assert pl_pp.assignments[0] is None, f"Blocked tree should be abandoned after 3 fails: {pl_pp.assignments[0]}"

    # 6. Deferred (预存) right-half tasks + BRIDGE stepping stone + automatic reactivation when route opens!
    pl_def = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-12, 12, -10, 10))
    t_left = {
        "id": 1, "x": -6.0, "y": 0.0, "radius": 0.25, "ground_z": 0.0, "status": "confirmed",
        "done": False, "cov_joint": 0.5, "cov_reachable": 0.5, "bins": [0] * 12,
        "missing_sectors": [0, 6], "missing_layers_by_sec": {"0": [0, 1, 2, 3], "6": [0, 1, 2, 3]},
    }
    t_right = {
        "id": 2, "x": 6.0, "y": 0.0, "radius": 0.25, "ground_z": 0.0, "status": "confirmed",
        "done": False, "cov_joint": 0.5, "cov_reachable": 0.5, "bins": [0] * 12,
        "missing_sectors": [0, 6], "missing_layers_by_sec": {"0": [0, 1, 2, 3], "6": [0, 1, 2, 3]},
    }
    # Solid temporary wall along x=0 separating left half from right half
    wall_mid = [[0, int(math.floor(y / 0.5))] for y in np.linspace(-9.5, 9.5, 40)]
    pl_def.assign_tree_scan_targets(np.array([[-8.0, 0.0, 2.0]]), [t_left, t_right], occ_cells=wall_mid, occ_res=0.5)
    assert pl_def.assignments[0] is not None and pl_def.assignments[0]["tree_id"] == 1
    assert _tree_key(t_right) in pl_def.deferred_tree_keys, "Unreachable right tree must be deferred (预存)!"
    assert pl_def.tree_fail_count.get(_tree_key(t_right), 0) == 0, "Deferred tree must NOT be permanently penalized!"

    # Finish t_left -> while wall still blocks right half, planner MUST emit a BRIDGE stepping stone toward right!
    t_left_done = dict(t_left, done=True, missing_sectors=[])
    pl_def.assignments[0] = None
    pl_def.assign_tree_scan_targets(np.array([[-8.0, 0.0, 2.0]]), [t_left_done, t_right], occ_cells=wall_mid, occ_res=0.5)
    assert pl_def.assignments[0] is not None and pl_def.assignments[0]["kind"] == "BRIDGE", (
        f"Expected BRIDGE stepping stone toward deferred right tree, got {pl_def.assignments[0]}"
    )
    assert pl_def.assignments[0]["x"] > -5.0, f"Bridge should step closer toward x=0 wall: {pl_def.assignments[0]}"

    # Once a gap opens in the x=0 wall -> deferred right-half tree MUST automatically reactivate!
    wall_open = [[0, int(math.floor(y / 0.5))] for y in np.linspace(-9.5, 9.5, 40) if abs(y) > 2.0]
    pl_def.assignments[0] = None
    pl_def.assign_tree_scan_targets(np.array([[-2.0, 0.0, 2.0]]), [t_left_done, t_right], occ_cells=wall_open, occ_res=0.5)
    assert pl_def.assignments[0] is not None and pl_def.assignments[0]["kind"] == "SCAN" and pl_def.assignments[0]["tree_id"] == 2, (
        f"Deferred right tree failed to reactivate after corridor opened: {pl_def.assignments[0]}"
    )
    assert _tree_key(t_right) not in pl_def.deferred_tree_keys

    # 7. Anti-fake-OK: distant tree surrounded by foliage occ_cells MUST NOT be marked occluded remotely!
    pl_no_occ = MultiUavTreeInspectionPlanner(n_uavs=1, bounds=(-15, 15, -15, 15))
    t_dense = dict(t_right, id=3, x=10.0, y=0.0)
    dense_occ = [
        [int(math.floor((10.0 + dx) / 0.5)), int(math.floor(dy / 0.5))]
        for dx in np.linspace(-4.5, 4.5, 19)
        for dy in np.linspace(-4.5, 4.5, 19)
    ]
    pl_no_occ.assign_tree_scan_targets(np.array([[-10.0, 0.0, 2.0]]), [t_dense], occ_cells=dense_occ, occ_res=0.5)
    assert not pl_no_occ.export_occluded_map(), f"Remote occlusion cheated coverage: {pl_no_occ.export_occluded_map()}"
    print("[PASS] PersistentTreeRegistry + occ_cells A* + ROI geofence + deferred reactivation + anti-fake-OK OK!")


def test_four_tier_realism_modules():
    """Verify Tier-1 realism (soft-branch crash, LiDAR noise, wind/lag, battery), Tier-2 SLAM drift, Tier-3 ENU/NWU."""
    # Tier 1a: SoftCollisionEnvelope detects branch inside X8 rotor disc (0.42m), ignores clear >0.7m & grounded INIT
    env = SoftCollisionEnvelope(r_xy=0.55, z_lo=-0.14, z_hi=0.25, r_self_min=0.18, min_pts=2, cooldown_sec=1.5)
    hit_ground, _, _ = env.check(np.array([[0.40, 0.0, -0.20], [0.40, 0.1, -0.22]]), now_sec=1.0, airborne=False)
    assert not hit_ground
    hit_clear, _, _ = env.check(np.array([[1.2, 0.0, 0.0], [0.8, 0.2, 0.0]]), now_sec=1.0, airborne=True)
    assert not hit_clear
    hit_branch, min_d, n_in = env.check(np.array([[0.40, 0.10, 0.05], [0.42, 0.08, -0.05]]), now_sec=2.0, airborne=True)
    assert hit_branch and min_d < 0.45 and n_in == 2

    # Tier 1b: RealisticLidarDegrader adds ~2.5cm noise + outliers + yaw blur without NaNs
    deg = RealisticLidarDegrader(range_sigma=0.025, outlier_frac=0.01, drop_prob=0.0, yaw_blur_sec=0.05, seed=1)
    clean = np.column_stack([np.full(500, 3.0), np.linspace(-1.0, 1.0, 500), np.zeros(500)]).astype(np.float32)
    noisy = deg.apply(clean, yaw_rate_rps=0.6)
    assert noisy is not None and noisy.shape == clean.shape and np.isfinite(noisy).all()
    assert float(np.median(np.abs(noisy[:, 0] - clean[:, 0]))) > 0.005

    # Tier 1c: WindAndActuatorModel applies command delay + lag + gust
    wa = WindAndActuatorModel(delay_sec=0.12, tau_sec=0.35, wind_mean=(0.2, 0.0, 0.0), gust_amp=0.3)
    v0 = wa.step(1.0, 0.0, 0.0, 0.5, now_sec=0.0)
    v1 = wa.step(1.0, 0.0, 0.0, 0.5, now_sec=0.20)
    assert v1[0] > v0[0] * 0.5  # responds smoothly after delay

    # Tier 1d: BatteryModel triggers RTH at <= 25%
    bat = BatteryModel(full_sec=100.0, rth_pct=25.0)
    bat.update(0.0, 0.0, 0.0)
    low = False
    for t in range(1, 90):
        pct, low = bat.update(float(t), speed_mps=1.5, vz_mps=0.0)
        if low:
            break
    assert low and pct <= 25.0

    # Tier 2: SyntheticSlamDriftModel + SlamDriftAuditor
    dm = SyntheticSlamDriftModel(drift_xy_mps=0.01, drift_z_mps=0.004, yaw_drift_deg_s=0.1, jitter_m=0.01, seed=3)
    aud = SlamDriftAuditor()
    for k in range(50):
        pe, qe = dm.apply([float(k) * 0.1, 0.0, 2.0], (0.0, 0.0, 0.0, 1.0), now_sec=k * 0.1)
        st = aud.update(pe, [float(k) * 0.1, 0.0, 2.0])
    assert st["samples"] == 50 and st["ate_rmse_3d_m"] > 0.005

    # Tier 3: PX4 ENU <-> NWU exact round-trip (N=(1,0,0)_nwu -> (0,1,0)_enu -> (1,0,0)_nwu)
    v_nwu = (1.5, -0.8, 0.4)
    assert np.allclose(enu_to_nwu_vec(nwu_to_enu_vec(v_nwu)), v_nwu, atol=1e-9)
    q_nwu = enu_to_nwu_quat((0.0, 0.0, 0.0, 1.0))
    assert abs(sum(c * c for c in q_nwu) - 1.0) < 1e-6
    print("[PASS] Tier-1/2/3 realism modules (soft-branch, LiDAR noise, wind/lag, battery, SLAM ATE, PX4 ENU/NWU) OK!")


if __name__ == "__main__":
    test_mid360s_extrinsic_leveling()
    test_2d_95_synthetic_calibration()
    test_single_uav_ab_forest_sim()
    test_rear_blind_zone_memory_canopy_and_occluded_guard()
    test_persistent_tree_registry_occ_astar_and_cbf_escape()
    test_four_tier_realism_modules()
    print("ALL SINGLE-UAV 95% OFFLINE TESTS PASSED!")
