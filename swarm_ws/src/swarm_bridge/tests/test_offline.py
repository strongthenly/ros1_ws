#!/usr/bin/env python3
"""Offline unit & closed-loop simulation tests for swarm_bridge M1 (zero ROS/AirSim required).

Tests:
  1. AirSim NED <-> ROS NWU spawn offset & round-trip transforms + quaternion yaw sign
  2. Open-space moving formation with 2nd-order inertia lag (tau=0.25s)
  3. M1 dense synthetic forest traverse (18 trunks directly along 25m corridor):
     - verifies ZERO trunk collisions (min surface clearance > 0.45 m)
     - verifies ZERO inter-UAV collisions (min_uav_dist > 1.50 m)
     - verifies elastic formation recovery after clearing the forest
  4. M1 3-UAV VoxelFusionMap: multi-UAV bitmask coverage count (1/2/3), overlap ratio, binary PCD export
"""
import math
import os
import sys
import tempfile
import numpy as np

SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), "scripts")
sys.path.insert(0, SCRIPTS)

from airsim_rpc import (
    ned_local_to_nwu_global,
    ned_quat_to_nwu_quat,
    ned_to_nwu_vec,
    nwu_global_to_ned_local,
    nwu_to_ned_vec,
    quat_to_yaw_rad,
)
from swarm_safety_core import (
    build_fullmap_patrol_waypoints,
    compute_independent_safe_cmd,
    compute_safe_formation_cmd,
    estimate_local_ground_from_lidars,
    estimate_per_uav_ground,
    formation_metrics,
    sample_polyline_reference,
    step_velocity_observer,
)
from swarm_global_mapper import VoxelFusionMap
from swarm_forest_core import detect_trunks_and_coverage, export_trees_csv, sample_ground_z_from_grid
from swarm_inspection_planner import CollisionReportTracker, MultiUavTreeInspectionPlanner


def test_spawn_and_roundtrip():
    spawns = [(0.0, 0.0, 0.0), (0.0, 3.0, 0.0), (0.0, -3.0, 0.0)]
    expected_nwu_at_origin = [(0.0, 0.0, 0.0), (0.0, -3.0, 0.0), (0.0, 3.0, 0.0)]
    for spawn, exp in zip(spawns, expected_nwu_at_origin):
        got = ned_local_to_nwu_global((0.0, 0.0, 0.0), spawn)
        assert np.allclose(got, exp), f"spawn {spawn}: expected {exp}, got {got}"
        target = (5.2, -1.7, 3.5)
        local_ned = nwu_global_to_ned_local(target, spawn)
        back = ned_local_to_nwu_global(local_ned, spawn)
        assert np.allclose(back, target, atol=1e-6), f"roundtrip mismatch: {back} vs {target}"

    v = (1.2, -0.5, 0.8)
    assert np.allclose(ned_to_nwu_vec(nwu_to_ned_vec(v)), v)


def test_quaternion_yaw_sign():
    ang = math.radians(90.0)
    q_ned = {"x_val": 0.0, "y_val": 0.0, "z_val": math.sin(ang / 2.0), "w_val": math.cos(ang / 2.0)}
    q_nwu = ned_quat_to_nwu_quat(q_ned)
    yaw_nwu = quat_to_yaw_rad(*q_nwu)
    assert abs(yaw_nwu - (-ang)) < 1e-6, f"expected {-ang}, got {yaw_nwu}"


def simulate_trunk_lidar(uav_pos, trunks, max_range=10.0):
    """Generate local FLU LiDAR surface points on vertical cylindrical trunks visible from uav_pos."""
    pts = []
    ux, uy, uz = float(uav_pos[0]), float(uav_pos[1]), float(uav_pos[2])
    for tx, ty, tr in trunks:
        dx, dy = tx - ux, ty - uy
        dist = math.hypot(dx, dy)
        if dist - tr > max_range or dist <= tr:
            continue
        # Sample visible front arc of the cylinder at 3 heights around uz
        base_ang = math.atan2(-dy, -dx)
        for da in np.linspace(-1.1, 1.1, 9):
            a = base_ang + da
            px = tx + tr * math.cos(a) - ux
            py = ty + tr * math.sin(a) - uy
            for dz in (-0.4, 0.0, 0.4):
                pts.append((px, py, dz))
    if not pts:
        return np.zeros((0, 3), dtype=float)
    return np.array(pts, dtype=float)


def test_open_space_moving_formation():
    pos = np.array([[0.0, 0.0, 2.2], [0.0, -3.0, 2.2], [0.0, 3.0, 2.2]], dtype=float)
    vel = np.zeros((3, 3), dtype=float)
    quats = [(0.0, 0.0, 0.0, 1.0)] * 3
    v_hat = np.zeros((3, 3), dtype=float)
    offsets = np.array([[1.8, 0.0, 0.0], [-1.2, -2.5, 0.0], [-1.2, 2.5, 0.0]], dtype=float)
    adj = np.array([[0.0, 1.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 0.0]], dtype=float)
    pinning = np.array([1.0, 0.0, 0.0], dtype=float)

    dt = 1.0 / 15.0
    tau = 0.25
    t = 0.0
    max_move_track = 0.0
    max_move_shape = 0.0

    for _ in range(int(29.0 / dt)):
        if t < 10.0:
            ref, v_ref = np.array([0.0, 0.0, 2.2]), np.zeros(3)
        elif t < 22.0:
            ref, v_ref = np.array([6.0 * (t - 10.0) / 12.0, 0.0, 2.2]), np.array([0.5, 0.0, 0.0])
        else:
            ref, v_ref = np.array([6.0, 0.0, 2.2]), np.zeros(3)

        v_hat = step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=3.0, beta=4.5)
        cmd, _ = compute_safe_formation_cmd(pos, vel, quats, [None, None, None], v_hat, offsets, adj, pinning, ref)
        vel = vel + (dt / tau) * (cmd - vel)
        pos = pos + dt * vel
        t += dt
        if 13.0 <= t <= 22.0:
            te, se, _ = formation_metrics(pos, offsets, ref)
            max_move_track = max(max_move_track, te)
            max_move_shape = max(max_move_shape, se)

    final_err, final_shape, _ = formation_metrics(pos, offsets, np.array([6.0, 0.0, 2.2]))
    print(f"Open-space lag sim: move_track={max_move_track:.3f}m move_shape={max_move_shape:.3f}m final={final_err:.3f}m")
    assert max_move_track < 0.35
    assert max_move_shape < 0.20
    assert final_err < 0.20


def test_dense_forest_avoidance_and_recovery():
    """18 tree trunks placed directly across the 25m corridor (including dead-center hits!)."""
    trunks = [
        # (x, y, radius) — includes trunks directly on uav1 (y=0), uav2 (y=-2.5), uav3 (y=+2.5) paths
        (4.5, 0.0, 0.30),
        (5.5, -2.5, 0.28),
        (6.0, 2.5, 0.30),
        (8.5, -1.0, 0.32),
        (9.0, 1.3, 0.28),
        (10.5, -3.5, 0.30),
        (11.0, 3.4, 0.28),
        (12.5, 0.1, 0.35),
        (13.5, -2.4, 0.30),
        (14.0, 2.6, 0.30),
        (16.0, -1.2, 0.28),
        (16.5, 1.1, 0.30),
        (18.0, 0.0, 0.32),
        (18.5, -2.6, 0.28),
        (19.0, 2.4, 0.30),
        (21.0, -1.4, 0.28),
        (21.5, 1.5, 0.28),
        (23.5, 0.0, 0.30),
    ]

    pos = np.array([[0.0, 0.0, 2.2], [0.0, -3.0, 2.2], [0.0, 3.0, 2.2]], dtype=float)
    vel = np.zeros((3, 3), dtype=float)
    quats = [(0.0, 0.0, 0.0, 1.0)] * 3
    v_hat = np.zeros((3, 3), dtype=float)
    offsets = np.array([[1.8, 0.0, 0.0], [-1.2, -2.5, 0.0], [-1.2, 2.5, 0.0]], dtype=float)
    adj = np.array([[0.0, 1.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 0.0]], dtype=float)
    pinning = np.array([1.0, 0.0, 0.0], dtype=float)

    dt = 1.0 / 15.0
    tau = 0.25
    t_form = 6.0
    t_move = 34.0  # 26m / 0.76 m/s (forest ends around x=22.5, target x=26.5 -> clear recovery zone)
    t_hold = 8.0
    t = 0.0

    min_trunk_surface_dist = float("inf")
    min_uav_dist_all = float("inf")
    max_avoid_mag = 0.0

    for _ in range(int((t_form + t_move + t_hold) / dt)):
        if t < t_form:
            ref, v_ref = np.array([0.0, 0.0, 2.2]), np.zeros(3)
        elif t < t_form + t_move:
            alpha = (t - t_form) / t_move
            ref = np.array([26.5 * alpha, 0.0, 2.2])
            v_ref = np.array([26.5 / t_move, 0.0, 0.0])
        else:
            ref, v_ref = np.array([26.5, 0.0, 2.2]), np.zeros(3)

        lidars = [simulate_trunk_lidar(pos[i], trunks) for i in range(3)]
        v_hat = step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=3.0, beta=4.5)
        cmd, info = compute_safe_formation_cmd(
            pos, vel, quats, lidars, v_hat, offsets, adj, pinning, ref, v_max=1.6
        )
        vel = vel + (dt / tau) * (cmd - vel)
        pos = pos + dt * vel
        t += dt

        max_avoid_mag = max(max_avoid_mag, float(np.max(np.linalg.norm(info["avoid_vecs"], axis=1))))
        min_uav_dist_all = min(min_uav_dist_all, info["min_uav_dist"])
        for i in range(3):
            for tx, ty, tr in trunks:
                d_surf = math.hypot(pos[i, 0] - tx, pos[i, 1] - ty) - tr
                min_trunk_surface_dist = min(min_trunk_surface_dist, d_surf)

    final_track, final_shape, final_uav_d = formation_metrics(pos, offsets, np.array([26.5, 0.0, 2.2]))
    print(
        f"Dense forest 18-trunk sim: min_trunk_clear={min_trunk_surface_dist:.3f}m "
        f"min_uav_dist={min_uav_dist_all:.3f}m recovery_shape={final_shape:.3f}m "
        f"recovery_track={final_track:.3f}m max_avoid={max_avoid_mag:.2f}m/s"
    )
    assert min_trunk_surface_dist > 0.50, f"COLLISION RISK! min trunk clearance={min_trunk_surface_dist:.3f}m"
    assert min_uav_dist_all > 1.50, f"INTER-UAV COLLISION RISK! min_uav_dist={min_uav_dist_all:.3f}m"
    assert final_shape < 0.25, f"Formation failed to recover after forest: shape_err={final_shape:.3f}m"
    assert final_track < 0.80, f"Swarm stuck in forest! recovery_track={final_track:.3f}m"
    assert max_avoid_mag > 0.5, "Avoidance filter never activated!"


def test_voxel_fusion_map_and_pcd():
    fmap = VoxelFusionMap(voxel_size=0.20, min_range=0.5, max_range=20.0)
    q_id = (0.0, 0.0, 0.0, 1.0)
    # uav1 at (0,0,2) sees trunk at global (3, 0, 2) -> local (3, 0, 0) + unique point (3, 1, 0)
    fmap.insert_scan(0, np.array([[3.0, 0.0, 0.0], [3.0, 1.0, 0.0]]), (0.0, 0.0, 2.0), q_id)
    # uav2 at (0,-3,2) sees same global (3, 0, 2) -> local (3, 3, 0) + unique point (3, -1, 0)
    fmap.insert_scan(1, np.array([[3.0, 3.0, 0.0], [3.0, 2.0, 0.0]]), (0.0, -3.0, 2.0), q_id)
    # uav3 at (0,3,2) sees same global (3, 0, 2) -> local (3, -3, 0)
    fmap.insert_scan(2, np.array([[3.0, -3.0, 0.0]]), (0.0, 3.0, 2.0), q_id)

    xyzi, stats = fmap.export_xyzi_array()
    assert stats["total"] == 3, f"expected 3 fused voxels, got {stats}"
    assert stats["multi_uav"] == 1, f"expected 1 multi-UAV voxel, got {stats}"
    assert abs(float(np.max(xyzi[:, 3])) - 3.0) < 1e-6, "shared trunk voxel should have count=3"

    with tempfile.TemporaryDirectory() as tmp:
        pcd_path = os.path.join(tmp, "test.pcd")
        n, _ = fmap.save_pcd(pcd_path)
        assert n == 3
        raw = open(pcd_path, "rb").read()
        assert b"FIELDS x y z intensity\n" in raw
        assert b"DATA binary\n" in raw
        data_idx = raw.index(b"DATA binary\n") + len(b"DATA binary\n")
        assert len(raw) - data_idx == 3 * 16
    print(f"VoxelFusionMap + PCD test OK: {stats}")


def test_m2_synthetic_calibration_and_synergy():
    """Hand-calculable synthetic calibration test (KB_forest.md discipline: prove the ruler first!).

    Constructs:
      - Ground plane at z = -0.5 m (plus 1 underground outlier at z = -3.0 m to test robustness)
      - Tree A at (4.0, 0.0), r=0.25 m: full 360 deg scanned by UAV1+UAV2 (uav1 sees [-pi,0), uav2 sees [0,pi))
        -> Expected: cov_uav1 == 50%, cov_uav2 == 50%, cov_joint == 100%, synergy_gain == +50%, done=True
      - Tree B at (8.0, 2.0), r=0.30 m: half 180 deg scanned by UAV1 only
        -> Expected: cov_joint == 50%, synergy_gain == 0%, done=False
      - Low shrub blob at (6.0, -2.0), height only 0.4 m above ground (only 1 slice)
        -> Expected: REJECTED (0 false positives!)
    """
    pts = []
    masks = []

    # Ground plane z = -0.5 over [-2..12, -6..6]
    gx, gy = np.meshgrid(np.linspace(-2.0, 12.0, 35), np.linspace(-6.0, 6.0, 30))
    for x, y in zip(gx.ravel(), gy.ravel()):
        pts.append((x, y, -0.5))
        masks.append(1)
    # Inject single underground noise point (must not pull down ground!)
    pts.append((4.0, 0.0, -3.0))
    masks.append(1)

    # Tree A: complementary 2-UAV scan (each sees exactly 6 of 12 sectors = 50%, joint = 100%)
    for z in np.linspace(0.3, 2.7, 16):  # AGL 0.8..3.2 m
        for ang in np.linspace(-math.pi + 0.08, math.pi - 0.08, 36):
            x = 4.0 + 0.25 * math.cos(ang)
            y = 0.0 + 0.25 * math.sin(ang)
            pts.append((x, y, z))
            masks.append(1 if ang < 0.0 else 2)

    # Tree B: half cylinder scanned by UAV1 only (6 of 12 sectors = 50%)
    for z in np.linspace(0.3, 2.7, 16):
        for ang in np.linspace(-math.pi + 0.08, -0.08, 18):
            x = 8.0 + 0.30 * math.cos(ang)
            y = 2.0 + 0.30 * math.sin(ang)
            pts.append((x, y, z))
            masks.append(1)

    # Low shrub at (6.0, -2.0) spanning only AGL 0.8..1.1 m (1 slice -> must be rejected!)
    for z in np.linspace(0.35, 0.55, 4):
        for ang in np.linspace(-math.pi, math.pi, 16):
            pts.append((6.0 + 0.25 * math.cos(ang), -2.0 + 0.25 * math.sin(ang), z))
            masks.append(1)

    pts_arr = np.array(pts, dtype=float)
    masks_arr = np.array(masks, dtype=np.uint8)
    trees, band_xyz, summ = detect_trunks_and_coverage(pts_arr, uav_masks=masks_arr)

    assert len(trees) == 2, f"Expected exactly 2 trees (shrub rejected), got {len(trees)}: {trees}"
    tA, tB = trees[0], trees[1]
    assert abs(tA["x"] - 4.0) < 0.12 and abs(tA["y"] - 0.0) < 0.12
    assert abs(tA["cov_joint"] - 1.0) < 1e-6, f"Tree A expected 100% joint, got {tA['cov_joint']}"
    assert abs(tA["cov_uav1"] - 0.5) < 1e-6 and abs(tA["cov_uav2"] - 0.5) < 1e-6
    assert abs(tA["synergy_gain"] - 0.5) < 1e-6, f"Tree A expected +50% synergy, got {tA['synergy_gain']}"
    assert tA["done"] is True

    assert abs(tB["x"] - 8.0) < 0.18 and abs(tB["y"] - 2.0) < 0.18
    assert 0.41 <= tB["cov_joint"] <= 0.59, f"Tree B expected ~50%, got {tB['cov_joint']}"
    assert tB["done"] is False

    with tempfile.TemporaryDirectory() as tmp:
        csv_p = os.path.join(tmp, "trees.csv")
        export_trees_csv(csv_p, trees)
        lines = open(csv_p, encoding="utf-8-sig").read().splitlines()
        assert len(lines) == 3, f"expected header + 2 rows, got {len(lines)}"

    print(
        f"M2 synthetic calibration OK: trees={summ['n_trees']} done={summ['n_done']} "
        f"joint={summ['mean_cov_joint']*100:.1f}% best_single={summ['mean_cov_best_single']*100:.1f}% "
        f"synergy=+{summ['mean_synergy_gain']*100:.1f}%"
    )


def test_m2_real_pcd_if_present():
    import glob
    pcds = sorted(glob.glob(os.path.expanduser("~/swarm_ws/output/global_map_*.pcd")))
    if not pcds:
        print("M2 real-PCD check skipped (no global_map_*.pcd yet)")
        return
    p = pcds[-1]
    raw = open(p, "rb").read()
    arr = np.frombuffer(raw[raw.index(b"DATA binary\n") + 12 :], dtype="<f4").reshape(-1, 4)
    roi = (-6.0, 28.0, -12.0, 18.0)
    trees, band_xyz, summ = detect_trunks_and_coverage(arr[:, :3], roi_bounds=roi)
    assert len(trees) >= 10, f"expected >=10 real pine trunks in ROI, got {len(trees)}"
    assert len(band_xyz) < len(arr) * 0.25, "trunk band should strip >75% of ground/canopy clutter"
    max_gz = max(t["ground_z"] for t in trees)
    min_gz = min(t["ground_z"] for t in trees)
    print(
        f"M2 real-PCD ROI check OK ({os.path.basename(p)}): "
        f"trunk_band={len(band_xyz)}/{len(arr)} ({100*len(band_xyz)/len(arr):.1f}%) | "
        f"trees={summ['n_trees']} done={summ['n_done']} mean_cov={summ['mean_cov_joint']*100:.1f}% | "
        f"ground_z=[{min_gz:.2f}, {max_gz:.2f}]m"
    )
    assert max_gz < 2.0, f"canopy-only false ground leaked into ROI: max_gz={max_gz:.2f}"


def test_fullmap_snake_and_sloped_terrain_follow():
    """Verify full-map PineForest v5 snake waypoints + mountain slope LiDAR terrain following."""
    wps = build_fullmap_patrol_waypoints(-80.0, 50.0, -35.0, 80.0, lane_step=18.0, start_xy=(0.0, 0.0))
    xs = [p[0] for p in wps]
    ys = [p[1] for p in wps]
    assert min(xs) == -80.0 and max(xs) == 50.0
    assert min(ys) == -35.0 and max(ys) == 80.0
    assert wps[0] == (0.0, 0.0) and wps[-1] == (0.0, 0.0)

    # Check polyline sampling from 0% to 100%
    ph0, r0, _, p0, _, d0 = sample_polyline_reference(wps, 2.0, speed=1.6)
    assert ph0 == "FORM" and p0 == 0.0 and not d0
    phm, _, _, pm, _, dm = sample_polyline_reference(wps, 200.0, speed=1.6)
    assert 0.1 < pm < 0.9 and not dm
    _, _, _, _, _, d_end = sample_polyline_reference(wps, 5000.0, speed=1.6)
    assert d_end

    # Simulate flying up a 15 deg hillside (+20m elevation gain) and verify terrain follower tracks smoothly
    def slope_z(x, y):
        return -0.054 * x + 0.066 * y

    g_est = 0.0
    q_id = [(0.0, 0.0, 0.0, 1.0)] * 3
    for step in range(250):
        ux = -0.3 * step  # climbs toward x=-75
        uy = 0.25 * step  # climbs toward y=+62
        true_g = slope_z(ux, uy)
        uz = g_est + 2.6
        positions = np.array([[ux, uy, uz], [ux - 2.0, uy - 2.0, uz], [ux - 2.0, uy + 2.0, uz]])
        lidars = []
        for i in range(3):
            # Generate local ground ring around each UAV
            gx, gy = np.meshgrid(np.linspace(-6, 6, 7), np.linspace(-6, 6, 7))
            pts = []
            for dx, dy in zip(gx.ravel(), gy.ravel()):
                if dx * dx + dy * dy < 2.0:
                    continue
                gz = slope_z(positions[i, 0] + dx, positions[i, 1] + dy)
                pts.append((dx, dy, gz - positions[i, 2]))
            lidars.append(np.array(pts))
        g_est = estimate_local_ground_from_lidars(positions, q_id, lidars, g_est, dt=0.2, max_climb_rate=0.85)

    final_true = slope_z(-0.3 * 249, 0.25 * 249)
    err = abs(g_est - final_true)
    print(f"Full-map snake ({len(wps)} wps) + slope follow OK: true_g={final_true:.2f}m est_g={g_est:.2f}m err={err:.2f}m")
    assert err < 0.60, f"Terrain follower lagged too much on slope: err={err:.2f}m"


def test_m3_cooperative_tree_inspection_and_collision_report():
    """Verify M3 3-UAV under-canopy EXPLORE->SCAN planner, independent safe flight, and CollisionReportTracker."""
    # 1. Multi-UAV mutually exclusive EXPLORE frontiers
    planner = MultiUavTreeInspectionPlanner(
        n_uavs=3,
        bounds=(-40.0, 40.0, -30.0, 40.0),
        cell_size=2.0,
        vis_radius=12.0,
        view_standoff=2.4,
        gain_close=2.0,
        cost_switch=4.0,
        min_frontier_sep=14.0,
        min_viewpoint_sep=3.0,
        max_tries=2,
    )
    init_pos = np.array([[0.0, 0.0, 2.0], [0.0, -3.0, 2.0], [0.0, 3.0, 2.0]], dtype=float)
    planner.update_exploration(init_pos, trees=[])
    f_assign = planner.assign_explore_frontiers(init_pos, trees=[])
    assert all(a is not None and a["kind"] == "EXPLORE" for a in f_assign), f"Expected 3 explore frontiers, got {f_assign}"
    f_dists = []
    for i in range(3):
        for j in range(i + 1, 3):
            f_dists.append(math.hypot(f_assign[i]["x"] - f_assign[j]["x"], f_assign[i]["y"] - f_assign[j]["y"]))
    assert min(f_dists) >= 12.0, f"Explore frontiers too close (expected >=12m): {f_dists}"

    # 2. Mutually exclusive SCAN tree-sector allocation + GAIN_CLOSE priority + abandonment
    for i in range(3):
        planner.mark_assignment_done(i)
    trees = [
        # 2 done trees (must NOT be assigned)
        {"id": 1, "x": 8.0, "y": 0.0, "radius": 0.25, "ground_z": 0.0, "cov_joint": 1.0, "done": True, "missing_sectors": [], "bins": [1] * 12},
        {"id": 2, "x": -8.0, "y": 5.0, "radius": 0.28, "ground_z": 0.4, "cov_joint": 0.92, "done": True, "missing_sectors": [3], "bins": [1] * 12},
        # 4 incomplete trees (T3 near completion at 75% -> high GAIN_CLOSE closing weight!)
        {"id": 3, "x": 6.0, "y": 1.0, "radius": 0.26, "ground_z": -0.1, "cov_joint": 0.75, "done": False, "missing_sectors": [0, 6, 9], "bins": [0, 1, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1]},
        {"id": 4, "x": 6.0, "y": -5.0, "radius": 0.28, "ground_z": -0.2, "cov_joint": 0.42, "done": False, "missing_sectors": [1, 2, 7, 8], "bins": [1, 0, 0, 1, 1, 1, 1, 0, 0, 1, 1, 1]},
        {"id": 5, "x": 6.5, "y": 6.5, "radius": 0.25, "ground_z": 0.2, "cov_joint": 0.50, "done": False, "missing_sectors": [3, 4, 10, 11], "bins": [1, 1, 1, 0, 0, 1, 1, 1, 1, 1, 0, 0]},
        {"id": 6, "x": -10.0, "y": -8.0, "radius": 0.30, "ground_z": 0.1, "cov_joint": 0.33, "done": False, "missing_sectors": [0, 1, 2, 5, 6], "bins": [0] * 12},
    ]
    s_assign = planner.assign_tree_scan_targets(init_pos, trees)
    assert all(a is not None and a["kind"] == "SCAN" for a in s_assign), f"Expected 3 SCAN assignments, got {s_assign}"
    claimed_pairs = [(a["tree_key"], a["sector"]) for a in s_assign]
    assert len(set(claimed_pairs)) == 3, f"Duplicate (tree, sector) assigned: {claimed_pairs}"
    assert all(a["tree_id"] not in (1, 2) for a in s_assign), "Done tree must not be assigned!"
    # Near-complete tree T3 should be prioritized by uav1 (closest + highest GAIN_CLOSE)
    assert s_assign[0]["tree_id"] == 3, f"Expected uav1 to prioritize near-complete T3, got T{s_assign[0]['tree_id']}"
    vp_dists = [
        math.hypot(s_assign[i]["x"] - s_assign[j]["x"], s_assign[i]["y"] - s_assign[j]["y"])
        for i in range(3)
        for j in range(i + 1, 3)
    ]
    assert min(vp_dists) >= 2.95, f"Viewpoints too close (<min_viewpoint_sep): {vp_dists}"

    # Verify no-progress abandonment after max_tries=2
    first_key = (s_assign[0]["tree_key"], s_assign[0]["sector"])
    planner.mark_assignment_failed(0)  # try 1
    planner.assign_tree_scan_targets(init_pos, trees)
    assert (planner.assignments[0]["tree_key"], planner.assignments[0]["sector"]) == first_key
    planner.mark_assignment_failed(0)  # try 2 -> exhausted!
    planner.assign_tree_scan_targets(init_pos, trees)
    assert (planner.assignments[0]["tree_key"], planner.assignments[0]["sector"]) != first_key, "Exhausted sector must be abandoned!"

    # 3. Closed-loop independent under-canopy navigation across crossing paths + sloped ground
    def slope_z(x, y):
        return -0.05 * x + 0.06 * y

    trunks = [
        (4.0, 0.0, 0.28),
        (4.5, -3.2, 0.28),
        (5.0, 3.0, 0.28),
        (7.5, -1.2, 0.30),
        (8.0, 1.8, 0.28),
        (10.5, 0.2, 0.30),
    ]
    pos = np.array([[0.0, -2.5, slope_z(0.0, -2.5) + 2.0], [0.0, 2.5, slope_z(0.0, 2.5) + 2.0], [0.0, 0.0, slope_z(0.0, 0.0) + 2.0]], dtype=float)
    vel = np.zeros((3, 3), dtype=float)
    quats = [(0.0, 0.0, 0.0, 1.0)] * 3
    grounds = [slope_z(pos[i, 0], pos[i, 1]) for i in range(3)]
    # Crossing independent goals past the trunks
    goals_xy = [(12.5, 3.0), (12.5, -3.0), (13.0, 0.0)]

    dt = 1.0 / 15.0
    tau = 0.25
    min_trunk_clear = float("inf")
    min_uav_d = float("inf")
    min_agl = float("inf")
    max_agl = float("-inf")

    for _ in range(int(18.0 / dt)):
        lidars = []
        for i in range(3):
            t_pts = simulate_trunk_lidar(pos[i], trunks, max_range=10.0)
            gx, gy = np.meshgrid(np.linspace(-5.5, 5.5, 6), np.linspace(-5.5, 5.5, 6))
            g_pts = []
            for dx, dy in zip(gx.ravel(), gy.ravel()):
                if dx * dx + dy * dy < 1.5:
                    continue
                gz = slope_z(pos[i, 0] + dx, pos[i, 1] + dy)
                g_pts.append((dx, dy, gz - pos[i, 2]))
            g_arr = np.array(g_pts, dtype=float)
            lidars.append(np.vstack([t_pts, g_arr]) if len(t_pts) > 0 else g_arr)

        grounds = estimate_per_uav_ground(pos, quats, lidars, grounds, dt=dt)
        goals = [np.array([goals_xy[i][0], goals_xy[i][1], grounds[i] + 2.0], dtype=float) for i in range(3)]
        cmd, info = compute_independent_safe_cmd(
            pos, vel, quats, lidars, goals, v_max=1.6, r_obs_safe=0.85, r_uav_safe=1.65,
            z_min=[g + 1.1 for g in grounds], z_max=[g + 3.2 for g in grounds],
        )
        vel = vel + (dt / tau) * (cmd - vel)
        pos = pos + dt * vel

        min_uav_d = min(min_uav_d, info["min_uav_dist"])
        for i in range(3):
            agl = pos[i, 2] - slope_z(pos[i, 0], pos[i, 1])
            min_agl = min(min_agl, agl)
            max_agl = max(max_agl, agl)
            for tx, ty, tr in trunks:
                min_trunk_clear = min(min_trunk_clear, math.hypot(pos[i, 0] - tx, pos[i, 1] - ty) - tr)

    assert min_trunk_clear > 0.50, f"Independent safe flight trunk risk: {min_trunk_clear:.3f}m"
    assert min_uav_d > 1.50, f"Independent crossing UAV risk: {min_uav_d:.3f}m"
    assert 1.0 <= min_agl and max_agl <= 3.4, f"Under-canopy AGL breached: [{min_agl:.2f}, {max_agl:.2f}]m"

    # 4. CollisionReportTracker Markdown + CSV generation
    tracker = CollisionReportTracker(namespaces=("uav1", "uav2", "uav3"), near_obs_m=0.70, near_uav_m=1.55)
    tracker.update_tick(1.0, pos, grounds, [0.58, 1.9, 2.2], [3.5, 3.5, 3.5], phase="EXPLORE", targets=["f1", "f2", "f3"])
    tracker.update_tick(1.5, pos, grounds, [0.52, 1.8, 2.1], [3.5, 1.42, 1.42], phase="EXPLORE", targets=["f1", "f2", "f3"])
    tracker.update_tick(2.0, pos, grounds, [1.5, 1.9, 2.2], [3.5, 2.8, 2.8], phase="SCAN", targets=["T03-S00", "T04-S01", "T05-S03"])
    tracker.add_collision(
        {"uav": "uav1", "object_name": "PineTree_17", "pos": [6.1, 1.2, 2.1], "speed_mps": 0.85, "penetration_depth": 0.042},
        elapsed_sec=2.3,
        phase="SCAN",
        target="T03-S00",
    )
    with tempfile.TemporaryDirectory() as tmp:
        md_p = os.path.join(tmp, "collision_report.md")
        csv_p = os.path.join(tmp, "collision_events.csv")
        md_txt = tracker.save_reports(
            md_p, csv_p, run_duration_sec=120.5,
            tree_summary={"n_trees": 24, "n_done": 19, "mean_cov_joint": 0.86, "mean_cov_best_single": 0.61, "mean_synergy_gain": 0.25},
        )
        assert "AirSim 真实碰撞总次数：`1`" in md_txt
        assert "世界高度 Z 范围" in md_txt
        assert "PineTree_17" in md_txt
        assert "OBS_NEAR_MISS" in md_txt and "UAV_NEAR_MISS" in md_txt
        csv_lines = open(csv_p, encoding="utf-8-sig").read().splitlines()
        assert len(csv_lines) == 5, f"expected header + 1 collision + 3 near-miss episodes, got {len(csv_lines)}: {csv_lines}"

    print(
        f"M3 cooperative inspection & collision report OK: frontier_sep>={min(f_dists):.1f}m "
        f"vp_sep>={min(vp_dists):.1f}m clear={min_trunk_clear:.2f}m uav_d={min_uav_d:.2f}m "
        f"AGL=[{min_agl:.2f},{max_agl:.2f}]m"
    )


def test_m3_anti_ratchet_under_7deg_and_52deg_fov():
    """Regression test for the live-run GAP-0001 altitude-climb ratchet bug.

    Simulates flying over sloped terrain surrounded by dense pine trunks/low branches under BOTH:
      1) Symmetric -52° ~ +52° LiDAR FOV (fixed AirSim config: direct ground hits down to r=1.56m)
      2) Narrow -7° ~ +52° LiDAR FOV (worst-case GAP-0001: NO ground hits inside r<16m, ONLY trunk/branch points at uav_z-0.9m!)
    Verifies est_ground NEVER ratchets upward into the canopy in either case!
    """
    def slope_z(x, y):
        return -0.05 * x + 0.04 * y

    q_id = [(0.0, 0.0, 0.0, 1.0)]
    dt = 0.2

    for fov_lower_deg, use_global_hint in [(-52.0, False), (-7.0, False), (-7.0, True)]:
        g_est = [0.0]
        ux, uy = 0.0, 0.0
        uz = 2.0
        max_agl = 0.0
        min_agl = 99.0
        max_err = 0.0
        tan_lo = math.tan(math.radians(abs(fov_lower_deg)))

        for step in range(225):  # 45 seconds of flight
            ux = -0.15 * step  # climbs gentle slope (-33.7m -> true_g=+1.69m)
            uy = -0.08 * step
            true_g = slope_z(ux, uy)
            # Drone smoothly tracks g_est + 2.0m
            uz = uz + 0.25 * ((g_est[0] + 2.0) - uz)

            pts = []
            # Dense surrounding pine trunk/branch returns at uav_z - 0.85m..+1.5m within r=2..8m
            for ang in np.linspace(0.0, 2.0 * math.pi, 18, endpoint=False):
                for rr in (3.0, 5.5):
                    for dz in (-0.90, -0.50, 0.20, 1.20):
                        if dz >= -rr * tan_lo:
                            pts.append((rr * math.cos(ang), rr * math.sin(ang), dz))
            # True ground points only where downward ray angle >= -fov_lower_deg
            gx, gy = np.meshgrid(np.linspace(-16.0, 16.0, 17), np.linspace(-16.0, 16.0, 17))
            for dx, dy in zip(gx.ravel(), gy.ravel()):
                r_xy = math.hypot(dx, dy)
                if r_xy < 1.2 or r_xy > 16.5:
                    continue
                dz_g = slope_z(ux + dx, uy + dy) - uz
                if dz_g >= -r_xy * tan_lo:  # strictly respects sensor VerticalFOVLower!
                    pts.append((dx, dy, dz_g))

            pos = np.array([[ux, uy, uz]], dtype=float)
            hints = [true_g] if use_global_hint else None
            g_est = estimate_per_uav_ground(pos, q_id, [np.array(pts, dtype=float)], g_est, dt=dt, global_ground_hints=hints)
            agl = uz - true_g
            max_agl = max(max_agl, agl)
            min_agl = min(min_agl, agl)
            max_err = max(max_err, abs(g_est[0] - true_g))

        print(
            f"Anti-ratchet FOV={fov_lower_deg:+.0f}deg hint={use_global_hint}: "
            f"final_g={g_est[0]:.2f}m (true={true_g:.2f}m) max_err={max_err:.2f}m AGL=[{min_agl:.2f},{max_agl:.2f}]m"
        )
        assert max_agl < 2.85, f"ALTITUDE RATCHET DETECTED (FOV={fov_lower_deg}, hint={use_global_hint}): max_agl={max_agl:.2f}m!"
        assert min_agl > 1.20, f"Too low under slope (FOV={fov_lower_deg}): min_agl={min_agl:.2f}m!"

    # Also verify sample_ground_z_from_grid smooth 3x3 lookup
    ggrid = {(0, 0): 1.0, (1, 0): 1.2, (0, 1): 1.1, (1, 1): 5.0}  # (1,1) is elevated outlier
    gz_s, found = sample_ground_z_from_grid(1.0, 1.0, ggrid, fallback_z=0.0, cell_size=2.0)
    assert found and 1.0 <= gz_s <= 1.25, f"sample_ground_z_from_grid failed outlier resistance: {gz_s}"


if __name__ == "__main__":
    test_spawn_and_roundtrip()
    test_quaternion_yaw_sign()
    test_open_space_moving_formation()
    test_dense_forest_avoidance_and_recovery()
    test_voxel_fusion_map_and_pcd()
    test_m2_synthetic_calibration_and_synergy()
    test_m2_real_pcd_if_present()
    test_fullmap_snake_and_sloped_terrain_follow()
    test_m3_cooperative_tree_inspection_and_collision_report()
    test_m3_anti_ratchet_under_7deg_and_52deg_fov()
    print("ALL M1+M2+M3 OFFLINE TESTS PASSED")
