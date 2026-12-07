#!/usr/bin/env python3
"""3-UAV Cooperative Under-Canopy Forest Inspection Node (EXPLORE -> SCAN -> RTH).

Replaces blind high-altitude or snake scanning with the real forestry inspection paradigm
(extending tree_scan_manager & KB_forest.md to 3 cooperative UAVs):
  - Strictly under-canopy flight (per-UAV terrain-following AGL = 2.0 m, clamped to [1.1, 3.2] m AGL)
  - Phase 1 EXPLORE: 3 UAVs fan out to mutually exclusive under-canopy exploration frontiers
  - Phase 2 SCAN:    3 UAVs cooperatively complete missing (theta, z) tree-trunk sectors via
                     KB_forest.md Eq. (3) (marginal gain * closing weight / cost) with mutual exclusion
  - Phase 3 RTH:     Under-canopy safe return home
  - Full real-time & post-run Collision + Near-Miss Report (printed to terminal + saved .md & .csv)
"""
import argparse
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
import rospy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, Header, String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from airsim_rpc import quat_to_yaw_rad
from sim_realism import BatteryModel
from swarm_forest_core import sample_ground_z_from_grid
from swarm_inspection_planner import CollisionReportTracker, MultiUavTreeInspectionPlanner
from swarm_safety_core import LocalObstacleMemory, compute_independent_safe_cmd, estimate_per_uav_ground


def _wrap_angle(rad):
    return (rad + math.pi) % (2.0 * math.pi) - math.pi

UAV_COLORS = [
    (1.0, 0.25, 0.25, 0.95),
    (0.2, 0.90, 0.35, 0.95),
    (0.25, 0.60, 1.0, 0.95),
]


def parse_pointcloud2_xyz(msg):
    n_pts = msg.width * msg.height
    if n_pts <= 0 or not msg.data:
        return None
    step_f = msg.point_step // 4
    arr = np.frombuffer(msg.data, dtype="<f4")
    if step_f >= 3 and arr.size >= n_pts * step_f:
        return arr[: n_pts * step_f].reshape(n_pts, step_f)[:, :3].copy()
    return None


def build_inspector_markers(world_frame, positions, goals, assignments, info, bounds_xy, collisions, avg_z):
    stamp = rospy.Time.now()
    arr = MarkerArray()

    # Yellow inspection zone border
    x0, x1, y0, y1 = bounds_xy
    box = Marker()
    box.header = Header(stamp=stamp, frame_id=world_frame)
    box.ns = "inspect_bounds"
    box.id = 0
    box.type = Marker.LINE_STRIP
    box.action = Marker.ADD
    box.pose.orientation.w = 1.0
    box.scale.x = 0.20
    box.color = ColorRGBA(0.95, 0.90, 0.25, 0.65)
    box.points = [
        Point(x0, y0, avg_z),
        Point(x1, y0, avg_z),
        Point(x1, y1, avg_z),
        Point(x0, y1, avg_z),
        Point(x0, y0, avg_z),
    ]
    arr.markers.append(box)

    avoid_vecs = info["avoid_vecs"]
    nearest_pts = info["nearest_obs_pts"]

    for i in range(len(positions)):
        p = positions[i]
        g = goals[i]
        col = ColorRGBA(*UAV_COLORS[i % len(UAV_COLORS)])

        # Line from UAV to its assigned target viewpoint
        ray = Marker()
        ray.header = Header(stamp=stamp, frame_id=world_frame)
        ray.ns = "assigned_target_ray"
        ray.id = i
        ray.type = Marker.LINE_LIST
        ray.action = Marker.ADD
        ray.pose.orientation.w = 1.0
        ray.scale.x = 0.08
        ray.color = col
        ray.points = [Point(p[0], p[1], p[2]), Point(g[0], g[1], g[2])]
        arr.markers.append(ray)

        # Target viewpoint sphere
        tgt = Marker()
        tgt.header = Header(stamp=stamp, frame_id=world_frame)
        tgt.ns = "assigned_target_pt"
        tgt.id = i
        tgt.type = Marker.SPHERE
        tgt.action = Marker.ADD
        tgt.pose.position.x, tgt.pose.position.y, tgt.pose.position.z = float(g[0]), float(g[1]), float(g[2])
        tgt.pose.orientation.w = 1.0
        tgt.scale.x = tgt.scale.y = tgt.scale.z = 0.45
        tgt.color = col
        arr.markers.append(tgt)

        # Orange avoidance arrow
        av = avoid_vecs[i]
        arrow = Marker()
        arrow.header = Header(stamp=stamp, frame_id=world_frame)
        arrow.ns = "avoid_force"
        arrow.id = i
        arrow.type = Marker.ARROW
        if float(np.linalg.norm(av)) > 0.08:
            arrow.action = Marker.ADD
            end = p + av * 1.4
            arrow.points = [Point(p[0], p[1], p[2]), Point(end[0], end[1], end[2])]
            arrow.scale.x = 0.08
            arrow.scale.y = 0.16
            arrow.scale.z = 0.22
            arrow.color = ColorRGBA(1.0, 0.45, 0.05, 0.95)
        else:
            arrow.action = Marker.DELETE
        arr.markers.append(arrow)

        # Nearest trunk line
        obs_l = Marker()
        obs_l.header = Header(stamp=stamp, frame_id=world_frame)
        obs_l.ns = "nearest_obs"
        obs_l.id = i
        obs_l.type = Marker.LINE_LIST
        pt = nearest_pts[i]
        if pt is not None:
            obs_l.action = Marker.ADD
            obs_l.points = [Point(p[0], p[1], p[2]), Point(pt[0], pt[1], pt[2])]
            obs_l.scale.x = 0.05
            obs_l.color = ColorRGBA(1.0, 0.15, 0.85, 0.90)
        else:
            obs_l.action = Marker.DELETE
        arr.markers.append(obs_l)

    # Bright red collision pins wherever any AirSim collision occurred
    for idx, c in enumerate(collisions[-30:]):
        cp = c["pos"]
        pin = Marker()
        pin.header = Header(stamp=stamp, frame_id=world_frame)
        pin.ns = "collision_pins"
        pin.id = idx
        pin.type = Marker.CUBE
        pin.action = Marker.ADD
        pin.pose.position.x, pin.pose.position.y, pin.pose.position.z = float(cp[0]), float(cp[1]), float(cp[2])
        pin.pose.orientation.w = 1.0
        pin.scale.x = pin.scale.y = pin.scale.z = 0.70
        pin.color = ColorRGBA(1.0, 0.05, 0.05, 1.0)
        arr.markers.append(pin)

    return arr


def main():
    ap = argparse.ArgumentParser(description="Single/Multi-UAV Under-Canopy Forest Inspection (EXPLORE -> SCAN -> RTH)")
    ap.add_argument("--uavs", type=str, default="uav1,uav2,uav3", help="Comma-separated UAV namespaces (e.g. uav1)")
    ap.add_argument("--xmin", type=float, default=-45.0, help="Inspection zone X min m (default: -45)")
    ap.add_argument("--xmax", type=float, default=40.0, help="Inspection zone X max m (default: 40)")
    ap.add_argument("--ymin", type=float, default=-30.0, help="Inspection zone Y min m (default: -30)")
    ap.add_argument("--ymax", type=float, default=45.0, help="Inspection zone Y max m (default: 45)")
    ap.add_argument("--agl", type=float, default=2.0, help="Under-canopy flight height AGL m (default: 2.0)")
    ap.add_argument("--standoff", type=float, default=2.6, help="Viewpoint standoff distance from trunk m (default: 2.6)")
    ap.add_argument("--done-frac", type=float, default=0.95, help="2D (theta,z) completeness threshold (default: 0.95)")
    ap.add_argument("--yaw-kp", type=float, default=1.1, help="Active yaw tracking P gain (default: 1.1)")
    ap.add_argument("--yaw-max", type=float, default=0.95, help="Max yaw rate rad/s (default: 0.95)")
    ap.add_argument("--explore-sec", type=float, default=90.0, help="Max EXPLORE duration before SCAN s (default: 90)")
    ap.add_argument("--scan-sec", type=float, default=180.0, help="Max SCAN tree-completion duration s (default: 180)")
    ap.add_argument("--vmax", type=float, default=1.7, help="Per-UAV max speed m/s (default: 1.7)")
    ap.add_argument("--obs-safe", type=float, default=0.85, help="Hard obstacle safety radius m (default: 0.85)")
    ap.add_argument("--uav-safe", type=float, default=1.65, help="Hard inter-UAV safety distance m (default: 1.65)")
    ap.add_argument("--goal-timeout", type=float, default=18.0, help="Base timeout per viewpoint s (default: 18)")
    ap.add_argument("--battery-sec", type=float, default=0.0, help="Simulated battery endurance s (0=disabled, e.g. 900)")
    ap.add_argument("--battery-rth-pct", type=float, default=25.0, help="Force RTH when battery <= pct (default: 25)")
    ap.add_argument("--stop-cov", type=float, default=0.95, help="Stop & RTH when mean 2D coverage >= val (0=disabled, default: 0.95)")
    ap.add_argument("--stop-done-ratio", type=float, default=0.90, help="Stop & RTH when done_trees/confirmed >= val (0=disabled, default: 0.90)")
    ap.add_argument("--stop-min-sec", type=float, default=180.0, help="Min mission duration s before empty queue can stop (default: 180)")
    ap.add_argument("--stop-max-sec", type=float, default=900.0, help="Hard max total mission duration s before RTH (0=unlimited, default: 900)")
    ap.add_argument("--stop-explore-frac", type=float, default=0.85, help="Explored area fraction to leave EXPLORE (default: 0.85)")
    ap.add_argument("--no-takeoff", action="store_true", help="Skip /swarm/takeoff")
    ap.add_argument("--land", action="store_true", help="Call /swarm/land after RTH")
    ap.add_argument("--save-map", action="store_true", help="Call /swarm/save_map after mission")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("swarm_tree_inspector")
    namespaces = [s.strip() for s in args.uavs.split(",") if s.strip()] or ["uav1"]
    n = len(namespaces)
    world_frame = "world"
    bounds = (args.xmin, args.xmax, args.ymin, args.ymax)
    home_xy = [(0.0, 0.0) for _ in range(n)]

    lock = threading.Lock()
    pos_map = {ns: None for ns in namespaces}
    vel_map = {ns: np.zeros(3, dtype=float) for ns in namespaces}
    quat_map = {ns: (0.0, 0.0, 0.0, 1.0) for ns in namespaces}
    lidar_map = {ns: None for ns in namespaces}
    lidar_stamp = {ns: 0.0 for ns in namespaces}
    latest_trees = []
    latest_occ_cells = []
    latest_occ_res = [0.5]
    latest_summary = {}
    latest_gnd_grid = {}
    latest_gnd_meta = [2.0, -0.3]  # [cell_size, fallback_z]
    phase_ref = ["INIT"]
    active_labels = [""] * n
    t_mission_start = [None]

    tracker = CollisionReportTracker(namespaces=namespaces, near_obs_m=0.70, near_uav_m=1.55)
    planner = MultiUavTreeInspectionPlanner(
        n_uavs=n,
        bounds=bounds,
        cell_size=2.0,
        vis_radius=12.0,
        view_standoff=args.standoff,
        gain_close=2.5,
        cost_switch=5.0,
        min_frontier_sep=14.0,
        min_viewpoint_sep=3.0,
        max_tries=2,
        done_frac=args.done_frac,
    )

    def make_odom_cb(ns):
        def cb(msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            with lock:
                pos_map[ns] = np.array([p.x, p.y, p.z], dtype=float)
                quat_map[ns] = (float(q.x), float(q.y), float(q.z), float(q.w))
                vel_map[ns] = np.array([v.x, v.y, v.z], dtype=float)
        return cb

    def make_lidar_cb(ns):
        def cb(msg):
            pts = parse_pointcloud2_xyz(msg)
            if pts is not None:
                with lock:
                    lidar_map[ns] = pts
                    lidar_stamp[ns] = time.monotonic()
        return cb

    def on_trees_json(msg):
        try:
            d = json.loads(msg.data)
            gm = d.get("ground_map")
            with lock:
                latest_trees[:] = d.get("trees", [])
                latest_occ_cells[:] = d.get("occ_cells_1m", [])
                latest_occ_res[0] = float(d.get("occ_res", 1.0))
                latest_summary.clear()
                latest_summary.update(d.get("summary", {}))
                if isinstance(gm, dict) and gm.get("cells"):
                    latest_gnd_grid.clear()
                    for gx, gy, gz in gm["cells"]:
                        latest_gnd_grid[(int(gx), int(gy))] = float(gz)
                    latest_gnd_meta[0] = float(gm.get("cell_size", 2.0))
                    latest_gnd_meta[1] = float(gm.get("fallback_z", -0.3))
        except Exception:
            pass

    def on_collision_event(msg):
        try:
            evt = json.loads(msg.data)
            with lock:
                if t_mission_start[0] is None:
                    return  # Ignore pre-takeoff ground pad contacts during INIT
                t_el = time.monotonic() - t_mission_start[0]
                uav_name = str(evt.get("uav", ""))
                u_idx = namespaces.index(uav_name) if uav_name in namespaces else 0
                rec = tracker.add_collision(evt, t_el, phase=phase_ref[0], target=active_labels[u_idx])
            p = rec["pos"]
            rospy.logerr(
                "[COLLISION ALERT #%d] t=%.1fs | %s 碰撞 '%s' @ (%.2f,%.2f,%.2f) | 速度=%.2fm/s | 穿透=%.3fm | 阶段=%s (%s)",
                len(tracker.collisions),
                rec["t_sec"],
                rec["uav"],
                rec["object_name"] or "unknown",
                p[0],
                p[1],
                p[2],
                rec["speed_mps"],
                rec["penetration_depth"],
                rec["phase"],
                rec["target"],
            )
        except Exception:
            pass

    for ns in namespaces:
        rospy.Subscriber(f"/{ns}/odom", Odometry, make_odom_cb(ns), queue_size=5)
        rospy.Subscriber(f"/{ns}/lidar", PointCloud2, make_lidar_cb(ns), queue_size=1)
    rospy.Subscriber("/swarm/trees_json", String, on_trees_json, queue_size=2)
    rospy.Subscriber("/swarm/collision_events", String, on_collision_event, queue_size=50)

    pubs = [rospy.Publisher(f"/{ns}/cmd_vel", Twist, queue_size=3) for ns in namespaces]
    marker_pub = rospy.Publisher("/swarm/avoid_markers", MarkerArray, queue_size=5)
    occ_pub = rospy.Publisher("/swarm/occluded_patches", String, queue_size=2)

    stop_requested = [False]

    def on_stop_srv(_req):
        stop_requested[0] = True
        rospy.logwarn("[swarm_scan] 收到 /swarm/stop 指令 -> 立即切换 RTH 安全返航并保存地图")
        return TriggerResponse(success=True, message="Stop requested -> switching to RTH")

    rospy.Service("/swarm/stop", Trigger, on_stop_srv)

    rospy.loginfo("Waiting for odom on %s ...", namespaces)
    t_wait = time.monotonic()
    while not rospy.is_shutdown():
        with lock:
            ready = all(pos_map[ns] is not None for ns in namespaces)
        if ready:
            with lock:
                home_xy = [(float(pos_map[ns][0]), float(pos_map[ns][1])) for ns in namespaces]
            break
        if time.monotonic() - t_wait > 15.0:
            rospy.logerr("Timed out waiting for odom on %s.", namespaces)
            return
        time.sleep(0.2)

    if not args.no_takeoff:
        rospy.loginfo("Calling /swarm/takeoff ...")
        rospy.wait_for_service("/swarm/takeoff", timeout=10.0)
        resp = rospy.ServiceProxy("/swarm/takeoff", Trigger)()
        rospy.loginfo("takeoff -> success=%s msg=%s", resp.success, resp.message)
        if not resp.success:
            return
        time.sleep(1.5)

    t_start = time.monotonic()
    t_mission_start[0] = t_start
    t_prev = t_start
    phase = "EXPLORE"
    phase_ref[0] = phase
    t_scan_start = None
    t_rth_start = None

    # Per-UAV goal tracking timers & 360-deg obstacle sensor memory (covers -22.5deg MID-360S FOV)
    goal_start_t = [t_start] * n
    goal_init_dist = [0.0] * n
    goal_dwell_start = [None] * n
    stuck_ref_pos = [None] * n
    stuck_ref_t = [t_start] * n
    obs_mems = [LocalObstacleMemory(voxel_size=0.20, ttl_sec=8.0, keep_radius=6.5) for _ in range(n)]
    tan_signs = [0] * n
    battery = BatteryModel(full_sec=args.battery_sec, rth_pct=args.battery_rth_pct)
    batt_pct = 100.0
    v_smooth = [np.zeros(3, dtype=float) for _ in range(n)]
    yaw_face_tree = [False] * n
    grounds = [-0.3] * n
    goals = [np.array([home_xy[i][0], home_xy[i][1], args.agl], dtype=float) for i in range(n)]

    rospy.loginfo(
        "[swarm_scan] 启动林下巡检 (%d机) | 区域 X=[%.0f,%.0f] Y=[%.0f,%.0f] | AGL=%.1fm | "
        "EXPLORE %.0fs -> SCAN %.0fs -> RTH | STOP: cov>=%.0f%% done>=%.0f%% min=%.0fs max=%.0fs explore>=%.0f%%",
        n,
        args.xmin,
        args.xmax,
        args.ymin,
        args.ymax,
        args.agl,
        args.explore_sec,
        args.scan_sec,
        args.stop_cov * 100.0,
        args.stop_done_ratio * 100.0,
        args.stop_min_sec,
        args.stop_max_sec,
        args.stop_explore_frac * 100.0,
    )

    rate = rospy.Rate(15.0)
    last_plan = -1.0
    last_log = -3.0
    last_marker = -1.0

    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            dt = min(max(now - t_prev, 0.01), 0.2)
            t_prev = now
            elapsed = now - t_start

            with lock:
                positions = np.vstack([pos_map[ns] for ns in namespaces])
                velocities = np.vstack([vel_map[ns] for ns in namespaces])
                quats = [quat_map[ns] for ns in namespaces]
                lidars = [lidar_map[ns] if (now - lidar_stamp[ns]) < 1.5 else None for ns in namespaces]
                trees = list(latest_trees)
                occ_cells_snap = list(latest_occ_cells)
                occ_res_snap = float(latest_occ_res[0])
                summ = dict(latest_summary)
                gnd_grid_snap = dict(latest_gnd_grid)
                gnd_cell, gnd_fb = latest_gnd_meta[0], latest_gnd_meta[1]

            # Per-UAV independent terrain-following anchored by fused global ground grid (ZERO climb ratchet!)
            gnd_hints = []
            for i in range(n):
                gz_h, found = sample_ground_z_from_grid(
                    positions[i, 0], positions[i, 1], gnd_grid_snap, gnd_fb, gnd_cell
                )
                gnd_hints.append(gz_h if found else None)
            grounds = estimate_per_uav_ground(
                positions, quats, lidars, grounds, dt=dt, max_descent_rate=1.35, global_ground_hints=gnd_hints
            )
            audit_grounds = [gnd_hints[i] if gnd_hints[i] is not None else grounds[i] for i in range(n)]
            z_lo = [min(grounds[i], audit_grounds[i]) + 1.15 for i in range(n)]
            # Hard under-canopy ceiling anchored to lower of local/global ground -> never enters pine branches!
            z_hi = [min(grounds[i], audit_grounds[i]) + 2.65 for i in range(n)]

            # Update rolling 3D obstacle memory so tilted MID-360S has full 360-deg obstacle awareness
            fused_lidars = []
            for i in range(n):
                obs_mems[i].update(lidars[i], positions[i], quats[i], now, r_min=0.22, r_max=6.0)
                mem_pts = obs_mems[i].get_local_points(positions[i], quats[i], max_dist=3.0)
                if lidars[i] is not None and len(lidars[i]) > 0 and len(mem_pts) > 0:
                    fused_lidars.append(np.vstack([lidars[i][:, :3], mem_pts]))
                elif lidars[i] is not None and len(lidars[i]) > 0:
                    fused_lidars.append(lidars[i][:, :3])
                elif len(mem_pts) > 0:
                    fused_lidars.append(mem_pts)
                else:
                    fused_lidars.append(None)

            # Update battery endurance tracker (forces RTH at <= battery_rth_pct when enabled)
            spd0 = float(np.linalg.norm(velocities[0])) if n > 0 else 0.0
            vz0 = float(velocities[0, 2]) if n > 0 else 0.0
            batt_pct, batt_low = battery.update(now, speed_mps=spd0, vz_mps=vz0)
            if batt_low and phase in ("EXPLORE", "SCAN"):
                phase = "RTH"
                phase_ref[0] = phase
                t_rth_start = now
                rospy.logwarn("[swarm_scan] 电量低 (%.1f%% <= %.0f%%) -> 强制切换到 RTH 安全返航!", batt_pct, args.battery_rth_pct)

            # Explicit STOP criteria check (manual /swarm/stop, max time, target coverage/done-ratio)
            if phase in ("EXPLORE", "SCAN"):
                n_conf = max(0, int(summ.get("n_confirmed", summ.get("n_trees", len(trees)))))
                n_done_cur = int(summ.get("n_done", 0))
                cov_raw_cur = float(summ.get("mean_cov_2d_raw", summ.get("mean_cov_joint", 0.0)))
                done_ratio_cur = (float(n_done_cur) / float(n_conf)) if n_conf > 0 else 0.0
                stop_reason = None
                if stop_requested[0]:
                    stop_reason = "收到 /swarm/stop 手动停止指令"
                elif args.stop_max_sec > 0.0 and elapsed >= args.stop_max_sec:
                    stop_reason = f"达到最长任务时长 ({elapsed:.0f}s >= {args.stop_max_sec:.0f}s)"
                elif args.stop_cov > 0.0 and n_conf >= 5 and elapsed >= 30.0 and cov_raw_cur >= args.stop_cov:
                    stop_reason = f"平均 2D 覆盖率达标 ({cov_raw_cur*100:.1f}% >= {args.stop_cov*100:.0f}%)"
                elif args.stop_done_ratio > 0.0 and n_conf >= 5 and elapsed >= 30.0 and done_ratio_cur >= args.stop_done_ratio:
                    stop_reason = f"树干达标率达标 ({n_done_cur}/{n_conf}={done_ratio_cur*100:.1f}% >= {args.stop_done_ratio*100:.0f}%)"
                if stop_reason is not None:
                    phase = "RTH"
                    phase_ref[0] = phase
                    t_rth_start = now
                    rospy.logwarn("[swarm_scan] STOP 条件触发: %s -> 切换到 RTH 安全返航!", stop_reason)

            # Replan / check arrivals at 2 Hz
            if now - last_plan >= 0.5:
                last_plan = now
                planner.update_exploration(positions, trees)

                # Phase transitions
                if phase == "EXPLORE":
                    if elapsed >= args.explore_sec or planner.explored_fraction() >= args.stop_explore_frac:
                        phase = "SCAN"
                        phase_ref[0] = phase
                        t_scan_start = now
                        for i in range(n):
                            planner.mark_assignment_done(i)
                        rospy.logwarn(
                            "[swarm_scan] 切换到 SCAN（林下补扫阶段）| 已探明 %.0f%% | 发现树 %d 棵，达标 %d 棵",
                            planner.explored_fraction() * 100.0,
                            summ.get("n_trees", len(trees)),
                            summ.get("n_done", 0),
                        )
                elif phase == "SCAN":
                    if args.scan_sec > 0.0 and (now - t_scan_start) >= args.scan_sec:
                        phase = "RTH"
                        phase_ref[0] = phase
                        t_rth_start = now
                        rospy.logwarn("[swarm_scan] 补扫时长到 -> 切换到 RTH（林下安全返航）")

                # Check per-UAV arrival, dwell, timeout, or stuck
                for i in range(n):
                    a = planner.assignments[i]
                    if phase in ("EXPLORE", "SCAN") and a is not None:
                        d_goal = math.hypot(positions[i, 0] - a["x"], positions[i, 1] - a["y"])
                        # Stuck check
                        if stuck_ref_pos[i] is None:
                            stuck_ref_pos[i] = positions[i, :2].copy()
                            stuck_ref_t[i] = now
                        elif math.hypot(positions[i, 0] - stuck_ref_pos[i][0], positions[i, 1] - stuck_ref_pos[i][1]) > 0.6:
                            stuck_ref_pos[i] = positions[i, :2].copy()
                            stuck_ref_t[i] = now

                        arrived_r = 2.0 if a["kind"] in ("EXPLORE", "BRIDGE") else 1.2
                        eff_timeout = max(args.goal_timeout, goal_init_dist[i] / max(0.45, 0.40 * args.vmax) + 10.0)
                        if d_goal <= arrived_r:
                            if a["kind"] == "EXPLORE":
                                planner.mark_assignment_done(i)
                                goal_dwell_start[i] = None
                                goal_start_t[i] = now
                                stuck_ref_t[i] = now
                            elif a["kind"] == "BRIDGE":
                                # Dwell 1.8s facing the deferred region so LiDAR scans across the gap & opens route!
                                if goal_dwell_start[i] is None:
                                    goal_dwell_start[i] = now
                                elif (now - goal_dwell_start[i]) >= 1.8:
                                    planner.defer_assignment(i)
                                    goal_dwell_start[i] = None
                                    goal_start_t[i] = now
                                    stuck_ref_t[i] = now
                            else:
                                if goal_dwell_start[i] is None:
                                    goal_dwell_start[i] = now
                                elif (now - goal_dwell_start[i]) >= 2.2:
                                    # Arrived at viewpoint and still no progress -> mark physically occluded
                                    planner.mark_assignment_failed(i, mark_occluded=True)
                                    goal_dwell_start[i] = None
                                    goal_start_t[i] = now
                                    stuck_ref_t[i] = now
                        elif (now - goal_start_t[i]) > eff_timeout or (now - stuck_ref_t[i]) > 7.5:
                            rospy.logwarn(
                                "[swarm_scan] %s 目标 %s 超时/受阻（距 %.1fm，限时 %.0fs），跳过换下一目标",
                                namespaces[i],
                                a["label"],
                                d_goal,
                                eff_timeout,
                            )
                            # Transit timeout/blockage MUST NOT mark target as physically occluded!
                            planner.mark_assignment_failed(i, mark_occluded=(d_goal <= 2.2))
                            goal_dwell_start[i] = None
                            goal_start_t[i] = now
                            stuck_ref_t[i] = now
                            stuck_ref_pos[i] = positions[i, :2].copy()

                # Assign new mutually exclusive targets (verified clear of trees AND real LiDAR foliage!)
                prev_labels = list(active_labels)
                if phase == "EXPLORE":
                    planner.assign_explore_frontiers(positions, trees, occ_cells=occ_cells_snap, occ_res=occ_res_snap)
                    # If no frontier left for any drone, immediately transition to SCAN
                    if all(a is None for a in planner.assignments) and elapsed > 10.0:
                        phase = "SCAN"
                        phase_ref[0] = phase
                        t_scan_start = now
                        rospy.logwarn("[swarm_scan] 林下前沿已清空 -> 切换到 SCAN 绕树补扫")
                if phase == "SCAN":
                    planner.assign_tree_scan_targets(positions, trees, occ_cells=occ_cells_snap, occ_res=occ_res_snap)
                    if all(a is None for a in planner.assignments) and (now - t_scan_start) > 8.0:
                        n_unfinished = sum(1 for tr in trees if not tr.get("done", False))
                        if elapsed < args.stop_min_sec and (n_unfinished > 0 or planner.explored_fraction() < args.stop_explore_frac):
                            rospy.logwarn(
                                "[swarm_scan] 当前队列暂时清空，但未满 stop_min_sec (%.0fs/%.0fs) 且仍有 %d 棵未达标/预存树 -> 重置重试状态继续探索",
                                elapsed,
                                args.stop_min_sec,
                                n_unfinished,
                            )
                            planner.reset_retry_state()
                            if planner.explored_fraction() < args.stop_explore_frac:
                                phase = "EXPLORE"
                                phase_ref[0] = phase
                            else:
                                t_scan_start = now
                        else:
                            phase = "RTH"
                            phase_ref[0] = phase
                            t_rth_start = now
                            rospy.logwarn("[swarm_scan] 所有可达未达标树干扇区已处理 -> 切换到 RTH 返航")

                for i in range(n):
                    g_safe_ref = min(grounds[i], audit_grounds[i])
                    g_cur_hi = max(grounds[i], audit_grounds[i])
                    if phase == "RTH":
                        # Maximum-clearance corridor-centered A* home (fallback only if strictly sealed)
                        wx, wy = planner.plan_astar_lookahead(
                            positions[i, :2],
                            home_xy[i],
                            trees,
                            lookahead=3.2,
                            occ_cells_1m=occ_cells_snap,
                            occ_res=occ_res_snap,
                            hard_block=True,
                        )
                        if wx is None:
                            wx, wy = planner.plan_astar_lookahead(
                                positions[i, :2],
                                home_xy[i],
                                trees,
                                lookahead=3.2,
                                inflate=0.90,
                                occ_cells_1m=occ_cells_snap,
                                occ_res=occ_res_snap,
                                hard_block=False,
                            )
                        gz_h, found_h = sample_ground_z_from_grid(wx, wy, gnd_grid_snap, g_cur_hi, gnd_cell)
                        if not found_h:
                            gz_h = g_cur_hi
                        # Never dive below current terrain while flying over a hill toward lower ground!
                        target_z = float(np.clip(max(g_cur_hi, gz_h) + args.agl, g_safe_ref + 1.25, g_safe_ref + 2.55))
                        goals[i] = np.array([wx, wy, target_z], dtype=float)
                        active_labels[i] = "RTH_HOME"
                    else:
                        a = planner.assignments[i]
                        if a is not None:
                            # Hard-blocked maximum-clearance A*: if NO safe corridor exists, reject goal immediately!
                            wx, wy = planner.plan_astar_lookahead(
                                positions[i, :2],
                                (a["x"], a["y"]),
                                trees,
                                lookahead=3.2,
                                occ_cells_1m=occ_cells_snap,
                                occ_res=occ_res_snap,
                                hard_block=True,
                            )
                            if wx is None:
                                rospy.loginfo(
                                    "[swarm_scan] %s 目标 %s 暂不可达，预存待后续通道打开后激活",
                                    namespaces[i],
                                    a["label"],
                                )
                                planner.defer_assignment(i)
                                goal_dwell_start[i] = None
                                goals[i] = np.array(
                                    [positions[i, 0], positions[i, 1], float(np.clip(g_cur_hi + args.agl, g_safe_ref + 1.25, g_safe_ref + 2.50))],
                                    dtype=float,
                                )
                                active_labels[i] = "HOLD"
                                continue

                            gz_la, found_la = sample_ground_z_from_grid(wx, wy, gnd_grid_snap, g_cur_hi, gnd_cell)
                            if not found_la:
                                gz_la = g_cur_hi
                            desired_agl = float(a.get("target_agl", args.agl)) if a["kind"] == "SCAN" else args.agl
                            # Anchor Z to max(current ground, lookahead ground) so UAV never sags into hillsides
                            target_z = float(np.clip(max(g_cur_hi, gz_la) + desired_agl, g_safe_ref + 1.25, g_safe_ref + 2.55))
                            goals[i] = np.array([wx, wy, target_z], dtype=float)
                            active_labels[i] = a["label"]
                            if active_labels[i] != prev_labels[i]:
                                goal_start_t[i] = now
                                goal_init_dist[i] = math.hypot(positions[i, 0] - a["x"], positions[i, 1] - a["y"])
                                goal_dwell_start[i] = None
                                stuck_ref_pos[i] = positions[i, :2].copy()
                                stuck_ref_t[i] = now
                                if a["kind"] == "SCAN":
                                    rospy.loginfo(
                                        "[swarm_scan] %s -> 去 树%02d 扇区%02d 视点 (%.1f, %.1f, %.1f)，当前覆盖 %.0f%%",
                                        namespaces[i],
                                        a["tree_id"],
                                        a["sector"],
                                        a["x"],
                                        a["y"],
                                        target_z,
                                        a["tree_cov"] * 100.0,
                                    )
                                elif a["kind"] == "BRIDGE":
                                    rospy.logwarn(
                                        "[swarm_scan] %s -> 前往通道接力点 (%.1f, %.1f) 探明路径，以激活预存的 %d 棵树",
                                        namespaces[i],
                                        a["x"],
                                        a["y"],
                                        a.get("n_deferred", 0),
                                    )
                        else:
                            # Hold current safe under-canopy position while waiting
                            goals[i] = np.array(
                                [positions[i, 0], positions[i, 1], float(np.clip(g_cur_hi + args.agl, g_safe_ref + 1.25, g_safe_ref + 2.50))],
                                dtype=float,
                            )
                            active_labels[i] = "HOLD"

                if phase == "RTH":
                    d_homes = [math.hypot(positions[i, 0] - home_xy[i][0], positions[i, 1] - home_xy[i][1]) for i in range(n)]
                    if max(d_homes) < 1.5 or (t_rth_start is not None and (now - t_rth_start) > 180.0):
                        rospy.loginfo("[swarm_scan] 返航完成（最大距起点 %.2fm）", max(d_homes))
                        break

            # Single clean CBF safety filter (zero post-hoc L1/L2/L3 hacks: safety is enforced at planning + reference!)
            cmd, info = compute_independent_safe_cmd(
                positions=positions,
                velocities=velocities,
                quats=quats,
                lidar_list=fused_lidars,
                goals=goals,
                k_goal=0.90,
                v_max=args.vmax,
                r_obs_safe=args.obs_safe,
                r_obs_influence=2.60,
                r_uav_safe=args.uav_safe,
                z_min=z_lo,
                z_max=z_hi,
                z_band=1.05,
                r_lidar_min=0.22,
                tan_signs=tan_signs,
            )

            # Hard ROI boundary geofence: keep UAV strictly inside the exploration box
            bx0, bx1 = args.xmin + 0.5, args.xmax - 0.5
            by0, by1 = args.ymin + 0.5, args.ymax - 0.5
            for i in range(n):
                px_i, py_i = float(positions[i, 0]), float(positions[i, 1])
                if px_i > bx1:
                    cmd[i, 0] = min(cmd[i, 0], max(-0.85, -0.55 * (px_i - bx1)))
                elif px_i < bx0:
                    cmd[i, 0] = max(cmd[i, 0], min(0.85, 0.55 * (bx0 - px_i)))
                if py_i > by1:
                    cmd[i, 1] = min(cmd[i, 1], max(-0.85, -0.55 * (py_i - by1)))
                elif py_i < by0:
                    cmd[i, 1] = max(cmd[i, 1], min(0.85, 0.55 * (by0 - py_i)))

            occ_map = planner.export_occluded_map()
            if occ_map:
                occ_pub.publish(String(json.dumps({f"{k[0]},{k[1]}": v for k, v in occ_map.items()})))

            for i in range(n):
                cur_yaw = quat_to_yaw_rad(*quats[i])
                a = planner.assignments[i]
                raw_cmd = np.array([float(cmd[i, 0]), float(cmd[i, 1]), float(cmd[i, 2])], dtype=float)
                # Velocity damping eliminates wobble while keeping immediate braking if clearance tightens
                if info["obs_dists"][i] < args.obs_safe + 0.15:
                    v_smooth[i] = raw_cmd
                else:
                    v_smooth[i] = 0.45 * raw_cmd + 0.55 * v_smooth[i]
                vx, vy, vz = float(v_smooth[i][0]), float(v_smooth[i][1]), float(v_smooth[i][2])
                v_xy = math.hypot(vx, vy)

                # Hysteresis on SCAN yaw mode (<=2.0m lock onto tree, >=3.2m return to flight heading)
                d_to_scan = (
                    math.hypot(positions[i, 0] - a["x"], positions[i, 1] - a["y"])
                    if (phase == "SCAN" and a is not None and a["kind"] == "SCAN")
                    else 999.0
                )
                if d_to_scan <= 2.0:
                    yaw_face_tree[i] = True
                elif d_to_scan >= 3.2:
                    yaw_face_tree[i] = False

                target_yaw = None
                if yaw_face_tree[i] and phase == "SCAN" and a is not None and a["kind"] == "SCAN":
                    tx, ty = a["tree_xy"]
                    target_yaw = math.atan2(ty - positions[i, 1], tx - positions[i, 0])
                elif a is not None and a["kind"] == "BRIDGE" and math.hypot(positions[i, 0] - a["x"], positions[i, 1] - a["y"]) <= 2.4:
                    lx, ly = a["look_xy"]
                    target_yaw = math.atan2(ly - positions[i, 1], lx - positions[i, 0])
                elif v_xy > 0.20:
                    target_yaw = math.atan2(vy, vx)

                # Turn-before-fly: align forward-tilted MID-360S with velocity BEFORE accelerating so
                # the drone never flies sideways/backwards into its rear blind zone!
                if v_xy > 0.18 and not yaw_face_tree[i]:
                    move_ang = math.atan2(vy, vx)
                    ang_diff = abs(_wrap_angle(move_ang - cur_yaw))
                    if ang_diff > math.radians(45.0):
                        frac = min(1.0, (ang_diff - math.radians(45.0)) / math.radians(45.0))
                        scale = 1.0 - 0.90 * frac  # 1.0 @ 45deg -> 0.10 @ >=90deg
                        vx *= scale
                        vy *= scale
                        vx *= scale
                        vy *= scale

                tw = Twist()
                tw.linear.x, tw.linear.y, tw.linear.z = vx, vy, vz
                if target_yaw is not None:
                    yaw_err = _wrap_angle(target_yaw - cur_yaw)
                    # 4.5-deg deadband prevents tiny yaw micro-hunting
                    if abs(yaw_err) > 0.08:
                        tw.angular.z = float(np.clip(args.yaw_kp * yaw_err, -args.yaw_max, args.yaw_max))
                pubs[i].publish(tw)

            tracker.update_tick(
                elapsed_sec=elapsed,
                positions=positions,
                grounds=audit_grounds,
                obs_dists=info["obs_dists"],
                pair_dists=info["per_uav_min_pair"],
                phase=phase,
                targets=active_labels,
            )

            if elapsed - last_marker >= 0.15:
                last_marker = elapsed
                avg_z = float(np.mean(positions[:, 2]))
                marker_pub.publish(
                    build_inspector_markers(
                        world_frame, positions, goals, planner.assignments, info, bounds, tracker.collisions, avg_z
                    )
                )

            if elapsed - last_log >= 3.0:
                last_log = elapsed
                z_str = ",".join(f"{positions[i, 2]:.1f}" for i in range(n))
                lbl_str = ", ".join(active_labels)
                rospy.loginfo(
                    "[swarm_scan] %-7s t=%4.0fs | 探索=%3.0f%% | 树=%d(确%d) 达标=%d 预存=%d 平均=%.1f%%(原%.1f%% 细%.1f%%) | "
                    "Z=[%s] | 目标=[%s] | 碰撞=%d 险情=%d",
                    phase,
                    elapsed,
                    planner.explored_fraction() * 100.0,
                    summ.get("n_trees", len(trees)),
                    summ.get("n_confirmed", summ.get("n_trees", len(trees))),
                    summ.get("n_done", 0),
                    len(planner.deferred_tree_keys),
                    summ.get("mean_cov_joint", 0.0) * 100.0,
                    summ.get("mean_cov_2d_raw", summ.get("mean_cov_joint", 0.0)) * 100.0,
                    summ.get("mean_cov_fine", 0.0) * 100.0,
                    z_str,
                    lbl_str,
                    len(tracker.collisions),
                    len(tracker.near_misses),
                )

            rate.sleep()
    finally:
        zero = Twist()
        for _ in range(3):
            for p in pubs:
                p.publish(zero)
            time.sleep(0.05)

        run_dur = time.monotonic() - t_start
        out_dir = os.path.expanduser("~/swarm_ws/output")
        ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        md_path = os.path.join(out_dir, f"collision_report_{ts}.md")
        csv_path = os.path.join(out_dir, f"collision_events_{ts}.csv")
        with lock:
            final_summ = dict(latest_summary)
        report_md = tracker.save_reports(md_path, csv_path, run_dur, tree_summary=final_summ)
        print("\n" + "=" * 72)
        print(report_md)
        print(f"报告已保存: {md_path}")
        print(f"事件表已保存: {csv_path}")
        print("=" * 72 + "\n")

    try:
        rospy.wait_for_service("/swarm/hover", timeout=3.0)
        rospy.ServiceProxy("/swarm/hover", Trigger)()
    except Exception:
        pass

    if args.save_map:
        try:
            rospy.wait_for_service("/swarm/save_map", timeout=15.0)
            resp = rospy.ServiceProxy("/swarm/save_map", Trigger)()
            rospy.loginfo("save_map -> success=%s msg=%s", resp.success, resp.message)
        except Exception as e:
            rospy.logwarn("save_map skipped: %s", e)

    if args.land:
        rospy.loginfo("Calling /swarm/land ...")
        rospy.wait_for_service("/swarm/land", timeout=5.0)
        resp = rospy.ServiceProxy("/swarm/land", Trigger)()
        rospy.loginfo("land -> success=%s msg=%s", resp.success, resp.message)


if __name__ == "__main__":
    main()
