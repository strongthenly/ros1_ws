#!/usr/bin/env python3
"""M2 Full-Map Safe Elastic Forest Patrol Controller (Terrain-Following + Live LiDAR Avoidance).

Modes:
  - fullmap (default): Boustrophedon (snake) patrol across the ENTIRE PineForest v5 map
                       (default X in [-80, 50] m, Y in [-35, 80] m, lane_step=18 m) with
                       real-time LiDAR terrain-following AGL so 3 UAVs climb/descend mountain
                       slopes safely without hitting the ground or canopy.
  - patrol           : Compact 2-lane quick test (0..fwd, width)
  - line             : Single straight line (0..fwd)

Visualizes in RViz (/swarm/avoid_markers):
  - Planned full-map patrol path & bounding box (cyan)
  - Virtual reference beacon r(t) (cyan cube)
  - Per-UAV orange avoidance vectors & purple nearest-trunk lines
"""
import argparse
import csv
import datetime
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
from std_msgs.msg import ColorRGBA, Header, Int32
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from swarm_safety_core import (
    build_fullmap_patrol_waypoints,
    compute_safe_formation_cmd,
    estimate_local_ground_from_lidars,
    formation_metrics,
    sample_polyline_reference,
    step_velocity_observer,
)


def parse_pointcloud2_xyz(msg):
    n_pts = msg.width * msg.height
    if n_pts <= 0 or not msg.data:
        return None
    if msg.point_step == 16 and not msg.is_bigendian:
        arr = np.frombuffer(msg.data, dtype="<f4")
        if arr.size >= n_pts * 4:
            return arr[: n_pts * 4].reshape(n_pts, 4)[:, :3].copy()
    step_f = msg.point_step // 4
    arr = np.frombuffer(msg.data, dtype="<f4")
    if step_f >= 3 and arr.size >= n_pts * step_f:
        return arr[: n_pts * step_f].reshape(n_pts, step_f)[:, :3].copy()
    return None


def build_avoid_markers(world_frame, positions, ref_pos, info, waypoints_xy, bounds_xy, ref_z):
    stamp = rospy.Time.now()
    arr = MarkerArray()

    # Planned patrol polyline
    if waypoints_xy and len(waypoints_xy) >= 2:
        plan_m = Marker()
        plan_m.header = Header(stamp=stamp, frame_id=world_frame)
        plan_m.ns = "patrol_plan"
        plan_m.id = 0
        plan_m.type = Marker.LINE_STRIP
        plan_m.action = Marker.ADD
        plan_m.pose.orientation.w = 1.0
        plan_m.scale.x = 0.14
        plan_m.color = ColorRGBA(0.15, 0.85, 0.95, 0.55)
        plan_m.points = [Point(float(x), float(y), float(ref_z)) for x, y in waypoints_xy]
        arr.markers.append(plan_m)

    # Full-map boundary box
    if bounds_xy is not None:
        x0, x1, y0, y1 = bounds_xy
        box_m = Marker()
        box_m.header = Header(stamp=stamp, frame_id=world_frame)
        box_m.ns = "patrol_bounds"
        box_m.id = 0
        box_m.type = Marker.LINE_STRIP
        box_m.action = Marker.ADD
        box_m.pose.orientation.w = 1.0
        box_m.scale.x = 0.22
        box_m.color = ColorRGBA(0.95, 0.90, 0.25, 0.70)
        box_m.points = [
            Point(x0, y0, ref_z),
            Point(x1, y0, ref_z),
            Point(x1, y1, ref_z),
            Point(x0, y1, ref_z),
            Point(x0, y0, ref_z),
        ]
        arr.markers.append(box_m)

    # Cyan cube marking virtual reference r(t)
    ref_m = Marker()
    ref_m.header = Header(stamp=stamp, frame_id=world_frame)
    ref_m.ns = "ref_beacon"
    ref_m.id = 0
    ref_m.type = Marker.CUBE
    ref_m.action = Marker.ADD
    ref_m.pose.position.x, ref_m.pose.position.y, ref_m.pose.position.z = (
        float(ref_pos[0]),
        float(ref_pos[1]),
        float(ref_pos[2]),
    )
    ref_m.pose.orientation.w = 1.0
    ref_m.scale.x = ref_m.scale.y = ref_m.scale.z = 0.55
    ref_m.color = ColorRGBA(0.2, 1.0, 0.9, 0.9)
    arr.markers.append(ref_m)

    avoid_vecs = info["avoid_vecs"]
    nearest_pts = info["nearest_obs_pts"]

    for i in range(len(positions)):
        p = positions[i]
        av = avoid_vecs[i]
        av_norm = float(np.linalg.norm(av))

        arrow = Marker()
        arrow.header = Header(stamp=stamp, frame_id=world_frame)
        arrow.ns = "avoid_force"
        arrow.id = i
        arrow.type = Marker.ARROW
        if av_norm > 0.08:
            arrow.action = Marker.ADD
            end = p + av * 1.4
            arrow.points = [Point(p[0], p[1], p[2]), Point(end[0], end[1], end[2])]
            arrow.scale.x = 0.09
            arrow.scale.y = 0.18
            arrow.scale.z = 0.25
            arrow.color = ColorRGBA(1.0, 0.45, 0.05, 0.95)
        else:
            arrow.action = Marker.DELETE
        arr.markers.append(arrow)

        obs_line = Marker()
        obs_line.header = Header(stamp=stamp, frame_id=world_frame)
        obs_line.ns = "nearest_obs"
        obs_line.id = i
        obs_line.type = Marker.LINE_LIST
        pt = nearest_pts[i]
        if pt is not None:
            obs_line.action = Marker.ADD
            obs_line.points = [Point(p[0], p[1], p[2]), Point(pt[0], pt[1], pt[2])]
            obs_line.scale.x = 0.06
            obs_line.color = ColorRGBA(1.0, 0.15, 0.85, 0.9)
        else:
            obs_line.action = Marker.DELETE
        arr.markers.append(obs_line)

    return arr


def main():
    ap = argparse.ArgumentParser(description="M2 Full-Map Safe Elastic Forest Patrol Controller")
    ap.add_argument("--mode", choices=["fullmap", "patrol", "line"], default="fullmap")
    # Full-map PineForest v5 core bounds (ROS world NWU, calibrated from trees_v5.csv + pad_v5.json)
    ap.add_argument("--xmin", type=float, default=-80.0, help="Full-map X min m (default: -80)")
    ap.add_argument("--xmax", type=float, default=50.0, help="Full-map X max m (default: 50)")
    ap.add_argument("--ymin", type=float, default=-35.0, help="Full-map Y min m (default: -35)")
    ap.add_argument("--ymax", type=float, default=80.0, help="Full-map Y max m (default: 80)")
    ap.add_argument("--lane-step", type=float, default=18.0, help="Snake patrol lane spacing m (default: 18)")
    ap.add_argument("--forward", type=float, default=18.0, help="Length m for small patrol/line modes")
    ap.add_argument("--width", type=float, default=7.0, help="Width m for small patrol mode")
    ap.add_argument("--agl", type=float, default=2.6, help="Target height above local terrain m (default: 2.6)")
    ap.add_argument("--fixed-z", action="store_true", help="Disable LiDAR terrain-following (use fixed world z=agl)")
    ap.add_argument("--speed", type=float, default=1.6, help="Reference patrol speed m/s (default: 1.6)")
    ap.add_argument("--vmax", type=float, default=2.6, help="Per-UAV max velocity cap m/s (default: 2.6)")
    ap.add_argument("--obs-safe", type=float, default=0.85, help="Hard obstacle safety radius m (default: 0.85)")
    ap.add_argument("--obs-inf", type=float, default=2.10, help="Obstacle influence radius m (default: 2.10)")
    ap.add_argument("--uav-safe", type=float, default=1.55, help="Hard inter-UAV safety distance m (default: 1.55)")
    ap.add_argument("--no-return-home", action="store_true", help="Do not return to (0,0) after last lane")
    ap.add_argument("--no-takeoff", action="store_true", help="Skip /swarm/takeoff service call")
    ap.add_argument("--land", action="store_true", help="Call /swarm/land after mission finishes")
    ap.add_argument("--save-map", action="store_true", help="Call /swarm/save_map after mission finishes")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("swarm_safe_controller")
    namespaces = ["uav1", "uav2", "uav3"]
    n = len(namespaces)
    world_frame = "world"

    lock = threading.Lock()
    pos_map = {ns: None for ns in namespaces}
    vel_map = {ns: np.zeros(3, dtype=float) for ns in namespaces}
    quat_map = {ns: (0.0, 0.0, 0.0, 1.0) for ns in namespaces}
    lidar_map = {ns: None for ns in namespaces}
    lidar_stamp = {ns: 0.0 for ns in namespaces}
    collision_count = [0]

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

    def on_collisions(msg):
        with lock:
            collision_count[0] = int(msg.data)

    for ns in namespaces:
        rospy.Subscriber(f"/{ns}/odom", Odometry, make_odom_cb(ns), queue_size=5)
        rospy.Subscriber(f"/{ns}/lidar", PointCloud2, make_lidar_cb(ns), queue_size=1)
    rospy.Subscriber("/swarm/collisions", Int32, on_collisions, queue_size=5)

    pubs = [rospy.Publisher(f"/{ns}/cmd_vel", Twist, queue_size=3) for ns in namespaces]
    marker_pub = rospy.Publisher("/swarm/avoid_markers", MarkerArray, queue_size=5)

    rospy.loginfo("Waiting for /uav1..3/odom ...")
    t_wait = time.monotonic()
    while not rospy.is_shutdown():
        with lock:
            ready = all(pos_map[ns] is not None for ns in namespaces)
        if ready:
            break
        if time.monotonic() - t_wait > 15.0:
            rospy.logerr("Timed out waiting for /uav1..3/odom.")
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

    # Build patrol waypoints
    if args.mode == "fullmap":
        waypoints_xy = build_fullmap_patrol_waypoints(
            x_min=args.xmin,
            x_max=args.xmax,
            y_min=args.ymin,
            y_max=args.ymax,
            lane_step=args.lane_step,
            start_xy=(0.0, 0.0),
            return_home=not args.no_return_home,
        )
        bounds_xy = (args.xmin, args.xmax, args.ymin, args.ymax)
    elif args.mode == "patrol":
        waypoints_xy = [
            (0.0, 0.0),
            (args.forward, 0.0),
            (args.forward, args.width),
            (0.0, args.width),
        ]
        bounds_xy = (0.0, args.forward, 0.0, args.width)
    else:
        waypoints_xy = [(0.0, 0.0), (args.forward, 0.0)]
        bounds_xy = None

    total_len = sum(
        math.hypot(waypoints_xy[i + 1][0] - waypoints_xy[i][0], waypoints_xy[i + 1][1] - waypoints_xy[i][1])
        for i in range(len(waypoints_xy) - 1)
    )

    offsets = np.array(
        [
            [1.8, 0.0, 0.0],    # uav1 (leader, pinned)
            [-1.2, -2.5, 0.0],  # uav2 (follower)
            [-1.2, 2.5, 0.0],   # uav3 (follower)
        ],
        dtype=float,
    )
    adj = np.array(
        [
            [0.0, 1.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 0.0],
        ],
        dtype=float,
    )
    pinning = np.array([1.0, 0.0, 0.0], dtype=float)
    v_hat = np.zeros((n, 3), dtype=float)

    out_dir = os.path.expanduser("~/swarm_ws/output")
    os.makedirs(out_dir, exist_ok=True)
    stamp_str = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(out_dir, f"patrol_run_{stamp_str}.csv")

    rospy.loginfo(
        "Full-Map Safe Forest Patrol: mode=%s waypoints=%d total_dist=%.0fm speed=%.2fm/s (ETA ~%.1f min) | "
        "terrain_follow=%s agl=%.1fm obs_safe=%.2fm",
        args.mode,
        len(waypoints_xy),
        total_len,
        args.speed,
        (total_len / max(args.speed, 0.2) + 14.0) / 60.0,
        not args.fixed_z,
        args.agl,
        args.obs_safe,
    )
    if bounds_xy is not None:
        rospy.loginfo(
            "Patrol area: X=[%.1f, %.1f] (%.0fm) x Y=[%.1f, %.1f] (%.0fm) lane_step=%.1fm",
            bounds_xy[0],
            bounds_xy[1],
            bounds_xy[1] - bounds_xy[0],
            bounds_xy[2],
            bounds_xy[3],
            bounds_xy[3] - bounds_xy[2],
            args.lane_step,
        )
    rospy.loginfo("Telemetry CSV -> %s", csv_path)

    rate = rospy.Rate(15.0)
    t_start = time.monotonic()
    t_prev = t_start
    last_log = -2.0
    last_marker = -1.0
    min_obs_all = float("inf")
    min_uav_all = float("inf")
    start_collisions = collision_count[0]
    smooth_ground_z = -0.3  # initial pad ground in ROS world NWU
    prev_ref_z = smooth_ground_z + args.agl

    with open(csv_path, "w", newline="", encoding="utf-8") as csv_f:
        writer = csv.writer(csv_f)
        writer.writerow(
            [
                "t_sec",
                "phase",
                "progress_pct",
                "ref_x",
                "ref_y",
                "ref_z",
                "ground_z",
                "max_track_err",
                "max_shape_err",
                "min_uav_dist",
                "min_obs_dist",
                "min_elastic_w",
                "new_collisions",
            ]
        )

        try:
            while not rospy.is_shutdown():
                now = time.monotonic()
                dt = min(max(now - t_prev, 0.01), 0.2)
                t_prev = now
                elapsed = now - t_start

                phase, ref_xy, v_ref_xy, prog, rem_s, done = sample_polyline_reference(
                    waypoints_xy, elapsed, args.speed, t_form=8.0, t_hold=6.0
                )
                if done:
                    break

                with lock:
                    positions = np.vstack([pos_map[ns] for ns in namespaces])
                    velocities = np.vstack([vel_map[ns] for ns in namespaces])
                    quats = [quat_map[ns] for ns in namespaces]
                    lidars = [
                        lidar_map[ns] if (now - lidar_stamp[ns]) < 1.5 else None for ns in namespaces
                    ]
                    new_col = collision_count[0] - start_collisions

                if args.fixed_z:
                    ref_z = args.agl
                    vz_ref = 0.0
                    z_lo = 1.2
                    z_hi = 6.0
                else:
                    smooth_ground_z = estimate_local_ground_from_lidars(
                        positions, quats, lidars, smooth_ground_z, dt=dt, max_xy=12.0, max_climb_rate=0.85
                    )
                    ref_z = smooth_ground_z + args.agl
                    vz_ref = float(np.clip((ref_z - prev_ref_z) / dt, -0.85, 0.85))
                    z_lo = smooth_ground_z + 1.2
                    z_hi = smooth_ground_z + 6.5
                prev_ref_z = ref_z

                ref_pos = np.array([ref_xy[0], ref_xy[1], ref_z], dtype=float)
                v_ref = np.array([v_ref_xy[0], v_ref_xy[1], vz_ref], dtype=float)
                v_hat = step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=3.0, beta=4.5)

                cmd, info = compute_safe_formation_cmd(
                    positions=positions,
                    velocities=velocities,
                    quats=quats,
                    lidar_list=lidars,
                    v_hat=v_hat,
                    offsets=offsets,
                    adj=adj,
                    pinning=pinning,
                    ref_pos=ref_pos,
                    v_max=args.vmax,
                    r_obs_safe=args.obs_safe,
                    r_obs_influence=args.obs_inf,
                    r_uav_safe=args.uav_safe,
                    z_min=z_lo,
                    z_max=z_hi,
                    r_lidar_min=0.35,
                )

                for i in range(n):
                    tw = Twist()
                    tw.linear.x, tw.linear.y, tw.linear.z = (
                        float(cmd[i, 0]),
                        float(cmd[i, 1]),
                        float(cmd[i, 2]),
                    )
                    pubs[i].publish(tw)

                if elapsed - last_marker >= 0.15:
                    last_marker = elapsed
                    marker_pub.publish(
                        build_avoid_markers(world_frame, positions, ref_pos, info, waypoints_xy, bounds_xy, ref_z)
                    )

                t_err, s_err, min_uav = formation_metrics(positions, offsets, ref_pos)
                min_obs = info["min_obs_dist"]
                min_w = min(info["elastic_weights"])
                min_obs_all = min(min_obs_all, min_obs)
                min_uav_all = min(min_uav_all, min_uav)

                writer.writerow(
                    [
                        f"{elapsed:.2f}",
                        phase,
                        f"{prog*100:.1f}",
                        f"{ref_xy[0]:.2f}",
                        f"{ref_xy[1]:.2f}",
                        f"{ref_z:.2f}",
                        f"{smooth_ground_z:.2f}",
                        f"{t_err:.3f}",
                        f"{s_err:.3f}",
                        f"{min_uav:.3f}",
                        f"{min_obs:.3f}" if math.isfinite(min_obs) else "inf",
                        f"{min_w:.2f}",
                        new_col,
                    ]
                )

                if elapsed - last_log >= 2.0:
                    last_log = elapsed
                    obs_str = f"{min_obs:.2f}m" if math.isfinite(min_obs) else ">2.1m"
                    eta_m, eta_s = divmod(int(rem_s), 60)
                    rospy.loginfo(
                        "[%8s %4.1f%% ETA %dm%02ds] ref=(%5.1f,%5.1f,z=%4.1f gnd=%+4.1f) | "
                        "track=%.2fm shape=%.2fm | min_uav=%.2fm min_obs=%s col=%d",
                        phase,
                        prog * 100.0,
                        eta_m,
                        eta_s,
                        ref_xy[0],
                        ref_xy[1],
                        ref_z,
                        smooth_ground_z,
                        t_err,
                        s_err,
                        min_uav,
                        obs_str,
                        new_col,
                    )

                rate.sleep()
        finally:
            zero = Twist()
            for _ in range(3):
                for p in pubs:
                    p.publish(zero)
                time.sleep(0.05)

    final_col = collision_count[0] - start_collisions
    obs_all_str = f"{min_obs_all:.2f}m" if math.isfinite(min_obs_all) else ">2.1m"
    rospy.loginfo(
        "Patrol finished | mode=%s | min_uav_dist=%.2fm | min_obs_dist=%s | new_collisions=%d | csv=%s",
        args.mode,
        min_uav_all,
        obs_all_str,
        final_col,
        csv_path,
    )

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
