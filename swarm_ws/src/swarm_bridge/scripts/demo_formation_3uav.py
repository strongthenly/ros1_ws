#!/usr/bin/env python3
"""3-UAV Distributed Formation Tracking Demo (only uav1 knows r(t) and v_ref(t)!).

Observer + damped consensus formation tracking law (in ROS world NWU frame):
  1. Distributed reference-velocity observer (only pinned node i with b_i>0 sees v_ref):
       v_hat_i(k+1) = v_hat_i(k) + dt * ( -alpha * sum_j a_ij (v_hat_i - v_hat_j)
                                          -beta  * b_i (v_hat_i - v_ref) )
  2. Damped formation tracking velocity command:
       u_i = v_hat_i
             - k_c * sum_j a_ij ((x_i - h_i) - (x_j - h_j))
             - k_p * b_i ((x_i - h_i) - r(t))
             - k_d * sum_j a_ij (v_i - v_j)

Scenario:
  1. Call /swarm/takeoff (all 3 drones take off concurrently)
  2. Phase A (10s): form triangle around r = (0, 0, z_ref)
  3. Phase B (12s): move r(t) forward smoothly at v_ref = (forward/12, 0, 0)
  4. Phase C (5s):  hold formation and print steady-state error
  5. Hover (or /swarm/land if --land is passed)
"""
import argparse
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger


def step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=2.0, beta=3.0):
    """Update distributed reference-velocity estimates v_hat (shape N x 3)."""
    n = v_hat.shape[0]
    dv = np.zeros_like(v_hat)
    for i in range(n):
        for j in range(n):
            if adj[i, j] > 0.0:
                dv[i] -= alpha * adj[i, j] * (v_hat[i] - v_hat[j])
        if pinning[i] > 0.0:
            dv[i] -= beta * pinning[i] * (v_hat[i] - v_ref)
    return v_hat + dt * dv


def compute_formation_vel(
    positions,
    velocities,
    v_hat,
    offsets,
    adj,
    pinning,
    ref_pos,
    k_c=0.65,
    k_p=1.0,
    k_d=0.15,
    v_max=1.5,
):
    """Damped consensus formation tracking controller with distributed velocity feedforward."""
    n = len(positions)
    cmd = np.zeros((n, 3), dtype=float)
    for i in range(n):
        u = v_hat[i].copy()
        ei = positions[i] - offsets[i]
        for j in range(n):
            if adj[i, j] > 0.0:
                ej = positions[j] - offsets[j]
                u -= k_c * adj[i, j] * (ei - ej)
                u -= k_d * adj[i, j] * (velocities[i] - velocities[j])
        if pinning[i] > 0.0:
            u -= k_p * pinning[i] * (ei - ref_pos)
        speed = float(np.linalg.norm(u))
        if speed > v_max:
            u = u * (v_max / speed)
        cmd[i] = u
    return cmd


def formation_metrics(positions, offsets, ref_pos):
    """Return (max_tracking_err, max_shape_err, min_inter_uav_dist)."""
    n = len(positions)
    track_errs = [float(np.linalg.norm((positions[i] - offsets[i]) - ref_pos)) for i in range(n)]
    shape_errs = []
    min_dist = float("inf")
    for i in range(n):
        for j in range(i + 1, n):
            actual_rel = positions[i] - positions[j]
            des_rel = offsets[i] - offsets[j]
            shape_errs.append(float(np.linalg.norm(actual_rel - des_rel)))
            min_dist = min(min_dist, float(np.linalg.norm(actual_rel)))
    return max(track_errs), max(shape_errs), min_dist


def main():
    ap = argparse.ArgumentParser(description="3-UAV Distributed Formation Tracking Demo")
    ap.add_argument("--z", type=float, default=3.0, help="Target altitude in meters (default: 3.0)")
    ap.add_argument("--forward", type=float, default=6.0, help="Forward distance in meters (default: 6.0)")
    ap.add_argument("--vmax", type=float, default=1.5, help="Max velocity cap m/s (default: 1.5)")
    ap.add_argument("--no-takeoff", action="store_true", help="Skip /swarm/takeoff service call")
    ap.add_argument("--land", action="store_true", help="Call /swarm/land after demo finishes")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("demo_formation_3uav")
    namespaces = ["uav1", "uav2", "uav3"]
    n = len(namespaces)

    lock = threading.Lock()
    pos_map = {ns: None for ns in namespaces}
    vel_map = {ns: np.zeros(3, dtype=float) for ns in namespaces}

    def make_cb(ns):
        def cb(msg):
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            with lock:
                pos_map[ns] = np.array([p.x, p.y, p.z], dtype=float)
                vel_map[ns] = np.array([v.x, v.y, v.z], dtype=float)
        return cb

    for ns in namespaces:
        rospy.Subscriber(f"/{ns}/odom", Odometry, make_cb(ns), queue_size=10)
    pubs = [rospy.Publisher(f"/{ns}/cmd_vel", Twist, queue_size=5) for ns in namespaces]

    rospy.loginfo("Waiting for /uav1..3/odom ...")
    t_wait = time.monotonic()
    while not rospy.is_shutdown():
        with lock:
            ready = all(pos_map[ns] is not None for ns in namespaces)
        if ready:
            break
        if time.monotonic() - t_wait > 15.0:
            rospy.logerr("Timed out waiting for /uav1..3/odom. Is airsim_swarm_bridge running?")
            return
        time.sleep(0.2)
    rospy.loginfo("All 3 odometry streams received.")

    if not args.no_takeoff:
        rospy.loginfo("Calling /swarm/takeoff ...")
        rospy.wait_for_service("/swarm/takeoff", timeout=10.0)
        resp = rospy.ServiceProxy("/swarm/takeoff", Trigger)()
        rospy.loginfo("takeoff -> success=%s msg=%s", resp.success, resp.message)
        if not resp.success:
            return
        time.sleep(1.5)

    # Triangle formation offsets h_i (world NWU)
    offsets = np.array(
        [
            [1.8, 0.0, 0.0],    # uav1 (leader, pinned to r and v_ref)
            [-1.2, -2.5, 0.0],  # uav2 (follower, right-rear, b=0)
            [-1.2, 2.5, 0.0],   # uav3 (follower, left-rear,  b=0)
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

    hz = 15.0
    rate = rospy.Rate(hz)
    t_start = time.monotonic()
    t_prev = t_start
    t_form = 10.0
    t_move = 12.0
    t_hold = 7.0
    t_total = t_form + t_move + t_hold
    last_log = 0.0

    rospy.loginfo(
        "Running formation tracking (observer + damping): z=%.1fm forward=%.1fm (only uav1 pinned)",
        args.z,
        args.forward,
    )

    try:
        while not rospy.is_shutdown():
            now = time.monotonic()
            dt = min(max(now - t_prev, 0.01), 0.2)
            t_prev = now
            elapsed = now - t_start
            if elapsed >= t_total:
                break
            if elapsed < t_form:
                phase = "FORM"
                ref_x = 0.0
                v_ref = np.array([0.0, 0.0, 0.0], dtype=float)
            elif elapsed < t_form + t_move:
                phase = "MOVE"
                alpha = (elapsed - t_form) / t_move
                ref_x = args.forward * alpha
                v_ref = np.array([args.forward / t_move, 0.0, 0.0], dtype=float)
            else:
                phase = "HOLD"
                ref_x = args.forward
                v_ref = np.array([0.0, 0.0, 0.0], dtype=float)
            ref_pos = np.array([ref_x, 0.0, args.z], dtype=float)

            v_hat = step_velocity_observer(v_hat, adj, pinning, v_ref, dt, alpha=3.0, beta=4.5)

            with lock:
                positions = np.vstack([pos_map[ns] for ns in namespaces])
                velocities = np.vstack([vel_map[ns] for ns in namespaces])

            cmd = compute_formation_vel(
                positions,
                velocities,
                v_hat,
                offsets,
                adj,
                pinning,
                ref_pos,
                k_c=0.65,
                k_p=1.0,
                k_d=0.15,
                v_max=args.vmax,
            )
            for i in range(n):
                tw = Twist()
                tw.linear.x, tw.linear.y, tw.linear.z = float(cmd[i, 0]), float(cmd[i, 1]), float(cmd[i, 2])
                pubs[i].publish(tw)

            if elapsed - last_log >= 1.0:
                last_log = elapsed
                t_err, s_err, min_d = formation_metrics(positions, offsets, ref_pos)
                rospy.loginfo(
                    "[%4s t=%4.1fs] ref=(%.1f,0,%.1f) | max_track_err=%.2fm | max_shape_err=%.2fm | min_uav_dist=%.2fm",
                    phase,
                    elapsed,
                    ref_x,
                    args.z,
                    t_err,
                    s_err,
                    min_d,
                )
            rate.sleep()
    finally:
        zero = Twist()
        for _ in range(3):
            for p in pubs:
                p.publish(zero)
            time.sleep(0.05)

    rospy.loginfo("Demo trajectory finished; hovering.")
    try:
        rospy.wait_for_service("/swarm/hover", timeout=3.0)
        rospy.ServiceProxy("/swarm/hover", Trigger)()
    except Exception:
        pass

    if args.land:
        rospy.loginfo("Calling /swarm/land ...")
        rospy.wait_for_service("/swarm/land", timeout=5.0)
        resp = rospy.ServiceProxy("/swarm/land", Trigger)()
        rospy.loginfo("land -> success=%s msg=%s", resp.success, resp.message)


if __name__ == "__main__":
    main()
