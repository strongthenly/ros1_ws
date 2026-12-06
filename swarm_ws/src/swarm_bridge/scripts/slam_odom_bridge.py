#!/usr/bin/env python3
"""Tier-2 SLAM Closed-Loop Odometry Bridge & Live Ground-Truth ATE Drift Auditor.

Closes the Sim-to-Real localization gap in two modes:
  - fast_livo2: forwards live FAST-LIVO2 / FAST-LIO2 odometry (e.g. /aft_mapped_to_init)
    into /uav1/odom for swarm_global_mapper & swarm_inspector_node, while auditing live
    drift against AirSim ground truth (/uav1/odom_gt).
  - sim_drift:  injects realistic LiDAR-IMU SLAM random-walk drift + centimeter jitter
    onto /uav1/odom_gt and publishes it as /uav1/odom (zero-setup drift stress test!).
"""
import argparse
import json
import math
import threading
import time
import numpy as np


def _quat_mul(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _yaw_to_quat(yaw_rad):
    h = 0.5 * float(yaw_rad)
    return (0.0, 0.0, math.sin(h), math.cos(h))


class SyntheticSlamDriftModel:
    """Realistic LiDAR-IMU SLAM drift model (random-walk translation + yaw + HF jitter)."""

    def __init__(self, drift_xy_mps=0.006, drift_z_mps=0.0025, yaw_drift_deg_s=0.05, jitter_m=0.015, seed=7):
        self.drift_xy = float(drift_xy_mps)
        self.drift_z = float(drift_z_mps)
        self.yaw_drift = math.radians(float(yaw_drift_deg_s))
        self.jitter_m = float(jitter_m)
        self.rng = np.random.default_rng(int(seed))
        self.bias_xyz = np.zeros(3, dtype=float)
        self.bias_yaw = 0.0
        self._last_t = None

    def apply(self, pos_gt, quat_gt, now_sec):
        t = float(now_sec)
        dt = 0.05 if self._last_t is None else min(max(t - self._last_t, 0.0), 0.5)
        self._last_t = t
        sd = math.sqrt(max(dt, 1e-6))
        self.bias_xyz[0] += float(self.rng.normal(0.0, self.drift_xy * sd))
        self.bias_xyz[1] += float(self.rng.normal(0.0, self.drift_xy * sd))
        self.bias_xyz[2] += float(self.rng.normal(0.0, self.drift_z * sd))
        self.bias_yaw += float(self.rng.normal(0.0, self.yaw_drift * sd))
        jitter = self.rng.normal(0.0, self.jitter_m, size=3) if self.jitter_m > 0.0 else np.zeros(3)
        pos_est = np.asarray(pos_gt, dtype=float) + self.bias_xyz + jitter
        q_est = _quat_mul(_yaw_to_quat(self.bias_yaw), quat_gt)
        return pos_est, q_est


class SlamDriftAuditor:
    """Computes live Absolute Trajectory Error (ATE RMSE, max drift) between SLAM and GT."""

    def __init__(self):
        self.n = 0
        self.sum_sq_3d = 0.0
        self.sum_sq_xy = 0.0
        self.max_3d = 0.0
        self.last_3d = 0.0
        self.last_z = 0.0

    def update(self, pos_est, pos_gt):
        d = np.asarray(pos_est, dtype=float) - np.asarray(pos_gt, dtype=float)
        e_xy = float(math.hypot(d[0], d[1]))
        e_3d = float(np.linalg.norm(d))
        self.n += 1
        self.sum_sq_3d += e_3d * e_3d
        self.sum_sq_xy += e_xy * e_xy
        self.max_3d = max(self.max_3d, e_3d)
        self.last_3d = e_3d
        self.last_z = float(abs(d[2]))
        return self.summary()

    def summary(self):
        rmse_3d = math.sqrt(self.sum_sq_3d / self.n) if self.n > 0 else 0.0
        rmse_xy = math.sqrt(self.sum_sq_xy / self.n) if self.n > 0 else 0.0
        return {
            "samples": self.n,
            "ate_rmse_3d_m": round(rmse_3d, 4),
            "ate_rmse_xy_m": round(rmse_xy, 4),
            "max_drift_3d_m": round(self.max_3d, 4),
            "cur_drift_3d_m": round(self.last_3d, 4),
            "cur_drift_z_m": round(self.last_z, 4),
        }


def run_ros_node():
    import rospy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    ap = argparse.ArgumentParser(description="Tier-2 SLAM Odometry Closed-Loop Bridge & ATE Auditor")
    ap.add_argument("--mode", choices=("fast_livo2", "sim_drift"), default="sim_drift")
    ap.add_argument("--ns", type=str, default="uav1")
    ap.add_argument("--slam-topic", type=str, default="/aft_mapped_to_init")
    ap.add_argument("--drift-xy", type=float, default=0.006)
    ap.add_argument("--drift-z", type=float, default=0.0025)
    ap.add_argument("--yaw-drift-deg", type=float, default=0.05)
    ap.add_argument("--jitter", type=float, default=0.015)
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("slam_odom_bridge")
    lock = threading.Lock()
    gt_pos = [None]
    init_offset = [None]
    auditor = SlamDriftAuditor()
    drift_model = SyntheticSlamDriftModel(args.drift_xy, args.drift_z, args.yaw_drift_deg, args.jitter)
    last_log = [0.0]

    odom_pub = rospy.Publisher(f"/{args.ns}/odom", Odometry, queue_size=20)
    audit_pub = rospy.Publisher("/swarm/slam_audit_json", String, queue_size=5)

    def publish_audit(pos_est):
        with lock:
            gp = gt_pos[0]
        if gp is None:
            return
        st = auditor.update(pos_est, gp)
        audit_pub.publish(String(json.dumps(st)))
        now = time.monotonic()
        if now - last_log[0] >= 5.0:
            last_log[0] = now
            rospy.loginfo(
                "[Tier2 SLAM %s] ATE_RMSE=%.3fm (XY=%.3fm) max=%.3fm cur=%.3fm",
                args.mode,
                st["ate_rmse_3d_m"],
                st["ate_rmse_xy_m"],
                st["max_drift_3d_m"],
                st["cur_drift_3d_m"],
            )

    def on_gt(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        p_arr = np.array([p.x, p.y, p.z], dtype=float)
        with lock:
            gt_pos[0] = p_arr
        if args.mode == "sim_drift":
            pe, qe = drift_model.apply(p_arr, (q.x, q.y, q.z, q.w), time.monotonic())
            out = Odometry()
            out.header = msg.header
            out.child_frame_id = msg.child_frame_id
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = pe.tolist()
            out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = qe
            out.twist = msg.twist
            odom_pub.publish(out)
            publish_audit(pe)

    def on_slam(msg):
        p = msg.pose.pose.position
        ps = np.array([p.x, p.y, p.z], dtype=float)
        with lock:
            gp = gt_pos[0]
            if init_offset[0] is None and gp is not None:
                init_offset[0] = gp - ps
            off = init_offset[0] if init_offset[0] is not None else np.zeros(3)
        pe = ps + off
        out = Odometry()
        out.header = msg.header
        out.header.frame_id = "world"
        out.child_frame_id = f"{args.ns}/base_link"
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = pe.tolist()
        out.pose.pose.orientation = msg.pose.pose.orientation
        out.twist = msg.twist
        odom_pub.publish(out)
        publish_audit(pe)

    rospy.Subscriber(f"/{args.ns}/odom_gt", Odometry, on_gt, queue_size=20)
    if args.mode == "fast_livo2":
        rospy.Subscriber(args.slam_topic, Odometry, on_slam, queue_size=20)
    rospy.loginfo("slam_odom_bridge ready: mode=%s ns=%s slam_topic=%s", args.mode, args.ns, args.slam_topic)
    rospy.spin()


if __name__ == "__main__":
    run_ros_node()
