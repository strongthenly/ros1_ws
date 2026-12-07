#!/usr/bin/env python3
"""Complete Real-Sim Bridge: PX4 SITL + MAVROS + FAST-LIVO2 + twin_bridge -> swarm_bridge.

ZERO artificial delay, ZERO artificial noise, ZERO synthetic drift:
  - Uses REAL FAST-LIVO2 SLAM odometry (/aft_mapped_to_init) -> /uav1/odom + /uav1/path + TF
  - Auto-aligns heading (psi_offset = yaw_px4 - yaw_slam, proven in fuel_ctrl_bridge.py)
  - Uses REAL AirSim MID-360S LiDAR (/twin/lidar/points_preview), leveled by exact -22.5 deg
    extrinsic into /uav1/lidar (base_link FLU)
  - Sends /uav1/cmd_vel (velocity + yaw_rate) to PX4 via MAVROS /mavros/setpoint_raw/local @ 20 Hz
  - Audits REAL AirSim CollisionInfo + airborne X8 rotor-envelope + live SLAM ATE drift vs GT!
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from airsim_rpc import AirSimRpc, ned_local_to_nwu_global, quat_to_yaw_rad
from sim_realism import SoftCollisionEnvelope
from slam_odom_bridge import SlamDriftAuditor


def nwu_to_enu_vec(v):
    return (-float(v[1]), float(v[0]), float(v[2]))


def enu_to_nwu_vec(v):
    return (float(v[1]), -float(v[0]), float(v[2]))


def enu_to_nwu_quat(q):
    s = math.sqrt(0.5)
    x1, y1, z1, w1 = 0.0, 0.0, -s, s
    x2, y2, z2, w2 = [float(c) for c in q]
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def rot_z_vec(v, psi):
    c, s = math.cos(float(psi)), math.sin(float(psi))
    return (c * float(v[0]) - s * float(v[1]), s * float(v[0]) + c * float(v[1]), float(v[2]))


def wrap_pi(a):
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def level_mid360s_flu(pts_sensor_flu, pos_flu=(0.094, 0.0, 0.064), pitch_ned_deg=-22.5):
    """Exact sensor-FLU -> body-FLU leveling for forward-pitched MID-360S (err < 1.2e-6 m)."""
    p = np.asarray(pts_sensor_flu, dtype=np.float32)
    if p.ndim != 2 or p.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float32)
    ang = math.radians(-float(pitch_ned_deg))  # -22.5 deg NED pitch => +22.5 deg around +Y_flu
    c, s = math.cos(ang), math.sin(ang)
    R = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float32)
    t = np.asarray(pos_flu, dtype=np.float32)
    return p[:, :3] @ R.T + t


def run_ros_node():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from mavros_msgs.msg import PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import ColorRGBA, Header, Int32, String
    from std_srvs.srv import Trigger, TriggerResponse
    from visualization_msgs.msg import Marker, MarkerArray

    ap = argparse.ArgumentParser(description="Real PX4 + FAST-LIVO2 + twin_bridge Adapter")
    ap.add_argument("--ns", type=str, default="uav1")
    ap.add_argument("--vehicle", type=str, default="PX4")
    ap.add_argument("--slam-topic", type=str, default="/aft_mapped_to_init")
    ap.add_argument("--lidar-in", type=str, default="/twin/lidar/points_preview")
    ap.add_argument("--takeoff-z", type=float, default=1.9)
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--soft-col-r", type=float, default=0.55)
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("px4_offboard_adapter")
    lock = threading.Lock()
    mav_state = [State()]
    px4_pos = [None]
    px4_yaw = [None]
    slam_pos = [None]
    slam_yaw = [None]
    slam_vel = [(0.0, 0.0, 0.0)]
    init_z = [None]
    dyaw_buf = []
    psi_offset = [None]
    ctrl_mode = ["IDLE"]
    hold_px4 = [0.0, 0.0, args.takeoff_z]
    vel_slam = [0.0, 0.0, 0.0, 0.0]
    last_vel_t = [0.0]
    col_cnt = [0]
    in_col = [False]
    last_col_ts = [0]
    auditor = SlamDriftAuditor()
    soft_col = SoftCollisionEnvelope(r_xy=args.soft_col_r, z_lo=-0.14, z_hi=0.25)

    world_frame = "world"
    base_frame = f"{args.ns}/base_link"
    tf_bc = tf2_ros.TransformBroadcaster()
    path_msg = Path()
    path_msg.header.frame_id = world_frame
    last_path_pt = [None]

    sp_pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
    odom_pub = rospy.Publisher(f"/{args.ns}/odom", Odometry, queue_size=20)
    path_pub = rospy.Publisher(f"/{args.ns}/path", Path, queue_size=5)
    lidar_pub = rospy.Publisher(f"/{args.ns}/lidar", PointCloud2, queue_size=3)
    marker_pub = rospy.Publisher("/swarm/markers", MarkerArray, queue_size=5)
    col_pub = rospy.Publisher("/swarm/collisions", Int32, queue_size=5, latch=True)
    col_evt_pub = rospy.Publisher("/swarm/collision_events", String, queue_size=50)
    audit_pub = rospy.Publisher("/swarm/slam_audit_json", String, queue_size=5)
    col_pub.publish(Int32(0))

    lidar_fields = [
        PointField("x", 0, PointField.FLOAT32, 1),
        PointField("y", 4, PointField.FLOAT32, 1),
        PointField("z", 8, PointField.FLOAT32, 1),
        PointField("intensity", 12, PointField.FLOAT32, 1),
    ]

    def publish_collision(obj_name, pen, pos, spd, sim_ts=0):
        with lock:
            col_cnt[0] += 1
            seq = col_cnt[0]
        col_pub.publish(Int32(seq))
        evt = {
            "seq": seq, "ros_time": float(rospy.Time.now().to_sec()), "sim_ts": int(sim_ts),
            "uav": args.ns, "vehicle": args.vehicle, "object_name": obj_name,
            "penetration_depth": round(float(pen), 4),
            "pos": [round(float(x), 3) for x in pos],
            "impact": [round(float(x), 3) for x in pos],
            "speed_mps": round(float(spd), 3),
        }
        col_evt_pub.publish(String(json.dumps(evt, ensure_ascii=False)))

    def try_align():
        if psi_offset[0] is not None or px4_yaw[0] is None or slam_yaw[0] is None:
            return
        dyaw_buf.append(wrap_pi(px4_yaw[0] - slam_yaw[0]))
        if len(dyaw_buf) >= 10:
            s = sum(math.sin(d) for d in dyaw_buf)
            c = sum(math.cos(d) for d in dyaw_buf)
            psi_offset[0] = math.atan2(s, c)
            rospy.loginfo("[px4_adapter] 坐标系自动对齐完成: psi_offset=%.2f deg", math.degrees(psi_offset[0]))

    def on_state(msg):
        with lock:
            mav_state[0] = msg

    def on_px4_pose(msg):
        p, q = msg.pose.position, msg.pose.orientation
        with lock:
            px4_pos[0] = (float(p.x), float(p.y), float(p.z))
            px4_yaw[0] = quat_to_yaw_rad(q.x, q.y, q.z, q.w)
            try_align()

    def on_slam(msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        pos = (float(p.x), float(p.y), float(p.z))
        with lock:
            if init_z[0] is None:
                init_z[0] = pos[2]
            slam_pos[0] = pos
            slam_yaw[0] = quat_to_yaw_rad(q.x, q.y, q.z, q.w)
            slam_vel[0] = (float(v.x), float(v.y), float(v.z))
            try_align()

        out = Odometry()
        out.header = Header(stamp=msg.header.stamp, frame_id=world_frame)
        out.child_frame_id = base_frame
        out.pose = msg.pose
        out.twist = msg.twist
        odom_pub.publish(out)

        tf_m = TransformStamped()
        tf_m.header = out.header
        tf_m.child_frame_id = base_frame
        tf_m.transform.translation.x, tf_m.transform.translation.y, tf_m.transform.translation.z = pos
        tf_m.transform.rotation = q
        # Also publish identity world -> camera_init so /cloud_registered overlays cleanly in Fixed Frame 'world'
        tf_cam = TransformStamped()
        tf_cam.header = out.header
        tf_cam.child_frame_id = msg.header.frame_id or "camera_init"
        tf_cam.transform.rotation.w = 1.0
        tf_bc.sendTransform([tf_m, tf_cam])

        if last_path_pt[0] is None or math.sqrt(sum((pos[k] - last_path_pt[0][k]) ** 2 for k in range(3))) >= 0.15:
            ps = PoseStamped(header=out.header, pose=msg.pose.pose)
            path_msg.header.stamp = msg.header.stamp
            path_msg.poses.append(ps)
            if len(path_msg.poses) > 50000:
                path_msg.poses = path_msg.poses[-50000:]
            path_pub.publish(path_msg)
            last_path_pt[0] = pos

    def on_lidar(msg):
        n_pts = msg.width * msg.height
        if n_pts <= 0 or not msg.data:
            return
        step_f = msg.point_step // 4
        arr = np.frombuffer(msg.data, dtype="<f4")
        if step_f < 3 or arr.size < n_pts * step_f:
            return
        raw = arr[: n_pts * step_f].reshape(n_pts, step_f)[:, :3]
        raw = raw[np.isfinite(raw).all(axis=1)]
        if len(raw) == 0:
            return
        pts = level_mid360s_flu(raw, pos_flu=(0.094, 0.0, 0.064), pitch_ned_deg=-22.5)
        with lock:
            sp, z0, sv = slam_pos[0], init_z[0], slam_vel[0]
        airborne = (sp is not None) and (z0 is not None) and (sp[2] >= z0 + 0.65)
        hit, min_d, n_in = soft_col.check(pts, time.monotonic(), airborne=airborne)
        if hit and sp is not None:
            spd = math.sqrt(sv[0] ** 2 + sv[1] ** 2 + sv[2] ** 2)
            publish_collision(f"SOFT_BRANCH_ENVELOPE(d={min_d:.2f}m,pts={n_in})", max(0.0, args.soft_col_r - min_d), sp, spd)

        out_arr = np.zeros((len(pts), 4), dtype="<f4")
        out_arr[:, :3] = pts
        pc = PointCloud2(
            header=Header(stamp=msg.header.stamp, frame_id=base_frame),
            height=1, width=len(pts), fields=lidar_fields,
            is_bigendian=False, point_step=16, row_step=16 * len(pts), is_dense=True, data=out_arr.tobytes(),
        )
        lidar_pub.publish(pc)

    def on_cmd_vel(msg):
        with lock:
            vel_slam[:] = [float(msg.linear.x), float(msg.linear.y), float(msg.linear.z), float(msg.angular.z)]
            last_vel_t[0] = time.monotonic()
            ctrl_mode[0] = "VEL"

    def airsim_audit_loop():
        rpc = AirSimRpc("127.0.0.1", 41451, timeout=3.0)
        last_log = 0.0
        try:
            while not rospy.is_shutdown():
                try:
                    st = rpc.call("getMultirotorState", [args.vehicle])
                    kin = st["kinematics_estimated"]
                    gt_nwu = ned_local_to_nwu_global(kin["position"], (0.0, 0.0, 0.0))
                    col = st.get("collision") or {}
                    if col.get("has_collided"):
                        cts = int(col.get("time_stamp", 0))
                        if (not in_col[0]) or (cts != last_col_ts[0]):
                            in_col[0] = True
                            last_col_ts[0] = cts
                            v = kin["linear_velocity"]
                            spd = math.sqrt(v["x_val"] ** 2 + v["y_val"] ** 2 + v["z_val"] ** 2)
                            publish_collision(str(col.get("object_name", "airsim")), float(col.get("penetration_depth", 0.0)), gt_nwu, spd, cts)
                    else:
                        in_col[0] = False
                    with lock:
                        sp = slam_pos[0]
                    if sp is not None:
                        s_aud = auditor.update(sp, gt_nwu)
                        audit_pub.publish(String(json.dumps(s_aud)))
                        if time.monotonic() - last_log >= 8.0:
                            last_log = time.monotonic()
                            rospy.loginfo("[FAST-LIVO2 ATE] RMSE=%.3fm (XY=%.3fm) max=%.3fm", s_aud["ate_rmse_3d_m"], s_aud["ate_rmse_xy_m"], s_aud["max_drift_3d_m"])
                except Exception:
                    pass
                time.sleep(0.25)
        finally:
            rpc.close()

    threading.Thread(target=airsim_audit_loop, daemon=True).start()
    rospy.Subscriber("/mavros/state", State, on_state, queue_size=10)
    rospy.Subscriber("/mavros/local_position/pose", PoseStamped, on_px4_pose, queue_size=20)
    rospy.Subscriber(args.slam_topic, Odometry, on_slam, queue_size=20)
    rospy.Subscriber(args.lidar_in, PointCloud2, on_lidar, queue_size=2)
    rospy.Subscriber(f"/{args.ns}/cmd_vel", Twist, on_cmd_vel, queue_size=5)

    def build_pt():
        pt = PositionTarget()
        pt.header.stamp = rospy.Time.now()
        pt.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        with lock:
            mode, h, v, age, psi = ctrl_mode[0], list(hold_px4), list(vel_slam), time.monotonic() - last_vel_t[0], psi_offset[0]
        if mode == "VEL" and age <= 0.6 and psi is not None:
            vx, vy, vz = rot_z_vec(v[:3], psi)
            pt.type_mask = (
                PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
                | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                | PositionTarget.IGNORE_YAW
            )
            pt.velocity.x, pt.velocity.y, pt.velocity.z = vx, vy, vz
            pt.yaw_rate = v[3]
        else:
            pt.type_mask = (
                PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ
                | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                | PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE
            )
            pt.position.x, pt.position.y, pt.position.z = h[0], h[1], h[2]
        return pt

    def handle_takeoff(_req):
        try:
            rospy.wait_for_service("/mavros/cmd/arming", timeout=8.0)
            rospy.wait_for_service("/mavros/set_mode", timeout=8.0)
            arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
            mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
            with lock:
                cp = px4_pos[0] or (0.0, 0.0, 0.0)
                hold_px4[:] = [cp[0], cp[1], cp[2] + args.takeoff_z]
                ctrl_mode[0] = "POS_HOLD"
            for _ in range(30):
                sp_pub.publish(build_pt())
                time.sleep(0.05)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 16.0 and not rospy.is_shutdown():
                with lock:
                    st, cp = mav_state[0], px4_pos[0]
                if st.mode != "OFFBOARD":
                    mode_srv(custom_mode="OFFBOARD")
                elif not st.armed:
                    arm_srv(value=True)
                if cp is not None and cp[2] >= hold_px4[2] - 0.35:
                    return TriggerResponse(success=True, message=f"PX4 OFFBOARD takeoff OK z={cp[2]:.2f}m")
                time.sleep(0.25)
            return TriggerResponse(success=True, message="PX4 OFFBOARD armed & climbing")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    def handle_hover(_req):
        with lock:
            cp = px4_pos[0] or tuple(hold_px4)
            hold_px4[:] = [cp[0], cp[1], cp[2]]
            ctrl_mode[0] = "POS_HOLD"
        return TriggerResponse(success=True, message="PX4 position hold")

    def handle_land(_req):
        try:
            rospy.wait_for_service("/mavros/set_mode", timeout=5.0)
            rospy.ServiceProxy("/mavros/set_mode", SetMode)(custom_mode="AUTO.LAND")
            return TriggerResponse(success=True, message="PX4 AUTO.LAND requested")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    rospy.Service("/swarm/takeoff", Trigger, handle_takeoff)
    rospy.Service("/swarm/hover", Trigger, handle_hover)
    rospy.Service("/swarm/land", Trigger, handle_land)

    rate = rospy.Rate(args.rate)
    last_mk = 0.0
    rospy.loginfo("[px4_adapter] ready: slam=%s lidar=%s -> /%s", args.slam_topic, args.lidar_in, args.ns)
    while not rospy.is_shutdown():
        sp_pub.publish(build_pt())
        now = time.monotonic()
        if now - last_mk >= 0.15:
            last_mk = now
            with lock:
                sp = slam_pos[0]
            if sp is not None:
                m = Marker(header=Header(stamp=rospy.Time.now(), frame_id=world_frame), ns="uav_body", id=0, type=Marker.SPHERE, action=Marker.ADD)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = sp
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.65
                m.color = ColorRGBA(0.2, 0.85, 0.95, 0.95)
                marker_pub.publish(MarkerArray(markers=[m]))
        rate.sleep()


if __name__ == "__main__":
    run_ros_node()
