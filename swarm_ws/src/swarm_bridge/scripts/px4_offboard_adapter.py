#!/usr/bin/env python3
"""Tier-3 PX4 SITL + MAVROS Offboard Adapter for swarm_bridge.

Allows swarm_inspector_node.py and swarm_global_mapper.py to fly identically on real PX4
firmware (PX4 SITL via AirSim TCP 4560 OR real hardware X8 Pixhawk over MAVROS!):
  - Subscribes to /uav1/cmd_vel (NWU world velocity + yaw rate)
  - Streams 20 Hz MAVROS /mavros/setpoint_raw/local (ENU frame) to keep OFFBOARD alive
  - Exposes /swarm/takeoff, /swarm/hover, /swarm/land Trigger services via MAVROS
  - Optionally republishes /mavros/local_position/odom (ENU -> NWU) to /uav1/odom
"""
import argparse
import math
import threading
import time


def nwu_to_enu_vec(v):
    """World NWU (x=N, y=W, z=U) -> MAVROS ENU (x=E, y=N, z=U)."""
    return (-float(v[1]), float(v[0]), float(v[2]))


def enu_to_nwu_vec(v):
    """MAVROS ENU (x=E, y=N, z=U) -> World NWU (x=N, y=W, z=U)."""
    return (float(v[1]), -float(v[0]), float(v[2]))


def enu_to_nwu_quat(q):
    """Rotate ENU orientation by +90 deg about Z so yaw=0 points North (matching NWU)."""
    s = math.sqrt(0.5)
    # q_rot = (0, 0, -s, s) converts ENU frame vector/heading into NWU (+Y_enu=N -> +X_nwu=N)
    x1, y1, z1, w1 = 0.0, 0.0, -s, s
    x2, y2, z2, w2 = [float(c) for c in q]
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def run_ros_node():
    import rospy
    from geometry_msgs.msg import Twist
    from mavros_msgs.msg import PositionTarget, State
    from mavros_msgs.srv import CommandBool, SetMode
    from nav_msgs.msg import Odometry
    from std_srvs.srv import Trigger, TriggerResponse

    ap = argparse.ArgumentParser(description="Tier-3 PX4 SITL + MAVROS Offboard Adapter")
    ap.add_argument("--ns", type=str, default="uav1")
    ap.add_argument("--publish-odom", action="store_true", help="Publish /mavros/local_position/odom -> /uav1/odom")
    ap.add_argument("--takeoff-z", type=float, default=1.9)
    ap.add_argument("--rate", type=float, default=20.0)
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("px4_offboard_adapter")
    lock = threading.Lock()
    mav_state = [State()]
    cur_pos_enu = [None]
    # Mode: 'IDLE' | 'POS_HOLD' | 'VEL'
    ctrl_mode = ["IDLE"]
    hold_enu = [0.0, 0.0, args.takeoff_z]
    vel_enu = [0.0, 0.0, 0.0, 0.0]  # vx, vy, vz, yaw_rate
    last_vel_t = [0.0]

    sp_pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
    odom_pub = rospy.Publisher(f"/{args.ns}/odom", Odometry, queue_size=20) if args.publish_odom else None

    def on_state(msg):
        with lock:
            mav_state[0] = msg

    def on_mav_odom(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        w = msg.twist.twist.angular
        with lock:
            cur_pos_enu[0] = (float(p.x), float(p.y), float(p.z))
        if odom_pub is not None:
            out = Odometry()
            out.header = msg.header
            out.header.frame_id = "world"
            out.child_frame_id = f"{args.ns}/base_link"
            px, py, pz = enu_to_nwu_vec((p.x, p.y, p.z))
            vx, vy, vz = enu_to_nwu_vec((v.x, v.y, v.z))
            qx, qy, qz, qw = enu_to_nwu_quat((q.x, q.y, q.z, q.w))
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = px, py, pz
            out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = qx, qy, qz, qw
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = vx, vy, vz
            out.twist.twist.angular = w
            odom_pub.publish(out)

    def on_cmd_vel(msg):
        vx_e, vy_e, vz_e = nwu_to_enu_vec((msg.linear.x, msg.linear.y, msg.linear.z))
        with lock:
            vel_enu[:] = [vx_e, vy_e, vz_e, float(msg.angular.z)]
            last_vel_t[0] = time.monotonic()
            ctrl_mode[0] = "VEL"

    rospy.Subscriber("/mavros/state", State, on_state, queue_size=10)
    rospy.Subscriber("/mavros/local_position/odom", Odometry, on_mav_odom, queue_size=20)
    rospy.Subscriber(f"/{args.ns}/cmd_vel", Twist, on_cmd_vel, queue_size=5)

    def _build_pt():
        pt = PositionTarget()
        pt.header.stamp = rospy.Time.now()
        pt.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        with lock:
            mode = ctrl_mode[0]
            h = list(hold_enu)
            v = list(vel_enu)
            age = time.monotonic() - last_vel_t[0]
        if mode == "VEL" and age <= 0.6:
            pt.type_mask = (
                PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ
                | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                | PositionTarget.IGNORE_YAW
            )
            pt.velocity.x, pt.velocity.y, pt.velocity.z = v[0], v[1], v[2]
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
            rospy.wait_for_service("/mavros/cmd/arming", timeout=5.0)
            rospy.wait_for_service("/mavros/set_mode", timeout=5.0)
            arm_srv = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
            mode_srv = rospy.ServiceProxy("/mavros/set_mode", SetMode)
            with lock:
                cp = cur_pos_enu[0] or (0.0, 0.0, 0.0)
                hold_enu[:] = [cp[0], cp[1], cp[2] + args.takeoff_z]
                ctrl_mode[0] = "POS_HOLD"
            # Stream setpoints 1.2s before switching to OFFBOARD (PX4 requirement)
            for _ in range(25):
                sp_pub.publish(_build_pt())
                time.sleep(0.05)
            mode_srv(custom_mode="OFFBOARD")
            arm_srv(value=True)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 12.0 and not rospy.is_shutdown():
                with lock:
                    cp = cur_pos_enu[0]
                if cp is not None and cp[2] >= hold_enu[2] - 0.35:
                    return TriggerResponse(success=True, message=f"PX4 OFFBOARD takeoff OK z={cp[2]:.2f}m")
                time.sleep(0.15)
            return TriggerResponse(success=True, message="PX4 OFFBOARD armed & climbing")
        except Exception as e:
            return TriggerResponse(success=False, message=str(e))

    def handle_hover(_req):
        with lock:
            cp = cur_pos_enu[0] or tuple(hold_enu)
            hold_enu[:] = [cp[0], cp[1], cp[2]]
            ctrl_mode[0] = "POS_HOLD"
        return TriggerResponse(success=True, message="PX4 holding position")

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
    rospy.loginfo("px4_offboard_adapter ready: ns=%s publish_odom=%s rate=%.0fHz", args.ns, args.publish_odom, args.rate)
    while not rospy.is_shutdown():
        sp_pub.publish(_build_pt())
        rate.sleep()


if __name__ == "__main__":
    run_ros_node()
