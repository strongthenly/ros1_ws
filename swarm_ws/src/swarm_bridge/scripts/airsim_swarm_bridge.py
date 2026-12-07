#!/usr/bin/env python3
"""Multi-UAV AirSim <-> ROS1 bridge (SimpleFlight, zero airsim/msgpackrpc dependency).

Key architectural choice (verified against AirSim RpcLibServerBase.cpp / MultirotorApiBase.cpp):
  AirSim's rpclib server runs 4 worker threads and executes requests strictly FIFO per TCP socket,
  while moveByVelocity blocks a worker thread for `duration` seconds. Pipelining high-rate
  moveByVelocity calls into a TCP socket causes severe FIFO backlog. Therefore, each vehicle uses
  a single-slot latest-command-wins control worker sending short synchronous steps (default 0.08s)
  with zero command queuing.

Publishes per vehicle (<ns> = uav1, uav2, uav3):
  /<ns>/odom   (nav_msgs/Odometry, global world NWU frame)
  /<ns>/path   (nav_msgs/Path, trajectory trail)
  /<ns>/imu    (sensor_msgs/Imu, FLU frame, optional)
  /<ns>/lidar  (sensor_msgs/PointCloud2, <ns>/lidar_link FLU frame with x,y,z,rgb, optional)
  /tf          (world -> <ns>/base_link -> <ns>/lidar_link)
  /swarm/markers (visualization_msgs/MarkerArray: drone spheres, labels, comm graph edges)

Subscribes per vehicle:
  /<ns>/cmd_vel (geometry_msgs/Twist, world NWU linear vel + yaw rate rad/s)
  /<ns>/cmd_pos (geometry_msgs/PoseStamped, world NWU target position + yaw)

Services:
  /swarm/takeoff (std_srvs/Trigger) : enableApiControl + armDisarm + concurrent takeoff
  /swarm/hover   (std_srvs/Trigger) : concurrent hover
  /swarm/land    (std_srvs/Trigger) : concurrent land
"""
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
import tf2_ros
from geometry_msgs.msg import Point, PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header, Int32, String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

from airsim_rpc import (
    AirSimRpc,
    airsim_rpy_deg_to_flu_quat,
    ned_local_to_nwu_global,
    ned_quat_to_nwu_quat,
    ned_to_nwu_vec,
    nwu_global_to_ned_local,
    nwu_to_ned_vec,
    quat_to_yaw_rad,
    transform_sensor_ned_to_body_flu,
)
from sim_realism import RealisticLidarDegrader, SoftCollisionEnvelope, WindAndActuatorModel

LIDAR_FIELDS = [
    PointField("x", 0, PointField.FLOAT32, 1),
    PointField("y", 4, PointField.FLOAT32, 1),
    PointField("z", 8, PointField.FLOAT32, 1),
    PointField("rgb", 12, PointField.FLOAT32, 1),
]


class VehicleHandle:
    def __init__(self, cfg, host, port, world_frame, bridge):
        self.name = str(cfg["name"])
        self.ns = str(cfg["ns"]).strip("/")
        self.spawn_ned = [float(x) for x in cfg.get("spawn_ned", [0.0, 0.0, 0.0])]
        self.color = [float(x) for x in cfg.get("color_rgba", [0.2, 0.8, 0.2, 1.0])]
        self.world_frame = world_frame
        self.base_frame = f"{self.ns}/base_link"
        self.lidar_frame = f"{self.ns}/lidar_link"
        self.imu_frame = f"{self.ns}/imu_link"
        self.bridge = bridge

        self.api_ready = False
        self.api_lock = threading.Lock()
        self.pose_lock = threading.Lock()
        self.last_pos_nwu = ned_local_to_nwu_global((0.0, 0.0, 0.0), self.spawn_ned)
        self.last_quat_nwu = (0.0, 0.0, 0.0, 1.0)
        self.last_vel_nwu = (0.0, 0.0, 0.0)
        self.last_lidar_ts = 0
        self.last_imu_ts = 0
        self.last_collision_ts = 0
        self.in_collision = False

        # Single-slot latest-command-wins control mailbox (eliminates TCP FIFO backlog)
        self.cmd_lock = threading.Lock()
        self.cmd_event = threading.Event()
        self.latest_cmd = None  # ("vel", (vx,vy,vz,wz), stamp) or ("pos", (lx,ly,lz,yaw_mode), stamp)
        self.vel_active = False

        self.odom_pub = rospy.Publisher(f"/{self.ns}/odom", Odometry, queue_size=20)
        self.odom_gt_pub = rospy.Publisher(f"/{self.ns}/odom_gt", Odometry, queue_size=20)
        self.path_pub = rospy.Publisher(f"/{self.ns}/path", Path, queue_size=5)
        self.imu_pub = rospy.Publisher(f"/{self.ns}/imu", Imu, queue_size=30)
        self.lidar_pub = rospy.Publisher(f"/{self.ns}/lidar", PointCloud2, queue_size=3)

        self.last_yaw_rate_nwu = 0.0
        self.initial_z_nwu = None
        self.soft_col = SoftCollisionEnvelope(r_xy=bridge.soft_col_r, z_lo=-0.14, z_hi=0.25)
        self.lidar_deg = RealisticLidarDegrader(
            range_sigma=bridge.lidar_noise_sigma,
            outlier_frac=bridge.lidar_outlier_frac,
            drop_prob=bridge.lidar_drop_prob,
        )
        self.wind_act = WindAndActuatorModel(
            delay_sec=bridge.ctrl_delay_sec,
            tau_sec=bridge.ctrl_tau_sec,
            gust_amp=bridge.wind_gust_amp,
        )

        self.path_msg = Path()
        self.path_msg.header.frame_id = world_frame
        self._last_path_pt = None

        self.vel_sub = rospy.Subscriber(f"/{self.ns}/cmd_vel", Twist, self._on_cmd_vel, queue_size=1)
        self.pos_sub = rospy.Subscriber(f"/{self.ns}/cmd_pos", PoseStamped, self._on_cmd_pos, queue_size=1)

    def ensure_api_control(self, rpc=None):
        with self.api_lock:
            if self.api_ready:
                return
            client = rpc if rpc is not None else AirSimRpc(self.bridge.host, self.bridge.port)
            try:
                client.call("enableApiControl", [True, self.name])
                client.call("armDisarm", [True, self.name])
                self.api_ready = True
            finally:
                if rpc is None:
                    client.close()

    def clear_pending_cmd(self):
        with self.cmd_lock:
            self.latest_cmd = None
            self.vel_active = False

    def _on_cmd_vel(self, msg):
        vx_ned, vy_ned, vz_ned = nwu_to_ned_vec((msg.linear.x, msg.linear.y, msg.linear.z))
        yaw_rate_deg = -math.degrees(float(msg.angular.z))
        with self.cmd_lock:
            self.latest_cmd = ("vel", (vx_ned, vy_ned, vz_ned, yaw_rate_deg), time.monotonic())
        self.cmd_event.set()

    def _on_cmd_pos(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        lx, ly, lz = nwu_global_to_ned_local((p.x, p.y, p.z), self.spawn_ned)
        q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if q_norm > 1e-6:
            yaw_ned_deg = -math.degrees(quat_to_yaw_rad(q.x, q.y, q.z, q.w))
            yaw_mode = {"is_rate": False, "yaw_or_rate": yaw_ned_deg}
        else:
            yaw_mode = {"is_rate": True, "yaw_or_rate": 0.0}
        with self.cmd_lock:
            self.latest_cmd = ("pos", (lx, ly, lz, yaw_mode), time.monotonic())
        self.cmd_event.set()

    def control_loop(self):
        """Dedicated synchronous per-UAV control worker (always sends freshest command only)."""
        rpc = AirSimRpc(self.bridge.host, self.bridge.port, timeout=max(5.0, self.bridge.cmd_pos_timeout))
        try:
            while not rospy.is_shutdown():
                self.cmd_event.wait(timeout=0.1)
                self.cmd_event.clear()

                with self.cmd_lock:
                    cmd = self.latest_cmd
                    if cmd is not None and cmd[0] == "pos":
                        self.latest_cmd = None  # consume one-shot position target

                if cmd is None:
                    continue

                kind, data, stamp = cmd
                age = time.monotonic() - stamp

                if kind == "vel":
                    if age > self.bridge.cmd_vel_timeout:
                        if self.vel_active:
                            try:
                                rpc.call("hover", [self.name])
                            except Exception:
                                pass
                            self.vel_active = False
                        with self.cmd_lock:
                            if self.latest_cmd is cmd:
                                self.latest_cmd = None
                        continue

                    vx_ned, vy_ned, vz_ned, yaw_rate_deg = data
                    if self.bridge.realism_level >= 1:
                        # Apply realistic 120ms latency, 1st-order inertia lag, and forest wind gusts in NWU
                        vx_n, vy_n, vz_n = ned_to_nwu_vec((vx_ned, vy_ned, vz_ned))
                        yr_n = -math.radians(yaw_rate_deg)
                        vx_n, vy_n, vz_n, yr_n = self.wind_act.step(vx_n, vy_n, vz_n, yr_n, time.monotonic())
                        vx_ned, vy_ned, vz_ned = nwu_to_ned_vec((vx_n, vy_n, vz_n))
                        yaw_rate_deg = -math.degrees(yr_n)
                    try:
                        if not self.api_ready:
                            self.ensure_api_control(rpc)
                        yaw_mode = {"is_rate": True, "yaw_or_rate": yaw_rate_deg}
                        self.vel_active = True
                        rpc.call(
                            "moveByVelocity",
                            [vx_ned, vy_ned, vz_ned, self.bridge.cmd_vel_duration, 0, yaw_mode, self.name],
                        )
                    except Exception as e:
                        rospy.logwarn_throttle(3.0, "[%s] cmd_vel failed: %s", self.ns, e)
                    # Re-check immediately for newest velocity setpoint
                    self.cmd_event.set()

                elif kind == "pos":
                    lx, ly, lz, yaw_mode = data
                    try:
                        if not self.api_ready:
                            self.ensure_api_control(rpc)
                        self.vel_active = False
                        rpc.call(
                            "moveToPosition",
                            [
                                lx,
                                ly,
                                lz,
                                self.bridge.cmd_pos_speed,
                                self.bridge.cmd_pos_timeout,
                                0,
                                yaw_mode,
                                -1.0,
                                1.0,
                                self.name,
                            ],
                        )
                    except Exception as e:
                        rospy.logwarn_throttle(3.0, "[%s] cmd_pos failed: %s", self.ns, e)
        finally:
            rpc.close()

    def update_state(self, rpc, tf_broadcaster, tf_lock):
        st = rpc.call("getMultirotorState", [self.name])
        kin = st["kinematics_estimated"]
        pos = ned_local_to_nwu_global(kin["position"], self.spawn_ned)
        quat = ned_quat_to_nwu_quat(kin["orientation"])
        lin_vel = ned_to_nwu_vec(kin["linear_velocity"])
        ang_vel = ned_to_nwu_vec(kin["angular_velocity"])
        col = st.get("collision") or {}
        if col.get("has_collided"):
            col_ts = int(col.get("time_stamp", 0))
            if (not self.in_collision) or (col_ts > 0 and col_ts != self.last_collision_ts):
                self.in_collision = True
                self.last_collision_ts = col_ts
                imp_raw = col.get("impact_point")
                imp_nwu = (
                    ned_local_to_nwu_global(imp_raw, self.spawn_ned)
                    if isinstance(imp_raw, dict) and "x_val" in imp_raw
                    else pos
                )
                speed = math.sqrt(lin_vel[0] ** 2 + lin_vel[1] ** 2 + lin_vel[2] ** 2)
                self.bridge.record_collision(
                    ns=self.ns,
                    vehicle_name=self.name,
                    obj_name=str(col.get("object_name", "")),
                    penetration_depth=float(col.get("penetration_depth", 0.0)),
                    pos_nwu=pos,
                    impact_nwu=imp_nwu,
                    speed_mps=speed,
                    sim_ts=col_ts,
                )
        else:
            self.in_collision = False
        stamp = rospy.Time.now()

        with self.pose_lock:
            if self.initial_z_nwu is None:
                self.initial_z_nwu = float(pos[2])
            self.last_pos_nwu = pos
            self.last_quat_nwu = quat
            self.last_vel_nwu = lin_vel
            self.last_yaw_rate_nwu = float(ang_vel[2])

        odom = Odometry()
        odom.header = Header(stamp=stamp, frame_id=self.world_frame)
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = pos
        (
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ) = quat
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = lin_vel
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = ang_vel
        self.odom_gt_pub.publish(odom)
        if not self.bridge.odom_gt_only:
            self.odom_pub.publish(odom)

        tf_base = TransformStamped()
        tf_base.header = Header(stamp=stamp, frame_id=self.world_frame)
        tf_base.child_frame_id = self.base_frame
        tf_base.transform.translation.x, tf_base.transform.translation.y, tf_base.transform.translation.z = pos
        (
            tf_base.transform.rotation.x,
            tf_base.transform.rotation.y,
            tf_base.transform.rotation.z,
            tf_base.transform.rotation.w,
        ) = quat

        tf_lidar = TransformStamped()
        tf_lidar.header = Header(stamp=stamp, frame_id=self.base_frame)
        tf_lidar.child_frame_id = self.lidar_frame
        lp = self.bridge.lidar_pos_flu
        lq = self.bridge.lidar_quat_flu
        tf_lidar.transform.translation.x, tf_lidar.transform.translation.y, tf_lidar.transform.translation.z = lp
        (
            tf_lidar.transform.rotation.x,
            tf_lidar.transform.rotation.y,
            tf_lidar.transform.rotation.z,
            tf_lidar.transform.rotation.w,
        ) = lq

        with tf_lock:
            tf_broadcaster.sendTransform([tf_base, tf_lidar])

        if self._last_path_pt is None or math.sqrt(
            (pos[0] - self._last_path_pt[0]) ** 2
            + (pos[1] - self._last_path_pt[1]) ** 2
            + (pos[2] - self._last_path_pt[2]) ** 2
        ) >= 0.15:
            ps = PoseStamped()
            ps.header = Header(stamp=stamp, frame_id=self.world_frame)
            ps.pose = odom.pose.pose
            self.path_msg.header.stamp = stamp
            self.path_msg.poses.append(ps)
            if len(self.path_msg.poses) > 50000:
                self.path_msg.poses = self.path_msg.poses[-50000:]
            self.path_pub.publish(self.path_msg)
            self._last_path_pt = pos

    def update_imu(self, rpc, imu_name):
        d = rpc.call("getImuData", [imu_name, self.name])
        ts = int(d.get("time_stamp", 0))
        if ts <= 0 or ts == self.last_imu_ts:
            return
        self.last_imu_ts = ts
        m = Imu()
        m.header = Header(stamp=rospy.Time.now(), frame_id=self.imu_frame)
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = ned_to_nwu_vec(d["angular_velocity"])
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ned_to_nwu_vec(
            d["linear_acceleration"]
        )
        self.imu_pub.publish(m)

    def update_lidar(self, rpc, lidar_name):
        d = rpc.call("getLidarData", [lidar_name, self.name])
        ts = int(d.get("time_stamp", 0))
        raw = d.get("point_cloud")
        if ts <= 0 or ts == self.last_lidar_ts or not raw or len(raw) < 3:
            return
        self.last_lidar_ts = ts
        pts = np.asarray(raw, dtype=np.float32).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return
        # Level tilted SensorLocalFrame points (e.g. MID-360S Pitch=-22.5 deg) into base_link FLU frame
        pts = transform_sensor_ned_to_body_flu(
            pts,
            pos_ned=self.bridge.lidar_pos_ned,
            rpy_ned_deg=self.bridge.lidar_rpy_ned_deg,
        )
        if self.bridge.realism_level >= 1:
            # 1) Check real X8 rotor envelope branch-strike ONLY when airborne (ignore ground pad on takeoff!)
            with self.pose_lock:
                p_cur = self.last_pos_nwu
                v_cur = self.last_vel_nwu
                z0 = self.initial_z_nwu
            is_airborne = (z0 is not None) and (float(p_cur[2]) >= z0 + 0.65)
            hit, min_d, n_in = self.soft_col.check(pts, time.monotonic(), airborne=is_airborne)
            if hit:
                spd = math.sqrt(v_cur[0] ** 2 + v_cur[1] ** 2 + v_cur[2] ** 2)
                self.bridge.record_collision(
                    ns=self.ns,
                    vehicle_name=self.name,
                    obj_name=f"SOFT_BRANCH_ENVELOPE(d={min_d:.2f}m,pts={n_in})",
                    penetration_depth=max(0.0, self.bridge.soft_col_r - min_d),
                    pos_nwu=p_cur,
                    impact_nwu=p_cur,
                    speed_mps=spd,
                    sim_ts=ts,
                )
            # 2) Degrade LiDAR scan with MID-360S range noise, outliers, drops, and yaw-rate blur
            with self.pose_lock:
                yr_now = self.last_yaw_rate_nwu
            pts = self.lidar_deg.apply(pts, yaw_rate_rps=yr_now)
            if pts is None or len(pts) == 0:
                return
        n_pts = pts.shape[0]
        out = np.zeros((n_pts, 4), dtype="<f4")
        out[:, :3] = pts
        msg = PointCloud2()
        msg.header = Header(stamp=rospy.Time.now(), frame_id=self.base_frame)
        msg.height = 1
        msg.width = n_pts
        msg.fields = LIDAR_FIELDS
        msg.is_bigendian = False
        msg.point_step = 16
        msg.row_step = 16 * n_pts
        msg.is_dense = True
        msg.data = out.tobytes()
        self.lidar_pub.publish(msg)

    def close(self):
        self.clear_pending_cmd()
        self.cmd_event.set()


class AirSimSwarmBridge:
    def __init__(self):
        self.host = rospy.get_param("~host", "127.0.0.1")
        self.port = int(rospy.get_param("~port", 41451))
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.state_rate = float(rospy.get_param("~state_rate", 20.0))
        self.imu_rate = float(rospy.get_param("~imu_rate", 20.0))
        self.lidar_rate = float(rospy.get_param("~lidar_rate", 5.0))
        self.marker_rate = float(rospy.get_param("~marker_rate", 10.0))
        self.enable_imu = bool(rospy.get_param("~enable_imu", True))
        self.enable_lidar = bool(rospy.get_param("~enable_lidar", True))
        self.imu_name = str(rospy.get_param("~imu_name", "TwinImu"))
        self.lidar_name = str(rospy.get_param("~lidar_name", "TwinLidarPreview"))
        self.lidar_pos_ned = [float(x) for x in rospy.get_param("~lidar_pos_ned", [0.0, 0.0, 0.0])]
        self.lidar_rpy_ned_deg = [float(x) for x in rospy.get_param("~lidar_rpy_ned_deg", [0.0, 0.0, 0.0])]
        self.lidar_pos_flu = ned_to_nwu_vec(self.lidar_pos_ned)
        self.lidar_quat_flu = airsim_rpy_deg_to_flu_quat(*self.lidar_rpy_ned_deg)
        self.cmd_vel_duration = float(rospy.get_param("~cmd_vel_duration", 0.08))
        self.cmd_vel_timeout = float(rospy.get_param("~cmd_vel_timeout", 0.50))
        self.cmd_pos_speed = float(rospy.get_param("~cmd_pos_speed", 2.0))
        self.cmd_pos_timeout = float(rospy.get_param("~cmd_pos_timeout", 30.0))
        self.takeoff_timeout = float(rospy.get_param("~takeoff_timeout", 15.0))
        self.land_timeout = float(rospy.get_param("~land_timeout", 25.0))
        self.comm_radius = float(rospy.get_param("~comm_radius", 12.0))
        self.realism_level = int(rospy.get_param("~realism_level", 0))
        self.odom_gt_only = bool(rospy.get_param("~odom_gt_only", False))
        self.soft_col_r = float(rospy.get_param("~soft_col_r", 0.55))
        self.lidar_noise_sigma = float(rospy.get_param("~lidar_noise_sigma", 0.025))
        self.lidar_outlier_frac = float(rospy.get_param("~lidar_outlier_frac", 0.005))
        self.lidar_drop_prob = float(rospy.get_param("~lidar_drop_prob", 0.03))
        self.ctrl_delay_sec = float(rospy.get_param("~ctrl_delay_sec", 0.12))
        self.ctrl_tau_sec = float(rospy.get_param("~ctrl_tau_sec", 0.35))
        self.wind_gust_amp = float(rospy.get_param("~wind_gust_amp", 0.32))

        default_vehicles = [
            {"name": "Drone1", "ns": "uav1", "spawn_ned": [0.0, 0.0, 0.0], "color_rgba": [1.0, 0.25, 0.25, 1.0]},
            {"name": "Drone2", "ns": "uav2", "spawn_ned": [0.0, 3.0, 0.0], "color_rgba": [0.2, 0.85, 0.3, 1.0]},
            {"name": "Drone3", "ns": "uav3", "spawn_ned": [0.0, -3.0, 0.0], "color_rgba": [0.25, 0.55, 1.0, 1.0]},
        ]
        vehicle_cfgs = rospy.get_param("~vehicles", default_vehicles)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.tf_lock = threading.Lock()
        self.collision_lock = threading.Lock()
        self.collision_count = 0
        self.collision_pub = rospy.Publisher("/swarm/collisions", Int32, queue_size=5, latch=True)
        self.collision_event_pub = rospy.Publisher("/swarm/collision_events", String, queue_size=50)
        self.collision_pub.publish(Int32(0))
        self.marker_pub = rospy.Publisher("/swarm/markers", MarkerArray, queue_size=5)
        self.vehicles = [VehicleHandle(cfg, self.host, self.port, self.world_frame, self) for cfg in vehicle_cfgs]

        self.srv_takeoff = rospy.Service("/swarm/takeoff", Trigger, self._handle_takeoff)
        self.srv_hover = rospy.Service("/swarm/hover", Trigger, self._handle_hover)
        self.srv_land = rospy.Service("/swarm/land", Trigger, self._handle_land)

        rospy.on_shutdown(self._shutdown)
        rospy.loginfo(
            "airsim_swarm_bridge ready: host=%s:%d vehicles=%s lidar=%s(pos_ned=%s rpy_deg=%s) imu=%s cmd_dt=%.2fs",
            self.host,
            self.port,
            [f"{v.name}->/{v.ns}" for v in self.vehicles],
            self.enable_lidar,
            self.lidar_pos_ned,
            self.lidar_rpy_ned_deg,
            self.enable_imu,
            self.cmd_vel_duration,
        )

    def record_collision(
        self,
        ns,
        vehicle_name="",
        obj_name="",
        penetration_depth=0.0,
        pos_nwu=(0.0, 0.0, 0.0),
        impact_nwu=(0.0, 0.0, 0.0),
        speed_mps=0.0,
        sim_ts=0,
    ):
        with self.collision_lock:
            self.collision_count += 1
            count = self.collision_count
        self.collision_pub.publish(Int32(count))
        evt = {
            "seq": count,
            "ros_time": float(rospy.Time.now().to_sec()),
            "sim_ts": int(sim_ts),
            "uav": ns,
            "vehicle": vehicle_name,
            "object_name": obj_name,
            "penetration_depth": round(float(penetration_depth), 4),
            "pos": [round(float(x), 3) for x in pos_nwu],
            "impact": [round(float(x), 3) for x in impact_nwu],
            "speed_mps": round(float(speed_mps), 3),
        }
        self.collision_event_pub.publish(String(json.dumps(evt, ensure_ascii=False)))
        rospy.logwarn(
            "[%s] COLLISION #%d | obj='%s' | pos=(%.2f,%.2f,%.2f) | speed=%.2fm/s | pen=%.3fm",
            ns,
            count,
            obj_name,
            pos_nwu[0],
            pos_nwu[1],
            pos_nwu[2],
            speed_mps,
            penetration_depth,
        )

    def _run_all_concurrent(self, action_name, fn):
        for v in self.vehicles:
            v.clear_pending_cmd()
        errors = []
        err_lock = threading.Lock()

        def worker(v):
            rpc = AirSimRpc(self.host, self.port, timeout=max(self.takeoff_timeout, self.land_timeout) + 5.0)
            try:
                fn(v, rpc)
            except Exception as e:
                with err_lock:
                    errors.append(f"{v.name}: {e}")
            finally:
                rpc.close()

        threads = [threading.Thread(target=worker, args=(v,), daemon=True) for v in self.vehicles]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        if errors:
            return TriggerResponse(success=False, message=f"{action_name} errors: " + "; ".join(errors))
        return TriggerResponse(success=True, message=f"{action_name} OK for {len(self.vehicles)} vehicles")

    def _handle_takeoff(self, _req):
        def do_takeoff(v, rpc):
            v.ensure_api_control(rpc)
            rpc.call("takeoff", [self.takeoff_timeout, v.name])

        return self._run_all_concurrent("takeoff", do_takeoff)

    def _handle_hover(self, _req):
        def do_hover(v, rpc):
            v.ensure_api_control(rpc)
            rpc.call("hover", [v.name])

        return self._run_all_concurrent("hover", do_hover)

    def _handle_land(self, _req):
        def do_land(v, rpc):
            v.ensure_api_control(rpc)
            rpc.call("land", [self.land_timeout, v.name])

        return self._run_all_concurrent("land", do_land)

    def _state_loop(self, v):
        rpc = AirSimRpc(self.host, self.port, timeout=3.0)
        period = 1.0 / max(self.state_rate, 1.0)
        try:
            while not rospy.is_shutdown():
                t0 = time.monotonic()
                try:
                    v.update_state(rpc, self.tf_broadcaster, self.tf_lock)
                except Exception as e:
                    rospy.logwarn_throttle(5.0, "[%s] state poll: %s", v.ns, e)
                time.sleep(max(0.002, period - (time.monotonic() - t0)))
        finally:
            rpc.close()

    def _imu_loop(self, v):
        rpc = AirSimRpc(self.host, self.port, timeout=3.0)
        period = 1.0 / max(self.imu_rate, 1.0)
        try:
            while not rospy.is_shutdown():
                t0 = time.monotonic()
                try:
                    v.update_imu(rpc, self.imu_name)
                except Exception as e:
                    rospy.logwarn_throttle(5.0, "[%s] imu poll: %s", v.ns, e)
                time.sleep(max(0.002, period - (time.monotonic() - t0)))
        finally:
            rpc.close()

    def _lidar_loop(self, v):
        rpc = AirSimRpc(self.host, self.port, timeout=4.0)
        period = 1.0 / max(self.lidar_rate, 0.5)
        try:
            while not rospy.is_shutdown():
                t0 = time.monotonic()
                try:
                    v.update_lidar(rpc, self.lidar_name)
                except Exception as e:
                    rospy.logwarn_throttle(5.0, "[%s] lidar poll: %s", v.ns, e)
                time.sleep(max(0.005, period - (time.monotonic() - t0)))
        finally:
            rpc.close()

    def _marker_loop(self):
        period = 1.0 / max(self.marker_rate, 1.0)
        while not rospy.is_shutdown():
            t0 = time.monotonic()
            stamp = rospy.Time.now()
            arr = MarkerArray()
            positions = []
            for idx, v in enumerate(self.vehicles):
                with v.pose_lock:
                    pos = v.last_pos_nwu
                positions.append((v, pos))

                sphere = Marker()
                sphere.header = Header(stamp=stamp, frame_id=self.world_frame)
                sphere.ns = "uav_body"
                sphere.id = idx
                sphere.type = Marker.SPHERE
                sphere.action = Marker.ADD
                sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = pos
                sphere.pose.orientation.w = 1.0
                sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.55
                sphere.color = ColorRGBA(*v.color)
                arr.markers.append(sphere)

                label = Marker()
                label.header = Header(stamp=stamp, frame_id=self.world_frame)
                label.ns = "uav_label"
                label.id = idx
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.pose.position.x = pos[0]
                label.pose.position.y = pos[1]
                label.pose.position.z = pos[2] + 0.65
                label.pose.orientation.w = 1.0
                label.scale.z = 0.45
                label.color = ColorRGBA(1.0, 1.0, 1.0, 1.0)
                label.text = f"{v.ns} ({v.name})"
                arr.markers.append(label)

            edges = Marker()
            edges.header = Header(stamp=stamp, frame_id=self.world_frame)
            edges.ns = "comm_topology"
            edges.id = 0
            edges.type = Marker.LINE_LIST
            edges.action = Marker.ADD
            edges.pose.orientation.w = 1.0
            edges.scale.x = 0.06
            edges.color = ColorRGBA(0.95, 0.85, 0.15, 0.85)
            for i in range(len(positions)):
                for j in range(i + 1, len(positions)):
                    pi = positions[i][1]
                    pj = positions[j][1]
                    dist = math.sqrt((pi[0] - pj[0]) ** 2 + (pi[1] - pj[1]) ** 2 + (pi[2] - pj[2]) ** 2)
                    if dist <= self.comm_radius:
                        edges.points.append(Point(*pi))
                        edges.points.append(Point(*pj))
            arr.markers.append(edges)
            self.marker_pub.publish(arr)
            time.sleep(max(0.01, period - (time.monotonic() - t0)))

    def _shutdown(self):
        for v in self.vehicles:
            v.close()

    def run(self):
        for v in self.vehicles:
            threading.Thread(target=v.control_loop, daemon=True).start()
            threading.Thread(target=self._state_loop, args=(v,), daemon=True).start()
            if self.enable_imu:
                threading.Thread(target=self._imu_loop, args=(v,), daemon=True).start()
            if self.enable_lidar:
                threading.Thread(target=self._lidar_loop, args=(v,), daemon=True).start()
        threading.Thread(target=self._marker_loop, daemon=True).start()
        rospy.spin()


if __name__ == "__main__":
    rospy.init_node("airsim_swarm_bridge")
    AirSimSwarmBridge().run()
