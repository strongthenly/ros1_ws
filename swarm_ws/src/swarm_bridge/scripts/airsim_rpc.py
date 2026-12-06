#!/usr/bin/env python3
"""Minimal msgpack-rpc TCP client for AirSim (zero msgpackrpc/tornado dependency).

Supports:
  - call(method, args): synchronous request/response (dedicated per-thread socket)
  - call_async(method, args): non-blocking pipelined request (background drain thread)
"""
import math
import socket
import threading
import msgpack


class AirSimRpc:
    """Synchronous msgpack-rpc client (use one instance per thread)."""

    def __init__(self, host="127.0.0.1", port=41451, timeout=5.0):
        self.host = host
        self.port = int(port)
        self.timeout = float(timeout)
        self.sock = None
        self.unpacker = None
        self.seq = 0
        self.lock = threading.Lock()

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            self.unpacker = None

    def _connect(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)
        self.unpacker = msgpack.Unpacker(raw=False, max_buffer_size=64 * 1024 * 1024)

    def call(self, method, args=None):
        if args is None:
            args = []
        with self.lock:
            try:
                if self.sock is None:
                    self._connect()
                self.seq += 1
                seq = self.seq
                payload = msgpack.packb([0, seq, method, list(args)], use_bin_type=True)
                self.sock.sendall(payload)
                while True:
                    for resp in self.unpacker:
                        if resp[0] != 1 or resp[1] != seq:
                            continue
                        if resp[2] is not None:
                            raise RuntimeError(str(resp[2]))
                        return resp[3]
                    chunk = self.sock.recv(65536)
                    if not chunk:
                        raise ConnectionError("AirSim RPC connection closed")
                    self.unpacker.feed(chunk)
            except Exception:
                self.close()
                raise


class AirSimAsyncRpc:
    """Pipelined non-blocking msgpack-rpc client for high-rate control commands."""

    def __init__(self, host="127.0.0.1", port=41451, timeout=5.0):
        self.host = host
        self.port = int(port)
        self.timeout = float(timeout)
        self.sock = None
        self.seq = 0
        self.send_lock = threading.Lock()
        self._stop = False
        self._drain_thread = None

    def _connect_locked(self):
        s = socket.create_connection((self.host, self.port), timeout=self.timeout)
        s.settimeout(1.0)
        self.sock = s
        self._drain_thread = threading.Thread(target=self._drain_loop, args=(s,), daemon=True)
        self._drain_thread.start()

    def _drain_loop(self, s):
        unpacker = msgpack.Unpacker(raw=False, max_buffer_size=16 * 1024 * 1024)
        while not self._stop:
            try:
                chunk = s.recv(65536)
                if not chunk:
                    break
                unpacker.feed(chunk)
                for _ in unpacker:
                    pass
            except socket.timeout:
                continue
            except OSError:
                break

    def call_async(self, method, args=None):
        if args is None:
            args = []
        with self.send_lock:
            try:
                if self.sock is None:
                    self._connect_locked()
                self.seq += 1
                payload = msgpack.packb([0, self.seq, method, list(args)], use_bin_type=True)
                self.sock.sendall(payload)
            except Exception:
                self.close_locked()
                raise

    def close_locked(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    def close(self):
        self._stop = True
        with self.send_lock:
            self.close_locked()


# ---- Coordinate transforms: AirSim NED/FRD <-> ROS world NWU/FLU ----

def ned_to_nwu_vec(v):
    """AirSim NED vector dict or 3-tuple -> ROS NWU (x=N, y=W=-E, z=U=-D)."""
    if isinstance(v, dict):
        return (float(v["x_val"]), -float(v["y_val"]), -float(v["z_val"]))
    return (float(v[0]), -float(v[1]), -float(v[2]))


def nwu_to_ned_vec(v):
    """ROS NWU 3-tuple -> AirSim NED 3-tuple (involution)."""
    return (float(v[0]), -float(v[1]), -float(v[2]))


def ned_local_to_nwu_global(local_ned, spawn_ned):
    """Convert AirSim per-vehicle local NED position to ROS global NWU position."""
    if isinstance(local_ned, dict):
        lx, ly, lz = float(local_ned["x_val"]), float(local_ned["y_val"]), float(local_ned["z_val"])
    else:
        lx, ly, lz = float(local_ned[0]), float(local_ned[1]), float(local_ned[2])
    gx = lx + float(spawn_ned[0])
    gy = ly + float(spawn_ned[1])
    gz = lz + float(spawn_ned[2])
    return (gx, -gy, -gz)


def nwu_global_to_ned_local(global_nwu, spawn_ned):
    """Convert ROS global NWU target position to AirSim per-vehicle local NED."""
    gx_ned, gy_ned, gz_ned = nwu_to_ned_vec(global_nwu)
    return (
        gx_ned - float(spawn_ned[0]),
        gy_ned - float(spawn_ned[1]),
        gz_ned - float(spawn_ned[2]),
    )


def ned_quat_to_nwu_quat(q):
    """Convert AirSim FRD-in-NED quaternion to ROS FLU-in-NWU quaternion (x, y, z, w)."""
    if isinstance(q, dict):
        qx, qy, qz, qw = float(q["x_val"]), float(q["y_val"]), float(q["z_val"]), float(q["w_val"])
    else:
        qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return (qx, -qy, -qz, qw)


def quat_to_yaw_rad(qx, qy, qz, qw):
    """Extract yaw (radians, CCW around +Z) from ROS quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def airsim_rpy_deg_to_rot_ned(roll_deg, pitch_deg, yaw_deg):
    """Build 3x3 rotation matrix R_body_from_sensor in AirSim NED/FRD (ZYX intrinsic, matches VectorMath::toQuaternion)."""
    r = math.radians(float(roll_deg))
    p = math.radians(float(pitch_deg))
    y = math.radians(float(yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def airsim_rpy_deg_to_flu_quat(roll_deg, pitch_deg, yaw_deg):
    """Convert AirSim NED/FRD sensor (roll, pitch, yaw) deg to ROS FLU quaternion (x, y, z, w)."""
    hr = math.radians(float(roll_deg)) * 0.5
    hp = math.radians(float(pitch_deg)) * 0.5
    hy = math.radians(float(yaw_deg)) * 0.5
    cr, sr = math.cos(hr), math.sin(hr)
    cp, sp = math.cos(hp), math.sin(hp)
    cy, sy = math.cos(hy), math.sin(hy)
    # AirSim NED quaternion (x, y, z, w) for ZYX Euler
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return ned_quat_to_nwu_quat((qx, qy, qz, qw))


def transform_sensor_ned_to_body_flu(pts_sensor_ned, pos_ned=(0.0, 0.0, 0.0), rpy_ned_deg=(0.0, 0.0, 0.0)):
    """Transform Nx3 AirSim SensorLocalFrame points (FRD/NED) into leveled ROS base_link FLU frame.

    Matches UnrealLidarSensor.cpp (DataFrame=SensorLocalFrame):
      p_body_frd = R_body_from_sensor(roll, pitch, yaw) @ p_sensor_frd + t_ned
      p_base_flu = diag(1, -1, -1) @ p_body_frd
    """
    import numpy as np

    pts = np.asarray(pts_sensor_ned, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[0] == 0:
        return pts.reshape(-1, 3)

    roll_d, pitch_d, yaw_d = [float(a) for a in rpy_ned_deg]
    tx, ty, tz = [float(c) for c in pos_ned]
    if abs(roll_d) > 1e-6 or abs(pitch_d) > 1e-6 or abs(yaw_d) > 1e-6:
        R = np.asarray(airsim_rpy_deg_to_rot_ned(roll_d, pitch_d, yaw_d), dtype=np.float32)
        p_body = pts @ R.T
    else:
        p_body = pts.copy()

    if abs(tx) > 1e-6 or abs(ty) > 1e-6 or abs(tz) > 1e-6:
        p_body[:, 0] += tx
        p_body[:, 1] += ty
        p_body[:, 2] += tz

    # FRD -> FLU: (x, -y, -z)
    p_body[:, 1] *= -1.0
    p_body[:, 2] *= -1.0
    return p_body
