#!/usr/bin/env bash
# Read-only health check for 3-UAV AirSim + ROS1 swarm_bridge stack.
# Verifies: (1) AirSim RPC 41451 & listVehicles, (2) ROS nodes, (3) non-empty odom & lidar frames.
set -e

source /opt/ros/noetic/setup.bash
if [ -f "$HOME/swarm_ws/devel/setup.bash" ]; then
  source "$HOME/swarm_ws/devel/setup.bash"
fi

echo "=== [1/3] AirSim RPC 127.0.0.1:41451 ==="
python3 - <<'PY'
import os, sys
sys.path.insert(0, os.path.expanduser("~/swarm_ws/src/swarm_bridge/scripts"))
from airsim_rpc import AirSimRpc
rpc = AirSimRpc("127.0.0.1", 41451, timeout=3.0)
try:
    ok = rpc.call("ping")
    vehicles = rpc.call("listVehicles")
    print(f"AirSim ping={ok}  vehicles={vehicles}")
    if len(vehicles) < 3:
        print("WARN: expected 3 vehicles (Drone1/Drone2/Drone3); check settings.json & restart UE4Editor.")
except Exception as e:
    print(f"FAIL: cannot reach AirSim RPC 127.0.0.1:41451 ({e})")
    print("Hint: start UE4Editor, press Play, and confirm networkingMode=mirrored.")
    sys.exit(1)
finally:
    rpc.close()
PY

echo ""
echo "=== [2/3] ROS Master & Nodes ==="
if ! rostopic list >/dev/null 2>&1; then
  echo "FAIL: roscore is not running."
  exit 1
fi
rosnode list | grep -E "airsim_swarm_bridge|swarm_rviz" || echo "WARN: swarm_bridge nodes not found"

echo ""
echo "=== [3/3] Topic Truth Probe (non-empty frame check, per F-0001) ==="
python3 - <<'PY'
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

rospy.init_node("swarm_health_probe", anonymous=True)
for ns in ("uav1", "uav2", "uav3"):
    try:
        o = rospy.wait_for_message(f"/{ns}/odom", Odometry, timeout=3.0)
        p = o.pose.pose.position
        odom_str = f"OK pos=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})"
    except Exception as e:
        odom_str = f"MISS ({e})"
    try:
        c = rospy.wait_for_message(f"/{ns}/lidar", PointCloud2, timeout=3.0)
        n_pts = c.width * c.height
        lidar_str = f"OK pts={n_pts} frame={c.header.frame_id}" if n_pts > 0 else "EMPTY(pts=0)"
    except Exception as e:
        lidar_str = f"MISS ({e})"
    print(f"  /{ns}: odom=[{odom_str}]  lidar=[{lidar_str}]")
PY
