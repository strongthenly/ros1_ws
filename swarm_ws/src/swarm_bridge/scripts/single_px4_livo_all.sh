#!/usr/bin/env bash
# ============================================================
#  Tier 1+2+3 Full Realism Single-UAV Forest Inspection Launcher
#  PX4 SITL (TCP 4560) + MAVROS + FAST-LIVO2 (optional) + swarm_bridge
#
#  Prerequisites:
#    1. Copy C:\Users\liyan\Documents\AirSim\settings.single_px4_mid360s.json
#       -> C:\Users\liyan\Documents\AirSim\settings.json
#    2. Restart UE4 PineForestV4 (or PineForestV4_Realism) and click Play
#    3. Run: bash ~/swarm_ws/src/swarm_bridge/scripts/single_px4_livo_all.sh
#
#  Env overrides:
#    USE_FAST_LIVO2=1 (default 1: uses twin_livo_fast.sh; 0: uses PX4 EKF odom)
#    REALISM=1  BATTERY_SEC=900  XMIN=-25 XMAX=25 YMIN=-20 YMAX=25  VMAX=1.10
# ============================================================
set -e

USE_FAST_LIVO2="${USE_FAST_LIVO2:-1}"
REALISM="${REALISM:-1}"
BATTERY_SEC="${BATTERY_SEC:-900}"
XMIN="${XMIN:--25.0}"
XMAX="${XMAX:-25.0}"
YMIN="${YMIN:--20.0}"
YMAX="${YMAX:-25.0}"
AGL="${AGL:-1.85}"
STANDOFF="${STANDOFF:-2.7}"
VMAX="${VMAX:-1.10}"
OBS_SAFE="${OBS_SAFE:-1.05}"
RVIZ="${RVIZ:-1}"

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash
source "$HOME/swarm_ws/devel/setup.bash"

echo "=== [1/5] 启动 PX4 SITL + MAVROS + FAST-LIVO2 底层链路 (twin_livo_fast.sh) ==="
if [ "$USE_FAST_LIVO2" = "1" ] && [ -f "$HOME/twin_livo_fast.sh" ]; then
  bash "$HOME/twin_livo_fast.sh" --full
else
  if ! pgrep -f "px4_sitl" >/dev/null 2>&1; then
    setsid bash "$HOME/px4_sitl.sh" > /tmp/px4_sitl_bg.log 2>&1 < /dev/null &
    sleep 6
  fi
  if ! rosnode list 2>/dev/null | grep -q "/mavros"; then
    setsid roslaunch mavros px4.launch fcu_url:="udp://:14540@127.0.0.1:14580" > /tmp/mavros_bg.log 2>&1 < /dev/null &
    sleep 4
  fi
fi

echo "=== [2/5] 启动 PX4 Offboard 速度适配层 (px4_offboard_adapter.py) ==="
chmod +x "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.py "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.sh 2>/dev/null || true
pkill -9 -f "px4_offboard_adapter.py" 2>/dev/null || true
pkill -9 -f "slam_odom_bridge.py" 2>/dev/null || true
pkill -9 -f "swarm_global_mapper.py" 2>/dev/null || true
pkill -9 -f "swarm_inspector_node.py" 2>/dev/null || true
sleep 0.5

if [ "$USE_FAST_LIVO2" = "1" ]; then
  setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/px4_offboard_adapter.py" --ns uav1 > /tmp/px4_adapter.log 2>&1 < /dev/null &
  setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/slam_odom_bridge.py" --mode fast_livo2 --ns uav1 --slam-topic /aft_mapped_to_init > /tmp/slam_bridge.log 2>&1 < /dev/null &
else
  setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/px4_offboard_adapter.py" --ns uav1 --publish-odom > /tmp/px4_adapter.log 2>&1 < /dev/null &
fi
sleep 2.0

echo "=== [3/5] 启动 0.10m 2D 树干建图节点 ==="
rosparam set /swarm_global_mapper/uav_namespaces "uav1"
rosparam set /swarm_global_mapper/voxel_size 0.10
rosparam set /swarm_global_mapper/done_frac 0.95
rosparam set /swarm_global_mapper/roi_xmin "$XMIN"
rosparam set /swarm_global_mapper/roi_xmax "$XMAX"
rosparam set /swarm_global_mapper/roi_ymin "$YMIN"
rosparam set /swarm_global_mapper/roi_ymax "$YMAX"
setsid rosrun swarm_bridge swarm_global_mapper.py __name:=swarm_global_mapper > /tmp/swarm_mapper.log 2>&1 < /dev/null &
sleep 1.5

if [ "$RVIZ" = "1" ] && ! pgrep -f "swarm_3uav.rviz" >/dev/null 2>&1; then
  setsid rosrun rviz rviz -d "$HOME/swarm_ws/src/swarm_bridge/rviz/swarm_3uav.rviz" __name:=swarm_rviz > /tmp/swarm_rviz.log 2>&1 < /dev/null &
  sleep 2.0
fi

echo "=== [4/5] 启动林下巡检节点 (PX4 + SLAM 闭环 | BATTERY=${BATTERY_SEC}s) ==="
rosrun swarm_bridge swarm_inspector_node.py \
  --uavs uav1 \
  --xmin "$XMIN" --xmax "$XMAX" --ymin "$YMIN" --ymax "$YMAX" \
  --agl "$AGL" --standoff "$STANDOFF" --done-frac 0.95 \
  --explore-sec 75.0 --scan-sec 0.0 \
  --vmax "$VMAX" --obs-safe "$OBS_SAFE" --battery-sec "$BATTERY_SEC" --save-map
