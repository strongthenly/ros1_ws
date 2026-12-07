#!/usr/bin/env bash
# ============================================================
#  Single-UAV Under-Canopy Forest Inspection (MID-360S -22.5 deg + 2D >=95%)
#
#  Usage:
#    bash ~/single_test_all.sh              # default: bridge + 0.10m 2D mapper + RViz + single-UAV EXPLORE->SCAN->RTH
#    bash ~/single_test_all.sh inspect-only # run single-UAV inspector on already-running bridge + mapper
#    bash ~/single_test_all.sh bridge       # bridge + mapper + RViz only (no takeoff)
#    bash ~/single_test_all.sh stop         # stop all nodes
#
#  Key env overrides:
#    XMIN=-25 XMAX=25 YMIN=-20 YMAX=25   (default ~85 trees; for fast 3-min full-100% test use XMIN=-15 XMAX=15 YMIN=-14 YMAX=15)
#    AGL=1.85  STANDOFF=2.7  DONE_FRAC=0.95  VOXEL_SIZE=0.10
#    EXPLORE_SEC=75  SCAN_SEC=0(0=scan until ALL trees OK!)  VMAX=1.30  OBS_SAFE=1.05  SAVE_MAP=1  LAND=0  RVIZ=1
#    REALISM=0|1 (1=Tier1: soft-branch crash envelope + MID-360S noise/blur + 120ms lag + wind gusts)
#    SLAM_MODE=gt|sim_drift|fast_livo2 (Tier2: closed-loop SLAM odom + ATE drift audit)
#    BATTERY_SEC=0 (e.g. 900 for 15-min battery RTH @ 25%)
# ============================================================
set -e

MODE="${1:-inspect}"
RVIZ="${RVIZ:-1}"
ENABLE_LIDAR="${ENABLE_LIDAR:-true}"
LIDAR_RATE="${LIDAR_RATE:-10.0}"
VOXEL_SIZE="${VOXEL_SIZE:-0.10}"
DONE_FRAC="${DONE_FRAC:-0.95}"
XMIN="${XMIN:--25.0}"
XMAX="${XMAX:-25.0}"
YMIN="${YMIN:--20.0}"
YMAX="${YMAX:-25.0}"
AGL="${AGL:-1.85}"
STANDOFF="${STANDOFF:-2.7}"
EXPLORE_SEC="${EXPLORE_SEC:-75.0}"
SCAN_SEC="${SCAN_SEC:-0.0}"
VMAX="${VMAX:-1.30}"
OBS_SAFE="${OBS_SAFE:-1.05}"
REALISM="${REALISM:-0}"
SLAM_MODE="${SLAM_MODE:-gt}"
BATTERY_SEC="${BATTERY_SEC:-0}"
SAVE_MAP="${SAVE_MAP:-1}"
LAND="${LAND:-0}"
START=$(date +%s)

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash
source "$HOME/swarm_ws/devel/setup.bash"

el() { echo $(( $(date +%s) - START )); }

launch_rviz_if_needed() {
  [ "$RVIZ" != "1" ] && return 0
  if pgrep -f "swarm_3uav.rviz" >/dev/null 2>&1; then
    echo "  swarm_rviz 已在运行，直接复用 (t=$(el)s)"
  else
    echo "  正在拉起 RViz（树干带点云 + 彩柱/12扇区光环/覆盖率标签/全局HUD）(t=$(el)s)..."
    setsid rosrun rviz rviz -d "$HOME/swarm_ws/src/swarm_bridge/rviz/swarm_3uav.rviz" __name:=swarm_rviz > /tmp/swarm_rviz.log 2>&1 < /dev/null &
    sleep 2.5
  fi
}

run_inspector() {
  EXTRA_FLAGS=""
  [ "$LAND" = "1" ] && EXTRA_FLAGS="$EXTRA_FLAGS --land"
  [ "$SAVE_MAP" = "1" ] && EXTRA_FLAGS="$EXTRA_FLAGS --save-map"
  rosrun swarm_bridge swarm_inspector_node.py \
    --uavs uav1 \
    --xmin "$XMIN" --xmax "$XMAX" --ymin "$YMIN" --ymax "$YMAX" \
    --agl "$AGL" --standoff "$STANDOFF" --done-frac "$DONE_FRAC" \
    --explore-sec "$EXPLORE_SEC" --scan-sec "$SCAN_SEC" \
    --vmax "$VMAX" --obs-safe "$OBS_SAFE" --battery-sec "$BATTERY_SEC" $EXTRA_FLAGS
}

if [ "$MODE" = "stop" ]; then
  bash "$HOME/swarm_ws/src/swarm_bridge/scripts/swarm_stop.sh"
  exit 0
fi

if [ "$MODE" = "inspect-only" ]; then
  echo "=== 在现有桥+2D树干建图上运行单机林下巡检 (EXPLORE->SCAN->RTH) ==="
  run_inspector
  exit 0
fi

echo "=== [1/6] 清理旧残留进程并修复脚本可执行权限 (t=$(el)s) ==="
chmod +x "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.py "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.sh 2>/dev/null || true
pkill -9 -f "swarm_inspector_node.py" 2>/dev/null || true
pkill -9 -f "swarm_global_mapper.py" 2>/dev/null || true
pkill -9 -f "slam_odom_bridge.py" 2>/dev/null || true
pkill -9 -f "airsim_swarm_bridge.py" 2>/dev/null || true
sleep 0.5

echo "=== [2/6] 检查 AirSim 41451 单机状态 (settings.single_mid360s.json) (t=$(el)s) ==="
python3 - <<'PY'
import os, sys, time
sys.path.insert(0, os.path.expanduser("~/swarm_ws/src/swarm_bridge/scripts"))
from airsim_rpc import AirSimRpc
t0 = time.monotonic()
rpc = AirSimRpc("127.0.0.1", 41451, timeout=3.0)
try:
    ok = rpc.call("ping")
    vehicles = rpc.call("listVehicles")
    print(f"  AirSim RPC OK ({(time.monotonic()-t0)*1000:.0f} ms): ping={ok} vehicles={vehicles}")
    if "Drone1" not in vehicles:
        print("  ERROR: 未找到 Drone1，请确认已启用 settings.single_mid360s.json 并重启 UE4 点 Play。")
        sys.exit(1)
except Exception as e:
    print(f"  ERROR: 连不上 AirSim 127.0.0.1:41451 ({e})")
    sys.exit(1)
finally:
    rpc.close()
PY

echo "=== [3/6] 启动/复用 ROS master (t=$(el)s) ==="
if ! timeout 2 rosnode list >/dev/null 2>&1; then
  setsid rosmaster --core -p 11311 > /tmp/swarm_rosmaster.log 2>&1 < /dev/null &
  for i in $(seq 1 30); do
    timeout 2 rosnode list >/dev/null 2>&1 && break
    sleep 1
  done
  rosparam set /rosdistro noetic >/dev/null 2>&1 || true
  rosparam set /rosversion 1.17.4 >/dev/null 2>&1 || true
  setsid rosrun rosout rosout __name:=rosout > /tmp/swarm_rosout.log 2>&1 < /dev/null &
  sleep 1
fi

echo "=== [4/6] 启动单机桥（MID-360S -22.5deg 外参旋平 | REALISM=$REALISM | SLAM=$SLAM_MODE）(t=$(el)s) ==="
rosparam load "$HOME/swarm_ws/src/swarm_bridge/config/single_uav.yaml" /airsim_swarm_bridge
rosparam set /airsim_swarm_bridge/enable_lidar "$ENABLE_LIDAR"
rosparam set /airsim_swarm_bridge/lidar_rate "$LIDAR_RATE"
rosparam set /airsim_swarm_bridge/realism_level "$REALISM"
if [ "$SLAM_MODE" != "gt" ]; then
  rosparam set /airsim_swarm_bridge/odom_gt_only true
else
  rosparam set /airsim_swarm_bridge/odom_gt_only false
fi
setsid rosrun swarm_bridge airsim_swarm_bridge.py __name:=airsim_swarm_bridge > /tmp/swarm_bridge.log 2>&1 < /dev/null &
sleep 2.0
if [ "$SLAM_MODE" = "sim_drift" ] || [ "$SLAM_MODE" = "fast_livo2" ]; then
  echo "  启动 Tier-2 SLAM 闭环里程计桥 (mode=$SLAM_MODE)..."
  setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/slam_odom_bridge.py" --mode "$SLAM_MODE" --ns uav1 > /tmp/swarm_slam_bridge.log 2>&1 < /dev/null &
  sleep 1.0
fi

echo "=== [5/6] 启动 0.10m 2D (theta,z) >=95% 树干建图节点 (t=$(el)s) ==="
rosparam set /swarm_global_mapper/uav_namespaces "uav1"
rosparam set /swarm_global_mapper/voxel_size "$VOXEL_SIZE"
rosparam set /swarm_global_mapper/done_frac "$DONE_FRAC"
rosparam set /swarm_global_mapper/patch_min 2
rosparam set /swarm_global_mapper/n_z 4
rosparam set /swarm_global_mapper/roi_xmin "$XMIN"
rosparam set /swarm_global_mapper/roi_xmax "$XMAX"
rosparam set /swarm_global_mapper/roi_ymin "$YMIN"
rosparam set /swarm_global_mapper/roi_ymax "$YMAX"
rosparam set /swarm_global_mapper/pub_rate 1.5
setsid rosrun swarm_bridge swarm_global_mapper.py __name:=swarm_global_mapper > /tmp/swarm_mapper.log 2>&1 < /dev/null &
sleep 1.5
launch_rviz_if_needed

if [ "$MODE" = "bridge" ]; then
  echo "=== 单机桥 + 2D建图 + RViz 就绪 (t=$(el)s) ==="
  exit 0
fi

echo "=== [6/6] 启动单机主动偏航补扫 (MID-360S -22.5deg, 2D 95% 标准) (t=$(el)s) ==="
run_inspector
