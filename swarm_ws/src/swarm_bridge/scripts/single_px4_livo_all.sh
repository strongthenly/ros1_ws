#!/usr/bin/env bash
# ============================================================
#  Complete Real Simulation Stack (NO artificial delay / noise / fake drift!)
#  AirSim PX4Multirotor (MID-360S -22.5 deg) + PX4 SITL + MAVROS
#  + FAST-LIVO2 (real SLAM odom) + swarm_global_mapper + swarm_inspector_node
#
#  Prerequisites:
#    1. settings.json is already configured as PX4 + MID-360S -22.5 deg
#    2. Restart UE4 PineForestV4 (or PineForestV4_Realism) and click Play
#    3. Run: bash ~/single_px4_livo_all.sh
# ============================================================
set -e

XMIN="${XMIN:--25.0}"
XMAX="${XMAX:-25.0}"
YMIN="${YMIN:--20.0}"
YMAX="${YMAX:-25.0}"
AGL="${AGL:-1.85}"
STANDOFF="${STANDOFF:-2.7}"
VMAX="${VMAX:-1.10}"
OBS_SAFE="${OBS_SAFE:-1.05}"
BATTERY_SEC="${BATTERY_SEC:-900}"
RVIZ="${RVIZ:-1}"

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash
source "$HOME/twin_ws/devel/setup.bash"
source "$HOME/swarm_ws/devel/setup.bash"
ROOT="$HOME/twin_ws/src/FAST-LIVO2"

chmod +x "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.py "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.sh 2>/dev/null || true

echo "=== [1/6] 检查 AirSim RPC 41451 (需已切换 PX4 配置并点击 UE4 Play) ==="
if ! timeout 3 bash -c "echo > /dev/tcp/127.0.0.1/41451" 2>/dev/null; then
  echo "  [X] AirSim 41451 不可连 —— 请重启 UE4 并点击 Play 后重跑"; exit 1
fi

echo "=== [2/6] 启动真实底层链路 (PX4 SITL + twin_bridge + FAST-LIVO2 -22.5deg 外参) ==="
# 清理旧巡检与 FAST-LIVO2 进程，确保使用 -22.5deg 外参配置 TwinSim_mid360s.yaml
pkill -9 -f "swarm_inspector_node.py" 2>/dev/null || true
pkill -9 -f "swarm_global_mapper.py" 2>/dev/null || true
pkill -9 -f "airsim_swarm_bridge.py" 2>/dev/null || true
pkill -9 -f "slam_odom_bridge.py" 2>/dev/null || true
pkill -9 -f "px4_offboard_adapter.py" 2>/dev/null || true
pkill -9 -f "fastlivo_mapping" 2>/dev/null || true
sleep 1

# 启动 ROS master + PX4 SITL + twin_bridge + 4560/clock/14610 检查（直接复用已验证的 twin_livo_fast.sh）
bash "$HOME/twin_livo_fast.sh" --full

# 切换 FAST-LIVO2 为精确 -22.5deg MID-360S 外参配置 TwinSim_mid360s.yaml
echo "=== [3/6] 切换 FAST-LIVO2 至 MID-360S -22.5deg 精确外参 (TwinSim_mid360s.yaml) ==="
pkill -f "fastlivo_mapping" 2>/dev/null || true
sleep 1.5
rosparam load "$ROOT/config/TwinSim_mid360s.yaml"
rosparam load "$ROOT/config/TwinSim_camera.yaml" /laserMapping
rosparam set /pcd_save/pcd_save_en false
setsid rosrun fast_livo fastlivo_mapping __name:=laserMapping > /tmp/fastlivo.log 2>&1 < /dev/null &
ok_livo=0
for i in $(seq 1 20); do
  if timeout 4 rostopic echo -n 1 /aft_mapped_to_init/header >/dev/null 2>&1; then
    ok_livo=1; echo "  [OK] FAST-LIVO2 /aft_mapped_to_init 就绪"; break
  fi
  sleep 1.5
done
[ $ok_livo -eq 0 ] && { echo "  [X] FAST-LIVO2 未出 /aft_mapped_to_init，查 /tmp/fastlivo.log"; exit 1; }

echo "=== [4/6] 连接 MAVROS (udp://:14611@127.0.0.1:14610) ==="
if ! pgrep -f "mavros_node" >/dev/null 2>&1; then
  setsid roslaunch mavros px4.launch fcu_url:=udp://:14611@127.0.0.1:14610 > /tmp/mavros.log 2>&1 < /dev/null &
fi
ok_mav=0
for i in $(seq 1 25); do
  if timeout 4 rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True"; then
    ok_mav=1; echo "  [OK] MAVROS 已连 PX4"; break
  fi
  sleep 1.5
done
[ $ok_mav -eq 0 ] && { echo "  [X] MAVROS 未连上 PX4，查 /tmp/mavros.log"; exit 1; }

echo "=== [5/6] 启动 PX4+FAST-LIVO2 真实适配桥 + 0.10m 树干建图 + RViz ==="
setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/px4_offboard_adapter.py" \
  --ns uav1 --vehicle PX4 --slam-topic /aft_mapped_to_init --lidar-in /twin/lidar/points_preview \
  > /tmp/px4_adapter.log 2>&1 < /dev/null &
sleep 2.0

rosparam set /swarm_global_mapper/uav_namespaces "uav1"
rosparam set /swarm_global_mapper/voxel_size 0.10
rosparam set /swarm_global_mapper/done_frac 0.95
rosparam set /swarm_global_mapper/patch_min 2
rosparam set /swarm_global_mapper/n_z 4
rosparam set /swarm_global_mapper/roi_xmin "$XMIN"
rosparam set /swarm_global_mapper/roi_xmax "$XMAX"
rosparam set /swarm_global_mapper/roi_ymin "$YMIN"
rosparam set /swarm_global_mapper/roi_ymax "$YMAX"
rosparam set /swarm_global_mapper/pub_rate 1.5
setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/swarm_global_mapper.py" __name:=swarm_global_mapper > /tmp/swarm_mapper.log 2>&1 < /dev/null &
sleep 1.5

if [ "$RVIZ" = "1" ]; then
  pkill -f "fast_livo2.rviz" 2>/dev/null || true
  if ! pgrep -f "swarm_3uav.rviz" >/dev/null 2>&1; then
    rosparam set use_sim_time true 2>/dev/null || true
    setsid rosrun rviz rviz -d "$HOME/swarm_ws/src/swarm_bridge/rviz/swarm_3uav.rviz" __name:=swarm_rviz > /tmp/swarm_rviz.log 2>&1 < /dev/null &
    sleep 2.0
  fi
fi

echo "=== [6/6] 启动林下巡检节点 (真实 PX4 + 真实 FAST-LIVO2 + 零人工延迟/噪点) ==="
python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/swarm_inspector_node.py" \
  --uavs uav1 \
  --xmin "$XMIN" --xmax "$XMAX" --ymin "$YMIN" --ymax "$YMAX" \
  --agl "$AGL" --standoff "$STANDOFF" --done-frac 0.95 \
  --explore-sec 75.0 --scan-sec 0.0 \
  --vmax "$VMAX" --obs-safe "$OBS_SAFE" --battery-sec "$BATTERY_SEC" --save-map
