#!/usr/bin/env bash
# ============================================================
#  Complete Real Simulation Stack (NO artificial delay / noise / fake drift!)
#  AirSim PX4Multirotor (MID-360S -22.5 deg) + PX4 SITL + MAVROS
#  + FAST-LIVO2 (TwinSim_mid360s.yaml -> strictly HORIZONTAL ground & vertical trunks!)
#  + Dual RViz:
#      1) fast_livo2.rviz         (Real-time horizontal SLAM point cloud)
#      2) swarm_forest_explore.rviz (Explore/FUEL-style rainbow-Z map + tree coverage + path + FPV)
#
#  Usage:
#    1. Double-click Desktop '打开松树林_新版(真实材质+加密).cmd' -> click green Play
#    2. Run: bash ~/single_px4_livo_all.sh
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
BATTERY_SEC="${BATTERY_SEC:-0}"
STOP_COV="${STOP_COV:-0.95}"
STOP_DONE_RATIO="${STOP_DONE_RATIO:-0.90}"
STOP_MIN_SEC="${STOP_MIN_SEC:-180}"
STOP_MAX_SEC="${STOP_MAX_SEC:-1800}"
STOP_EXPLORE_FRAC="${STOP_EXPLORE_FRAC:-0.85}"
RVIZ="${RVIZ:-1}"
START=$(date +%s)

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash
source "$HOME/swarm_ws/devel/setup.bash"
CATKIN_SETUP_UTIL_ARGS="--extend" source "$HOME/twin_ws/devel/setup.bash"
unset CATKIN_SETUP_UTIL_ARGS
ROOT="$HOME/twin_ws/src/FAST-LIVO2"

el() { echo $(( $(date +%s) - START )); }
port_open() {
  ss -tuln 2>/dev/null | grep -q ":$1" && return 0
  ss -uln  2>/dev/null | grep -q ":$1" && return 0
  tmux capture-pane -p -t px4 2>/dev/null | tail -40 | grep -q "port $1" && return 0
  return 1
}

chmod +x "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.py "$HOME/swarm_ws/src/swarm_bridge/scripts/"*.sh 2>/dev/null || true

echo "=== [1/7] 检查 AirSim RPC 41451 (需已加载 PineForestV4_Realism 并点 Play) (t=$(el)s) ==="
if ! timeout 3 bash -c "echo > /dev/tcp/127.0.0.1/41451" 2>/dev/null; then
  echo "  [X] AirSim 41451 不可连 —— 请先打开 UE4 并点击 Play"; exit 1
fi

echo "=== [2/7] 清理旧巡检/SLAM节点并确保 ROS master 运行 (t=$(el)s) ==="
pkill -9 -f "swarm_inspector_node.py" 2>/dev/null || true
pkill -9 -f "swarm_global_mapper.py" 2>/dev/null || true
pkill -9 -f "airsim_swarm_bridge.py" 2>/dev/null || true
pkill -9 -f "slam_odom_bridge.py" 2>/dev/null || true
pkill -9 -f "px4_offboard_adapter.py" 2>/dev/null || true
pkill -f "fastlivo_mapping" 2>/dev/null || true
sleep 1

if ! timeout 2 rosnode list >/dev/null 2>&1; then
  setsid rosmaster --core -p 11311 > /tmp/rosmaster.log 2>&1 < /dev/null &
  for i in $(seq 1 30); do
    timeout 2 rosnode list >/dev/null 2>&1 && break
    sleep 1
  done
  rosparam set /rosdistro noetic 2>/dev/null || true
  rosparam set /rosversion 1.17.4 2>/dev/null || true
  setsid rosrun rosout rosout __name:=rosout > /tmp/rosout.log 2>&1 < /dev/null &
  sleep 1.5
fi
rosparam set use_sim_time true 2>/dev/null || true

echo "=== [3/7] 启动 PX4 SITL + twin_bridge 并验证 LockStep /clock 与 MAVLink 14610 (t=$(el)s) ==="
px4_restarted=0
if ! pgrep -f "bin/px4" >/dev/null 2>&1 || ! ss -tn 2>/dev/null | grep -E "ESTAB.*:4560|:4560.*ESTAB" >/dev/null 2>&1; then
  echo "  [i] 启动/重建 PX4 SITL 会话 (旧连接已断开或未启动)..."
  pkill -9 -f "bin/px4" 2>/dev/null || true
  tmux kill-session -t px4 2>/dev/null || true
  sleep 1
  tmux new-session -d -s px4
  tmux set-option -t px4 remain-on-exit on 2>/dev/null || true
  tmux send-keys -t px4 "cd ~/PX4-AirSim && make px4_sitl_default none_iris 2>&1 | tee /tmp/px4_run.log" Enter
  px4_restarted=1
fi
if [ $px4_restarted -eq 1 ] || ( ! pgrep -f "twin_bridge/scripts/bridge.py" >/dev/null 2>&1 && ! pgrep -f "twin_sensor_bridge" >/dev/null 2>&1 ); then
  pkill -f "twin_bridge/scripts/bridge.py" 2>/dev/null || true
  pkill -f "twin_sensor_bridge" 2>/dev/null || true
  sleep 0.5
  setsid roslaunch twin_bridge bridge.launch host:=127.0.0.1 imu_rate:=220 rgb_rate:=15 depth_rate:=5 > /tmp/bridge.log 2>&1 < /dev/null &
fi

ok4560=0
for i in $(seq 1 30); do
  if ss -tn 2>/dev/null | grep -E "ESTAB.*:4560|:4560.*ESTAB" >/dev/null 2>&1; then
    ok4560=1; echo "  [OK] PX4 <-> AirSim TCP 4560 已连接 ($(el)s)"; break
  fi
  [ $((i % 4)) -eq 0 ] && echo "  ... 等待 PX4 连接 AirSim TCP 4560 ($(el)s)"
  sleep 2
done
[ $ok4560 -eq 0 ] && { echo "  [X] 4560 未连接，请确认 UE4 已点 Play 且 settings.json 为 PX4"; exit 1; }

okclk=0
for i in $(seq 1 12); do
  if timeout 4 rostopic hz /clock 2>/dev/null | grep -q "average"; then
    okclk=1; echo "  [OK] /clock 步进正常 ($(el)s)"; break
  fi
  if [ $i -eq 4 ]; then
    echo "  [!] /clock 暂无输出，自动重启 twin_bridge..."
    pkill -f "twin_bridge/scripts/bridge.py" 2>/dev/null || true
    pkill -f "twin_sensor_bridge" 2>/dev/null || true
    sleep 1
    setsid roslaunch twin_bridge bridge.launch host:=127.0.0.1 imu_rate:=220 rgb_rate:=15 depth_rate:=5 > /tmp/bridge.log 2>&1 < /dev/null &
  else
    echo "  ... 等待 /clock 步进 ($(el)s)"
  fi
  sleep 1.5
done
[ $okclk -eq 0 ] && { echo "  [X] /clock 冻结，请检查 UE4 是否处于 Play 状态及 /tmp/px4_run.log"; exit 1; }

if ! port_open 14610; then
  tmux send-keys -t px4 "mavlink start -u 14610 -o 14611" Enter 2>/dev/null || true
  sleep 2
fi
for pair in LOCAL_POSITION_NED:50 ATTITUDE:50 HIGHRES_IMU:20; do
  tmux send-keys -t px4 "mavlink stream -u 14610 -s ${pair%%:*} -r ${pair##*:}" Enter 2>/dev/null || true
  sleep 0.4
done
for s in ODOMETRY ATTITUDE_QUATERNION RC_CHANNELS SERVO_OUTPUT_RAW VFR_HUD GLOBAL_POSITION_INT; do
  tmux send-keys -t px4 "mavlink stream -u 14610 -s $s -r 0" Enter 2>/dev/null || true
  sleep 0.3
done

echo "=== [4/7] 直接以精确 -22.5deg 外参启动 FAST-LIVO2 (水平地面 + 竖直树干) (t=$(el)s) ==="
for i in $(seq 1 20); do
  if timeout 4 rostopic echo -n 1 /twin/lidar/points_preview/header >/dev/null 2>&1; then break; fi
  sleep 2
done
rosparam load "$ROOT/config/TwinSim_mid360s.yaml"
rosparam load "$ROOT/config/TwinSim_camera.yaml" /laserMapping
rosparam set /pcd_save/pcd_save_en false
setsid rosrun fast_livo fastlivo_mapping __name:=laserMapping > /tmp/fastlivo.log 2>&1 < /dev/null &

ok_livo=0
for attempt in 1 2 3; do
  for i in $(seq 1 12); do
    if timeout 4 rostopic echo -n 1 /aft_mapped_to_init/header >/dev/null 2>&1; then
      ok_livo=1; echo "  [OK] FAST-LIVO2 水平建图就绪 (/aft_mapped_to_init & /cloud_registered, $(el)s)"; break
    fi
    sleep 1.5
  done
  [ $ok_livo -eq 1 ] && break
  echo "  [!] 重启 FAST-LIVO2 (第${attempt}次)... (最近日志: $(tail -n 1 /tmp/fastlivo.log 2>/dev/null || true))"
  pkill -f "fastlivo_mapping" 2>/dev/null || true
  sleep 1.5
  setsid rosrun fast_livo fastlivo_mapping __name:=laserMapping > /tmp/fastlivo.log 2>&1 < /dev/null &
done
[ $ok_livo -eq 0 ] && { echo "  [X] FAST-LIVO2 未出数据，查 /tmp/fastlivo.log"; exit 1; }

echo "=== [5/7] 连接 MAVROS (udp://:14611@127.0.0.1:14610) (t=$(el)s) ==="
if ! pgrep -f "mavros_node" >/dev/null 2>&1; then
  setsid roslaunch mavros px4.launch fcu_url:=udp://:14611@127.0.0.1:14610 > /tmp/mavros.log 2>&1 < /dev/null &
fi
ok_mav=0
for i in $(seq 1 25); do
  if timeout 4 rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True"; then
    ok_mav=1; echo "  [OK] MAVROS 已连 PX4 ($(el)s)"; break
  fi
  sleep 1.5
done
[ $ok_mav -eq 0 ] && { echo "  [X] MAVROS 未连上 PX4，查 /tmp/mavros.log"; exit 1; }

echo "=== [6/7] 启动 PX4+FAST-LIVO2 适配桥 + 树干覆盖建图 + 双 RViz (SLAM + 林下探索) (t=$(el)s) ==="
setsid python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/px4_offboard_adapter.py" \
  --ns uav1 --vehicle PX4 --slam-topic /aft_mapped_to_init --lidar-in /twin/lidar/points_preview \
  > /tmp/px4_adapter.log 2>&1 < /dev/null &
sleep 1.5

rosparam set /swarm_global_mapper/uav_namespaces "uav1"
rosparam set /swarm_global_mapper/world_cloud_topic "/cloud_registered"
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
  rosparam set use_sim_time true 2>/dev/null || true
  # RViz #1: FAST-LIVO2 实时水平 SLAM 点云视图
  if ! pgrep -f "fast_livo2.rviz" >/dev/null 2>&1; then
    setsid rosrun rviz rviz -d "$ROOT/rviz_cfg/fast_livo2.rviz" __name:=slam_rviz > /tmp/slam_rviz.log 2>&1 < /dev/null &
    sleep 1.5
  fi
  # RViz #2: 仿 explore_fuel_FINAL.rviz 的林下探索+树干覆盖+规划轨迹+相机视图
  if ! pgrep -f "swarm_forest_explore.rviz" >/dev/null 2>&1; then
    setsid rosrun rviz rviz -d "$HOME/swarm_ws/src/swarm_bridge/rviz/swarm_forest_explore.rviz" __name:=forest_explore_rviz > /tmp/swarm_rviz.log 2>&1 < /dev/null &
    sleep 2.0
  fi
fi

echo "=== [7/7] 启动林下自主巡检 (真实 PX4 + 水平 FAST-LIVO2 + 真实环境, t=$(el)s) ==="
python3 "$HOME/swarm_ws/src/swarm_bridge/scripts/swarm_inspector_node.py" \
  --uavs uav1 \
  --xmin "$XMIN" --xmax "$XMAX" --ymin "$YMIN" --ymax "$YMAX" \
  --agl "$AGL" --standoff "$STANDOFF" --done-frac 0.95 \
  --explore-sec 75.0 --scan-sec 0.0 \
  --vmax "$VMAX" --obs-safe "$OBS_SAFE" --battery-sec "$BATTERY_SEC" \
  --stop-cov "$STOP_COV" --stop-done-ratio "$STOP_DONE_RATIO" \
  --stop-min-sec "$STOP_MIN_SEC" --stop-max-sec "$STOP_MAX_SEC" \
  --stop-explore-frac "$STOP_EXPLORE_FRAC" --save-map
