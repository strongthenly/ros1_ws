#!/usr/bin/env bash
# ============================================================
#  3-UAV Under-Canopy Cooperative Forest Inspection Script (EXPLORE -> SCAN -> RTH)
#  Replaces snake scanning with true forestry tree-trunk active scanning + full Collision Report!
#
#  Usage:
#    bash ~/swarm_test_all.sh            # default (inspect): bridge + M2 trunk mapper + clean RViz + 3-UAV EXPLORE->SCAN->RTH + Collision Report
#    bash ~/swarm_test_all.sh inspect-only # run 3-UAV inspection on already-running bridge + mapper + RViz
#    bash ~/swarm_test_all.sh bridge     # bridge + M2 mapper + clean RViz only (no takeoff)
#    bash ~/swarm_test_all.sh rviz       # reopen clean RViz only (reuses running bridge & map)
#    bash ~/swarm_test_all.sh stop       # stop all swarm nodes (keeps rosmaster alive)
#
#  Key env overrides:
#    XMIN=-45 XMAX=40 YMIN=-30 YMAX=45   (inspection zone bounds; set -80/50/-35/80 for full 130x115m map)
#    AGL=2.0                             (under-canopy flight height AGL m, hard-clamped +1.1~+3.2m)
#    EXPLORE_SEC=90  SCAN_SEC=180        (EXPLORE / SCAN phase budgets in seconds)
#    VMAX=1.7  OBS_SAFE=0.85  UAV_SAFE=1.65
#    VOXEL_SIZE=0.18  SAVE_MAP=1  LAND=0  RVIZ=1
# ============================================================
set -e

MODE="${1:-inspect}"
RVIZ="${RVIZ:-1}"
ENABLE_LIDAR="${ENABLE_LIDAR:-true}"
LIDAR_RATE="${LIDAR_RATE:-5.0}"
VOXEL_SIZE="${VOXEL_SIZE:-0.18}"
XMIN="${XMIN:--45.0}"
XMAX="${XMAX:-40.0}"
YMIN="${YMIN:--30.0}"
YMAX="${YMAX:-45.0}"
AGL="${AGL:-2.0}"
EXPLORE_SEC="${EXPLORE_SEC:-90.0}"
SCAN_SEC="${SCAN_SEC:-180.0}"
VMAX="${VMAX:-1.7}"
OBS_SAFE="${OBS_SAFE:-0.85}"
UAV_SAFE="${UAV_SAFE:-1.65}"
SAVE_MAP="${SAVE_MAP:-1}"
LAND="${LAND:-0}"
START=$(date +%s)

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash
source "$HOME/swarm_ws/devel/setup.bash"

el() { echo $(( $(date +%s) - START )); }

launch_rviz_if_needed() {
  if [ "$RVIZ" != "1" ]; then
    return 0
  fi
  if pgrep -f "swarm_3uav.rviz" >/dev/null 2>&1; then
    echo "  swarm_rviz 已在运行，直接复用 (t=$(el)s)"
  else
    echo "  正在拉起清爽版 swarm_rviz（树干带点云 + 绿/橙/红树干覆盖柱 + 三机分配视点射线 + 碰撞红点）(t=$(el)s)..."
    setsid rosrun rviz rviz -d "$HOME/swarm_ws/src/swarm_bridge/rviz/swarm_3uav.rviz" __name:=swarm_rviz > /tmp/swarm_rviz.log 2>&1 < /dev/null &
    sleep 2.5
    echo "  swarm_rviz 已启动（日志: /tmp/swarm_rviz.log）(t=$(el)s)"
  fi
}

run_inspector() {
  EXTRA_FLAGS=""
  [ "$LAND" = "1" ] && EXTRA_FLAGS="$EXTRA_FLAGS --land"
  [ "$SAVE_MAP" = "1" ] && EXTRA_FLAGS="$EXTRA_FLAGS --save-map"
  rosrun swarm_bridge swarm_inspector_node.py \
    --xmin "$XMIN" --xmax "$XMAX" --ymin "$YMIN" --ymax "$YMAX" \
    --agl "$AGL" --explore-sec "$EXPLORE_SEC" --scan-sec "$SCAN_SEC" \
    --vmax "$VMAX" --obs-safe "$OBS_SAFE" --uav-safe "$UAV_SAFE" $EXTRA_FLAGS
}

if [ "$MODE" = "stop" ]; then
  bash "$HOME/swarm_ws/src/swarm_bridge/scripts/swarm_stop.sh"
  exit 0
fi

if [ "$MODE" = "inspect-only" ]; then
  echo "=== 在现有桥+M2树干建图上运行三机林下协同巡检 (EXPLORE->SCAN->RTH) ==="
  run_inspector
  exit 0
fi

if [ "$MODE" = "rviz" ]; then
  if pgrep -f "airsim_swarm_bridge.py" >/dev/null 2>&1 && timeout 2 rosnode list 2>/dev/null | grep -q "/airsim_swarm_bridge"; then
    echo "=== 复用已在运行的 airsim_swarm_bridge（保留轨迹与建图）==="
    RVIZ=1 launch_rviz_if_needed
    exit 0
  fi
  MODE="bridge"
  RVIZ=1
fi

echo "=== [1/7] 清理旧的 swarm 残留进程 (t=$(el)s) ==="
pkill -9 -f "swarm_inspector_node.py" 2>/dev/null || true
pkill -9 -f "swarm_safe_controller.py" 2>/dev/null || true
pkill -9 -f "demo_formation_3uav.py" 2>/dev/null || true
pkill -9 -f "swarm_global_mapper.py" 2>/dev/null || true
pkill -9 -f "airsim_swarm_bridge.py" 2>/dev/null || true
pkill -9 -f "swarm_3uav.launch" 2>/dev/null || true
sleep 0.5

echo "=== [2/7] 检查 AirSim 41451 与 3 机状态 (t=$(el)s) ==="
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
    if len(vehicles) < 3:
        print("  ERROR: 车辆数不足 3 架，请确认已切换 settings.swarm_3uav.json 并重启 UE4Editor 点 Play。")
        sys.exit(1)
    for v in vehicles[:3]:
        st = rpc.call("getMultirotorState", [v])
        p = st["kinematics_estimated"]["position"]
        print(f"    {v}: local_ned=({p['x_val']:.2f}, {p['y_val']:.2f}, {p['z_val']:.2f})")
except Exception as e:
    print(f"  ERROR: 连不上 AirSim 127.0.0.1:41451 ({e})")
    sys.exit(1)
finally:
    rpc.close()
PY

echo "=== [3/7] 启动/复用 ROS master（约 4 秒）(t=$(el)s) ==="
if ! timeout 2 rosnode list >/dev/null 2>&1; then
  setsid rosmaster --core -p 11311 > /tmp/swarm_rosmaster.log 2>&1 < /dev/null &
  READY=0
  for i in $(seq 1 30); do
    if timeout 2 rosnode list >/dev/null 2>&1; then
      READY=1
      break
    fi
    printf "  waiting rosmaster... %ds\r" "$i"
    sleep 1
  done
  echo ""
  if [ "$READY" -ne 1 ]; then
    echo "  ERROR: rosmaster 启动超时，日志见 /tmp/swarm_rosmaster.log"
    exit 1
  fi
  rosparam set /rosdistro noetic >/dev/null 2>&1 || true
  rosparam set /rosversion 1.17.4 >/dev/null 2>&1 || true
  setsid rosrun rosout rosout __name:=rosout > /tmp/swarm_rosout.log 2>&1 < /dev/null &
  sleep 1
  echo "  rosmaster + rosout 就绪 (t=$(el)s)"
else
  echo "  rosmaster 已在运行，直接复用 (t=$(el)s)"
fi

echo "=== [4/7] 启动零排队多机桥（含实时 CollisionInfo 事件流）(t=$(el)s) ==="
rosparam load "$HOME/swarm_ws/src/swarm_bridge/config/swarm_3uav.yaml" /airsim_swarm_bridge
rosparam set /airsim_swarm_bridge/enable_lidar "$ENABLE_LIDAR"
rosparam set /airsim_swarm_bridge/lidar_rate "$LIDAR_RATE"
setsid rosrun swarm_bridge airsim_swarm_bridge.py __name:=airsim_swarm_bridge > /tmp/swarm_bridge.log 2>&1 < /dev/null &

if ! python3 - <<'PY'
import sys, time
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

rospy.init_node("swarm_bringup_probe", anonymous=True)
enable_lidar = str(rospy.get_param("/airsim_swarm_bridge/enable_lidar", True)).lower() == "true"

deadline = time.monotonic() + 15.0
while time.monotonic() < deadline:
    ok_all = True
    summary = []
    for ns in ("uav1", "uav2", "uav3"):
        try:
            o = rospy.wait_for_message(f"/{ns}/odom", Odometry, timeout=1.5)
            p = o.pose.pose.position
            s = f"/{ns}: pos=({p.x:.2f},{p.y:.2f},{p.z:.2f})"
            if enable_lidar:
                c = rospy.wait_for_message(f"/{ns}/lidar", PointCloud2, timeout=2.0)
                n_pts = c.width * c.height
                s += f" lidar={n_pts}pts"
                if n_pts == 0:
                    ok_all = False
            summary.append(s)
        except Exception as e:
            ok_all = False
            summary.append(f"/{ns}: WAIT({e})")
    if ok_all:
        print("  多机数据流全部就绪 ✓")
        for line in summary:
            print("   ", line)
        sys.exit(0)
    time.sleep(0.5)

print("  ERROR: 等待 /uav1..3/odom 或 lidar 超时！")
sys.exit(1)
PY
then
  tail -n 30 /tmp/swarm_bridge.log || true
  exit 1
fi

echo "=== [5/7] 启动实时树干检测与 (θ,z) 覆盖率建图节点 (voxel=${VOXEL_SIZE}m) (t=$(el)s) ==="
rosparam set /swarm_global_mapper/voxel_size "$VOXEL_SIZE"
rosparam set /swarm_global_mapper/pub_rate 0.8
rosparam set /swarm_global_mapper/roi_xmin "$XMIN"
rosparam set /swarm_global_mapper/roi_xmax "$XMAX"
rosparam set /swarm_global_mapper/roi_ymin "$YMIN"
rosparam set /swarm_global_mapper/roi_ymax "$YMAX"
setsid rosrun swarm_bridge swarm_global_mapper.py __name:=swarm_global_mapper > /tmp/swarm_mapper.log 2>&1 < /dev/null &
sleep 1.0
echo "  swarm_global_mapper 已启动（日志: /tmp/swarm_mapper.log）(t=$(el)s)"

echo "=== [6/7] 启动清爽版 RViz 可视化（RVIZ=$RVIZ）(t=$(el)s) ==="
launch_rviz_if_needed

if [ "$MODE" = "bridge" ]; then
  echo "=== [7/7] bridge + mapper + 清爽 RViz 就绪（未起飞，总耗时 $(el)s）==="
  echo "  随时开始三机林下协同巡检: bash ~/swarm_test_all.sh inspect-only"
  echo "  停止所有节点:             bash ~/swarm_test_all.sh stop"
  exit 0
fi

echo "=== [7/7] 启动三机林下协同巡检（EXPLORE ${EXPLORE_SEC}s -> SCAN ${SCAN_SEC}s -> RTH, AGL=${AGL}m）(t=$(el)s) ==="
echo "  提示: 随时按 Ctrl+C 结束，脚本仍会自动打印并保存完整《碰撞与安全报告》！"
run_inspector || true
echo "=== 巡检完成 (总耗时 $(el)s) | 报告与产物: ~/swarm_ws/output/{collision_report_*.md, collision_events_*.csv, trees_coverage_*.csv, global_map_*.pcd} ==="
