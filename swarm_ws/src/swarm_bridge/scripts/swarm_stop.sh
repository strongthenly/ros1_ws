#!/usr/bin/env bash
# Clean stop for swarm_bridge stack. Keeps roscore/rosmaster running by default; pass --all to stop master too.
STOP_ALL=0
for arg in "$@"; do
  if [ "$arg" = "--all" ]; then
    STOP_ALL=1
  fi
done

export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
source /opt/ros/noetic/setup.bash >/dev/null 2>&1 || true

for node in /swarm_tree_inspector /swarm_safe_controller /demo_formation_3uav /swarm_global_mapper /airsim_swarm_bridge /swarm_rviz; do
  rosnode kill "$node" >/dev/null 2>&1 || true
done
sleep 0.5

pkill -9 -f "swarm_inspector_node.py" >/dev/null 2>&1 || true
pkill -9 -f "swarm_safe_controller.py" >/dev/null 2>&1 || true
pkill -9 -f "demo_formation_3uav.py" >/dev/null 2>&1 || true
pkill -9 -f "swarm_global_mapper.py" >/dev/null 2>&1 || true
pkill -9 -f "airsim_swarm_bridge.py" >/dev/null 2>&1 || true
pkill -x rviz >/dev/null 2>&1 || true

if [ "$STOP_ALL" -eq 1 ]; then
  pkill -x rosmaster >/dev/null 2>&1 || true
  pkill -x roscore >/dev/null 2>&1 || true
  echo "Stopped all swarm nodes + rviz + rosmaster."
else
  echo "Stopped swarm controller/mapper/bridge/rviz (rosmaster kept alive; pass --all to stop master)."
fi
