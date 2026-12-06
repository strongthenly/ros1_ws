cmake_minimum_required(VERSION 3.0.2)
project(swarm_bridge)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/airsim_swarm_bridge.py
  scripts/demo_formation_3uav.py
  scripts/swarm_safe_controller.py
  scripts/swarm_global_mapper.py
  scripts/swarm_inspector_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
