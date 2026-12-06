SHELL := /bin/bash

.PHONY: lint test build

lint:
	python3 -c "import ast, glob; [ast.parse(open(f).read()) for f in glob.glob('src/swarm_bridge/scripts/*.py') + glob.glob('src/swarm_bridge/tests/*.py')]"
	python3 -c "import xml.etree.ElementTree as ET; ET.parse('src/swarm_bridge/launch/swarm_3uav.launch'); ET.parse('src/swarm_bridge/launch/single_uav.launch'); ET.parse('src/swarm_bridge/package.xml')"
	bash -n src/swarm_bridge/scripts/check_swarm_health.sh
	bash -n src/swarm_bridge/scripts/swarm_stop.sh
	bash -n src/swarm_bridge/scripts/swarm_test_all.sh
	bash -n src/swarm_bridge/scripts/single_test_all.sh
	@echo "LINT OK"

test: lint
	python3 src/swarm_bridge/tests/test_single_uav_95.py
	python3 src/swarm_bridge/tests/test_offline.py
	source /opt/ros/noetic/setup.bash && source devel/setup.bash && roslaunch --nodes swarm_bridge swarm_3uav.launch >/dev/null && roslaunch --dump-params swarm_bridge swarm_3uav.launch >/dev/null
	source /opt/ros/noetic/setup.bash && source devel/setup.bash && roslaunch --nodes swarm_bridge single_uav.launch >/dev/null && roslaunch --dump-params swarm_bridge single_uav.launch >/dev/null
	@echo "OFFLINE TEST + ROSLAUNCH CHECK OK"

build:
	source /opt/ros/noetic/setup.bash && catkin_make
