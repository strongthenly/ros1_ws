# ros1_ws

ros1-twin（WSL, ROS Noetic）中的工作区源码：
- `ros1_ws/` 控制与工具脚本
- `twin_ws/` AirSim 孪生桥接 + FAST-LIVO2
- `fuel_ws/` FUEL 探索 + fuel_bridge（含 PATCH-v1/v2 补丁）
- `super_sim_ws/` SUPER 规划
- `swarm_ws/` 单机/多机林下树干 2D >=95% 覆盖巡检（MID-360S -22.5° 外参旋平、垂直柱峰值检树、持久冻结树表、净空居中 A*、预存任务接力激活与单一 CBF 护栏）
- `airsim_settings/` 单机前倾 MID-360S AirSim 配置文件
- `scripts/` 一键启动/停止脚本（含 `single_test_all.sh` / `swarm_test_all.sh`）

编译：在各工作区目录执行 `catkin_make`。第三方来源见 THIRD_PARTY.md。
