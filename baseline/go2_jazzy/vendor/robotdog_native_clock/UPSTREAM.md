# 原生仿真时间兼容组件

本目录的 `upstream/` 来自 ros-controls/ros2_control 4.48.1，固定提交与原件哈希见 `provenance.json`。原始版权头和Apache-2.0许可保留在源码与LICENSE中；这里的许可说明只针对这个上游派生组件，不改变仓库其他部分的许可。

修改位于原 `controller_manager.cpp` 的控制器更新函数：仿真ROS时间且传入时间非零时，使用Gazebo已经传入的物理步时间计算周期并传给控制器；初始零时间和非仿真回退保持原逻辑。依据是上游[issue 3683](https://github.com/ros-controls/ros2_control/issues/3683)与[PR 3684](https://github.com/ros-controls/ros2_control/pull/3684)，不宣称是本项目首创。

它以独立ROS包构建同ABI的运行库，原发行版软件包与 `/opt/ros` 文件不被覆盖。只有已核对的4.48.1及对应三个公开头文件匹配时才构建修正版；其他版本保留原库，不盲目移植补丁。新机安装和“应用工程更新”沿原colcon入口构建，无Windows盘符、显卡型号或笔记本/台式机专属路径。

运行入口由 `control_clock.py` 校验实际版本、公开头文件和构建状态后选择库。`ROBOTDOG_CONTROL_CLOCK=system` 可在重新启动仿真时使用原库；`native` 可用于要求修正必须生效的验证，未满足条件会明确失败；默认 `auto` 在未验证版本上保留原库并告知未启用修正。
