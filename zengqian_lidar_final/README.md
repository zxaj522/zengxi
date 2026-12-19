# RC2027 单人仿真考核（考生发题包）

请先阅读同目录的 **`RC2027_仿真考核任务书.pdf`**（2 页简明版）。

## 1. 构建与启动（Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11）

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash

# 启动仿真（方向 A 迷宫 / 方向 B 独立开阔空间；默认随机生成红色立方体）
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar  sensor_profile:=student gui:=true rviz:=true
ros2 launch rc2027_exam exam_sim.launch.py track:=vision sensor_profile:=student gui:=true rviz:=true
```

另开终端启动你的任务节点或工具：

```bash
source /opt/ros/humble/setup.bash && source install/local_setup.bash
ros2 run rc2027_exam exam_teleop                                   # 方向 A 手动遥控采图
ros2 launch rc2027_exam student_lidar_slam.launch.py               # 方向 A 建图入口
ros2 launch rc2027_exam student_lidar_nav.launch.py                # 方向 A 定位+导航入口
ros2 launch rc2027_exam view_map.launch.py map:=/路径/maze.yaml pcd:=/路径/maze.pcd
ros2 launch rc2027_exam student_vision_task.launch.py              # 方向 B 视觉识别+定位+正对 20cm 停靠
```

## 2. 你需要修改/提交的内容

1. 传感器模块：`src/rc2027_exam/urdf/modules/lidar_module.urdf.xml` 或 `camera_module.urdf.xml`
2. 你的算法节点、配置文件（YAML）与启动文件（launch）
3. 方向 A 建图产物：放到本工作空间 `maps/maze.yaml`、`maps/maze.pgm`（3D 含 `maps/maze.pcd`）
4. 工程报告：复制本目录 `REPORT_TEMPLATE.md` 为 `REPORT.md` 并完整填写

## 3. 现场上机测试目录放置

测试时请将本工作空间重命名为 **`<姓名_方向>`**（如 `zhangsan_lidar` 或 `lisi_vision`），完整放入考核机的 `rc2027_exam/` 目录下，**不要修改考核机原有的 `rc2027_exam/src/`**。
