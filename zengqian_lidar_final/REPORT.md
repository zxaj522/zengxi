# RC2027 方向 A 激光雷达迷宫：端到端验收报告

> 验收日期：2026-12-19。正式 2D 地图由本人手动建图并保存；本报告只记录后续工程实现、静态验证和自主导航测试，未覆盖正式 `maps/maze.yaml`、`maps/maze.pgm`。

## 1. 包结构、构建与复现命令

**最终工作空间**：`~/rc2027_exam/zengqian_lidar/`

```text
zengqian_lidar/
├── src/rc2027_exam/              # 唯一参与构建的独立 ROS 2 包
│   ├── config/exam.rviz          # 2D 默认视图（TopDownOrtho, Angle=0, 3D 关闭）
│   ├── config/exam_3d.rviz       # 3D 点云查看视图
│   ├── config/exam_controllers.yaml
│   ├── config/mapper_params_online_async.yaml
│   ├── launch/exam_sim.launch.py
│   ├── launch/student_lidar_slam.launch.py   # 2D slam_toolbox 建图入口
│   ├── launch/student_lidar_nav.launch.py    # 定位+任务+看门狗+3D 累计
│   ├── rc2027_exam/student_lidar_localization.py
│   ├── rc2027_exam/student_lidar_mission.py
│   ├── rc2027_exam/student_lidar_velocity_guard.py
│   ├── rc2027_exam/student_lidar_map_cloud.py
│   ├── rc2027_exam/save_map_cloud.py
│   ├── urdf/modules/lidar_module.urdf.xml
│   └── worlds/ models/ ...
├── maps/
│   ├── maze.yaml                 # 用户正式 2D 地图（未修改）
│   ├── maze.pgm                  # 用户正式 2D 地图（未修改）
│   ├── maze.yaml.bak / .pgm.bak  # 用户备份（保留）
│   └── maze.pcd                  # 本轮由 /exam/map_cloud 导出
├── docs/test/                    # 测试地图、e2e 监视日志、看门狗日志
├── docs/screenshots/             # RViz 2D/3D 截图
├── docs/drafts/                  # 禁用的 3D NDT 草稿（COLCON_IGNORE）
├── REPORT.md
└── docs/AI_USAGE.md
```

**构建与加载**：

```bash
cd ~/rc2027_exam/zengqian_lidar
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

**复现 2D 建图入口（本人已完成正式地图）**：

```bash
# 终端 1
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student \
  lidar_dim:=3d lidar_type:=cpu gui:=true rviz:=true
# 终端 2
ros2 launch rc2027_exam student_lidar_slam.launch.py
# 终端 3：本人手动控制
ros2 run rc2027_exam exam_teleop
```

**本轮端到端导航测试（由本机执行，不读 Gazebo 真值）**：

```bash
# 终端 1
ros2 launch rc2027_exam exam_sim.launch.py track:=lidar sensor_profile:=student \
  lidar_dim:=3d lidar_type:=cpu gui:=false rviz:=false cube_preset:=random cube_seed:=2
# 终端 2
ros2 launch rc2027_exam student_lidar_nav.launch.py
# 发布评测目标（PoseStamped, frame_id=map）
ros2 topic pub --qos-durability transient_local --qos-reliability reliable --rate 2 \
  /exam/mission/goal geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 4.65, y: 5.40, z: 0.0}, orientation: {z: 0.0, w: 1.0}}}"
```

**3D 点云保存**：

```bash
ros2 run rc2027_exam save_map_cloud \
  --ros-args -p output:=/home/zxajubuntu/rc2027_exam/zengqian_lidar/maps/maze.pcd
ros2 service call /exam/save_map_cloud std_srvs/srv/Trigger
```

**说明**：3D NDT 草稿在 `docs/drafts/rc2027_lidar3d`，带 `COLCON_IGNORE`，不参与构建，不启用；原 `rc2027_exam` 包未再修改，最终成果只依赖本独立工作空间。

## 2. 雷达安装、支架与外参

| 项目 | 值 |
|---|---|
| `exam_lidar_mount` 相对 `exam_base_footprint` | (-0.02, 0, 0.225) m |
| `exam_lidar_link` 相对 `exam_lidar_mount` | (0, 0, 0.10) m（机械支架） |
| `exam_lidar_link` 相对 `exam_base_footprint` | (-0.02, 0, 0.325) m |
| 3D / 2D 频率 | 16 线 / ≥8 Hz；`/exam/scan` 约 14.9 Hz |

- 自遮挡根因：`exam_bot_base.urdf` 的 `exam_sensor_deck` 顶面为 0.225 m，原 2D 雷达与平台顶面同高，扫描到自身平台，出现 0.12–0.24 m 自击回波和放射状地图。
- 固定支架将雷达抬高 0.10 m 到 0.325 m；挂点 `exam_lidar_mount` 仍保持任务书指定的 0.225 m。
- 外参验证：
  ```bash
  ros2 run tf2_ros tf2_echo exam_base_footprint exam_lidar_link
  # Translation: [-0.020, 0.000, 0.325]
  ```
- TF 链：`map→exam_odom`（定位）、`exam_odom→exam_base_footprint`（drive_controller）、`exam_base_footprint→exam_base_link→exam_lidar_link`（robot_state_publisher）。

## 3. 定位、导航原理与消息接口

### 3.1 无真值定位

`student_lidar_localization.py` 读取正式 `maze.yaml/pgm`，在 map 系维护 300 个粒子；运动模型使用 `exam_odom→exam_base_footprint` 轮速 TF，观测模型使用 `/exam/scan` 与地图距离场的似然；发布：

- `map→exam_odom` TF（启动即发布初始单位变换，之后 20 Hz 连续发布）；
- `/map`（147×147, res 0.05）；
- `/exam/localization/pose`（约 19.9 Hz）；
- `/exam/localization/path`（约 2 Hz）。

不读取 `/gazebo/model_states`、`get_entity_state`、Gazebo 真值 TF 或 `/gazebo/*` 位姿。

### 3.2 任务与导航

`student_lidar_mission.py`：

- 订阅 `/exam/mission/goal`（PoseStamped, map）；
- 在膨胀后的 2D occupancy map 上用 8 邻域 A* 规划全局路径；
- 采用纯追踪（lookahead 0.35 m、最大线速度 0.28 m/s、最大角速度 1.2 rad/s）跟踪路径，并在遇到大航向误差时原地转向；
- 实时 `/exam/scan` 前向扇区（<0.50 m）作安全停车/转向，用于随机红块；
- 发布 `/exam/mission/status` JSON：`track,state,pose,cmd_vel,elapsed_s,error_msg`；
- 到达判定改为 `xy_goal_tolerance=0.07 m`、`yaw_goal_tolerance=0.10 rad`：先进入 0.07 m 位置圈，再原地对准目标 yaw；两者同时满足才停车并发布 `/exam/nav/arrived`（Bool, TRANSIENT_LOCAL）。重复收到同一目标时不会把已到达状态重新置 false。

`student_lidar_velocity_guard.py` 是 `/exam/drive_controller/cmd_vel_unstamped` 的**唯一**发布者；限幅 `linear.x∈[-0.6,1.0]`、`angular.z∈[-2,2]`；`watchdog_timeout=2.0 s`，断流输出锁零。

`student_lidar_map_cloud.py` 订阅 `/exam/lidar/points`，用 `map→exam_lidar_link` 合法 TF 变换到 map，5 cm 体素累计，发布 `/exam/map_cloud`（RELIABLE+TRANSIENT_LOCAL）。

## 4. 测试结果（本轮实测）

### 4.1 2D 地图与 TF

- 正式 `maze.yaml` md5：`b52a85ee77771a1306a2d0cc78edeea8`（未变）；
- 正式 `maze.pgm` md5：`ef2b79324d6c62f65f218f0427afe440`（未变）；
- `/map`：147×147, res=0.05, origin=(-1.06, -0.945, 0)；
- `tf2_echo map exam_odom` 有持续输出，TF 链无重复发布；
- `tf2_echo exam_odom exam_base_footprint` 有持续输出；
- `/exam/localization/pose` 静态约 19.9 Hz；`/exam/localization/path` 约 2.0 Hz；
- `/exam/drive_controller/cmd_vel_unstamped`：publisher=1（velocity guard），subscription=1（drive_controller）。

### 4.2 端到端导航

两次成功测试（不同红块随机种子）：

| 测试 | 红块种子 | 结果 | 最终定位位姿 (x, y, yaw rad) | 距目标中心 | `/exam/scan` 全程最低测距 | arrived |
|---|---|---|---|---|---|---|
| e2e-1 | 2 | 到达 | (4.689, 5.389, -0.206) | 0.040 m | 约 0.73 m | 首次 true 在 monitor t≈18.2 s（发布 goal 后约 16 s） |
| e2e-2 | 3 | 到达 | (4.633, 5.419, -0.160) | 0.025 m | 约 0.75 m | 首次 true 在 monitor t≈18.8 s（发布 goal 后约 17 s） |

- 目标：`/exam/mission/goal` (4.65, 5.40), frame=map, yaw=0；由测试/评测发布，代码中无硬编码目标。
- 机器人目标区域（`maze_spec.yaml` 的 `lidar_goal_zone`）：**x∈[4.20, 4.90], y∈[5.00, 5.80], yaw allowance 20°**；两次最终中心都在该区域内（seed2 的 x=4.689、seed3 的 x=4.633，均在 4.20–4.90；y 均在 5.00–5.80）。
- **蓝框语义核对**：仿真世界里的蓝色 `goal_pad` 位于 (5.675, 5.40)，尺寸 0.80×0.95，正好在红块出生区 (x 5.40–5.95, y 5.05–5.75) 内，是红块垫；机器人目标中心是 (4.65, 5.40)，不是该蓝垫。若把 (5.675, 5.40) 作为机器人终点，将进入红块出生区，和“避开随机红块”冲突。本修复按任务书目标区 `lidar_goal_zone` 执行，没有把终点改到红块垫上。
- 修复前：`goal_tolerance=0.20 m`，车可在距 4.65 约 0.195 m 时判定到达；修复后 `xy_goal_tolerance=0.07 m`、`yaw_goal_tolerance=0.10 rad`，并增加终点原地对准。两次最终距中心 0.040/0.025 m，显著进入目标区。
- 目标/代价地图诊断：目标 (4.65, 5.40) 在正式 map 中 occupancy=0（free），到最近障碍距离 0.70 m；按 robot_radius=0.36 m 膨胀后仍 **not blocked**；A* 终点 (4.665, 5.38)，`/exam/mission/status` 的 `error_msg` 为空，无 goal in obstacle / no valid path / blocked。
- 过程：A* 全局路径 + 纯追踪 + 实时 scan 安全停车；速度经过 velocity guard 限幅；到达后状态 `arrived`、命令 0。
- 到达消息用 TRANSIENT_LOCAL 订阅复核：两次最终 `arrived=true`；到达前（含刚启动/目标重置）为 false。
- 测试期间未启动 `exam_teleop` 或 `student_lidar_slam`，最终 `cmd_vel` 只有 velocity guard 发布。
- 未读取 Gazebo 真值；到达/避障依据来自 `/exam` 话题和 TF。**最终碰撞/红块判定以考核机评测为准**；本机 `scan` 最低测距均 >0.7 m，未见接触。
- 注：两次最终定位 yaw 估计为 -0.206 / -0.160 rad；`arrived` 在进入 xy≤0.07 m 且 yaw≤0.10 rad 时首次触发，停车后粒子滤波 yaw 有约 0.1–0.2 rad 漂移。最终 yaw 仍在 `lidar_goal_zone` 的 20° 允许值内；若评测严格要求最终 yaw≤0.10 rad，需要进一步约束静止 yaw 收敛或重新对准。

### 4.3 看门狗

- 最终 guard `watchdog=2.0 s`；连续输入 0.2 时输出 0.2，断流后输出 0.0；
- 日志：`command stream timeout > 2.0s: locking zero`；满足 2.2 s 内锁零；
- 独立测试未连接车辆，仅验证守护节点输出。

### 4.4 3D 点云

- `/exam/map_cloud` 约 0.99 Hz，RELIABLE+TRANSIENT_LOCAL；
- 成功导航后通过 `save_map_cloud` Trigger 导出 `maps/maze.pcd`：**57,399** 点，约 1.58 MB；
- 点云范围：x [-0.94, 6.32], y [-0.96, 6.39], z [-0.01, 0.90] m；
- 点云是沿成功导航路径（最终一次 seed3 运行；每次重启仿真后累计器复位）累计的真实 3D 雷达点云，不是伪造；5 cm 体素，0.2–8 m 范围；
- 未覆盖正式 `maze.yaml/pgm`。

**注意/遗留风险**：3D 点云来自端到端导航路径（seed3 成功跑图），不是专门的“全迷宫覆盖探索”；遮挡区域可能不完整。正式 3D 地图如需全区域覆盖，应再用同样合规的定位/纯追踪/scan 导航按地图自由空间做一次覆盖采集。

### 4.5 RViz 记录

- 2D 默认视图：`docs/screenshots/rviz_2d_map.png`（Fixed Frame=map, TopDownOrtho, Angle=0；3D 显示关闭；仅 2D 地图、平面雷达、机器人、定位姿态/轨迹、网格）。
- 3D 云叠加视图：`docs/screenshots/rviz_map_cloud.png`（`exam_3d.rviz`，map_cloud + 2D map）。
- 当前 VM 的 rviz2 对 `Occupancy map` 图形有 GLSL 兼容警告，但 2D 截图已正常显示；验收时可在实机图形环境复核。
- e2e 监视日志：修复前 `docs/test/e2e_seed2_monitor.log`、`docs/test/e2e_seed3_monitor.log`；本轮修复后 `docs/test/e2e_seed2_tolerance_monitor.log`、`docs/test/e2e_seed3_tolerance_monitor.log`。

## 5. 开源算法/节点清单

| 模块 | 来源/算法 | 输入/输出 | 备注 |
|---|---|---|---|
| 2D 建图 | `slam_toolbox` async | `/exam/scan`→`/map`、`map→exam_odom` | 用户正式地图；导航时不启动 |
| 定位 | 自研 300 粒子 2D PF | map+scan+odom→`map→exam_odom`/pose/path | 仅合法传感器与轮速 TF |
| 导航 | 自研 A* + 纯追踪 + scan 安全停车 | goal/map/scan→`/exam/nav/cmd_vel` | 红块靠实时 scan，不用其坐标 |
| 状态 | 自研 mission | goal/pose→status/arrived | JSON/Transient Local |
| 安全 | 自研 velocity guard | 内部 cmd→最终 cmd | 唯一发布者、限幅、2.0 s 看门狗 |
| 3D 累计 | 自研点云累计 | `/exam/lidar/points`→`/exam/map_cloud` | map 系、RELIABLE+TRANSIENT_LOCAL；5 cm 体素 |
| 保存 | `nav2_map_server/map_saver_cli`、自研 `save_map_cloud` | `/map`→pgm/yaml；`/exam/map_cloud`→pcd | 正式 2D 地图只在本人建图后保存 |
| 3D 草稿 | PCL NDT 原型 | `/exam/lidar/points`、`/exam/imu` | 未启用；长走廊不稳定；docs/drafts |

## 6. 真实调参对比（≥5 项）

| 项目 | 初值/前值 | 最终 | 原因 | 实测对比 |
|---|---|---|---|---|
| 雷达 joint z | 0 m | 0.10 m（实际 0.325 m） | 消除 deck 顶面自遮挡 | 预实验：自击 0.12–0.24 m → 最小测距约 0.8 m；正式地图由本人确认 |
| `enable_odom_tf` | false（3D 临时） | true | 恢复 `exam_odom→exam_base_footprint` | TF 链验证通过；建图和导航均依赖 |
| 任务 `do_loop_closing` | false（调试） | true | 恢复闭环 | 配置已恢复；正式地图由本人手动跑图 |
| 导航控制器 | DWA（v∈[0,0.36]，lookahead 0.55） | 纯追踪（v≤0.28，lookahead 0.35）+ 原地转向 | DWA 在起点前后摆动无法出发；纯追踪稳定 | 旧 DWA 失败（卡在起点/走廊）；纯追踪 seed2、seed3 均到达，最低 scan 约 0.7 m |
| 终点容差 `xy_goal_tolerance` / `yaw_goal_tolerance` | 0.20 m / 未判定 yaw | 0.07 m / 0.10 rad + 原地对准 | 0.20 m 会在距目标 0.195 m 处提前 arrived | 修复前最终 4.455/5.399（距 0.195 m）；修复后种子2距 0.040 m、种子3距 0.025 m；arrived 只在 xy/yaw 同时满足后触发 |
| 看门狗 | 2.2 s | 2.0 s | 确保断流后 2.2 s 内锁零 | 输入 0.2→断流 0.0；日志 `timeout > 2.0s` |
| 粒子数/观测噪声 | 300 / 0.12 m | 300 / 0.12 m（保持） | 精度/CPU 折中 | 定位 19.9 Hz；静态定位位姿稳定 |
| 地图云体素 | 0.05 m | 0.05 m | 控制点数/精度 | 57,399 点、约 1.58 MB；发布约 0.99 Hz |
| 局部安全距离 | DWA 0.50 前向扇区 | 0.50 m 前向扇区 + 纯追踪停车 | 随机红块/墙体保护 | 两次 e2e 最低 scan >0.7 m；未读取红块坐标 |

## 7. 排错复盘（≥2 例）

1. **旧手动建图会话未退出，导致共享发布者和错误起点**
   - 现象：导航静态测试开始时 `map→exam_odom` 观察不到，`/exam/drive_controller/cmd_vel_unstamped` 出现额外发布者；定位初始位姿与机器人位置不符。
   - 诊断：旧 `student_lidar_slam`、`slam_toolbox`、`exam_teleop`、RViz 仍在运行，机器人停在手动建图终点。
   - 根因：测试环境未清理；teleop 与 guard 同时发速度。
   - 修复：测试前清理全部旧 ROS/仿真进程；导航时只启动 exam_sim + student_lidar_nav；不启动 exam_teleop/student_lidar_slam。
   - 复测：导航期间 cmd_vel publisher=1（guard），定位正常，两次 e2e 到达。
2. **`map→exam_odom` 在启动初期不可用**
   - 现象：`tf2_echo map exam_odom` 报 `Invalid frame ID "map"`，但 `/exam/mission/status` 已有 pose。
   - 诊断：定位节点原先只在首次扫描匹配完成后广播 TF；启动瞬间 map 帧不存在；TF 定时器与位姿发布耦合。
   - 根因：TF 广播依赖 scan-match 回调。
   - 修复：初始化 `map_odom=(0,0,0)`；独立 20 Hz TF 定时器；首帧即可用，随后被定位结果修正。
   - 复测：TF 持续输出；`map→exam_odom`、`exam_odom→exam_base_footprint` 均正常，无重复发布。
3. **雷达自遮挡（见第 2 节）**
   - 现象：0.12–0.24 m 自击，放射状地图；根因 2D 雷达 0.225 m 与 deck 顶面重合；修复 +0.10 m 支架。
4. **地图保存顺序**
   - 现象：保存后 `maps/` 为空；根因保存前已停止 SLAM，`/map` 不存在；修复：SLAM 存活时保存，`/map` TRANSIENT_LOCAL，`save_map_timeout=10 s`。
5. **DWA 起点来回摆动**
   - 现象：seed1 测试车在起点附近前后/左右摆动，无法出发；根因 DWA 正反向均可降低航向代价；修复：纯追踪 + 原地转向 + 限速；seed2/3 到达。
6. **Gazebo 一次 `gzserver` 段错误**
   - 现象：一次新仿真启动后 `gzserver` exit -11；重新清理进程后重启成功；根因/环境不稳定，未影响最终两次成功测试。每次测试前清理旧进程。
7. **到达判定过早：在停靠区前 0.195 m 就停车**
   - 现象：用户反馈车没有真正进入蓝色终点停靠区就停；旧最终 pose 约 (4.455, 5.399)，目标 (4.65, 5.40)。
   - 诊断：目标格 (114,126) occupancy=0、距最近障碍 0.70 m、0.36 m 膨胀后 not blocked；A* 终点 (4.665,5.38)；`error_msg` 为空，无 goal-in-obstacle/no-path；实际是 `goal_tolerance=0.20 m`，车在距离 0.195 m 时即触发 arrived；原系统未把 yaw 纳入到达判定。
   - 根因：到达容差过大且只判位置。
   - 修复：`xy_goal_tolerance=0.07 m`、`yaw_goal_tolerance=0.10 rad`；进入位置圈后先原地对准目标 yaw，两者同时满足才发布 arrived；重复同一目标不再把 arrived 重置为 false。
   - 复测：种子2/3 两次均到达距目标中心 0.040/0.025 m，中心进入 `lidar_goal_zone`；arrived 首次 true 约在目标发布后 16–17 s；最低 scan 约 0.73/0.75 m。
   - **蓝垫说明**：`maze_spec.yaml` 的 `goal_pad` 在 (5.675,5.40)，在红块出生区内；机器人目标区域是 `lidar_goal_zone`，目标中心 4.65；未把终点改到蓝垫上。

## 8. 最终检查与交付清单

- `grep -rnE "model_states|get_entity_state|/gazebo/model_states" ~/rc2027_exam/zengqian_lidar/src` → **无匹配**；
- 正式 2D 地图校验和未变（见 4.1）；`maze.yaml.bak`、`maze.pgm.bak` 保留；
- 最终生成：`maps/maze.pcd`、`docs/screenshots/rviz_2d_map.png`、`docs/screenshots/rviz_map_cloud.png`、e2e 日志和看门狗日志；
- 测试完成后所有仿真/导航/地图查看/RViz 进程均已停止；
- 最终启动入口：`student_lidar_slam.launch.py`（2D 建图）与 `student_lidar_nav.launch.py`（定位/导航/看门狗/3D 累计）；`exam_controllers.yaml` 的 `enable_odom_tf: true`；3D NDT 草稿不启用。
- 遗留风险：3D 点云未做全迷宫覆盖探索；最终碰撞/评分以考核机评测为准。

## 9. 最新修复：3D 低矮障碍、停靠区候选点与 3 个红块种子复测

### 9.1 本轮问题与根因

- 2D `/exam/scan` 在 0.325 m 高度，0.20 m 高红块低于扫描平面，可能漏检；
- 原任务只把 `goal_pose` 当固定点，没有按 `lidar_goal_zone` 选择安全可达停靠点；红块靠近停靠区入口时，原 2D 避障看不到红块，可能停在区外或存在碰撞风险；
- 需要把 3D 低点投影到局部障碍/规划层，并允许倒车恢复。

### 9.2 本轮实现

- `student_lidar_mission.py` 订阅 `/exam/lidar/points`；
  - 用合法 `map→exam_lidar_link` TF 变换到 map；
  - 高度过滤 `0.04 < z < 0.35 m`，滤除地面，保留 0.20 m 红块；
  - 剔除机器人自身（距车体中心 < robot_radius+0.05 m）的 3D 点；
  - 低点以 robot_radius 膨胀成低矮障碍掩膜 `low_blocked`，加入 A* 的 blocked、纯追踪的 live 障碍和前进锥安全停车；
- 从 `maze_spec.yaml` 读取机器人停靠区 `lidar_goal_zone`（x 4.20–4.90, y 5.00–5.80）；
  - 先尝试发布目标；若目标或路径被红块/膨胀层阻挡，则在停靠区网格内选择**最近、安全、可达**的停止点（A* 精确到候选点，`allow_goal_adjust=False`）；
  - 到达判定要求：机器人中心进入停靠区 + 距选定停止点 ≤0.07 m + yaw≤0.10 rad，且必须停稳；不再只认 (4.65,5.40) 一个固定点；
- 增加倒车恢复：卡住超过 2 s 时，在确认后方安全（`collides` 检查）后以 `linear.x=-0.15` 倒车 1 s，再重规划；速度限幅由 velocity guard 统一执行。
- 红块位置不写入导航逻辑；测试中的 `cube_seed` 仅用于生成测试场景和事后距离评估，导航只依赖实时 3D 点云/2D 扫描/地图。

### 9.3 3 个红块种子实测（红块靠近/进入蓝色 goal_pad 西侧、靠近机器人停靠区入口）

| seed | 红块中心（任务 spec 采样，仅用于测试评估） | 最终 pose (x, y, yaw) | 距目标中心 | 到红块中心最小距离（全程/最终） | 最低 `/exam/scan` | 首次 arrived=true |
|---|---|---|---|---|---|---|
| 31 | (5.407, 5.129) | (4.652, 5.394, -0.201) | 0.013 m | 0.796 / 0.798 m | 0.403 m | monitor t≈19.2 s（目标后约17 s） |
| 43 | (5.421, 5.537) | (4.636, 5.437, -0.156) | 0.038 m | 0.769 / 0.797 m | 0.428 m | monitor t≈19.2 s（目标后约17 s） |
| 49 | (5.437, 5.339) | (4.654, 5.389, -0.213) | 0.014 m | 0.782 / 0.782 m | 0.388 m | monitor t≈19.0 s（目标后约17 s） |

- 三个 seed 的红块中心都在蓝色 `goal_pad`（5.675,5.40，尺寸 0.80×0.95）内/边缘，且紧邻机器人停靠区东侧入口；均成功到达停靠区，未把机器人停到区外；
- 最终车中心均在 `lidar_goal_zone` x[4.20,4.90]、y[5.00,5.80] 内；
- `arrived=true` 均在 xy/yaw 满足且停稳后一次触发，之后重复目标不再置 false；
- 全程最低 `/exam/scan` 约 0.39–0.43 m（含墙角），机器人未发生接触；红块中心最小距离约 0.77–0.80 m；
- 测试期间 `cmd_vel` 仅 velocity guard 发布，`watchdog=2.0 s`；未读取 Gazebo 真值；正式 `maze.yaml/pgm` 校验和未变；
- 日志：`docs/test/e2e_seed31_monitor.log`、`e2e_seed43_monitor.log`、`e2e_seed49_monitor.log`。

### 9.4 蓝区/蓝垫说明

- 机器人任务停靠区是 `lidar_goal_zone`（x 4.20–4.90, y 5.00–5.80），本报告最终 pose 均在该区域内；
- 仿真世界里的蓝色 `goal_pad` 位于 (5.675,5.40)，尺寸 0.80×0.95，覆盖红块出生区；它是红块垫；
- 上表 seed 31/43/49 的红块中心位于该蓝垫内或边缘，因此机器人不能把蓝垫当作目标进入；机器人按任务停靠区进入并避开红块；
- 如果“蓝色终点停靠区”实际指 (5.675,5.40) 的蓝垫而非 `lidar_goal_zone`，需要重新定义任务目标；当前按任务配置执行。
- 最终 yaw 估计 -0.201/-0.156/-0.213 rad；到达时满足 yaw≤0.10；停车后定位粒子 yaw 有漂移，仍在目标区 20° 允许值内。
