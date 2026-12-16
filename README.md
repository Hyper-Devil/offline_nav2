# Bunker Nav2 实车导航

当前可用基线：ROS1 Noetic 传感器 / FAST-LIO-SAM，经 `bridge_env` 桥接到 ROS2 Jazzy Nav2；Bunker 驱动运行在 `ros2_ugv`。目录名保留 `offline_nav2`，当前默认使用实车时间，不是 rosbag 回放模式。

## 机器人平台

- 履带式车辆，车体 1023 × 778 mm，接地长度 560 mm，履带宽 150 mm。
- 整备重量 130 kg，2 × 650 W 无刷伺服电机，克里斯蒂悬挂。
- 最高速度 1.5 m/s，最大爬坡度 20°；遥控最高速度 1.5 m/s 已由操作员确认。
- 导航足迹含外扩余量，以 `base_link` 为中心，长 1.55 m、宽 0.80 m，X 范围 ±0.775 m，Y 范围 ±0.40 m。两层地图均设置 `footprint_padding: 0.0`。

原文的导航限幅设计记录为：前进 / 后退 1.5 m/s，线加速度 / 减速度 ±2.0 m/s²，最大角速度 1.5 rad/s。这是早期设计值；当前实际配置见下方参数表。

## 文件

- `launch/nav2_no_collision.launch.py`：已实测可用的最小启动链路。
- `config/nav2_params_offline_livox_50hz.yaml` 保留原文件名，当前控制器为 25 Hz。
- [单目标导航行为树](config/behavior_trees/navigate_to_pose_wait_replan.xml) 由 YAML 中的 `default_nav_to_pose_bt_xml` 指定，迁移工作区时需核对绝对路径。
- `rviz/offline_nav2.rviz`：RViz 配置。
- `scripts/record_nav_test.sh`：录制导航测试数据。
- `old_config/`：旧启动文件、旧 YAML 与历史备份，不用于当前启动。

本目录不是带 package.xml 的独立 ROS2 包，使用启动文件绝对路径，无需为修改 YAML 或 launch 编译。

## 执行链路与参数

`controller_server / behavior_server → /cmd_vel_nav → velocity_smoother → /cmd_vel → bunker`

速度平滑器的输出 `cmd_vel_smoothed` 在 launch 内重映射到 `cmd_vel`，因此当前不存在独立的 `/cmd_vel_smoothed` 输出话题。

启动节点：controller_server、planner_server、behavior_server、bt_navigator、velocity_smoother、lifecycle_manager_navigation，以及可选 RViz。局部和全局 costmap 分别由 controller 和 planner 管理。未启动 collision_monitor、route_server、waypoint_follower、docking_server、路径 smoother_server。

| 参数 | 当前值 |
|---|---|
| controller / velocity_smoother 频率 | 25 Hz / 50 Hz |
| MPPI motion_model | DiffDrive |
| MPPI model_dt / time_steps / batch_size | 0.04 s / 65 / 2000（预测 2.6 s） |
| 前进上限 / 线速度下限 | 1.5 / 0.0 m/s |
| 线加速度 / 制动减速度 | 3.0 / −2.0 m/s² |
| 最大角速度 | 1.0 rad/s |
| MPPI 角加速度上限 / 平滑器角加减速度 | 2.25 / ±2.25 rad/s² |
| controller 速度反馈 | /bunker_odom |
| velocity_smoother.feedback | OPEN_LOOP |
| velocity_timeout | 0.3 s |
| CostCritic.consider_footprint / cost_weight / trajectory_point_step | true / 3.81 / 1 |
| 目标位置 / 航向容差 | 0.35 m / 0.35 rad |

MPPI 与平滑器的线速度、加减速限制保持一致。OPEN_LOOP 用上一条输出作为限加速度的起点；controller 仍读取真实底盘速度反馈。参数是指令 / 模型边界，不代表底盘实测一定达到该加速度。

## 定位与 costmap

外部 FAST-LIO-SAM 提供定位 / TF；该 launch 不启动 AMCL、map_server 或 SLAM。Nav2 必须能查询 `map → base_link` 和 `odom → base_link`，中间帧与静态外参由外部项目维护；不能仅根据话题名假定 TF 完整。

| 输入 | 用途 |
|---|---|
| /tf、/tf_static | 位姿变换 |
| /bunker_odom | controller 底盘速度反馈 |
| /Odometry | FAST-LIO-SAM 里程计，诊断记录 |
| /dual_costmap_local | 局部层输入，30 × 30 m，0.10 m/格 |
| /dual_costmap_global | 全局层输入，50 × 50 m，0.20 m/格 |

BT 配置仍保留 `odom_topic: /odom`，这是本次整理前的已验证值；它不改变 controller 使用 `/bunker_odom` 的设置，需在后续功能扩展时检查该话题是否提供。

两层 costmap 均使用 StaticLayer + InflationLayer。local 为 odom 帧、10 × 10 m 滚动窗口（100 × 100 格）。global 为 map 帧，尺寸和原点来自粗图（250 × 250 格）。两层均以 10 Hz 更新，发布上限设为 20 Hz，目标是每次更新后都发布。两层膨胀半径为 1.5 m，`cost_scaling_factor` 为 2.0。两层都保留未知区并清除当前车体足迹内的格子，NavFn 禁止穿越未知区。StaticLayer 使用 volatile 订阅，地图生成器需持续发布。

单目标行为树的 `RateController` 设为 13.5 Hz。此前隔离回放中 `/plan` 约为 10 Hz，实车频率还取决于规划和跟踪负载。RViz 的地图图层默认只显示 Local Costmap，避免与 Global Costmap、原始 Map 叠加。

`generate_dual_costmap.py` 同步读取 `/livox/points` 和 `/rslidar_points`。每对点云独立生成一张 500 × 500 的细图，初始全为未知。两雷达过滤后的障碍点合计每格达到 10 点即标障，车体轮廓内清空，两路射线从各雷达追踪至首个障碍或回波，最长 25 m。没有射线穿过也没有有效障碍点的车外格子回到未知。断流时 Nav2 可能仍显示最后一张地图。

默认 `~global_size` 为 50 m，窗口中心按 0.20 m 对齐到 odom 栅格。局部输入从中心裁剪 `~local_size` 30 m，Nav2 再截取其中的 10 m 滚动窗口。全局输入按 2 × 2 合并，任一格占用则占用，四格均空闲才空闲，其余未知。两图共用时间戳，局部输入原点相对全局各轴增加 10 m。

每 100 对点云记录分阶段耗时和总耗时 p50、p95。在 ROS1 容器的脚本目录运行 `python3 -B tests/test_dual_costmap.py` 检查逐帧清除和双分辨率输出。运行 `python3 -B tests/benchmark_dual_costmap.py /home/ugv/ground_20261215_180731` 离线对比固定点云的两种射线追踪实现。

collision_monitor 已从启动链路移除。costmap、MPPI CostCritic 与行为服务器自身的碰撞检查仍存在；它们不能替代被移除的独立碰撞监视器。

## 启动

每个容器项目在新终端执行。bridge_env 自动启动，无需额外启动命令。

### 时间同步与 CAN（宿主机）

```bash
sudo /home/ugv/start_ptp.sh
ps aux | grep -E '[p]tp4l|[p]hc2sys'
bash /home/ugv/colcon_ws/src/ugv_sdk/scripts/bringup_can2usb_500k.bash
ip -details link show can0
```

### ROS1 master

```bash
docker start ros1_ugv
docker exec -it ros1_ugv bash
source /opt/ros/noetic/setup.bash
roscore
```

### 传感器

```bash
docker exec -it ros1_ugv bash
source /opt/ros/noetic/setup.bash
source /home/ugv/catkin_ws/devel/setup.bash
roslaunch ugv_bringup start_all.launch
```

### FAST-LIO-SAM

```bash
docker exec -it ros1_ugv bash
source /opt/ros/noetic/setup.bash
source /home/ugv/catkin_ws/devel/setup.bash
roslaunch fast_lio_sam mapping_rs.launch use_sim_time:=false rviz:=false
```

### 点云地图生成器

```bash
docker exec -it ros1_ugv bash
source /opt/ros/noetic/setup.bash
source /home/ugv/catkin_ws/devel/setup.bash
cd /home/ugv/emcupy_ws/src/elevation_mapping_cupy/elevation_mapping_cupy/script
# 首次部署或修改 costmap_trace.cpp 后在容器内编译一次
bash build_costmap_trace.sh
python3 generate_dual_costmap.py
```

只运行一个地图生成器。启动日志显示 C++ 或 NumPy，缺少加速库时自动使用 NumPy，也可追加 `_native_trace:=false`。

### Bunker 驱动

```bash
docker start ros2_ugv
docker exec -it ros2_ugv bash
source /opt/ros/jazzy/setup.bash
source /home/ugv/colcon_ws/install/setup.bash
ros2 launch bunker_base bunker_base.launch.py use_sim_time:=false
```

### Nav2 + RViz

先在原终端 Ctrl+C 停止旧 Nav2，再执行：

```bash
docker exec -it ros2_ugv bash
source /opt/ros/jazzy/setup.bash
source /home/ugv/colcon_ws/install/setup.bash
ros2 launch /home/ugv/colcon_ws/src/offline_nav2/launch/nav2_no_collision.launch.py \
  params_file:=/home/ugv/colcon_ws/src/offline_nav2/config/nav2_params_offline_livox_50hz.yaml \
  use_sim_time:=false \
  use_rviz:=true
```

默认 `screen_level:=warn` 仅过滤终端，保留 WARN、ERROR、FATAL 和未标级别的标准错误输出。启动器加载本文件前仍会打印两行 INFO。节点日志文件保留 INFO，方便复盘。追加 `screen_level:=info` 可恢复终端详细输出。

启动命令本身不发布目标。RViz 中由操作员使用 Nav2 面板 / 2D Goal Pose 发送任务。修改参数后重启 Nav2 生效。回放数据时需统一所有相关节点的仿真时间并提供 /clock；当前实车模式不需要 /clock。

## 检查与记录

在 ROS2 新终端：

```bash
docker exec -it ros2_ugv bash
source /opt/ros/jazzy/setup.bash
source /home/ugv/colcon_ws/install/setup.bash
ros2 node list
ros2 lifecycle get /controller_server
ros2 lifecycle get /velocity_smoother
ros2 topic info -v /cmd_vel
ros2 run tf2_ros tf2_echo map base_link
```

以下命令分别执行，hz / tf2_echo 持续运行，Ctrl+C 结束：

```bash
ros2 topic hz /Odometry
ros2 topic hz /bunker_odom
ros2 topic hz /dual_costmap_local
ros2 topic hz /dual_costmap_global
ros2 topic echo /local_costmap/costmap --once --no-arr
ros2 topic echo /global_costmap/costmap --once --no-arr
ros2 param get /controller_server odom_topic
ros2 param get /velocity_smoother feedback
```

无任务时 /cmd_vel_nav 和 /cmd_vel 可能无消息，不能据此判定频率故障。执行导航时才比较原始指令、最终指令与底盘反馈。

记录测试（新终端）：

```bash
docker exec -it ros2_ugv bash
source /opt/ros/jazzy/setup.bash
source /home/ugv/colcon_ws/install/setup.bash
bash /home/ugv/colcon_ws/src/offline_nav2/scripts/record_nav_test.sh 180
```

脚本只记录，不发布目标或速度。出现 MCAP recording is active 后由操作员发送目标。输出默认位于脚本同目录下的 `scripts/nav_test_时间戳/`，第二个参数可指定其他输出根目录。脚本记录速度指令、底盘反馈、定位、TF、全局路径、两种分辨率的双雷达输入及两层 Nav2 地图。

## 调试记录

### 2026-10-03：车辆蠕动、一走一停，关闭 collision_monitor 后恢复正常

此前车辆出现很慢的移动、一走一停，能听到底盘执行声但未正常行走。早期记录中 controller 使用 FAST-LIO /Odometry，速度估计会影响 MPPI 输出；随后将 controller 反馈切换至 /bunker_odom，速度平滑器调整为 OPEN_LOOP，并保留加减速约束。

在此基线上移除 collision_monitor，平滑器输出直接重映射至 /cmd_vel 后，操作员实测反馈“非常好，正常了”。这记录了关闭该环节后的实际改善；具体触发限速的点云、多边形、TF 或 source_timeout 条件尚未通过同一组数据的对照实验确认。不同早期日志中碰撞监视器未必是相同的故障来源，不能据此把全部历史震荡归于它。

仅清空 collision_monitor 的 polygons / observation_sources 曾使启动卡在 `Waiting for service collision_monitor/get_state...`。因此最终方案是从 launch 的节点与生命周期名单中完全移除，同时修改速度平滑器输出重映射。

恢复正常后按操作员要求同步调整 MPPI 与平滑器：最高前进速度 1.5 m/s、加速度 3.0 m/s²、制动减速度 −2.0 m/s²。角速度与倒车限制保持原值。

### costmap 越界与 TF 启动问题

遇到 `Robot is out of bounds of the costmap!` 时检查 `/dual_costmap_global` 和 `/dual_costmap_local` 的 frame、原点、尺寸和机器人当前坐标。检查地图生成器是否运行、地图与定位原点是否一致，以及机器人是否在地图范围内。

TF 超时需检查外部 TF 链、时间同步及数据时间戳。旧 README 将若干时序故障认定为 ros1_bridge 固有缺陷，并描述了与代码不一致的 TimerAction 修复；当前启动文件没有该延迟逻辑，不再保留这些未经核实的结论。当前 costmap 不使用 VoxelLayer，旧版 z_voxels / voxel_marked_cloud 调试说明不适用。

### 2026-10-09：配置整理

将已验证启动文件从 config 移入 launch；只保留当前基线 YAML，移除未启动节点的参数及已安装 Jazzy MPPI 不生效的 open_loop 字段（平滑器 OPEN_LOOP 保留）。旧 launch、五份旧 YAML 和两份历史备份移到 `old_config/`，保留未提交改动，可恢复。同步更新 /home/ugv/启动nav2调试.md。监控脚本默认将测试记录保存到脚本所在目录。

### 2026-12-11 至 12-15 双雷达避障与起步停顿

测试目标为约 10 m 范围内的单点导航，途中绕过静态障碍。现场可能出现行人和车辆，地图按每对同步点云重建，不累计历史占用。以下记录按排查顺序整理。

#### 1. 全局路径贴障，车辆靠近后旋转或倒车

早期配置的膨胀半径仅 0.30 m，小于当时日志报告的内切半径 0.361 m。MPPI 按中心点检查碰撞，未考虑长方形车体转弯时扫过的区域。日志还记录了 NavFn 连续规划失败、FollowPath 被取消，随后默认行为树调用 Spin 和 BackUp。

- 将两层膨胀半径调至 1.5 m，衰减系数从 3.0 降至 2.0，给提前绕行留出渐变代价区域。1.5 m 是代价影响范围，不保证实际净距。
- 启用完整足迹检查，将 CostCritic 权重从 1.5 调至 3.81，保留 PathAlignCritic 权重 8.0。差速履带车允许原地转向。MPPI 和平滑器均限制线速度下限为 0。
- 当时单目标行为树以 1 Hz 重规划。规划或跟踪失败后停止跟踪，等待 2 s 再试，最多重试 3 次。移除自动旋转、倒车和清图恢复，正常转向与终点航向调整仍保留。多目标导航未替换行为树。
- 当时地图每轴向两侧延伸约 10 m，12 月 16 日将双雷达地图扩大到每侧 15 m。遇到 `outside bounds` 先核对目标与当前地图边界。障碍物背后被遮挡的区域可能重新变成未知，`allow_unknown: false` 下可能无路可规划。

#### 2. 车辆转向后卡顿，区分控制超时与轨迹求解失败

50 Hz、每批 2000 条轨迹、每条 125 步并检查完整足迹时，两轮测试分别记录 1031 和 787 次控制周期告警。改为 25 Hz、65 步、每步 0.04 s，每步检查碰撞，保留 2000 条轨迹和 50 Hz 速度平滑，参考路径截取距离为 4 m。RViz 的 Local Plan 指向 `/optimal_trajectory`，日常关闭 `FollowPath.visualize` 以减少可视化负担，此时看不到该轨迹。

降频后的 9.38 m 直行测试仍出现起步停顿。控制周期告警只有 4 次，但 MPPI 求解失败 123 次，触发 3 次等待，累计等待 6 s。排查时分别统计以下日志。

| 日志 | 含义与检查方向 |
|---|---|
| `Control loop missed` | 控制周期超时。告警中报告的频率不能用作全程平均频率。 |
| `Optimizer fail to compute path` | MPPI 未找到有效控制。容忍期内控制器给出零速度，优先对照局部地图、足迹和原始栅格。 |
| `Controller patience exceeded` | 距上次有效控制超过 1 s，跟踪失败。 |
| `Failed to make progress` | 10 s 内未达到 0.10 m 位移要求。对比指令、底盘反馈、TF 及手柄状态。 |
| `Running wait` | 行为树进入等待。结合前一条规划或控制错误确定触发原因。 |

#### 3. 定位车体回波和右前方闪烁点

静止采样时，153 帧有效 `/dual_costmap` 均有车内占用，平均约 3 格。同期 28 帧有效 Nav2 局部地图已清除车内占用，右前方仍偶发障碍。单独采样速腾时，`base_link` 下 (1.05, −0.35) m 和 (1.15, −0.35) m 两格的 364 个有效障碍点均来自 `ring=2`，高度约 0.20～0.29 m。该次使用固定外参换算，尚未确定物理反射来源，未屏蔽整条激光线。

地图生成器位于另一仓库的 `/home/ugv/emcupy_ws/src/elevation_mapping_cupy/elevation_mapping_cupy/script/generate_dual_costmap.py`。过滤步骤如下。

1. 在各自传感器系中剔除近场点。速腾 X 为 [−2, 1] m，Livox X 为 [0, 0.35] m，两者均为 |Y| ≤ 1 m，高度不限，包含边界。剔除点不参与标障或光线追踪。
2. 按各点云时间戳变换到 `odom`。速腾按离地 0.88 m 修正高度，Livox 使用静态 TF 约 0.689 m。保留 `imu_link` 三维自过滤，前 0.40 m、后 1.30 m、左右各 0.40 m、上 0.25 m、下 0.77 m。
3. 以 `base_link` 的 XY 平面为高度基准，合并 0.20～2.00 m 高的障碍点。每格最低点数从 5 提至 10。光线追踪前清除中心落在车体矩形内的栅格，避免自身回波截断射线。

**仍需验证**：近场剔除可能漏掉真实近障，10 点阈值也可能漏掉远处稀疏目标。当前静态 TF 中 IMU 相对 `base_link` 约为 (0.559, −0.049) m，与居中矩形假设的 (0.475, 0) m 有差异。修改车体尺寸时同步核对两层 footprint 和生成器中的矩形常量。

#### 4. 12 月 15 日实车复测

按 ROS 日志中的目标开始、结束时间统计，时间为 UTC+8。距离为起点至目标的直线距离。

| 开始时间 | 距离 | 耗时 | MPPI 求解失败 | 控制周期告警 | 等待 | 结果 |
|---|---:|---:|---:|---:|---:|---|
| 16:52:27（近场过滤调整前） | 9.38 m | 27.21 s | 123 | 4 | 3 | 到达 |
| 17:13:45 | 5.56 m | 9.84 s | 0 | 2 | 0 | 到达 |
| 17:15:16 | 5.35 m | 57.42 s | 1 | 7 | 2 | 两次进度检查失败，随后被新目标替换 |
| 17:16:13 | 4.40 m | 5.76 s | 0 | 0 | 0 | 关闭导航时取消 |
| 17:16:36 | 4.56 m | 9.35 s | 1 | 0 | 0 | 到达 |

后四次没有全局规划失败。两次成功避障均未触发等待。场景和距离不同，无法单独量化每项过滤的贡献。缺少对应速度录包，无法还原实测峰值。下次对齐 `/cmd_vel_nav`、`/cmd_vel` 和 `/bunker_odom`，分别核对控制器输出、平滑后指令和底盘反馈。

到达判定采用 `SimpleGoalChecker`。以 `base_link` 到当前路径终点的平面距离 ≤ 0.35 m、航向误差 ≤ 0.35 rad（约 20°）为准，不检查是否完全静止。`stateful: true` 在同一路径上通过位置检查后只检查航向，更新路径时重置。NavFn 的 `tolerance: 0.5` 允许在目标附近寻找可达终点，因此还应单独核对最终位置与 RViz 原始目标的距离。

### 2026-12-16 双分辨率地图、刷新频率与起步掉头

#### 行人移动与地图刷新

行人移动时，RViz 中曾观察到约 0.5～1 s 的滞后。调整前局部和全局地图的发布间隔中位数分别约为 599 ms 和 1001 ms。局部地图当时已按 10 Hz 更新，不能直接用显示间隔推算 MPPI 响应时间。试验过按时间保留占用和空闲格的版本，最终选择[逐帧双雷达建图](https://github.com/Hyper-Devil/elevation_mapping_cupy/blob/main/elevation_mapping_cupy/script/DUAL_COSTMAP.md)，以减少移动障碍残影。遮挡区域会重新变为未知，需留意路径连通性。

| 测试 | 条件 | 实测结果 |
|---|---|---|
| 隔离回放 | 真实地图、固定车姿、约 10 m 目标，模拟 FollowPath，更新与发布均设 10 Hz，行为树设 10 Hz | 局部 6.35 Hz，全局 6.42 Hz，路径 7.72 Hz |
| 调整后隔离回放 | 更新 10 Hz，发布上限 20 Hz，行为树 13.5 Hz | 30 s 内两张地图各 300 帧，路径 301 条 |
| 切换逐帧版后的实车静止采样 | 无导航任务，ROS2 连续采样 16 s | 两张原图与两张 Nav2 地图各 160 帧，局部和全局发布间隔 P95 分别为 102.4 ms、102.0 ms |

20 Hz 是发布上限。雷达和地图实际更新约 10 Hz。静止采样期间没有规划请求，实车行驶中的重规划频率和行人出现至车辆响应的延迟仍待验证。该次静止采样也未发现 `/bunker_odom` 和 `/odom` 发布者，不能据此判断后续行驶时的反馈状态。

#### 起步掉头角速度增长慢

实车前进加速正常，起步需要大角度转向时，操作员观察到角速度增长缓慢。此前已将 MPPI 的 `FollowPath.az_max` 从 1.5 提高到 2.25 rad/s²，平滑器角加减速度同步调为 ±2.25 rad/s²。最大角速度仍为 1.0 rad/s。即使持续用满上限，从静止到 1.0 rad/s 的理论时间也只从约 0.67 s 缩短到 0.44 s。实际指令可能没有触及上限。

本次保留 `wz_std=0.3` 和 `PathAngleCritic.cost_weight=2.0`。没有找到这次掉头的完整速度录包，暂不能确定原因。下次使用上文的 `record_nav_test.sh`，记录遥控器允许底盘响应的时间段，按接收时间对齐以下信号，比较起转时刻和角速度增长斜率。

| 信号 | 检查重点 |
|---|---|
| `/cmd_vel_nav.angular.z` | 如果控制器输出已增长缓慢，检查路径方向、障碍物代价、采样和速度反馈 |
| `/cmd_vel.angular.z` | 如果平滑后才出现明显滞后，检查平滑器限幅及输入间隔 |
| `/bunker_odom.twist.twist.angular.z` | 如果指令变化快而反馈慢，核对遥控使能、底盘响应及反馈延迟，再用 TF 航向变化交叉验证 |
