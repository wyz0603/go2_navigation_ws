# Go2 仿真与导航

默认导航用 `jie_3d_nav` 的 A* 生成三维全局路径，由 SCAN 根据实时障碍生成局部路径，再由 D1 控制器跟踪。`go2_bringup` 将 PCD 栅格化为 OctoMap，并适配 `/goal_pose`、TF 和 Go2 速度仲裁器。

## 构建

需要 ROS 2 Jazzy、Gazebo Sim、`ros_gz`、`xacro`、`ros2_control` 和 `colcon`：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
source tools/setup_workspace.sh
colcon build --symlink-install
source tools/setup_workspace.sh
```

全部 C++ 包默认以 `Release` 模式构建。新增或重编译 ROS 包后，已打开的终端也要重新执行 `source tools/setup_workspace.sh`，更新当前包搜索路径。构建会包含 `scan_planner` 与精简后的 `jie_octomap`，点云处理使用 `sensor_msgs_py`、NumPy 和 SciPy。

## 地图与启动

默认导航直接读取世界坐标系下的 PCD，`octomap_resolution` 默认 0.2 m。地图在 Git 忽略的 `tools/output/` 中：默认场景使用 `building_obstacles_5cm.pcd`，三层坡道使用 `building_accessible_5cm.pcd`。干净克隆按[地图工具说明](../tools/README.md)生成地图，并确保 PCD 与 Gazebo world 完全匹配。

默认场景：

```bash
ros2 launch go2_bringup sim.launch.py navigation:=true
```

指定地图：

```bash
ros2 launch go2_bringup sim.launch.py navigation:=true \
  pcd_path:=/absolute/path/to/map.pcd octomap_resolution:=0.2
```

三层坡道：

```bash
ros2 launch go2_bringup accessible.launch.py
```

无图形界面时增加 `use_rviz:=false gz_args:='-s -v 1'`。

## 目标与接口

在 RViz 使用 **3D Goal Pose**，或向 `/goal_pose` 发布 `geometry_msgs/msg/PoseStamped`。目标坐标系为 `world`，Z 值表示高度。适配器读取 Go2 TF，向 jie 规划器发送起终点；路径跟踪期间使用导航速度源，停止后切回遥控。

| 话题/服务 | 用途 |
| --- | --- |
| `/jie/octomap` | PCD 生成的静态 OctoMap |
| `/jie/planned_path` | 三维 A* 全局路径 |
| `/go2/obstacle_points` | 实时雷达过滤后的障碍点云 |
| `/scan/local_path` | SCAN 碰撞检查后的局部路径 |
| `/jie/tracking_point_marker` | 控制器当前跟踪点 |
| `/goal_pose` | RViz/外部目标输入 |
| `/cmd_vel_nav_requested` | D1 请求速度，交由 SCAN 校验 |
| `/cmd_vel_nav` | 经过转弯与制动碰撞检查的导航速度输入 |
| `/cmd_vel` | 速度仲裁输出 |
| `/go2/set_navigation` | 遥控/导航模式切换 |

全局 A* 输出默认经过可通行捷径简化、二次 Bézier 转角圆滑与加密采样。新线段和曲线检查占据体素、机器人半径、地面支撑、禁行区域以及原路线的最高风险代价。无法通过检查的转角保留原折线，起终点及目标朝向保持原值。

`jie_path_node` 的 `smooth_global_path` 默认开启，`smoothing_radius` 默认 0.35 米，`path_sample_spacing` 默认 0.05 米，`shortcut_max_distance` 默认 2.0 米。将 `smooth_global_path` 设为 `false` 后，新规划输出原始栅格折线。RViz 路径标记与 SCAN 输入共同使用 `/jie/planned_path` 的平滑结果。

导航默认线速度上限为 **0.6 m/s**，转向上限为 **0.6 rad/s**。D1 的 `linear_gain=1.8`、`heading_gain=1.2` 配合 1.8 米前视距离（SCAN 同步使用 1.8 米做初始转向碰撞检查，开阔区域输出局部路径的长度上限至少覆盖该前视距离；绕障时若直接趋近前视点会穿过安全余量，则缩短本轮输出路径，防止切弯）；实际速度仍随转角和剩余距离降低。参数位于 `jie_navigation.yaml` 的 `go2_path_follower` 节点配置中。速度仲裁器的导航前进上限同步为 0.6 m/s，遥控前进上限为 0.5 m/s。

实时障碍过滤从可通行单元还原其下方的支撑体素，并匹配附近可达台阶的高度；RViz 薄片厚度只用于显示，不参与地面高度计算。匹配使用地图体素的高度范围，跨楼层表面仍受最大台阶高度限制；不属于已映射支撑区域的障碍保留给 SCAN 检查。

SCAN 以 5 Hz 生成局部路径。实时碰撞检查确认全局参考段通畅时，直接采用该平滑路线；被障碍阻挡时，优先继续经过当前点云重新验证的已有绕行路线，路线失效或接近末端时才重新优化。若样条起始控制点受阻或样条轨迹未通过完整足迹检查，则使用同一膨胀地图搜索局部 A* 绕行，并校验所有线段和节点转向；失败时清除过时绕行缓存。障碍移除后重新回到全局路线，避免沿旧绕行不断偏离。局部样条优化先按弧长统一参考点间隔，再按参考长度分配时间，并加入参考路线代价；`robot_radius=0.25` 米之外增加 `safety_margin=0.20` 米，碰撞地图按合计 0.45 米圆半径膨胀；局部路径、初始转向和速度制动检查统一采用该余量。局部栅格边界对齐世界坐标，避免地图跟随机身平移时碰撞边界跳动。距离受 0.1 米栅格离散和实际跟踪误差影响，不能视为实测间距保证。优化器另有 0.15 米的软距离代价，不能替代上述硬碰撞约束。SCAN 的 `max_linear_speed` 与 D1 同为 0.6 m/s。D1 使用全局目标判断到达，沿局部路径行驶。局部路径为空或超过 `local_path_timeout`（默认 1 秒）时输出零速度，有效局部规划恢复后继续。点云和里程计超过 0.5 秒会使 SCAN 清空输出。 D1 请求速度先交给 SCAN：以当前完整足迹检查请求转弯和制动轨迹，并检查测得速度的剩余制动运动；不满足约束时降低速度或输出零。预测包含 0.3 秒反应时间、0.6 m/s² 线减速度和 1.0 rad/s² 角减速度，沿参考高度处理坡道与楼梯。实际速度由 `/cmd_vel_nav` 送入仲裁器。最终朝向调整也受局部碰撞检查约束。

RViz 的 `SCAN Local Path` 显示橙色局部路径。取消导航可发布 `/jie/stop_navigation` 的 `std_msgs/msg/Bool`，将 `data` 设为 `true`。

隔离集成与单元测试在独立 ROS 域运行，覆盖全局平滑、地形过滤、绕障、阻塞停车、恢复、传感器超时、规划进程退出和目标结束。

```bash
source tools/setup_workspace.sh
colcon test --packages-select go2_bringup octo_planner scan_planner
colcon test-result --verbose
ROS_DOMAIN_ID=83 python3 src/octo_planner/tests/test_global_path_ros.py
ROS_DOMAIN_ID=84 python3 src/scan_planner/tests/test_navigation_integration.py
ROS_DOMAIN_ID=85 python3 src/scan_planner/tests/test_tracking_safety.py
ROS_DOMAIN_ID=86 python3 src/scan_planner/tests/test_tracking_safety.py --blocked-reconnection
```
