# scan_planner

Go2 实时局部避障与轨迹安全校验包，基于精简版 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner) 核心算法（`planner/bspline_opt`、`planner/path_searching`、`planner/plan_env`、`planner/plan_manage`）。

## 节点：`scan_local_planner`

- **订阅**：
  - `/jie/planned_path`（`nav_msgs/msg/Path`）：三维 A* 平滑全局参考路径
  - `/jie/controller_active`（`std_msgs/msg/Bool`）：导航跟踪激活状态
  - `/go2/obstacle_points`（`sensor_msgs/msg/PointCloud2`）：实时雷达过滤后的障碍点云
  - `/odom`（`nav_msgs/msg/Odometry`）：里程计速度，经 TF 转换到世界系
  - `/cmd_vel_nav_requested`（`geometry_msgs/msg/Twist`）：D1 请求速度
- **发布**：
  - `/scan/local_path`（`nav_msgs/msg/Path`）：通过足迹与转向碰撞检查的局部路径
  - `/cmd_vel_nav`（`geometry_msgs/msg/Twist`）：通过转弯与制动碰撞检查的导航速度

节点以 5 Hz 重规划：全局参考段通畅时直接沿用；受阻时优先维持经过重新验证的已有绕行路线，必要时进行 B 样条优化或局部 A* 绕行。障碍阻塞、点云/里程计超时或 TF 缺失时输出空路径并清零速度。

## 构建与测试

```bash
source tools/setup_workspace.sh
colcon build --symlink-install --packages-select scan_planner
colcon test --packages-select scan_planner
colcon test-result --test-result-base build/scan_planner --verbose
```

隔离联调：

```bash
source tools/setup_workspace.sh
ROS_DOMAIN_ID=84 python3 src/scan_planner/tests/test_navigation_integration.py
ROS_DOMAIN_ID=85 python3 src/scan_planner/tests/test_tracking_safety.py
ROS_DOMAIN_ID=86 python3 src/scan_planner/tests/test_tracking_safety.py --blocked-reconnection
```

完整启动与参数说明见 [Go2 启动说明](../../docs/startup_and_configuration_zh.md)。

## License

核心算法源自 [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)，本包许可信息见 [LICENSE](LICENSE)。
