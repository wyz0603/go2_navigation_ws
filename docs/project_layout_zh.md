# 工程布局与导航数据流

## 源码

```text
go2_navigation_ws/
├── src/
│   ├── go2_bringup/       PCD→OctoMap、Go2 适配和启动文件
│   ├── go2_description/   Go2 模型与机器人描述
│   ├── go2_gazebo/        Gazebo 插件和 ROS 桥接
│   ├── go2_rl_controller/ Go2 策略控制与速度仲裁
│   ├── go2_rl_interfaces/ 控制消息接口
│   ├── jie_octomap/       PCD 导入、地图包管理与查看 GUI 工具
│   ├── jie_map_msgs/      jie_3d_nav 地图消息
│   ├── octo_planner/      jie_3d_nav 三维 A*、路径平滑与 D1 路径跟踪（无 OpenCV 依赖）
│   ├── scan_planner/      SCAN B 样条局部避障与碰撞检查（无 Boost / ROS 1 兼容头依赖）
│   └── robot_sim_worlds/  Go2 建筑与基础测试 Gazebo 场景
├── tools/                 场景导出与 PCD 地图生成
└── docs/                  构建、启动与地图说明
```

`src/` 中有 10 个 ROS 包，均直接放在 `src/<package>/`。

## 导航数据流

```text
静态 PCD → OctoMap → jie_path_node 三维 A*
                              ↓ 全局路径
实时雷达 → 障碍点云过滤 → SCAN 局部规划 → D1 路径跟踪
                                            ↓
Go2 策略控制器 ← 速度仲裁器 ← /cmd_vel_nav
```

A* 和路径跟踪器来自 `6-robot/jie_3d_nav`；`jie_map_msgs` 提供消息类型。Go2 适配层读取 `world → base` TF，把 RViz 目标转换为规划输入。PCD 加载节点位于 `go2_bringup`，避免 tomogram 转换链路。

SCAN 根据实时雷达和全局路径生成经过碰撞检查的局部路径，D1 跟踪局部路径并判断全局目标到达。空路径、过期路径或传感器失效会触发停车。静态地图、局部路径和仿真 TF 使用一致的世界坐标系。

## 地图

`tools/output/` 被 Git 忽略，干净克隆按[地图工具说明](../tools/README.md)重新生成地图。

| 文件 | 用途 |
| --- | --- |
| `building_obstacles_5cm.pcd` | 默认建筑世界 |
| `building_accessible_5cm.pcd` | 三层坡道世界 |

文件名中的 `5cm` 表示 PCD 采样间距；OctoMap 分辨率默认 0.2 m。导航可用 `pcd_path:=/absolute/path/to/map.pcd` 指定其他地图。

`go2_bringup` 提供 RViz2 **3D Goal Pose** 工具插件，`jie_path_node` 发布按楼层分色、主连通域滤波后的可通行薄片显示。节点在加载或编辑 OctoMap 后缓存占据体素集合与地图边界，仅围绕支撑体素上方生成候选单元评估可通行性，加速地图预处理。

## 构建与启动

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
source tools/setup_workspace.sh
colcon build --symlink-install
source tools/setup_workspace.sh
ros2 launch go2_bringup sim.launch.py navigation:=true
```

全部 C++ 包在未显式指定构建类型时默认使用 `Release` 模式，不包含冗余调试符号。`robot_sim_worlds` 仅保留 `building_obstacles.sdf`、`building_accessible.sdf`、`building.sdf`、`empty.sdf`、`stairs.sdf` 及配套 `Building` 模型。

三层坡道使用 `ros2 launch go2_bringup accessible.launch.py`。

PCD 导入与地图查看 GUI：

```bash
ros2 launch jie_octomap import_pcd_map.launch.py
ros2 launch jie_octomap map_manager.launch.py
```
