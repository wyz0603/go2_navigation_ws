# Go2 导航工程

ROS 2 Jazzy 仿真与导航工作区。默认导航使用 `jie_3d_nav` 三维 A* 全局规划、SCAN 实时局部避障和 D1 路径跟踪。PCD 地图加载为 OctoMap，实时雷达点云经过高度与地面过滤后输入 SCAN，Go2 适配层负责目标、TF 和速度模式。

## 启动

```bash
source tools/setup_workspace.sh
ros2 launch go2_bringup sim.launch.py navigation:=true
```

三层坡道场景：

```bash
ros2 launch go2_bringup accessible.launch.py
```

默认地图在 `tools/output/building_obstacles_5cm.pcd`，三层场景地图在 `tools/output/building_accessible_5cm.pcd`。地图生成见[工具说明](tools/README.md)。启动时可用 `pcd_path:=/path/to/map.pcd` 指定地图。

## 工程结构

- `src/<package>/`：10 个 ROS 包，直接单层放置（已精简移除未使用的演示、Web 与厂商库资源）
- `tools/`：Gazebo 场景导出与 PCD 地图生成
- `docs/`：构建、启动与地图说明

主要特性：
- RViz2 **3D Goal Pose** 交互选点与按楼层分色、不透明薄片化可通行区域显示（主连通域滤波去除孤立干扰）
- `jie_path_node` 缓存占据体素与边界，仅对支撑体素上方候选单元评估可通行性，加速 OctoMap 预处理
- `jie_octomap` 保留 PCD 导入、地图包管理与地图查看 GUI 工具

## 文档

- [启动、参数与构建](docs/startup_and_configuration_zh.md)
- [工程布局与导航数据流](docs/project_layout_zh.md)
