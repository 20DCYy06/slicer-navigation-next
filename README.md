# Slicer 导航

Slicer 小车的 ROS Noetic 导航项目，提供短距本地导航、WGS84 到点、实时 RTK 融合、避障、现场界面和 BT 接口。

团队仓库位于 [20DCYy06/slicer-navigation-next](https://github.com/20DCYy06/slicer-navigation-next)。

车端日常开发与调试工作区为 `/home/ugv/workspace/slicer-navigation-next`。稳定入口从工作区的 `current` 选择一份已封存发布。旧 `/home/ugv/workspace/slicer` 保留历史和 V1.9 成套回退。

```bash
cd /home/ugv/workspace/slicer-navigation-next
./current/run
# 在另一个终端运行
./current/run ui
```

- [现场操作、停车、录包及 V1.9 回退](docs/FIELD_OPERATIONS.md)
- [BT 导航、底盘与视觉接口](docs/INTERFACE.md) · [公共消息包](src/slicer_interfaces) · [导航—视觉—导航示例](docs/examples/nav_grasp_nav.py)
- [独立视觉仓库](https://github.com/20DCYy06/slicer-visual-grasp)
- [迁移与验证记录](docs/MIGRATION.md)

## 局部规划

`/ugv/navigate` 使用 Scheme1 `4685a97` 的 Noetic TEB（需安装 `ros-noetic-teb-local-planner`）。车端保留原来的 RTK/LIO、全局规划、滚动代价地图、速度仲裁和 Guard。无需启动 Scheme1 工作区或 AMCL。用 `rosparam get /ugv/internal/move_base/base_local_planner` 可确认插件为 `slicer_navigation/TebLocalPlannerROS`。

- 参数位于 `src/slicer_navigation/config/planner.yaml`。采用 2.4 m 路径前视、0.15 m 最小避障距离和 0.32 m 膨胀距离。后两项是 TEB 的优化参数。速度、加速度和车身多边形从 `/ugv/motion` 获取，车端仍按转弯轮速余量同比限速。
- 局部规划器在 16 m 局部地图副本上计算，只跟踪已观测的路径段。临时终点不能触发整段任务到达。未指定航向时沿路径切线接近，指定航向的本地目标仍按请求校验。WGS84 任务保持原来的到达检查。
- `/ugv/internal/move_base/TebLocalPlannerROS/command` 带目标时间戳，经导航服务核对归属。常规规划禁止倒车，停稳阈值以内的负线速归零并保留原地转向。`/ugv/base/go`、`/ugv/base/turn` 和 `/ugv/navigate_direct` 保留原实现。
- 隔离仿真使用独立的回环 ROS Master 和 `ugv.launch` 的 `driver_mock:=true hardware_enabled:=false gamepad_enabled:=false start_lio:=false start_perception:=false`，搭配 `motion_c30d_v110_field.yaml`。运行 `python3 tests/check_teb_ros.py` 检查侧向、背向与指定航向目标。仿真结果不代表实车验收。

## 从源码构建

在已配置 Ubuntu 20.04、ROS Noetic 软件源及 `/opt/ros/noetic` 的 Jetson 上使用系统 Python 3。需要 Git、CMake、C++ 编译器、`python3-dev`、`rosdep` 和 `vcs`。本仓的 [dependencies.repos](dependencies.repos) 固定 FAST-LIO、Livox ROS 驱动、Livox SDK2 和 C30D 主机代码的提交。首次配置 `rosdep` 时运行 `sudo rosdep init` 和 `rosdep update --include-eol-distros`。

首次从团队仓库检出后运行以下命令。构建脚本会就地编译 Livox SDK2，随后以 Catkin 构建车端。已有工作区从 `source` 开始。

```bash
git clone https://github.com/20DCYy06/slicer-navigation-next.git
cd slicer-navigation-next
source /opt/ros/noetic/setup.bash
vcs import . < dependencies.repos
rosdep install --from-paths src --ignore-src --rosdistro noetic -y
tools/build_candidate.sh -j2
release_dir=$(tools/stage_candidate.sh)
```

封存目录位于 `releases/<源码提交>/`，包含运行入口、安装空间、现场文档、V1.10 固件和 `release.json`。封存需要干净的已提交源码。首次部署已选定的稳定版时，在工作区根目录用 `ln -sT "$release_dir" current` 建立本地启动指针。更新稳定版时先退出当前导航，再用 `ln -sfnT "$release_dir" current` 切换指针。NTRIP 凭据和录包保存在车端，路径见[现场操作](docs/FIELD_OPERATIONS.md)。

## 开发分支

`main` 以交付候选 `94ecf19` 为基线。`37c2033` 到 `94ecf19` 只更新了 `docs/MIGRATION.md`，车端代码与配置一致。

`performance/wgs84-dwa-170` 保留封存候选 `b0633df`。0.20 m/s 长直线 WGS84、双挡板和行进换点均有[实车验收记录](docs/MIGRATION.md)，对应规划改动进入 `main`。后续提速在独立候选验证，实车从候选自身的 `run` 启动。
