# ROS1 Navigation、TEB 与 DWA 对照

Jetson 上实际加载 Ubuntu Focal / ROS Noetic 自带的 global_planner/GlobalPlanner、teb_local_planner/TebLocalPlannerROS 和 dwa_local_planner/DWAPlannerROS。两组均使用 Dijkstra 已知区全局规划、相同已观测代价图、实测非对称 28×36 cm 多边形和同一理想差速底盘。TEB 直接提供带时间的局部轨迹优化、前进偏好和限速倒车。DWA 提供局部速度采样与代价打分。两者均需外部提供持久地图、未知目标的探索调度、导航所有权及底盘保护。

## 可部署性与源码

| 本机 arm64 二进制包 | dpkg 版本 |
| --- | --- |
| ros-noetic-teb-local-planner | 0.9.1-1focal.20250521.021738 |
| ros-noetic-global-planner | 1.17.3-1focal.20250521.021832 |
| ros-noetic-dwa-local-planner | 1.17.3-1focal.20250521.021627 |
| ros-noetic-costmap-converter | 0.0.13-1focal.20250521.003900 |
| ros-noetic-libg2o | 2020.5.3-1focal.20250426.012835 |

TEB 0.9.1 的 Debian 日志区分了 2020 年源代码发布与 2025 年 arm64 二进制重建。TEB 插件源文件为 BSD 三条款，ROS1 Navigation 1.17.3 的全局与 DWA 插件也采用 BSD。TEB 的构建需要 catkin、Eigen、Boost、SuiteSparse、g2o、costmap_converter、nav_core，以及 MBF 消息和接口。在本机用 ldd 检查 libteb_local_planner.so，确认其动态链接 g2o core、stuff 和 csparse_extension。已装 g2o/solvers/csparse/csparse_extension.h 声明 LGPL-2.1-or-later，分发镜像时应随包保留各组成库的许可证。ROS Noetic 于 2025-05-31 结束支持，ROS1 Navigation 官方仓库于 2025-06-05 归档。沿用这些二进制能降低本机实验成本，长期维护需要自行处理中间件和依赖补丁。 [TEB 0.9.1 构建](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/CMakeLists.txt) · [版本](https://github.com/rst-tu-dortmund/teb_local_planner/releases/tag/0.9.1) · [ROS1 Navigation 归档](https://github.com/ros-planning/navigation) · [Noetic EOL 公告](https://discourse.openrobotics.org/t/ros-noetic-end-of-life-may-31-2025/43160)

在本次参数下，TEB 使用单条弹性带，差速模型的前进上限 0.50 m/s、倒车上限 0.08 m/s、角速度上限 0.85 rad/s。车体模型取四个实测角点，几何额外净距 0.045 m，优化前视 2 m。全局路线可以朝任意方向绕障，单条局部弹性带的局部最优仍可能导致振荡。任务级探索记忆由外部调度器维护。 [TEB ROS 插件与配置绑定](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/teb_local_planner_ros.cpp) · [原生 Dijkstra 插件](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/planner_core.cpp)

TEB 默认把致命栅格中心作为点障碍。优化后，它通过多边形栅格边线与插值位姿检查前方轨迹。0.9.1 源码只在 footprintCost 等于 −1 时拒绝，而本版 CostmapModel 对未知返回 −2，越界返回 −3。边线光栅化也不能证明连续整车扫掠和制动距离安全。允许穿出软代价区可以沿用现成控制器，实际放行应取决于真实障碍、可信观测及独立保护。 [点障碍构造](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/teb_local_planner_ros.cpp#L417-L442) · [TEB 近期位姿合法性](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/optimal_planner.cpp#L1132-L1178) · [CostmapModel 返回码与多边形](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/costmap_model.cpp#L44-L102)

## 历史冻结图结果

每种控制器、每个输入运行一次，固定地图上的理想反馈以 0.1 s 积分，全局请求每秒更新。复核沿用 a1ac07e 的连续扫掠检查，完整方格面积及未知状态均来自原始场景。5 cm 冻结图和 2 cm 扫描重建图各自直接用作两层地图的公共栅格，统一按离障距离生成软代价。全局不把未知计为空闲。控制器的本地裁剪窗口为 6×6 m。10 次回放均未得到同时满足到点、停稳、零占用接触和全程已知的结果。

| 输入 | 原生 TEB | 原生 DWA |
| --- | --- | --- |
| 85 cm 冻结 | 模拟到点，终点误差 1.46 cm，行驶 5.33 m，累计转角 8.55 rad。0 个区间碰已知障碍，49 个接触未知，已知障碍扫掠余量下界 1.64 cm | 15 s 无位移进展，起始足迹接触未知 |
| 金属闸机冻结 | 模拟报到点，误差 3.23 cm。12 个区间碰已知障碍，30 个接触未知，判失败 | 15 s 无位移进展 |
| 金属闸机扫描重建 | 起点无已知全局通路 | 同左 |
| 白墙冻结 | 行驶 3.94 m，距离目标 0.63 m 时重新规划无已知通路。0 个区间接触占用，72 个接触未知 | 行驶 1.14 m，随后 15 s 无位移进展 |
| 白墙扫描重建 | 起点无已知全局通路 | 同左 |

TEB 有效全局路线上的控制调用 P95，在 85 cm、金属闸机冻结和白墙冻结三组分别为 13.76、14.90、15.40 ms。相同三组 DWA 的控制调用 P95 为 3.18、2.47、5.63 ms。单次 10 Hz 仿真中的控制调用耗时统计未包括外部仿真、闭环仲裁和 Guard。主机实际时间驱动插件内部恢复计时器，底盘则按固定步长积分。恢复超时、停车延迟和完整实车栈的实时性仍需集成测量。单次运行轨迹与各控制区间的扫掠结果在 /home/ugv/workspace/data/slicer-mature-navigation-20261211/frozen/。原生插件和 a1ac07e 报告中的正式版定制 DWA 使用不同封装与代价图，应分别解释。

## 复现

在研究工作树本目录执行。脚本创建独立的回环 ROS master，每组单独保存参数、日志、路径、末端误差及连续扫掠结果。

~~~bash
base=/home/ugv/workspace/slicer-navigation-next/build/worktrees/hierarchical-se2-navigation/research/hierarchical_se2
/usr/bin/python3 ros1_frozen.py \
  --scenes /home/ugv/workspace/data/slicer-hierarchical-se2-20261211/scenes \
  --output build/frozen \
  --auditor "$base/build/hse2/hse2"
~~~
