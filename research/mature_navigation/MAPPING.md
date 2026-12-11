# 在线地图与目标导向探索

建议沿用 FAST-LIO、RTK、EKF 和现有 WGS84 转换。持久地图在现有 `map` 坐标下积累观测，发布保留未知、空闲、占用三态的二维栅格。局部障碍层使用近期观测处理变化。任务目标在已知区域有可行路线时直接导航，暂时无路线时才派发朝向未知边缘的已观测接近点。两项独立实验分别验证了地图存取与在线探索。把真实扫描建图接入闭环、用同一持久地图跨次任务续跑，仍待验证。

## OctoMap 与真实切片扫描

Jetson/Focal 实际链接 `liboctomap-dev:arm64`、`liboctomap1.9:arm64`，均为 `1.9.3+dfsg-2`。C++ 核心只用 OctoMap、OctoMath 和标准运行库，回放脚本另用 ROS1 读包。核心许可证为 BSD-3-Clause。上游仍有新版本，核查时最新发布为 2.0.1，本次运行的是系统 1.9.3。`OcTree::insertPointCloud` 合并每帧的射线穿越格与命中格，树中尚无节点的位置保持未知。此处只写一个固定高度切片。[1.9.3 源码](https://github.com/OctoMap/octomap/blob/v1.9.3/octomap/include/octomap/OccupancyOcTreeBase.hxx) · [上游发布](https://github.com/OctoMap/octomap/releases/tag/v2.0.1)

回放按扫描时间插值 `map ← odom ← base_link`，逐包读取 `/tf_static`。两份录包均记录 `base_link → laser_link = (+0.060, 0, +0.115) m`、单位旋转。旧节点先把点变到 `base_link`，取车体高度 0.05–0.50 m，按 `hypot(x,y)`、`atan2(y,x)` 汇入 0.5° 分箱。修正后的回放在平面上从实际 `laser_link` 原点清射线，命中点仍直接从虚拟 `/scan` 的 `base_link` 距离和方位还原。只采用有效有限距离，分辨率 5 cm，射线上限 7 m。原点和端点坐标系已分别写入新结果。[传感器外参](../../src/slicer_localization/config/sensor_geometry.yaml) · [投影配置](../../src/slicer_perception/config/scan.yaml) · [投影实现](https://github.com/ros-perception/pointcloud_to_laserscan/blob/lunar-devel/src/pointcloud_to_laserscan_nodelet.cpp#L157-L213)

| 同一批 40 帧 | 有限测距 | 原车体原点，占用/空闲叶 | 实际激光原点，占用/空闲叶 | 三态发生变化的 5 cm 格 | 插入 P95，原/修正（ms） |
|---|---:|---:|---:|---:|---:|
| 金属闸机 | 16,968 | 419 / 5,874 | 423 / 5,867 | 220 | 5.38 / 7.81 |
| 白墙 | 21,493 | 474 / 7,302 | 475 / 7,303 | 292 | 7.69 / 10.05 |

按网格坐标对齐两棵树，缺失叶计未知。修正后金属闸机新增已知 106 格、回到未知 109 格、占用和空闲互换 5 格；白墙分别为 146、144、2 格。原始 `mapping/` 和新 `mapping_sensor_origin/` 各保留两份 `.ot` 和 JSON，全部逐叶验证了存取前后的对数几率。耗时仅计 `insertPointCloud`，两次独立运行的负载有差异。实验没有获取近障自由空间真值，命中点的角度量化、高度压缩和帧内时差仍然存在。在线闭环仿真使用模拟射线更新的二维栅格。[回放入口](mapping_replay.py) · [插入与恢复核验](mapping_replay.cpp)

接入时可复用同一批已裁剪的有限命中点，以对应时间的真实 `laser_link` 原点计算地面投影射线，端点只变换一次。保留实体遮挡扇区，对无法确认可见性的格保留未知。`Inf` 同时可能来自高度切片无点或无回波，车体自遮挡还可写入 `NaN`，两者均不足以证明整束到量程末端可通行。理想仿真的明确无命中射线能更新自由空间，两种传感条件下每次移动能新增多少有效覆盖，需要分别测量。跨任务载入持久图时需匹配场地及 `map` 原点/朝向；定位重新初始化或全局配准发生跳变，应分开保存不同参考系的观测。[现有过滤逻辑](../../src/slicer_perception/scripts/self_scan_filter.py) · [仿真测量口径](metrics.md)

## explore_lite 与目标选择

已把 `explore_lite` 2.1.4（`712bdd4`，2021-01-07）的真实 `FrontierSearch` 编译为 Jetson ARM64 共享库并在闭环中调用。上游从机器人连通的自由区域搜索、聚类相邻未知边界。整包采用 catkin，依赖 ROS1 `costmap_2d`、`tf`、`actionlib`、`move_base_msgs` 等。实验直接调用独立搜索类和 `Costmap2D`，无需启动其 `move_base` 客户端。上游许可证为 BSD-3-Clause；ROS1 历史版本需固定源码，后续若部署在 Jazzy 内部需适配栅格接口或单独运行这一组件。[源码](https://github.com/hrnr/m-explore/blob/712bdd41027b645c9c876a4c0071478f090825ea/explore/src/frontier_search.cpp) · [依赖](https://github.com/hrnr/m-explore/blob/712bdd41027b645c9c876a4c0071478f090825ea/explore/package.xml) · [许可证](https://github.com/hrnr/m-explore/blob/712bdd41027b645c9c876a4c0071478f090825ea/LICENSE)

自写策略只负责从边界附近已观察的空闲格选择接近点，按任务剩余距离、到达距离、边界长度排序，并暂时避开失败点。实际可达性由候选规划器检查。未知环境中的新通路取决于之后得到的观测，超时与死胡同脱困能力需看对应闭环结果。[边界适配](frontier_adapter.cpp) · [候选排序](mission.py) · [任务循环](online.py)

## 与 slam_toolbox 的取舍

Jazzy `slam_toolbox` 2.8.5 提供二维激光匹配、位姿图优化和图存取，包清单声明 LGPL，依赖 ROS2 生命周期、TF2、Ceres 等。保留的 ROS 官方包索引中有 `2.8.5-1noble.20261106.034518` 的 Noble ARM64 二进制，本次未运行。其源码默认按配置周期发布 `map → odom`，周期为零可停发。现有全局 EKF 已发布这条变换，局部 EKF 提供 `odom → base_link`。即使停发 SLAM 的 TF，优化后的位姿图仍可能与 RTK 地图分离。先沿用外部定位的占用图；若室内回放量化出明显的闭环漂移，再在独立 `slam_map` 中对比配准误差与 WGS84 地图对齐成本。[Jazzy 源码](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/src/slam_toolbox_common.cpp#L452-L476) · [包依赖与许可证](https://github.com/SteveMacenski/slam_toolbox/blob/jazzy/package.xml) · [现有定位启动配置](../../src/slicer_localization/launch/localization.launch)
