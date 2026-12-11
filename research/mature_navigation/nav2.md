# Nav2 Jazzy 原生插件与 Jetson 部署实证

2026-12-11 在 Jetson Orin Nano Super（aarch64、L4T R35.6.5、宿主 Ubuntu 20.04/Noetic）上执行。Jazzy 的 Tier 1 Linux ARM64 目标是 Ubuntu 24.04，发行周期至 2029 年 5 月。Humble 的对应平台是 22.04，周期至 2027 年 5 月。研究采用 Noble 用户空间复用宿主 Linux 内核。所有受测插件均在 Orin CPU 上原生执行。[ROS 平台与支持期](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst) · [上游 ARM64 镜像构建项目](https://github.com/ros-navigation/nav2_docker)

## 可复现版本

- 固定镜像 `ghcr.io/ros-navigation/nav2_docker:jazzy-1.3.14-standard-arm64`，平台清单 SHA256 `5fbf79aad233a97591c80c58d70681888db348ef282b4c107ba98eaf0f875099`。镜像内插件包的 `package.xml` 报告 1.3.14，上游发布标签指向 `58e4019eb149ed4387938d9cd13f38659b86f754`。另行检查的 Jazzy 维护分支于 2026-12-10 有生命周期修复 `362ed55e`，该提交未用于本次运行。[发布标签引用](https://api.github.com/repos/ros-navigation/navigation2/git/refs/tags/1.3.14) · [Jazzy 维护提交](https://github.com/ros-navigation/navigation2/commit/362ed55ebd28a548a3eeac55287731697ce2a52f)
- 实际镜像缺少部分库及 CMake 导出的依赖。研究目录内补齐角度、激光、bond、BT、OMPL 消息与运行库，以及 Boost filesystem/serialization 等。16 个额外软件包的完整版本、SHA256、下载地址见 [nav2_debs.tsv](nav2_debs.tsv)。官方镜像自带 MPPI 在 Orin 第一次初始化噪声时触发非法指令。回溯定位 `NoiseGenerator::generateNoisedControls+0x1b0`，反汇编为 SVE `whilelo p2.d, wzr, w23`，本机 CPU features 有 ASIMD、无 SVE。用 ROS 构建农场同版本 ARM64 包中两个动态库替换私有镜像的 MPPI controller 和 critics 后，实测能够连续计算命令。包版本 `1.3.14-1noble.20261109.082039`，SHA256 `1eab0cfb473a27aa23e0d22ec9faa4f4bd92723da2bfedcdbc6e32bd4c5aac1e`。[MPPI 编译与 xtensor 链接选项](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/CMakeLists.txt)
- Docker daemon 对研究用户的 socket 不可用。实际下载 OCI 层、逐层校验 SHA256 后用 rootless umoci 解包，bubblewrap 启动独立网络、进程命名空间、只读 rootfs 及虚拟 /dev。宿主数据库、系统 ROS 环境与服务保持原状。构建包使用镜像内 GCC 13、CMake、ament，仿真阶段宿主与私有进程间只传地图字节、位姿/速度、目标及计算结果。此方案验证了进程与 ABI 边界，可用于研究镜像测试。从同一 OCI 缓存和锁定 DEB 从零复建第二份 rootfs 后，四种插件组合均通过“读取栅格、返回有效前进指令、进程退出码 0”的检查。研究驱动在卸载动态库之前释放生命周期节点及其回调对象，修复了早期驱动关闭阶段的段错误。

## 插件能力

| 组件 | 上游直接提供 | 本机配置、局限及取舍 |
|---|---|---|
| Smac 2D | 代价感知 A*、路径平滑、目标容差与末段接近角 | 源码对二维搜索固定使用 radius/中心格阈值，禁止穿越未知只约束路径中心。设置 `allow_unknown=false`。可选终向的任务保留接近方向。独立矩形动态扫掠仍有必要。 |
| Smac State Lattice | 运动原语、航向分箱、代价引导搜索、可选反向扩展、角度离散的多边形轮廓检查 | 使用随包 diff 原语，0.05 m 栅格、0.5 m 标称转弯半径、16 个航向。源码将目标姿态量化到单个航向分箱，放宽控制器 yaw 容差不能消除搜索本身的终端航向条件。位置目标进入该插件时须定义终向语义，保持 Smac 2D 为对照。原始 2 cm 录包网格仅运行 Smac 2D。 |
| RPP | 曲率/障碍代价/末段调速、前视追踪、原地对齐、短时碰撞预测、可选带换向点的倒车追踪 | 实测采用默认前向追踪及按需原地对齐。允许反向追踪和转向对齐这两个选项互斥。此配置的 Lattice 能搜反向，RPP 未启用反向，成功记录不能证明自主倒车。 |
| MPPI | 采样控制、差速运动模型、速度与加速度约束、足迹/代价评估、前进偏好；可在局部规划时通过命令产生短倒车 | 实测批量 400、32 步、间隔 0.1 s；前进速度 0.5 m/s、倒车 0.08 m/s、角速 0.85 rad/s。CostCritic 检查实际多边形，PreferForwardCritic 抑制无益倒车。总倒车距离与尾部可见、制动安全由应用层/最终 Guard 约束。 |
| Behavior Server、BT Navigator | Spin、BackUp、Wait、DriveOnHeading；跟踪、重规划、取消、重试和路径失效条件等标准 Action/BT 节点 | 11 场插件基准直接调用原生插件。独立动作测试启动四个原生服务器，并验证替换、取消、短退和后向碰撞拒绝。本次在线任务策略、前沿失效记忆及保留路径由共同的基准任务层执行。长墙/U 形脱困依赖探测与任务选点；单独调用后退动作并不完成探索。上线采用路径失效/目标更新触发重规划，明确筛选可用的恢复动作。默认整图清理及固定后退/旋转不宜直接走正式 Guard。 |

源码核对了 Smac 的半径切换与未知处理、Lattice 的终端航向分箱、RPP 参数、MPPI 的轨迹和障碍判分及默认 BT XML。该版本的 Smac、RPP、BT Navigator、Behavior Server 为 Apache-2.0，costmap_2d 同时列有 BSD-3-Clause / Apache-2.0，MPPI 为 MIT。Smac 依赖 Eigen、OMPL、angles、TF2、costmap 及 ROS2 生命周期接口；MPPI 声明 xtensor、xsimd、libomp-dev 等依赖。二者都需要 ROS2 运行环境。保留二进制及第三方许可证声明。[Smac 2D](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_smac_planner/src/smac_planner_2d.cpp) · [网格足迹检查](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_smac_planner/src/collision_checker.cpp) · [Lattice 终点分箱](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_smac_planner/src/smac_planner_lattice.cpp) · [RPP 参数](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_regulated_pure_pursuit_controller/src/parameter_handler.cpp) · [MPPI 包元数据](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/package.xml) · [CostCritic](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_mppi_controller/include/nav2_mppi_controller/critics/cost_critic.hpp) · [恢复树](https://github.com/ros-navigation/navigation2/blob/1.3.14/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)

## 本次运行的边界

[原生插件驱动](nav2_worker/nav2_worker.cpp) 加载 upstream pluginlib 实现，每个场景启动单独进程。地图以外部统一原始观测生成的代价字节载入，局部窗口边长至多 6 m。全局、局部的 inflation 插件未再次运行，避免重复膨胀。Smac/MPPI 会因缺少 inflation layer 对象无法使用基于该对象的碰撞检查加速。完整 Nav2 分层地图生产配置可能有不同耗时。代价计算、重规划和跟踪在评估器中同步调用，计时区分原生插件计算与整轮仿真。此模式没有测量 DDS 的调度抖动、实车制动或全系统资源余量。

对外接口的最小集成应保留 Noetic 的定位、原始扫描、WGS84 投影、业务 BT、仲裁与 Guard。ROS1 适配器持有任务 ID、替换/取消时序、反馈和最终结果。私有 Jazzy 侧接入标准 NavigateToPose 或受控的内部前沿子任务。在隔离用户空间之间建有界 IPC，至少传扫描/地图、时间戳、坐标系、里程计、定位变换、任务/取消、心跳、带时效速度命令。同一时刻只有当前目标有控制权，仲裁侧保留停车权。ROS1 bridge 要在同时具备兼容 ROS1、ROS2 的编译环境生成类型映射，Noble 上无官方 ROS1；自定义动作与控制授权仍需额外设计。本次 stdio 验证覆盖跨用户空间的地图、状态、目标替换、路径及控制请求，未验证真实 ROS1 action 对完整 Nav2 Action 的取消、失联或重启语义。[ROS1 Bridge 平台矩阵及类型匹配](https://github.com/ros2/ros1_bridge/blob/master/README.md)

## 在线与冻结观测结果

同一台 Jetson 上 9 个主场景加 2 个留出起终点。时间范围取各场景的单次 P95；内存是插件 worker 的峰值，不含宿主感知、任务和仿真进程。部分作业并行，计时反映采样时的系统负载。

| 原生插件 | 到点并降至低速阈值 | 规划 P95 (ms) | 控制 P95 (ms) | worker 最大 RSS (MiB) | 未完成 |
|---|---:|---:|---:|---:|---|
| smac2d-rpp | 9/11 | 1.8–10.9 | 0.7–1.1 | 59.7 | buildings_staggered、u_trap |
| smac2d-mppi | 11/11 | 2.2–9.8 | 2.6–16.8 | 61.8 | — |
| lattice-rpp | 11/11 | 18.5–89.5 | 0.7–1.1 | 77.4 | — |
| lattice-mppi | 10/11 | 21.5–59.5 | 2.4–19.4 | 78.2 | u_trap |

Lattice/RPP 在 85 cm 仿真通道的最小真值净距为 0.214 m，长墙约 0.05 m，留出建筑横穿约 0.02 m。Lattice 预计算在首次请求中执行，Lattice/RPP 首轮所在的最慢仿真周期为每场景 6.8–11.6 s。部署前需分离生命周期启动与运动控制，测量 ARM64 目标整机的端到端控制间隔。计时范围只覆盖本配置。

五份冻结观测中，Smac 2D 的 RPP/MPPI 各跑五份，Lattice/RPP 跑三个原始 5 cm 栅格，共 13 项。全部未通过已知、零占用的完整矩形扫掠审计。85 cm 录制通道三种组合均到点并停稳，均为零占用扫掠，但轨迹分别经过 27、21、15 个含未知格的采样段。冻结闸机上两种 Smac 2D 都出现 16 个碰占用的轨迹段，Lattice/RPP 无已知全局路径。白墙 2 cm 重建图的两种 Smac 2D 均未找到已知路径。原始记录的可见范围和占用格均予保留。静态冻结测试采用理想反馈后验审计，在线测试每周期持久更新观测并在执行前进行制动扫掠检查，两种结果不可合并计分。

在重新构建的用户空间中对 Smac 2D/MPPI 的 U 形和留出 staggered 建筑场景各另起两个进程复跑。两个场景各 3/3 到达并停稳，同一场景三次轨迹 CSV 的 SHA256 完全相同。记录见数据目录 `nav2-repeat/repeatability.json`。这验证了相同输入下的可复现性，样本未覆盖传感器噪声或初始位置扰动。

本轮在 Smac 2D/MPPI 上同时看到了简单拓扑探索的成功与冻结图上的占用穿越。它适合作为内部候选，前提是保留独立矩形扫掠、先证实可停车和继续使用正式 Guard。Lattice/RPP 的冷启动、公用插件调度和留出横穿的低净距需要单独验证。

## 复现

在 ARM64 Jetson 研究工作树执行。需要 bubblewrap、skopeo、umoci、curl，以及公共基准所用 Noetic/Python 依赖。使用已缓存的 OCI/DEB 时，可将 `NAV2_OCI` 和 `NAV2_DEBS` 分别指向相应目录，运行期间无须重新下载。镜像、补充包和构建都在用户可写目录中。

```bash
./nav2_prepare.sh "$PWD/build/jazzy-stage"
export NAV2_ROOTFS="$PWD/build/jazzy-stage/nav2-bundle/rootfs"
bash build_frontier.sh "$M_EXPLORE_SOURCE"
/usr/bin/python3 online.py --kind lattice-rpp --out /tmp/slicer-bench corridor_085
/usr/bin/python3 online.py --kind smac2d-mppi --out /tmp/slicer-bench u_trap
/usr/bin/python3 nav2_frozen.py --scenes "$FROZEN_SCENES" --auditor "$HSE2_AUDITOR" --output /tmp/slicer-nav2-frozen
```

`M_EXPLORE_SOURCE` 指向 hrnr/m-explore 提交 `712bdd41027b645c9c876a4c0071478f090825ea` 的工作目录。`FROZEN_SCENES` 指向归档场景目录，`HSE2_AUDITOR` 为保留对照版本的 hse2 可执行文件。完整记录位于 `/home/ugv/workspace/data/slicer-mature-navigation-20261211/{bench,nav2-frozen}`，`online/` 中是早期链路验证，同名场景不作为最终结果。主矩阵每种方案每场景跑一遍，MPPI 采用上游默认预生成噪声。P95 是该场景单次进程内的调用延时。
