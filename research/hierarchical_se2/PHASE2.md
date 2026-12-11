# 第二阶段最小集成方案

离线对照显示可复现的规划收益后，先做闭环仿真，再接 ROS1 Noetic 私有执行器，最后在 Jetson 上剖析。以下为实施方案。配置值核对自研究基线及当时正式发布版本 `20049633cdb3dc69e242e9b1005473dab103a5b0`，规划和控制性能待实测。

## ROS 接入点

- 保留 `/ugv/navigate` 的 `NavigateToPointAction`、反馈、取消和目标替换语义。由 `navigate_server.py` 继续负责目标所有权、地理投影、到点后停稳确认和可选的地理验证。用研究执行器替换其私有 `MoveBaseAdapter`，直接传递 `map` 目标、XY 容差、可选的航向与航向容差，以及目标代次。现有 `LOCAL_POSE` 仅在 `has_yaw=true` 时要求目标姿态。现有 `WGS84` 请求经 georeference 投影到 `map` 并固定变换版本，当前实现按位置目标执行，虽然消息含 ENU 航向字段。研究版沿用实际语义，并在接口仿真中覆盖这两类目标。研究执行路径不进入 `align_start_heading()`、DWA 动态参数服务或 `start_spin_backup()`。相对运动和 RTK 标定动作的入口继续由现有节点处理。 [Action 定义](../../src/slicer_interfaces/action/NavigateToPoint.action) · [导航服务器](../../src/slicer_navigation/scripts/navigate_server.py) · [私有适配器](../../src/slicer_navigation/src/slicer_navigation/move_base_adapter.py)
- 在研究专用 launch 使用独立 ROS master、独立日志和构建目录，`driver_mock:=true`，由回放或仿真提供 TF、扫描、LIO 和定位。先停用该 master 上的 `move_base`，再启用研究执行器。现有底盘 Guard 默认订阅 `/ugv/internal/move_base/local_costmap/costmap`，原来由 `move_base` 提供。改用已有 `guard_costmap.launch` 的独立发布者，保留该话题且确保只出现一个发布者。研究用原始 2 cm 障碍图发布独立话题。此接法保留 Guard 的现有地图和刹停判据；如 Guard 拒绝研究路径，记录具体原因并判定本次集成失败。 [导航 launch](../../src/slicer_navigation/launch/navigation.launch) · [Guard costmap launch](../../src/slicer_navigation/launch/guard_costmap.launch) · [底盘 launch](../../src/slicer_base/launch/base.launch)
- 从现有 `/scan` 的有限有效射线、回波和采集时刻 TF 独立更新 2 cm 滚动图和 10 cm 粗图。规划地图保留占用、空闲及未知。全局可探索未知，控制前方实际车体及制动扫掠需要已观测空闲。继续使用现有 MID360 感知管线、FAST-LIO `/lio/odom`、局部 EKF `/odom`、全局 EKF `/odometry/global`、双天线 RTK 和地理变换。全局引导在 `map`，局部轨迹及跟踪在连续的 `odom`。转换使用同一批快照的 TF，变换跳变或过期时停住并重新计算。矩形从 `/ugv/motion/footprint` 读取并校验。研究实车配置应明确加载用户指定的 x=[−0.175, 0.105] m、y=[−0.180, 0.180] m。基线发行的默认 field YAML 里是 x=[−0.165, 0.115] m、y=[−0.160, 0.160] m，因此研究 launch 需要显式传入对应的研究 motion YAML，保证 Guard 和研究执行器读到同一组参数。 [定位 launch](../../src/slicer_localization/launch/localization.launch) · [现场定位和感知 launch](../../src/slicer_bringup/launch/field_localization.launch) · [运动配置](../../src/slicer_bringup/config/motion_c30d_v110_field.yaml)
- 研究执行器每个控制周期发布私有、带控制时间及目标时间戳的 `PlannerVelocity`。由导航服务器沿用目标代次与时间戳检查，持 `/ugv/internal/nav_authority` 的控制权发布 `/ugv/internal/nav_velocity`。保留仲裁、Guard、急停、Hold、手动接管及 C30D 通信。控制器用当前 TF 和 `/ugv/internal/base_status` 的实测速度及停车状态，取消和替换先撤销旧代次和旧控制权，停车确认后接收新代次。 [速度消息](../../src/slicer_navigation/msg/PlannerVelocity.msg) · [控制权和命令仲裁](../../src/slicer_base/scripts/velocity_mux.py)

## 闭环与在线重规划

将规划放进独立 C++ 工作线程，输入不可变地图快照、目标代次、起点及时间戳。起始试验频率可设局部规划 2 Hz、跟踪 20 Hz。计划使用段的有符号弧长与转角，保留原地转向点和前进/倒车交界。控制以当前段及有限前视位置估计横向和航向误差，曲率提供前馈。原地段只给角速度，方向切换先取得实测零速，末端按剩余距离减速并交给现有停稳与到点流程。反馈误差导致超出有效扫掠时停住再规划。

初始速度上界沿用 field 参数 `max_linear_mps=0.55`、`max_angular_rps=1.0`，线加速 `0.45 m/s²`、常规减速 `0.70 m/s²`、角加速 `1.0 rad/s²`。复用 `wheelSpeedScale()`，轮速预算 `0.55 m/s`、转向臂参数 `0.16 m`、滑移预留系数 `0.32`。Guard 的制动模型使用 `0.45 m/s²` 与 `0.25 s` 反应时间。滚动仿真中验证限幅后的恒曲率段、转向段及减速扫掠，实测速度作为停车估计的输入。底盘配置的发布频率为 `20 Hz`，命令超时 `0.25 s`。调整控制周期时用实测延迟校核这些约束。 [运动配置](../../src/slicer_bringup/config/motion_c30d_v110_field.yaml) · [轮速限幅](../../src/slicer_navigation/plugins/include/slicer_navigation/wheel_speed_limit.h) · [C30D 配置](../../src/slicer_base/config/c30d_v110.yaml)

地图或目标更新后，控制线程检查目前执行段、实测速度的制动扫掠和有效轨迹前缀。旧轨迹仍可行时从最近段继续，绕障侧只在旧走向受阻或新走向有清楚收益时切换。新路径提交前核对目标代次、当前位姿及地图版本，并复查接续段与制动扫掠。出现障碍、未知或过期数据时，只执行已验证的制动动作并重规划；Guard 独立处理剩余风险。局部规划对粗图连接的成功或拒绝按地图版本反馈，观测变化后重评，保留原始占用数据。

## 分级验收

1. **闭环仿真**。模拟底盘响应，跟踪经限速的实际命令，覆盖前进、弧线、原地转向、倒车、切换方向和停车。用静态及滚动地图复测通道、长墙、U 形和封闭场景，注入新障碍、延迟、短暂无路径和定位跳变。记录跟踪误差、最小车体及制动净距、绕障侧是否振荡、换路接续和停稳结果。
2. **ROS 隔离运行**。从原公共 Action 验证两个 `LOCAL_POSE` 用例（仅位置及明确航向）和 WGS84 投影及停后校验。验证进行中替换、取消、Guard 拒绝、传感器超时、Hold 和手动接管。通过 RViz 同显粗引导 `Path`、2 cm 原始 `OccupancyGrid`、局部轨迹 `Path` 和 `MarkerArray` 车体扫掠，同步保存 bag 和判定日志。
3. **Jetson 性能门槛**。按实际地图窗口及与现有定位和感知相同的计算负载，记录地图构建、全局规划、局部搜索、控制周期、命令延迟的 P50/P95/最大值，以及线程 CPU、进程峰值 RSS 和规划超时频率。使用 20 Hz 控制试验时，检查 50 ms 周期与 250 ms 命令超时之间的裕量。确认控制不中断、取消即停请求、Guard 全程有效后，再安排集中上车测试。正式发布和团队联调入口继续从正式版本启动。
