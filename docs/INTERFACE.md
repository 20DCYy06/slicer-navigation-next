# BT 与现场客户端接口

ROS1 Noetic。导航、视觉与 BT 从同一个导航发布安装加载 `slicer_interfaces`，客户端和服务端使用同一个 `ROS_MASTER_URI`。现有 `UgvStatus` 的 MD5 为 `87dfec19f130b37600b8f255ea260cce`。新增的三个运动 Action 由本候选生成，BT 须加载候选安装后重新构建。配套视觉版本为 [slicer-visual-grasp v1.1.0](https://github.com/20DCYy06/slicer-visual-grasp/tree/v1.1.0)。

| 名称 | 类型 | 调用及功能 | 结果与取消 |
| --- | --- | --- | --- |
| `/ugv/navigate` | `slicer_interfaces/NavigateToPointAction` | 发送本地 `map` 或 WGS84 目标。WGS84 目标使用常驻定位已建立的地理基准。 | `SUCCEEDED`、`code=SUCCESS` 且 `stop_valid`、`stopped` 均为真表示到点停稳。取消本目标并等终态。失败读 `code`、`reason`。 |
| `/ugv/base/go` | `slicer_interfaces/BaseGoAction` | 从受理时的 odom 位姿沿初始航向直行，`distance_m` 正前进、负后退，`max_speed_mps` 为正的速度上限。 | 按 [BT 基础运动接口](BT_MOTION_INTERFACE.md) 判断停稳和误差。 |
| `/ugv/base/turn` | `slicer_interfaces/BaseTurnAction` | 从受理时的 odom 航向累计原地转角，`angle_deg` 顺时针为正，支持多圈。 | 按 [BT 基础运动接口](BT_MOTION_INTERFACE.md) 判断停稳和误差。 |
| `/ugv/navigate_direct` | `slicer_interfaces/NavigateDirectAction` | `LOCAL_POSE=1`，指定 `map` 绝对位置，Guard 保护直达。 | `BLOCKED` 表示通道遇阻且已停稳。 |
| `/ugv/status` | `slicer_interfaces/UgvStatus` | 订阅约 10 Hz 的车辆状态，含地图位姿、WGS84、ENU 航向、速度、GNSS、配准与当前目标。 | 用有效位和对应观测时间判断数据可用性。`last_goal_id`、`last_result_code` 描述最近终态。 |
| `/ugv/map_to_wgs84` | `slicer_interfaces/MapToWgs84` | 使用已就绪的地理基准，将 `frame_id=map` 的 `map_point` 转为十进制度经纬度。时间戳使用近 1 秒内的 ROS 时间。 | `success=true` 时使用经纬度和 `transform_version`。失败读 `reason`。 |
| `/ugv/control/hold`、`/ugv/control/release` | `slicer_interfaces/Control` | 空请求。Hold 抑制自主与任务运动，Release 解除 Hold。解除后等待新鲜状态显示 `hold=false`、`base_online=true`。 | 读 `accepted` 和 `reason`。旧任务需重发。软件急停在本次运行内锁存，重启底盘后恢复到 Hold，再显式解除 Hold。 |
| `/ugv/cmd_vel/mission` | `geometry_msgs/TwistStamped` | 视觉等任务节点向常驻 Mux 发布 `base_link` 指令。`linear.x` 为 m/s，`angular.z` 为 rad/s，时间戳用本机 ROS 时间并递增。 | Mux 接受任务流时收回旧导航权。停发后指令在 0.25 秒内过期并归还任务速度权。BT 调抓取 Action 时由视觉节点管理该 Topic。 |
| `/ugv/actuators/servo` | `slicer_interfaces/Servo` | 调用 C30D 通道 1，脉宽 500–2500 µs。视觉节点负责抓取流程中的升降。 | 读 `accepted`、`acknowledged` 和 `reason`。应答确认的是协议回执。 |
| `/ugv/grasp` | `slicer_visual_grasp/GraspAction` | 发送 `command=1`（`PICK`）执行视觉对位及抓取，或 `command=2`（`RELEASE`）执行释放及按记录回升。 | `SUCCEEDED` 且 `success=true` 表示完成。失败读 `message`，需恢复或仍持物时读 `needs_release`。取消运行中的本目标，等待 `PREEMPTED` 及新的停稳状态。 |

## 导航目标和状态

- 本地目标 `LOCAL_POSE=1` 使用 `local_target`，参考系为 `map`，单位为米。时间戳可填零或近 5 秒内的 ROS 时间。RViz 2D Nav Goal 按位置停稳。独立 Action 客户端显式设 `has_yaw=true` 时从四元数读航向。
- 地理目标 `WGS84=2` 使用十进制度经纬度，表示 `base_link` 原点的地面停车点。可选椭球高单位为米。保留 `has_yaw` 和 `yaw_enu_rad` 字段，地理导航按位置停稳。`require_geographic_verification=true` 时用新鲜的停稳 RTK 观测复核位置误差。
- `xy_tolerance_m` 填零时，WGS84 默认按原始经纬度投影验收，停车误差不超过 0.50 m，本地目标仍为 0.20 m。`yaw_tolerance_rad` 和 `timeout` 填零时默认分别为 0.30 rad 和 120 s。
- WGS84 优先规划到原始目标，行驶时以最多 0.08 m 的容差接近。路径为空且目标格被占用或处于内切膨胀区时，重试先复查原始目标，再在其 0.50 m 内尝试可达格。默认优先尝试来车方向距目标 0.45 m 的已观测点，为停车预留 0.05 m。若指定更小的验收半径，搜索范围相应缩小。替代点至少留出 0.03 m 停车余量。反馈、结果和可选 RTK 复核均以原始目标为准。
- 局部代价图使用 16 × 16 m 的滚动窗口和 2.5 cm 栅格，覆盖 TEB 的评分范围。车体外扩清理仅作用于不标障的可见性层。标障层使用有限距离的测量标记与清障，无回波时可能保留已移动物体的旧占用。Guard 与 TEB 读取这张合成图。
- 全局地图仅在雷达观测新鲜时将距车超过 40 m 且至少 2.5 s 未再次命中的旧障碍退回未知。该距离由 `costmaps.yaml` 中的 `far_obstacle_min_range_m` 设置，不影响射线清障距离或局部地图。
- 反馈含 GoalID、阶段、剩余距离、速度与目标投影。有有效位时才使用对应数据，投影的 `transform_version` 表示其配准版本。`gnss_stamp` 优先使用可匹配到 ROS 时钟的接收机测量时间，时间不可信时使用接收节点的 ROS 收包时间。`gnss_received_stamp` 是定位层收到该观测的 ROS 时间。
- 规划导航起步前先确认停稳并取全局路径。首段相对车头偏差不超过 45° 时，由 TEB 直接跟踪。更大的偏差进入 `PREPARING`，默认请求 `0.60 rad/s` 原地转向（参数 `~start_turn_rate_rps`），用 /lio/odom 的连续航向变化判断转角和停车点。确认停稳且转角误差不超过 10° 后启动 TEB。转向仍要求 IMU 及轮速反馈新鲜，受 Guard 和任务期限约束。转向完成后，规划器配置请求单独计算等待时间。
- TEB 前进时按底盘制动距离限制接近速度，等比缩放角速度。限速参考点与当前下发给 TEB 的目标一致，验收仍看用户目标和停稳反馈。地图位姿或 LIO 过期时不转发非零规划速度。原地转向和倒车不使用前进限速。
- 最新受理的合法导航目标会替换旧目标，车端地图、WGS84 和外部直达命令共用此规则。旧目标排队中的重试也会取消。用各自 GoalHandle 取消，旧取消不会撤销新目标。格式无效的目标走 `REJECTED`，格式有效但受控制锁阻止的目标走 `ABORTED` 并返回相应原因。客户端断连时从 `/ugv/status` 核对当前任务和停稳。
- 规划失败、定位暂时不可用、RTK 到点复核失败和直达受阻，在确认停稳且运动权已释放后可重试。原 Action 保持活动，最多重试 3 次，间隔 1 秒，受原始 `timeout` 约束。若收到取消、急停、驻车或人工接管，任务结束。
- `stop_commanded=true` 表示导航自身发起的目标停止请求已收到确认。外部 Hold、急停、人工或任务速度源接管通过错误码报告，停车有效位使用事件后的实测反馈。`stop_valid=true` 后再看 `stopped`，接管者仍在行驶时可报告有效但未停稳。`REPLACED` 表示目标已交接。误差仅在对应有效位为真时使用。

## RTK 启动与自动配准

户外模式下，`./current/run ui` 会启动 RTK。也可用界面「RTK」按钮或在导航工作区执行 `./current/run service start rtk` 单独启动接收机服务。定位服务持续处理 RTK Fixed、双天线航向和可时间配对的定位观测，条件满足即自动建立地理基准。双天线数据可用时可静止完成。只收到单天线位置时，常驻定位可从车辆已有运动中收集轨迹进行配准。

BT 在 `/ugv/status` 等待 `alignment_state=ALIGNMENT_READY (2)` 和 `wgs84_valid=true`，再发 WGS84 目标。等待期间用 `geographic_reason` 查看原因。旧 `/ugv/calibrate_rtk` 只用于兼容，调用会返回 `REJECTED / INVALID_GOAL`。从任务树中移除 `CalibrateRTK` 步骤。

GNSS 诊断话题包括 `/gnss/fix`（`sensor_msgs/NavSatFix`）、`/gnss/heading`（`slicer_gnss/Heading`）、`/gnss/fix_quality` 和 `/gnss/diagnostics`（均为 `diagnostic_msgs/DiagnosticArray`）。RTK 就绪以 `/ugv/status` 为准。

- `wgs84_latitude_deg`、`wgs84_longitude_deg` 是车体 `base_link` 原点的水平经纬度。`wgs84_valid=true` 时，`wgs84_stamp` 是配对的 Fixed GNSS 观测时间。已提交配准、观测配对与新鲜度满足要求后，按同一时刻的车体姿态扣除主天线杆臂。
- `yaw_enu_rad` 以正东为零，逆时针为正，范围为 ±π。`yaw_enu_valid` 和 `yaw_enu_stamp` 对应地理参考下全局 EKF 的航向与时间。地理参考建立后，GNSS 暂时不可用时，LIO 相对运动仍可延续航向估计。需要天线原始观测时订阅 `/gnss/fix`（`sensor_msgs/NavSatFix`）。

| Code | 含义 |
| --- | --- |
| 0 `SUCCESS` | 满足到点要求并确认停稳 |
| 1 `CANCELED` | 取消且确认停车 |
| 2 `REPLACED` | 被新目标替换 |
| 3 `INVALID_GOAL` | 目标、坐标系、时间戳或参数非法 |
| 4 `LOCALIZATION_UNAVAILABLE` | 定位或地理条件不可用 |
| 5 `ALIGNMENT_SPACE_INSUFFICIENT` | 可验证的配准空间不足 |
| 6 `OUTSIDE_MAP` | 目标在有效地图覆盖外 |
| 7 `NO_PATH` | 规划或执行找不到可行路径 |
| 8 `MANUAL_OVERRIDE` | 人工接管 |
| 9 `ESTOP` | 急停 |
| 10 `BASE_FAULT` | 底盘不可用或故障 |
| 11 `TIMEOUT` | 总期限耗尽 |
| 12 `GEOGRAPHIC_VERIFICATION_FAILED` | 地理到点复核失败 |
| 13 `STOP_NOT_CONFIRMED` | 停车确认超时 |
| 14 `HELD` | Hold 锁定或任务速度源接管导航。结合 `reason` 与最新速度源判断 |
| 15 `BLOCKED` | 新运动 Action 的 Guard 或有效地图通道遇阻，且已确认停稳 |
| 16 `BUSY` | 新运动 Action 遇到相对运动占用，或相对动作发起时已有活动动作 |

## 抓取与控制权交接

1. 导航到点，或取消导航并等待终态和实测停稳。发抓取目标前确认底盘在线、无人接管、`hold=false` 且没有活动导航目标。逐个发送抓取或释放目标。
2. 视觉节点通过 `/ugv/cmd_vel/mission` 和 `/ugv/actuators/servo` 接管任务动作。底盘驱动、Mux 和 Guard 在整个过程中保持运行。`PICK` 成功时 `needs_release=true` 表示保留吸附。失败或取消且 `needs_release=true` 时先处理持物或恢复，再决定后续动作。
3. 视觉任务结束时清零并退出任务速度流。继续导航前等待新鲜的 `/ugv/status` 显示 `stop_valid=true`、`stopped=true`、`active_velocity_source=zero`，且 `goal_id`、`nav_goal_id` 为空。收到导航的 `STOP_NOT_CONFIRMED` 或缺失结果时，先核对车辆和任务状态。

现场 UI 从 Action 生命周期、终态 `message` 和 `needs_release` 显示结果。视觉节点日志包含更详细的失败原因。相机预览、识别结果和细分进度待视觉组提供对应 ROS 接口。

## 配置与调用示例

在使用中的导航发布目录加载 `install/setup.bash`。视觉节点在同一 ROS Master 单独启动，在视觉工作区用 `SLICER_NAV_INSTALL=/path/to/navigation/install ./tools/build.sh -j2` 配套构建。加载视觉安装环境，再运行 `roslaunch slicer_visual_grasp visual_grasp.launch`。现场 UI 由 `slicer_operator_ui` 提供，在导航工作区运行 `./current/run ui`。带视觉区时增加 `SLICER_GRASP_INSTALL=/path/to/slicer-visual-grasp/install` 环境变量。

单次导航示例覆盖本地与地理目标。以下经纬度变量需事先设为现场十进制度坐标。

```bash
source install/setup.bash
/usr/bin/python3 docs/examples/navigate.py local 1.0 0.0
/usr/bin/python3 docs/examples/navigate.py wgs84 "$TARGET_LATITUDE" "$TARGET_LONGITUDE"
```

组合示例按顺序执行导航到点、抓取、在同一地点释放、确认底盘空闲停稳及继续导航。现场用事先确认的两组 `map` 坐标。执行需要车端已处于 Release 状态，由一个任务执行流负责。

```bash
source /path/to/slicer-visual-grasp/install/setup.bash --local
source install/setup.bash --extend
/usr/bin/python3 docs/examples/nav_grasp_nav.py "$PICK_X" "$PICK_Y" "$NEXT_X" "$NEXT_Y"
```

两个示例以 JSON 输出终态，Ctrl+C 仅取消当前调用的 GoalHandle。组合示例在失败、超时或未确认停稳时停止流程，并在视觉终态保留 `needs_release`。

在独立 ROS Master 下用 `roslaunch slicer_bringup ugv_mock.launch` 联调导航。组合示例须加载视觉安装环境，再以 `vision:=true` 启动 Mock。Mock 默认非 Hold，地理位置和 ENU 航向有效位保持为假。

Mock 可在运行中设置 `/ugv_mock/fault`，例如 `rosparam set /ugv_mock/fault gnss_loss`。支持 `none`、`hold`、`estop`、`manual_override`、`base_fault`、`gnss_loss`、`path_failure`、`stop_unconfirmed`。用 `none` 清除故障，再按需要显式 Release。该入口仅用于 BT 软件测试。

## 统一 Python 客户端

加载导航发布安装。要执行视觉动作，同时加载匹配的视觉安装。在调用程序自己的 ROS 节点中创建一个客户端。

```python
import rospy
from slicer_client import UgvClient

rospy.init_node("vehicle_task")
client = UgvClient(server_timeout=3., result_timeout=125.)
status = client.get_status()  # 缺失或过期时为 None
goal = client.navigate_map(x, y, yaw=None)  # 已确认的现场目标，单位 m
# 可在 BT 的后续 tick 检查 goal.done 和 goal.outcome。
```

| API | 用途 |
| --- | --- |
| `base_go(distance_m, max_speed_mps, wait=False, *, timeout=None, guard=1)` | 有符号直行，单位 m、m/s。默认启用 Guard。 |
| `base_turn(angle_deg, wait=False, *, timeout=None, guard=1)` | 有符号原地转向，单位度，顺时针为正。默认启用 Guard。 |
| `navigate_direct(x, y, wait=False, *, timeout=None)` | `map` 绝对位置直达。 |
| `navigate_map(x, y, yaw=None, wait=False)` | 本地地图导航。 |
| `navigate_wgs84(lat, lon, wait=False, verify=False)` | 经纬度导航。配送目标显式传 `verify=True`。 |
| `navigate_goal(goal, wait=False)` | 发送完整的 `NavigateToPointGoal`，用于显式设置超时、容差等字段。 |
| `pick(wait=False)`、`release(wait=False)` | 视觉动作，需要匹配的视觉安装和服务端。 |
| `cancel_current()` | 只取消此客户端最近派发且仍活动的目标。 |
| `get_status()` | 返回新鲜的 `UgvStatus` 或 `None`。 |

默认返回可轮询的 `GoalCall`，`wait=True` 返回 `Outcome(state, result)`。到点和抓取仍按上文各自的 Action 结果判断。服务器不可用或等待终态超时抛出 `UgvClientError`。等待超时只请求取消当前发送的目标，调用者应核对新鲜的停稳状态。

BaseGo、BaseTurn 的 BT 端口、ROS 字段和停车返回码见 [Guard 参数](BT_MOTION_INTERFACE.md#guard-参数)。

## 空地 typed V2 接入

`./current/run ui` 连接 ROS 后启动 `/slicer_air_ground_bridge`。右下角「空地通信」绿色表示节点运行。飞机未上线时可照常操作本地功能。按钮可停启。关闭 UI 会退出它启动的桥接。已存在的桥接直接复用。

消息契约与飞机组 AG_Client `bd6f04c` 的 typed V2 一致。将飞机网关的 `/air_ground/v2/command` 接到同一 ROS Master，双 Master 时在电台网络上同步相同话题。

| 话题 | 用途 |
| --- | --- |
| `/air_ground/v2/command` | `slicer_air_ground_msgs/V2Command` 的 `SET_TARGET` 派发一个 WGS84 目标并要求停稳地理复核，`STOP` 只取消匹配的本桥接目标。每次只接收一个活动飞机任务。其它操作回执拒绝。 |
| `/air_ground/v2/state` | `slicer_air_ground_msgs/V2State` 的 `last_command` 回报命令受理。任务只在 Action 成功且停稳时进入 `COMPLETED`。取消停稳为 `STOPPED`，失败为 `BLOCKED` 并附原因。 |
| `/air_ground/v2/ugv_status` | 转发新鲜的 `slicer_interfaces/UgvStatus` 原始快照。需要整帧时将此话题加入双 Master 白名单，飞机端加载同签名的 `slicer_interfaces`。 |

在车机本地已有任务、Hold、急停或人工接管时拒绝飞机导航请求。关闭桥接会请求取消它自己的活动导航目标。车辆停稳由导航终态和新鲜底盘状态确认。
