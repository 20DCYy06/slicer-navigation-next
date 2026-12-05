# BT 基础运动接口

服务端和 BT 使用同一个 ROS Master。接入时先加载候选 `install/setup.bash`，再以 `slicer_interfaces` 作为 Catkin 依赖编译 BT。`BaseGo` 和 `BaseTurn` 加入了 `disable_guard` 字段，旧版客户端需重新生成消息或重新编译。用 `rosmsg md5 slicer_interfaces/BaseGoActionGoal` 和 `rosmsg md5 slicer_interfaces/BaseTurnActionGoal` 核对两端消息指纹。

| BT 节点 | Action 与类型 | Goal | Feedback / 动作 Result |
| --- | --- | --- | --- |
| `BaseGo` | `/ugv/base/go` · `BaseGoAction` | `distance_m` 正前进、负后退，`max_speed_mps` 有限且大于零 | `traveled_m`、`remaining_m`、`speed_mps` / `traveled_m`、`error_m` |
| `BaseTurn` | `/ugv/base/turn` · `BaseTurnAction` | `angle_deg`，顺时针为正，可跨零和转多圈 | `turned_deg`、`remaining_deg`、`angular_speed_degps` / `turned_deg`、`error_deg` |
| `NavRaw` | `/ugv/navigate_direct` · `NavigateDirectAction` | `mode=LOCAL_POSE=1`，`local_target.header.frame_id=map`，绝对 x/y，单位 m | `phase`、`remaining_distance_m` / `position_error_m` |
| `NavRawAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `LOCAL_POSE=1`，`map` 绝对位置，使用规划避障 | 沿用导航接口 |
| `NavGeo`、`NavGeoAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `WGS84=2`，经纬度为十进制度，配送设 `require_geographic_verification=true`，两者均使用规划避障 | 沿用导航接口 |
| `CalibrateRTK` | `/ugv/calibrate_rtk` · `NavigateToPointAction` | 兼容入口已废弃 | `REJECTED`、`code=INVALID_GOAL` |

`BaseGo` 和 `BaseTurn` 使用轮速里程计和 MID360 的偏航角速度，经独立 EKF 得到连续相对里程计。两者直接生成底盘速度，经 Mux 下发，无需 RTK、点云配准或路径规划。直行测量初始车头方向上的有符号位移，转向累计解缠后的偏航角。执行期间轮速或 IMU 超时会停车并返回定位不可用。直行位移和速度都有前后符号，误差为请求值减测量值。转向的测量、剩余、误差和角速度都沿用顺时针为正的度制。`NavRaw` 保持请求的 `map` 目标，终点只按位置检查。上游 `odom` 点先通过有效 TF 转到 `map`。目前 LIO 投影节点没有提供 `camera_init→map` TF。

两个 BT 节点都接受 `guard="1"`（默认）和 `guard="0"`。Python 客户端使用 `guard=1` 或 `guard=0`。直接发 ROS Action 时对应 `disable_guard: false` 和 `disable_guard: true`。设为 0 时，该次动作跳过障碍检查，可在没有扫描和代价地图时执行。急停、人工接管、速度上限和实测停稳确认仍有效。

三个新 Action 的 `timeout` 是执行期限，零使用服务端默认 120 s，负值无效。期限过后立即进入停车，终态可能再等待一个 `stop_timeout_s` 窗口，现场默认 3 s。默认到位容差为直行纵向 0.03 m、横向 0.06 m、航向 5°，转向 3°，直达位置 0.10 m。直达运动进入容差的 80% 后请求停车，停稳后按完整容差验收。直行速度上限取请求值与统一限值的较小值。转向默认最高 0.30 rad/s、角加速度 0.50 rad/s²，直达默认最高 0.20 m/s，均受统一限值约束。无法测量的动作字段为 `NaN`。阶段沿用导航的编号，依据该动作实际进度发布。

进入下一动作须同时满足 `SUCCEEDED`、`code=SUCCESS`、`stop_valid=true`、`stopped=true`。新 Action 的 `BLOCKED=15` 表示已确认停稳的通道遇阻，定位或地图失鲜返回对应不可用结果。停车无法确认时返回 `STOP_NOT_CONFIRMED=13`，保留最初原因。`BUSY=16` 表示已有相对动作或相对动作发起时有其他运动占用，导航入口用 `HELD=14` 表达相对动作占用。`REPLACED=2` 表示新目标接手，BT 只取消自己派发的 GoalHandle。当前动作和最近终态可以订阅 `/ugv/status`，外部接管后再确认最新底盘状态和控制权。

## CalibrateRTK

常驻定位接收到合格 RTK 位置与双天线航向后自动建立地理基准，BT 可从 `/ugv/status` 读取 `alignment_state` 和 `transform_version`。旧 `CalibrateRTK` 入口接到请求后直接拒绝，底盘零指令。

`NavGeo` 使用当前地理基准投影 WGS84 目标。要求地理复核的运动用位置容差的 80% 作为接近目标的停车门槛，停稳后仍用原容差核对地图位置与 GNSS。
