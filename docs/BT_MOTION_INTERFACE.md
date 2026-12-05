# BT 基础运动接口

服务端和 BT 使用同一个 ROS Master。接入时先加载候选 `install/setup.bash`，再以 `slicer_interfaces` 作为 Catkin 依赖编译 BT。`BaseGo` 和 `BaseTurn` 加入了 `disable_guard` 字段，旧版客户端需重新生成消息或重新编译。用 `rosmsg md5 slicer_interfaces/BaseGoActionGoal` 和 `rosmsg md5 slicer_interfaces/BaseTurnActionGoal` 核对两端消息指纹。

| BT 节点 | Action 与类型 | Goal | Feedback / 动作 Result |
| --- | --- | --- | --- |
| `BaseGo` | `/ugv/base/go` · `BaseGoAction` | `distance_m` 正前进、负后退，`max_speed_mps` 有限且大于零 | `traveled_m`、`remaining_m`、`speed_mps` / `traveled_m`、`error_m` |
| `BaseTurn` | `/ugv/base/turn` · `BaseTurnAction` | `angle_deg`，顺时针为正，可跨零和转多圈 | `turned_deg`、`remaining_deg`、`angular_speed_degps` / `turned_deg`、`error_deg` |
| `NavRaw` | `/ugv/navigate_direct` · `NavigateDirectAction` | `mode=LOCAL_POSE=1`，`local_target.header.frame_id=map`，绝对 x/y，单位 m | `phase`、`remaining_distance_m` / `position_error_m` |
| `NavRawAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `LOCAL_POSE=1`，`map` 绝对位置，使用规划避障 | 沿用导航接口 |
| `NavGeo`、`NavGeoAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `WGS84=2`，经纬度为十进制度，配送设 `require_geographic_verification=true`，两者均使用规划避障 | 沿用导航接口 |

`BaseGo` 和 `BaseTurn` 使用轮速里程计和 MID360 的偏航角速度，经独立 EKF 得到连续相对里程计。两者直接生成底盘速度，经 Mux 下发，无需 RTK、点云配准或路径规划。直行测量初始车头方向上的有符号位移，转向累计解缠后的偏航角。执行期间轮速或 IMU 超时会停车并返回定位不可用。直行位移和速度都有前后符号，误差为请求值减测量值。转向的测量、剩余、误差和角速度都沿用顺时针为正的度制。`NavRaw` 保持请求的 `map` 目标，终点只按位置检查。上游 `odom` 点先通过有效 TF 转到 `map`。目前 LIO 投影节点没有提供 `camera_init→map` TF。

## Guard 参数

| 模式 | BT XML | Python | ROS Action Goal | 行为 |
| --- | --- | --- | --- | --- |
| 默认启用 | `guard="1"` | `guard=1` | `disable_guard: false` | 使用新鲜的激光扫描与局部代价地图执行障碍限速和停车。 |
| 本次跳过 | `guard="0"` | `guard=0` | `disable_guard: true` | 仅当前 BaseGo 或 BaseTurn 绕过障碍检查和对应的扫描、代价地图就绪门槛。 |

`guard` 只接受 0 和 1。每个目标单独设置，省略时启用。使用 0 时仍需要新鲜的实际速度和相对里程计，轮速或 MID360 IMU 失鲜仍会中止动作。急停、Hold、人工接管、控制权、速度上限及实测停稳确认照常生效。`NavRaw` 和规划导航也照常走 Guard。

```xml
<BaseGo distance_m="0.30" max_speed_mps="0.20" guard="1"/>
<BaseTurn angle_deg="-90" guard="1"/>
```

Python 对应 `client.base_go(0.30, 0.20, guard=1)` 和 `client.base_turn(-90, guard=1)`。

## 超时、反馈与终态

三个新 Action 的 `timeout` 是执行期限，零使用服务端默认 120 s，负值无效。期限过后立即进入停车，终态可能再等待一个 `stop_timeout_s` 窗口，现场默认 3 s。默认到位容差为直行纵向 0.03 m、横向 0.06 m、航向 5°，转向 3°，直达位置 0.10 m。直达运动进入容差的 80% 后请求停车，停稳后按完整容差验收。直行速度上限取请求值与统一限值的较小值。转向默认最高 0.30 rad/s、角加速度 0.50 rad/s²，直达默认最高 0.20 m/s，均受统一限值约束。无法测量的动作字段为 `NaN`。阶段沿用导航的编号，依据该动作实际进度发布。

进入下一动作须同时满足 `SUCCEEDED`、`code=SUCCESS`、`stop_valid=true`、`stopped=true`。新 Action 的 `BLOCKED=15` 表示已确认停稳的通道遇阻，定位或地图失鲜返回对应不可用结果。停车无法确认时返回 `STOP_NOT_CONFIRMED=13`，保留最初原因。`BUSY=16` 表示已有相对动作或相对动作发起时有其他运动占用，导航入口用 `HELD=14` 表达相对动作占用。`REPLACED=2` 表示新目标接手，BT 只取消自己派发的 GoalHandle。当前动作和最近终态可以订阅 `/ugv/status`，外部接管后再确认最新底盘状态和控制权。

## RTK 就绪

常驻定位自动建立地理基准。BT 启动户外车端后，从 `/ugv/status` 等待 `alignment_state=ALIGNMENT_READY (2)` 且 `wgs84_valid=true`，再发送 `NavGeo` 或 `NavGeoAvoid`。旧任务树直接移除 `CalibrateRTK` 动作。RTK 启停和状态字段见 [RTK 启动与自动配准](INTERFACE.md#rtk-启动与自动配准)。

`NavGeo` 使用当前地理基准投影 WGS84 目标。要求地理复核的运动用位置容差的 80% 作为接近目标的停车门槛，停稳后仍用原容差核对地图位置与 GNSS。
