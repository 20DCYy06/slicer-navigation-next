# BT 基础运动接口

服务端和 BT 使用同一个 ROS Master。接入时先加载候选 `install/setup.bash`，再以 `slicer_interfaces` 作为 Catkin 依赖重新编译 BT。现有 `max_g` 节点引用本地生成的 Action 类型。将三个新动作的头文件与类型引用切换到下表所列的 `slicer_interfaces` 定义，并在两端用 `rosmsg md5` 核对消息指纹。

| BT 节点 | Action 与类型 | Goal | Feedback / 动作 Result |
| --- | --- | --- | --- |
| `BaseGo` | `/ugv/base/go` · `BaseGoAction` | `distance_m` 正前进、负后退，`max_speed_mps` 有限且大于零 | `traveled_m`、`remaining_m`、`speed_mps` / `traveled_m`、`error_m` |
| `BaseTurn` | `/ugv/base/turn` · `BaseTurnAction` | `angle_deg`，顺时针为正，可跨零和转多圈 | `turned_deg`、`remaining_deg`、`angular_speed_degps` / `turned_deg`、`error_deg` |
| `NavRaw` | `/ugv/navigate_direct` · `NavigateDirectAction` | `mode=LOCAL_POSE=1`，`local_target.header.frame_id=map`，绝对 x/y，单位 m | `phase`、`remaining_distance_m` / `position_error_m` |
| `NavRawAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `LOCAL_POSE=1`，`map` 绝对位置，使用规划避障 | 沿用导航接口 |
| `NavGeo`、`NavGeoAvoid` | `/ugv/navigate` · `NavigateToPointAction` | `WGS84=2`，经纬度为十进制度，配送设 `require_geographic_verification=true`，两者均使用规划避障 | 沿用导航接口 |
| `CalibrateRTK` | `/ugv/calibrate_rtk` · `NavigateToPointAction` | 默认 `mode=0`，可填 `timeout` | 沿用导航阶段和停稳字段 |

`BaseGo` 和 `BaseTurn` 以服务端受理时的同帧连续 `odom` 为起算点。直行位移和速度都有前后符号，误差为请求值减测量值。转向的测量、剩余、误差和角速度都沿用顺时针为正的度制。`NavRaw` 保持请求的 `map` 目标，终点只按位置检查。上游 `odom` 点先通过有效 TF 转到 `map`。目前 LIO 投影节点没有提供 `camera_init→map` TF。

三个新 Action 的 `timeout` 是执行期限，零使用服务端默认 120 s，负值无效。期限过后立即进入停车，终态可能再等待一个 `stop_timeout_s` 窗口，现场默认 3 s。默认到位容差为直行纵向 0.03 m、横向 0.06 m、航向 5°，转向 3°，直达位置 0.10 m。直达运动进入容差的 80% 后请求停车，停稳后按完整容差验收。直行速度上限取请求值与统一限值的较小值。转向默认最高 0.30 rad/s、角加速度 0.50 rad/s²，直达默认最高 0.20 m/s，均受统一限值约束。无法测量的动作字段为 `NaN`。阶段沿用导航的编号，依据该动作实际进度发布。

进入下一动作须同时满足 `SUCCEEDED`、`code=SUCCESS`、`stop_valid=true`、`stopped=true`。新 Action 的 `BLOCKED=15` 表示已确认停稳的通道遇阻，定位或地图失鲜返回对应不可用结果。停车无法确认时返回 `STOP_NOT_CONFIRMED=13`，保留最初原因。`BUSY=16` 表示已有相对动作或相对动作发起时有其他运动占用，旧导航或配准入口用 `HELD=14` 表达相对动作占用。`REPLACED=2` 表示新目标接手，BT 只取消自己派发的 GoalHandle。当前动作和最近终态可以订阅 `/ugv/status`，外部接管后再确认最新底盘状态和控制权。

## CalibrateRTK

新配准先沿已观测短直廊出行，停稳后提交变换，再沿实际出行轨迹倒车并恢复出发朝向。成功时同时满足返程位姿、停车、当前配准 ready 和同一配准版本。返程最终位置容差为 0.08 m，倒车时进入其 80% 后恢复朝向并停车。这里的起点是当次准备运动开始的位姿。已配准且 ready 时，服务端复核当前版本与新鲜停稳证据后直接成功。已有配准降级时返回定位不可用。

返程失败时，之前提交的变换仍可能有效。重复调用只检查并复用当前配准，前次返程失败仍需由任务逻辑处理。首次 WGS84 目标继续自动配准并返程，之后运行原目标，准备、返程和导航共用同一个执行期限。要求地理复核的 WGS84 运动用位置容差的 80% 作为接近目标的停车门槛，停稳后仍用原容差核对地图位置与 GNSS。飞机搜索可并行，飞机目标先缓存，由 BT 决定何时取消配准或派新目标。抓取等车体任务等待配准结束及控制权交接。

单动作示例用 `slicer_client`，支持 Ctrl+C 取消自己发出的目标。完整错误码和现场顺序见 [公共接口](INTERFACE.md)、[调用示例](examples/bt_motion.py)及[现场试验](BT_MOTION_FIELD_TEST.md)。
