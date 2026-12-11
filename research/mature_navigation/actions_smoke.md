# Jetson 上的 Jazzy 公共动作实测

2026-12-11，在只读 ARM64 Jazzy 镜像的独立网络命名空间内运行 Nav2 1.3.14。`planner_server`、`controller_server`、`behavior_server`、`bt_navigator` 均经原生生命周期服务进入 `active`。BT 使用镜像随附的默认 `navigate_to_pose_w_replanning_and_recovery.xml`，全局 Smac 2D，局部 RPP，10 Hz 控制。实验端发布 10 × 10 m 已知空场地图，订阅真实 `/cmd_vel`，积分差速运动并发布 `/odom`、TF。此夹具只测动作接续，理想积分模型中没有底盘加减速延迟。未连接车辆、正式 ROS master、Guard 或生产动作服务。[默认 BT 树](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)

| 输入或操作 | 观测结果，第二次完整运行 |
|---|---|
| 发送 `(3,0)`，仿真位移超过 0.15 m 后发送 `(2,0.15)` | 服务器接受同一默认 BT 的新目标；旧 goal ID 返回 `ABORTED` (6)，日志记录 `Received goal preemption request` |
| 跟踪期间取消新目标 | cancel 应答含 1 个目标，动作终态 `CANCELED` (5)；从客户端请求到本地订阅首个零速度 105.2 ms，之后观察 0.4 s 无非零指令 |
| 向 Behavior Server 发送 5 s `Wait`，随即取消 | 接受，cancel 应答含 1 个目标，终态 `CANCELED` (5)；Spin 和 BackUp 在这轮只完成生命周期激活 |
| 发送由 Noetic 目标导出的 `(1.35,0)` | `SUCCEEDED` (4)，error_code 0；距目标 0.111 m，配置容差 0.12 m，全试验共 52 条 Twist，峰值 0.35 m/s |

第一次以 BT 的上游默认 `default_cancel_timeout=20` ms 运行了相同的动作序列，BT 在 halt 时记录等待 `FollowPath` 结果超时，客户端仍收到 `CANCELED`，请求后 116.1 ms 收到零 Twist。第二次使用 300 ms 等待子动作结果，未再出现此日志。两次是功能观察，未建立延迟上界。生产侧应继续保留已有的停止反馈与 goal ID 归属判定，尤其是将“被新目标取代”映射为 ROS1 `REPLACED`。[BT halt 的两个等待点](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_behavior_tree/include/nav2_behavior_tree/bt_action_node.hpp#L311-L335) [NavigateToPose 的替换条件](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_bt_navigator/src/navigators/navigate_to_pose.cpp#L196-L225)

第三次重复同一导航序列后，追加了原生 Behavior Server 的 `BackUp`。在刚刚前进经过的空闲路线，要求退 0.18 m、速度 0.08 m/s。实测最小速度 −0.080 m/s、模拟位移 0.1832 m，终态 `SUCCEEDED`，末条速度为零。随后在实测足迹车尾后 0.0733 m 放入 5 cm 厚的合成横障，等待原生局部代价地图发布该障碍格的值 254，再发送同样的 BackUp。动作返回 `ABORTED`，错误码 `COLLISION_AHEAD` (714)，无负速度，模拟位移为零。同一次运行中取消导航到零指令为 64.9 ms。模型中后障已观测、位姿准确，真实车尾执行机构遮挡、感知新鲜度、实体制动和独立 Guard 仍需另验。[BackUp 实现](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_behaviors/plugins/back_up.cpp) [原生扫掠前视碰撞判定](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_behaviors/include/nav2_behaviors/plugins/drive_on_heading.hpp#L135-L196)

第二、三次的终点来自宿主 Noetic `slicer_interfaces/NavigateToPointGoal` 生成类。135 字节 ROS1 消息经过序列化和反序列化，地图帧、位置、显式 ENU 航向、容差写入 JSON。隔离环境从 JSON 构造标准 `nav2_msgs/action/NavigateToPose`；该动作没有逐目标容差字段，夹具核对固定的 goal checker 参数与请求相符。此实验没有跨版本 actionlib/DDS 在线桥接。`/ugv/navigate` ownership、取消/反馈回传、匿名位置目标、逐任务容差与 WGS84 转换仍由现有 ROS1 契约管理；此项没有验证其端到端接线。原始 JSON、ROS1 消息、速度时序与四个服务器日志分别保存在 `data/slicer-mature-navigation-20261211/actions` 和 `actions_neutral`、`actions_backup`。

## State Lattice + RPP 对照

同一夹具用 `--lattice` 将全局插件切换为 `nav2_smac_planner::SmacPlannerLattice`，通过包索引加载 Jazzy 原版 5 cm 差速原语（标称转弯半径 0.5 m、16 航向、112 条原语），允许反向搜索，RPP 仍按前向配置运行。四个服务器均进入 `active`，原生 Planner Server 日志确认加载正确的插件和原语文件。[原语与网格元数据](https://github.com/ros-navigation/navigation2/blob/362ed55ebd28a548a3eeac55287731697ce2a52f/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json)

同样的目标替换、行驶中取消与 `Wait` 取消分别返回旧目标 `ABORTED`、新目标 `CANCELED` 和等待 `CANCELED`。取消请求后 88.1 ms 收到零 Twist，之后 0.4 s 无非零命令。Noetic 导出的 `(1.35, 0, 0)` 返回 `SUCCEEDED`，末端误差 0.1141 m。独立 `BackUp` 以 −0.080 m/s 在已走过的路段倒行 0.1829 m 并输出零速度。将新横障写入地图后，实测足迹尾沿至最近占用格边缘为 0.0280 m；同一动作返回 `COLLISION_AHEAD` (714)，没有发出负速度，仿真位移为零。原始证据为 `data/slicer-mature-navigation-20261211/actions_lattice/result.json` 及同目录日志。本次小范围路线处于已知场地中央，没有触及外缘，亦未触发默认树的清图或绕障恢复分支。

## 重跑

在本目录执行，`SLICER_NOETIC_SETUP` 指向含 `slicer_interfaces` 的 Noetic 安装环境，`NAV2_ROOTFS` 指向已解包的 ARM64 镜像。每次使用新的输出目录。

```bash
source /opt/ros/noetic/setup.bash
source "$SLICER_NOETIC_SETUP"
work=$(mktemp -d)
/usr/bin/python3 actions_smoke_noetic.py "$work"
./nav2_in_image.sh "$work" python3 /study/actions_smoke.py
cat "$work/result.json"
```

State Lattice 使用新的输出目录重新导出同一 Noetic 目标，并在最后的运行命令末尾追加 `--lattice`。
