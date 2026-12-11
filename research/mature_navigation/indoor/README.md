# 首次受监督室内测试

研究入口在 Jetson 的 Noetic 主机上运行。ROS1 继续持有公开动作、定位、急停、Hold 和底盘。Jazzy 在独立网络和设备命名空间内运行原生 Planner Server、Controller Server 和 BT Navigator，仅经子进程管道交换带时间戳的数据。研究入口默认使用本机已解包的 ARM64 Jazzy 环境，可通过 `NAV2_ROOTFS` 指定同一版本的根目录。

## 2026-12-11 现场状态

具备进行首次受监督低速室内空场试验的条件，须由现场本次 Hold 预检放行。尚未在真实底盘上交接驱动、发运动目标或验证运动中制动。

| 运行记录 | 结果 |
|---|---|
| `fake.Vb5Uzwh0`，Jetson 假底盘 | 公开动作的 0.65 m 目标在 0.572 m 处确认停稳（容差 0.08 m）。暂停导航进程后 0.242 s 首次输出零速。取消、Hold、人工接管及急停后均读取到停稳反馈。 |
| `shadow.h2kT2JtB`，真实 Hold | 3 条路径，46/46 个非零候选的起步扫掠及已发速度制动扫掠均通过。 |
| `shadow.1dLQQDNT`，真实 Hold | 3 条路径，44/46 通过。两次实测运动扫掠进入车尾边缘未知格 (96,100)，该轮预检拒绝交接。 |
| `shadow.Nr5oSo0i`，真实 Hold | 3 条路径，46/46 通过。此轮同步点云、TF、扫描和 Guard 原始图保存在 `live_capture/final_sync.bag`。 |

三次影子运行均保持 Hold，真实导航命令数与底盘非零输出数均为零。Guard 在运动中会按新的扫描和反馈重新判断每一条输出。研究追踪实际调用的 Nav2 插件为 Jazzy 1.3.14 的 SmacPlannerLattice 和 RegulatedPurePursuitController。现场交接及恢复流程仅做过隔离核查。归档起步、车尾观测与注入近障的依据见[起步与制动记录](guard.md)。

## 操作

在车端进入研究目录。

```bash
cd ~/workspace/slicer-navigation-next/build/worktrees/mature-navigation-eval/research/mature_navigation/indoor
```

| 命令 | 行为 |
|---|---|
| `./run fake` | 在私有 ROS master 和模拟设备中，从公开动作发目标，经过研究 Guard、Mux、原有 mock C30D 和模拟里程计闭环停车，同时检查各项中断。 |
| `./run shadow` | 在车端请求 Hold，确认新鲜停车反馈，用真实 TF 和扫描计算车头前方 0.60 m 的虚拟目标。只记录候选速度、Guard 结果和正式底盘零输出。拒绝或失去 Hold 时返回非零。 |
| `./run field` | 启动前在当前位置重新做上述影子预检。通过后，在 Hold 下切换研究 Guard/Mux 和同协议驱动。启动时要求正式 master、定位及 base 已运行，正式 navigation 和 vision 服务处于 inactive。前台出现 `Research navigation ready under Hold` 后才进入现场人工确认。 |
| `./run restore` | 前台 field 已退出时，可显式恢复当前正式版本的 base/Guard 并核验 Hold 与新鲜停车反馈。正常退出 field 也会尝试此恢复；硬中断后使用此入口。 |

在 field 前台就绪后，操作员确认收纳态、现场空闲及接管手段，再在已加载现有 Noetic 工作区的终端调用 `rosservice call /ugv/control/release`。从现有客户端向 `/ugv/navigate` 发送亲自确认的 **map、仅位置目标**。例如在已执行 `rospy.init_node(...)` 的现有客户端中使用 `UgvClient().navigate_map(x_map, y_map, wait=True, timeout=30.)`。启动入口本身不会 Release 或发送实车目标。要停车可调用 `rosservice call /ugv/control/hold`，现有急停和人工接管亦有效。停止前台用 Ctrl-C。原先未启动的正式导航可按需使用 `~/workspace/slicer-navigation-next/current/run service start navigation`。

## 如何读日志

每次运行先打印一个独立目录，默认在 `~/workspace/data/slicer-indoor-first-20261211/`。假底盘结果见 `fake_result.json`；影子结果见 `bridge.jsonl` 的 `shadow_summary` 和独立的 `chassis_shadow.json`。前者报告真实路径数、非零候选数、Guard 拒绝原因，后者记录 Hold、车身输出、实际反馈及真实导航命令数。保持静止时的短时间预览只能验证起步候选，行驶后的观测、轮滑和实际制动要由后续现场闭环验证。

影子检查对同一候选分别计算从静止起步的第一步和该速度已经发出时的制动扫掠，任意一次拒绝都会记录。若原生规划失败，运行目录保留近期姿态、源地图及原生全局代价图，供离线复现。RViz 可查看 `/ugv/research/observed`、`/ugv/research/map`、`/ugv/research/nav2/local_costmap` 和含航向的 `/ugv/research/nav2/path`。

## 地图与运动约束

- `/ugv/research/map` 保存本次会话中有真实证据的自由格和障碍，固定在启动位置附近 10 × 10 m，分辨率 5 cm。Nav2 两张原生代价图各执行一次静态层和膨胀层更新；RPP 与膨胀层共享衰减系数 5.0，膨胀半径 0.45 m。
- `/ugv/research/observed` 给 Guard 使用。与扫描同时间戳的 `/scan_raw`、`/scan` 和现有 `/cloud_registered_body` 经 TF 对齐。射线从实际激光原点出发，位于底盘中心前方 0.060 m、高 0.115 m。有效二维回波与完全处于车体内部的格提供即时证据。近场 0.50 m 内还检查原始三维线段实际穿过的 5 cm 激光高度层，跨车体边缘的格须有车体外的正长度穿越。测得车体外、原有效碰撞高度带内的近障始终优先；自车端点、被遮挡的射线、越过高度层的终止格不提供补充自由证据。
- Guard 检查扫掠的单个未知格时，还可查询紧前一帧同格的真实自由观测。前后帧须同地图几何、序号连续、同控制代次；前帧观测和接收年龄均在 0.25 s 内，格子完整处于近场、当前视线无遮挡。上一帧纯车体内部格不能提供这种证据，补证不会写回地图或传给再下一帧。
- 现场正式参数当前为前 0.115 m、后 0.165 m、左右各 0.160 m。研究节点通过独立命名空间读取下述实测外廓，`profiles.json` 记录每次交接时读取的正式参数。研究运行不覆写正式参数树。
- State Lattice 采用 Jazzy 随附的差速运动原语，前向展开；RPP 前向跟踪。BT 以 1 Hz 更新路径，独立控制器配置为 15 Hz。车体相对 `base_link` 前 0.105 m、后 0.175 m、左右各 0.180 m。限速为 0.12 m/s、0.35 rad/s。制动扫掠覆盖当前实测运动、候选、上一条已发送速度及过渡段，并考虑 C30D 的速度编码精度。[起步与制动记录](guard.md)
