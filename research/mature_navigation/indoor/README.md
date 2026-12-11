# 首次受监督室内测试

研究入口在 Jetson 的 Noetic 主机上运行。ROS1 继续持有公开动作、定位、急停、Hold 和底盘。Jazzy 在独立网络和设备命名空间内运行原生 Planner Server、Controller Server 和 BT Navigator，仅经子进程管道交换带时间戳的数据。研究入口默认使用本机已解包的 ARM64 Jazzy 环境，可通过 `NAV2_ROOTFS` 指定同一版本的根目录。

## 现场命令

在车端两个终端进入同一目录。

```bash
cd ~/workspace/slicer-navigation-next/build/worktrees/mature-navigation-eval/research/mature_navigation/indoor
```

终端一运行 `./run field`。看到“车辆已停稳”后，在终端二操作。程序自动打开研究版 RViz、开始录包，并在发点前显示固定的 map 目标坐标。车体相对坐标单位为米，第一项向前，第二项向左。

| 操作 | 命令 |
|---|---|
| 首测空地前向启停 | `./point rel 0.65` |
| 前方 2 m | `./point rel 2` |
| 前方 2 m、左侧 1 m | `./point rel 2 1` |
| 绝对 map 目标 | `./point map X Y`（把 X、Y 换为现场坐标） |
| 查看状态和本次录包位置 | `./point status` |
| 取消当前导航目标 | `./point cancel` |
| Hold 停车 | `./point hold` |
| 结束并恢复正式底盘 | `./run restore`；也可在终端一按 **Ctrl-C** |

**每次只发一个目标。** 核对确认提示后才会解除 Hold 并发送位置目标。屏上可直接用 **2D Nav Goal** 选点，在弹窗中确认；终端也可用 `./point confirm` 确认最近一次 RViz 选点。后续斜向、绕障和通道测试由操作员根据上一段的运动与停车表现决定。

每次运行都会打印录包路径。录制时为 `navigation.bag.active`，正常退出后为同目录的 `navigation.bag`。现场入口要求正式定位和底盘已运行，正式 navigation 和 vision 服务处于 inactive。Hold 影子预检拒绝时会显示原因，并保留原底盘。开发者可用 `./run fake` 复现假底盘闭环，或用 `./run shadow` 单做静止检查。

## 首次现场交接前的验证记录（2026-12-11）

下表记录交接前的验证。现场是否就绪以及当前停车反馈可用 `./point status` 查询。

| 运行记录 | 结果 |
|---|---|
| `fake.Vb5Uzwh0`，Jetson 假底盘 | 公开动作的 0.65 m 目标在 0.572 m 处确认停稳（容差 0.08 m）。暂停导航进程后 0.242 s 首次输出零速。取消、Hold、人工接管及急停后均读取到停稳反馈。 |
| `shadow.h2kT2JtB`，真实 Hold | 3 条路径，46/46 个非零候选的起步扫掠及已发速度制动扫掠均通过。 |
| `shadow.1dLQQDNT`，真实 Hold | 3 条路径，44/46 通过。两次实测运动扫掠进入车尾边缘未知格 (96,100)，该轮预检拒绝交接。 |
| `shadow.Nr5oSo0i`，真实 Hold | 3 条路径，46/46 通过。此轮同步点云、TF、扫描和 Guard 原始图保存在 `live_capture/final_sync.bag`。 |

三次影子运行均保持 Hold，真实导航命令数与底盘非零输出数均为零。Guard 在运动中会按新的扫描和反馈重新判断每一条输出。研究追踪实际调用的 Nav2 插件为 Jazzy 1.3.14 的 SmacPlannerLattice 和 RegulatedPurePursuitController。现场交接及恢复流程仅做过隔离核查。归档起步、车尾观测与注入近障的依据见[起步与制动记录](guard.md)。

## 如何读日志

每次运行先打印一个独立目录，默认在 `~/workspace/data/slicer-indoor-first-20261211/`。假底盘结果见 `fake_result.json`；影子结果见 `bridge.jsonl` 的 `shadow_summary` 和独立的 `chassis_shadow.json`。前者报告真实路径数、非零候选数、Guard 拒绝原因，后者记录 Hold、车身输出、实际反馈及真实导航命令数。保持静止时的短时间预览只能验证起步候选，行驶后的观测、轮滑和实际制动要由后续现场闭环验证。

影子检查对同一候选分别计算从静止起步的第一步和该速度已经发出时的制动扫掠，任意一次拒绝都会记录。若原生规划失败，运行目录保留近期姿态、源地图及原生全局代价图，供离线复现。RViz 可查看 `/ugv/research/observed`、`/ugv/research/map`、`/ugv/research/nav2/local_costmap` 和含航向的 `/ugv/research/nav2/path`。

## 地图与运动约束

- `/ugv/research/map` 保存本次会话中有真实证据的自由格和障碍，固定在启动位置附近 10 × 10 m，分辨率 5 cm。Nav2 两张原生代价图各执行一次静态层和膨胀层更新；RPP 与膨胀层共享衰减系数 5.0，膨胀半径 0.45 m。
- `/ugv/research/observed` 给 Guard 使用。与扫描同时间戳的 `/scan_raw`、`/scan` 和现有 `/cloud_registered_body` 经 TF 对齐。射线从实际激光原点出发，位于底盘中心前方 0.060 m、高 0.115 m。有效二维回波与完全处于车体内部的格提供即时证据。近场 0.50 m 内还检查原始三维线段实际穿过的 5 cm 激光高度层，跨车体边缘的格须有车体外的正长度穿越。测得车体外、原有效碰撞高度带内的近障始终优先；自车端点、被遮挡的射线、越过高度层的终止格不提供补充自由证据。
- Guard 检查扫掠的单个未知格时，还可查询紧前一帧同格的真实自由观测。前后帧须同地图几何、序号连续、同控制代次；前帧观测和接收年龄均在 0.25 s 内，格子完整处于近场、当前视线无遮挡。上一帧纯车体内部格不能提供这种证据，补证不会写回地图或传给再下一帧。
- 现场正式参数当前为前 0.115 m、后 0.165 m、左右各 0.160 m。研究节点通过独立命名空间读取下述实测外廓，`profiles.json` 记录每次交接时读取的正式参数。研究运行不覆写正式参数树。
- State Lattice 采用 Jazzy 随附的差速运动原语，前向展开；RPP 前向跟踪。BT 以 1 Hz 更新路径，独立控制器配置为 15 Hz。车体相对 `base_link` 前 0.105 m、后 0.175 m、左右各 0.180 m。限速为 0.12 m/s、0.35 rad/s。制动扫掠覆盖当前实测运动、候选、上一条已发送速度及过渡段，并考虑 C30D 的速度编码精度。[起步与制动记录](guard.md)
