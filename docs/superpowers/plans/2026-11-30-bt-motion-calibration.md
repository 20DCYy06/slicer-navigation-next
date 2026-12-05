# BT 基础运动与独立 RTK 配准对接 Implementation Plan

> For agentic workers: Use superpowers:subagent-driven-development or superpowers:executing-plans if available, and use the repository's worktree and verification practices. 本轮用户已确认方案及车端 Codex 执行方式，直接推进已授权工作，无需重新申请方案审批。

**Goal:** 在独立分支与 worktree 中实现 BaseGo、BaseTurn、NavRaw，复用已有规划导航和独立 RTK 配准，交付可供 BT 接入的接口、客户端、测试及车端候选。
**Architecture:** 各动作的控制器独立成小模块；与现有导航、配准共用一个活动目标的接纳、授权、取消和停车收尾机制。所有自主速度继续通过现有 Mux、Guard、唯一底盘 driver；BT 负责任务顺序，导航栈负责一次动作的执行。
**Tech Stack:** ROS1 Noetic、actionlib、Python、现有 Catkin/C++ 导航插件、现有 C30D V1.10 主机依赖。
**Spec:** 本文件第 2–4 节是本轮已同意的行为规格；来自用户 BT 对接表及主对话中已确认的补充。
**日期:** 2026-11-30，香港时间。

## 当前状态与证据边界

- 仓库：https://github.com/20DCYy06/slicer-navigation-next
- 主对话最后只读核对的 main：c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1。用户原需求表参考 f774b7df4b6dc255cdf461be117124c0e38d2876；关键导航 Action、执行器、核心 Mux/Guard 在这两版间未变。
- 本文件不宣称车端当前 checkout、运行安装空间、固件或配置就是上述提交；执行者先核实。主对话没有访问车端工作区，也没有替你建分支或修改源码。
- 已存在：/ugv/navigate、/ugv/calibrate_rtk、带目标标识的导航速度链、常驻 Mux/Guard/driver、实测停稳判据、slicer_client。
- 尚未实现：/ugv/base/go、/ugv/base/turn、/ugv/navigate_direct。
- 独立配准当前已包含提交配准后的沿轨倒车返回。首次 WGS84 导航复用同一准备和返回流程。
- 本轮依据为源码核对，未新增实车通过记录。新接口必须分别记录软件、候选部署、现场测试结果。

## Global Constraints

- 在真实仓库的最新 origin/main 上创建独立分支和 worktree；保留车端当前运行区、未提交修改、候选和稳定发布目录。
- 不改 MCU 固件、轮速 PI、RTK 配准数学、EKF 参数、规划器选择；不在本轮提速或放宽 Guard/停车判据。
- 抓取、步进轴、真空模块和 BT 队列逻辑不由本轮实现；保留现有视觉 mission 入口与它的既有接管语义。
- 现有 NavigateToPoint.action、NavigationAuthority.srv、NavigationVelocity.msg 和 UgvStatus.msg 尽量原样保持；新增 Action 可以增加自己的字段和常量，不能为了新增接口破坏已有消息兼容性。
- 各新动作不能自己发到底盘最终输出，也不能抢串口、使用 teleop 绕过 Guard，或变成多个竞争的 mission 发布者。
- 软件开发、分支提交、隔离测试、候选构建和部署核对已获本轮授权。给出现场试验命令，由用户配合现场试测；不在未知现场状态下自行解 Hold 或发非零运动。
- 不覆盖稳定 current 指针，不合并 main；先保留为可回退的候选。
- 仓库既有 AGENTS.md、构建及发布规范以执行时实物为准；用户已确认的接口和授权优先。

## Review Focus

1. 两种 Action 使用相同裸 GoalID、迟到 cancel/服务回执/速度消息：必须只影响对应旧动作，不能停掉或驱动新动作。
2. 相对动作受理时的起点、累计多圈转角、odom 重置：不能偷换起点、把整圈折叠成零或把定位跳变当运动。
3. Guard 输出零、mission 零速流、定位/地图失鲜：不能把输出零当控制权已释放或实测停稳，不能把所有失败都报 BLOCKED。
4. 配准已提交但返程失败、返程中 RTK 降级：不能报“已回起点且配准可用”，不能用一次幂等重试覆盖前次返程失败。
5. 候选 source、install、依赖与 ROS master 串用：不能把稳定环境或实车节点接进隔离测试，也不能让两个 Mux/driver 同时运行。

## 1. 先建立隔离工作区

建议名称：
- 分支：feat/bt-motion-calibration-20261130
- worktree：真实仓库旁的 slicer-navigation-next-bt-motion-20261130

这是建议新路径，不能假定车上已有某个绝对路径。

- [ ] 核验当前仓库 origin URL、绝对路径、HEAD、git status、git worktree list，以及实际运行的 release/install 入口；只记录所需信息，不输出凭据。
- [ ] git fetch origin main，记录基线 SHA。若 main 已更新，以最新 main 为基线，针对相关文件看差异，保留队友新成果，不退回旧提交。
- [ ] 新建分支和 worktree。现有同名路径/分支不得强制覆盖，必要时使用新的明确后缀。原工作区 dirty 时保持原样，不 reset、clean 或擅自 stash。
- [ ] 阅读该 worktree 内适用的 AGENTS.md、README.md、docs/INTERFACE.md 和构建/发布规范。
- [ ] 把本任务书存入新 worktree 的 docs/superpowers/plans/2026-11-30-bt-motion-calibration.md，或仓库已规定的等价计划位置，记录真实基线和路径。

在已经确认正确仓库后，可采用以下模式，变量名不要改成 HOME 等系统变量：

```bash
slicer_repo_root="$(git rev-parse --show-toplevel)"
slicer_worktree_path="$(dirname "$slicer_repo_root")/slicer-navigation-next-bt-motion-20261130"
git remote get-url origin
git status --short --branch
git worktree list
git fetch origin main
git worktree add -b feat/bt-motion-calibration-20261130 "$slicer_worktree_path" origin/main
```

构建使用该候选自己的 build/devel/install/sdk，不指向稳定工作区的可写构建目录。按 dependencies.repos 的固定版本补齐新 worktree 依赖；不得为省事升级依赖或修改队友依赖源码。当前 README 的全量构建入口是 tools/build_candidate.sh -j2，候选封存入口是 tools/stage_candidate.sh；使用前复核最新脚本。

## 2. 固定对外接口

### 2.1 新增 Action

放入 slicer_interfaces/action，建议定义名 BaseGo.action、BaseTurn.action、NavigateDirect.action，并更新 CMakeLists.txt。

| Action / 类型 | Goal | Result 的动作字段 | Feedback 的动作字段 |
|---|---|---|---|
| /ugv/base/go · BaseGoAction | float64 distance_m；float64 max_speed_mps；duration timeout | float64 traveled_m；float64 error_m | float64 traveled_m；float64 remaining_m；float64 speed_mps |
| /ugv/base/turn · BaseTurnAction | float64 angle_deg；duration timeout | float64 turned_deg；float64 error_deg | float64 turned_deg；float64 remaining_deg；float64 angular_speed_degps |
| /ugv/navigate_direct · NavigateDirectAction | uint8 mode（LOCAL_POSE=1）；geometry_msgs/PoseStamped local_target；duration timeout | float64 position_error_m | uint8 phase；float64 remaining_distance_m |

三种 Result 都有：uint16 code、string reason、bool stop_valid、bool stopped。

- 共享含义的结果码沿用现有编号：SUCCESS=0、CANCELED=1、REPLACED=2、INVALID_GOAL=3、LOCALIZATION_UNAVAILABLE=4、OUTSIDE_MAP=6、NO_PATH=7、MANUAL_OVERRIDE=8、ESTOP=9、BASE_FAULT=10、TIMEOUT=11、STOP_NOT_CONFIRMED=13、HELD=14。
- 仅在新 Action 定义中新增 BLOCKED=15、BUSY=16；先确认执行基线没有占用这两个新编号。不要仅靠 reason 字符串表达机器需要判断的结果。
- phase 与已有导航阶段值保持一致；根据新动作实际阶段发布，不伪造全局规划进度。
- timeout=0 使用文档化的服务端默认期限，负值拒绝。执行期限到达后立即开始停止；收尾最多另用已有 stop_timeout_s，文档说明总终态可能晚于执行期限一个停车确认窗口。
- NaN/Inf 目标及非法 mode 拒绝。max_speed_mps 必须有限且 >0；实际最大速度取请求上限和当前统一运动限值的较小值。
- 未获取有效测量时，距离/角度结果不得用默认 0 冒充到位；本轮可约定无效数值为 NaN，BT 只在业务结果及数据有效时读取，接口文档明确。
- 到位容差由服务端配置，公布实际默认值。相对动作使用独立容差，不直接套导航的 0.20 m；保留现有停车阈值。离线测试可显式注入容差，不把测试夹具参数冒充现场调参结果。

### 2.2 既有能力原样复用

| BT 节点 | 调用 |
|---|---|
| NavRawAvoid | /ugv/navigate，NavigateToPointAction，mode=LOCAL_POSE，目标 frame_id=map |
| NavGeo / NavGeoAvoid | 同一个 /ugv/navigate，mode=WGS84；配送目标显式 require_geographic_verification=true |
| CalibrateRTK | /ugv/calibrate_rtk，NavigateToPointAction，默认 Goal 的 mode=0，可填 timeout |

NavGeo 和 NavGeoAvoid 当前都使用规划避障，只是 BT 两个名称；不新造“无避障 WGS84”服务。GripMove、GripOn、AutoGrip 不在本轮实现范围。

成功交接条件统一为：Action SUCCEEDED、code=SUCCESS、stop_valid=true、stopped=true。不能把任何 Action 终态或 stop_commanded=true 都当停稳。

## 3. 执行行为与控制权

### BaseGo

- distance_m 正为前进、负为后退；后退必须实际输出负 vx，不能用转身后前进替代。
- 第一版仅在没有其他活动/待接纳运动动作且有新鲜实测停稳证据时受理；忙时返回 BUSY，不排队、不悄悄抢占。
- “接收时起点”明确指服务端成功受理时：在同一新鲜 odom 帧冻结 x0、y0、yaw0。等授权期间保持停车，首次非零输出前复核控制权和定位连续性；不能在稍后悄悄重取原点。
- traveled_m=(x-x0)*cos(yaw0)+(y-y0)*sin(yaw0)，error/remaining=distance_m-traveled_m；反馈速度带前后符号。
- 控制保持起始方向并约束横向偏离。停稳后重新检查纵向误差、横向误差和航向，不以轮程或 hypot(dx,dy) 替代有符号位移。
- 使用连续 odom，不把全局 map 的 RTK 修正算入相对运动；不触发 RTK 准备。
- 不寻找绕行路线；通道受阻时停止并按结果规则终结。后方未知/地图外区域也不能当已观测自由空间。

### BaseTurn

- 外部 angle_deg、turned_deg、remaining_deg、angular_speed_degps 统一“顺时针为正，度/度每秒”。
- 内部保持既有 ROS 弧度、逆时针正约定；边界换算 theta_ros=-angle_deg*pi/180。
- 起点受理规则与 BaseGo 相同。逐帧展开 yaw 的有符号增量并累计，反方向运动应扣减；+360、-450 等不得折叠成最短角。
- 速度、加速度和到位容差由服务端配置并受统一限值约束，复用现有航向控制经验；不改 MCU 控制环，不盲加最低 PWM。
- odom 失鲜、时间倒退、参考重置/异常跳变时停止失败，不猜测缺失转角。

### NavRaw / NavigateDirect

- mode 只允许 LOCAL_POSE=1，local_target.header.frame_id 只允许 map，单位米。
- 第一版仅位置到点，不要求终点朝向；orientation 不作为最终朝向指令。
- 小型直达控制器：先朝向目标，再沿直达方向行驶并纠正偏差，不调用全局规划绕障；全过程经过 Guard。
- 可以引用当前 map→odom TF 完成控制计算，但绝对目标始终是请求中的 map 目标；不能悄悄把它改成“从受理位置再走一段”。
- 上游 odom 目标须先经有效 TF 转 map。不要承诺当前有 camera_init→map TF；现 lio_projector 不发布那条关系。
- 持续 SOFT_CAP 可以减速执行；明确硬阻挡进入停止。有效地图中的不可通行通道用 BLOCKED，并在 reason 说明；LIO/TF/地图失鲜用对应不可用结果。
- BLOCKED 必须在确认实测停稳后返回；无法确认停稳时返回 STOP_NOT_CONFIRMED，保留最初遇阻原因。

### 共用一个执行生命周期

优先在现有执行进程中注册新 Action，有限提取共同的目标接纳、owner、授权/撤权、停止确认和终态适配；相对运动、直达控制分别放独立模块。不要把不同 Action 当作拥有 NavigateToPointGoal 所有字段；使用明确适配层。

- 内部 owner 能区分 Action 种类及 GoalID/唯一代次，解决跨入口相同裸 GoalID、旧取消与旧速度问题。
- 无效新 Goal 不影响旧动作。
- BaseGo/Turn 在其他动作活动时拒绝 BUSY；它们活动期间也不接受另一个自主动作悄悄接手。新 Action 可返回 BUSY；旧 Navigate/Calibrate 接口沿用可表达控制占用的 HELD，附明确原因，不新增旧 Action 常量。人工、急停、Hold、视觉 mission 接管沿用原有中断规则。
- Navigate、CalibrateRTK、NavigateDirect 在不涉及正在运行的相对动作时保留合法目标替换机制：旧速度路由关闭、旧目标撤权完成后，才允许新控制器输出；REPLACED 仅表示交接，不表示已停稳。
- 取消只针对自己的 owner，不调用全局 Hold 来代替自己的取消。旧 release/cancel 不能撤销新 owner。
- 所有速度带正确目标身份经现有导航授权出口到 Mux/Guard，不额外往 mission 发布。
- BaseGo/Turn 不执行全局 RTK/经纬度准备检查；保留当前 Guard 所需的局部 odom、感知和 local costmap。当前地图生产节点仍需运行，不能只起 driver 后以为保护齐备。
- active_velocity_source=zero 不能证明 mission 已释放；最终以现有原子授权结果判断。
- 状态发布保持单一汇总，所有新动作能被 /ugv/status 看到；不要新增多个同话题状态发布者。必要的动作种类细节可写 reason，BT 的程序控制靠 Action 结果和有效状态。

## 4. CalibrateRTK：复用与本轮小修

保持现有行为：
- 未配准：选取已观测短直廊，现有 move_base 出行采样，合格后停稳提交配准，沿实际 odom 轨迹倒车返回本次起点并恢复朝向。
- 已配准且 ready：复核当前版本和新鲜实测停稳，不再出行，不强制重标定。
- 已有配准但已降级：报告定位不可用，不自行清掉变换重来。
- 未提前配准的首次 WGS84 导航：复用同一准备/返回流程，然后继续原地理目标；本次导航 deadline 包含准备和返程。
- 取消或异常以停止收尾，不强制盲目返程。

本轮修改：
- 新配准的 confirm_return() 在位置/朝向回到本次起点、实测停稳后，增加 geo.ready 及 geo.version==task.alignment_version 的复核。
- 两种成功出口都须与当前配准可用性一致；返程时 RTK 已失效不能还报“全部就绪”。保留已提交 transform 的既有生命周期，不为返回失败回滚它。
- 明确文档：提交配准发生在回程之前。提交后回程失败时，配准可能仍有效，但本次返回失败。
- 再调 CalibrateRTK 会复用现有配准，不能承诺继续上次未完成的回程。本轮不新增自动续返；BT 不可用重复调用的幂等成功覆盖前次回程失败。
- “起点”是本次准备运动开始的位置和朝向，不一定是 map(0,0)，也不一定是装载点。
- Feedback 用已有阶段和有效字段；reason 可用于展示，BT 不通过正则解析文字来推进动作。
- 飞机搜索可并行；飞机目标先缓存，是否打断配准由 BT 显式决定。抓取等车体运动任务要等配准 Action 结束和控制权交接。

## 5. 实施顺序（最多三段交付）

### 任务一：新增动作契约与受控相对/直达运动

**已存在的重点文件：**
- src/slicer_interfaces/CMakeLists.txt
- src/slicer_interfaces/action/NavigateToPoint.action（保留定义）
- src/slicer_navigation/scripts/navigate_server.py
- src/slicer_navigation/src/slicer_navigation/goal_ownership.py
- src/slicer_navigation/src/slicer_navigation/rtk_return.py
- src/slicer_navigation/src/slicer_navigation/move_base_adapter.py
- src/slicer_base/src/slicer_base/motion_guard.py
- src/slicer_base/src/slicer_base/velocity_mux.py
- src/slicer_base/scripts/velocity_mux.py

**建议新增：**
- src/slicer_interfaces/action/BaseGo.action
- src/slicer_interfaces/action/BaseTurn.action
- src/slicer_interfaces/action/NavigateDirect.action
- src/slicer_navigation/src/slicer_navigation/relative_motion.py
- src/slicer_navigation/src/slicer_navigation/direct_motion.py
- 若为避免重复所需，新增小型 action_execution.py；只抽本轮共用生命周期，不重构整个导航框架。
- tests/test_relative_motion.py
- tests/test_direct_motion.py
- tests/test_motion_action_ownership.py

**输入/输出：** 新 Action 目标、连续局部位姿、当前 map 目标/TF、统一限值和底盘状态 → 本 owner 的速度命令、Feedback 和 Result。

- [ ] 先增加能暴露规格错误的控制器和所有权测试。必须包含：正/负距离；同样前向投影但侧移超限不能成功；受理后不得重采起点；跨±pi/+360/-450；同一 GoalID 的跨入口取消；忙碌拒绝不影响旧动作。
- [ ] 提取最小共用执行部分并接入三种 Action；实现上述控制器，复用既有守护与实际停车证据。
- [ ] 增加遇阻、传感失鲜、取消、超时、Hold、接管、停车证据不足的终态测试。Guard 输出零及动作前的旧 stopped 样本不能作为本次停车完成。
- [ ] 执行新增测试及受影响的 test_control_ownership.py、test_goal_contract.py、test_navigation_replacement.py、test_guard_layers.py。按实际仓库入口运行，记录命令和结果，不把未执行项写成通过。
- [ ] 提交独立功能提交，保持新工作区可复核。

### 任务二：配准终态小修与统一客户端

**修改：**
- src/slicer_navigation/scripts/navigate_server.py
- tests/test_rtk_calibration.py
- tests/test_rtk_return.py（需要时）
- src/slicer_client/src/slicer_client/client.py
- tests/test_slicer_client.py

**客户端新增建议：**
- base_go(distance_m, max_speed_mps, wait=False, *, timeout=None, ...)
- base_turn(angle_deg, wait=False, *, timeout=None, ...)
- navigate_direct(x, y, wait=False, *, timeout=None, ...)
- calibrate_rtk(...) 保留现有方法。
- cancel_current() 覆盖新动作，仍只取消这个客户端实际发送的目标，不广播 cancel-all。

- [ ] 先新增“返程到起点但 geo.ready=false / version改变不得成功”的失败测试；保留已配准幂等、正常返程成功、取消阻止提交等用例。
- [ ] 完成第4节的小修，校验配准提交后回程失败时 transform 不被误删；不添加自动续返。
- [ ] 给三种新动作加入客户端封装；NavGeo 文档/示例显式 verify=true，不悄改既有便利 API 的默认行为。
- [ ] 核对客户端目标单位、符号、map frame、Calibrate mode=0、取消归属和结果判定，执行针对性测试。
- [ ] 提交配准与客户端提交。

### 任务三：隔离联调、候选部署核对与现场试验交付

**新增/更新：**
- docs/INTERFACE.md 的公共动作表
- docs/BT_MOTION_INTERFACE.md（给 BT 同学的简短接口页）
- docs/BT_MOTION_FIELD_TEST.md（现场命令与记录表）
- docs/examples/ 中短小调用样例，沿用仓库风格
- 同接口 mock/ROS 检查入口，沿用现有测试架构，不再造任务系统

- [ ] 在隔离 ROS master 中做 Action 联调：正确消息类型、成功、失败、取消、跨入口忙碌、旧回执与旧取消不影响新动作、视觉 mission 中断、配准与正式导航共享生命周期。
- [ ] 在车端候选 worktree 按既有构建脚本构建；记录依赖、源码 commit、构建与 install 的对应关系。跨机消息定义一致；不能把旧 overlay 的同名包误当新接口。
- [ ] 按仓库规范提交并封存候选，从候选自身入口运行。切换测试进程前确认车辆停稳、结束旧候选任务，确保仅一套 Mux 和串口 driver；保留稳定 current 原值。
- [ ] 先核对节点、Action、参数、TF、控制链及静止状态，再交给用户现场试测。每一项测试都使用实际已构建 Action 定义，命令可复制，不用虚构经纬度。
- [ ] 输出实际软件测试结果、候选位置、回退步骤、未验证项和一页 BT 接口；无需重跑全部历史项目审查。

建议现场最小顺序：
1. 已观测空地内 BaseGo +0.3 m、-0.3 m，各自完成后确认停稳；BaseTurn ±45°或±90°；全圈先以软件用例验证，不作为首轮现场必测。
2. NavRaw 短目标直达；在直达通道放置明确可见障碍，验证 BLOCKED且已停；再用 NavRawAvoid 对照规划绕行。至少一次途中取消。
3. 室外有合格 RTK 时，独立配准出去并回本次起点；验证前方受阻但侧方有可用通道、取消，以及首次 WGS84 未配准兜底。回程新增障碍或RTK降级先做隔离注入，现场按可控场景选择。不要为了测试而盲发地理坐标。

现场记录必要项：公开 Action goal/feedback/result、/ugv/status、odom/map TF、LIO与相关定位、规划/局部地图、Guard及实际最终速度和底盘反馈。精简记录能解释成功/失败的数据；外部距离/角度与软件估计分开报告。

## 6. 回退与完成汇报

- 开始前记录原运行 release 绝对路径、启动入口和 current 指向；本文件未获得这些车端值，不能替它们填写。
- 候选异常时先停止该候选自己的任务和进程，保持底盘零输出/既有 Hold，然后使用已记录的稳定入口恢复；不靠重启/刷写 MCU 回退本轮纯 ROS 改动。
- 不删除原分支、worktree、发布目录或测试证据。
- 最终简短汇报：基线/新分支/新提交/候选路径；完成的能力；软件与实车分别通过什么；还剩什么；给 BT 的文档和给用户的下一条现场命令。
- 任务完成之前不把“编译通过、Action成功或静止检查通过”写成整车导航/停车精度验收完成。

## 7. 已核对源码索引

以下链接固定在主对话核对的 c3e3bcb；实施时与实际最新基线对照：

- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_navigation/scripts/navigate_server.py
- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_navigation/src/slicer_navigation/rtk_return.py
- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_navigation/src/slicer_navigation/observed_space.py
- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_interfaces/action/NavigateToPoint.action
- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_base/src/slicer_base/velocity_mux.py
- https://github.com/20DCYy06/slicer-navigation-next/blob/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1/src/slicer_client/src/slicer_client/client.py

## 车端执行基线

- 仓库 `/home/ugv/workspace/slicer-navigation-next`，原 checkout `candidate-field-qt-systemd` @ `6436a8c` 有队友的未提交修改。
- `git fetch origin main` 确认基线 `c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1`。
- 分支 `feat/bt-motion-calibration-20261130`，独立 worktree `/home/ugv/workspace/slicer-navigation-next-bt-motion-20261130`。
- 稳定指针 `/home/ugv/workspace/slicer-navigation-next/current` 指向该仓库的 `releases/c3e3bcbf98fe5bb25e3df78dacca9050b3da88e1`，入口 `current/run`。
