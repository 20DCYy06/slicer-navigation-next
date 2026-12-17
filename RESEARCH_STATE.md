# Slicer 导航研究恢复入口

**07:29 UTC，等待用户确认断电后已恢复原接法。** 正式 RTK 仍按下方步骤隔离，尚未恢复。已备好独立 A 单天线配准副本 `~/workspace/field-1217-fit`，eb7858d-fit4-a5bdb8b85e。未启动，未发车。还原接线后先按下文复核停稳、Hold、原位接收，撤临时隔离、恢复正式 RTK。随后若仍为研究占用，优先在上述副本执行 `./run check` 和 `./run a --rtk`，保持 Hold，核对录包、主天线以及 GNSS 对 EKF 和航向的隔离。此步骤取代下文的本地版启动建议。操作员自己选择可见的本地 map 目标，尽量连续 6 至 8 m。配准后用同版本后续位移核验，未复核不发经纬度，先近后远。还车在该目录 `./run restore`。封存 A、B 和正式版本未改。

**12 月 17 日 07:20 UTC，已交叉采样，等待整车断电还原。** 上电后必须先确认用户已将原左线接 ANT1、原右线接 ANT2。开机时临时 RTK 隔离应仍在，默认 Hold 不保留，先只读 `~/workspace/field-1217/run check`，确认空闲后用 current/install/lib/slicer_bringup/quiesce_node.py Hold 复核。用下面证据目录中的 freq_port.py 直接测一轮原接法（已离线校验，现场使用过），paired_port.py 做对比。再按下面第 3 条撤销隔离，启动正式 RTK；对照后无可靠航向就先用研究 A 的本地模式（./run a），保持 Hold。运动目标必须由用户另行发起。未动 current 或比赛配置。

**12 月 17 日 07:07 UTC，新授权，正在排查双天线。** 车交给研究，用户只允许静态对调 UM982 上左右两线。原线左→ANT1、右→ANT2，未动天线。用户确认需要整车断电。已 Hold、确认停稳、停正式 RTK，临时用户服务条件 `~/.config/systemd/user/slicer-field-rtk.service.d/91-slicer-rtk-crosscheck-1217.conf` 阻止它自动使用反向天线。其余正式服务及 current 不改。重启 Hold 可能丢失，先只读核对实车状态、重新 Hold。禁止对调状态发车或使用 WGS84。等用户说明实际接法。

1. 证据目录 `~/workspace/data/slicer-autonomy-20261214/stable/field17/rtk-handoff`。原接法重启后 link-20261217T070419Z，18 个完整批次 810 对，775 对 ANT2 弱，差值中位数 +6 dB，定向 0/182。配置查询有 OK，无清晰配置明细。
2. 对调后确认正式 RTK 已停、无任务且 Hold、设备 by-id 和独占，加载 current/install/setup.bash 后在上面目录执行 `python3 -B -u static_port.py cross-日期.txt` 和 `python3 -B paired_port.py cross-日期.txt`。探针只读诊断、临时请求并撤销输出，无差分注入。以同星同信号载噪比和增益为主，勿比较中断差分后的 Fixed 比例。负差说明偏弱跟着原右侧链路走，正差需考虑端口本身。之后断电恢复原接法，再测一组。
3. 用户确认已恢复左 ANT1 右 ANT2 后才撤销上面那份临时 .conf，daemon-reload、启动正式 RTK、核对状态。随后按本轮授权继续研究 A 到 Hold。地理参考无效先用本地图。未经新发车指令不解除 Hold、不发目标。以下为之前的记录。

**12 月 17 日 06:33 UTC 已还车，队友操作。** A 本地与 A --rtk 两场均已封包，恢复正式 394c859。红 6 未下发，之前的发车授权已结束。只旁路排查 RTK，不占串口、不启停服务、不在队友操作时开录包。重启后重新核对，后续接车或运动须现场另行通知。

**06:46 UTC 已完成单次 RTK 检查并恢复。** 现场仅同意单独短停 RTK 一次，授权已用完。原始串口实测 ANT2 有信号，374 次同星同信号配对有 369 次弱于 ANT1，差值中位数 8 dB，115 帧均无定向。不能判定天线本体损坏。设备未换，不再主动停服务。资料在 `~/workspace/data/slicer-autonomy-20261214/stable/field17/rtk-handoff`，先看 antennas.png 和 paired-quality.txt。后续若现场换件，先只读复核定向状态和间距，任何运动需另外授权。

RTK 场次 `~/workspace/data/field-1217/20261217T062157.825817Z`，见 restored.json 和 heading-review-15.json。可用主固定解 4480/6427，定向 0/6425，参考版本始终 0。正式服务恢复后现象相同。缺少首次有效基线还会阻断现有单天线轨迹配准。实测间距仅作旁路对照，不据此发地理目标。详见[研究日志](research/mature_navigation/RESEARCH_LOG.md)。

**12 月 17 日场地优先。** 比赛用队友 Scheme1 AMCL。体验版 [A 操作](audit/stable/field/README.md) 在 ~/workspace/field-1217，eb7858d 加单独小屏急停补丁，已封存。请勿从此路径试改。现场交车前保持只读，不录包、不停服务。收到切 A 授权后只切到 Hold，目标与运动由操作者发起。还车用 ./run restore，不代启比赛任务。重启须重新确认状态和授权。
- 交付时 11311 和 current 均为 394c859，底盘、RTK、定位、导航运行。没有检测到手柄接收器，节点存在不能证明能接管。小屏软件急停已隔离验证。无真实切换或实车运动。数据在 ~/workspace/data/field-1217，每场独立 UTC 目录。
- [B](audit/stable/field-b/README.md) 已封存，~/workspace/field-1217-b，B-47435d20e0a0，A 的执行与保护加已有 explore_lite / NavFn 观察点选择。两版互斥，换版先用原目录 ./run restore，未实车切换。只在明确交车后按指定版本到 Hold。先测 A 启停与遮挡，B 选图内看不到的空地或保留来路的回程。旧日志的 A 和 B 分别指 12 月 13 日两段历史录包，与这次体验版 A、B 无关。

- 赛后按[取证说明](audit/stable/FIELD_REVIEW.md)离线生成每个公开目标的地图、轨迹、指令和反馈，未封口段在副本上修复。假底盘跨分段、急停及中断场景均已验证。
- 快速操作卡在 ~/workspace/data/field-1217/README.md，现场资料不进 Git。A 原始激光与 IMU 旧包只读回放正常起图，有时延峰值。另在 1280×720 虚拟桌面实际拖动成功。先确认右上红键、定位、地图与独立停机手段，再由现场操作者发点。若测 RTK，研究会话使用 R/stable/field17/field-rtk-read.sh，旧检查指向 11311。

- 驶入后封路的假底盘实验另存 R/stable/field17/b/gate。g1A 与 g1B 都掉头离开，A 超时、B 到达。第二轮两版都卡在外侧转角，TEB 反复给出执行层不接受的负向指令。场地 A/B 未动，局部试验仅在离线挂载。

## 本轮进度

- 稳定线在主仓库 build/worktrees/stable-1214，research/stable-navigation-1214，独立安装 333c978 已保存。正式速度上限 0.55 m/s，候选 TEB 巡航 0.45 m/s，0.55 压力模拟有接触反例。无真实验收。详见[稳定线记录](audit/stable/README.md)末尾。
- 隔离接口回归 pack333 首次往返转后确认超时，独立复跑通过，保留失败。两版同场 round333、press333、pressR333 已完成。候选 4 次出板均未接触，最小余量约 3.8 cm，未证明总体更快。tour333 两版各 9 段完成，总耗时 152.39 → 146.34 s。私有主节点演练 394 → 333 → 394 通过，实车未切换。reserve333 两版独立 4/4，候选少用 4.28 s，平均到点误差增 2.9 cm。teb333b 两版都通过，保留首轮超时。
- gap333 失观闭环已完成。初转中断后只去掉全局 EKF 的 MCU 角速度会误报到达，模拟位置差 4.205 m，未改候选为 5.86 cm。[对照](audit/stable/gap-333.json)。[yaw333 与 both333](audit/stable/localization/README.md) 三段历史回放和三个双断流反例已存。失去全部速度观测后全局漂移 1.55 至 2.98 m，恢复后不能假定旧 map 仍准。
- [户外](audit/stable/outdoor/README.md)仅做旁路。上次 68 m 偏差起因未明，本轮开阔处主天线无固定解。地图和航向需独立比对。六个红字点、角点与诊断在 ~/workspace/data/slicer-outdoor-20261215，坐标不进 Git。[三包离线回放](audit/stable/localization/README.md)否定单独的 5 倍门限及其降低航向过程噪声方案，初值反向时正确输入曾遭拒 36 秒。
- [上游独立研究](audit/nav2-incoming/README.md)在 ARM64 Rolling 5845a96 复现入边缓存问题。35 项相关回归通过，完整矩形搜索仍有离散和内部占用反例。仅本地草稿。下一步区分上游独立问题和实际车端收益。
- 更早的按时序恢复记录可用 git show 6bfcc84:RESEARCH_STATE.md 查阅。车端和研究数据分开保留。

## 恢复方法与历史基线

- 本地独立仓库 `~/workspace/slicer-navigation-next/build/worktrees/autonomy-20261214`，分支 `research/indoor-evidence-1214`，无远端。现场 89dc7cd 及其记录在 `reference/indoor-1213`，上一轮离线 bd75b45 在 `reference/offline-1213`。同名本地分支也保留在主仓库中供 VS Code 查看。仅快进此分支，保留队友工作区及旧研究分支。
- 研究目录 R 为 `~/workspace/data/slicer-autonomy-20261214`。先看 R/README.md、R/summary/tasks.json 和[研究日志末尾](research/mature_navigation/RESEARCH_LOG.md)。两段录于 12 月 13 日，第二段在旧的 1211 父目录。原包与分块齐备，不重提取。R/lab_env.sh 供离线读包。只在独立设备和网络命名空间中运行闭环，示例见 R/logs/isolated-bench-example.txt。
- 换电时在 R 创建 STOP，等研究进程退出、文件落盘、Git 保存后再通知。恢复供电完成只读核对后仅解除 R 的暂停，保留其它目录的 STOP。按 30 秒块或已完成的 stats.json 接续。
- 实车 A 0/3。A1 目标处障碍，A2 观测积压，A3 串口写超时、停车无法确认。B 2/5，B3 转角受阻，B4、B5 已在 8 cm 内停稳但回报失败。实车成绩不因回放改写。
- 仅离线保留 fedcb44 停车结算、46b82b4 观测中断后停稳重试一次、e4c541f 区分路径末点与用户目标。B3 不能靠开启倒车、缩短预瞄或忽略遮挡解决。原始近点直补有反例。
- A2 复例见 [离线审计](audit/README.md)。R/trace 下的离线消融和 R/loops/consistency0 的 26 场均完成。逐点候选改善同图验路，两组闭环均 7/13 抵达，未部署。下次从转角拒绝和可执行运动继续，避免重跑这组。R/trace/recheck_cases.py 为重命名后的回放入口。
- 两线恢复先 source R/resume_stable.sh。辅助工具示例 R/stable/logs/offline-tools.json。换电只解除本目录的 STOP。两线不改 current，禁止对外发布或发车。
