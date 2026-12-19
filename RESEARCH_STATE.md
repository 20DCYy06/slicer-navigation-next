# Slicer 导航研究恢复入口

**12 月 19 日 05:27 UTC，已暂停收车。** 所有实车实验已结束，禁止自动恢复运动。回实验室只做离线工作。`~/workspace/navigation-preservation-1219/RESEARCH_STATE.md` 提供续查命令，228 份现场及静态包已有 184 份完成 SHA256 和块解压校验，Windows 目标待确认。

**12 月 19 日 05:21 UTC，实车永久收场。** B38 已停稳 Hold，队友 `394c859` 的 base/rtk/localization 恢复，Hold、zero 复核，禁止恢复实车任务。`data/field-1219/READ_FIRST.md` 和 `battery2/{seal-check.txt,closed-course.md,actual}`，两块电池 226 个现场分段均有索引，43 个已结束导航任务。下一步仅离线盘点与迁移准备，Windows 介质和空间确认前不迁移。

**12 月 19 日 05:12 UTC，B2 红 3 驻车取证，仍在场。** `data/field-1219`，会话 `20261219T044244.339824Z`，恢复入口查会话真实状态，勿自动发车。B31–34 连续补完左外沿及后方横巷，B35 使用出发前的红 3 坐标，内部换路后 131.8 秒到达并 Hold。运行库、原始轨迹、时钟、天线照片和配置见 `battery2/`。之后只做最后一次现场收车和面向 Windows/WSL 的可校验迁移准备。

**12 月 19 日 04:52 UTC，最后一次场地取证，未封包。** 续接先核实车况与操作者，严禁自动发车。`data/field-1219/runs/20261219T044244.339824Z` 独立 B，位置与航向不融合 GNSS。核对本目录和 `battery2/README.md`。开机后第二块电池原位标刻，B23、24 到达，B25 轨迹膨胀重试后仍无进展，主动取消已 Hold。Windows 迁移须先盘点校验和核实目标介质，本地原件禁止删除。

**12 月 19 日 04:35 UTC，第二块电池入口测量。** 重启后 394c859 无任务停稳，已请求 Hold。复查与覆盖图在 `~/workspace/data/field-1219/battery2/`。`~/workspace/field-1219-b2` 仅补录定向原文，准备使用，未发目标。上电重新确认服务、控制权和位置，不恢复旧运动。

**12 月 19 日 04:23 UTC，换电池。** 入口 B22 结束后已交还 `394c859`，恢复原 master、base、rtk、localization，随后确认空闲，再请求 Hold，回读 hold=true、source=zero，未启动导航。`~/workspace/data/field-1219/` 七个会话，149 段，27 次公开目标。上电先读当前 boot、服务、控制权、反馈、剩余场地时间与车辆实际位置，不自动续发或复用旧地图。若还有现场时间，优先实物独立落点或可控路线变化。详见 READ_FIRST.md、records/client-actions.csv 与 runs/*/notes.md。

**12 月 19 日 04:08 UTC，右侧现场。** A 组已逐次交还，当前为独立 B 会话 20261219T040723.176581Z，当时保持 Hold，未发 B17。重启后先核实电源、现场、控制权、实际会话和 ~/workspace/field-1219-b/run status。不得自动发车。上一轮 A 右沿故障及冷启动对照目录 20261219T035350.531953Z 和 20261219T040417.429920Z，原包保存在 ~/workspace/data/field-1219/runs/。

**12 月 19 日 03:57 UTC，赛后实车。** 现场已切到独立 A 会话 20261219T035350.531953Z，入口 ~/workspace/field-1219-a/run。与 B 冷启动红 6 近似配对完成，右侧两横巷已获分组授权，当时第一单执行中。任何中断后都先核实会话、底盘和现场，禁止自动重发。原始分段在 ~/workspace/data/field-1219/runs/。快速索引 records/client-actions.csv，不代替原包核验或主观现场记录。

**12 月 19 日 03:46 UTC，赛后实车。** 入口 B 会话 20261219T031513.658796Z 的 54 段已封口，交还成功。原地空白图 B 会话 20261219T034224.926618Z 完成 B15，已停稳并 Hold。数据在 ~/workspace/data/field-1219/runs/，地标参照仅离线选点。每次先核实 /run/user/1000/slicer-trial-1217 实际指向及对应 ~/workspace/field-1219-b/run status。重启不得续发目标，实车每组现场明确开始。阶段性结果见各次 notes.md 和研究日志。

**12 月 19 日 03:28 UTC，现场 B。** 首次转场会话已交还，16 分段已封口。入口从空白图重启 B，目录 ~/workspace/data/field-1219/runs/20261219T031513.658796Z。按需核对 ~/workspace/field-1219-b/run status 与实际 boot。新上电不恢复运动。现场每组仍需单独明确开始。记录和原始数据见该目录 notes.md、watch.log、B*.log、field_*.bag。还车用本轮所属目录 ./run restore，核实三项原服务、控制源和封口。

- B01 至 B05 接口成功，B03 右后方目标曾先往左转。B04 单目标经左入口，操作者确认无碰撞。B05 红 2 操作者确认进圈。B06 红 5 中途控制输出过期，停在 (18.57,-1.13) 到 120 s 超时，现场确认无接触，证据 teb-P5.txt。B07 原地改发红 3，14.2 s 报成功。均未往在线地图注入先验。经授权用 AMCL 图与初段障碍配准，仅离线选取终点。ref-12.npz、goal-reference.txt。
- 12/12 旧仿真中间 grids.bin 逐一转为 LZ4，移除原展开放置的文件前均已解压逐字节核对。按需恢复方法见 data/field-1219/records/restore-grids.md。未删实车原包。双天线基线报毫米级异常，航向不用。

**12 月 19 日 03:11 UTC，赛后场地研究。** 已获空闲停稳后的研究切换及采集授权。每轮运动仍须现场明确开始，断电后不自动恢复、发点或解除 Hold。03:06:47 在独立 12177 启动低速 B，至 03:11 尚无任务。Hold 下地图坐标已大幅变化，标为转场待确认，不计为导航。等现场放稳，新的空白图、独立停车手段和现场确认后再做 2 m 低速试验。

- 恢复先核对当前 boot、/run/user/1000/slicer-trial-1217 的实际指向、run.json 和服务，勿按历史直接重启。首段 ~/workspace/data/field-1219/runs/20261219T030647.709888Z。切换前 394c859 的 master、base、rtk、localization 在用，navigation 和 vision 关闭，原 Hold 关。交还在本轮所属 ~/workspace/field-1219-b 目录用 ./run restore，检查 restored.json、录包封口和控制源。未改 current。
- A/B 低速副本在 ~/workspace/field-1219-a 和 field-1219-b，按 audit/stable/field19/stage.py 从 1217 对应封存目录生成。现场资料在 ~/workspace/data/field-1219/reference，独立评估用。GNSS 仅采集。没有给新车端地图注入任何 AMCL 或目标点数据。

**12 月 17 日 15:39 UTC，仍为队友用车。** A 首次 WGS84 直行配准已单独封装为 `research/field-fit-1217` 的 `6b303742765f576ffc8c9bc3c39ca39115818272`，仅备放在 releases，无切换。包与 699 个安装文件逐一核对，9 个 Python 或 launch 覆盖，其余与 eb7858d 原生构建一致。review17 下 release-6b30374…sha256 的 SHA-256 为 `6b8d600c3ed9e77e76bdff81e65c8e2575768b69d1838711f8961bd22bbc6244`。B 的 FIELD-B.sha256 指纹为 `afe0e1b8b1cc13eddd0f4ecd560d28422fa02670dff50b70ea834931c02fc178`。

- A 仅户外导航角色、首次尚无配准的经纬度目标会申请前行，需已有可配对的 RTK、停稳、控制权、前方已观测。按实测 4 m 基线，0.20 m/s 上限，4.25 m 行程上限。冷启动模拟 synthetic.EA39 由该发布目录加载，4.03 m 转交、6 m 目标停在 5.963 m，重复目标未再次直行。synthetic.aL3K 在相同安装树验证了挡板、取消、丢 RTK、新障碍和 Hold，因之前的有效位移，重发后只需 2.933 m。旧 A 首单起步快照可通过，余 7 个前方均有阻挡且已配准。尚无真实主动配准经验，勿因测试成功放开现场许可。
- 研究工具在 audit/stable/field17。B 全部 18 段低优先级抽数，A 只到第八单有效结果为止。下一步核查 TEB 长局部轨迹和过期速度、B 固定输入决策、A 地理误差分解。仅离线。

**12 月 17 日 15:27:01 UTC 已还车。** 15 分钟窗口结束。B 独立会话 ~/workspace/data/field-1217/20261217T151312.638886Z 已退出，closed-B.json 记录 18 包共 3425772423 字节，未封口 0。current 和 pin 始终为 394c859，交还后复核 master、base、rtk、localization、navigation 均 active，正式控制源 zero，Hold 恢复到原状态关。不得再接管、切 current、启实车或发车，除非用户重新明确交车。重启后先核实状态。手柄未检出。

- 实车 B 公开 Action 11 次，成功 3，规划失败 2，替换 5，交车取消未立即确认停稳 1。现场确认最后搬车。window-B.json 将运动评价保守截在 15:26:03 UTC 之前。第一次 restore 正确拒绝，之后 Hold 下重新实测停稳才交还。15:19:58–15:20:02 旁听到 7 条非零 TEB 速度年龄 686–773 ms、0 条导航转发、局部计划 288–301 个姿态。禁止用放宽时效或关闭保护解决。B 目标均为本地位置，是否选择了观察点以录包为准。

- 恢复入口 ~/workspace/data/slicer-autonomy-20261214/stable/field17/review17。首次 WGS84 配准冷启动假底盘 synthetic.y7l7 在 4.047 m 转交原目标，重复目标没有二次直行。A 尚未作为 current 切换。仅低负荷离线，B 优先取事件，随后恢复 A 截止窗口切片和对照。

**12 月 17 日 14:57 UTC，队友仍在用车。** 刚重启，current 和服务 pin 仍为 394c859。只离线，等明确交车通知才可停共享服务和切换，重启不恢复运动。

- A 场测封存版不改。独立分支 research/field-fit-1217 在主仓 build/worktrees/field-fit-1217。7420e10 移植单天线 A 和上电 Hold。a4edad6 为首次经纬度目标直行配准候选，尚未发布，保留移走挡板后 4 m 细图射线留缝的反例。普通 map 目标不主动配准。
- B 已核验原独立入口 ~/workspace/field-1217-b，要求正式 pin 为 394c859。先准备 A，不自动切换。B 的赛场起步、保护和观测点选择需继续固定记录检查。
- 离线审查目录 R/stable/field17/review17，R 为 ~/workspace/data/slicer-autonomy-20261214。仅分析下面截止点以前的记录。audit/stable/field17/slices.py 按分段恢复，thin/STOP 暂停，完成的 .bag 原子改名。停电前已完成 23 段。现场坐标和录包不入库。

**12 月 17 日 08:43:38 UTC 已结束 A 场测、封包并交还。** 研究 A、小屏及录包已停，原版 394c859 的 base、rtk、localization、navigation 已全部恢复。交接时两次确认停稳，原 Hold 已恢复，控制源 zero，未启动比赛任务。current 未改。本轮运动授权已用完。启动其他研究服务、接车和运动均须另有现场通知。恢复供电或会话后只核实状态，勿恢复动作。

- 场次 ~/workspace/data/field-1217/20261217T075947.239857Z，版本 eb7858d-fit4-a5bdb8b85e。58 段已封口，约 9.92 GiB。先看 restored.json、closed-17.json、A-first-eight.png、target-comparison.csv。summary-17.sha256 校验摘要文件，未计算整车所有原始分段散列。
- **操作员明确截断到红 1/B 第 8 次终态，UTC 08:28:58.318（1797496138.31822 s，在 field_38.bag 内）。** 后续为现场挪车等非导航活动，保留原件，不再读取或纳入统计。勿对本场直接使用遍历整目录的复核脚本。前八趟轨迹和目标核对已完成。
- 第 5 次是唯一委托下发，车上原采点红 6。其余目标由操作员发出。现场输入对比车上原采点，红 6、5、3、1 分别相差 0.607、0.586、0.413、0.572 m。红 3 附近通过地理验收。目标差异与地理参考误差分开处理，现有参考 271265 不复用。
- 见研究日志 08:34 与 08:43 节，离线脚本 audit/stable/outdoor/leg_alignment.py。上趟轨迹更新和主天线有效横向几何仅限离线候选，未部署。不改变队友 AMCL、正式 current 或任何冻结发布。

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
