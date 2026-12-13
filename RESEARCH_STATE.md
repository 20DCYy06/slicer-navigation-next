# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，当前是本地假底盘分支 `research/offline-route-feedback`。室内基线保留在 `research/observed-motion-recovery` 的 `a2ed8fb`，该实验分支只使用 `./run fake`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 13:29 UTC，boot 8fc0014b-41b7-49ab-8223-22fd869bb446，current 394c859。正式导航已随重启上线，无活动目标，底盘已确认停稳，零速源，Hold 为 false，未见研究实车会话。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 14:39 UTC 新挡板前的停车与跟踪对照

- 私有假底盘观测前移途中突然落板。原配置在板出现 1.60 s 后首次静止，后续切弯，车体净距下界 2.47 cm，未到。改用原生行为树 5 Hz 验路、路径失效即停跟和 RPP 随速前视，分别为 0.76 s、10.69 cm、到达并停稳。每种策略一次，时序不同。P/online/lab/path/panel.png，invalid-board.sha256 已核 107 项。
- 同一组合左右重试，板近面 x=0.67 m 时 2/2 到达，x=0.61 m 时 0/2，均停稳，最近下界 5.35 cm。固定 10 条假底盘停后位姿、路径及新生成的后续射线，原生轻量闭环固定前视 0/10，随速前视 4/10，收益集中于较早停稳且板更远的起点。不能依赖控制单独解围。
- 仍为 39e9a25 外挂实验。下一步核对 P/logs/matched-panels37.log 不同扫描相位及 lab-speed-recorded.log 历史首步，再跑常规任务、动态遮挡和中断。候选尚未写入室内配置，未部署。

## 2026-12-13 14:20 UTC 前移受阻与过期来源

- 4dafc2b 私有假底盘。取消、Hold、人工接管、急停和换目标均正确交权。前方在起点缺失则不动，前移中失观 1.8 s 可恢复到达，持续失观或突然出现且不可见的板均停稳。板可见时曾从 9.72 cm 规划净距切入至约 2.59 cm，最终未到达。P/online/lab/obs1.sha256 核对 75 项。
- 39e9a25 仅消除制动扫掠的循环引用。单独禁用循环回收做诊断，检查后暂留地图 80/80 降到 0/80。920 组制动、184 组含大角度单段扫掠判定全同。假底盘两版各 4/4 到达，但控制周期长尾未稳定改善。P/online/lab/cpu-both.sha256 核对 90 项。
- 七次实车复核，18 条 SENSOR_STALE 都是观测图超时，录包端同刻有 17 条最新图龄超过 250 ms，有 8 条连最新注册云都超时。不同于假底盘已到位时的一次 Guard 计算跨图。先保留停车和判定，继续查切弯。P/logs/turn-preview-0.log 正跑原生差速原语对照。


## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
