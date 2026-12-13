# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，当前是本地假底盘分支 `research/offline-route-feedback`。室内基线保留在 `research/observed-motion-recovery` 的 `a2ed8fb`，该实验分支只使用 `./run fake`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 11:13 UTC，boot 2e272d13-d55d-44af-887e-024917e8736b，current 394c859。底盘停稳，无活动目标，Hold 为 false，当时未见导航状态发布者和研究会话。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 13:17 UTC 固定假底盘组合 81a5d6b，未部署

- 当前本地分支接通已有定位、两张滚动观测、累计图、原生 Smac/RPP、按目标方向选前沿、原生 GoalUpdater、同一任务停稳后有限重试。b023cbd 接通重选，81a5d6b 只保留当前车体边界的短时实测空闲。现场版本与正式 current 均未动。实验复现见 P/online/lab/RESUME.md。
- 已通过 P/fake/lab-stock-81a5d6b 基本运动与中断。P/online/lab/links.sha256 已核对。继续验证同一版本的左右目标、指定朝向、通道、远目标和动态封路，运行名 route-场景-lab81。若换电途中中断，保留原目录，查 checked、结果和封口再另起标签补缺项。

## 2026-12-13 13:05 UTC 车身历史的收益及静止反例

- P/online/border/RESUME.md 及 paired.sha256 已封存。放弃仅凭车身位置历史生成通行依据。保留只借用边界实测空闲的 edge 候选作大场景对照。未给实车开服务。
- a84b6fc 两份原生 BT 分离位置和姿态。P/fake/lab-bt-a84b6fc 原有假底盘 6 项和实测停稳检查通过。继续把临时观察点、停稳后重选及图外目标放入隔离入口。

## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
