# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，本地分支 `research/observed-motion-recovery`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 11:13 UTC，boot 2e272d13-d55d-44af-887e-024917e8736b，current 394c859。底盘停稳，无活动目标，Hold 为 false，当时未见导航状态发布者和研究会话。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 12:05 UTC 累计地图、开门和图外目标的假底盘对照

- 恢复看 P/online/scale/RESUME.md 和 online.sha256 共 133 项。假底盘的 wait.py 未进入实车入口。静态三条可通路线均到达，持续封堵停稳，开门后一次在原任务续行。真实任务仍是此前的 4/7。
- 下一步运行 P/online/change/rooms.json 的中途加板场景，检验可绕行、临时与永久封路。P/online/drive/pilot.py 仅隔离模拟，不改控制器。

## 2026-12-13 12:02 UTC 已对齐滚动窗口的历史格，保留独立研究提交

- P/online/geometry/check/paired.sha256 有 78 项。整格移窗候选只保持同一物理格的既有身份。时间、命中、遮挡、位姿校验沿用原设置。仅滚窗会受影响，未上车。六场景均到达，拒绝周期和停顿有得有失。
- P/online/scale/wait.py 在隔离假底盘完成图外目标和开门试验。P/online/drive 下另试非常小的角速度修正。原车实测七次的 MCU 数据存于 P/online/geometry/check/mcu*.csv。

## 2026-12-13 11:46 UTC 图外目标和观测边缘

- 在离线用的 mission.py 保留 NavFn 图外剩余距离估计与前沿评分边界。audit/large_rooms.py 按经过的观测窗口累计，弃用仿真器按目标预分配的平面图。P/online/scale/edge.sha256 保存输入和结果。未接入正式或研究实车入口。
- 六个大场景的 grow-edge 均到达并停稳。正在独立核对整格移窗、临时封堵、原生假底盘的换段和停止。

## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
