# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，本地分支 `research/observed-motion-recovery`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 用户已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 08:10 UTC，boot 3434ea32-0423-4262-87b5-6b78213e5f44，current e03043b，正式导航运行，底盘反馈停稳，无活动导航，Hold 为 false。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 08:51 UTC 单任务找路与不采用的减曲率动作

- P/online 下单任务候选只在隔离假底盘加载。一次公开任务绕过墙和小 U 形，封闭房间只跑了先停再选点。P/fake/reset 验证了取消后再发新点。暂不把选点、更新目标和替代速度接入现场。
- P/loops/risk-prior 在突然变近的合成宽板前发生车角接触，拒绝减曲率方案。继续检查历史证据失效的风险和单任务在独立场景的表现。

## 2026-12-13 08:30 UTC 双图的等价提速

- P/gridperf/results-all.json 和 results-initial.json 为同编译选项对照，先跑基线后跑候选。两批共 7581 帧，地图输出和各段保存状态逐字节相同。当前脚本、原版本副本、候选与测量代码在 P/gridperf。假底盘单任务的临时覆盖只在 P/online。

## 2026-12-13 08:25 UTC 在线找路与假底盘分开评价

- P/online/route-base.png、P/loops/route-base/summary.csv 记录六个大场景。P/online/room-results.json 记录墙后、无出口、小 U 形的 ROS 假底盘。只在实验环境研究单任务和执行反馈。P/gridperf 中已跑完 7421＋160 帧等价对照。

## 2026-12-13 07:59 UTC 附近停车的反例及在线探索对照

- 保留 74e2428 的 12 cm 上限。P/panel.csv 和 P/inside/parking-loop 记录了 15 cm 改法在固定图上的收益和在线反例。没有把简化挡板误判为实车。P/online/nominal.py 正在按当前停止参数复用 explore_lite、NavFn、Smac 和 RPP，输出 P/loops/route-base。

## 2026-12-13 07:46 UTC 第 6 次中途制动及恢复

- P/sixth.png 和 P/sixth 保存回放证据，保留即时标障和短时等待。本次继续核对距墙很近的替代点，P/inside/parking-loop 下逐例保存。尚未开始探索改动。

## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
