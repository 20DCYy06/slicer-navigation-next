# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，本地分支 `research/observed-motion-recovery`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 09:10 UTC，boot 7f4d6c66-c47e-4091-898e-f918c531814d，current e03043b，正式导航运行，底盘反馈停稳，无活动导航，Hold 为 false。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 10:16 UTC 复用 Noetic 原生数组传输地图

- 保留 ROS1 numpy_msg，地图语义和时效不变。P/fake/owner-numpy 原有流程通过。P/online/RESUME.md 是假底盘复现入口。近期继续隔离验证到达观察点前换到下一段路径。

## 2026-12-13 10:07 UTC 源头断流时保留活动任务到数据年龄 1 秒

- 隔离假底盘 P/fake/input-owner 的扫描和定位分别中断 0.70 秒都恢复到达，1.40 秒均停车失败。P/fake/input-owner-interrupt 断流中取消、Hold、人工接管、急停均未自行续行。未上车。
- 原有全套假底盘 P/fake/owner-standard 第一个目标失败并停稳，保留现场。P/logs/owner-stamps.log 在 7.924 秒处记录端配对图年龄 205 ms，桥接层 701 ms。下一步测量同步和转发，检查 CPU 竞争，重复原有流程。

## 2026-12-13 09:57 UTC 弯道跟踪、可见性与断流基线

- 原生 RPP 保持 50 cm 预瞄，保留 ae79563 的诊断。P/online/tracking/turn.png 和 P/logs/paired-tracking.log 保存了轨迹和对照。未采用放宽射线遮挡、定时重算或更短预瞄。
- P/fake/input-baseline 模拟扫描和定位各停 0.70 或 1.40 秒，均停稳且任务终止。下一项在隔离环境验证源头短断流停车后续行，继续管住长断流、旧命令与接管。

## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
