# Slicer 自主导航研究恢复入口

- 工作目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`，当前是本地假底盘分支 `research/offline-route-feedback`。室内基线保留在 `research/observed-motion-recovery` 的 `a2ed8fb`，该实验分支只使用 `./run fake`。先看 `git status --short --branch`、`git log -6 --oneline`、[研究日志](research/mature_navigation/RESEARCH_LOG.md) 和 [复现说明](audit/README.md)。
- 已恢复离线研究。未获新的现场授权，禁止接管、启动实车服务、切换 current、发运动命令、推送或合并。实车测试一次一授权，重启不会恢复运动。先只读检查 boot ID、current 解析路径、服务、节点、目标、Hold 与速度。最近一次只读检查为 2026-12-13 13:29 UTC，boot 8fc0014b-41b7-49ab-8223-22fd869bb446，current 394c859。正式导航已随重启上线，无活动目标，底盘已确认停稳，零速源，Hold 为 false，未见研究实车会话。该快照随时会变。
- 按现有硬件做导航。车尾执行机构、雷达位置、FAST-LIO、ROS1 接口、控制权与制动保护保留。先比较真实任务表现和误停、漏检、绕行风险，再选用成熟能力。研究线允许失败和撤销候选。

## 2026-12-13 14:06 UTC 从拒转恢复的局部候选

- 4dafc2b 在本地假底盘分支。仅在位置任务因拒转且无进展、确认停稳后第一次重试时评估。原转向仍因未知被拒、当前观测完全覆盖前方一个前视距离的整车宽度，才让 Smac 试选观察位置。仍经 RPP、Guard、Mux，任务保留原目标。没有加速度指令或修改地图。
- 假底盘旧版两个卡点都未起步，新版均到达，行驶 2.06 m，终差 6.72 和 6.87 cm。前方 25、26 cm 有板均不动。旧六任务 1/3/6 的 357 次静止拒绝中，339 条三图当时已到，原生规划与控制首步均同向并通过当前 Guard。不能据此推断实际整程通过，也不能认定需要前移。P/online/lab/turnView1.sha256 验证 85 项。
- 人工接管动作会在测得停稳前交权。保留旧测试失败和录包，分开核验后复测。下一项在 P/online/lab/atrest 做 obs1 中断及遮挡、突发挡板，随后查指定终向已到位却报错。勿恢复实车运动。

## 2026-12-13 13:51 UTC 前沿、观测中断与两次拒转的复现

- 固定 81a5d6b，6.45 m 空场与绕板都在一次公开动作中交接并停稳。12 cm 缝场景绕行到达，折钩形墙中途拒转。前扇区缺失约 8.5 s 后恢复为空能继续，持续失观与出现挡板均停稳失败。失观头一秒存在 4 至 5 次短促再起动。P/online/lab/{probe81,frozen81}.sha256 已验证。
- 更正基础组计分。非零起点三个模拟场景按射线实际墙面离线计分，净距下界各为 2.52、2.17、0.496 m。原分数把外墙平移了起始位置，作废。score81.json 复核，其他五项不变。未改输入。25 ms 对照在四个扫描相位的左右转中，完整轨迹与原先相同，6/8 到达，故不保留。
- 从两个模拟卡点重新开始，全链路直达均不动，报 7。无中间件的原生闭环改成先向当前可见方向申请一次 Smac，再交接原目标，两个都到达。P/online/lab/via.py 正在完整私有假底盘实验，仍未入库。继续核对 resetR、resetL、wallR、wallL，别漏了挡板和丢观测反例。


## 保存与续跑

- 资料根目录 `/home/ugv/workspace/data`。E 为其下 `slicer-autonomy-20261212`，本轮 P 为 `$E/after-indoor-1212`。换电通知后建立 `$E/STOP`（P/STOP 链接到它），等当前离线作业退出、核实有效输出、本地提交并同步磁盘。收到继续后确认状态，归档旧 STOP。大回放以 state.bin 和 grids.bin 为准，仿真看 stats.json 或 result.json，成批 fake 看 checked 和封口的 bag。保留故障中断现场，不把 .active 当成功。
- 只在断网、隔离 PID、无设备的 bwrap 里运行 Nav2 或假底盘，外层只允许写 P，使用独立回环 ROS master。P/site/current 仅绑定早期 2004963 消息依赖，与实车独立。原始研究基线 39fe8d3、旧资料 `slicer-indoor-first-20261211/review-39fe8d3.KbnGKiiH`、六任务 recovery/session.bag 及隔离副本和补丁原样保留。
- 本次室内实车固定候选为 `build/worktrees/indoor-1212` 的 c777929。封存资料 `slicer-indoor-20261212/README.md`，field.Rm8HJdAp/navigation.bag 有 490205 条，7 个公开任务，4 到达，7 个都确认停稳。三个校验清单均通过。6aa2917 记录封存，随后改动未经实车验证。

## 本轮已完成

- P/inputs 保存七任务提取结果。第 5、7 次靠近 8 cm 边界，3579d14 为位置目标留出停车余量。第 2 次私有输入过期，e538960 先归零并最多等到数据年龄 1 秒，具体延迟源尚未定。第 4 次所选位置受阻，74e2428 对明确允许 20 cm 的 RViz 目标只试一次代价较低的已观测附近点。796bf54 单独将规划接单时间设为 200 ms。均未部署。
- 保留静态点云与动态挡板的反例。分层清障、原始云 20–30 cm 补点、备用运动、探索交接、无条件收紧终向均未接入现场。此前换电断点为 15cca72、7672ceb。
