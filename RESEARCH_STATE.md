# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-13 07:36 UTC 规划接单等待和墙后新障碍反例

- 仅在研究树的 ComputePathToPose 上给接单留 200 ms，等于一个全局图更新周期。保留 FollowPath、速度时效和 Guard 设置。P/ack.csv 记录接单与超时。没有现场应答超时的证据。
- P/fake/cycle-far 的墙后两点都由原生 Smac 拒绝，确认停在墙前。P/inside/boundary.json 记录墙边候选的方向偏差及斜板反例。下一项核对第 6 次中途刹停的观测和扫掠。

## 2026-12-13 07:21 UTC RViz 受阻后的单次附近停靠候选

- 07:19 UTC 新 boot 3434ea32-0423-4262-87b5-6b78213e5f44。只读检查时正式 current 为 f84f47e，正式定位与速度仲裁在运行，未发现公开导航和研究会话。反馈有效、速度为零、Hold 为 false、无底盘导航目标，已提醒用户。没有启动实车服务。
- P=$E/after-indoor-1212。隔离运行 ./run fake 时重启，保留 fake/late-exact/fake.Bm5crkGa 的 .bag.active，不算结果。复用前两项 checked，剩余两项在 logs/regional-resume.log。位置目标区域候选只在本地，未部署。接下来独立核对默认 20 ms 应答超时和墙后反例。

## 2026-12-13 06:53 UTC 私有传输短时中断，先停下再等

- 研究版 Nav2 子进程保留 0.5 s 的数据过期门限，首个过期周期发零速，数据年龄超过 1 s 才因内部过期取消。恢复时隔离旧速度。外部定位、扫描、控制权、Guard 和 Mux 保护均未放宽。P/fake/delay-{before,verified}、P/logs/delays.audit 和 P/fake/ownership-early 保存完整假底盘对照。现场未经验证。
- 正在 P/inside 核对第 4 次的附近目标与通道净距。

## 2026-12-13 06:46 UTC 位置到达留停稳余量，限研究版

- 普通 map 位置目标行驶中采用小 1 cm 的停止半径，缩减不超过请求半径的 20%。停稳、初始已在范围内、姿态与地理任务语义保持。仅本地候选，未部署。P/approach.py、P/loops/stop-margin、P/drift.py 和 P/fake/drift-{base,inner}-8 保留对照。
- 下一步先查第 2 次中止。假底盘在没有故障注入时也复现 Nav2 子进程过期，已安排独立传输间歇测试。

## 2026-12-13 06:36 UTC 恢复离线，复现停车后长绕路

- 当前 boot 5441d7e9-c27c-485e-8a6d-cef1c052e5f1。开机后正式 current 为 e6735c5、正式 navigation 在运行，06:26 UTC 只读查询时 Hold、四轮为零、没有任务。保持现场原状，旧 STOP 改名为 STOP.closed-1212。已验证封存区和 c777929 候选的三份校验清单。离线使用旧版 2004963 的消息依赖。
- 本阶段产物在 P=$E/after-indoor-1212。P/extract.py 提取 7 个任务到 inputs，P/seventh.py 和 seventh.json 按规划时刻重建第 7 次的二次派单。先解决位置目标在停车边界重复派单，再独立研究第 2 次输入间歇、第 4 次受阻时的附近停靠。禁止部署和发车。

## 2026-12-12 22:26 UTC 现场已结束，研究暂停

- 用户 22:22 UTC 要求先到这里。E/STOP 已保存。无现场任务。下次用户要求继续后只恢复离线研究，不自动运行 field 或发送目标。先核实当时的服务与真实车况。
- 归档入口 `/home/ugv/workspace/data/slicer-indoor-20261212/README.md`。同目录 field.Rm8HJdAp/navigation.bag 已封口，逐条读取 490205 条与索引一致。goals.csv 有 7 对公开任务及结果，4 次成功，全部确认停车。field.sha256、archive.sha256 和 candidate.sha256 已留存。实车候选固定在 build/worktrees/indoor-1212 的 detached c777929。原基线及正式 current 未改。
- 本次 boot 1fd5e4c5-9de5-48e2-a715-21df101bdb66 的现场入口已通过 ./run restore 正常退出。22:24 UTC 研究会话和任务均空，正式底盘及 Guard 已恢复 Hold，四轮和目标速度零。正式 navigation 于交接之前已停，保留原状态。参见 verified-restore.log。
- 继续时优先对照第 5、7 次在 8 cm 边界触发的微调与绕行。第 4 次通道末段新增占用，普通 RViz 目标的就近安全停车需求仅有冻结图对照，未部署。第 2 次观测时效中止、第 6 次中途制动续行仍需分开研究。结果和证据在归档的 evidence 及 E/indoor-1212。
- E/logs/public-radius.log 中小场景前 15+7 完成。E/loops/revisit 与 E/fake/shutter-* 未入现场，未合入探索、临时等待、备用直行、20–30 cm 补点和更严格容差。

## 先前断点

- 换电断点 15cca72、7672ceb，旧暂停文件已归档。详细复现见 [audit/README.md](audit/README.md)，研究结论见[日志](research/mature_navigation/RESEARCH_LOG.md)。大回放按块的 state.bin 和仿真的 stats.json 跳过完成项，不要混用输入或覆盖旧成果。
- 6da13f6、ca8a6ea、c777929 是目前研究版投影、原生前向跟踪参数与终向传递。E/loops/{arc-straight,heading-turn,heading-reissue} 已完成。备用直行、提前交接仅仿真。E/fake/heading-order 通过，heading-strict 末段仍有 105。保留 E/loops/{yaw-challenge,heading-turn}/ 下 panel_late 反例，拒绝直接加前进速度和一律收紧内层容差。
- 已完成 E/mapping/positive 的 7421 帧、E/turn/allowed-detail-positive.csv、E/static_band/{measure,trace}.log 的五组静态对照和 E/loops/heading-positive。否决把原始近场命中直接写入现有 5 cm 持续保护图。E/bin/positive 为实验副本。
