# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 21:40 UTC 仅离线

- 本次 boot ID `1fd5e4c5-9de5-48e2-a715-21df101bdb66`。12 月 12 日 21:22 UTC 复核正式五项服务运行，current 保持 2004963，任务为空，MCU 反馈与目标速度均零。未接管。换电先 `touch "$E/STOP"`、核实进程结束、保存提交和同步。下次供电先只读复核再改名保留 STOP，严禁切换服务、恢复任务或运动。
- 换电断点 15cca72、7672ceb，旧暂停文件已归档。详细复现见 [audit/README.md](audit/README.md)，研究结论见[日志](research/mature_navigation/RESEARCH_LOG.md)。大回放按块的 state.bin 和仿真的 stats.json 跳过完成项，不要混用输入或覆盖旧成果。
- 6da13f6、ca8a6ea、c777929 是目前研究版投影、原生前向跟踪参数与终向传递。E/loops/{arc-straight,heading-turn,heading-reissue} 已完成。备用直行、提前交接仅仿真。E/fake/heading-order 通过，heading-strict 末段仍有 105。保留 E/loops/{yaw-challenge,heading-turn}/ 下 panel_late 反例，拒绝直接加前进速度和一律收紧内层容差。
- 已完成 E/mapping/positive 的 7421 帧、E/turn/allowed-detail-positive.csv、E/static_band/{measure,trace}.log 的五组静态对照和 E/loops/heading-positive。否决把原始近场命中直接写入现有 5 cm 持续保护图。E/bin/positive 为实验副本。
- E/monitor 本轮已完成。补充点延时保留保护增加静态预警，不部署。E/loops/revisit 有效路径对照完成，复验原生树见 E/fake/shutter-*。E/logs/public-radius.log 采用 .08 真实位置容差和合成观测，按 stats.json 恢复，尚在运行。
