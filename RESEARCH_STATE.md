# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 21:57 UTC 室内现场

- boot ID `1fd5e4c5-9de5-48e2-a715-21df101bdb66`。用户 21:55 UTC 明确授权本次切换到 Hold。交接前正式 navigation 已 inactive，正式底盘原本在 Hold。已通过临时用户单元 `slicer-indoor-1212-checkpoint.service` 运行原有 `./run field`，Restart=no。检查时研究底盘在线、Hold、无任务，正式 current 仍为 2004963。发点和确认只由用户操作。不能据记录猜测后续车辆状态，重连后先只读核对会话、任务与反馈，不重复启动。
- 现场目录 `/home/ugv/workspace/data/slicer-indoor-20261212/field.Rm8HJdAp`，封口前为 navigation.bag.active。收尾先确认用户结束试验、底盘停车，再用原入口 ./run restore、核实录包已封口并恢复正式导航，保持 Hold。换电前先安全结束现场、核实停稳、同步记录。重启不得自行恢复任何任务。
- 候选目录 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/indoor-1212/research/mature_navigation/indoor` 是独立 detached c777929。39fe8d3 在 mature-navigation-eval。操作卡和版本清单在 `/home/ugv/workspace/data/slicer-indoor-20261212/OPS.md` 同目录。验证数据在 E/indoor-1212，stock 为原样 ./run fake，sides 为假底盘替换房间与任务、仿照现场参数映射。两侧到达，左侧同帧两次短制动。实车第 1 段前进 0.65 m 已返回成功并恢复 Hold。第 2 段右后方起转成功，后因 stale pose or observed scan 返回 7。22:01 UTC Hold，传感器已恢复。现场优先保留版本和实时证据。后续状态以实时查询为准。
- 只读预检留在 E/indoor-1212/site-initial.txt，34 组同步观测，五个动作状态均无活动目标。正式宽 32 cm，研究 remap 宽 36 cm。本次实时复核见 data/slicer-indoor-20261212/hand-over-215556.txt 及研究日志。
- 离线任务因实车检查点已停，暂停标记归档为 E/STOP.pause-indoor-1212。测试结束后先核对现场结果，再恢复 public-radius 缺项。E/logs/public-radius.log 中小场景前 15+7 完成。E/loops/revisit 与 E/fake/shutter-* 不进入候选，未合入探索、临时等待、备用直行、20–30 cm 补点和更严格容差。
- 换电断点 15cca72、7672ceb，旧暂停文件已归档。详细复现见 [audit/README.md](audit/README.md)，研究结论见[日志](research/mature_navigation/RESEARCH_LOG.md)。大回放按块的 state.bin 和仿真的 stats.json 跳过完成项，不要混用输入或覆盖旧成果。
- 6da13f6、ca8a6ea、c777929 是目前研究版投影、原生前向跟踪参数与终向传递。E/loops/{arc-straight,heading-turn,heading-reissue} 已完成。备用直行、提前交接仅仿真。E/fake/heading-order 通过，heading-strict 末段仍有 105。保留 E/loops/{yaw-challenge,heading-turn}/ 下 panel_late 反例，拒绝直接加前进速度和一律收紧内层容差。
- 已完成 E/mapping/positive 的 7421 帧、E/turn/allowed-detail-positive.csv、E/static_band/{measure,trace}.log 的五组静态对照和 E/loops/heading-positive。否决把原始近场命中直接写入现有 5 cm 持续保护图。E/bin/positive 为实验副本。

## 22:19 UTC 现场追加

- 第 3 次位置目标抵达。第 4 次通道末段新占用与旧路径冲突，固定方向重算 208。第 5 次贴边到达，停稳误差略超过 8 cm。现场仍使用原 c777929。E/indoor-1212/passage 保留冻结图、关键点及原生 Smac 对照。用户补充普通点位希望能在附近安全停车，仅作为离线研究目标。之后继续按公开 Action ID 计数，外层同一任务可有多次私有调度，不改 current。
