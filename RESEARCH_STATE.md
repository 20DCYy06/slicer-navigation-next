# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 当前检查点

2026-12-12 E/history 25 段完整，B 已保留。六任务车尾历史、原始云遮挡、原生 RPP 首步与近终点原生 Smac 对照已完成。参见 E/mapping/base-edge.json、E/turn、E/terminal/result-*.json 和研究日志。现有插件程序 E/terminal/build/nav2_worker，原生生成的短直行文件 E/terminal/primitives/short-lines.json。下一步做闭环验证、感知审查和陌生环境任务。重启后按 [离线命令](audit/README.md) 继续，未完成临时文件不算成功。

已完成 E/loops/indoor-1（64 趟）与 indoor-2（28 趟）合成闭环。保留原生原语，优先核实感知冲突、目的地语义与自主恢复。小房间实验可用 E/STOP 暂停。每个场景的 stats.json 作为完成标记。

E/paired、E/turn/allowed-{base,edge}.csv 及 E/fake/edge 已完成。原始云直接替换暂否，B 在已放行样本有 126/1667 条代价。接着审查车尾外部证据、不同高度与拒点遮挡，并验证原生 BT 保持路径。

完成路径快照复用、车体占据上界和 indoor-3/4。indoor-5 按 audit/README.md 断点续跑。E/bin/self 为统一车体掩膜的离线候选，E/bin/edge 和 E/bin/self 下 probes.csv 保存相同合成观测对照。

自车掩膜候选 E/bin/self 与 edge 逐帧相同，合成有效。保留独立提交。下一项检查同格多高度、疑似回波遮挡与误清除，不改变正式 current。
