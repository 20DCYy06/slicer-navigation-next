# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 18:47 UTC 已复电，仅离线

- 启动 ID `82d10c0c-4c3e-418d-b5e7-3bf25862e14a`。本次启动只读复核正式五个服务随系统启动，current 仍是 2004963，采样时导航状态列表为空，MCU 反馈和目标均零。未要求 Hold 或接管。这个快照不代表以后车况。
- 换电前 15cca72 保留，E/STOP 已归档为 STOP.596ea341-20261212。visibility-2 从第七个方向续跑完成，明细 E/bounded/visibility-2.csv。七次末端拒绝时最近空闲均 1.05 s 前。visibility-projected 仅作可行性对照。
- 当前批次 visibility-native。见 [复现命令](audit/README.md)。按同名批次续跑，保留各场景的 stats.json。历史提取、四版映射、首次路径及 #69、变速扫掠、假底盘、104 复算、large-bounded 已完成，详见研究日志。旧 E/flux 补丁只作对照。
- 待解决遮挡时其它运动价值、被拒观测与旧空闲冲突、跨高度误清障、远端通道与软膨胀。尚未上车。再次换电先 touch "$E/STOP"，停止本轮其余实验，核对提交和文件后同步磁盘。重启复核后改名保留 STOP，禁止自动开车。
