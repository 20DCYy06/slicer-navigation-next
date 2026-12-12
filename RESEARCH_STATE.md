# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 19:03 UTC 仅离线

- 本次 boot ID `82d10c0c-4c3e-418d-b5e7-3bf25862e14a`。18:41 UTC 只读复核正式五个服务已启动，current 保持 2004963，当时导航空闲，反馈与目标速度零。未接管。再次换电先 touch "$E/STOP"，核实各进程结束及 Git 和磁盘同步。恢复供电按上方核实后改名保留 STOP。无自动启动或恢复运动。
- 换电前提交 15cca72。已续完 visibility-2。9e150ac 保存仅仿真的原生可行运动对照，visibility-native 完成。E/loops/angle-ready-{near,slice} 和 angle-reproduced、E/mapping/slice7、E/incidents/slice7 完成。详见日志和 [复现命令](audit/README.md)。同名批次按 stats.json 或 state.bin 跳过已完成项。旧 E/flux 补丁只作反例。
- 核实 E/logs/angle-shift-{37,73}.log，继续查贴墙失败、低可信回波借用历史空闲和跨高度误清障。已有 E/bounded/{occluded,withheld}.py。尚无实车验证，严禁 field/restore。
