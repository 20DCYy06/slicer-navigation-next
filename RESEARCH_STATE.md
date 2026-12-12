# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 18:37 UTC 换电暂停

- 已正常停在 E/STOP，仿真进程已退出。等待用户确认恢复供电，先做上方只读检查。无自动恢复运动，禁止运行 field 或 restore。再次换电时 touch "$E/STOP"，确认研究进程退出，保存提交并同步磁盘。
- 历史提取和四种地图回放、末端绕行、变速扫掠 e228037、假底盘 bounded20、历史 104 碰撞复算 c8b3546、indoor-bounded、counter-bounded、large-bounded、visibility-1 均已保存。详见日志和 [离线命令](audit/README.md)。E/flux 老补丁只作对照。尚未上车。
- 复电核对后将 E/STOP 改名保留。按 audit/README.md 用断网隔离 bwrap，仅在沙箱中将 E/bin/shadowcells 只读覆盖 E/bin/edge，在临时工作目录 /tmp/lab/terminal 复制 E/terminal 下 build/nav2_worker、field.yaml、cases.json，上一级链接 E/{bin,loops,logs,STOP}。保留原日志，续跑以下同名批次，按 E/loops 中 stats.json 跳过已完成 6 项。

```sh
/usr/bin/python3 /home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212/audit/exploration.py visibility-2 native-gentle-valid+phase+visible+wideblind+observe direction60 direction90 direction-90 direction120 direction150 direction-150 direction180 blocked close_front blind_turn >>../logs/visibility-2.log 2>&1
```

- 先核对 90° 人工遮挡下临时观测点能起步却停在终点外 11–13 cm 的原因，再查通道与贴边、A/C 不可信回波和旧空闲证据。不要将仿真当成实车成功。
