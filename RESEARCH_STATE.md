# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 当前检查点 2026-12-12

- E/history 已完成 25 段、7421 帧。E/mapping 的 base、edge、self、shadowcells，E/turn 的首帧与已放行命令，E/paired 的原始云及注册云，E/terminal 的 120 次原生规划和路径延用，E/fake/edge 的假底盘已保存。B 对旧命令有 126/1667 条额外拒绝。未放宽 Guard。
- E/loops 的 indoor-1 至 5、counter-1/2、frontier-1 至 3、survey-1/2 已完成。详见日志和 [离线复现命令](audit/README.md)。按场景 stats.json 和各段 state.bin 识别已完成项，未完成的临时输出不算成功。重复同一批命令会跳过已完成场景，不要混用不同条件的批次名。
- 正在对照 20 m 有限回波截断 E/loops/far-1。下一步核查贴边与转角失败、原生路径保持与姿态语义、假底盘和误清障反例。没有上车版本。
- 计划停机用 `touch /home/ugv/workspace/data/slicer-autonomy-20261212/STOP` 暂停闭环仿真，其余任务按进程检查和结束。保存提交并 `sync -f .`。重启核实后若有 STOP，将它改名保留再按对应批次续跑。无自动启动项。

- E/fake/retain 与另外两个转向反例，E/turn/rpp-shadowcells.csv，E/loops/far-1 均已完成。下一步核查几何扫掠的保守误差，重点看左后侧跨界格。假底盘的额外测试程序只运行 E/fake/*.py 在隔离环境绑定到 indoor/fake.py，不得运行 field。

- 临时对照 E/flux/constant-turn.patch 与 E/flux/check.csv 已保存。仓库正在改进变速段的几何包络，未完成前不得上车。按 git status 检查未提交变更，不要套用旧补丁覆盖当前文件。

- 完整的变速制动候选已在 E/variable、E/bounded、E/fake/bounded20{,-solo} 核对。后续续跑请用当前提交，E/flux/constant-turn.patch 只作对照。查 E/logs/indoor-bounded.log、counter-bounded.log 和 E/incidents/results.csv。
