# 12 月 15 日 · 正式版本对照与长期离线研究

**12 月 13 日现场授权已结束。** 不接管服务、恢复目标、发送运动指令、改正式 current、合并或推送。重启后先只读核对 boot、正式版本和服务、任务、控制权、急停、Hold 与有效停稳。12 月 15 日 boot 420f62e2，仅 Jetson 上电且不在现场网段。正式 current 与 pin 均为 394c859，ROS Master 自连接失败。没有停稳或 Hold 的实时证据。保留现场配置与服务不动。

- 本地独立仓库 `~/workspace/slicer-navigation-next/build/worktrees/autonomy-20261214`，分支 `research/indoor-evidence-1214`，无远端。现场 89dc7cd 及其记录在 `reference/indoor-1213`，上一轮离线 bd75b45 在 `reference/offline-1213`。同名本地分支也保留在主仓库中供 VS Code 查看。仅快进此分支，保留队友工作区及旧研究分支。
- 研究目录 R 为 `~/workspace/data/slicer-autonomy-20261214`。先看 R/README.md、R/summary/tasks.json 和[研究日志末尾](research/mature_navigation/RESEARCH_LOG.md)。两段录于 12 月 13 日，第二段在旧的 1211 父目录。原包与分块齐备，不重提取。R/lab_env.sh 供离线读包。只在独立设备和网络命名空间中运行闭环，示例见 R/logs/isolated-bench-example.txt。
- 换电时在 R 创建 STOP，等研究进程退出、文件落盘、Git 保存后再通知。恢复供电完成只读核对后仅解除 R 的暂停，保留其它目录的 STOP。按 30 秒块或已完成的 stats.json 接续。
- 实车 A 0/3。A1 目标处障碍，A2 观测积压，A3 串口写超时、停车无法确认。B 2/5，B3 转角受阻，B4、B5 已在 8 cm 内停稳但回报失败。实车成绩不因回放改写。
- 仅离线保留 fedcb44 停车结算、46b82b4 观测中断后停稳重试一次、e4c541f 区分路径末点与用户目标。B3 不能靠开启倒车、缩短预瞄或忽略遮挡解决。原始近点直补有反例。
- 只读快照 R/stable/baseline/passive-0914.log。每次提交后用 bash "$R/show_local.sh" 快进主仓库本地同名分支供 VS Code 查看，不推远端。
- A2 复例见 [离线审计](audit/README.md)。R/trace 下的离线消融和 R/loops/consistency0 的 26 场均完成。逐点候选改善同图验路，两组闭环均 7/13 抵达，未部署。下次从转角拒绝和可执行运动继续，避免重跑这组。R/trace/recheck_cases.py 为重命名后的回放入口。
- 两线恢复先 source R/resume_stable.sh。辅助工具示例 R/stable/logs/offline-tools.json。换电只解除本目录的 STOP。两线不改 current，禁止对外发布或发车。
- 稳定线使用主仓库独立工作树 build/worktrees/stable-1214，分支 research/stable-navigation-1214。正式 Noetic 394c859 与 R/stable/baseline 为对照。代码和原始数据分离。R/stable/installed 下按版本保留安装。详见[稳定线审计](audit/stable/README.md)末尾、[真实扫描](audit/stable/native/README.md)及[延迟回放](audit/stable/localization/README.md)。
- 上游 5845a96 在 R/upstream/r1215 完成 ARM64 Rolling 入边复现。独立测试、补丁和[英文草稿](audit/nav2-incoming/README.md)只供本地审查。35 项相关回归通过，仍有格角穿越等反例，不集成于正式线。
- 12:43 稳定研究分支源码 2ddafaf，安装仍为 33db560，均不适合部署。实验用隔离只读绑定，参数需另查审计。R/stable/bench 下 trip 为同会话多目标对照。首批已封存。下一批 look1、yaw1、same1 分别绑 sequence、bearing.patch、原样，另有 speedAgain 与 speedAgain2。检查 finished 与各 leg 的 score.json。后续复核位置目标末段、速度、接口与独立场景。

**12 月 15 日 12:47 关机暂停**。R/STOP 已建。下次上电预计恢复平时网络和供电，仍需只读核实，绝不自动恢复运动。look1 和 yaw1 已归档。same1-candidate-lap 未完整结束，保留现场，下一轮用新标签重做完整会话。speedAgain 与 speedAgain2 未开始。先核对同条件重复与终向泛化，再看延迟和速度。稳定源码 2ddafaf，安装 33db560，未部署。
