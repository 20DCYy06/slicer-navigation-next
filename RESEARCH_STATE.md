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
- CR 在 stable-1214 工作树，research/stable-navigation-1214。394c859 全量基线和 d66e364 NumPy 候选均已独立编译。R/stable/baseline 存正式参数和逐文件核对依据，R/stable/observed 保存实车提取。R/stable/bench/array1-* 为首轮滑行模型对比。高速度停车余量待复核，禁止从模拟推断提速已通过。
- 上游 ARM64 Rolling 已完成入边复现、独立测试、补丁和[英文草稿与证据](audit/nav2-incoming/README.md)，未发布。R/upstream/work 保存原、修动态库与全部输出。35 项相关回归通过，仍存在格角穿越，保留原安全反例。
- [稳定线对照与复跑](audit/stable/README.md)。array2、repeat、fresh、finite、split 已归档。动态横板存在到达却发生几何接触的反例。候选 583bd5d 已干净构建，turn、reserve 已完成。继续比较观测分层与制动预留，勿把更新频率、上限或模型中毫米级净距单独当作实车改善。只在隔离内试配置。
- 上游 5845a96 在 R/upstream/r1215 完成主线复核，原始与修正结果已归档。ISSUE.md 为本地草稿。
- R/stable/observed 和 fixtures 的缓存已补齐。先读 audit/stable/README.md 末节。稳定线 2b168d5 导航起转改用连续 LIO，保留 583bd5d 隔离安装在 R/stable/installed。续跑 bench/imu-* 后对照转角、板前短促给速与制动余量。当前未决定采纳参数变更。
- 11:04 续点。起转与安装已复核，见 audit/stable/README.md。切勿上车，先处理 bench/full1-candidate-trace 中能重复通过静墙的安全反例。R/stable/native 下已有 24 组扫描输入及原生图层回放。分清 footprint 清除、无有效回波清除与刹停滞后。geo 旧单天线测试应显式覆盖 baseline=0.40。
- 11:28 稳定线到 7c06be0 干净构建。419b251 静墙修正与 7c06be0 扫掠提速保留在候选。R/stable/native 的 5 cm 与 fine 有完整输入输出，勿复跑。bench/fastBox-* 有全局定位失观错误报到，禁止切车。先读 audit/stable/README.md 末段。R/stable/observed/*/ekf.npz 为单独提取的轮速与全局数据。wheelIdeal 的模拟转速没有实车轮胎滑移，不可直接用于实车配置。
- 11:45 稳定线构建 d3d0654，仅 Jetson 离线。R/stable/localization/gaps.json 和 [回放说明](audit/stable/localization/README.md)已有 recorded、recent、within、long 各三段。不要重跑。下一步核实超出最长历史的补发和图跳变，确定处理策略，再回到动态墙前点动及整体时间。正式版本未动。
- 11:51 稳定线 7a7565e 已编译，R/stable/installed/7a7565e 保存完整安装。补发与合成超长延迟已核实，见[投影复核](audit/stable/localization/README.md)。R/stable/bench/rollDown* 是迟一周期且不受益于非零点动制动的压力对照。先核对已完成标志和时序。不改现场。
