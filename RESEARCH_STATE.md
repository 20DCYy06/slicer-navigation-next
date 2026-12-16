# 12 月 16 日 · 正式版本对照与长期离线研究

**12 月 13 日现场授权已结束。** 不接管服务、恢复目标、发送运动指令、改正式 current、合并或推送。重启后先只读核对 boot、正式版本和服务、任务、控制权、急停、Hold 与有效停稳。12 月 15 日 21:45 重启 ec61e0e0，现场有线网恢复。current、运行时固定文件均为 394c859，正式服务在线。只读采样显示空任务、输出 zero、底盘在线且已停稳，Hold 和急停均未置位。以上只说明采样瞬间。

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
- 22:22 稳定源码 b94a7a1，安装 33db560，不部署。假车时间积分已修正。step3 同输入三条路线，正式 2/3，绑定候选 3/3。[同图代价与连续任务](audit/stable/README.md)有 105 帧复现和版本索引。单次不能代表总体。trace3 高并发首段超时，保留。无主机操作。
- speedAgain 压力模型 0.55 档出现模拟接触，否决。按 R/stable/bench/slowTwin1 和 slowTwin2 的 finished 接续 0.45 对照，再选整版，验证急弯、终向、感知更新和回滚。Rolling 独立研究下一步用矩形复算入边。
- 12 月 15 日 23:41 现场换电暂停，boot 861741af，current 与运行时 394c859，参数同基线。现场另有人用 mission 操作。恢复后只读核对，未经新授权不切服务、不设参数、不启动录包或发点。优先看 [户外旁路](audit/stable/outdoor/README.md)。数据 ~/workspace/data/slicer-outdoor-20261215。先 ./check，别自动恢复运动。
- slowTwin1 两场与 slowTwin2 late 已结束，slowTwin2 appear 上次断电未完成。等现场结束才接续负载实验。R/STOP 保留到下次核实。
- 23:59 boot 2d21efca，已核对 394c859 和原运行参数，只解除研究 STOP。现场其他人操作。底盘曾离线，地理参考 49895 表面就绪但全局 EKF 与投影差 68.34 m。见 [旁路记录](audit/stable/outdoor/README.md)。先确认新鲜状态，保持只读，不启动测试、录包或更改配置。
- 12 月 16 日 06:15 回到室内，boot 76ca20db。正式服务与 current 394c859 一致，六项参数相同。R/stable/baseline/passive-indoor-76ca-*.log 记录 Motor OFF 时通信正常，后来恢复在线，有 mission 运动，末次 4 s 已停稳。采样不代表今后状态。继续隔离研究，保留现场控制权，没获新授权不启动实车测试。前一启动地理偏离的后续恢复见户外旁路。
- 06:22 旁路 ./check 已把使能、动力状态和底盘就绪分开。复查 Motor ON、mission 有控制权、未确认停稳、室内无固定解。现场在使用，保持旁路，不进行整机压力仿真。
- 06:23 完成 12 月 5 日三包方向对照。只用轮速出现 3 个反向窗口，保留反例。下一次自然移动可对照 ANT1 与 LIO，不能回填上次缺失的户外记录。控制链未变。
- 12 月 16 日 06:42 只读看到 boot 76ca20db，正式 394c859，79 帧底盘反馈停稳、Motor ON、无任务，Hold 和急停未置位。未接管。06:55 已补齐 slowTwin2 和 joinedStop、joinedYaw，复核见 audit/stable/README.md。继续测 TEB 制动、终向与整段空闲包围盒，保留超时与碰板反例。
- 07:03 10dc720 只为全空的制动扫掠省去重复逐姿态判断。219 条闭环输入与 660 条合成输入复算无变化。后续 finish1 比较原参数、原生加减速和末端主动降速。Nav2 5845a96 矩形验证副本在 R/upstream/r1215。
- 07:07 Nav2 仍为 5845a96。原生矩形探针 8 个有障碍样本两种顺序均复现，最小改动消除该症状，4 个空场不变。独立角点漏检仍在。草稿已补充，未外发。
- 12 月 16 日 08:33 已在户外，boot 211e9095。current 和实际配置 394c859，室外只做旁路。主天线为普通差分，定向未解、车体 WGS84 无效。先看[户外记录](audit/stable/outdoor/README.md)和现有 ./check。未接管、未录包。稳定源码 62b1502，仍用 33db560 作隔离绑定对照。bounds2 已跑完的目录保留，场地使用期间不跑高负载仿真。
- 08:38 末端配对六项与中间点四项已整理到 audit/stable/endpoints-1.json 和 via-points.json。独立代码取舍先测新鲜位姿、私有目标、旧速度、指定终向与倒车。现场只做旁路。
- 08:46 再检查现场 08:45 仍为普通差分，双天线无可用解。离线 a69bb58 末端制动按当前接近点等比限速，位姿过期不转发非零，允许当前合法零命令。333c978 继承路径方向且仅改自由终向。隔离空闲调度编译日志 R/stable/logs/stable-333c978.log。断电后看 install/.slicer-candidate-revision，缺失时续建。旧安装 R/stable/installed/33db560/install 与构建前内容相同。旧试验续跑时先只读绑定旧安装再绑定 preview。
- 08:54 333c978 已构建和本地封包，接口 MD5 清单与 current 一致，282 项单测通过。正式安装未动，未启动现场测试。户外 08:52 仍无固定解或定向。R/upstream/r1215/search-first 保存矩形 A* 反例，补丁后仍有相交路径。继续对照原生轮廓和填充检查。
- 08:58 [上游矩形完整搜索](audit/nav2-incoming/README.md)已完成，离线核对主线 4509349 仅变 AMCL。扩展长度 60 格时，去缓存后仍有 4/8 条路径被原生逐点复查判碰，5/8 条与真实格面积相交。仅保留入边独立修复供审核。两份补丁在未改的 Smac 源包上以 git apply --check -p2 通过。
- 09:50 已回室内，boot 7b2baa91，正式运行 394c859，六项配置一致，底盘反馈停稳、无任务、Hold 未置。新开机未恢复任何控制。户外无固定解，未发车。最新复算和合成反例见 [户外核对](audit/stable/outdoor/README.md)。R/stable/localization/geo-*.txt 三包离线提取完成。隔离回归 R/stable/bench/pack333-* 按 finished 续跑，首次 teb 第二程掉头超时，local 替换和取消通过。保留失败。
- 09:59 三包地理定位回放完成。原生航向门限 5 对单次异常有效，对较长异常有负收益反例，不进入候选。见 [EKF 证据](audit/stable/localization/README.md)。333c978 隔离测试七项首轮失败一项，独立记录复跑两版往返均成功。round333 三对已完成，press333 依次运行 late、offset、appear。
