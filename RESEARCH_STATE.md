# 室内导航检查点 · 2026-12-13 换电

**准备完毕，未接管实车。** 换电后先复核状态。仅“继续”“已上电”可恢复只读检查，现场明确授权切基础版到 Hold 后才能交接。实际目标由操作者单独确认。不得自动恢复运动、改正式 current、推送或合并。

- 现场候选在 `~/workspace/slicer-navigation-next/build/worktrees/indoor-1213`，本地独立 Git，无远端。分支 `research/indoor-20261213-basic`，代码 `89dc7cd`，后续仅存检查点。旧实车版 `c777929`、长期研究副本 `research/offline-archive-1213` 指向的 `bd75b45` 及上轮实验全部保留。长期研究工作区为同级 autonomy-20261212。勿在该工作区启动实车。
- D 为 `~/workspace/data/slicer-indoor-20261213`，先看 D/OPS.md，D/evidence/{routes,guard}.json 和[研究日志](research/mature_navigation/RESEARCH_LOG.md)。启动目录 `research/mature_navigation/indoor`。用 D/candidate.sha256 和 D/nav2.sha256 核对源码、构建件和关键插件，使用 D 作为 SLICER_INDOOR_LOGS。无需重新跑已结束的假底盘。
- 换电前只读快照 D/precheck/site-before-battery.txt。boot 8fc0014b，current 394c859，正式底盘和定位运行，navigation 与 vision 未运行，无活动目标，反馈停稳，Hold 为 false。重启可能自动拉起服务。重新检查任务、控制权、停稳、设备、界面和他人在用情况，按本次交接前状态恢复。以前的授权已过期。
- 只测低速、已观测空间、原目标位置。先直行和左右弧线，再静态绕障、用户自选布局，最后视表现选直通道。已知仍可拒转、点动和切弯。前方失观后有 4 次短动，附加约 2.5 cm。执行器保留，禁用实验性的主动解困、前沿探索、改终点与原始云支路。暂不测动态封路。
- 上轮数据 E 为 `~/workspace/data/slicer-autonomy-20261212`，P 为 E/after-indoor-1212，B 为 `~/workspace/data/slicer-indoor-20261212`。旧恢复入口可用 `git show bd75b45:RESEARCH_STATE.md` 查看。停止标志用于暂停离线批次。新现场会话结束后先核对录包和每次结果，再根据实车数据决定下轮研究方向。
- **换电前特别核实其他工作。** 15:25 UTC 在独立 ROS 主站 11321 观察到步进电机 Action ACTIVE。没有控制它或结束任何其他会话。关机和后续室内测试前须确认其他操作员已结束使用，尤其收纳和持物状态。见 D/precheck/battery-check.txt。不要用本次检查的旧状态推断下次上电情况。
- 15:26:47 UTC 复查见 D/precheck/battery-latest.txt。11321 已不响应，步进电机启动进程已退出，底盘速度为零、反馈停稳，无导航任务。执行机构退出后的最终位置与是否持物无法从该快照确认，请现场核实。
