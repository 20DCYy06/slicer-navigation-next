# 2026-12-14 · 室内两场复盘

当前仅做离线研究。切换电池时在 R 下保留 STOP，等研究进程退出再关机。重启后先只读检查任务、控制权、停稳、服务、新 boot 与 current。不得自动交接、发运动、恢复旧目标、改正式 current 或推送。12 月 13 日现场授权已经结束。

- 独立仓库 `~/workspace/slicer-navigation-next/build/worktrees/autonomy-20261214`，分支 `research/indoor-evidence-1214`，无远端。`reference/indoor-1213` 封存了现场代码 89dc7cd 和交接记录，`reference/offline-1213` 封存 bd75b45。原目录都保留。[研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- R 为 `~/workspace/data/slicer-autonomy-20261214`。两段原始记录各自保留，依次是 `~/workspace/data/slicer-indoor-20261213/field.6hGiN0ZP` 和 `~/workspace/data/slicer-indoor-first-20261211/field.OR05bnxL`。后者也录于 12 月 13 日。R/field、R/field2 已有校验、公开目标、逐任务输入和地图。分析入口 R/analyze.py，按 A1–3 和 B1–5 识别。勿重跑完整提取。
- 12 月 14 日首次只读快照 boot 26a2a6cd，正式 current 394c859，正式服务已运行，无任务，非 Hold，反馈停稳。该快照不能代替任何后续现场核对。
- 本轮先研究终止时制动与到达结果的次序，再核对 B3 拒动、路径与感知。分开处理 A1 规划、A2 失鲜和 A3 底盘反馈消失。未确认停稳绝不算成功。
- 停稳结算候选只改报告，未上车。外部证据 R/replay/settle-{base,prior,final}.json、R/logs/timeline.log、R/fake/stop-v1*。后续先查 B3 车头跨格、A1 原生规划和短距回环。R/native/build/nav2_worker、研究版假底盘已编译。所有闭环使用隔离网络和设备。
- R/field{,2}/history 和 paired 已按 30 s 分块。R/native/queries.py、R/causal/real_turn.py、R/native/corner.py 分别复现 A1 和短距规划、静止首步、合成转角。接着查 A1 原始回波、B3 视线和路径偏离、A2 观测失鲜恢复。候选 fedcb44 未部署。
- 关键差异是现场两包 /scan_raw 下限 20 cm、量程 45 m，研究仓库和旧录包下限 5 cm、量程 20 m，近场 3D 补障始终 5 cm 起。R/plots/A1.png 和 R/{height,target,slice_replay}.py。只重放，未更改任何共享扫描。接着验证 A2 失鲜撤权后的一次本地任务恢复。
- 已在新副本复用一次停稳后的观测重试，未上车。R/gaps、R/fake/gap-* 和 R/logs/*gap*。B3 仍须验证改善切弯时能否保留旧起转能力。
- 07:01 本地重启后核对，boot 2424b5b9，仍为正式 394c859。状态变化见日志。c415971 为独立离线候选，R/loops/finish0、R/fake/endpoint-*、R/endpoints/review.py。R/lab_env.sh 仅供离线 Python 读包。接续端点反例和转角。
- 半径均分未覆盖 41° 反例，改用已有的 1 cm 停车余量作内部上限。R/summary/endpoint-motion.csv、R/summary/B5-cell.csv、R/logs/approach10.log。已保留失败实验。下一步检验原生运动原语与车体实际过弯轨迹。
- B3 原始点、两侧障碍和 RPP 采样分别见 R/logs/{known_turn,arcspace,ttc-persistent,tts-persistent-points}.log。仅单侧方柱能绕开不能推广。未将新原语、转向阈值或 3 s 碰撞时窗投入现场。下一步用双侧场景和实测起步样本查跟踪偏差。
- R/native/{two_sides,resume_turn}.py 用实际限速与取整。角度对照和分段仿真结果为负。R/fake/full-e4c541f 是原样隔离假底盘。视线共边离线有收益、原始点揭示风险，暂不入候选，接 R/{shadow_near,shadow_risk,deskew_shadow}.py 和 band.sh。
- 20–30 cm 点直接接入与放宽共边遮挡都不保留。R/summary/raw-band.csv、independent-views.csv、R/logs/corrected-shadow.log。早于 B3 目标时可见 415 帧右前角点，需绕开。有些其它近点成因未明，不能代替车辆保护。
- R/native/{same_goal,back_probe,back_rooms}.py 已核实 B3 从当前点重规划的差异，原生带倒车有首步但仿真未打通。R/logs/{stalled,rejoin-check,parked-rooms}.log。倒车仍未进入研究服务。
