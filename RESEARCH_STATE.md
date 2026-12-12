# Slicer 自主导航研究恢复入口

- 继续位置在 `/home/ugv/workspace/slicer-navigation-next/build/worktrees/autonomy-20261212`。仅本地 `research/observed-motion-recovery`，起点 `39fe8d38836671b384c07e6f00abfcc50a409f03`。先看 `git status --short --branch`、`git log -5 --oneline` 和 [研究日志](research/mature_navigation/RESEARCH_LOG.md)。
- 研究产物 E 为 `/home/ugv/workspace/data/slicer-autonomy-20261212`。只读输入 D 为 `/home/ugv/workspace/data/slicer-indoor-first-20261211`，R 为 `$D/review-39fe8d3.KbnGKiiH`。六次任务用 `$R/recovery/session.bag`，关联 `$D/field.u7667UZT`。保留旧工作树、R 下副本、补丁和录包。
- 重启后先只读核对 `cat /proc/sys/kernel/random/boot_id`、`readlink -f /home/ugv/workspace/slicer-navigation-next/current`、`systemctl list-units --type=service --all | grep -Ei 'slicer|ugv'` 及实际节点进程。未获新现场授权，只做离线工作，禁止接管、发运动命令、切换服务或 current、推送与合并。仿真进程与车端网络和设备隔离。换电通知时停实验、核实本地提交和有效输出、同步磁盘并通知用户。
- 初始 boot ID 为 `596ea341-93e8-482a-82a4-4a627b7a0cd4`，正式 current 解析到 `20049633cdb3dc69e242e9b1005473dab103a5b0`。

## 2026-12-12 21:16 UTC 仅离线

- 本次 boot ID `82d10c0c-4c3e-418d-b5e7-3bf25862e14a`。19:17 UTC 复核正式五项服务运行，current 保持 2004963，当时导航任务为空，反馈与目标速度零。未接管。换电通知先 touch "$E/STOP"，核实进程结束、提交和磁盘同步。供电恢复后只读复核，再改名保留 STOP。严禁 field/restore、自动恢复任务或运动。
- 换电前 15cca72。9e150ac 是仅仿真的运动候选，9884db0 补充真实光心层射线，6b70241 防止拒点错误借用已过时的空闲。详见[复现步骤](audit/README.md)。E/mapping/uncertain、E/fake/uncertain20、angle-shift 两组、visibility-native 完成。同名批次按 stats.json 或 state.bin 跳过完成项，不混跑不同输入。
- a7fedb6 保存贴墙十个格线相位。E/loops/phase-{metric20,metric30,command}、E/mapping/band、E/terminal/paths-band.csv、E/metric/turn/allowed-detail-uncertain.csv 已完成。实录原始 20–30 cm 直接补充有副作用，暂不采用。标尺修正仅对相切有益。
- 13edab9 和 E/height、E/logs/height-*.log。分高度方案在临时挡板撤走后仍留下 9 格，提前停车有效，尚无统一收益，未采用。E/loops/{online-observed,online-navfn,route-handoff,check-rank} 已对比 NavFn 路程排序和提前交接。闸机轨迹复现，长墙和 U 形有回退。
- 6da13f6 修正投影，E/mapping/endpoint-bearing.json 两实现 7421 帧等价。E/logs/{projection-real,endpoint-two,planner-frozen,matched}.log。20° 盲区假底盘指定朝向原先 104，关平滑后发现内外层角度差，诊断 XML 复现 105，见最后一节研究日志和 E/fake/*/fake.*/{margins,review,refused}.json。重跑用 strict20.py 断言动作码。
- E/routes/{frozen,path_area,reuse,turn_using}.py，E/logs/{matched-cost,turn-consuming}.log 和 E/logs/rows-stall.csv，end-rough、end-rough-cost、end-rough-straight。原生限制解析代价并关闭平滑有收益。多排楼群保速降曲率有效。E/align 和 E/loops/yaw-* 中转向改低速弧线 15/16，但 panel_late 碰撞，否决。
- **换电暂停，E/STOP 已存在，所有本轮进程已退出**。上次 boot 82d10c0c-4c3e-418d-b5e7-3bf25862e14a。供电恢复先只读核实 boot、current、正式服务、任务及 MCU 反馈，确认后将 STOP 改名归档。只续离线，禁止自动运动或切换实车服务。
- 本地 ca8a6ea、c777929。E/loops/{arc-straight,heading-turn,heading-reissue} 已完成，外推和内层 4 cm 不采用。E/terminal_heading/{probe,reissue,positive}.py，工作器 E/terminal_heading/build/nav2_worker。
- E/mapping/positive 已完成 25 块 7421 帧及 bearing-positive.json，勿重跑。待续 audit/allowed.py . positive。E/static_band 已完成原始与注册对齐及两版本 5 个场景建图，measure.py 按 inputs/*/marks.json 续跑，已完成 board。用 audit 与研究目录为 PYTHONPATH，Noetic 环境。候选只在 E/bin/positive。
- E/loops/heading-positive 续跑 terminal_heading/positive.py heading-positive native current,split panel_late panel_seen panel_static panel_open panel_wide room00 room01。温启 10 帧，射线偏移 0，隔离同 README，bin/positive 只读映射 bin/edge，缺失的 cloud_probe.so 已补齐。仅 current/panel_late 完成。
