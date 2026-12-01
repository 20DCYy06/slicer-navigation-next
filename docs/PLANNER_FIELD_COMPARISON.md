# 全局规划和局部控制独立对照

三个候选都使用同一套室内外导航代码、140×140 m 全局图（0.10 m）、原局部图和既有 `guard-motion.yaml`。默认在独立的 ROS 11391 会话中运行室内本地坐标导航。户外 RTK 测试用同一个候选的 `./run outdoor:=true`，走现有 GNSS、配准与导航接口。

| 候选目录 | 实验变量 |
| --- | --- |
| `releases/352ab10-gridpath-test` | 原生 GlobalPlanner 的 `use_grid_path: true`，继续使用 HeadingDWA |
| `releases/a5d6c33-native-dwa-test` | 同一 GridPath，局部插件选择 `slicer_navigation/NativeDWAPlannerROS`。速度话题和目标归属沿用原接口，轨迹控制由 Noetic DWA 负责 |
| `releases/4cc466d-trace-test` | GridPath 与 HeadingDWA，开启专项取证。用 `./run grid_path:=false` 复现原来的 GradientPath 条件 |

## 现场操作

稳定托管服务 `11311` 与独立候选 `11391` 使用同一底盘串口和雷达。若稳定服务正在运行，现场确认停车后先交接设备。稳定入口会通过既有 Hold 流程确认停稳，底盘服务停止时导航服务也会退出。

```bash
~/workspace/slicer-navigation-next/current/run service stop base
~/workspace/slicer-navigation-next/current/run service stop localization
```

户外候选还需同样交接 GNSS 串口，用稳定入口执行 `service stop rtk`。回到稳定会话时，先结束独立候选，再用稳定入口恢复此前暂停的服务。

1. 在独立候选目录执行 `./run`，另开终端在同目录执行 `./ui`。上一会话结束后再启动下一候选。
2. 用 `./record` 录包，解除 Hold 后用 **2D Nav Goal** 发点。先从相同起点与朝向穿过 2 m 通道，稳定完成后再测 1 m。对照两个候选时沿用同一组目标和摆位。
3. 若再次复现起步后归零或空路径，用专项候选再跑同一目标。`./run` 会打印当轮采集目录，保留该目录和相应录包。测试结束在启动终端按 `Ctrl-C`。要回到上轮 GradientPath 参考，启动 `releases/d9c505c-local-test/run`。

专项候选在 `native_plan_timing.csv` 记录规划、势场扩展、路径提取和取证复制耗时，在 `costmap_timing.csv` 记录更新、发布、等待锁和持锁耗时。两个表可按单调时钟对齐。搜索失败时的 `native_failure_*` 文件包含实际搜索输入的原始栅格、势场及起终点。HeadingDWA 的首次归零原因在同目录 `navigation.log` 中，筛选 `HeadingDWA` 即可。诊断库的构建和文件格式见 `tools/field_trace/NATIVE_PLANNER.md`。

## 验证记录

- 两个行为对照都按顺序在模拟底盘完成 2 m、1 m 居中通道的 2.4 m 目标，并通过连续重规划、换目标和取消停车检查。
- 11:45 录包重放复现首次转向零速度及首次行驶零速度，均命中 HeadingDWA 独立净距检查。首次行驶候选在扫掠起点即被局部致命格拒绝。最后一次持续停车前的零速帧在重放中输出了非零速度，仍需现场诊断。
- 用 11:45 录包的原始 `/scan`、TF、里程计和同一目标做 A/B 回放。GradientPath 两次回溯失败，各耗时 1.28–1.32 秒，势场扩展均小于 2 ms。全局 Costmap 的一次等待锁耗时 2.416 秒。只切 GridPath 后，22 次规划全部成功，最慢总规划 15.95 ms，最长成功路径间隔 1.01 秒。回放从空图重建，实车仍需按相同条件验收。
- 把回放失败时保存的两份原始势场直接交给两个原生回溯器。GradientPath 都耗尽 7,840,000 步并返回失败，GridPath 都在 11 个格点内完成。这样可在同一份势场上复现并隔离差异。
- PointCloud2/VoxelLayer 使用旧静止录包作独立对照。实车新版几何与运动对照需重新采集点云和动态 TF，规划候选继续使用现有 `/scan`。
