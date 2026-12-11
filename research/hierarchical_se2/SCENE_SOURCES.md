# 第一阶段场景与数据来源

在本研究目录执行下列命令可以重建场景。实录场景需要 Noetic 的 Python `rosbag` 和 NumPy。脚本直接读盘，启动 ROS master、播放录包和访问车辆都不在运行路径上。仅冻结或合成场景可以用 `--only` 选取，此时无需 ROS。

```bash
source /opt/ros/noetic/setup.bash
/usr/bin/python3 prepare_scenes.py --data-root /home/ugv/workspace/data --out build/scenes
```

`footprint.json` 保存 P0 实测收纳外廓对应的 `/ugv/motion/footprint`，四角与 `df19da8` 的 field motion 配置一致。准备脚本将这个参数写入每个独立场景的输入头。可用 `--footprint-params` 指定同结构的参数快照。线缆和天线已计入这次收纳态实测外廓，伸出的升降机构和货物不在模型范围内。

## 实录和冻结场景

| 场景 | 数据 | 目的与限制 |
| --- | --- | --- |
| `aisle85-frozen` | 正式 85 cm 现场开口，`slicer-aisle-replay-20261209/current-p1-freeze.DQxWgY1j/` 内同次冻结的全局 10 cm、局部 5 cm、TF 和 RViz 起终点 | B/C 使用局部 `odom` 原始完整 5 cm 方格。冻结发生在试跑停车后，旧 `/scan` 未同步留存。A 可以读取原始全局发布图。 |
| `metal-gate-scan`、`metal-gate-frozen` | `slicer-aisle-replay-20261209/aisle-raw.F16q7rPe/course.bag` | 金属闸机 4.5 m 位置目标。scan 组从旧 `/scan` 重建，frozen 组保留同袋临近请求的原生 5 cm 局部图。录制结果为超时，观测终点误差 4.04 m。 |
| `white-wall-scan`、`white-wall-frozen` | `slicer-aisle-replay-20261209/aisle-raw.BdQBVQVw/course.bag` | 白墙和塑料挡板左通道的 4.5 m 位置目标。旧扫描和候选代价图分别生成两组输入。原车沿通道方向推进 0.683 m 后找不到有效控制，观测终点误差 3.83 m。 |

金属闸机和白墙的实录均保留原请求 0.10 m 位置容差。正式 85 cm 使用 RViz 日志中的显式终点姿态 `yaw=-1.442 rad`，实验采用 0.20 m 和 0.30 rad 容差。白墙和金属闸机录包未找到等同正式 85 cm 的现场宽度记录，按各自实录单独评估。85 cm 的证据另含 A/B Hold 预览和正式试跑后冻结，正式目标和 Hold 预览目标相差约 0.695 m。

每个 scan 场景先选请求之前 4 秒内收到的 40 帧 `/scan`。该信号在 `base_link` 发布，`time_increment=0`。分别按消息时间插值 `map←odom` 与 `odom←base_link`。两次各成功匹配 40 帧。2 cm 障碍图记录 7 m 内有效有限束端点，按 5 mm 采样其返回前的射线，清障长度最多 7.5 m，整个窗口内占用证据优先。Inf 和 NaN 方向保持未知。实验沿用收纳态车辆已占据空间的证据，只允许将完全在起点车体内的未知格计入空闲，闸机和白墙分别有 12 格与 13 格。端点占用均保留。白墙和闸机的候选冻结图由录制时的原生观测和清障参数生成，与旧扫描重建的占用来源不同。

冻结回退组保留价值 100 的实占方格及 -1 的未知格。代价 99 是原生内切膨胀值，ROS 可能向未知格写入该值，所以其原始观测归属记为未知。正式 85 cm 恰好有两个 99 格的完整面积与恢复起点的实测矩形相交，源索引为 `(164, 169)` 和 `(164, 170)`。严格模式在该处缺少放行依据。探索模式可在保留原始未知格的情况下检查已知障碍几何。各 `provenance.json` 记录地图时间戳、坐标变换和三类格数。A 所需发布代价图保存成字节，按发布档位上界反解 1–98 的软代价。两份动态录包的实录首路另存为 `recorded_plan.csv`。

### 85 cm 外接圆对照

对同一组 693 个历史中线接线样本，重新用原始 10 cm 地图上值 100 的完整方格计算 25.105 cm 外接圆的间距。外接圆在实际起点有 14.11 mm 余量，进入通道后最小余量为 −16.87 mm，累计 37 个采样相交。最紧点距起点 0.1488 m，对应原图 `(702, 704)`。历史对照的真实矩形最小间距为 +54.17 mm，采样无占用重叠。该路线几何试验只核算已知障碍。结果在 85 cm 的 `provenance.json` 中可复核。`synthetic-narrow-straight` 单独覆盖外接圆在起点就相交的情形。

## 合成场景

| 场景 | 几何目的 |
| --- | --- |
| `synthetic-narrow-straight` | 44 cm 通道，36 cm 宽矩形可直行，25.105 cm 半径外接圆在起点被挡。 |
| `synthetic-offset` | 68 cm 通道内相距较近、横向偏差 24 cm 的位置目标。 |
| `synthetic-final-heading` | 56 cm 通道内要求最终航向旋转约 90°。 |
| `synthetic-u-trap` | U 形内部起点与背墙后的目标，先向目标反方向离开才可到达。 |
| `synthetic-long-wall`、`synthetic-solid-partition` | 从 12 月 9 日已有基准夹具的墙体坐标和已知区域重新生成 2 cm 格。分别覆盖窗外绕墙与全图封闭。先前 P1 验收检查了 197 份录包，未找到匹配长墙任务的录包。12 月 1 日的 `wall-135916.bag` 只有 5.8 s 的静态扫描、TF 和局部图，无对应执行目标或绕行记录。 |
| `synthetic-coarse-gap` | 10×7 m 场景有一道 2 cm 隔墙。粗图出现错误横穿，精细地图的出口在墙的上端。回归测试与本场景共用几何。 |
| `synthetic-sealed` | 短程全封隔墙。 |

场景文本按 `width height resolution x0 y0`、足迹边界、起点位姿和目标容差排列。地图从最小 y 行写起，`.` 是空闲，`#` 是占用，`?` 是未知。目标行中负的航向容差代表位置目标。
