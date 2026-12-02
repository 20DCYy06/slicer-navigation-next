# P2 感知离线对照

以发布源码 `5ce5791` 的局部 Costmap、原生 Noetic `ObstacleLayer` 和录包对应的车体足迹为共同基线。旧扫描和自滤参数从 `3b48553` 的 Git 历史加载。每组从空图开始，以 1× 速度重放该录包的 TF 与选定观测。入口自行启动随机回环 ROS Master，只启动 Costmap、TF 播放和采集进程。

| Profile | 输入 | 局部层设置 |
| --- | --- | --- |
| `scan` | 录制的 `/scan` | 现场设置，`inf_is_valid=true`，观测原点使用扫描的 `base_link` |
| `finite` | 同一 `/scan` | 只改 `inf_is_valid=false`，有限射线照常参与清障 |
| `cloud` | 录制的 `/cloud_nav_filtered` | PointCloud2，沿用现有投影高度、范围与车体过滤，清障原点用 `laser_link` |
| `raw-near` | 同一过滤点云，加上同帧 Livox 近场点 | 与 `cloud` 同一层设置。额外近点来自被 FAST-LIO 盲区截掉的原始回波 |

所有组共用 16×16 m 局部图、0.05 m 栅格、膨胀和足迹清除。`cloud` 与 `finite` 的差异同时包括输入表达和射线原点，`raw-near` 与 `cloud` 只差补入近点。`raw-near` 只用于车体静止的录包。它按当前 LiDAR 标签、线号和已知外参取非零回波，复用现有机械臂与扫描自滤边界，然后保留投影窗口内、底盘中心平距不超过 0.30 m、LiDAR 三维距离在原 `blind` 内的点。空场或实物测量仍需确认哪些回波来自自身。原始点没有去畸变，也不送回 FAST-LIO。

```bash
# 含 /scan、/cloud_nav_filtered 和 /livox/lidar 的静态包。
./tools/perception_replay/run "$bag" --motion "$motion" --out field-data/p2-replay/table --raw-static

# 只有 /scan 的出车包，取包起始后的 12 秒窗口。
./tools/perception_replay/run "$bag" --motion "$motion" --out field-data/p2-replay/outdoor \
  --start 60 --duration 12
```

`$motion` 指该次录包的 `motion.yaml` 或当次实用运动 YAML。工具根据包内主题选择可复跑的 Profile，并在 `summary.json` 中记录缺少的输入。`--profiles scan finite` 可限定方案；指定缺失输入时报错。静态纸板场景可用 `--board-roi X_MIN X_MAX Y_MIN Y_MAX` 统计指定 `base_link` 区域的致命格。

`summary.json` 保存实际过滤参数、逐帧与汇总数据。近域统计取出 Guard 足迹外 30 cm 内的地图格，邻帧翻转比较相同 odom 地点。固定扫掠采用既有 Guard 计算，速度为正/反 0.10 m/s、左/右 0.20 rad/s。回放图从空图重建，忽略开头 1.5 秒，录包原图包含开始前的历史。固定扫掠不等同于现场的动态 Guard 判定与实际停车距离。

## 单独看 PointCloud2 的局部图

```bash
./tools/perception_replay/run "$bag" --motion "$motion" --out field-data/p2-replay/cloud \
  --profiles cloud --hold 60
```

第一终端会打印该次的 `Isolated ROS Master` 地址。另开终端，加载 `/opt/ros/noetic/setup.bash`，将 `ROS_MASTER_URI` 设为该地址、`ROS_IP=127.0.0.1`，运行 `rviz -f odom`。添加 `Map` 显示，选择 `/p2_cloud/costmap/costmap`。录包结束后保留末图 60 秒，并从统计里排除这段查看时间。这个入口只显示录包重放的局部图，可用于对照和工程准备。
