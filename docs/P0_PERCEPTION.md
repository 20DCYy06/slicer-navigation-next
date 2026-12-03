# P0 统一激光观测

`perception.launch` 从原始 `/livox/lidar` 产生导航使用的观测。定位继续独立使用同一 LiDAR 到 FAST-LIO 的原接口和参数。统一观测在帧起止时间取 `odom → laser_link`，按原始点的纳秒时间补偿到帧末。缺少首末 TF 时跳过该帧。

```bash
roslaunch slicer_perception perception.launch debug:=true
roslaunch slicer_perception perception.launch debug:=true filter_config:=/absolute/measured-filter.yaml
```

默认 `unified_filter.yaml` 为空的未标定观察配置。`filter_config` 指定标定结果，`scan_config` 指定投影和扫描参数。观察入口只启动感知节点。现场地图需要先核验自滤标定并配置分开的标记和清除源。

| ROS 接口 | 内容与坐标 |
| --- | --- |
| `/cloud_nav_filtered` | 标记用 PointCloud2，`laser_link`，帧末。通过有效回波、自滤和投影限值。 |
| `/cloud_nav_clearing` | 清障用 PointCloud2，`laser_link`，帧末。每个平面扇区取确有观察且未被挡住的近回波。 |
| `/scan`、`/scan_raw` | 同一个 `base_link` 兼容 LaserScan，同一帧末时刻。未观测或被遮挡的方向用 NaN。 |
| `/scan_front` | 同一扫描，前扇区之外为 NaN。 |
| `/cloud_nav_debug/raw` | 有坐标的原始回波，已对齐到帧末 `laser_link`。 |
| `/cloud_nav_debug/removed` | 自滤盒或体素删除的回波，`laser_link`。 |
| `/cloud_nav_debug/retained` | 标记云的调试副本，`laser_link`。 |
| `/cloud_nav_debug/crop_boxes` | `base_link` 的 MarkerArray，盒使用 `CUBE`，体素使用 `CUBE_LIST`。 |

近回波自滤或质量不合格时，所在扇区不以更远回波补出清障射线。 障碍高度窗外的有效回波（例如地面或高处回波）不参与二维清障射线的近点遮挡判定，同扇区高度窗内的真实近障仍限制后方清除。仅用有限实测回波生成清除源。Stock Costmap 每个 PointCloud2 只支持一个射线原点，采集原点距帧末超过 `clearing_origin_tolerance_m` 的点只参与标记。默认试验值是 0.005 m。发布的兼容扫描用于消费原 `base_link` 接口；统一的标记和清障用上表的两个激光坐标云。

标定配置支持 `crop_boxes: [{name, min, max}]`，角点均为 `base_link` 下的米，三个轴都使用 `[min,max)`。也支持 `voxel_mask: {resolution, cells}`，`cells` 每项为三个有符号整数，索引为 `floor(position/resolution)`。盒和体素在回波采集瞬间的底盘坐标判断，避免把车辆自身运动补偿误当成外界几何。不同标定 YAML 可以分别比较两种表达。

三维自滤应来自空场不同摆位的持久回波并结合实物核验。已知激光光学原点 z 为 0.115 m、臂安装点 z 为 0.160 m，旧臂 z≥0.23 m 是滤波阈值。若需制作实物盒，需补核对车壳的上下边界、常态外露线缆三维边界、收拢臂与夹爪的三维包络、雷达支架与实际遮挡扇区。未实测的边界继续保留为空观察配置。替换标定配置后先静态对比自体、保留和去除点，再验收动态防碰撞。

现有观测和三维滤波的历史对照见 Git `3b48553` 与其独立候选。`tools/perception_replay` 从该版本载入原感知 YAML 以重放旧台账。
