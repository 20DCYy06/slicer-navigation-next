# UM982 双天线组合定位

## 安装与定位

UM982 横向固定，面向车头时左侧为主天线 ANT1，右侧为从天线 ANT2。基线方向绕 `base_link` 的 +Z 为 −90°。常规 GGA 使用主天线，GGAH 对应从天线。UNIHEADINGA 从真北顺时针量到 ANT1 → ANT2。水平时车体 ENU 航向为 `wrap(π − heading_rad)`。现场核对接收机的定向偏置为零，车端统一处理安装角。 [Unicore N4 指令手册 §7.2.1、§7.3.48](https://en.unicore.com/uploads/file/Unicore%20Reference%20Commands%20Manual%20For%20N4%20High%20Precision%20Products_V2_EN_R1.6.pdf#page=270)

双天线中心由当前 MID360 外参加垂直 0.25 m 得到，在 `base_link` 中为 `[0.060, 0, 0.365]` m。接收机第一次给出合格定向解时，实测基线 `B` 确定 ANT1 为 `[0.060, +B/2, 0.365]`、ANT2 为 `[0.060, −B/2, 0.365]`，本次运行固定这两组杆臂。可从 `/gnss/heading` 的 `baseline_m` 和 TF 的 `gnss_link`、`gnss_secondary_link` 核对。已有实测基线时，也可通过 `geographic_config:=/绝对路径/安装.yaml` 提供 `antenna_baseline_m`，供只有单天线位置时使用。现场上电选水平地面并保持静止，FAST-LIO 的启动参考决定投影使用的水平面。

常驻定位收到合格 RTK 位置与双天线航向后自动建立固定地理参考。正常导航直接使用这份参考，旧 `CalibrateRTK` Action 返回废弃拒绝。只有位置时，常驻定位可使用已有主天线外参，用正常本地运动积累轨迹作后备。局部 EKF 持续输出 `odom`，全局 EKF 使用 LIO 相对速度、轮速及 GNSS 绝对位置和航向。短时失锁保留地理参考。地图目标固定，要求 GNSS 到点复核的目标仍需合格的停止后观测。

## 接收机与本轮静止检查

候选通过现有串口节点为 Jetson 这一端设置 GGA、GST、UNIHEADINGA 10 Hz，GSA、GSV、RMC 1 Hz，NTRIP 保留现场的 `AUTO` 选站。配置在接收机连接时应用，停报本链路未使用的 GLL、VTG、THS。

本机 `VERSIONA` 报告 UM982 `R4.10Build13495`。最终 25 秒静止样本收到 GGA/GST 各 251 条、UNIHEADINGA 250 条，定向原始历元间隔为 100 ms。定向的 ROS 收包时间比原始历元晚 8.2–44.8 ms，中位数 8.8 ms。此前车端时钟同步尚未稳定时出现过历元领先，回退到了 ROS 收包戳。两次检查的 GGA 质量均为 0，定向为 `INSUFFICIENT_OBS/NONE`，基线为 0，NTRIP 等待可用 GGA。有效基线、锁定后的时间偏差和实车误差在下一次正常户外测试的同一个包里核对。

## 下一次户外测试

现场交接底盘、MID360 和 GNSS 后，用候选安装空间直接启动。候选默认串口为 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`。如需复用正式现车的运动参数，在启动命令加 `motion_config:=/绝对路径/现场运动配置副本.yaml`。正式回退现场的角速度上限为 1.0 rad/s，该分支继承的源码配置为 0.45 rad/s。

```bash
candidate=/绝对路径/候选目录
source "$candidate/install/setup.bash"
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11381
roslaunch slicer_bringup ugv_field.launch
```

录包终端加载同一候选和 ROS Master，再启动既有录包入口。

```bash
export SLICER_RELEASE_MANIFEST="$candidate/release.json"
rosrun slicer_bringup record_run.py --output "$candidate/field-data"
```

保持车体静止，等 `/ugv/status` 显示地理参考就绪，核对位置固定解、定向类型、基线和两根天线的外参。随后按正常操作流程完成一次原地转向和短程 WGS84 往返，停止后保存同一录包。原地转向时对照主天线的实际轨迹、补偿后的 `/ugv/localization/gnss_xy` 与 `/odometry/global`，检查车体参考点是否虚假平移。往返时同时看 `/odom` 连续性、`map → odom` 纠偏、任务目标与 `transform_version`，并从接收戳和原始 GNSS 历元核对时间偏差。
