# UM982 双天线接入与录包

## 接收机与安装参数

1. 刚性固定两根天线，标清主天线 `ANT1` 和从天线 `ANT2`。`UNIHEADINGA` 以真北为零，顺时针量到 `ANT1 → ANT2`。接收机保持默认 `FIXLENGTH` 定向模式，支持两根天线一起移动或静止。位置 RTK Fixed 和定向固定解分别确认。定向有效时从 `baseline_m` 读取基线长度，设备约 42 cm 的外壳总长仅用于安装参考。 [Unicore N4 指令手册 R1.6，第 4.8 节](https://en.unicore.com/uploads/file/Unicore%20Reference%20Commands%20Manual%20For%20N4%20High%20Precision%20Products_V2_EN_R1.6.pdf#page=46) · [第 7.3.48 节](https://en.unicore.com/uploads/file/Unicore%20Reference%20Commands%20Manual%20For%20N4%20High%20Precision%20Products_V2_EN_R1.6.pdf#page=270)
2. 在 UPrecise 用 `VERSIONA` 记录实际固件。对接 Jetson 的同一串口启用 `UNIHEADINGA 0.2`，或指定实际端口，例如 `UNIHEADINGA COM1 0.2`。保留同一链路的 GGA、GST 和 NTRIP。确认命令受理、连续收到 `#UNIHEADINGA` 且报文历元间隔约 200 ms。若本机固件拒绝 0.2 秒周期，先用手册例子的 `UNIHEADINGA 1` 核对输出并记录实际频率。配置确认后用 `SAVECONFIG` 保存。本机固件的 5 Hz 输出需要现场复核。 [Unicore N4 指令手册 R1.6，第 7 章](https://en.unicore.com/uploads/file/Unicore%20Reference%20Commands%20Manual%20For%20N4%20High%20Precision%20Products_V2_EN_R1.6.pdf#page=81)
3. 给候选准备一份独立的定位 YAML，在文件顶层填写这两个实测参数。接收机的定向偏置保持为零，车辆安装补偿在这份 YAML 统一填写。

   | 字段 | 现场填写方式 |
   | --- | --- |
   | `heading_baseline_yaw_deg` | 从 `base_link` 前方到 `ANT1 → ANT2` 的俯视逆时针角，单位度。基线指向前、左、后、右分别为 `0`、`90`、`180`、`-90`。省略该字段时使用单天线流程。 |
   | `antenna_offset_xy_m` | 从 `base_link` 原点到主天线 `ANT1` 的水平杆臂 `[x, y]`，单位米，前方和左方为正。 |

4. 关闭 UPrecise 的串口连接，再将接收机接到 Jetson。用 `ls -l /dev/serial/by-id/` 确认设备路径。在候选自己的 GNSS 配置副本里核对 `baud`、`expected_usb_serial` 和原 NTRIP 参数，凭据沿用已有的车端凭据文件。若新设备用的是其它 USB 桥接器，候选配置可以设 `expected_usb_serial: ''`，并在启动时显式传入该设备的完整 `/dev/serial/by-id/...` 路径。现有串口的序列号校验同时匹配 USB ID `1a86:55d3`。

## 一次启动完成现场录包

待联调方交接底盘、MID360 和 GNSS 后再用候选进行实车试验。停车并确认 Hold 后退出占用设备的旧会话。每个候选终端使用同一独立 ROS Master，以下示例使用本机 `11381`。

```bash
candidate=/绝对路径/候选目录
source "$candidate/install/setup.bash"
unset ROS_IP ROS_HOSTNAME
export ROS_MASTER_URI=http://localhost:11381
```

在第一个终端从候选的安装空间直接启动现场 launch。用实际路径填写以下参数。

```bash
roslaunch slicer_bringup ugv_field.launch \
  outdoor:=true ntrip:=true \
  geographic_config:=/绝对路径/um982-geographic.yaml \
  gnss_config:=/绝对路径/um982-gnss.yaml \
  gnss_serial_device:=/dev/serial/by-id/实际设备
```

若复测需要采用回退发布的现场运动配置，将该发布 `install/share/slicer_bringup/config/motion_c30d_v110_field.yaml` 复制到候选测试目录，启动时加 `motion_config:=/绝对路径/现场运动配置副本.yaml`。回退发布文件中的 `max_angular_rps` 为 `1.0`，源码默认值为 `0.45`，其余运动配置值一致。

在第二个终端加载同一候选和 ROS Master。先录包，再核对 `/gnss/fix_quality` 的 RTK Fixed 状态和 `/gnss/heading` 的 `usable`、原始角度、基线、标准差及测量周和周内毫秒。可用 `rostopic hz /gnss/heading` 核对频率。

```bash
if [[ -f "$candidate/release.json" ]]; then
  export SLICER_RELEASE_MANIFEST="$candidate/release.json"
fi
rosrun slicer_bringup record_run.py --output "$candidate/field-data"
```

第三个终端同样加载候选和 ROS Master。位置与航向都有效后，在开阔区域按现场流程释放 Hold，保持车体静止，调用一次原地配准。确认返回 `SUCCEEDED`、`code=SUCCESS`、`stop_valid=true`、`stopped=true`，且配准期间车轮无运动。首次配准缺少有效航向时会走原有单天线出行和返程流程。

```bash
rosservice call /ugv/control/release
python3 "$candidate/docs/examples/bt_motion.py" --timeout 15 calibrate
```

随后用现有 `NavGeo`，或用候选的 `docs/examples/navigate.py wgs84 纬度 经度` 发送一个已现场确认的近距离 WGS84 目标。测试结束 Hold 并保存同一录包。对照 `/ugv/status` 的 `transform_version`、WGS84 目标以及 `/odom`、`/odometry/global`、`/tf`、`/ugv/localization/gnss_yaw` 和 `/ugv/localization/absolute_heading_active`。任务期间配准版本与目标应保持固定，局部 `odom` 应连续。录包遇到航向失锁时，检查航向观测暂停并在恢复后接续融合。
