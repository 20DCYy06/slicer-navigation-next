# Slicer 现场操作

## 启动车端与界面

日常从新项目工作区操作。`current` 指向选定的稳定发布。迁入常驻服务前先退出此前的手工车端启动，确认旧底盘和 ROS Master 已退出。

```bash
cd /home/ugv/workspace/slicer-navigation-next
tools/install_field_services.sh
./current/run service start base
./current/run service status
```

首次安装或发布新增服务时运行安装脚本。Jetson 开机启动 ROS Master、RTK、雷达定位、底盘和导航服务。雷达在系统时钟和配置网口就绪后启动。底盘默认处于非 Hold，等待有效控制指令，空闲时输出为零。新装车辆若尚未启用用户驻留，由管理员执行 `sudo loginctl enable-linger "$USER"`。视觉按需启动。

在小车上运行 `./current/run ui`。此入口会先启动当前发布的 ROS Master、底盘、雷达定位和导航，户外模式还会启动 RTK，同一发布的运行中服务会直接复用。若本机 11311 已被手工启动的 ROS 会话占用，先在原会话停稳退出。右栏提供 RTK、雷达、底盘、导航、车端空地通信和录包操作。「启动导航」会先启动雷达和里程计。RTK、雷达、底盘和导航各用一个按钮。服务已运行时点击可选择「停止」或「重启」。导航指示灯在 Action 接口就绪后变绿。即使通过 SSH 执行，窗口默认也打开在小车的 X11 桌面 `:0`。其他 X11 会话可用 `SLICER_UI_DISPLAY` 和 `SLICER_UI_XAUTHORITY` 指定。

终端也可以运行 `./current/run` 启动定位、室外 RTK 和导航。单独启动 RTK 用 `./current/run service start rtk`。

统一入口是 `./current/run service <status|start|stop|restart|logs> [组件]`。组件为 `master`、`rtk`、`base`、`localization`、`navigation`、`vision`。例如 `./current/run service logs base` 查看底盘日志，`./current/run service stop navigation` 结束车端导航。车端服务和界面使用本机同一个 ROS Master，BT 从同一发布安装调用 [公开接口](INTERFACE.md)。

`./current/run service status` 查看当前服务状态。`systemctl --user show slicer-field-master.service -p Wants` 核对四项开机服务。

场地配置放在 `~/.config/slicer/services/field.env`。默认启用户外 WGS84、NTRIP 和配准后的 RTK 平移融合。直行指令上限为 0.55 m/s。转弯时，DWA 根据两侧估算轮速同时缩小线速度和角速度，保持所选轨迹的曲率。`SLICER_OUTDOOR=false` 只用本地坐标。`SLICER_MOTION_CONFIG` 指向已确认的绝对路径 YAML 可选择实测档位。换车时用 `SLICER_GNSS_SERIAL_DEVICE`、`SLICER_GNSS_CONFIG` 和 `SLICER_NTRIP_CREDENTIALS_FILE` 指定 GNSS 配置。UM982 默认请求 1 Hz GST 用于停稳复核。

接口版 `interfaces-v1.0.0` 使用 `slicer_interfaces` 1.0.0。切换到这版发布时，从选定发布的同一个安装环境重新构建视觉与 BT，再启动车端和各客户端。用 `rosmsg md5 slicer_interfaces/UgvStatus` 核对各环境的消息指纹。

更换发布前用 `./current/run service stop master` 取消活动任务并确认停车。待服务退出后切换 `current`，再用 `./current/run service start base` 启动，按需重新启动其他组件。Master 重启后重新打开界面与 BT 客户端。触发软件急停后，重启底盘服务会恢复到驻车 Hold。确认车辆停稳、现场安全且实体急停已解除后，在车端终端执行以下命令解除 Hold。收到 `accepted: True` 后可重新发送任务。

```bash
cd /home/ugv/workspace/slicer-navigation-next
source ./current/install/setup.bash
ROS_MASTER_URI=http://localhost:11311 rosservice call /ugv/control/release '{}'
```

## 发目标、停车与录包

左侧保留实时地图、2D Nav Goal 和 Waypoint。右栏显示 RTK 星数、任务、雷达、底盘、当前经纬度和目标经纬度。按钮绿点表示就绪或运行，再点停止。

1. 确认周边安全后，用「2D Nav Goal」点击地图发送目标。「Waypoint 打点」保留经纬度换算和确认。导航过程中可以直接用「2D Nav Goal」或确认新 Waypoint 来换点。右键侧栏选择「输入导航坐标」可手填新目标并点击「替换导航目标」；目标未改时再次点击可取消。
2. 户外目标发送前看右侧 RTK 状态。只需启动「RTK」与定位服务，配准由常驻定位自动完成。等待 RTK Fixed 与地理基准就绪后再发送经纬度目标。「启动空地通信节点」只控制车端桥，单车操作可独立运行。
3. 点「录包」开始，绿点亮后再次点击保存。默认目录为 `~/.local/share/slicer/field-data/`。
4. 右键侧栏可查看 RTK 详情，打开抓取与释放或服务诊断。手柄 B 键与实体 Motor 开关沿用现有行为。

### 卫星底图

用包含此功能的构建启动操作界面。启动前在终端或本机 `field.env` 导出地图源和署名。地图源应提供 WGS84 Web Mercator（EPSG:3857）XYZ 影像瓦片。以下公开影像源适用于美国覆盖区。

```bash
export SLICER_SATELLITE_URL='https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/{z}/{y}/{x}'
export SLICER_SATELLITE_ATTRIBUTION='USDA, USGS The National Map: Orthoimagery'
export SLICER_SATELLITE_ZOOM=16
```

地图源配置后，工具栏「卫星底图」默认开启。RTK 配准就绪后自动加载以当时车位为中心的 3×3 瓦片，缩放级别支持 16–20，默认为 18。配准失效、加载失败或关闭开关时显示白色背景。重新打开开关可用当前车位加载另一片区域。影像仅供显示，地图上的目标点仍使用任务 `map` 坐标。

需要密钥时，在 HTTPS URL 模板中写 `{key}`，用本机环境变量 `SLICER_SATELLITE_KEY` 提供实际值。磁盘缓存默认关闭。地图源条款允许时，设置 `SLICER_SATELLITE_CACHE=1` 启用 Qt HTTP 缓存，容量上限 32 MiB，路径为 `${XDG_CACHE_HOME:-$HOME/.cache}/slicer/satellite`。缓存遵循服务端 HTTP 缓存控制，使用 `{key}` 的源仅在内存中处理影像。

## 视觉伺服

将[视觉仓库](https://github.com/20DCYy06/slicer-visual-grasp)按同一导航消息版本独立构建。`field.env` 中的 `SLICER_GRASP_INSTALL` 指定其安装路径，缺省为 `~/workspace/slicer-visual-grasp/install`。视觉使用常驻底盘和同一个 Master，可独立启停。

```bash
./current/run service start vision
./current/run ui
```

导航到点后等车辆停稳。在右栏点右键，选择「抓取与释放」，再按「抓取」或「释放」。需要时界面会启动视觉服务，等 Action 就绪后送出任务。按钮变绿表示启动或运行中，再按同一按钮取消，收到终态后可开始下一项任务。接口和顺序调用见 [BT 接入说明](INTERFACE.md)。

## 配套与回退

| 组件 | V1.10 配套版本 |
| --- | --- |
| 固件 | 硬件标签 `c30d-fw-v1.10`（`6a09d77`），封存于 `firmware/c30d-v1.10/` |
| 主机驱动 | 硬件库提交 `eeb56f78843655e505bbee9baa4e287b4d2051df` |
| 车端配置 | `install/share/slicer_base/config/c30d_v110.yaml`，车身能力版本 2，SLC2 HELLO 为 60000 CPR，主机里程计为 120000 计数/圈 |

发布目录内的 `release.json` 记录源码提交、硬件库提交和有效配置摘要。可用 `sha256sum firmware/c30d-v1.10/firmware.bin` 对照同目录 `manifest.json`。已配套验收的镜像 SHA-256 为 `f959b58d712e77aa8b617d0d9b56006ac926aac3e8b2c7571b8eba160abdfed0`。

V1.9 回退同时恢复固件和软件发布。

1. 用 `./current/run service stop master` 取消目标、驻车 Hold，在确认实车停稳后退出新车端栈。临时切回旧软件期间，用 `systemctl --user disable slicer-field-master.service slicer-field-base.service` 关闭新底盘开机自启。
2. 用 `/home/ugv/workspace/slicer/run status` 核对旧入口选中的发布是 `20261125-c30d-front-pwm-v19`。旧发布根目录是 `/home/ugv/workspace/slicer/releases/20261125-c30d-front-pwm-v19`。
3. 由底盘负责人断开驱动动力，使用该旧发布内 `deps/slicer_ugv_hardware/Firmware/v1.9/bin/firmware.bin` 恢复 V1.9，SHA-256 应为 `f152dbdfafbb3bcab569edd77cad48ef010cb832b0bc560f201b4be6c68e82e5`。确认刷写和读回后，通过 `/home/ugv/workspace/slicer/run rtk` 启动旧 RTK 界面，或用 `/home/ugv/workspace/slicer/run no-rtk nav` 启动旧本地导航。

## 开发与排查

- 独立 Guard 调试和录包见 [Guard 独立现场测试](GUARD_FIELD_TEST.md)。
- 依赖导入、构建与封存命令见仓库根目录 `README.md`。
- Mock 可用 `tools/build_candidate.sh --mock-only -j2` 构建。在独立 ROS Master 下从新
  `install/setup.bash` 加载环境，再运行 `roslaunch slicer_bringup ugv_mock.launch`。
  同一环境可运行 `rosrun slicer_operator_ui operator_ui.py`。Mock 默认非 Hold，
  联调时可按[接口说明](INTERFACE.md#配置与调用示例)注入故障。
- 静态雷达排查时保持车身停稳，使用独立 ROS Master 启动仅采集定位及感知的入口。
  `roslaunch slicer_bringup ugv.launch start_lio:=true start_perception:=true`。
  输出稳定后用 `rosrun slicer_bringup record_run.py --perception-snapshot` 录制约 8 秒。
  对比两次录包时固定车位与朝向。
