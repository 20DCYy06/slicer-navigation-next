# 12 月 4 日车端现场测试

独立会话使用本机 ROS 端口 **15241**。室内外共用运动、感知和地图配置。室内启动用 `outdoor:=false`；此项仅控制 GNSS 和地理导航。配准使用已有 GNSS。

## 启动与录包

交接车辆、确认原任务结束及底盘停稳后，在原发布停止正式会话。关闭原 UI，结束此前录包。

```bash
~/workspace/slicer-navigation-next/current/run service stop master
cd <本次候选绝对路径>
./field-test/run unified outdoor:=true speed:=0.20 dwa_diagnostics:=true
```

分别在两个终端进入同一候选目录后执行：

```bash
./field-test/run ui
./field-test/run record-field
```

等录包终端打印路径并开始订阅。可另外启动 `./field-test/run rviz-stall` 看局部占据、未知格、足迹和扫掠。在静止中完成第一步，再由现场操作员执行 `./field-test/run release`，等 `accepted: True`。

## 现场顺序

动作终端进入同一候选目录，执行 `source ./field-test/env.bash`。以下命令逐条执行，等结果和实测停稳后再进入下一步。

| 步骤 | 操作 |
| --- | --- |
| 1 | Hold 下观察空场，放入挡板再撤走。用后方仍有可见有限回波的摆位，记录挡板保留和撤除后的清除时间。 |
| 2 | `/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 120 calibrate`。首次走完整配准与返程，再调用一次确认复用。GNSS 当前无有效定位时记为待补。 |
| 3 | `/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 45 turn 180`，随后同命令执行 `turn -180`。正角为顺时针。 |
| 4 | `/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 30 go 0.30 0.15`，随后同命令执行 `go -0.30 0.15`。 |
| 5 | 在 UI 用 2D Nav Goal 跑固定障碍旁的直线和宽弯。保留充分间距。 |
| 6 | 先 Hold、停稳并结束本档录包，再重启独立会话，用 `speed:=0.40`、`speed:=0.60`、`speed:=0.80` 各录同一路线。场地不足时跳过该档。 |

结果核对使用 actionlib `SUCCEEDED`、业务 `SUCCESS`、最终误差在容差内及 `stop_valid/stopped` 同时为真。每档同时记指令档和实测峰值/稳态速度。异常时执行 `./field-test/run hold`，现场可用实体急停。

## 收车与恢复

`./field-test/run hold`，确认停稳，Ctrl+C 结束录包并退出独立启动终端。录包目录默认是 `~/.local/share/slicer/p2-static/`，发回本轮各目录名。关闭独立 UI，恢复原服务：

```bash
~/workspace/slicer-navigation-next/current/run ui
```
