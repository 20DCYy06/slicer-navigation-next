# BT 基础运动现场试验

在车旁确认试验区、实体急停和人工接管可用。启动测试时先做静止核对，确认放行后逐条发送动作。单动作样例的 Ctrl+C 只取消它派出的目标，回退前按下述命令确认实测停稳。

## A. 进入候选并核对静止状态

在车端终端 A 执行。先退出正在派发任务的 BT、现场 UI 和空地桥，结束旧任务并确认车辆已停。`service stop master` 由旧发布接管取消、Hold 和停车复核。检查通过后，在同一终端启动候选自己的各组件。

```bash
slicer_repo=/home/ugv/workspace/slicer-navigation-next
slicer_dev=/home/ugv/workspace/slicer-navigation-next-bt-motion-20261130
slicer_stable=$(readlink -f "$slicer_repo/current")
slicer_candidate="$slicer_dev/releases/$(git -C "$slicer_dev" rev-parse HEAD)"
printf 'stable=%s\ncandidate=%s\n' "$slicer_stable" "$slicer_candidate"
test -x "$slicer_candidate/service/run_unit" && test -c /dev/c30d || exit 1
"$slicer_stable/run" service status
"$slicer_stable/run" service stop master || exit 1
test -z "$(ss -H -ltn 'sport = :11311')" || exit 1
if fuser /dev/c30d >/dev/null 2>&1; then echo 'C30D 仍被占用'; exit 1; fi

(
  slicer_trial=$(mktemp -d /tmp/slicer-bt-field.XXXXXXXX) || exit 1
  mkdir "$slicer_trial/slicer-field" || exit 1
  slicer_pids=()
  cleanup() {
    for ((slicer_i=${#slicer_pids[@]}-1; slicer_i>=0; slicer_i--)); do
      kill -INT "${slicer_pids[slicer_i]}" 2>/dev/null || true
      wait "${slicer_pids[slicer_i]}" 2>/dev/null || true
    done
  }
  trap cleanup EXIT
  trap 'exit 130' INT TERM
  slicer_roles=(master base localization)
  slicer_settings="$HOME/.config/slicer/services/field.env"
  if [[ -f "$slicer_settings" ]]; then source "$slicer_settings"; fi
  if [[ ${SLICER_OUTDOOR:-true} == true ]]; then slicer_roles+=(rtk); fi
  slicer_roles+=(navigation)
  for slicer_role in "${slicer_roles[@]}"; do
    env XDG_RUNTIME_DIR="$slicer_trial" "$slicer_candidate/service/run_unit" "$slicer_role" \
      >"$slicer_trial/$slicer_role.log" 2>&1 &
    slicer_pids+=("$!")
  done
  printf '候选组件日志 %s\n' "$slicer_trial"
  wait -n
)
```

候选组件沿用车端 `field.env`、雷达就绪检查和底盘急停标记。终端 A 保持运行。终端 B 从同一封存目录加载 ROS，先让底盘进入 Hold，再核对接口、传感器和控制链。

```bash
slicer_dev=/home/ugv/workspace/slicer-navigation-next-bt-motion-20261130
slicer_candidate="$slicer_dev/releases/$(git -C "$slicer_dev" rev-parse HEAD)"
unset CMAKE_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH ROS_HOSTNAME LD_LIBRARY_PATH
source "$slicer_candidate/install/setup.bash"
export ROS_MASTER_URI=http://localhost:11311 ROS_IP=127.0.0.1
timeout 12s rosrun slicer_bringup quiesce_node.py || exit 1
rospack find slicer_interfaces
rosnode list
rosparam get /slicer_base_driver/mock
rosparam get /ugv/motion
for slicer_action in /ugv/base/go /ugv/base/turn /ugv/navigate_direct /ugv/navigate /ugv/calibrate_rtk; do
  slicer_type=$(rostopic type "$slicer_action/goal") || exit 1
  printf '%s ' "$slicer_action"
  rosmsg md5 "$slicer_type"
done
rostopic info /ugv/internal/body_velocity
rosservice info /ugv/internal/nav_authority
timeout 3s rosrun tf tf_echo map base_link
timeout 3s rosrun tf tf_echo odom base_link
rostopic echo -n1 /ugv/status
rostopic echo -n1 /ugv/internal/body_velocity/twist
rostopic echo -n1 /ugv/internal/move_base/local_costmap/costmap/header
rostopic echo -n1 /lio/odom/header
fuser -v /dev/c30d
```

确认消息来自候选安装，同一张 ROS 图上只有一套 driver 与 Mux，`mock=false`，设备由该 driver 独占。确认 `base_online`、`hold`、`stop_valid`、`stopped` 和 `pose_valid` 为真，速度源为 `zero`、最终输出全零。检查两条 TF、LIO 和局部地图持续更新。角度和位移容差见 [BT 接口](BT_MOTION_INTERFACE.md)。

联合候选无配置覆盖时使用三帧确认、普通减速 0.70 m/s²、软减速 0.30 m/s² 和近障硬停 0.40 m。若 `field.env` 选了 `SLICER_MOTION_CONFIG`，以运行中的 `/ugv/motion` 记录实际配置。候选通过本节的独立启动入口实车试测。托管版一键启动的软件验收用 `python3 -m unittest discover -s tests -p test_field_ui_launcher.py`，已安装并指向稳定发布的车端用 `./current/run ui` 核对实车启动。

## B. 操作者在场时逐项试车

终端 B 确认安全、实体急停已解除以及雷达前后均已观测。下列各步逐条运行，每次读新鲜 `/ugv/status` 及终态后再发送下一步。记录时另开终端，加载同一发布环境并从下一节选取命令。

```bash
rosservice call /ugv/control/release '{}'
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 15 go 0.30 0.15
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 15 go -0.30 0.15
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 15 turn 45
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 15 turn -45
```

对照卷尺或场地标线及外部角度，核对前进、实际倒车、顺时针和逆时针。每个成功结果检查 `SUCCEEDED`、`code=0`、`stop_valid`、`stopped`。

将 `slicer_target_x`、`slicer_target_y` 设为实际地图核准的短目标坐标。先验证直达，再在通道中摆放雷达可稳定探测的障碍，重新选择处于障碍后方的近目标，验证 `BLOCKED=15` 且已实测停稳。在侧边留出可观测通道时，用 `local` 对照规划绕行。再跑一次直达，行进中按 Ctrl+C，核对取消终态和停车。

```bash
read -rp '输入已核准的 map x y（米） ' slicer_target_x slicer_target_y
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 20 direct "$slicer_target_x" "$slicer_target_y"
/usr/bin/python3 "$slicer_candidate/docs/examples/navigate.py" --timeout 30 local "$slicer_target_x" "$slicer_target_y"
```

普通规划导航先在空场测试连续输出，再在受控且开阔的通道对照障碍场景。录包检查 `SOFT_CAP` 对应连续速度下降，`HARD_STOP` 对应零输出，并确认近障后底盘实测停稳。直达遇阻以 `BLOCKED=15` 并实测停稳为通过。取消后先核对终态与停稳，再发送下一动作。60 m 先在隔离 ROS 用 `tests/check_long_range_ros.py` 核对正向和 45° 对角路径及取消停稳，现场长距离行驶单独记录。

室外 `SLICER_OUTDOOR=true` 且 `/ugv/status` 显示新鲜合格 RTK 后，先标记本次起始位置和朝向。使用待配准会话执行下面的独立配准，检查出行、停稳、倒车返程、恢复朝向、停稳和当前配准版本。可用前方有可见障碍而侧方有清晰短直廊的场景复测选廊，再以 Ctrl+C 验证取消。已配准会话中的重复调用只验证幂等复用。

```bash
/usr/bin/python3 "$slicer_candidate/docs/examples/bt_motion.py" --timeout 120 calibrate
```

首次 WGS84 兜底另开待配准会话。让操作者执行回退章的取消与停稳步骤，在终端 A 退出候选后，重新运行 A 节并完成静止检查。核对 `/ugv/status.transform_version=0` 并在现场放行后，用核准的地理目标派发 WGS84。

```bash
read -rp '输入现场目的地纬度 经度（十进制度） ' slicer_latitude slicer_longitude
/usr/bin/python3 "$slicer_candidate/docs/examples/navigate.py" --timeout 120 wgs84 "$slicer_latitude" "$slicer_longitude"
```

## C. 录包与记录

按需用 `rostopic info` 确认预计话题，动作前开始录包，实测停稳后 Ctrl+C 保存。返程降级和障碍注入优先用隔离 ROS 复现，再选择可控现场工况。

```bash
mkdir -p "$HOME/.local/share/slicer/field-data"
rosbag record -O "$HOME/.local/share/slicer/field-data/bt-motion-$(date +%Y%m%d-%H%M%S).bag" \
  -e '^/ugv/(base/(go|turn)|navigate|navigate_direct|calibrate_rtk)/(goal|cancel|feedback|result)$|^/ugv/(status|internal/(nav_velocity|base_status|body_velocity|driver_status|mcu_feedback|move_base/.*))$|^/(odom|tf|tf_static|lio/odom|scan|gnss/fix|gnss/fix_quality)$'
```

| 项目 | Goal 与坐标 / 起始位姿 | Action 状态、code、停车位 | 外部实测 / ROS 误差 | 地图、Guard、反馈与录像时间 |
| --- | --- | --- | --- | --- |
| 直行 + / −、转向 + / − | | | | |
| 直达、遇阻、规划绕行、途中取消 | | | | |
| 独立配准、受阻选廊、取消、首次 WGS84 | | | | |

## D. 回退到稳定发布

终端 B 停止现场目标源，执行取消和 Hold。候选中收到停车确认后，在终端 A 按 Ctrl+C 并等待退出。若确认失败，先使用人工停车入口并查明状态。

```bash
timeout 12s rosrun slicer_bringup quiesce_node.py
```

候选已退出后，在独立终端检查端口和设备都已释放，再启动 A 节记录的稳定发布。确认下方打印的发布与当时的记录一致，再在同一发布下打开 UI 或 BT。

```bash
slicer_repo=/home/ugv/workspace/slicer-navigation-next
slicer_stable=$(readlink -f "$slicer_repo/current")
printf '恢复稳定发布 %s\n' "$slicer_stable"
test -x "$slicer_stable/run" || exit 1
test -z "$(ss -H -ltn 'sport = :11311')" || exit 1
if fuser /dev/c30d >/dev/null 2>&1; then echo 'C30D 仍被占用'; exit 1; fi
"$slicer_stable/run" service start base && "$slicer_stable/run"
"$slicer_stable/run" service status
```

## 隔离 ROS 软件复测

工作区构建完成后，从候选安装加载环境。在仅本机回环通信的独立 ROS Master 使用模拟 driver。同一套测试分别复测首次 WGS84 和独立配准时，每次重启这组模拟节点，确保开始时配准版本为零。终端一启动模拟栈。

```bash
cd /home/ugv/workspace/slicer-navigation-next-bt-motion-20261130
unset CMAKE_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH ROS_HOSTNAME LD_LIBRARY_PATH
source install/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:12130 ROS_IP=127.0.0.1
export ROS_HOME=$(mktemp -d /tmp/slicer-bt-ros.XXXXXXXX)
test -z "$(ss -H -ltn 'sport = :12130')" || exit 1
roslaunch -p 12130 slicer_bringup ugv.launch driver_mock:=true hardware_enabled:=false \
  enable_geographic:=true enable_gnss_fusion:=true
```

终端二加载同一安装及回环地址。按待验证场景选一条测试，每次启动新的模拟实例。`check_bt_motion_ros.py` 经真实 Action 执行器、Mux 和 Guard 使用模拟底盘及传感器，行程和角度属于软件验证。

```bash
cd /home/ugv/workspace/slicer-navigation-next-bt-motion-20261130
unset CMAKE_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH ROS_HOSTNAME LD_LIBRARY_PATH
source install/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:12130 ROS_IP=127.0.0.1
/usr/bin/python3 tests/check_bt_motion_ros.py
/usr/bin/python3 tests/check_geographic_ros.py --standalone
/usr/bin/python3 tests/check_geographic_ros.py
/usr/bin/python3 tests/check_geographic_ros.py --return-rtk-loss
```
