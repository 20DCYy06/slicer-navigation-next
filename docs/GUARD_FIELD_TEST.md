# Guard 独立现场测试

## 启动几何基线

`feat/guard-simplification` 从 `ca7c29c` 起步，包含 `2747fd4` 的 BT 接口、`25a7d60` 的在车发布和 `potato-repair-Nav` 的规控修复。基线使用原三帧软减速、0.15 m 硬停距离及 0.04 m 释放余量。默认配置的四个运动档位共享同一组实测足迹坐标。`base_link` 是底盘运动学中心在地面的投影，雷达相对它前移 0.060 m、升高 0.115 m。RTK 杆臂、雷达安装角和雷达至机械臂相对外参沿用原值。

操作人先在车旁确认停车和实体 Motor 开关可用。用稳定版关闭常驻栈以交还串口和雷达，再开候选的独立 ROS 会话。保留 `current` 指针。

```bash
stable=/home/ugv/workspace/slicer-navigation-next/current
"$stable/run" service status
"$stable/run" service stop master
"$stable/run" service status
```

确认 `master`、`base`、`rtk`、`localization`、`navigation`、`vision` 都已停止。在候选终端执行以下命令。`release` 取自基线 worktree 内已经封存的提交。临时配置将本次线速和角速限制为 0.10 m/s 和 0.25 rad/s。

```bash
cd /home/ugv/workspace/slicer-navigation-next-guard-simplification
export release="$PWD/releases/$(git rev-parse HEAD)"
test -f "$release/release.json" && source "$release/install/setup.bash"
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://127.0.0.1:11391 ROS_IP=127.0.0.1
export SLICER_RELEASE_MANIFEST="$release/release.json"

profile="$release/install/share/slicer_bringup/config/motion_c30d_v110_field.yaml"
guard_motion=$(mktemp /tmp/slicer-guard-motion.XXXXXX.yaml)
sed -e 's/^max_linear_mps:.*/max_linear_mps: 0.10/' \
    -e 's/^max_angular_rps:.*/max_angular_rps: 0.25/' "$profile" > "$guard_motion"
state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/slicer-field"
mkdir -p "$state_dir"
roslaunch slicer_bringup guard_field.launch driver_mock:=false \
  motion_config:="$guard_motion" estop_marker:="$state_dir/estop"
```

新终端使用同一个 `release`、`setup.bash`、ROS 地址和 `SLICER_RELEASE_MANIFEST`。确认 `/scan`、`/lio/odom` 和局部栅格持续更新，`/ugv/internal/base_status` 显示底盘在线且停车确认有效。局部栅格由 `/ugv/internal/guard_costmap` 发布，`rosnode list` 中没有 `move_base` 或导航 Action 节点。定位使用本地 LIO 与 EKF。

```bash
rostopic echo -n1 /ugv/internal/base_status
rostopic info /ugv/internal/move_base/local_costmap/costmap
rosrun slicer_bringup record_run.py --guard --output "$HOME/.local/share/slicer/guard-field"
```

另开测试终端。车端状态仍为 Hold 时，由现场操作人执行 `rosservice call /ugv/control/release` 并核对 `accepted`。用 `rosservice call /ugv/control/hold` 立即输出零指令。手柄 B 为原软件急停，实体 Motor 开关可切断驱动。

## 测试指令

逐条运行，每次确认停稳后再布置下一项。速度单位为 m/s、rad/s，时长单位为秒。

| 项目 | 命令 | 观察 |
| --- | --- | --- |
| 空地前进、后退、旋转 | `rosrun slicer_bringup guard_pulse.py 0.08 0 1`，再用 `-0.08 0 1` 和 `0 0.20 1` | 请求与实际输出、运动方向、零指令及停稳 |
| 开阔地制动 | `rosrun slicer_bringup guard_pulse.py 0.10 0 4` | 实测速度稳定后，从另一终端调用 Hold。记录第一次 Mux 零输出到车体停稳的位移，前进、后退各重复至少三次。解除 Hold 后才能重跑 |
| 侧方障碍 | `rosrun slicer_bringup guard_pulse.py 0.08 0 2` | 障碍最近边从车侧实体边界外约 0.15 m 开始，保持与直行路径平行。记录是否限速、停车或正常通过 |
| 正面停车 | `rosrun slicer_bringup guard_pulse.py 0.08 0 5` | 在车头实体边界前约 0.50 m 放易见的软挡板。观察先减速还是硬停，记录首次限速、零输出和最终挡板间距 |
| 障碍旁旋转 | `rosrun slicer_bringup guard_pulse.py 0 0.20 1`，反向用 `0 -0.20 1` | 软挡板放在车角侧方，从明确大于旋转扫掠的间距开始。停稳后分次收近，分别记录左右旋转的触发和最小间距 |

空地脉冲结束时的零请求走正常减速路径。Hold 和 Guard 硬停使 Mux 立即输出零，可用于区分实际驱动制动距离。旋转再记录零输出至停止的角位移。用地面标记复核 LIO 位移和角位移，保存每次起始速度、运动方向、地面、载荷、障碍位置、零指令时间、位移和最终间距。

## 看栅格和保存数据

- RViz 固定坐标系用 `odom`。添加 Map（`/ugv/internal/move_base/local_costmap/costmap`）和 MarkerArray（`/ugv/internal/guard_sweep`）。Marker 显示观察运动、原请求和限幅后待执行指令的足迹采样轮廓，触发项为红色。
- `/ugv/internal/guard_debug` 的顶层 `requested_*` 是 Mux 请求，`output_*` 是最终下发。命名为 `output_check_*` 的字段对应送入 Guard 检查的待执行指令。`trigger` 指向触发检查，`collision` 区分 `occupied`、`unknown`、`out_of_bounds`。`distance_m` 为沿扫掠路径的平移距离，旋转另看扫掠角和边缘余量。`braking_distance_m` 是模型预算，`elapsed_ms` 是 Guard 运行时间。
- 录包终端按 Ctrl-C 封包。每次目录含 `guard.bag`、有效 `motion.yaml` 和发布 `run.json`。可用 `rostopic echo -b guard.bag -p /ugv/internal/body_velocity` 导出实际指令，用 `/lio/odom`、`/ugv/internal/wheel_odom` 及底盘驱动状态复核停车。
- 自滤沿用底盘扫描掩膜 `|x| ≤ 0.125 m`、`|y| ≤ 0.113 m` 和独立的高位臂掩膜。前缘中心带可过滤到实测实体前边界外 15 mm，侧后线缆可能落在掩膜外。旧录包中固定左后线束后，原始回波由 77/77 帧变为 0/77 帧。新基线先固定姿态录一次空场，再在已知近场位置放标靶，分别用 `rosrun slicer_bringup record_run.py --perception-snapshot` 录 8 秒并比对原始点云、过滤点云、`/scan_raw` 和 `/scan`。出现线缆回波时先检查固定位置和实际遮挡范围。
- 此入口复用已选本地 Costmap 配置。进入既有足迹清除区的目标可能已在栅格处理时被清掉。对车边异常结果，先交叉确认原始扫描、最终扫描和栅格。
- FAST-LIO 在生成导航扫描前过滤距雷达 0.30 m 内的回波。按新外参计算，正前方与雷达同高的小目标可能在距 Guard 前缘约 0.245 m 时从扫描消失。在有人看护的正面停车试验中选能持续入图的软挡板，操作人看见目标丢失就 Hold。低矮窄目标的覆盖另做停车静态测量，从远到近移动标靶，记录最后仍在 `/scan` 和局部栅格中可见的距离。

## 制动余量和回退

先从开阔地重复试验取得各速度档的最坏零指令后位移，从障碍试验取得感知到零输出的延迟及实测剩余净空。用保守停车模型覆盖零输出后位移与 `速度 × 感知到零输出的延迟`，再用固定余量补偿栅格量化、定位和测量误差。硬停生效时还需要目标在栅格上可见，实测消失的距离是决定阈值前的约束。平移比较沿扫掠路径的净空与停车预算，旋转比较可停止角度内的真实足迹扫掠。硬停参数定案需有新几何基线实测对应的录包。

完成后 Hold，确认停稳，结束录包，并在启动终端按 Ctrl-C 关闭独立节点。确认串口和雷达驱动退出后执行 `"$stable/run" service start base`，再按测试前的状态启动 `localization`、`rtk`、`navigation` 或 `vision`。稳定运行入口始终从原 `current` 读取。

## 制动扫掠候选（离线）

`feat/guard-ablation` 使用同一个 28 × 32 cm 足迹。Guard 扫掠实测速度、限幅后待发速度，以及仍可能由驱动执行的上一拍速度。实测与待发运动都非零且速度不同的时候，也检查两者间的过渡。相同轨迹只算一次。模型先按现有反应时间加一个控制周期推进，过渡轨迹在这段时间内从实测速度线性变到待发速度。随后分别将线速度和角速度制动到零。碰到占用格、未知格或地图边界时，本周期输出零。

RTK 配准回程使用 `/ugv/motion/rtk_return/min_clearance_m` 配置倒车扫掠的最小检查距离，现场模板为 0.15 m。回程会取该距离和动态制动距离的较大值。旧运动配置的 `guard_hard_stop_m` 继续作为回程配置的兼容值。

在同一实测轨迹上重放 2,098 个 Guard 周期，全部复现几何基线的原判定。下表为硬停周期数。正面窗口的几何基线还出现 127 个软限速周期。

| 场景 | 几何基线 | 制动扫掠候选 |
| --- | ---: | ---: |
| 空地 | 0 | 0 |
| 侧障 | 89 | 0 |
| 正面 | 14 | 0 |
| 障碍旁旋转 | 252 | 0 |

这是开环回放。候选只在原实测姿态上重新判断，正面窗口止于基线的停车位置。持续可见的正面障碍在 0.10 m/s 的模型里，候选于 0.041 m 净空时输出零，模型停稳净空约 0.005 m。目标进盲区且被清图后，两版在五种栅格更新相位下均出现模拟接触。

换向对照中，当前仍向前 0.10 m/s 时，倒车请求对应的本周期可执行量为向前 0.065 m/s。车后障碍只拦实际可进入其制动范围的倒车。已有前向指令尚在驱动链、LIO 一时为零时，候选仍检查前向制动扫掠。直行切换到旋转时，两条单独的停止轨迹都可避开同一近角障碍，但过渡轨迹会触碰该占用格，候选硬停。线速度先停而角速度仍存在的情况也有独立回归。

候选沿用 0.25 s 反应参数，角减速度暂用现有命令角加速度作为离线模型。实车包中局部栅格实际约每 0.40 s 发布一帧，Mux 发零到 MCU 零目标遥测的最大观测间隔约 0.15 s。遥测收到零目标和车体实际停止各有时间戳。这份实车包没有稳速时触发 Hold 的样本。候选用于离线及 Mock，实车仍用保有固定余量的几何基线，待近场目标覆盖、端到端延迟、实测制动位移和角位移及过渡响应确认后再验收。

在候选 worktree 运行：

```bash
source /opt/ros/noetic/setup.bash
bag="$HOME/.local/share/slicer/guard-field/20261201T170034.521224Z/guard.bag"
baseline=../slicer-navigation-next-guard-simplification
mkdir -p field-data/guard-physical
/usr/bin/python3 tests/check_guard_ablation.py "$baseline" . \
  > field-data/guard-physical/simulation.csv
/usr/bin/python3 tests/check_guard_field_replay.py "$bag" "$baseline" . \
  --window open:40:400 --window side:455:610 --window front:640:760 --window rotation:830:990 \
  > field-data/guard-physical/field-replay.csv 2> field-data/guard-physical/field-replay.txt
```
