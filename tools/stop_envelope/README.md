# P1.2 制动余行程

工具只读 ROS bag。它复用 3b48553 的运动配置、Guard、Mux 和 Driver。已有六次导航停车用于定位误差来源，实车制动包络仍待开阔地试验。生产导航的限速和到点容差沿用基线。

## 六次导航的对齐结果

记录位于 ~/.local/share/slicer/indoor-dwa/A/20261202T101*/navigation.bag。四个包的发布均为 3b48553，运行中的线速上限 0.80 m/s，角速上限 1.0 rad/s。工具使用 Mux 最后一次非零后的持续零输出头戳作为起点，从 Driver 停稳状态取终点。从同一 LIO 的前后采样插值位置和航向。旧包里 Driver 状态由 /ugv/internal/base_status 转发，四包均有 MCU 遥测。

| 录包开始（本地） | 目标 | 零指令前 MCU v、w | 首次观察到 MCU 零目标延时 | Mux 发零后净位移／净转角 | 最终位置误差 |
| --- | ---: | --- | ---: | ---: | ---: |
| 02:11:56 | 1 | 0.469 m/s，−0.145 rad/s | 63 ms | 0.331 m／−0.75° | 0.155 m |
| 02:12:39 | 1 | 0.143 m/s，−0.338 rad/s | 55 ms | 0.027 m／−1.42° | 0.171 m |
| 02:14:05 | 1 | 0.131 m/s，+0.114 rad/s | 150 ms | 0.026 m／+0.12° | 0.196 m |
| 02:14:05 | 2 | 0.303 m/s，+0.621 rad/s | 90 ms | 0.173 m／+5.36° | 0.060 m |
| 02:15:56 | 1 | 0.297 m/s，−0.701 rad/s | 59 ms | 0.119 m／−6.46° | 0.067 m |
| 02:15:56 | 2 | 0.297 m/s，−0.990 rad/s | 108 ms | 0.129 m／−13.96° | 0.246 m，超差 |

02:15:56 的第二个目标，首次进入 1 m 时最近的全局路径余弧长为 1.327 m。到 Mux 发零前，从 LIO 累计约 104° 转动。末次 DWA 请求为约 0.221 m/s、−0.933 rad/s，末次 Mux 输出为 0.221 m/s、−0.809 rad/s。MCU 首次回报零目标时，车身估计仍为 0.283 m/s、−1.082 rad/s。LIO 从该遥测回报到停稳还走 0.097 m、转 −7.45°。

MCU 零目标沿的时间是主机收到新鲜遥测后的 ROS 时间。MCU tick 用于识别不同体遥测帧，轮侧 ACK 可辅助核对命令更新。旧包没有 ROS Twist 到串口发送序号的一一映射。55–150 ms 是可观测的端到端反馈间隔，含遥测轮询与发布。Mux 零到停稳确认 1.47–2.59 s，包含已有停稳观测窗口。LIO 位姿用于计算制动行程，轮侧和 MCU 速度用于核对过程。

这些停车来自不同转向、速度变化和到点状态。相近的初始线速仍出现 0.119–0.173 m 的余行程，无法据此拟合直线制动曲线或给出高速边界。

## 现场只测制动

按 [Guard 独立现场测试](../../docs/GUARD_FIELD_TEST.md) 交还串口与雷达，保持正式 current。采用同一 P2 现场安装中的 guard_field.launch、motion_c30d_v110_field.yaml 和 guard_pulse.py。这个独立入口保留激光、LIO、局部栅格、Mux、Guard、Driver、Hold 和急停。规划器不参与。运行试验时使用此次需要复现的已确认现场运动 YAML。

各终端先载入相同发布和独立 ROS 地址。底盘与雷达仅由此会话占用。启动终端使用下列入口：

    release="$HOME/workspace/slicer-navigation-next/releases/3b48553-p2-pointcloud-test"
    source "$release/install/setup.bash"
    unset ROS_HOSTNAME
    export ROS_MASTER_URI=http://127.0.0.1:15262 ROS_IP=127.0.0.1
    export SLICER_RELEASE_MANIFEST="$release/release.json"
    profile="$release/install/share/slicer_bringup/config/motion_c30d_v110_field.yaml"
    state="${XDG_STATE_HOME:-$HOME/.local/state}/slicer-field"
    mkdir -p "$state"
    roslaunch -p 15262 slicer_bringup guard_field.launch driver_mock:=false \
      outdoor:=false motion_config:="$profile" estop_marker:="$state/estop"

在开阔场地由车旁操作人控制。确认底盘在线、LIO 和局部栅格有新帧、停车确认有效、手柄急停和实体 Motor 可用。每个动作单独录包，开始录制后再解除 Hold。脉冲结束且新状态确认停稳后，再收包并开始下一次。记录地面、方向、载荷和电池状态。

    # 终端 1 在已启动的独立 Guard 会话录包。
    rosrun slicer_bringup record_run.py --guard --output "$HOME/.local/share/slicer/stop-envelope"

    # 终端 2 分次执行，每次确认停车。
    rosservice call /ugv/control/release '{}'
    rosrun slicer_bringup guard_pulse.py 0.10 0 4
    rosrun slicer_bringup guard_pulse.py 0.20 0 4
    rosrun slicer_bringup guard_pulse.py 0.35 0 4
    rosrun slicer_bringup guard_pulse.py 0.45 0 4

    # 终端 3 由现场操作人在速度反馈稳定且脉冲仍在进行时触发。
    # 此方式模拟导航撤回控制权后的直接零输出。等脉冲结束再解除 Hold。
    rosservice call /ugv/control/hold '{}'

从低档开始，按现场允许的试验速度逐档增加。每档建议重复三次，使用 MCU 目标与估计速度核对停车前是否已达到稳态。把人工 Hold 的零输出、脉冲自然结束的正常降速和 Guard 硬停分别汇总。需要对照偏航时，先在较低角速下做左右纯转，再单独补采与导航接近目标时相近的线速度和角速度组合。实地用地面标记和刻度参考物核对距离和航向。

## 离线对照

    source /opt/ros/noetic/setup.bash
    /usr/bin/python3 tools/stop_envelope/analyze.py \
      "$HOME"/.local/share/slicer/indoor-dwa/A/20261202T101*/navigation.bag > navigation-stops.csv
    /usr/bin/python3 tools/stop_envelope/analyze.py --mode pulse \
      "$HOME"/.local/share/slicer/stop-envelope/*/guard.bag > field-pulses.csv

CSV 使用相对本目标或本脉冲的秒数对齐。last_1m 取服务端首次报告直线余距不超过 1 m。global_arc_m 是同一全局路径上从当前位置最近投影到目标的余弧长，global_cross_track_m 是相应横向误差。用 local_rollout_arc_m 核对 DWA 轨迹。dwa、raw、mux、driver 和 mcu 各列取锚点前最近的同源样本，已知话题的时间年龄单列。LIO 弧长保留逐帧运动，会包含定位抖动。净位移、相对起始车头的位移分解和角位移可供交叉核对。complete 表示已有 MCU 零目标、LIO 前后覆盖和 Driver 停稳证据。

目前输出的 calibration 一律为 uncalibrated。先以相同方向、初始角速、地面和停车方法对照实测余行程、停车偏转和结束位置。取得匹配实测组后，再评估某一速度候选的停车余行程能否落在对应剩余路径与既有到点容差内。从 Mux 零输出计时的实测余行程已经包含从 Mux 到 MCU 的过程，预算另计未来规划判断到 Mux 出零的延迟。本轮只产出实测对照，暂不外推高档速度。
