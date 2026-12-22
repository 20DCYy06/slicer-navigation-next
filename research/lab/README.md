# 自贡控制超时，实验室重放

## 原车证据

用任务发送至结果的录包接收窗口，共 43 单和 18,853 条 TEB 候选。按两条可视化路径的 seq 配对，再找同次的最近命令，收到匹配路径的有 18,840 条。录包接收时间减控制命令的计算前时间戳，超过 250 ms 的有 702 条，分布于 10 单。未找到任何同时间戳转发，698 条在计算前的最近状态为零速源。接收延迟包含排队，不能全部认作优化时间。A04、B26 整单过时。B13、B21 超时却没有上述过期命令。见 [逐单记录](evidence/actions.csv)，code 和 internal_m 是接口结果，不能代替实物到点。

现场 B25、B26 的峰值分别是 25.98、29.18 米，均达到 501 个姿态。局部输入前缀仅约 2.4 米。原生 TEB 0.9.1 [根据局部终点位移和角差决定是否沿用上一条带](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/optimal_planner.cpp#L212-L249)，[离散时限制时间间隔数](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/timed_elastic_band.cpp#L211-L245)。500 个间隔可有 501 个姿态。人工重发很近目标后曾恢复移动，因果关系要单独验证。

## 离线对照

[固定输入的十段对照](evidence/contrast.csv) 每种 2,868 次求解。使用发布的局部首姿态、参考路径和计算前最近的一帧 odom 与局部代价图，越过 250、400 ms 的输入分别剔除。没有内部优化器精确快照、失败调用或控制器锁等待。每个窗口从空历史开始，随后固定观测，仅复用对应策略自己的内部轨迹。不能据此评价新路线能否通行。

|原生重初始化距离|最大姿态数|原始 vx 小于 −0.01 的次数|B25 前 17 秒峰值长度|该段求解 P95|
|---|---:|---:|---:|---:|
|1.0 m，原版|241|4|8.26 m|287.49 ms|
|0.10 m，候选|89|11|4.51 m|51.98 ms|
|0，逐次重置|69|94|3.19 m|59.54 ms|

原始负速只做诊断，实车有前向限制。主机负载未隔离。B25 取到 146 条中的 144 条。B36 实车 454 个姿态，重放基线仅 30 个，候选反增到 61 个，输入间断最长 4.325 秒。正常 A05 也从 30 增到 54。缩短复用距离仍是候选。固定输入、去障等消融只在离线执行。

## 复现入口

需要 Noetic、TEB 0.9.1、原场次 ROS 消息和已封口录包。在本目录打开单独终端，使用新输出目录，不与已保存的实验混写。

```bash
ws=$HOME/workspace
q=$ws/data/field-1219
d=$ws/data/slicer-lab-20261222/teb-repro
source "$ws/field-1219-b2/release/install/setup.bash"
export ROS_MASTER_URI=http://127.0.0.1:1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 series.py "$q" "$d" --resume
python3 series.py "$q" "$d" B25 B26 A03 B17 B36 B06 B30 B27 B03 B04 A05 --frames --resume
bash build.sh "$d/replay"
python3 reproduce.py "$q" "$d"
```

resume 和 reproduce 仅复用同版、同输入的完整输出。换代码、二进制或数据时请用新目录。中间二进制按小端读取。未存原始任务坐标到版本库。

## 隔离验证

`stage.py base` 或 `stage.py refresh` 从哈希核验后的私有 B2 复制到全新目录，已存在时拒绝覆盖。两个副本都关闭本实验不用的地理输入。唯一规划差别是 force_reinit_new_goal_dist。未改 Guard、速度期限、实际车体或接管路径。`bash mock.sh refresh across` 复用 autonomy-20261214 的 bench，使用无硬件的独立网络和进程空间。两版单次静态挡板绕行均在模拟中停稳。原版及候选分别为 27.15、27.41 秒，独立几何采样的两套外廓并集最小间距为 24.4、25.4 cm，均中停一次。该场景未显示效率收益。样本很少，不能据此得出实车安全结论。

现场只用对应实验副本原有 run 入口。check 仅查询，b 临时交接并启动 Hold 和录包，status 查实时状态，hold 驻车，restore 停录并交回原服务。恢复后需核实原 Hold 状态。全部现场动作均须有现场看护，不能自动续发上次任务。

## 实验室数据复核

针对已封口、顺序发送的 map 位置任务，把控制台真实发出的坐标依次写入场次目录的 supplied.csv。列为 label,frame,x_m,y_m,timeout_s,semantics，frame 取 map，semantics 取 position。客户端可能在录包节点成功连接 goal 发布者之前已经发完首条消息，使用结果内的 goal_id.stamp 作发点时刻，并检查内部目标。严禁按实际停车位置反推目标。

在上述 ROS1 环境中运行 `python3 lab_run.py 场次目录 工具目录`，然后 `python3 departure.py 场次目录 场次目录/offline/departure.csv`。工具目录是原评估树 audit/stable/field17 的本地快照，events.py、inputs.py、runs.py 的校验值见 field-tools.sha256，另存于本轮私有目录 offline/tools。特别注意 runs.py 在旧树尚未纳入 Git，异机备份应带上此快照。scan_view.py 加封口包路径可生成最后半秒的车体系投影，无路径时只订阅当前 ROS master，请先确认使用研究隔离端口。横向线间隔为 10 厘米，不能依此保证净空。

### 纸箱换侧的独立复算

同场次 L04 右绕，L05 回程，Hold 下移箱，L06 改走左侧。见[轨迹图](evidence/corridor.png)和[数表](evidence/corridor.csv)。发点用公共结果的 goal_id.stamp，轨迹为 map 内估计，首条路线为录包中最早收到的 GlobalPlanner/plan。首次运动以底盘测得线速超过 0.02 m/s 或角速超过 0.05 rad/s 计。L06 两者相对发点为 0.046 和 0.497 秒。在原出发方向 2.5 m 截面，L04、L06 车体坐标系原点横向位置分别为右 0.625 和左 0.784 m。无独立定位真值，不能把轨迹画面当卷尺。

用 L04 的实走姿态在 x 属于 [1.5,3.5] m 范围构成以原车体采样的足迹并集。以此为固定参照，复算各次发点前 5 秒的扫描终点及最新两级地图的致命格中心。扫描位姿受采集时间和接收时间双重约束。L04 在事后选定的通路内曾有 21/50 帧命中，最后 2.33 秒未再出现。L05 为 0/50。L06 在过去走过的位置 50/50 帧命中，全局和局部图分别有 4、18 个格心落在其中。把参照区向内收 5 cm 做误差敏感性分析后仍为 50/50 帧。此操作只用于统计，实车外形未改。尚不能认定所有命中属于纸箱，也不能从静止移箱推断行驶中突然受阻时的行为。

从已完成 lab_run.py 的场次运行以下命令。前两次提取依赖 ROS1 和该版本消息，后两个程序只需 Python 3、NumPy 和绘图用 Matplotlib。npz 只含原始数值及文本，无 pickle。每组时序前两列一般为接收与源时间，request 为发点、结果、目标 x 和 y、结果码、车端残差。局部图仅保留致命和未知两种掩码。局部图和全局图按各自原始坐标系裁取，没有缩放。原包保留，样本不能替代点云和完整地图。

```bash
e=$ws/data/slicer-lab-20261222
mkdir -p "$e/scene"
python3 extract_scene.py "$e/runs/20261222T142750.310701Z" "$e/scene/air.npz" --bounds -1 -1.4 3.8 1.4
python3 extract_scene.py "$e/runs/20261222T143623.936868Z" "$e/scene/corridor.npz"
python3 corridor.py "$e/scene/corridor.npz" "$e/scene/check.csv"
cmp "$e/scene/check.csv" evidence/corridor.csv
python3 plot_corridor.py "$e/scene/corridor.npz" "$e/scene/check.png" --font /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc
```

## 12 月 22 日续查，先分清哪一层没有运动

### 方向与控制延迟

[逐任务方向](evidence/directions.csv)覆盖自贡所有任务及实验室六单。时差大于 0.2 s 即断开，同一段超过 0.5 s 的零速另列[中断片段](evidence/episodes.csv)。这里的零速指已通过本车 TEB 插件包装的线速度与角速度均为零，不能据此判定硬件或 Guard 故障。

自贡 18,840 条成对记录中，759 条全零都对应第一步朝后，其中 585 条的局部终点也在身后。另外 5 条轨迹首步向后，但包装输出仍有旋转等分量。原生首步正负号来自[两点位移和车头方向的投影](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/optimal_planner.cpp#L1059-L1129)。车端未改默认一步前瞻，非全向。见 [本车插件](../../src/slicer_navigation/plugins/native_teb_planner.cpp)，低于 −0.01 m/s 会导致 valid 失败且清零，微小负速归零可保留转向。未录原生 dt 和过滤前速度，能从几何复核符号，不能逐帧还原原生速度。

B13、B28 两段、B35 共 4 次持续 14.89 至 15.00 秒，结束约 0.1 秒后日志都出现控制失败。这四段中最大接收延迟 130.8 ms，未触及 250 ms。与 [move_base 1.17.3 的控制重试逻辑](https://github.com/ros-planning/navigation/blob/1.17.3/move_base/src/move_base.cpp#L909-L943)及 controller_patience=15 相符。B35 后来成功，B13、B28 任务超时。B28 首次长停的局部终点仍在前半平面。另有 1 至 2.1 秒未引发控制失败的片段。B25、B26 虽有过期输出却没有成对的此类零速。不能把两种问题合并为一个超时或统一归因于车尾保护。

### 几何审计

选择所有出现过期命令或非零结果的自贡任务，加四段对照和实验室六单。[逐单表](evidence/endpoints.csv)共 22 单 8,441 条命令。7,959 组具有足够新鲜的配对地图、odom 和轨迹，过期命令只保留到 253/702 条。时间缺口见 gap_s，不能从配对比例外推未观测帧。栅格为发起计算前最后收到的地图，不能确认与内存锁定时刻完全一致。

- 每帧用归档的 16 m、2.5 cm 代价图。每格保留未知、致命、内切膨胀、其他四类。软代价仅在判碰复算中合并，不能把该文件当新的通行地图。对上一版逐帧核验收到时间及全部优化器障碍坐标。
- 精确到给定姿态，对轴向不对称矩形与占用方格做四轴分离检查。774 例局部终点车体压格，其中 641 例中心格代价低于 253。它们是重复的目标姿态，不能算作独立碰撞。采样姿态 0 至 5 未发现矩形重叠，即使加原有每边 3 cm 余量。没有证明两个采样姿态之间或实际运动都安全。
- 原生 [TEB 检查](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/optimal_planner.cpp#L1212-L1259)从第 0 个姿态到指定下标含端点，调用 [CostmapModel 多边形边界栅格](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/costmap_model.cpp#L53-L142)。只以返回值 −1 拒绝，未知为 −2。合成回归中，一米间距的两个姿态间，单个 2.5 cm 格在 x=0.64 m 时漏掉，换到相邻格 x=0.661 m 时检出。该反例不代表实车有一米控制间距。保留独立制动和扫掠保护。
- 既有十段窗口与实验室全程的[同输入求解表](evidence/grid-replay.csv)重建了双精度分辨率、按 x 优先枚举的点障碍及原生检查失败后的[清空优化历史](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/teb_local_planner_ros.cpp#L369-L383)。自贡 2,868 条输入的峰值姿态数，原设置为 241，缩短重建距离为 89，把判碰末下标从 5 延到该版本动态参数上限 50 为 65。后者多出 64 次判碰拒绝，实验室 L06 多出连续 10 次，均在 2.14 m 以外。L06 的预测终点只有扩展余量压格。近 (4.09,0.24) 的 odom 占用在车辆靠近前消失。没有采用增加判碰范围代替恢复。没有减小车体或保护余量。
- 实验室 854 条固定输入，L04、L05、L06 原版峰值姿态 26、33、33，缩短重建距离变成 55、42、50。短程实车通过不足以证明候选优于基线。表内 raw 负速未发送。重放沿用真实姿态，即使某一周期拒绝，后续输入不随之改变。P95 是本机求解时间，混有其他离线操作，不能视为部署延迟。

### 恢复上述对照

沿用前文 q、d、e 和 ROS1 环境，空目录先执行前文命令。运行方向统计时使用新版 series.py 重新生成逐单表。下面的程序在数据目录中写入单独的压缩帧和汇总表，无需 ROS master。

```bash
z="A03 A04 A05 B03 B04 B06 B13 B16 B17 B21 B25 B26 B27 B28 B30 B36"
l="L01 L02 L03 L04 L05 L06"
python3 series.py "$q" "$d" $z --frames --resume
python3 series.py "$e" "$d" --lab --frames --resume
python3 prior_grid.py "$q" "$d" $z --resume
python3 prior_grid.py "$e" "$d" $l --lab --resume
python3 native_sanity.py "$d/replay" "$d/L06.json"
for k in $z $l; do
  "$d/replay" "$d/$k.json" "$d/$k.bin" --grids "$d/$k.grids.gz" --recorded > "$d/$k-recorded.csv"
done
python3 endpoints.py "$d" "$d/geometry" $z $l
python3 reproduce.py "$q" "$d" --grids
python3 -c 'from pathlib import Path; import audit,sys; audit.directions(Path(sys.argv[1]),Path(sys.argv[2]))' "$d" "$q"
```
