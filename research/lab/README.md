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

## 无法执行的倒车请求

[四单原生复算](evidence/drive-replay.csv)。在上述抽取出的 B13、B16、B21、B28 共 4,021 组输入上，每单独立启动 replay，使用 --grids 和 --check 5。warm 使用安装参数，forward 仅将 JSON 中 weight_kinematics_forward_drive 从 10 提至与 weight_kinematics_nh 相同的 1000，long 单独把 --check 5 换成 --check 50。blocked 取 v < −0.01 m/s 或 reset，matched 和 extra 分别计入与实际全零重合和不重合的条数。对齐的 575 条实车全零中，warm 命中 570 条，另多出 11 条。forward 仍有 491 次过界，原值 581 次。弃用只加大权重的方案。

[非实车闭环](evidence/escape.csv)。原 B 隔离副本 base，另两个副本只改 move_base 的 controller_patience，patience 为 3 秒，matched 为 5 秒，原值 15 秒。均保留原始 0.20 m/s、Guard、仲裁、指令有效期，完整运行安装的 ROS1 服务与假底盘。沿用原测试环境的后向缺测和滞后模型。合成雷达及里程计没有复现 MID360 的全部近场异常、漂移和动态。独立评分用两种历史车体外廓并集、轨迹采样间最大角点位移 2 mm。x8 为第 8 秒车体原点的纵向位置。等待时间按反向首步与全零输出关联估计，间隔超过 0.2 s 即另计一段，可能低估长度。

沿前方 3.6 m 位置目标，宽 1.2 m，前方 2.46 m 处在第 8 秒关门。door 两侧墙始终可见。door_memory 则在第 8 秒同时加入三面墙，刻意构造已观测空地变成死胡同的压力样本。door_reopen 和 door_delayed 分别在第 14 和 18 秒仅撤去正面挡板。没有给规划器真值地图。

* 真正进入后始终封闭，原版 67.13、68.83 秒，3 秒候选 53.72、56.28 秒，5 秒候选 57.72 秒。另有 matched-door_memory 的首条计划为空、选了后方观察点 (−0.25,−0.55)，关门时尚未入巷，完整保留但不得用于上述比较。
* 早开门时原版 24.81 秒，3 秒候选 46.05 秒，累计转动 8.73 rad。5 秒候选 24.47 秒。晚开门时原版 29.18 秒，5 秒候选 49.43 秒，累计转动 8.65 rad。提前触发已有整单重试和预转，可能在环境又变化后仍继续转向。两种改时限方案均不采用。单次样本用于找反例，不估计成功率。

复算在本目录执行。重复运行可加 REPEAT=-2。评分脚本使用原工作树 tests 中的几何函数，检查时不要连实车 ROS。回归条件仅用于实验筛选，保持停稳、到点、无接触，重复无效输出每段短于 4.2 s，重开通道时累计转动不满一整圈。

```bash
e=$HOME/workspace/data/slicer-lab-20261222
g=$PWD
python3 offline_variant.py "$e" patience
python3 offline_variant.py "$e" matched
bash mock.sh base door_memory door_reopen door_delayed
bash mock.sh patience door_memory door_reopen
bash mock.sh matched door_memory door_reopen door_delayed
cd "$e/sim/bench"
export PYTHONPATH="$g/../../tests:$PYTHONPATH"
python3 score.py base-door_memory
python3 "$g/check_escape.py" base-door_memory --assert-escape
```

最后一行预期失败。原生参数机制见 [Noetic move_base 控制失败后的重试](https://github.com/ros-planning/navigation/blob/1.17.3/move_base/src/move_base.cpp#L910-L947)。此处失败是控制器不接受首步，与服务端丢弃超龄命令要分开处理。

## 12 月 22 日实车反馈和隔离转向对照

[任务链](evidence/feedback.csv)按主机收包时刻从发点到结果截取。43 单自贡和 6 单实验室共 52,918 条底盘反馈，body_fresh 均为真，零条负向底盘输出、负向 MCU 目标或打转恢复状态。A04、B26 的全部 46 和 24 条 TEB 输出都超龄，导航速度话题均为空。保留空流，不在模型拟合时伪造零命令。B17 确认一次 32 位 MCU 微秒计数回绕，模差后最大采样间隔 80 ms。反馈新鲜标志不代表定位准确或轮胎无滑移。

[四次实际拒动期间的几何](evidence/pivot-sweep.csv)使用每帧解算开始前最近收到的局部栅格，真实 TEB 首姿态和参考路径上距离车体原点至少 0.4 m 的第一个点，无此点就取末点。共 600 帧，按最短角原地旋转，方格视为有面积的正方形，角点每移动至多 2 mm 取样，用四条分离轴判断。实装矩形与带本机局部图 3 cm 余量的矩形都未扫到未知格或致命格。没有计入尚未发生的观测、新运动、实车滑移、姿态误差。0.4 m 来自该版本全局参考点间距。B28 第一次长拒动时近处方向中位 113.5°，远处局部终点方向 81.1°。[其中四个一秒窗口](evidence/fresh.csv)，每帧冷启动仍有 36/40 次原生速度小于 −0.01。无法仅归咎于历史优化结果。复算按表内起始秒向下取整，在 replay 中设 --start、--end、--grids、--check 5、--cold。

[隔离仿真结果](evidence/pivot.csv)。所有改动以补丁保存在 candidates。编译和运行只用私有副本。严禁将此处闭环结果用于声称实车已解决。

* rebuilt 为重新编译的原版。pivot 仅当原生 TEB 通过判碰但速度过于负向、定位可用、平移速度足够低、位置目标未达且无需指定终向时，试用 [Noetic 原生 rotateToGoal](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/latched_stop_rotate_controller.cpp#L148-L197)，每周期从当前路径取方向，条件不成立即退出。转向以原生 CostmapModel 采样带边距的轮廓，另外保留 Guard 独立制动扫掠。CostmapModel 的轮廓判定不等价于面积测试。
* pivot 触发旧版 5 秒累计 120°、净平移小于 25 cm 的打转检测。旧任务层随后检查后方 30 cm 并要求退出约 28 cm。两次完整仿真分别产生 26.51、26.29 cm 的倒车指令积分。这是替换局部动作引出的反例，未发现同类真实倒车。
* arc 对短窗累计角扣除实际航向净变化，长窗原有 250° 绕圈检测覆盖小位移。仍保留旧恢复流程。持续封路少等了，但晚重开时卡在与路线相差约 40°，累积约 64 秒没有可执行的首步，三次重试仍退出。不能保留这版。
* aim 保持 arc 的监测，去掉新增对齐动作的 45° 限制，用已有停转速度判别动作是否有效。两次晚开门都到达，但比原版慢，转动总量都大于 7 rad。另有软件误判，原生控制器按角速度绝对值给出提速建议。我在碰撞回调中检查有符号变化，导致换向时极小的反向余速触发拒绝并误记作碰撞。第一次晚重开时在反馈转速低于 0.05 rad/s 后又等待了约 1.7 秒才反向起转。

### 复现

feedback.py 按单记录前 0.6 秒到结果后 0.1 秒，断点复用既有分段，换输入需换目录。每个 NPZ 的 window 是发点和结果时刻，各流前两列为收包与消息头时间，body、nav、cmd 后两列为线和角速度。mcu 依次为脚本中 MCU 的字段、四轮速度及四路 PWM、车体与轮速新鲜标志。response.py 只需 NumPy。输入根目录约定沿用上文。自贡部分运行 series.py 和 prior_grid.py 时需再带上 B35。

```bash
python3 feedback.py "$e" "$e/feedback" --lab
python3 feedback.py "$q" "$e/feedback"
python3 response.py "$e/feedback" feedback-table.csv
python3 pivot_sweep.py "$d" --out turn-audit.csv
bash build_local.sh "$e" rebuilt
bash build_local.sh "$e" pivot
bash build_local.sh "$e" aim
for variant in rebuilt pivot arc aim; do
  python3 offline_variant.py "$e" "$variant"
done
python3 turn_watch.py "$e/b-arc/release/install/lib/slicer_navigation/navigate_server.py"
bash mock.sh arc door_delayed
```

不在本仓库保存实车安装物或轨迹样本原文。上述构建依赖本机安装和原始归档，单有 Git 不能还原环境。请勿在已经生成过相同版本或同名实验的目录直接重建。

### 转向交接的反例

[全表](evidence/turn-control.csv) 在同一台 Jetson 上运行，无实物。控制流中只统计 |ω| > 0.05 rad/s 的方向变化，包括停车后的反向。late_paths 按本地路径消息戳与此前最近的候选计算起始戳相差超过 250 ms 计数，无法据此确定仲裁输出。所有用时均为单次在线运行，重复使用相同几何也会有调度和观测差异。

- signed 以有符号角速度限制转向加速。晚重开两次分别超时、37.46 s 到达，底盘指令左右换向 52、12 次。优化器给出接近零的前进速度时，对齐和跟踪可以反复争用转向。
- owned 借鉴 [Nav2 Rotation Shim](https://github.com/ros-navigation/navigation2/blob/main/nav2_rotation_shim_controller/src/nav2_rotation_shim_controller.cpp#L174-L204) 的退出角。倒车请求触发后，随当前路径转到误差不超过 22.5° 且 TEB 可接管才退出。仍用 [ROS1 原生转向](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/latched_stop_rotate_controller.cpp#L148-L197)，只在假底盘编译。晚重开两次 35.50 和 36.11 s，累计转角 6.72 和 6.60 rad，均未通过原先的转角筛查。持续封路时 95 s 超时，局部姿态从约 65 涨到 380，出现 148 条迟到路径。此单无备份倒车或仿真接触。不得据此认为方向交接有效或适合部署。指定终向时转向锁存与现有判据也未验证。
- 临时补丁顺序见 build_local.sh。signed 与 owned 按上文 aim 的顺序分别编译、拷入私有副本，再执行 mock.sh。重复场景加 REPEAT=-2，最后在 sim/bench 用 check_escape.py 收集。任何早期失败结果均保留。

### 重发任务为何仍然停住

[全部 7 对、28 个对照](evidence/history.csv)。用原始录包倒查重发首条控制计算前最后收到的 odom 局部轨迹，要求 ROS 发布序号相邻。重发首帧使用同一条参考路径、起始姿态、先前地图、里程计、原生多边形和原有前五步检查。每组在同一帧上连续算三次，不引入下一帧。前一轨迹的首末姿态均按 TEB 固定。未发布的时间间隔分别用 dt_ref=0.3 和按弧段位移、转角与速度上限估算的时长替代。后者采用 [0.9.1 初始化方式](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/timed_elastic_band.cpp#L52-L65)，重复点取 dt_ref。重建的 TEB 没有此前所有内部状态。

|任务|上个局部末点距离|两次间隔|实车首帧姿态数和指令年龄|继承姿态的首解|清空优化历史的首解|
|---|---:|---:|---:|---:|---:|
|A04|1.4 cm|35.36 s|501，841 ms|501，643 ms|28，15 ms|
|B26|15.1 cm|84.15 s|501，1,352 ms|501，1,155 ms|52，66 ms|
|B27|166.4 cm|26.51 s|27，45 ms|27，35 ms|27，37 ms|

[上游复用判断](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/optimal_planner.cpp#L236-L258) 检查的是局部末点的位置和角度。前两次继承膨胀轨迹均形成 21 至 26 m 的解，最近判碰超出第 5 步，连续三次超过 250 ms。换另一组时间估计也一样。expire 在已过期求解后调用原生 clearPlanner，下一次分别为 28 和 52 个姿态，约 17 和 66 ms。B27 接的是同样 501 点的前单，末点差已超出复用范围。它和四单实验室对照都走了原生重建分支，两组时间估计和无历史的首解形状相同。数据选择面向已知失效和新旧末点对照，未估算总体发生率。

计时在 Jetson 原生优化函数边界，和实车采集的消息端到端时延口径不同。usable 仅统计求解正常、未触发重建、优化不超过 250 ms 且没有明显倒车请求的次数。所有比较均未执行新路径，没有证明任务可达或 Guard 会放行。对初次膨胀原因、未记录的完整代价图和帧内调度不能作独立归因。

```bash
# d 为 series.py 和 prior_grid.py 产生的 teb/，other 为补充提取的 A04
python3 history_seed.py "$q" "$d/other" "$d/history" A04
python3 history_seed.py "$q" "$d" "$d/history" B26 B27
python3 history_seed.py --lab "$e" "$d" "$d/history" L02 L03 L05 L06
bash build.sh "$d/history/checker"
python3 history_compare.py "$d" history.csv
```

每项在单独文件生成后原子改名。相同二进制和输入可继续，换程序或参数应使用新输出目录。

### 上游 TEB 发散检测，暂停于首批 30 个对照

[可复核数表](evidence/upstream.csv)。私有构建固定提交 [6550639](https://github.com/rst-tu-dortmund/teb_local_planner/commit/6550639867fdc4a76444dea4a2c664cf475d0925)，与系统包同标 0.9.1，ABI 和行为有差异。分开编译并检查 ldd。使用原生 [hasDiverged](https://github.com/rst-tu-dortmund/teb_local_planner/blob/6550639867fdc4a76444dea4a2c664cf475d0925/src/optimal_planner.cpp#L1023-L1039)，依据最后一次优化的 chi²。上游 [动态参数](https://github.com/rst-tu-dortmund/teb_local_planner/blob/6550639867fdc4a76444dea4a2c664cf475d0925/cfg/TebLocalPlannerReconfigure.cfg#L427-L445) 默认关闭检测。audit 仅记录，default 打开并按缺省值 10 拒绝，ceiling 用参数允许的上限 100。拒绝时本帧无有效命令，调用 clearPlanner 使下一帧重建。未将该库接到车辆或声称完整复现 ROS 包装层。

- prior 是七个首帧，各继承前序几何后固定同一帧求解三次。field_over_250_ms 在这里是重复输入上的计数。A04 和 B26 均在第一步检测出发散，下一次分别恢复为 26 和 29 个姿态。和此前已安装库的 28、52 不能混算。
- series 是实车已完成的 L04、L05、L06 的记录输入，共 739 个时刻。仅监测时超过 10 的有 106 帧，启用拒绝后分别重置 111、88、104 次，合计 303 次。L05 首次连续区段是录包时间 8.01 至 12.71 秒。上限 100 在这三单没有触发。不可把这个统计当成实车实际停车时间，也不能据此部署 100。unusable 只计内部重置或明显倒车，晚解另列 late_solves。
- 后续五项连续输入 B25、A03、B17、B36、A05 尚未执行。每项单独完成后写 CSV，暂停标志位于私有数据的 sim/STOP。用 --summary-only 重读已完成部分，绝不求解。继续前核对源码、二进制和样本哈希，改变实验条件时应更换输出目录。

```bash
e=$HOME/workspace/data/slicer-lab-20261222
d=$e/teb
up=$e/offline/upstream
# 已有 Jetson 副本不需要重建。冷恢复时取对应源码包后调用 build_upstream.sh
# https://codeload.github.com/rst-tu-dortmund/teb_local_planner/tar.gz/6550639867fdc4a76444dea4a2c664cf475d0925
# 文件名为 6550639867fdc4a76444dea4a2c664cf475d0925.tar.gz，脚本核对 SHA-256
python3 upstream.py "$up" "$d" "$e/offline/completed.csv" --summary-only
# 仅下次恢复工作时，确认无其他作业后再移走暂停标记，去掉 --summary-only 续跑
```

[49 单 PC 样本与字段说明](WSL.md)。底盘拟合与新策略实车验证均未完成。
