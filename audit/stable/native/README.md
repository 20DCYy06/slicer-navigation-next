# 同帧局部图层对照

范围为 13 段录包的 15,519 帧 /scan，以及 600 个静态几何组合。所有帧都从记录开头按采集时间正序处理。地图不是实车当时保存的地图。每帧更新一次，不模拟发布丢帧、斜坡、动态 TF 等待和 ROS 传输延迟。运动片段只在原车当时的姿态比较。没有从录包推断换路线后的状态。

[原生 ROS1 计算](layers.cpp)调用 Noetic 的 laser_geometry、costmap_2d::ObstacleLayer、LayeredCostmap。局部 TimedObstacleLayer 在 keep_s 为 0 时委托原生插件。用 /scan 消息的 base_link 作射线原点，按该帧时间戳的里程计位姿变换端点。正无穷按原生规则改成最大量程减 0.1 mm。每帧替换静态观测以跳过消息队列。保留滚动和射线历史，不加膨胀。车体取正式配置，规划外扩 3 cm，仅用于原生清车体功能。地图均为 900 × 900，5 cm 覆盖 45 m，2.5 cm 覆盖 22.5 m。仍覆盖本机 TEB 的 16 m 评分窗口。不能把两图差异完全归于格长，滚动与有效窗口也改变。

| 配置 | 无返回处理 | 清车体 |
| --- | --- | --- |
| stock | 沿用正式局部图 | 开 |
| finite | 仅有限束 | 开 |
| split | 第一层保留原可见性并清车体，不标障。第二层只用有限束标障清障。原生取最大值 | 标障层关 |
| nofoot | 沿用正式局部图 | 关 |

## 结果

- [固定墙 5 cm](wall-phase.txt)及[2.5 cm](fine/wall-phase.txt)。始终有效的 720 束中正前方为墙，背景也有测距。固定朝向，每种车头间隙跨 25 个纵向栅格内偏移。只检查正确墙列的中央三行。5 cm 下 stock 与 finite 均在 265/600 组丢失墙格，最远 75 mm。2.5 cm 仍有 200/600，最远 50 mm。两个不清标障层的版本两种分辨率均为 0/600。外扩轮廓会清掉部分车身外的真实测距，改无穷射线处理无法单独解决。
- [历史 5 cm](coverage.json)及[2.5 cm](fine/coverage.json)。沿用 12 月 9 日原始数据分析的前、左、后近区。用格子真实面积和车体或统计区做分离轴相交测试。前板 107 s 后 128 帧、左板最后 60 帧和后板最后 131 帧均有占用，撤后板 95 s 后的 136 帧以及 117 帧空场均无相应占用。前板靠近早期 104.4 至 106.4 s，矩形区域内 9/20 帧有有限束端点。分层保留 20/20，nofoot 在 5 cm 为 10/20，在 2.5 cm 为 9/20。有限束清障可留住暂时看不见的墙面，也可能留下已移动物体，不能用这一个撤板片段推断普遍有效。
- 080011 的 4,739 帧中 5 帧端点落在车体。nofoot 下占用格与车体相交 55 → 23 帧，均有当前端点落入这些格。分层还有 3 → 2 帧来自历史。这不是实际误停率。撤板包全段的 778 → 231 帧车体重叠都在存在近回波的阶段，不可解读为撤板后的残留。室内 followup 分层 19 → 16 帧，相比 2.5 cm nofoot 仍多 12 帧。不能只追求墙面保留。

## 复跑

使用 R/stable/native 对应文件。prepare.py 从相邻 fixtures 和 observed 生成逐包 .in，跳过已完成项。仅在独立设备、网络及进程命名空间且自有 ROS Master 为 127.0.0.1:12130 时，按 R/stable/logs/offline-tools.json 中 mapbuild、replayMaps 与 fineReplay 的命令在 Noetic 编译并运行。fixed.py 首次生成 wall-phase.in，有输出后重跑给出表格。fine 目录只链接同名输入并设置 cell_size_m。map_overlap.py 在各自目录生成 JSON。C++ 只在一个包完整通过后将 .tmp 重命名为 .dat，修改设置应使用新目录。

## 12 月 15 日 · 开阔区域的全局路径

直接加载车上 Noetic 的 global_planner 1.17.3，调用 makePlan。[探针](phase.cpp)和[逐次记录](phase.csv)在同一个 20 m 方形已知全空地图中保持 10 cm 栅格。起点 x、y 各取 −0.1 mm、+0.1 mm、2.5、5、7.5 cm，角度取 0°、15°、30°、45°、−90°，直线长度 5、1.2、0.62、0.32 m。与实车相同的 Dijkstra、二次代价、方向模式与代价系数。下表为[按长度与组合汇总](phase.json)。以首末两端到沿程首个间距至少 15 / 10 cm 的点所成弦对目标方向的误差评估。横偏为路径点到直线的垂距，非车辆净距。

| use_grid_path | old_navfn_behavior | 有路 | 起步误差超过 10° | 位置目标末段误差超过 10° | 横偏 P95 | 路长比中位数 |
|---|---|---:|---:|---:|---:|---:|
| true | true | 500 | 231 | 326 | 94.3 cm | 1.187 |
| true | false | 408 | 171 | 226 | 92.1 cm | 1.115 |
| false | true | 500 | 195 | 328 | 17.4 cm | 1.177 |
| false | false | 499 | 140 | 50 | 11.9 cm | 1.004 |

原版首末连接可受[整格坐标与亚格选项](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/planner_core.cpp#L104-L135)和[八邻域回溯](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/grid_path.cpp#L46-L81)影响。位置目标即使放宽终向容差，研究基底 33db560 和正式 TEB 包装层仍按末段 10 cm 填入优化方向。原生 TEB 确实在末点[复用最终方向](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/teb_local_planner_ros.cpp#L794-L816)。整格组合有 30 条末弦逆着目标方向，最大误差 165.95°。同时关闭两项后末段不再逆向，但起步最大误差仍有 91.74°。起点 (0.05, 0.05)、方向 30°、长度 0.32 m，梯度回溯在空图失败。保留这个失败，不能用平均误差掩盖。

另把取向弦长改为 40 cm 时，梯度组合可解的 499 条中，起步超 10° 有 29 条，末段有 4 条。短于取样间距的输入以最后一个不短于 2 cm 的弦为准。仅合成路径统计，不代表闭环通过。复跑命令在 R/stable/logs/offline-tools.json 的 phaseRun 和 [analyze_phase.py](analyze_phase.py)。

## 挡板端点与索引

[proximity.cpp](proximity.cpp) 仍直接用已安装的 GlobalPlanner，换成 10 × 10 m、10 cm 已知图。构造 10 cm 厚墙，左面 x=1.0 m，末端 y=0.5 m，或改为贯通整幅地图。以正式外扩后内切半径 0.155 m、8/m、4 格范围调用原生成本函数。横纵相位、目标和代价一同保存。路径中心线每 2 mm 采样含首尾连接，无局部控制、车体或 Guard。254 为障碍，253 为内切膨胀，均禁止进入。代价小于 253 只表示目标中心通过这一项检查。

- 挡板端部 1,650 个请求，1,410 个目标在可用格。原版与仅关 use_grid_path 均返回 1,410 条，未见中心落入 253 或 254。另关 old_navfn_behavior 后漏掉 62 条，另给 32 个实际在 253 的目标出路，且 28 个目标点虽可用但路线途经 253。有整墙时三种配置均无穿墙路径，双关配置又向 60 个 253 目标给出路径。
- [全局坐标转换](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/planner_core.cpp#L195-L211)中的非旧模式扣除半个栅格。[Dijkstra](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/dijkstra.cpp#L129)调用整数 toIndex 时舍弃小数。由此重算挡板端部 1,650 个请求，修改后的索引是否可用逐一吻合原生返回结果。恢复旧坐标，保留连续回溯，再做整车仿真。不能据此断定任何一个历史事故的原因。
- 每种配置另测 4,200 个短程空图目标，全部返回路径。双关有 4 条按 15 cm 取向超过 90°。地图原点从 −10 m 改为 −5 m 后，上一节的短距失败未再出现。保留两组结果。
- [两端组合](proximity.csv.gz)与[仅关整格提取](legacy.csv.gz)可直接运行 [near_stats.py](near_stats.py) 重算[摘要](near_summary.json)。原生再跑用 R/stable/logs/offline-tools.json 的 phaseTrial。legacyTrial 把 proximity.cpp 内的 {3,0} 换成 {1}，输出改名为 legacy.csv.part。

## 位置终向的相同输入复算

使用 Noetic [TEB 0.9.1 的初始化](https://github.com/rst-tu-dortmund/teb_local_planner/blob/0.9.1/src/timed_elastic_band.cpp#L376-L438)。初始优化中，开启 global_plan_overwrite_orientation 会逐段对下一点取 atan2，包括坐标相同的相邻点。[旧坐标模式](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/planner_core.cpp#L375-L390)在回溯终点后追加真目标，[调用处](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/planner_core.cpp#L300-L318)再追加一次。关闭覆盖时使用[全局规划器的原生方向](https://github.com/ros-planning/navigation/blob/1.17.3/global_planner/src/orientation_filter.cpp#L107-L120)，窗口沿用 2。只改变初始化。包装器对无终向请求的末向选择是另一个变量。

[输入](terminal.in.gz)来自 trip、same2、look1、yaw1、yaw2、ref2 各段。用 [terminal_inputs.py](terminal_inputs.py) 选出收到计划时已收到的位姿和速度，原点偏差不超过 20 cm，整段长度小于 2.39 m，距目标超过 20 cm，去掉同一段中位姿速度四舍五入到 0.01 后相同的记录。237 行并非独立任务。每组全都用[同一份参数](terminal.yaml)与本机 TebOptimalPlanner，全程不使用未来反馈。未重建障碍、历史优化、TF 插值和裁剪。仅检验冷启动中末向与路径点的影响。未做限幅，vx 不是车轮指令。原始行顺序为案例、相对秒、x、y、偏航、v、w、点数、坐标对。

- [terminal_variants.py](terminal_variants.py) 生成四种轨迹。[terminal.cpp](terminal.cpp) 比较原有 10 cm 取向 last、首尾方向 prefix 和车体到目标方向 robot。R/stable/native 中保留构建产物。在无设备隔离目录加载 terminal.yaml 到 /TebLocalPlannerROS 后运行，输入为工作目录内的 terminal.in，输出 terminal.csv.part。命令存于 offline-tools.json 的 terminalCmd、terminalVariants 和 terminalInherit。
- [开启覆盖](terminal.csv.gz) 和 [沿用方向](terminal-inherit.csv.gz) 各 2844 次。每组 237 行，均成功求出解。开启覆盖、原始路径下 last、prefix、robot 依次 19、20、20 个 vx < −0.01 m/s，分别有 41 行 vx < 0.0175 m/s，不能把求解成功当作新运动。41 行全部来自两个失败的绕楼第三段。关闭覆盖用 last 仍有 21 个 vx < −0.01，尚无脱困证据。
- 按 last 统计的转角中位数，原始 3.718、仅去重 2.969、原始路径沿用全局方向 1.082 rad。原始与沿用方向的规划弧长比中位数 1.146 与 1.032，优化出的时长中位数 6.435 与 3.835 s，均不代表真实耗时。exact、outer 删掉拐点，可能穿过原障碍，不上车。另以同机真实插件闭环核对。

## 回程为什么走外侧

[同一张图的原生 Dijkstra](route_cost.cpp)使用 trace4、trace5 共 105 次规划前的完整主图，手动输入当时的起点与目标。原样复算 105/105 与发布路径坐标逐点吻合。按原始软代价反推唯一离散距离，用 Noetic InflationLayer::computeCost 换算新值，原参数重算每个字节一致。所有对照保持 253、254、255 及其位置不变。舍弃初次把主图当裸图全量再膨胀的做法，它会把规划器边框和滚动历史再膨胀，改写硬代价及未知。

10 cm 图[距离向上取整](https://github.com/ros-planning/navigation/blob/1.17.3/costmap_2d/src/costmap_2d.cpp#L181-L185)，配置 0.32 m 会产生至 4 格的软代价，0.30 m 截到 3 格。前者导致 85 cm 过道两侧同时累积代价。取出发时 x<0.8 的去程及 x>3.9 的返程规划，用整个通道区间 1<x<3.64 的 y 判定。去程各组均 6/6 走通道，返程冻结图 0/10，缩到 3 格和仅加大衰减系数均为 8/10。两次返程首帧长度 5.617→4.768、5.538→4.874 m。余下两帧已经向外侧行驶。这些是两个会话的相邻帧，不能算十次独立任务。优先试 0.30，保留近处权重和局部防护。真实动态更新、不同宽度和新障碍须用闭环检查。

[输入](frozen-routes.tar.gz)解到独立实验目录的 bench，编译与运行见 R/stable/logs/offline-tools.json 的 routeCostCmd，输出 [CSV](route_cost.csv.gz) 保留相对路径。在相邻 native 目录用 [route_read.py](route_read.py) 得到[汇总](route_side.json)。含 solver 的 CSV 由 [capture.py](../bench/preview/capture.py) 生成，列为时间 ns、路径检查位置、输出有效标志、求解线速与角速、跟踪点 x/y。只作取证。

## 12 月 16 日 · 把转偏前与转偏后的观测分开

[terminal_direction.py](terminal_direction.py) 在本目录用归档的三份压缩文件逐行核对案例和时间。按收到规划时的车体朝向对目标向量做点积。237 个样本中，目标在前且至少 40 cm 有 179 行，更近但仍在前有 17 行，目标在后有 41 行。最后一组全在 40 cm 以内，来自 trip 与 look1 的绕楼第三段。下表均为同一批路径和原生 TEB 冷启动。内部终向偏差是相对车体到目标连线，偏差很大也可能有转弯的合理需求。

| 初始化方向 / 位置终向 | 偏差超过 90° | 目标仍在前且 vx 低于 0.0175 | 目标在后且 vx 小于 −0.01 | 总转角中位 rad |
|---|---:|---:|---:|---:|
| 逐段覆盖 / 末端 10 cm | 79 | 0 / 196 | 19 / 41 | 3.718 |
| 逐段覆盖 / 前缀首尾 | 0 | 0 / 196 | 20 / 41 | 3.965 |
| 继承 / 末端 10 cm | 79 | 0 / 196 | 21 / 41 | 1.082 |
| 继承 / 前缀首尾 | 0 | 0 / 196 | 30 / 41 | 1.041 |

- 目标在后的 41 行各组都没有达到最小前进速度。继承方向加首尾向量使倒车请求变多。车端 TEB 包装层拒绝超过反向阈值的控制，不能靠这个改动恢复已经转偏的运动。没有开放倒车，也没有删掉路径末段。
- 假车 trip-candidate-lap/leg-3 在 14.21 s 还差 60 cm，车头朝向与目标方向差约 2°，末端 10 cm 推算方向差约 158°，首尾向量差约 6°。15.80 s 目标已在后，最近估计距离 25 cm。look1 的第三段在 14.42 s 还差 65 cm，三个角度分别约 7°、160°、2°，最近 37.7 cm。两次均未进入 20 cm 圈。这两次转偏不能只靠末端减速解释。
- 同场景也有原配置通过的反例，如 ref2-base-lap/leg-3，首次路径前后点间距小于 90 cm 时末端向量误差约 157°，后来最近估计距离 4.6 cm。不能把角度偏差直接算成失败次数。采用 333c978 作为待测组合，需检查曲线路径净距与显式终向。
