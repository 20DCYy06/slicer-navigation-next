# 断流和补帧分开验证

使用车上 Noetic robot_localization 2.7.7 和相同时间戳。原始五包由上层 collect.py 与 ekf_data.py 分别导出车体反馈、LIO、轮速和 map 轨迹。时间轴按各包起点归零。两段最长的历史记录未建立地理对齐，见 alignment.log。12 月 13 日 08:00:11 的原车版本是 e03043b，不能把它的任务表现当作 394c859。

1. [原生滤波库](velocity_replay.cpp)和 [compare.py](compare.py) 以测量时序比较 vₓ、全轮速、实测 MCU 转速与 vᵧ 约束、仅 MCU 转速、全 MCU 五组。只用新鲜的 LIO 做差分，不重现补发。五份 2026*.json 的 healthy 按 5 s 不重叠窗口记录位移差中位与 P95（m）、绝对转角差中位与 P95（°）。参考是同段 LIO 相对变换。总共 276 段。08:00:11 的 54 段静态起转样本中轮速积分与 LIO 转角比中位 1.60，车体角速度积分为 1.00。采用后者与弱侧速约束后，正常行驶 82 段位移差 P95 从 1.85 cm 增至 2.27 cm，转角从 0.83° 增至 0.98°。保留这项代价。
2. [成对 ROS 重放](matched.launch)每次从长延迟前 6 s 启动两个真实 EKF。按录包接收时间发送轮速、首次出现的 MCU tick 和 LIO 运动增量，使用安装后的 driver_node、lio_projector 消息构造，保留消息时间戳和原有 LIO 差分中点。仅用已抵达的数据。输出采用平移与航向相对变化消除起始坐标差，不接 GNSS、控制器或底盘。结果见 [gaps.json](gaps.json)。measurement 为自身相对位移长度、相对航向、相对 LIO 的平移差模长及带符号航向差，用 m 与 °。窗口从上次 LIO 采样前 0.1 s 至恢复新鲜接收后 0.5 s。catch_up 按接收顺序记录补发期相邻输出最大间隔、最大消息年龄、最大平移跳变和角度跳变。LIO 是事后参照，实际轨迹没有独立真值。
3. 组名 recorded 使用原始接收顺序与 2.5 s 历史。stock 为 394c859，candidate 为 d3d0654。字段 recorded 是历史原车 map。recent 和 within 仅在回放入口将超龄的全局速度增量分别排除在 0.5 和 2.0 s 之外，原始轨迹保留。long 只把两套历史改到 15 s。所有组除这两项因素外共用输入。原始补发延迟可达 12.3 s。按[上游处理](https://github.com/cra-ros-pkg/robot_localization/blob/2.7.7/src/ros_filter.cpp#L2944-L2985)，回滚历史不足时滤波器会退至当前最旧的状态，仍然会融合超出历史的旧观测。第二和第三段复现该告警。第一段补发时轮速已为零，补发后候选相邻 map 估计跳动 43 cm。
4. 复跑用 R/stable/localization，R/stable/logs/offline-tools.json 中 ekfBuild 后运行 LD_LIBRARY_PATH=/opt/ros/noetic/lib python3 compare.py；在私有网络、无真实设备的命名空间内使用 causalRun 分组执行 ros_compare.py，每个原生窗口单独启动主节点。可绑定 base-long.yaml 与 candidate-long.yaml。已有 result.json 则跳过。最后 python3 delivery.py 汇总。禁在车载 ROS Master 重放。这里均为旧数据输入，无车载 FAST-LIO 在线负载。

## 12 月 15 日 11:50 的保留项

dual-raw 和 dual-fresh 同时运行四个滤波实例，复用了实际 project 回调。用录下的 /lio/odom 还原已投影的平面样本，安装与原点转换设为恒等，单独检验增量和绝对位姿发布。dual-raw 以 d3d0654 的投影实现喂两组滤波器，dual-fresh 把投影实现替换为 7a7565e 的源码，其余输入不变。此时 stock 只表示 EKF 配置，组合基线应读 dual-raw 的 stock，组合候选读 dual-fresh 的 candidate。按 ros_compare.py 的 projected 模式复跑时，需绑定对应版本的 lio_projector.py。sent.L 是投影回调调用数。

| 断流 | 原版全局位移差 / 转角差 | 仅新增反馈 | 反馈及新鲜投影 | 局部最大单步跳动，新增反馈后再加新鲜投影 |
| --- | --- | --- | --- | --- |
| 7.80 s | 46.5 cm / 2.46° | 46.3 cm / 0.37° | 5.6 cm / 0.42° | 48.3 → 2.6 cm |
| 12.21 s | 72.1 cm / 29.00° | 49.2 cm / 0.17° | 6.6 cm / 0.72° | 50.7 → 6.2 cm |
| 9.87 s | 34.6 cm / 22.58° | 40.0 cm / 3.47° | 2.0 cm / 2.77° | 53.6 → 4.1 cm |

附加压力测试把第二段 LIO 接收延后到 18 s 再以最高约 33 Hz 补发，保留原数据、不提前任何一帧。属于合成延迟。overflow-long 的 15 s 历史仍多出约 42 cm，overflow-within 仅限全局输入有局部跳动 52 cm。overflow-fresh 全局差 4.4 cm / 0.24°，局部跳动约 4 cm。只做新鲜投影而缺少 MCU 时转角差 77°，两项应组合考察。未处理两路同时失效后的位姿可信度，未据此放松停车。

保留原始 FAST-LIO 和 /Odometry，投影沿用同一会话原点。迟到超过已有 Guard 的 0.5 s 要求的投影不送两套 EKF，地理配准也不会拿到这些晚到姿态。首个新鲜姿态与旧姿态跨长间断时不作速度差分。正常输入的既有 2.5 s EKF 历史可继续支持 GNSS。拒绝只扩大历史长度。完整录包加入新反馈来源。位置误差绝对真值、实车在线负载、对齐过程和动态障碍仍须单独验证。

## 12 月 16 日 · 位置和定向分开检验

第一部分为[固定输入与合成机制](../outdoor/README.md)，没有记录到 12 月 15 日 68 m 异常的起因。第二部分使用 12 月 5 日三包正常轨迹。对照没有接入实车。

- [geo_inputs.py](geo_inputs.py) 只读 navigation.bag，选择相同的时间戳、协方差和观测，按消息源时间稳定排序，取每个新鲜 MCU tick 的第一帧。第一次已录全局输出为姿态初值，使用其平面位置协方差和独立航向方差。之后以原生 Noetic 滤波库 [geo_replay.cpp](geo_replay.cpp) 的预测与同时刻录下的全局输出比差。body=1 表示另接新鲜 MCU 角速度和横向弱约束。没有重现 ROS 乱序到达、回滚、样本过期、未录初值跨项或执行偏航后会产生的新观测。结果是对原轨迹的偏离，不能解释为绝对定位精度。
- 第一个满足以下条件的整秒为每包计量起点。至少经过 5 s，后续 5 s 至少有 45 条位置和 30 条定向，首末 GNSS XY 直距至少 1.5 m，包尾还够 16 s。[13:21:33](geo-132133.csv)、[13:33:27](geo-133327.csv)、[14:04:53](geo-140453.csv) 分别为 5、12、9 s。保留全部输入时原生位置门限 5，航向门限默认或 5，三包均未触发位置或航向拒绝。增加 MCU 后，位置差 P95 分别为 1.83、3.36、1.57 cm，航向差为 1.36°、2.39°、1.09°，与未加 MCU 接近。
- recorded 为无故障注入。其它行是合成扰动，位置和航向在各自的融合输入端处理，不回算杆臂。one 仅首个航向加 179°，wrong_only 连续 12 s，loss_only 仅缺 10 s 位置，short_pair 错航向和位置缺失各 5 s，long_pair 错航向 12 s 且最初 10 s 缺位置。first_admitted_s 为首次放入受扰航向的相对时间，−1 表示没有。拒绝数统计整个过程，包含恢复后的真实观测。
- 试验中仅将原生 pose1_rejection_threshold 设为与 XY 相同的 5。增加 MCU 的短组合中，位置差峰值由 3.50、3.68、3.67 m 降至 0.132、0.085、0.085 m。长组合在 6.37～6.42 s 又接受了反向观测。其中第一包位置差峰值 11.15 → 15.05 m，拒绝位置数 851 → 1511。第二包从 9.35 降为 6.20 m，第三包从 10.31 降为 5.88 m。达到门限所需的绝对角差随预测不确定度增长，不能把拒绝初期错误等同于长期可靠。保留原生参数，不接入这个单独改动。
- 复现时从 R/stable/localization 运行 geo_inputs.py，传入三个包路径。再运行 R/stable/logs/offline-tools.json 的 geoReplay 编译命令和 geo_replay 起点秒数，重定向该包提取的 geo-20261205T*.txt 到标准输入。原始数据不进 Git。无 ROS 节点，代码仅在离线环境读文件。
