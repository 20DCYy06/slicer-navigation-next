# Slicer 异构分层导航离线原型

研究分支从现场发布 `20049633cdb3dc69e242e9b1005473dab103a5b0` 建立。此目录使用 C++17 独立构建。只用 B/C 时无需 ROS master、软件发布或底盘连接。冻结来源、实际足迹和目标语义见 [场景与数据来源](SCENE_SOURCES.md)。实验结果见 [第一阶段报告](REPORT.md)，ROS 接入及闭环计划见 [第二阶段集成方案](PHASE2.md)。

## 重现

在本目录执行。A 需要 Noetic、原发布的插件，以及本机回环接口来运行一套独立 ROS master。A 的模拟车只发布私有回放里程计并在进程内使用命令。场景重建需要 Python 的 rosbag 和 NumPy。A 另需 SciPy 和 PyYAML。绘图使用 NumPy 和 Matplotlib。

```bash
cmake -S . -B build/hse2 -DCMAKE_BUILD_TYPE=Release
cmake --build build/hse2 -j 4
(cd build/hse2 && ctest --output-on-failure)

source /opt/ros/noetic/setup.bash
/usr/bin/python3 prepare_scenes.py --out build/scenes
/usr/bin/python3 baseline.py build/scenes/* --results build/baseline
/usr/bin/python3 run_experiments.py --binary build/hse2/hse2 --scenes build/scenes \
  --baseline-results build/baseline --results build/results --repeat 20
/usr/bin/python3 plot_results.py --scenes build/scenes --results build/results --out build/plots
```

单场景可直接传入场景文件。默认一轮规划，远目标会返回经过扫掠检验的局部出口。增加 `--steps` 可以逐窗回放，每次用已到达上一末端为假设。`--only C` 单独运行 C。`--timeout-ms` 限制每窗 SE(2) 搜索时间，准备和报告生成另计。`--xy-bin`、`--headings` 和 `--window` 可以复测离散化。`--explore-unknown` 单独输出可能穿未知格的研究路线，`exploratory_goal` 和 `exploratory_exit` 不符合控制放行条件。

```bash
build/hse2/hse2 build/scenes/aisle85-frozen/scene.txt build/aisle85 --only C
build/hse2/hse2 build/scenes/aisle85-frozen/scene.txt build/aisle85-explore \
  --only C --explore-unknown
```

## 三组对照

- **A** 用发布版 Dijkstra 全局插件和 DWA 局部插件。实录优先使用发布话题记录下来的两级代价图。对合成场景按发布版分辨率和膨胀参数重建代价图。`A.csv` 是全局引导，`A_dwa.csv` 是冻结图和简化底盘产生的时序响应。两个结果分别按实测矩形复核。引导的复核使用直线和原地转向实现，DWA 复核使用原命令步长和恒曲率积分。基线只运行插件和模拟底盘，未经过正式 Action 的起步对齐、Guard、真实定位和底盘链路。
- **B** 用 2 cm 八邻域有软代价的二维搜索，通过点视线合并栅格阶梯，再以直行、倒车及原地转向实现折线。每一段及两端都按实际矩形复核。遇到失败保留折线供分析。
- **C** 用 SE(2) A* 变体。位置 5 cm、航向 32 档、行驶方向加入离散键，同一键保留最低代价的连续位姿。前进、倒车、定曲率弧线和原地转向使用差速运动学积分。换向和倒车带软代价，转向按角度计价，净距按实际矩形到原始占用方格的距离计价。连续端点当作后继的真实起点。采用加权启发式和每键单代表，完整性及最优性没有保证。

典型局部窗口为 6×6 m。目标和起点能同时放入时，窗口可以平移以容纳两者。地图经过 2D 观测重建，冻结回退用原生 5 cm 方格。矩形与每个方格用四轴分离检查，边界接触计为冲突。直线扫掠是完整扩展矩形。弧线和旋转使用包含整个时间区间的几何上界，并细分接近障碍的区间，遇到仍未证实分离的区间保守拒绝。这里对底盘只验证运动学和几何，控制速度和制动验证留给第二阶段。

全局引导按 10 cm 对原始占用面积聚合，保留占用和未知比例。全占用格阻断图，混合格保留潜在连接。八邻域 Dijkstra 的边权以米计，加入基于离障距离的有界软代价和未知代价。相邻粗格的公共边若被局部占用方格完整遮住，记为本次查询的阻断，更新全局代价场。原始观测保持原值。目标在窗内时，局部目标集合由目标容差定义。窗外时，使用窗口边缘内侧的一组候选，以局部可达性和剩余代价决定出口。输出每窗选中的出口，并对已用过的粗出口去重。部分可观测地图仍可能需要等待更多观测，足迹导致的局部不可达也需要在线实验才能确定反馈寿命。

## 输出

- 每个 `B.csv`、`C.csv` 的行给出段起始 `x,y,yaw` 及有符号弧长 `distance`、转角 `turn`，最后一行是末端位姿。失败空路径只有表头。部分导航到出口的结果有单独状态。
- `B_windows.csv`、`C_windows.csv` 记录每窗输入和选中末端、候选数、反馈阻断数量、耗时及状态。候选数是精细位置格数量。搜索实际展开了姿态状态。`C_guide.csv` 给第一窗对应的粗路径。
- `comparison.csv` 给 A/B/C 的路线、误差、扫掠和决策指标。各方法的 JSON 保留诊断和净距。未知扫掠计数按各段划分，跨方法比较时以是否接触未知和净距为主。
- `perf_samples.csv`、`perf_summary.csv` 给 Jetson 的重复运行指标。运行耗时包括规划读图后的粗场和局部状态搜索，单独排除文件读取、结果写出和事后图表。
