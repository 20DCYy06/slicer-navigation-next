# State Lattice 入边复用核对

[英文草稿](ISSUE.md) 与 [独立回归](test.patch)、[最小修正](fix.patch) 仅供审核。建议先贡献入边回归，征询维护者是否接受取消节点级捷径。未上传、未发帖、未修改 ROS1 车端。两个 patch 在未改动的主线目录中分别通过 `git apply --check`。

核对 [main 样本](https://github.com/ros-navigation/navigation2/tree/f91333a0bea88ee2f01e9a42e82c2323b3ec7952/nav2_smac_planner)，[随后一次主线变化](https://github.com/ros-navigation/navigation2/compare/f91333a0bea88ee2f01e9a42e82c2323b3ec7952...cbf55a9b09bd40144cd9f0149a4fe8d29abfae6c) 仅涉及 nav2_route。未声称覆盖此后的提交。参考 [#5329](https://github.com/ros-navigation/navigation2/issues/5329) 的扫掠讨论、[#5996](https://github.com/ros-navigation/navigation2/issues/5996) 的 Hybrid 问题、[#6777](https://github.com/ros-navigation/navigation2/pull/6777) 的连续位置检查和 [#6664](https://github.com/ros-navigation/navigation2/pull/6664) 的最大通行代价。后两者已在被测源码中，均未消除本例。入边的问题能在相同连续终点、相同朝向、不动地图下复现。提议范围仅限 NodeLattice，保留类布局和原检查顺序。未对 Hybrid 作验证。

## 12 月 15 日主线复核

[当日获取的 5845a96](https://github.com/ros-navigation/navigation2/tree/5845a96a5773a0aeccde69944ee31e2ba5149e3a/nav2_smac_planner) 在 f91333a 之后 3 个提交只改了 Smac 的 utils.hpp。对照 GitHub 文件内容与对象散列后，单独重建 Smac 包。复用 Rolling 已装依赖及同提交的 nav2_util 几何头文件，没有宣称重建整个工作区。主线会前进，结论限于记录的提交。

[源码版本、二进制指纹、测试和寻路摘要](main-5845a96.json) 与初次结果相同。R/upstream/r1215 保留未改包 clean、测试和修正后的 src、原始库 red-tree、构建产物及 ldd 日志。red-all.xml 复现三处断言错误，validation-*.xml 的 35 项均通过。两种解析长度下的路径反例与限制也同样复现。四组关键词查重未见同终点不同入边的明确重复条目，仍需维护者判断。只保留本地草稿。

## 证据

研究目录 R 的 upstream/work 保留源码副本、日志、CTest 构建、XML、ldd 结果和对照动态库。对照树只加入新测试，修正树再应用 fix.patch。两次 test_lattice_node 二进制 SHA256 均以 59291f13 开头，实载 common 库从 13240225 变为 9bb0d1f8。使用隔离的 ARM64 Rolling，GCC 15、Release、C++20。测试实际使用的 diff 原语文件与样本源码逐字节一致。

- red-all.xml 中原 9 项通过，新增 1 项有 3 个断言失败。先直行导致曲线误放，先曲线导致直行误拒，软代价 100 继承成 0。
- green-all.xml 中 10 项通过。相邻的碰撞检查、NodeBasic、Smac Lattice 插件与 A* 分别 8、1、5、11 项通过。没有运行 Nav2 全库。
- [独立探针](astar-probe.cpp) 调用真正的 AStarAlgorithm，使用同样的单格与起终姿态。令解析长度上限为 0，原库 12 次扩展，8 个点中 1 个点落入硬格。修改后 475 次扩展，11 个点中 0 个落入硬格。限制解除至 60 格时两者均扩展 5 次、返回 57 点，未复现前述差异。保留两个条件。另一个 detour 在关闭解析扩展时两版均耗尽 20000 次预算。
- 独立几何反例仍在。修正后输出的相邻点 (19.5,23.5) 与 (20.5,24) 之间，x=20.25 时 y=23.875，仍在 (20,23) 格内部。这里只检查折线中心，真实车体更大。补丁不能给扫掠安全背书，继续保留完整验路、控制和独立制动保护。未将本实验等同于实车故障归因。

## 计算代价

同一探针依次加载原库、修正、修正、原库，依次用 `./astar-probe 60 81`。记录 createPath 本身，排除建图、建表和通信。各块每场景首轮预热后各版本合计 160 次。时间为毫秒，主机负载未锁定。

| 合成输入 | 两版扩展数 | 中位数 原→修 | P95 原→修 |
| --- | ---: | ---: | ---: |
| 空图 | 26 | 3.319 → 3.410 | 3.784 → 3.579 |
| 单岛 | 29 | 2.593 → 2.645 | 2.858 → 2.706 |
| 绕行 | 189 | 1.437 → 1.465 | 1.625 → 1.593 |

上述等扩展量场景中位数增加约 2–3%。有冲突时搜索量本身会大改。不能据此推断真实多边形车体、封闭地图或在线任务的开销。原始记录见 perf-*.csv、probe-first-*.path 和 probe-first-*.csv。复跑可在独立副本的 nav2_smac_planner/test/CMakeLists.txt 末尾添加下面两行，将探针放在 test/ 目录并按该包常规编译。测试补丁本身不依赖探针。

```cmake
add_executable(astar_probe astar-probe.cpp)
target_link_libraries(astar_probe ${library_name} ament_index_cpp::ament_index_cpp nav2_costmap_2d::nav2_costmap_2d_core rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle)
```

本机实际复用 test_a_star 的 flags.make 与 link.txt 构建一个探针二进制，切换 LD_LIBRARY_PATH 后核对 ldd。用 `./astar-probe 0 1`、`./astar-probe 60 1` 获取两套路径。标准输出依次为样本名、成功、扩展数、路径点数、硬格中心命中数与微秒，标准错误为正序路径点。

## 12 月 16 日 · 实测矩形与两种入边

通过 GitHub 获取 main 并比较，仍为 [5845a96](https://github.com/ros-navigation/navigation2/blob/5845a96a5773a0aeccde69944ee31e2ba5149e3a/nav2_smac_planner/src/node_lattice.cpp#L229-L305)。检索 NodeLattice collision、lattice cache primitive、Smac incoming collision 未发现相同最小复现，未联系上游。

原点状样例的单格不适合直接套用到矩形。改用原语 3 直行与 13 右弯，节点 (21.5,24.5,0)、(16.5,21.5,2) 均到 (24.5,24.5,0)。障碍在 (16,26)，另测镜像左弯 97。使用正式车体 x=[−0.165,0.115] m 和旧研究偏置 [−0.175,0.105] m，宽度均 0.36 m。[独立几何核对](check-rectangle.py) 对二维整格和原语所列姿态做投影分离。[两端与直行](rect-sat.csv)可分，最小分离下界 26.4 mm。转弯的中间样本至少有一次相交。这里只核实该处的几何，未假定采样不会漏掉别处的碰撞。

[原生探针](rect-probe.cpp)在同一进程内用 72 个方向和同一对象换序，测试空场、单格致命加全程多边形检测、单格致命加合成径向代价场。后者用于触发原生碰撞快速判断，没有启动 ROS 地图层。两父节点、终点逐一合法。8 组有障碍的独立检查均应只可直行。[原库](rect-red.csv)先直后弯均误放第二条，先弯后直均误拒第二条。[修正库](rect-green.csv)两个顺序均符合独立检查。另 4 个空场两库都接受两条边。CSV 最后两列是第二条边的结果。没有用这个实验推断连续转角安全，也没把上游补丁放入正式导航。

可用 astar_probe 的 CMake 示例换成 rect-probe.cpp 编译运行，另用 python3 check-rectangle.py /path/to/nav2_smac_planner。R/upstream/r1215 的原库与修正库由 ldd 复核，[指纹](rect-sha256.txt)随档保留。
