# SBPL AD* 增量全局规划实测

直接从 sbpl/sbpl 的主分支取得 4d654845aa3b92aa1b4282a342e9011bac95aeb9，CMake 声明版本 1.3.1，提交日期为 2018-08-06。已用 Jetson 的 ARM64 GCC 9.4 和 CMake 构建 libsbpl.so 及上游 test_sbpl。Jetson 的 Noetic 软件包索引也列有版本 1.3.1-3focal.20200617.191307 的 arm64 包。本次没有安装至系统目录。核心库依赖 C++ 标准库，其公开头文件声明 BSD 三条款，ROS 消息、导航动作和地图服务需要适配。 [实际编译的上游提交](https://github.com/sbpl/sbpl/tree/4d654845aa3b92aa1b4282a342e9011bac95aeb9) · [CMake 与版本](https://github.com/sbpl/sbpl/blob/4d654845aa3b92aa1b4282a342e9011bac95aeb9/CMakeLists.txt) · [许可证及 ADPlanner API](https://github.com/sbpl/sbpl/blob/4d654845aa3b92aa1b4282a342e9011bac95aeb9/src/include/sbpl/planners/adplanner.h)

上游 2D 在线例程用一个初始全零的代价图，移动后读取附近 5×5 个真值栅格，通知增量算法哪些边的前驱受到变化影响。原版 env1.cfg 共发现 17 个与初始假设不同的格子，27 次重规划与离散步进后由 (0,0) 到 (14,14)。上游记录的每次搜索 CPU 时间均低于 50 ms。此示例按初始空闲假设发现障碍，对未知的谨慎选择仍需交给外部任务调度。[运行例程](https://github.com/sbpl/sbpl/blob/4d654845aa3b92aa1b4282a342e9011bac95aeb9/src/test/main.cpp#L827-L1034)

## 已知门口更新

补充台架按 40×30 m 合成尺寸构造 400×300 个 10 cm 栅格。起点到目标直线 34 m，隔墙有两个门，试验在同一 EnvironmentNAV2D 中改变门口格子的代价，保留二维点规划与 ADPlanner 原生实现。每次改变后调用 UpdateCost、GetPredsofChangedEdges 和 update_preds_of_changededges。每个状态序列在本机各运行 5 次，以下为墙钟时间中位数。冷启动对照每次要求原生规划器强制重新搜索，两组使用相同地图、目标和起点。 [测试代码](sbpl_doors.cpp) · [原生边更新实现](https://github.com/sbpl/sbpl/blob/4d654845aa3b92aa1b4282a342e9011bac95aeb9/src/planners/adplanner.cpp#L1396-L1410)

| 场景转换 | 增量 AD* | 强制重新搜索 |
| --- | --- | --- |
| 两门初始可通 | 路长 34.00 m，1.20 ms | 34.00 m，1.39 ms |
| 关闭直达门 | 改走 y=22.5 m 的替代门，40.21 m，129.82 ms | 40.21 m，136.25 ms |
| 两门都关闭 | 返回无路，160.16 ms | 返回无路，192.57 ms |
| 在无路后重新打开直达门 | 5 次均返回无路、展开 0 状态，中位 4.25 ms。随即调用原生 force_planning_from_scratch 恢复 34.00 m 路线，中位 1.07 ms | 34.00 m，4.33 ms |

这组数据支持把 SBPL 当作增量全局引导备选。反复到达无路状态后，已知障碍消失时需要验证增量接口的恢复语义，必要时可以用库内的重新搜索入口。实验只检验栅格连通与边更新。差速速度控制、非对称车体扫掠、2D 观测融合、退路可信度和目标导向探索均需要外部组件。该库的能力与持续维护成本目前不足以替代整套成熟导航框架。

## 复现

Jetson 离线研究记录位于 /home/ugv/workspace/data/slicer-mature-navigation-20261211/sbpl-run/，含原生 demo.log、sol.txt 以及 5 组 incremental 和 cold 输出。以下从研究子目录运行。

~~~bash
data=/home/ugv/workspace/data/slicer-mature-navigation-20261211
source_dir="$data/sbpl-upstream"
build_dir="$data/sbpl-build"
cmake -S "$source_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" --target test_sbpl -j 3
mkdir -p "$data/sbpl-run"
g++ -O2 -std=c++17 -I"$source_dir/src/include" sbpl_doors.cpp -L"$build_dir" \
  -Wl,-rpath,"$build_dir" -lsbpl -o "$data/sbpl-run/doors"
cd "$data/sbpl-run"
"$build_dir/test_sbpl" -s --env=2d --planner=adstar --search-dir=backward "$source_dir/env_examples/nav2d/env1.cfg"
./doors
./doors --cold
~~~
