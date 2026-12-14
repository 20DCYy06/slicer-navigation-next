# 六次任务的离线复查

新工作树根目录执行。保持同一组数据、程序和输入顺序，每个版本用单独输出目录。不会启动 ROS 节点。时间戳用 ROS 秒，地图扁平下标为 y × 200 + x。

```bash
source /opt/ros/noetic/setup.bash
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1
E=/home/ugv/workspace/data/slicer-autonomy-20261212
D=/home/ugv/workspace/data/slicer-indoor-first-20261211
R="$D/review-39fe8d3.KbnGKiiH"
mkdir -p "$E"/{history,bin,mapping,logs,terminal,turn}
# 每 30 s 一段，完整块有 ready.json。可重复执行。
/usr/bin/python3 audit/extract_session.py "$R/recovery/session.bag" "$E/history"
# 只在没有编译结果时编译。基线固定，edge 必须使用 B 对应的源码。
bash audit/build_grid.sh "$E/bin/base" 39fe8d3
bash audit/build_grid.sh "$E/bin/edge" "$(git log -1 --format=%H --grep='Qualify planar')"
for v in base edge; do
  "$E/bin/$v/replay" "$E/mapping/$v" "$E"/history/*/inputs.bin
done
/usr/bin/python3 audit/compare_grid.py "$E" base edge
/usr/bin/python3 audit/turn_replay.py "$E" "$D/field.u7667UZT" edge base
bash audit/run_edge_free_regression.sh
# 对照命令 bash audit/run_edge_free_regression.sh --baseline 应返回非零
```

每个版本的 replay 必须从首段顺序输入，完整块的 grids.bin 与 state.bin 配对存在即可跳过，继续使用上段的占用和规划历史。不要在已有版本目录更换输入或代码。输入只含当时已到的扫描和相应 TF。对照日志检查 tf_after_observation，若有晚到变换须单列。每帧输出为小端 uint64 时标和 4 张 200×200 的 int8 图，依次为保护图、规划图、实际穿越标记和 odom 保护图。只有最后一张图用于局部控制器，第一张送 Guard。

## 原生插件

使用已解包 Jazzy，nav2_in_image.sh 仅有回环、虚拟设备和一个可写的计算目录。Rtree 1.3.0 aarch64 wheel 的 SHA256 为 037130d3ce1fc029de81941ec416ba5546f66228380ba19bb41f2ea1294e8423，仅解开到 E/deps/rtree-lib。先按上文准备环境和分段。下列命令不启动实车服务。

```bash
A=$PWD/audit
M=$PWD/research/mature_navigation
N=/home/ugv/workspace/data/slicer-mature-navigation-20261211
export NAV2_ROOTFS="$N/nav2-bundle/rootfs"
export MPLBACKEND=Agg MPLCONFIGDIR="$E/deps/mpl"
/usr/bin/python3 "$A/rear_visibility.py" "$E"
/usr/bin/python3 "$A/terminal.py" prepare "$E" "$D/field.u7667UZT"
cd "$E/terminal"
PYTHONPATH="$E/deps/rtree-lib" /usr/bin/python3 "$A/short_primitives.py" \
 "$N/nav2-source/nav2_smac_planner/lattice_primitives" \
 "$NAV2_ROOTFS/root/nav2_ws/install/nav2_smac_planner/share/nav2_smac_planner/sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json" primitives
bash "$M/nav2_in_image.sh" "$PWD" /bin/bash -c 'cmake -S /study/nav2_worker -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1'
/usr/bin/python3 "$A/terminal.py" native discrete short tol unsmoothed no_penalty turn backward lines compact lines_discrete
/usr/bin/python3 "$A/rpp_turn.py" "$E" "$D/field.u7667UZT" edge
```

每种设置完成后单独保存 result-*.json。已有的结果不会覆盖。固定终向比较看 control=map、heading=fixed。open 是清空环境的合成负对照，不能用于运动。速度判断以 rpp_turn 的重新对齐为准，terminal 的首点航向已被规划器量化。

## 小房间闭环

先在 E 下用上面的 Noetic 环境和 edge 提取出的核心生成模拟传感器。原生插件在隔离环境使用。一个 terminal 目录一次只跑一个进程。只读代码和外部数据，E 内写结果。

```bash
cd "$E"
d=bin/edge
g++ -std=c++17 -O2 -fPIC -shared -I"$d" "$A/virtual_scan.cpp" -Wl,-rpath,/opt/ros/noetic/lib \
  -o "$d/libvirtual.so" $(pkg-config --cflags --libs roscpp tf2_ros tf2_geometry_msgs message_filters octomap pcl_filters-1.10 eigen3)
# 宿主机用下列隔离环境。c30d 等设备不可见，不连接现场网络。
env -i PATH=/usr/bin:/bin bwrap --die-with-parent --new-session --unshare-all \
 --ro-bind / / --dev /dev --proc /proc --tmpfs /tmp --tmpfs /run --tmpfs /dev/shm --bind "$E" "$E" \
 --setenv PATH /usr/bin:/bin --setenv HOME /tmp --setenv LANG C.UTF-8 --setenv OMP_NUM_THREADS 1 \
 --setenv OPENBLAS_NUM_THREADS 1 --setenv PYTHONDONTWRITEBYTECODE 1 --setenv NAV2_ROOTFS "$NAV2_ROOTFS" \
 --setenv A "$A" --setenv LD_LIBRARY_PATH /opt/ros/noetic/lib --chdir "$E/terminal" /bin/bash
/usr/bin/python3 "$A/closed_loop.py" indoor-1 native-spin-periodic,native-arc-periodic,native-arc-keep,lines_discrete-arc-periodic
/usr/bin/python3 "$A/closed_loop.py" indoor-2 native-arc-keep+project,native-arc-keep+phase,native-arc-keep+project+phase,native-spin-keep+phase pair3 pair6 pair1 close_front pair5 narrow oblique
```

每一趟落盘到 E/loops/批次/参数/场景/，只有写完 trace.json 并原子替换 stats.json 后才算完整。需要暂停时在 E 建空文件 STOP。恢复时先移走该标记，重复同批命令，跳过已有结果。改代码或输入后另取批次名。

## 近场配对与获准运动

在上述主机 Noetic 环境下执行。cloud_probe 复用同一 PCL 3 cm、至少 3 个其他邻居、光心 50 cm 内查询。真实面标签、对应时标来自 D/nearfield-ror-study 的既有测量。paired/ground 是最终对照，paired 下同名早期文件不含相位复核。

```bash
cd "$E"
g++ -std=c++17 -O2 -fPIC -shared -Ibin/edge "$A/cloud_probe.cpp" -o bin/edge/cloud_probe.so \
  $(pkg-config --cflags --libs roscpp pcl_filters-1.10 eigen3)
/usr/bin/python3 "$A/paired_cloud.py" . "$D/field.u7667UZT"
/usr/bin/python3 "$A/near_report.py" .
/usr/bin/python3 "$A/board_ground.py" . "$(dirname "$D")"
/usr/bin/python3 "$A/allowed.py" . capture "$D/field.u7667UZT" "$R/recovery/session.bag"
/usr/bin/python3 "$A/allowed.py" . base edge
```

paired/*.npz 按段保存筛选前后样本，off 是逐帧边界，raw、reg 各列为原始光心坐标 xyz 和拒绝标志。board_ground 每个录包保存一个 CSV。allowed 每个版本一个文件，time_only 是只用当前帧时首次不通过的扫掠，history 是含 1 秒记忆时的结果。两项为空表示复算允许，仅应用已记录的速度及检查项。

12 月 12 日室内复核按公开任务时间划分。下例使用 P/measured/history 每段已经提取的实车保护图、TF 和扫掠标记。要复用已封存的 allowed.json 可跳过 capture。recorded 直接读包中地图。格坐标指有历史时仍阻断的格，若历史放行则保留当帧单独计算的首个拒绝格。速度、当前位姿和环境只对应录制时的行为，复算结果不能用于推算改动后的整条轨迹。

```bash
P="$E/after-indoor-1212"
B="$(dirname "$E")/slicer-indoor-20261212"
/usr/bin/python3 "$A/allowed.py" "$P/measured" capture "$B/goals.csv" "$B/field.Rm8HJdAp/navigation.bag"
/usr/bin/python3 "$A/allowed.py" "$P/measured" recorded
```

记录指令的详细复算用 allowed.py . edge edge+0 edge+0.025，文件名前缀为 allowed-detail-。后两个只用于分析整格历史几何的上界。原生工作器重新编译后在 E/terminal 的隔离环境里执行以下命令。+record 只使用实录第一条路径，自下一次起由模拟车自身运动决定后续输入。

```bash
/usr/bin/python3 "$A/path_reuse.py"
/usr/bin/python3 "$A/closed_loop.py" indoor-3 native-spin-keep+record+phase,native-front-keep+record+phase,native-arc-keep+record+phase,native-front-periodic+record+phase,native-front-keep+record+phase+project pair1 pair3 pair6
/usr/bin/python3 "$A/closed_loop.py" indoor-4 native-track-valid+record+phase,native-front-valid+record+phase,native-track-periodic+record+phase pair1 pair3 pair6 pair5 pair2 pair4
/usr/bin/python3 "$A/closed_loop.py" indoor-5 native-wide-valid+record+phase,native-gentle-valid+record+phase pair3 pair6 pair1 pair5 pair4 pair2
```

## 使用同一合成观测夹具

在 E 目录和 Noetic 环境中，先用 build_grid.sh 构建目标版本的 bin/名称，再运行以下命令。沿用旧副本的场景投影，未修改原文件。每行依次为名称、帧号、列、行、保护值、规划值、ROR 拒点数。

```bash
bash "$A/observation_cases.sh" bin/edge "$R/research"
bash "$A/observation_cases.sh" bin/self "$R/research"
```

从 E/terminal 隔离环境运行 `/usr/bin/python3 "$A/map_paths.py" self shadowcells`，对照最新已到的观测图。E/mapping/self-shadowcells.json 用 compare_grid 生成。分别用 `allowed.py . shadowcells` 和 observation_cases.sh 检验旧命令及合成冲突。

## 前沿与观测窗

E/bin/edge 取自 B。本轮仿真使用 B。按前面命令编译 virtual_scan.cpp 为 libvirtual.so 和 libpages.so。在研究目录 `research/mature_navigation` 执行 `bash build_frontier.sh "$N/m-explore"`，N 为 slicer-mature-navigation-20261211 目录。请在隔离的 E/terminal 中按下述批次复跑，同时运行多个进程须分开 grid.bin、配置和日志工作目录。

```bash
V=native-gentle-valid+phase
S="u_exit wall obstacle behind no_exit blind_turn blocked close_front"
/usr/bin/python3 "$A/exploration.py" frontier-1 "$V" $S
/usr/bin/python3 "$A/exploration.py" frontier-2 "$V+visible" $S
/usr/bin/python3 "$A/exploration.py" frontier-3 "$V+potential" $S
/usr/bin/python3 "$A/large_rooms.py" survey-1 "$V+visible" corridor_085 u_trap long_wall building_rows open_far gate_occlusion soft_escape
/usr/bin/python3 "$A/large_rooms.py" survey-2 "$V+potential" corridor_085 u_trap long_wall
```

far-1 使用仅替换 virtual_scan.cpp 中 scan.range_max=20. 为 60. 后的 libpages.so，隔离挂载，不影响原文件。其它输入同 survey-1，场景为 corridor_085 soft_escape long_wall u_trap。只表示仿真有回波时的距离上界。

## 早期两次 104 停车记录

ROS1 输入和上一轮生成的原生 Nav2 检查程序均只读。先按前文构建四个版本。仅在隔离环境、无实际设备、只绑定 E 下的输出运行。各代输入使用原记录的 TF 顺序，补齐 base_link 到光心的刚体变换。gen7 按原实验约定从 gen8 源文件取前七帧起始状态。只复制原查询，不合成观测。

```bash
/usr/bin/python3 "$A/incidents.py" "$E" "$D" base edge self shadowcells
"$M/nav2_in_image.sh" "$E/incidents" /bin/bash -ec '
  for version in base edge self shadowcells; do
    for g in gen7 gen8; do
      cd "/run-data/$version/$g"
      for timing in received header; do
        /run-data/local odom "$timing" --ros-args --params-file /run-data/effective.yaml > "query-$timing.log" 2>&1
      done
    done
  done'
```

对照各生成目录的 odom-{received,header}.tsv 与 D/nearfield-ror-study/candidate-deployment/gen{7,8}/production 下的同名归档。检查 wall_native=254 时 front_on_wall、approach_wall 以及各 role 的 projected_collision。-2 表示该墙点在局部窗口之外。该程序使用旧输入速度与 0.35 m 投影上限，用于隔离地图影响。

## 转向被拒后的离线对照

实验用 nav2_worker 额外调用原生 RPP CollisionChecker，候选沿用线速度，按原生时间上限全程检查。仅 Guard 的输出因未知被拒时试候选，实测运动触发、占用碰撞、原生控制器无输出均不能触发替换。候选还要通过从当前速度到停车的整套 Guard。+straight 只试不施加转向，+checked 先试半角速度。旧 +project 仅保留作 Guard 对照。未接到实车。

下列命令从新工作树根目录运行。E、A、M、NAV2_ROOTFS 路径在前文。先按前文生成 bin/shadowcells 和两个模拟库。换电停实验用 `touch "$E/STOP"`。供电恢复核实状态后将 STOP 改名保留。输出逐场景保存，同一批次原样续跑。暂存目录在独立命名空间，断电后重建。

```bash
mkdir -p "$E/alternative"
env -i PATH=/usr/bin:/bin bwrap --die-with-parent --new-session --unshare-all \
  --ro-bind / / --dev /dev --proc /proc --tmpfs /tmp --tmpfs /run --tmpfs /dev/shm \
  --bind "$E" "$E" --ro-bind "$E/bin/shadowcells" "$E/bin/edge" \
  --setenv HOME /tmp --setenv PYTHONDONTWRITEBYTECODE 1 --setenv OPENBLAS_NUM_THREADS 1 \
  --setenv E "$E" --setenv A "$A" --setenv M "$M" --setenv NAV2_ROOTFS "$NAV2_ROOTFS" \
  /bin/bash -ec '
    cd "$E/alternative"
    "$M/nav2_in_image.sh" "$PWD" /bin/bash -ec "cmake -S /study/nav2_worker -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1"
    mkdir -p /tmp/lab/terminal/build
    cd /tmp/lab/terminal
    cp "$E"/alternative/build/nav2_worker build/
    cp "$E"/terminal/{field.yaml,cases.json} .
    ln -s "$E"/{bin,loops,logs,STOP} ..
    export LD_LIBRARY_PATH=/opt/ros/noetic/lib
    V=native-gentle-valid+phase+visible+wideblind
    /usr/bin/python3 "$A/exploration.py" visibility-native "$V+straight,$V+checked" \
      direction60 direction90 direction-90 direction120 direction150 direction-150 direction180 blocked close_front blind_turn temporary near_crossing detour barrier obstacle >>../logs/visibility-native.log 2>&1'
```

## 光心高度层的有效射线

同一段登记点云的前 100 帧只用于提取水平和俯仰角，时间在首次任务前。按模拟车位姿重算到垂墙、地面或 2.5 m 天花板的首次交点，只保留光心距离在 0.30–20 m 的有限回波。注册云方向受原场景与设备遮挡影响，这只是采样分布的近似。姿态、测距、材质与后续障碍均不来自原始轨迹。使用虚拟水平投影为正对照。

按前文编译 shadowcells 和 slice7 的 libvirtual.so，再复制为各自的 libpages.so。源文件取同一版本 audit/virtual_scan.cpp，头文件取对应的 bin 子目录。shadowcells 以 d3e3fb4 的地图为基准，slice7 仅将补充射线在光心高度层内的有效上限与二维 7 m 对齐。沿用前文的 bwrap 和工作目录，把读挂载源替换成要测的目录，目标仍是 bin/edge。用以下命令取代原命令，其中批次名不能跨版本复用。

```bash
V=native-gentle-valid+phase+visible
WARM_FRAMES=10 START_RAYS=0 /usr/bin/python3 "$A/angle_rooms.py" angle-reproduced "$V" corridor_085 corridor_100 corridor_130 soft_escape
```

WARM_FRAMES 为发目标前静止观察帧数，0 对应首帧发点。START_RAYS 是激光角分布的起始帧。早期批次 angle-near 和 angle-slice 未预热，angle-ready-near 与 angle-ready-slice 预热 10 帧。E/profiles 中保留了最初使用的独立夹具。

## 隐藏墙面的栅格相位

沿用上方 bwrap 的隔离运行方法。bin/uncertain 使用 6b70241 地图核心和 libvirtual.so 及其副本 libpages.so。先在独立建图目录编译它们，再把该目录只读绑定到 bin/edge。在 /tmp/lab/terminal 中执行。

```bash
V=native-gentle-valid+phase+visible
WARM_FRAMES=10 SYNTHETIC_MIN_M=.30 /usr/bin/python3 "$A/wall_phase.py" reproduce-current "$V"
WARM_FRAMES=10 SYNTHETIC_MIN_M=.20 /usr/bin/python3 "$A/wall_phase.py" reproduce-coverage "$V"
```

场景由模拟器统一移动内外障碍、目标与车体，物理关系不变。十个起点偏移是 x 方向 0、25 mm 和 y 方向 0、10、20、30、40 mm 的组合。剔除模拟器内置的初始二维观测。相同的方向样本仅改变模拟近端截断，仍过 ROR，不能当作从实车原始云实测到了这些点。输入保存于每个新批次的 initial，早期相同数据位于 E/soft/phase-*。插件源程序取 E/alternative/build/nav2_worker。

在上面相同的隔离环境内，使用 bin/uncertain 和带有旧任务输入的临时 terminal 目录。下列三组只切换前沿距离评分和交接时机。+route 仍然只允许 Smac 行驶在已观测区。+handoff 只影响中间观察点，最终成功一直按原始坐标计算。

```bash
V=native-gentle-valid+phase
WARM_FRAMES=10 START_RAYS=0 /usr/bin/python3 "$A"/angle_rooms.py independent-rank \
  "$V+visible,$V+route,$V+route+handoff" gate_occlusion u_trap long_wall
```

分支保存前的三组结果分别在 E/loops/online-observed、online-navfn、route-handoff，各自原目录标签仍写 +visible。后两组曾分别只读替换 E/routes/cost.py 和附加的 E/routes/handoff.py。可比较闸机轨迹与 E/loops/check-rank。

用 E/bin/endpoint 映射为 bin/edge 后，native-indoor-valid 从当前研究树的 jazzy_nav.yaml 读两组原生插件参数，沿用原有原语文件和录制的速度。+split 只在离线实验中把内层平移阈值设为 4 cm，外层仍按请求的 8 cm 评价。以下为两个独立批次，大小场景不要混传。

```bash
V=native-indoor-valid+phase+route+handoff+split
WARM_FRAMES=10 START_RAYS=0 SYNTHETIC_MIN_M=.30 /usr/bin/python3 "$A"/angle_rooms.py inner-small "$V" u_exit wall no_exit direction180 pair1 pair3 pair6
WARM_FRAMES=10 START_RAYS=0 SYNTHETIC_MIN_M=.30 /usr/bin/python3 "$A"/angle_rooms.py inner-large "$V" gate_occlusion building_rows long_wall
```

室内实测后的只读对照使用对应现场建图源码生成的 libpages.so。对位置目标，`+bearing` 在首次切回原目标时按当时车位设置内部到达方向，重规划不反复改向。`+margin` 只把控制器内层设为 7 cm，合成场景仍按实际停稳位置距原目标 8 cm 验收。两者可分开核对。仅供离线仿真，不会启动 ROS 服务。

```bash
V=native-indoor-valid+phase+route+handoff+margin+bearing
WARM_FRAMES=10 START_RAYS=0 /usr/bin/python3 "$A"/angle_rooms.py check-small "$V" u_exit wall no_exit
WARM_FRAMES=10 START_RAYS=0 /usr/bin/python3 "$A"/angle_rooms.py check-large "$V" u_trap long_wall gate_occlusion building_rows buildings_crossways buildings_staggered
```

地图分页仅供评估大场地。角度来自实录，距离只由仿真当前视角生成。控制时序、传输延迟和底盘反馈还需在隔离假底盘上分别检查。

## 12 月 14 日追加 · 20 个占用格的独立复现

`lattice_conflict.py` 仅需仓库、Python 的 NumPy/PyYAML、bwrap 和研究使用的 Jazzy 1.3.14 镜像根目录。无需录包、ROS master 或实车。使用现有程序和原生插件。以下从研究仓库根目录运行，已有同版 `build/nav2_worker` 可直接在其上级目录执行最后一行。

```bash
A="$PWD/audit"
M="$PWD/research/mature_navigation"
export NAV2_ROOTFS="$HOME/workspace/data/slicer-mature-navigation-20261211/nav2-bundle/rootfs"
cd "$(mktemp -d)"
bash "$M/nav2_in_image.sh" "$PWD" /bin/bash -ec 'cmake -S /study/nav2_worker -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j1'
python3 -B "$A/lattice_conflict.py"
```

从 A2 冲突形状约减得到合成样本，仅用于证明机制。空图产生 32 个路径点，无中心落入硬占用格，多边形检查通过。加入 20 个格子后返回 73 个点，零起算的 52 号中心直接落入硬占用格，多边形检查也拒绝。两次输入分别规划、在同一张输入图上重建代价并校验。多边形分支复用了原生 FootprintCollisionChecker，复刻 planner_server 的 IsPathValid 逻辑。没有调用在线服务，也没有驱动车辆。

在独立副本的 NodeLattice::isNodeValid 入口只记录调用，对同一索引 48084，38 号原语先检查，42 号原语使用了其通过结论。单查 42 则拒绝。该反例与 A2 原记录的第 5 条路径分别复核，坐标、原语编号不同。无需推断实时地图的每个内部版本即可复现。传感器真假、车辆实际轨迹及最终 Action 原因需另查。
