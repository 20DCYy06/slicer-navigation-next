# Slicer 成熟导航组件选型与 Jetson 对照

六种方案对照已结束，以下保留选型时的结果。已选主线的车端状态、日志和命令见[首次受监督室内测试](indoor/README.md)。

**推荐保留 ROS1 对外接口和定位，在私有 ROS2 Jazzy 用户空间使用 Nav2 Smac State Lattice + Regulated Pure Pursuit（RPP），以已观测区域的前沿子目标推进未知环境任务。** 采用 Nav2 Behavior Server 执行经授权的短退，目标、权限和最终停车判定仍归现有导航动作服务。这个组合在六组方案中兼顾了未知场景完成率、控制开销和历史闸机的碰撞判别。适合进入历史数据影子联调；目前可验证的物理余量和停车时序尚不足以上车接管。

研究基线为 `research/hierarchical-se2-navigation@a1ac07e`，冻结的自研方案和原始地图继续作为几何对照。以下实验于 2026-12-11 在 Jetson Orin Nano Super、Ubuntu 20.04.6、L4T R35.6.5 上执行。[自研基准](../hierarchical_se2/REPORT.md) · [逐候选数值表](results/comparison.md) · [闭环轨迹图](results/tracks.png) · [逐场次指标 CSV](results/trials.csv)

## 实际表现

- **未知环境。** 六组候选各从空白图运行 11 场，包含空旷 31 m、三种通道、闸机、软膨胀区、U 形、长墙和三种建筑布局。观察范围为前方 270°、5 m，缺失的后方 90° 保持未知。9 个主场景和 2 个留出布局均使用相同的观测、目标调度、速度约束及制动扫掠。每组每场一次，这组比例描述固定夹具。Lattice/RPP、Smac 2D/MPPI、Dijkstra/TEB 各完成 11/11，Lattice/MPPI 为 10/11，Smac 2D/RPP 为 9/11，Dijkstra/DWA 为 0/11。66 轮均无地面真值碰撞拒绝，仿真保护有独立的拦截计数。[评价口径](metrics.md) · [通用场地与细则版本](rules.md)
- **通道与软区。** 85 cm 理想通道，Lattice/RPP 行驶 6.88 m、总转角 0.15 rad、车体净距下界 21.4 cm，15.2 s 到点并降至低速阈值。1 m 和 1.3 m 通道也均为 15.2 s。TEB 在 85 cm 通道总转角仅 0.03 rad，14.8 s 到点。软区场景内 Lattice/RPP 在 18.0 s 驶出并到点，真值余量下界 4.8 cm。试验只对原始占用生成一份距离软代价，全程未删除障碍。
- **远离目标和探索。** Lattice/RPP 在 U 形中从起点距目标 8.0 m，曾主动增至 11.91 m，行驶 35.99 m，93.8 s 到点。长墙行驶 29.64 m，70.2 s 到点。相比之下，Smac 2D/RPP 在 U 形和一个留出建筑布局超时；Lattice/MPPI 在 U 形走出了障碍，180 s 时距目标 0.238 m，超出 0.14 m 容差。Smac 2D/MPPI 在 U 形行驶 24.92 m，车体净距下界 21.0 cm，但用时 119.1 s。该组合在 U 形与错列建筑分别新启进程复跑两次，与各自原轮的轨迹文件逐字节一致；这些是同一输入的重复性检查。[复跑记录](results/mppi_repeats.json)
- **连续性与位置敏感性。** 在三种完成所有任务的组合中，每场平均停车 Lattice/RPP、Smac 2D/MPPI、TEB 分别为 1.0、1.0、1.4 次，平均转向符号翻转为 8.3、8.3、13.3 次，含必要拐弯。Lattice/RPP 在横向建筑留出场景的最小真值净距仅 2.05 cm。另将 85 cm、U 形及错列建筑的起点同时横移 ±5 cm、偏航 ±5°，Lattice/RPP 和 TEB 均完成 6/6。Lattice/RPP 的 U 形右偏用时增至 143.0 s、行程 50.25 m，现场探索效率仍有明显不确定性。[起点扰动明细](results/start_variation.csv)
- **DWA 起步。** 当前参数与共同观测模型下，DWA 在空场已有全局路径却持续返回无局部命令。独立正对照只改模拟传感器视野，同一空场、起点和 4 m 目标，270° 视野下 12 个周期位移为零，360° 观测下可行驶 0.172 m。这个结果限定在该参数和已知区条件下。正式版定制 DWA 的独立回放结果保存在自研基准中。[视野对照程序](dwa_visibility.py)

主表计时止于进入 14 cm 容差且 |v|≤0.035 m/s、|ω|≤0.08 rad/s。另从 66 个保存末帧恢复速度和最终观测，持续给零指令。全部保持仿真双速度严格为零至少 0.3 s，过程中制动及真值检查均零拒绝。52 个原成功任务全部仍在容差内，最大额外路程 1.43 mm；其余 14 个均在容差外。这一补验没有改变任何场次的完成时间。[末帧停车补验](results/terminal_stop.csv)

## 真实录包与冻结图

12 月 9 日的同批冻结输入、记录起终点、旧扫描及对占用方格真实面积的实测足迹扫掠审计复用于全部历史对照。不同场景保留其原有任务容差。ROS1 共 10 行，Nav2 共 13 行，满足“到点、停稳、全程已知且零占用接触”的为 **0/23**。Lattice/RPP 在 85 cm 冻结图中行驶 3.00 m，到点误差 0.177 m，零已知碰撞、净距下界 10.91 cm，但 15 个控制区间接触未知。金属闸机冻结图上它返回无已知路线；TEB 报到点却有 12 个已知占用接触区间，Smac 2D/RPP 与 Smac 2D/MPPI 各有 16 个。白墙和闸机的图不能据此证明现实绝对不可通行。Lattice 原厂原语为 5 cm，2 cm 历史重建图保留原始分辨率，仅测适配的规划器。[ROS1 静态回放](results/frozen_ros1.csv) · [Nav2 静态回放](results/frozen_nav2.csv)

另外将闸机、白墙各 40 帧旧扫描按当时 TF 输入 OctoMap 1.9.3 单高度层，保存再加载后逐叶对数几率一致。实测激光原点在车体参考点前 6 cm，修正清射线的原点分别改变了 220 和 292 个格的三态分类。按真实原点回放得到 423/5867、475/7303 个占用/空闲叶节点，插入 P95 为 7.81 和 10.05 ms。这样可以保留场地观测；场地 ID、坐标系和定位会话必须能匹配。对于临时障碍，另用同一原生库实测挡板出现、遮挡期间无有效束、恢复有效远处回波三步，原处依次为占用、占用、空闲，同时侧墙保留，车尾未见区域继续未知。在线基准单独使用模拟扫描建图。[建图与探索组件](MAPPING.md) · [动态观测复核](mapping_transient.py)

## 技术取舍

| 职责 | 采用的开源或现有能力 | 本项目需要维护的最小部分 |
| --- | --- | --- |
| 对外任务与定位 | 沿用 ROS1 `/ugv/navigate`、室内 map 目标、WGS84→ENU→map、FAST-LIO、双天线 RTK、EKF、现有业务 BT 和空地通信 | 薄适配器持有任务 ID/控制代次、投影版本、原始容差、截止时间和停车验收。私有 ROS2 域通过有界 IPC 接收任务、带时标观测及取消，并返回状态与带代次、时效的候选速度。 |
| 在线环境记忆 | 用实测位姿向 OctoMap 平面层插入旧二维观测；使用近期局部障碍层；地图随访问范围生长 | 定义有效命中、可信无返回和执行机构遮挡语义；关联持久图与定位会话，输出二维三态图。两组实录的切片 `+Inf` 分别占 41.08% 与 25.37%，不能直接清到量程末端。 |
| 目标导向探索 | 复用 `explore_lite::FrontierSearch` 的连通空闲区边界提取；实际选点后的可达性由 Nav2 求解 | 只对已观测的接近点按任务进展、行程和边界规模排序，保留当前子目标，超时暂避并允许选更远路线。坐标只用于导航目标；无需提供比赛场地边界。 |
| 规划与跟踪 | Smac State Lattice 随包差速原语、多边形检查，RPP 前向跟踪、曲率调速。由各自的 Nav2 server 独立运行 | 使用同一实测足迹配置；区分可选终向与强制终向。本版 Lattice 会量化输入航向，位置目标仍需从可行接近方向产生内部终向，不能把调用方占位四元数当作要求。本轮在线验收按位置，Lattice 内部仍使用了给定目标姿态。 |
| 脱困、倒车与停车 | Behavior Server 的 Wait、BackUp，BT Navigator 的动作调度、替换与取消；保留 ROS1 仲裁、底盘反馈及 Guard | 以仍可验证的已走过空间及最近后向观测授权短退，阻止盲退或滥用清图；运动前检查真实车体及制动扫掠。前向 RPP 与 Lattice 的可逆路径需要行为层协调。收到取消、失联、过期命令或配准变化先撤销授权，再用实测速度确认停车。 |

TEB 是短期 ROS1 对照中表现最好的组合，但 Noetic 已结束支持，且本次闸机回放出现占用接触。Smac 2D + MPPI 值得保留为备选，尤其在开阔区和相对低频的全局规划上；要承担中心格全局路、采样控制耗时和 Orin 二进制适配。SBPL 原生 AD* 实测在五轮关门时均能改走另一门；全图重新连通后需要冷重搜才能在本试验恢复。现阶段无需额外维护一套增量规划器。slam_toolbox 自带位姿图和匹配能力，现有全局 EKF 已持有 map→odom，增加第二个地图坐标系的收益须先由漂移实测证明。[Nav2 源码、依赖、许可证与部署](nav2.md) · [ROS1 Navigation/TEB 源码与许可证](ROS1_TEB.md) · [SBPL 增量实验](SBPL.md) · [地图方案](MAPPING.md)

## Jetson 部署与接口证据

已在 Orin 上用隔离的 Ubuntu 24.04 ARM64 用户空间原生运行 Nav2 Jazzy 1.3.14，宿主仍运行 Ubuntu 20.04。固定镜像摘要、软件包和许可证见部署记录。镜像自带的 MPPI 首次计算触发 Orin 不支持的 SVE 指令；换为同版本 ROS 构建农场 ARM64 库后完成测试。现有 Focal/Noble 组合下不依赖跨发行版直接加载动态库。生产可将已验证用户空间作为私有服务运行，控制权保留在 Noetic 一侧。[部署与版本清单](nav2.md)

Lattice/RPP 原生控制 P95 在 11 组中最高为 1.09 ms，规划 P95 最高为 89.50 ms，单次最慢规划 **2.15 s**。插件进程峰值 RSS 为 77.4 MiB，含首次配置的同步仿真周期最长 11.61 s。真实生命周期动作夹具中 Lattice 一次冷配置约 7.56 s。应预先配置并验证就绪，将规划与控制分进程；现有路径持续可行时才继续跟踪。耗时测量未叠加正式 FAST-LIO、定位、通信和底盘负载，整车控制周期和内存余量还未验收。[CPU、RSS 和各层耗时](results/comparison.md)

实际启动 Planner、Controller、Behavior、BT Navigator 四个 Jazzy server，验证目标替换、取消、Wait、BackUp 和发回地图目标。Lattice/RPP 下，运动中取消后 88.1 ms 收到首个零 Twist，后续 0.4 s 未见非零；旧动作被替换时返回 ABORTED，需要通过本地任务所有权翻译成对外的 REPLACED。原生 BackUp 在走过的空闲路上倒了 0.183 m；车尾距已确认障碍格 2.8 cm 时返回 COLLISION_AHEAD，负速度和位移均为零。WGS84 另用 Noetic 生成类序列化、现有投影代码和模拟定位会话，将目标映射至 (7.247, 13.009) m，传给隔离 Lattice/RPP，到点误差 0.128 m；会话失效后投影请求被拒。正式接口的目标契约及地理会话测试分别通过 13 和 14 项。生产 `/ugv/navigate` 到 Nav2 的在线双向联调、GNSS 到点复核及实体制动仍待验证。[动作夹具](actions_smoke.md) · [WGS84 夹具](wgs84_smoke.py)

下一步使用归档扫描、带时间戳的 TF 与底盘反馈，连接持久图、探索调度、Nav2 servers 和现有 ROS1 权属链进行只输出候选命令的影子回放。优先验证真实闸机/白墙的未知区域是否有可信新增观测、厘米级通行余量、目标替换时旧命令丢弃、规划长尾期间的持续控制、后向可见性及制动拒绝。研究配置使用 x=[−0.175,+0.105]、y=±0.180 m；目前正式发布配置文件为 x=[−0.165,+0.115]、y=±0.160 m，接入时须从同一个 `/ugv/motion/footprint` 读取实测足迹。[真实足迹与仿真保护](metrics.md)

## 复现

以下命令在本研究子目录运行。原始逐周期轨迹、最终已观测地图、动作状态和各进程日志存于 `/home/ugv/workspace/data/slicer-mature-navigation-20261211`。正式统计使用其中的 `bench`。对于另一台 ARM64 机器，先按部署文档准备独立 Jazzy 用户空间和 Noetic 插件依赖。

```bash
source /opt/ros/noetic/setup.bash
data=/home/ugv/workspace/data/slicer-mature-navigation-20261211
export NAV2_ROOTFS="$data/nav2-bundle/rootfs"
bash build_frontier.sh "$data/m-explore"
/usr/bin/python3 worlds_check.py
cases=(open_far corridor_085 corridor_100 corridor_130 gate_occlusion soft_escape u_trap long_wall building_rows buildings_staggered buildings_crossways)
for kind in dwa teb smac2d-rpp smac2d-mppi lattice-rpp lattice-mppi; do
  /usr/bin/python3 online.py --kind "$kind" --out "$PWD/build/replay" "${cases[@]}"
done
/usr/bin/python3 summarize.py "$PWD/build/replay"
/usr/bin/python3 post_stop.py "$PWD/build/replay"
/usr/bin/python3 start_variation.py --kind lattice-rpp --out "$PWD/build/variations"
/usr/bin/python3 mapping_replay.py --data /home/ugv/workspace/data --out "$PWD/build/map_replay"
/usr/bin/python3 mapping_transient.py "$PWD/build/transient"
```

运行 WGS84 夹具还需加载当前仓库的 Noetic 已构建消息与定位模块；本次使用归档 release `20049633cdb3dc69e242e9b1005473dab103a5b0/install/setup.bash`。完整服务器动作与冻结输入的运行命令见 [动作测试](actions_smoke.md)、[Nav2 部署](nav2.md) 和 [ROS1 对照](ROS1_TEB.md)。
