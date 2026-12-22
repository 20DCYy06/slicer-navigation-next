# WSL 离线交接 · 2026-12-22

## 先拿这一小包

私有数据根目录为 Jetson 上的 `~/workspace/data/slicer-lab-20261222`。先复制其中 `wsl/feedback-49.tar` 和 `wsl/feedback-49.tar.sha256`。包内有 `feedback/`、`feedback.sha256`、本页、`response.py`、`dynamics.py` 和统计基准 `evidence/feedback.csv`。无 ROS、GPU 或车端硬件依赖，准备 Python 3 和 NumPy 即可。仅在私有位置保留。含任务时间、轨迹和状态文字，未经审查不要对外分享。

从两文件所在目录开始，在空目录解开。以下命令仅访问本地文件。

```bash
sha256sum -c feedback-49.tar.sha256
mkdir samples-1222 && tar -xf feedback-49.tar -C samples-1222
cd samples-1222
sha256sum -c --quiet feedback.sha256
python3 response.py feedback reread.csv
diff -u evidence/feedback.csv reread.csv
python3 - <<'PY'
import numpy as np
with np.load('feedback/B26.npz', allow_pickle=False) as f:
    begin,end=f['window']
    m=f['mcu']
    m=m[(m[:,0]>=begin)&(m[:,0]<=end)]
    print(int(f['code']), len(f['cmd']), len(f['nav']))
    print('秒、实测 v/w、MCU 目标 v/w、电压')
    print(np.column_stack([m[:,0]-begin,m[:,3:8]])[:4])
PY
```

49 个压缩 NPZ 的净文件总量 10,559,962 字节。自贡 A01–05、B01–38，学校实验室 L01–06。第一个和第二个系列都是 ROS1 GlobalPlanner + TEB，B 增加了观察点选择。L 是缩短轨迹复用距离的 B 候选。任务内 MCU 共 52,918 条，均标记车体反馈新鲜。含首尾余量为 53,597 条。A04、B26 只产生过期控制候选，nav 为空，必须保留。B17 有一次 MCU 时钟回卷。成功码仅代表软件结果，实际落点和人工干预见场记。

## 读取约定

`window` 是发点与结果时间的二元组，`code` 为结果标量。按录包接收时间保留前 0.6 秒及后 0.1 秒。矩阵前两列按零起算为录包接收秒、ROS 头时间秒。不同流不能按行号拼接。分析任务区间按第 0 列截窗，因果查询只取计算时已到达的消息。测量间隔优先使用同一时钟。速度为 m/s、rad/s，位姿为 m、rad。

|数组|从第 2 列起，按顺序|
|---|---|
|cmd、nav、body|局部控制候选、导航转发、仲裁后底盘指令，各为 v、ω。候选头早于计算完成|
|status|阶段、停稳、人工接管、急停、Hold。reason 逐行对应|
|base|v、ω、速度自身时间、速度有效、停车判定有效、停稳。owner 逐行对应|
|guard|请求 v、ω，输出 v、ω，耗时 ms。guard_reason 逐行对应|
|odom、lio|x、y、yaw、vx、ω、vy。保留各自原始坐标系，LIO 速度字段不能当独立真值|
|mcu 2–7|车体微秒计数、实测 v、实测 ω、MCU 目标 v、MCU 目标 ω、轮电压 V|
|mcu 8–13|车体接收单调秒、轮微秒计数、轮接收单调秒、轮 ACK 序号、车体状态位、IMU 年龄 ms|
|mcu 14–23|四轮 A–D 速度 mm/s、四路 PWM ticks、车体新鲜、轮反馈新鲜|

首尾余量内有 6,567 行车体与轮反馈计数不同。不要把同一行误当同一硬件时刻。计数按 uint32 微秒回卷，见 `response.elapsed_ticks`。缺项可为 NaN，字符串用 np.load 的 allow_pickle=False 读取。状态和命令可能相互独立。与录包对账用仓库同目录 `feedback.py` 和 `series.py`。

`dynamics.py` 是未标定草稿，仅核对过旧模型递推、时序和合成积分。尚未拟合实车，更没有制动安全结论。下一步以 L01–03 标定，用 L04–06 和自贡独立检验，分开评估命令到 MCU 目标和 MCU 目标到车体响应。停车样本不能证明紧急制动表现。

## 后续迁移顺序

1. 再带 `scene/air.npz`、`scene/corridor.npz` 和同目录 `scene.sha256`，约 21 MiB，进 scene 后校验。用仓库 `corridor.py` 读走廊场景，含 720 线扫描、裁剪后的地图、路径、车姿和切换记录。与 feedback 的列定义不同。不能据此模拟从未走过的路线。
2. `teb/history/` 的前序轨迹和元信息，配对的 .bin、.json、.grids.gz 和 .csv 位于 `teb/`，A04 位于 `teb/other/`。保留 `teb/upstream/`、`sim/bench/` 和 `offline/upstream/` 的原版源码压缩包。优化复算需在 x86 重编 Noetic 依赖，勿直接执行 Jetson 二进制。闭环还依赖原 B2、假底盘及旧工作树，见仓库 README。
3. 保留两场实验室 runs 原始 25 分包、场次配置标定和自贡 field-1219 原始 228 分包及分支、未提交工作树、MCU 固件和版本说明。重要故障优先 A03→A04、B25→B26→B27、B13/B28/B35 和 B36。先查目标盘容量和权限，再转移。原始包才包含重做感知、完整时序与多传感器分析所需的信息。不得用这个小包替代原件。
