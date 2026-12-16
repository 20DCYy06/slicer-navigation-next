# 场地数据复核

交还车辆、录包停止后在离线终端执行。脚本只读包，不注册节点。脚本在研究树，与两套冻结发布分开。

```bash
cd ~/workspace/slicer-navigation-next/build/worktrees/autonomy-20261214/audit/stable
source ~/workspace/field-1217/release/install/setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_MASTER_URI=http://127.0.0.1:1
# run 指向已选定场次，例为本机假底盘
run=~/workspace/data/slicer-autonomy-20261214/stable/field17/smoke-3
nice -n 15 python3 -B review_field.py "$run" --label '假底盘 A'
```

查看 `review/results.json` 和每个目标的 PNG、CSV。图左为结果前末帧全局图与 map 定位轨迹，包含未必执行的规划查询。右侧为速度和 Guard 硬停。JSON 保留各分段时间、主题数量、孤立结果、接收间隔与延迟、状态、公开任务目标及结果、窗口内的私有目标、运动停顿及命令跟踪差。目录内只放同一场次的原始分段，混入备份会重复计数。

- 公开任务按 ID 配对。仅终态 SUCCEEDED、业务码 0 且确认停稳才统计成功。缺少结果时按录包结束截断，内部目标与速度等按时间窗口关联，替换任务重叠时需看 ID 和原始记录。
- 速度差用反馈到包时最近的既往指令，不补偿执行延迟。里程积分跳过非递增、相邻时间超过 0.25 s 的反馈。中途停顿统计运动之间连续至少 0.25 s 的静止，前向速度阈值 0.01 m/s、角速度阈值 0.05 rad/s。到点误差来自导航回报，轮速、地图、定位及路径都不能证明实车物理净距或绝对精度。图中断流处不跨长间隔连线。
- `.active` 不自动读取。先确认录包已经停写，在新建目录内恢复。以下适用于默认命名和已写入完整块的 ROS1 v2 包。分段编号从 0 开始，最后空段可能只有头。不要把恢复内容写回原件，检查剩余容量后处理。

```bash
set -e
copy=$(mktemp -d "$run/recovered.XXXXXX")
for file in "$run"/field_*.bag; do
    if test -f "$file"; then ln -s "$(realpath "$file")" "$copy/"; fi
done
for file in "$run"/field_*.bag.active; do
    test -f "$file" || continue
    sha256sum "$file" >> "$copy/original.sha256"
    nice -n 15 rosbag reindex --output-dir="$copy" "$file"
    sha256sum -c "$copy/original.sha256"
    name=$(basename "$file" .active)
    test ! -e "$copy/$name"
    mv "$copy/$name.active" "$copy/$name"
    rosbag info "$copy/$name"
done
if test -f "$run/run.json"; then cp -n "$run/run.json" "$copy/"; fi
nice -n 15 python3 -B review_field.py "$copy" --label '场地恢复副本'
```

重建索引只保留可读块。检查时间段、消息数和日志，无法恢复时单独分析已封口的包。任务开始或结束消息丢失的场次单独标记。不会自动继续任何车端任务。
