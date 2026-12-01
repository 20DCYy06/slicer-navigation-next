# ROS Noetic 全局规划失败取证

探针基于 `ros-planning/navigation` 的 `1.17.3` 源码，构建产物放在独立目录。在本车上，源码的失败日志行号和已安装 `ros-noetic-global-planner` 1.17.3 一致，规划器头文件 SHA256 也一致。构建脚本核验源归档哈希，使用已安装的 ROS ABI 与依赖。

```bash
tools/field_trace/build_native_planner.sh /path/to/navigation-1.17.3.tar.gz /tmp/slicer-field-trace-lib/native
```

归档地址为 [ROS navigation 1.17.3](https://codeload.github.com/ros-planning/navigation/tar.gz/refs/tags/1.17.3)。专项测试用 `run_move_base_probe.sh --output RUN_DIR --native-library-dir LIB_DIR -- ...` 启动 `move_base` 原有命令，可同时传 `--costmap-probe`。只对该进程配置 `LD_LIBRARY_PATH` 和 `SLICER_NATIVE_PLAN_TRACE_DIR`。候选中 `slicer_navigation/GlobalPlanner` 通过共享库依赖加载此探针。普通发布沿用 apt 库，关闭专项入口即可撤掉探针。

`native_plan_timing.csv` 逐次记录 ROS 时间和单调时钟起始纳秒、总规划耗时、栅格复制耗时、势场传播耗时、路径回溯耗时、势场复制耗时及结果。规划结果分为 `success`、`not_searched`、`expansion_failed` 和 `traceback_failed`。同一主机可用单调时钟和 `costmap_timing.csv` 对齐。总耗时包含栅格复制，势场复制另列。原生计算结束后由一个工作线程写文件。

失败记录包含起终点、用途相关参数、内部栅格尺寸与原点。实际进入搜索时，另写同一前缀的 `.grid.u8` 和 `.potential.f32`。两者都是行优先数组。格值在原生起点清理、边界描边后、势场搜索前复制。势场在原生计算结束、内存释放前复制，包含原生截断之外完整数组以及未到达格的哨兵值。默认 1400×1400 栅格每个失败约 9.8 MB。专项启动后确认 CSV 在记录，出现目标故障后及时封存目录。

```bash
/usr/bin/python3 tools/field_trace/inspect_native_failure.py RUN_DIR/native_failure_*.json
```

上例一次传入一个 JSON。带 `--grid-out snapshot.grid` 可将原始 byte 栅格和目标导出给已存的规划 A/B harness。已发布 `OccupancyGrid` 才经过 ROS 膨胀代价值量化，该文件保留了实际进入搜索的字节。
