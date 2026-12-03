# RViz 回看卡顿

从现有正式安装加载 ROS 消息。回放使用独立 Master 15242。

```bash
cd ~/workspace/slicer-navigation-next
source current/install/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:15242 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
roscore -p 15242
```

第二终端沿用上面的环境。在播放前启动下列工具。

```bash
rosparam set /use_sim_time true
run="$HOME/.local/share/slicer/field-data/20261203T124048.108719Z"
view=build/worktrees/dec03-stall/tools/stall_view
data=field-data/verification/dec03-stall-analysis
"$view/overlay.py" --motion "$run/motion.yaml" --rollouts "$data/dwa/rollouts.csv" \
  --start-stamp 1796301651.0362248 &
rosrun rviz rviz -d "$view/stall.rviz"
```

第三终端同样加载消息和 15242，再播放。可用空格暂停在 35.1、158.0 或 251.0 秒，看对应的 DWA 原生重算轨迹。

```bash
rosbag play --clock --pause \
  "$HOME/.local/share/slicer/field-data/20261203T124048.108719Z/navigation.bag"
```

红色点来自局部图的致命格 100，橙色点是内切膨胀格 99，紫色点对应未知格 −1。黄色是录到的 DWA 选中路径。原生重算的合法和拒绝轨迹显示在单独图层，当前配置用默认 `--arm baseline_low`，只撤足迹外扩用 `--arm no_padding_low`。录包里的局部图经过 OccupancyGrid 量化。DWA 回放保留硬格和未知格，软代价只做近似还原。Guard 扫掠用记录的局部图、TF、LIO 和速度重算。实时验收时可显示现场发布的原生候选和 Guard 标记。下次要完整录制这些话题，在候选启动时加 `dwa_diagnostics:=true`，卡顿时用 `./run record-stall` 录 15 秒。
