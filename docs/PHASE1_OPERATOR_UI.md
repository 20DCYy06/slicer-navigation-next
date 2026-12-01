# 第一阶段操作界面试用

候选位于 `/home/ugv/workspace/slicer-navigation-next-phase1`，基于 `2747fd4`。安装包含 ROS Noetic 的界面、显示插件、客户端和消息。以下试用使用本机回环 ROS Master。三个终端采用同一组环境设置。

```bash
cd ~/workspace/slicer-navigation-next-phase1
source /opt/ros/noetic/setup.bash
source install/setup.bash --extend
unset ROS_HOSTNAME SLICER_SERVICE_RUN SLICER_AIR_GROUND_RUN SLICER_RECORD_RUN
export ROS_MASTER_URI=http://127.0.0.1:16531 ROS_IP=127.0.0.1
rospack find slicer_operator_ui
rospack plugins --attrib=plugin rviz | rg slicer_operator_ui
```

`rospack find` 应返回候选的 `install/share/slicer_operator_ui`，插件列表中的 XML 应在同一目录。确认端口空闲后，在终端一启动 `roscore -p 16531`。终端二可启动软件模拟车端，第三个终端从桌面打开候选 UI。

```bash
# 终端二，软件 Mock
roslaunch slicer_bringup ugv_mock.launch vision:=false

# 终端三，候选 UI
rosrun slicer_operator_ui operator_ui.py
```

外部 `/ugv/navigate` 任务进入 `/ugv/status` 后，地图箭头跟随同一 GoalID 的有效 `projected_target`。本地目标以 `map` 米制显示。WGS84 投影使用导航报告的配准版本，界面曾收到的原始经纬度在右栏保留。终态、切换 GoalID、失去权威状态或投影失效时，活动箭头消失。表单仍可用于正常的本地选点预览。

卫星底图启用方式见 [现场操作说明](FIELD_OPERATIONS.md#卫星底图)。配置地图源时，在启动候选 UI 的终端导出 URL 和署名。关闭卫星开关、瓦片服务不可达或插件加载失败时，白底照常显示有效活动目标。

结束试用后关闭候选 UI、Mock 和该回环 Master。另开正常桌面终端，用团队原入口打开既有 UI。

```bash
cd ~/workspace/slicer-navigation-next
./current/run ui
```

候选的静态验收使用了模拟状态和投影。截图中的箭头及地图数据用于验证界面显示。

重新构建候选时，在候选目录先加载 `/opt/ros/noetic/setup.bash`。构建依赖包括 Noetic 的 RViz、pluginlib、消息生成和 `qtbase5-dev`，界面运行使用系统 Python 3 与 PyQt5。

```bash
catkin_make install -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  '-DCATKIN_WHITELIST_PACKAGES=slicer_interfaces;slicer_air_ground_msgs;slicer_client;slicer_operator_ui;slicer_bringup' -j2
```
