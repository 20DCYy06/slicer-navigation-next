# 第一阶段空地接口与操作界面交付

## 现车与候选

车端 `slicer-navigation-next/current` 解析到 `/home/ugv/workspace/slicer-navigation-next-bt-motion-20261130/releases/2747fd43868b279ccd5947377a2a15e10f5680ac`，发布清单中的源码提交一致。该现场发布与独立测试候选分别使用各自的安装目录。

候选从 `2747fd43868b279ccd5947377a2a15e10f5680ac` 建立。分支为 `feat/operator-remote-target-phase1`，工作树为 `/home/ugv/workspace/slicer-navigation-next-phase1`。卫星底图提交 `dc5e86d` 在候选上对应 `c4c2576`。

候选安装为 `/home/ugv/workspace/slicer-navigation-next-phase1/install`。构建产出包含 `slicer_operator_ui`、`slicer_client`、`slicer_interfaces`、`slicer_air_ground_msgs` 和软件 Mock 入口。仅加载候选安装和 Noetic 时，`rospack find slicer_operator_ui` 解析到候选的 `install/share/slicer_operator_ui`，`rospack plugins --attrib=plugin rviz` 解析到该目录的 `satellite_basemap_plugin.xml`。安装的 `operator_ui.py` 与候选源码逐字节一致。

## WSL 模拟飞机接口材料

材料目录 `/home/ugv/workspace/handoffs/20261201_phase1_ag_client/`。

- `AG_Client_Phase1_20261201.tar.gz`，SHA-256 `9eff432c09da5a26c729e83848ff37a5e9878cd44522e3f80903fbc8d55db396`。
- `AG_Client_Phase1_20261201.tar.gz.sha256` 和 `INTERFACE_SNAPSHOT.md`。

飞机端文件来自 AG_Client 提交 `bd6f04ca5c80bdeb0bbd1bce04a93e2778fe4107`。接口快照记录队友工作树的本地变动、七个消息 MD5、网关序号行为、FKIE 默认与观测值及给飞机队友的录包清单。38 个归档文件、执行权限、校验和、解包后的 ARM64 Noetic 构建安装以及 UAV launch 解析均已验证。实际 WSL 端运行及飞机电台双机传输待联调。

只读查询团队回环 Master 时有车端导航和状态节点，未看到空地桥、旧 `ag_ugv_task`、FKIE 或 `/air_ground/` 话题注册。现车发布包含兼容 V2 的精简桥，支持一个活动 `SET_TARGET`，以及取消本桥持有的匹配目标 `STOP`。

## 活动目标显示

本 UI、通讯桥和 BT 的 `/ugv/navigate` 目标共用一条显示路径。新鲜的 `/ugv/status.goal_id` 确认当前任务，匹配 Action feedback 内外两层 GoalID 后，现有 RViz 目标入口绘制 `projected_target`。旧反馈、旧终态和旧配准版本不能替换当前标记。界面保留已观察到的 WGS84 原始目标读数。短时 GNSS 降级且静态配准版本可用时，目标投影仍可显示。

卫星层使用独立的异步瓦片加载。关掉底图或瓦片、插件不可用时，白底上依然能看见有效的活动目标。`/ugv/navigate_direct` 的反馈定义不提供 `projected_target`，本轮覆盖使用 `/ugv/navigate` 的 BT 导航入口。

## 隔离静态验证

在本机回环 `http://127.0.0.1:16531/` 和 `http://127.0.0.1:16533/`、独立 Xvfb 下运行候选安装的原生 Qt/RViz。状态、Action 反馈及瓦片来自静态夹具。观察器核对 UI 的导航派发、取消、控制服务和速度指令，结果为零意外事件。验证覆盖以下场景。

| 场景 | 结果 |
| --- | --- |
| 外部本地目标、零配准版本和无 GNSS | 白底目标位置符合夹具的 `map` 投影 |
| 目标替换、迟到反馈和旧终态 | 新目标保持，身份不明或当前目标终止后清除 |
| WGS84 尚未配准、短时 GNSS 降级、配准失效和版本切换 | 无投影时隐藏，同版本短时降级保持目标，旧版本被拒绝，新投影可显示 |
| 本地测试瓦片、关底图、下载 HTTP 503、插件缺失 | 测试瓦片绘于目标下方，三个回退场景均保留白底有效目标 |

75 项针对性单元测试通过，覆盖操作界面、服务面板、客户端、V2 UI 及卫星底图。截图和两份静态验证记录位于 `/home/ugv/workspace/handoffs/20261201_phase1_ui/`，坐标和影像均为夹具数据。候选试用及恢复既有 UI 的步骤见 [操作手册](PHASE1_OPERATOR_UI.md)。

本阶段的验收限于上述静态环境。待第二阶段确认二维码及目标修订契约、BT 的受理与替换取消、观测点和停车点关系，以及重启后的序号处理。
