# 回归旧导航

| 范围 | 来源和核对结果 |
| --- | --- |
| 导航与运动车端 | `ea2825dfd0c5845a4f2058d9a615549000817d0b`。完整沿用 2D `/scan`、全局规划、DWA、Guard、底盘控制、起步和空转恢复，包括配置和启动链路。 |
| 空地接口 | 以 `adf4a62fa801137d9dba093f91dec560a78228b8` 为参照。V2 ROS 消息、桥接、客户端、公用 ROS 接口定义和操作 UI 与 `ea2825d` 逐文件一致。两版的 UI 入口均启动 `slicer_client/air_ground_bridge.py`。 |

`SET_TARGET` 通过 `/air_ground/v2/command` 请求 WGS84 导航，`STOP` 取消本桥受理的匹配任务。命令回执与终态见 `/air_ground/v2/state`，车端状态镜像为 `/air_ground/v2/ugv_status`。字段和结果语义见 [接口表](INTERFACE.md#空地-typed-v2-接入)。

隔离验证使用现场 `ea2825d` 发布的安装和 Mock。现场汽车、飞机与电台的联调另行验收。

217 项单测通过。隔离 ROS 验证覆盖本地目标、V2 经纬度目标受理和完成、匹配任务取消、拒绝未支持命令及车端状态镜像。
