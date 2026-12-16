# 333c978 候选交接和回退

仅供后续现场授权使用。到 12 月 16 日只在独立副本做过解析演练。尚未接管或批准替换。两份软件共用同一 C30D V1.10 配套，无需刷板。

- 正式工作区为 `~/workspace/slicer-navigation-next`。原发布为 `releases/394c85924cf88228e9cfc272598b5f54bc6de0a3`。
- 离线封包为 `build/worktrees/stable-1214/releases/333c9782b4b08832e48830a6b42c4c76b4181db5`。保留该目录和原发布。经授权部署时整份复制到正式工作区的同名 releases 子目录，禁止覆盖已有发布。核对 release.json、install/.slicer-candidate-revision、依赖、配置摘要和安装文件。不要指向会重新编译的工作树 install。
- 首先重新核对 `readlink -f current`、`cat "$XDG_RUNTIME_DIR/slicer-field/release"`、`./current/run service status`、启动参数和自启动任务。若现场基准已变，保留实际路径、环境和启动中的服务清单，再作对照。交接前退出可能自动发目标的客户端，确认无人遥控、任务已结束、底盘反馈新鲜且停稳，现场有人看护并保留独立急停。停稳未确认时不得以重启替代。
- 正式切换和回退均先从当时的发布调用 `./current/run service stop master`。需完成 quiesce 的取消、Hold、速度来源和停车确认，检查关联角色已退出。遇到反馈丢失、命令报错或仍有客户端占用时暂停交接。主节点生存期内锁定 release，仅切链接或只重启 navigation 不能切换整套软件。
- 经批准后在原工作区用临时符号链接和同一目录下的 `mv -T` 原子替换 current，核对解析路径。用 `./current/run service start master`，再次核对运行时 release。按现场清单逐项恢复 base、rtk、localization、navigation 和确有需要的 vision。先确认底盘控制权、停车、Hold 和急停状态，禁止自动恢复目标。回退时改回此前保存的原发布，按同样顺序检查。不要停用既有自启动或改 firmware。
- [隔离演练](bench/relocate.sh)只在 bwrap 私有网络、设备、PID、临时 HOME 和运行时目录内执行，两个发布目录均只读挂载于 /tmp/lab/releases。使用服务原有 master 启动逻辑和 localhost，核对 pin、五个包、动态库解析、导航节点清单、21 份配置、52 个类型的 MD5 及巡航值，然后退出私有 master。[结果](relocate-333.txt)不涵盖真实 systemd 依赖退出、车端 quiesce、传感器、定位质量、底盘、BT 和视觉联调。
