# AG_Client

AG_Client 是 UAV 与 UGV 之间的 ROS Noetic 任务桥。V2 支持设置和更新终点、编辑途经点（MVP）、暂停、恢复、停止和上报二维码展示点。

| 设备 | ROS 包 | 一键启动入口 | 默认电台 IP |
|---|---|---|---|
| UAV | `ag_uav_client` | `uav.launch` | `192.168.10.32` |
| UGV | `ag_ugv_task` | `ugv.launch` | `192.168.10.33` |

两端都在宿主机直接运行 ROS Noetic，各用自己的 ROS master。启动入口默认拉起本地任务节点和 FKIE。UGV 先启动原车定位、导航和底盘，再在同一个车端 master 上启动 `ugv.launch`，由任务节点把路线逐点交给 `/ugv/move_base`。

- [实现与操作指南](docs/implementation_guide.md) · 构建、两端启动、发命令、验收与测试。
- [V2 协议](docs/protocol_v2.md) · 话题、动作和状态字段。
