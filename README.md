# AG_Client

ROS Noetic 空地数据链。两端分别连接自己的 ROS master，由 `ag_uav` 和 `ag_ugv` 通过电台 IP 互取二维码和设备状态。仓库包含 `ag_uav` 和 `ag_ugv` 两个 catkin 包，共用的 ROS 消息、服务和链路代码位于 `ag_uav`。

## 构建与启动

将本仓库放在两端 catkin 工作区的 `src/` 下。飞机状态采集使用 Noetic 的 `mavros_msgs`。车端先加载导航工作区，以取得正在使用的 `slicer_interfaces/UgvStatus`。地面监视器依赖 `python3-tk`、`python3-pil` 和 Ubuntu 的 `python3-pil.imagetk`。

```bash
source /opt/ros/noetic/setup.bash
# 车端还需 source 导航工作区的 install/setup.bash
cd ~/joe_ws
catkin_make install -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

分别在对应设备上运行。保留各自的 `ROS_MASTER_URI`。

```bash
# UAV（电台地址 192.168.10.32）
roslaunch ag_uav uav.launch

# UGV（电台地址 192.168.10.33）
roslaunch ag_ugv ugv.launch

# UGV 的监视器
rosrun ag_ugv ag_monitor.py

# 飞机交互工具，在 UAV 的 ROS master 下启动
rosrun ag_uav ag_tool.py

# 地面交互工具，在 UGV 的 ROS master 下启动
rosrun ag_ugv ag_tool.py
```

两端默认使用 TCP 17930。用 `peer_ip:=...` 指定对端 IP，用 `port:=...` 和 `peer_port:=...` 修改本端监听端口与对端端口。`bind_ip` 默认 `0.0.0.0`，可指定本机电台 IP。可覆盖 `poll_hz`（默认 2 Hz）和 `connect_timeout_s`（默认 1.0 秒）。报文用 HTTP 承载 ROS 二进制快照。链路恢复后继续轮询，二维码快照发生变化才重传。

## 二维码接口

| 本机 ROS 服务 | 类型 | 用法 |
| --- | --- | --- |
| `/ag_uav/upload_qr_report` | `ag_uav/UploadQrReport` | 飞机提交扫描得到的报告 |
| `/ag_ugv/get_qr_reports` | `ag_uav/GetQrReports` | 地面 BT 的 AG_UGV 节点随时读取飞机报告，返回 `snapshot.status`、`snapshot.missing_mask` 和 `snapshot.reports` |
| `/ag_ugv/upload_qr_info` | `ag_uav/UploadQrInfo` | 地面 BT 交付二维码内容和类别 |
| `/ag_uav/get_qr_info` | `ag_uav/GetQrInfo` | 飞机读取地面已传来的各类二维码，结果在 `snapshot.infos` |

飞机报告 `QrReport` 的类别为 `TARGET_QR=0`、`REPORT_QR_1=1`、`REPORT_QR_2=2`。字段包含 UTF-8 内容、扫描时间 `scanned_at`、WGS84 度数经纬度、飞机本地坐标 `local_position`（米与坐标系名）和 `sensor_msgs/CompressedImage` 照片。模拟点可以留空照片。扫描时间留空时取飞机桥收到报告的时间。

地面上传接受 `kind` 与 `content`，类别为 `TARGET_QR=0` 或 `REPORT_QR=1`。桥在 `QrInfo.scanned_at` 中填写收件时间。上传结果 `accepted=true` 表示本机已接受提交。

两端的二维码工具都可用菜单 `5` 查询接收确认。发送端在本机发布锁存的 `/ag_ugv/qr_delivery_confirmed` 或 `/ag_uav/qr_delivery_confirmed`（`std_msgs/Bool`）。接收端缓存快照后，下一次轮询携带该快照的 HTTP ETag。发送端看到当前版本的 ETag 后发布 `true`。新快照产生时变回 `false`，直到收到新版本确认。`false` 表示尚未收到确认，可能是数据尚未到达，也可能是对端缓存后、确认回来前断链。

```bash
rosservice call /ag_ugv/upload_qr_info "{kind: 0, content: 'TARGET-123'}"
rosservice call /ag_ugv/get_qr_reports
rosservice call /ag_uav/get_qr_info
```

服务读取即时返回，每次都可读到完整缓存，读取后数据仍留在桥进程内。空地断开后，UGV 的行为树仍可调用 `/ag_ugv/get_qr_reports` 使用已收到的扫码结果。同一类别的新数据覆盖该类别旧值。重启清空本机缓存、确认状态与计时，对端仍保有的数据可在链路连通后取回。

UGV 桥从启动时开始计时，`qr_timeout_s` 默认 999 分钟（59940 秒），可在启动时用秒数覆盖。读取服务始终返回当前已到达的报告。

| 状态 | 判定 |
| --- | --- |
| `WAITING_MSG=0` | 期限内还缺任意一类 |
| `WAITING_MSG_TIMEOUT=1` | 已到期，收到零份 |
| `GET_MSG_GOOD=2` | 三类已齐，迟到补齐也进入此状态 |
| `GET_MSG_BAD=3` | 已到期，只收到部分 |

`missing_mask` 低三位依次为 TARGET、REPORT 1、REPORT 2，位值 0 表示已收到，1 表示未收到。掩码随缓存更新，在四种状态中均可读取。二维码的发布快照为 `/ag_ugv/qr_reports`，与上述服务返回同一种 `QrReports` 消息。

## 设备状态与话题配置

状态采集节点各自订阅本地原始消息，向同端桥发布 `source_state`。桥在本机发布 `/ag_uav/{uav_state,ugv_state}` 或 `/ag_ugv/{uav_state,ugv_state}`。监视器只订阅 `/ag_ugv/uav_state`、`/ag_ugv/ugv_state` 和 `/ag_ugv/qr_reports`，可以使用 ROS remap 修改这三个名称。

| 设备 | 默认输入话题 | 类型 | 对应 launch 参数 |
| --- | --- | --- | --- |
| UAV | `/mavros/state` | `mavros_msgs/State` | `state_topic` |
| UAV | `/mavros/global_position/global` | `sensor_msgs/NavSatFix` | `global_position_topic` |
| UAV | `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | `local_position_topic` |
| UGV | `/ugv/status` | `slicer_interfaces/UgvStatus` | `status_topic` |

例如 `roslaunch ag_uav uav.launch state_topic:=/uav1/mavros/state`。话题类型需与表中一致。`state_hz` 调整采集输出频率，`input_timeout_s` 调整原始输入的新鲜度，`source_timeout_s` 调整桥检测状态采集停更的时间。测试时可用 `start_state:=false` 关闭原始输入采集，向本地的 `/ag_uav/source_state` 或 `/ag_ugv/source_state` 注入 `ag_uav/DeviceState`。

UAV 转发 MAVROS 飞行模式、连接、解锁、引导、手动输入和 `system_status`，从本地位姿四元数计算 ENU 朝向。UGV 转发导航阶段、底盘连接、急停、Hold、停稳、人工接管和 GNSS 类型，位置与 ENU 朝向使用 `UgvStatus` 的有效字段。ENU 朝向单位为弧度，东向为零，逆时针为正。桥在对端不可达时把对端的 `link_online` 和 `connected` 都置为 `false`，其他遥测值保留最后收到的数据。恢复通信后，从对端的新状态更新 `connected`。

## 本机测试

加载本包所用的 catkin overlay 后，在仓库目录运行。

```bash
/usr/bin/python3 tests/test_inventory.py
/usr/bin/python3 tests/check_ros_integration.py
```

联调测试需要加载两端的原始消息类型，包括 `mavros_msgs` 和 `slicer_interfaces`。它启动两个回环 ROS master，覆盖双向 service、等待状态、照片、断线恢复以及实际类型的状态采集。监视器和交互工具可在相同的隔离环境中启动。
