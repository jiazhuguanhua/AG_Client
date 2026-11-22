# V2 实现与操作指南

UAV 和 UGV 都直接在宿主机运行 ROS Noetic。两端各用自己的 ROS master，launch 默认启动本地 V2 节点和一套 FKIE。

## 构建

两端安装 ROS Noetic、`fkie_master_discovery` 和 `fkie_master_sync`。将本仓库的同一版本放进两端 catkin 工作区的 `src/`，重新编译并重启 V2 节点。

**UAV** 在 catkin 工作区根目录构建。

```bash
source /opt/ros/noetic/setup.bash
catkin_make --only-pkg-with-deps ag_uav_client -DPYTHON_EXECUTABLE=/usr/bin/python3
```

**UGV** 使用独立的 V2 catkin overlay，避免与原车工作区的 `slicer_air_ground_msgs` 同名包放在同一 `src/`。将下面的原车工作区路径替换为实际路径，在 V2 overlay 根目录运行。

```bash
source /opt/ros/noetic/setup.bash
source /path/to/ugv_ws/devel/setup.bash
catkin_make --only-pkg-with-deps ag_ugv_task -DPYTHON_EXECUTABLE=/usr/bin/python3
```

## 两端启动

**UAV** 在飞机电脑上运行。

```bash
source ~/catkin_ws/devel/setup.bash
unset ROS_HOSTNAME
ROS_MASTER_URI=http://192.168.10.32:11311 ROS_IP=192.168.10.32 \
  roslaunch ag_uav_client uav.launch
```

可用 `fix_topic:=...` 和 `phase_topic:=...` 接入本机现有 `NavSatFix` 和 `std_msgs/String` 数据。默认订阅 `/uav/fix` 和 `/uav/phase`，无输入就显示未知。

**UGV** 先按原车流程在车端 master 上启动定位、RTK 导航和底盘，确认 `/ugv/move_base` 就绪。然后在车上另开终端，依次加载原车工作区和 V2 overlay，再用同一个车端 master 启动 AG_Client。以下路径按实际工作区替换。

```bash
source /opt/ros/noetic/setup.bash
source /path/to/ugv_ws/devel/setup.bash
source /path/to/ag_v2_ws/devel/setup.bash
unset ROS_HOSTNAME
ROS_MASTER_URI=http://192.168.10.33:11311 ROS_IP=192.168.10.33 \
  roslaunch ag_ugv_task ugv.launch
```

车端 V2 节点复用原车的 `ugv_navigation` 和 `ugv_slicer_control`。同一台车只运行一套任务执行器。

每端只运行一套 FKIE。复用已有的 V2 FKIE 时，给对应 launch 加 `start_fkie:=false`。更换电台 IP 时，更新本端的 `ROS_MASTER_URI` 和 `ROS_IP`，并用 UAV 侧的 `ugv_ip:=...` 或 UGV 侧的 `uav_ip:=...` 指定对端地址。参见 [FKIE 排查](chore/fkie_radio.md)。

## 只读验收和下发

在 UAV 本机 ROS 环境检查两端状态。用新鲜的 `updated_at` 确认链路，查看 UGV 的当前位置、活动点和剩余路线：

```bash
rosservice call /ag_master_sync/get_sync_info
rostopic echo -n 1 /air_ground/v2/state
rostopic echo -n 1 /air_ground/v2/uav_state
```

UAV 端用 `rosrun ag_uav_client test_menu.py` 查看两端状态和发送七种导航命令。发送后查看 UGV 状态的 `last_command`。二维码展示点用 `v2_send.py REPORT_QR` 上报，受理结果见 `last_qr_report`。两种工具均通过 UAV gateway 发送。

车端具备行驶条件后，也可用 `v2_send.py` 在脚本中下发单条命令。经纬度变量填现场实测的可通行点：

```bash
rosrun ag_uav_client v2_send.py SET_TARGET run-01 --lat "$TARGET_LAT" --lon "$TARGET_LON"
rosrun ag_uav_client v2_send.py REPORT_QR run-01 --qr-id QR002 \
  --lat "$DISPLAY_LAT" --lon "$DISPLAY_LON" --measured-at "$MEASURED_AT" --revision 1
rosrun ag_uav_client v2_send.py INSERT_MVP run-01 --mvp-id p1 --lat "$MVP_LAT" --lon "$MVP_LON"
rosrun ag_uav_client v2_send.py PAUSE run-01
```

重复 `SET_TARGET run-01` 更新同一任务的终点。程序向 UAV 本机 `/air_ground/v2/uav_intent` 发布 `slicer_air_ground_msgs/V2Command`。现有 maxt 二维码巡检也通过该入口下发。在 UGV 的 `last_command` 看是否受理，在 `phase` 和 `active_point` 看是否执行。

`MEASURED_AT` 填测量的 ROS 时间秒数。终点与展示点均支持 `--image /path/to/photo.jpg` 及可选的 `--image-id`。巡检会自动附上同一拍摄帧生成的 JPEG。UGV 显示程序可从 `/air_ground/v2/state` 读取展示点，并订阅 UGV 本机的 `/air_ground/v2/qr_capture` 取得已受理的 JPEG。

## 实现边界与离线测试

UGV 在任务层维护路线，复用车端定位配准、地图转换、`/ugv/move_base` 和 Mux 执行。FKIE 只同步 V2 命令及两端状态。本地 intent、导航 Action、TF 和控制话题留在各自设备上。

```bash
catkin_make run_tests_ag_ugv_task
source devel/setup.bash
/usr/bin/python3 src/AG_Client/ag_ugv_task/test/check_v2_ros.py
```

隔离联调自建 loopback ROS master，用车端执行器和模拟导航验证，不启动飞行或底盘节点。
