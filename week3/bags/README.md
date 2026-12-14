# bags/ —— 本周录制的运动数据

本目录保存任务4 用 `rosbag record` 录下的仿真运动，回放时由
`rosbag play --clock` 提供仿真时钟。

## 文件

| 文件 | 内容 |
| --- | --- |
| `week3_car_motion.bag` | `/cmd_vel`、`/odom`、`/tf`、`/tf_static`，直行 + 转向 + 停车 |

## 录制命令

```bash
rosbag record -O week3_car_motion /cmd_vel /odom /tf /tf_static
```

## 回放命令

```bash
rosparam set /use_sim_time true
rosbag play --clock week3_car_motion.bag
```

## 为什么必须录 `/tf_static`

URDF 里的固定关节（`base_footprint → base_link`、车轮、三个传感器安装）
由 `robot_state_publisher` **只在启动时发一次**到 `/tf_static`。
不录这个话题，回放时车轮和传感器坐标系会整体缺失，RViz 里只剩车体一个孤立的坐标系。

`rosbag info` 里 `/tf_static` 的条数恒为 **1**，就是"只发一次"的直接证据。
