# 第五关最终整合说明（C++ 总控 + Python 视觉）

> 2026-12-06 · 对应 `main` 的 `mission_control`（C++）+ `seesee`（Python）版本
> 本文是最终架构的权威说明；根目录 `README.md` 中“`mission_control.py` 是唯一飞控”一段是旧版描述，已不适用。

## 1. 架构总览

```
mission.launch
├── mission_spawner          # 随机布置；发 /mission/gate_targets、/mission/pad_targets、/mission/qr_text
├── cloud_register_mapping   # /livox/lidar → /cloud_registered（world 系点云）
├── seesee.py                # Python 视觉节点：只做 QR + YOLO，不发飞控指令
└── mission_control (C++)    # 唯一飞控节点：起飞、点云避障、穿门、请求视觉、对准降落
```

- **`mission_control`** 是唯一发布 `/mavros/setpoint_raw/local` 的节点；
- **`seesee.py`** 只通过 `/vision/request` / `/vision/result` 和总控通信；
- **`cloud_register_mapper`** 把 Livox 点云转到 world 系，供 C++ 总控做实时避障；
- **`spawn_random.py`** 负责随机场景，并把门/图片板的局部 ENU 目标发给总控。

## 2. 任务流程

1. 启动后等待 MAVROS、里程计、相机、`/mission/gate_targets`、`/mission/pad_targets`；
2. 终端输入 `1` 确认起飞；
3. OFFBOARD 解锁，起飞到 1.2 m，悬停 3 s；
4. 依次飞向门目标点：`navigate()` 内部调用 `collision_avoidance()`，用 `/cloud_registered` 的 360 个 bin 做实时避障；
5. 飞到二维码区域，通过 `/vision/request = "qr"` 请求视觉，最多 5 次、每次 6 s；
6. 依次飞到三块图片板前，请求 `scan:<name>`，YOLO 匹配目标后做像素对准；
7. 调用 `precision_land()` 降落，输出 `MISSION SUCCESS`。

## 3. 话题

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 雷达 → mapper | 原始 Livox 点云 |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | mapper → 总控 | world 系点云，避障输入 |
| `/mission/gate_targets` | `std_msgs/String` | spawner → 总控 | 每行 `x y`，局部 ENU |
| `/mission/pad_targets` | `std_msgs/String` | spawner → 总控 | 每行 `name x y`，局部 ENU |
| `/mission/qr_text` | `std_msgs/String` | spawner → 总控 | 二维码答案，**仅视觉失败时兜底** |
| `/vision/request` | `std_msgs/String` | 总控 → seesee | `"qr"` 或 `"scan:<name>"` |
| `/vision/result` | `std_msgs/String` | seesee → 总控 | `"qr:<name>"` / `"qr:none"` / `"pad:<name>:<conf>:<cx>:<cy>:<w>:<h>"` / `"pad:none"` |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 总控 → PX4 | 20 Hz |

## 4. 关键文件

| 文件 | 作用 |
|---|---|
| `5level/src/avoidance_only/src/mission_control.cpp` | C++ 总控：起飞、点云避障、门/板导航、视觉请求、降落 |
| `5level/src/airhust_complete_mission/scripts/seesee.py` | Python 视觉节点：QR + YOLO，只发 `/vision/result` |
| `5level/src/airhust_complete_mission/scripts/pad_detect.py` | QR 解码 + YOLO 检测；pangu 阈值 0.08、推理 0.05 |
| `5level/src/simulation/src/cloud_register_mapper.cpp` | `/livox/lidar` → `/cloud_registered` |
| `5level/src/airhust_complete_mission/scripts/spawn_random.py` | 随机布置 + 发布门/板/二维码目标 |
| `5level/src/airhust_complete_mission/launch/mission.launch` | 最终入口 |
| `5level/src/simulation/launch/mission.launch` | 兼容入口，转发到最终入口 |

> `mission_control.py` / `mission_planner.py` 是上一版 Python 总控，仍保留在仓库里，但**不在当前 launch 中运行**。

## 5. 构建与运行

```bash
cd ~/airhust_5level/5level

source /opt/ros/noetic/setup.zsh
source ~/airhust_ws/devel/setup.zsh     # livox_ros_driver2 等依赖
catkin_make
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo

roslaunch airhust_complete_mission mission.launch
```

启动后终端出现：

```
安全检查：输入 1 并回车后解锁起飞
```

输入 `1` 才会起飞；输入其他内容取消。

低负载测试可加 `gui:=false`。

## 6. 实测结果

2026-12-06 的一轮：

- 整轮耗时：约 5 分 07 秒（含 Gazebo 冷启动、YOLO 加载）
- 二维码：`doubao`
- 图片板：先识别到 `pangu` 并跳过，目标 `doubao` 置信度约 0.93
- 落点：`world=(5.50, -4.00)`
- 结果：`MISSION SUCCESS`

## 7. 已知限制（答辩要如实说）

1. **门/图片板目标点来自 spawner**：总控用的是 `/mission/gate_targets`、`/mission/pad_targets`，不是从点云里检测出来的；点云只用于避障。
2. **二维码有答案兜底**：视觉请求 5 次都失败时，C++ 总控会用 `/mission/qr_text`。这在仿真里能保证完成，但实机不能依赖。
3. **需要人工输入 `1`**：`mission_control.cpp` 里是 `std::getline(std::cin)`，无人值守启动不会自动起飞；现场演示要准备好输入。
4. **VM 资源有限**：2.9 GB 虚拟机在 Gazebo + YOLO + 点云同时跑时会出现 `Time jump detected` / 心跳超时；这轮成功不代表每轮都稳定。
5. **pangu 阈值**：`pad_detect.py` 用推理 `conf=0.05`、pangu 后置 `0.08`，其他类 0.5；pangu 在不同角度下置信度波动很大。

## 8. 一句话答辩口径

> 最终版本是 C++ 总控 + Python 视觉节点：C++ 负责起飞、点云避障、穿门、请求视觉和降落；Python 的 `seesee` 只做二维码和 YOLO，通过 `/vision/request` / `/vision/result` 通信。点云参与了避障，但门和图片板的目标点来自 spawner 布局，二维码有答案兜底——这些取舍我们在文档里写清楚了。
