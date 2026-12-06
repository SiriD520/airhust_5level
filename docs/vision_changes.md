# 视觉段改动记录（2026-12-06）

本文记录第五关团队仓库在 2026-12-05 夜间的构建修复、点云链验证和视觉参数调整，方便队友同步，也可作为答辩时“我改了什么”的依据。

## 1. 构建修复

`simulation` 包的 `<name>` 原来也是 `airhust_complete_mission`，与视觉包重名，catkin 会冲突。已改为 `airhust_simulation`，并同步所有引用：

- `5level/src/simulation/package.xml`：`<name>airhust_simulation</name>`
- `5level/src/simulation/CMakeLists.txt`：`project(airhust_simulation)`
- `5level/src/simulation/launch/*.launch`：`$(find simulation)` → `$(find airhust_simulation)`
- `cloud_register_mapping.launch`：节点 `pkg` → `airhust_simulation`（可执行文件本来就在这个包里编译）
- `simulation/launch/mission.launch`：include 路径改为 `$(find airhust_simulation)/launch/cloud_register_mapping.launch`

注意：工作空间根目录是 `~/airhust_5level/5level`，不是 `~/airhust_5level`。

## 2. 点云链验证

PX4 的 `iris.sdf` 通过 `model://livox_mid360` 带 Livox MID-360，`livox_mid360/model.sdf` 用 `liblivox_laser_simulation.so` 发布 `/livox/lidar`。

实测：

- `/livox/lidar`：约 9.9 Hz，类型 `livox_ros_driver2/CustomMsg`
- `cloud_register_mapper` 订阅后发布 `/cloud_registered`：约 9–10 Hz

启动 mapper：

```bash
roslaunch airhust_simulation cloud_register_mapping.launch model_name:=iris
```

`model_name=iris` 必须显式给，mapper 默认取 `model_states` 的 index 1，模型顺序一变就拿错飞机。

## 3. 视觉阈值调整

`pad_detect.py`：

- YOLO `predict(conf=0.15)` → `conf=0.05`
- pangu 类别阈值 `0.25` → `0.08`

原因：pangu 是橙色底 + 白色 X 的图标，在 Gazebo 光照/角度下置信度偏低，`0.25` 会直接漏检；`detect()` 取 max-conf box，低于阈值就返回 `None`，日志里连 `see` 都不会出现。

验证：一轮 `QR=pangu` 的运行中，y=2 先看到 `doubao conf=0.96`（正确跳过），y=0 看到 `pangu conf=0.96`，随后对准、降到 0.4 m、降落于 `(15.00, 0.00)`。

## 4. 超时缩短

`seesee.py`：

- `goto` 超时 `35.0` → `12.0` s
- `read_qr` 超时 `20.0` → `10.0` s
- `see_pad` 尝试次数 `40` → `15`

原因：VM 只有 2.9 GB 内存，Gazebo + YOLO 很慢；原配置下一轮失败要 15 分钟，缩短后 3–5 分钟，方便多跑几轮。

## 5. 当前状态

> 2026-12-06 更新：以下“未完成”项已由 `mission_control.py` 统一状态机
> 完成。最终验证见 `docs/final_integration.md`。

已完成：

- 团队仓库可编译
- `/livox/lidar`、`/usb_cam/image_raw`、`/cloud_registered` 均可用
- 视觉基线通过：二维码 10 分 + 正确图片降落 40 分

未完成：

- `seesee.py` 仍走“跳关通道 → QR → 图片”，没有避障、没有门/环
- `avoidance.cpp` 是独立节点，坐标仍是 task 坐标，且会与 `seesee` 抢 `/mavros/setpoint_raw/local`
- `gate_detector` 没进主 launch，crop 用的是 world 坐标，和 odom 混用
- `land()` 里 `p.z < 0.15` 在 odom z 为负时会立即成立，导致 `landing done` 提前打印、disarm 被 PX4 拒绝；PX4 自己会完成降落，但判断应改为等 `self.state.armed == False` 或 `/mavros/extended_state`
- 成功日志 `seesee-7.log` 还在 VM 上，待拷贝到 `docs/vision_pangu_success.log`

## 6. 运行方式

```bash
cd ~/airhust_5level/5level
source /opt/ros/noetic/setup.zsh
source devel/setup.zsh
source ~/PX4-Autopilot/Tools/setup_gazebo.bash ~/PX4-Autopilot ~/PX4-Autopilot/build/px4_sitl_default
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:~/PX4-Autopilot:~/PX4-Autopilot/Tools/simulation/gazebo/sitl_gazebo

roslaunch airhust_complete_mission mission.launch
```

低负载验证建议加 `gui:=false`：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false
```

## 7. 坐标约定（odom）

`odom = (task_x − 0.5, task_y + 4)`。

| 目标 | odom |
|---|---|
| 起飞 H | (0, 0) |
| 避障入口 → 出口 | (0.5, 0) → (6.5, 0) |
| 门（固定） | x = 11.5；通道 y：左 4~3 / 中 3~2 / 右 2~1 |
| 环 | x 8.5~11，y −1.3~0.3，z 1.2 |
| 二维码 | (13, 0) |
| 图片 | (15, 2) / (15, 0) / (15, −2) |
| 跳关通道 | y −2 ~ −4 |

后续接避障/门/环时，所有目标都用这张表的 odom 坐标，不要再混 task 坐标。
