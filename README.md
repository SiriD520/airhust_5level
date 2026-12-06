> 架构说明以 `docs/final_integration.md` 为准：当前版本是 C++ `mission_control` + Python `seesee` 视觉节点；下文出现的 `mission_control.py` 为旧版 Python 总控，已不在 launch 中运行。

# AIRHUST 5level

AIRHUST 2026 第五关最终整合工程。项目使用 ROS Noetic、PX4 SITL、Gazebo、MAVROS、OpenCV 和 YOLO，通过一个总控状态机完成：

1. 安全等待：终端输入 `1` 后才允许解锁起飞。
2. 起飞并稳定到 1.2 m。
3. 将 Livox `/livox/lidar` 实时转换到 world 坐标，生成二维占据网格并规划避障路径。
4. 穿过随机门洞并到达二维码区域。
5. 使用 OpenCV 识别二维码内容。
6. 使用 YOLO 扫描三块图片板并选择目标。
7. 对准目标后自动降落。

主入口是 `airhust_complete_mission/launch/mission.launch`。`airhust_simulation` 的同名 launch 是兼容入口，也会转发到同一个总控状态机。

## 最终验证

工程已在 Ubuntu 20.04 + ROS Noetic + PX4 SITL 虚拟机完成整轮验证：

- 终端出现安全提示并等待输入 `1`
- MAVROS 进入 `OFFBOARD`，解锁并起飞到 1.2 m
- 根据实时 Livox 点云规划避障路径，并发布 `/cloud_registered` 供检查
- 通过两处门，日志记录 `passed door 1/2`
- 二维码识别为 `doubao`
- 先正确排除 `pangu`，随后以约 0.93 置信度识别并选择 `doubao`
- 在目标图片板 `world=(5.50, -4.00)` 完成降落
- 总控输出 `MISSION SUCCESS`

本轮 VM 实测：

- 从 `roslaunch` 启动到自动流程结束：约 `5 分 07 秒`
- 从起飞确认到任务完成：约 `4 分 19 秒`
- 时间包含 Gazebo 冷启动、YOLO 模型加载和低速虚拟机渲染开销

![Level 5 landing detection](docs/level5_landing_detection.jpg)

## 目录

```text
airhust_5level/
├── 5level/                         # Catkin 工作空间
│   └── src/
│       ├── airhust_complete_mission
│       │   ├── launch/mission.launch
│       │   ├── models/pad_yolo.pt
│       │   └── scripts/
│       │       ├── mission_control.py  # 总控状态机
│       │       ├── mission_planner.py  # 随机场景路径规划
│       │       ├── pad_detect.py       # 二维码与 YOLO
│       │       ├── spawn_random.py     # 随机场景
│       │       └── train.py
│       ├── avoidance_only
│       └── simulation
└── docs/
```

## 环境要求

- Ubuntu 20.04、ROS Noetic、Gazebo 11
- PX4-Autopilot SITL，默认位于 `~/PX4-Autopilot`
- MAVROS、`mavros_msgs`
- Python 3、`opencv-python`、`ultralytics`
- ROS 包：`cv_bridge`、`gazebo_ros`、`gazebo_msgs`、`rospkg`

## 构建与运行

```bash
git clone https://github.com/SiriD520/airhust_5level.git
cd airhust_5level/5level

source /opt/ros/noetic/setup.zsh
source ~/airhust_ws/devel/setup.zsh
catkin_make
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo

roslaunch airhust_complete_mission mission.launch
```

`roslaunch` 启动后，在各节点和相机准备完成时，终端会显示：

```text
输入 1 确认起飞:
```

只有输入 `1` 并回车才会进入 OFFBOARD 和解锁流程。输入其他内容会取消任务。

可调整参数：

```bash
roslaunch airhust_complete_mission mission.launch \
  conf:=0.5 \
  fly_z:=1.2 \
  scan_tries:=15 \
  clearance:=0.32 \
  pillar_clearance:=0.55
```

- `conf`：YOLO 置信度阈值
- `fly_z`：巡航高度
- `scan_tries`：每块图片板最多检测次数
- `clearance`：门和墙体的路径安全间距
- `pillar_clearance`：柱子的路径安全半径
- `require_start`：起飞安全确认，默认 `true`

兼容入口：

```bash
roslaunch airhust_simulation mission.launch
```

## 重新训练

```bash
cd airhust_5level/5level/src/airhust_complete_mission
python3 scripts/train.py
```

模型权重已包含在 `models/pad_yolo.pt`，训练图片按需生成，不纳入 Git。

## License

MIT
