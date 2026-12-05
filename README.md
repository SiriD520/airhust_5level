# AIRHUST 5level

AIRHUST 2026 第五关视觉任务独立工程。项目使用 ROS Noetic、PX4 SITL、Gazebo、MAVROS、OpenCV 和 YOLO，实现：

1. 从起步区起飞并进入右侧通道。
2. 飞到二维码区域，解码 `doubao`、`qianwen` 或 `pangu`。
3. 使用 YOLO 扫描三块图片板，找到二维码指定的目标。
4. 根据检测框像素偏差修正位置。
5. 对准目标后自动降落。

障碍物和门/环阶段被有意跳过，无人机直接沿通道进入视觉识别区。

## 验证结果

工程已在 Ubuntu 20.04 + ROS Noetic + PX4 SITL 虚拟机中完整运行：

- 下视相机以约 15-20 Hz 发布 `/usb_cam/image_raw`
- MAVROS 成功进入 `OFFBOARD`、解锁并起飞到 1.2 m
- 二维码识别为 `qianwen`
- YOLO 正确排除 `pangu`，以约 0.98 置信度识别 `qianwen`
- 自动对准后降落，飞控报告 `Disarmed by landing`

![Level 5 landing detection](docs/level5_landing_detection.jpg)

## 目录

```text
airhust_5level/
├── 5level/                         # Catkin 工作空间
│   └── src/airhust_complete_mission
│       ├── launch/mission.launch
│       ├── models/
│       │   ├── pad_yolo.pt         # 已训练权重
│       │   └── ...
│       ├── scripts/
│       │   ├── seesee.py           # 飞行与任务状态机
│       │   ├── pad_detect.py       # 二维码和 YOLO 检测
│       │   ├── spawn_random.py     # 随机场景生成
│       │   └── train.py            # 合成数据和 YOLO 训练
│       └── worlds/mission.world
└── docs/
```

## 环境要求

- Ubuntu 20.04
- ROS Noetic
- Gazebo 11
- PX4-Autopilot SITL，默认位于 `~/PX4-Autopilot`
- MAVROS 和 `mavros_msgs`
- Python 3、`opencv-python`、`ultralytics`
- ROS 包：`cv_bridge`、`gazebo_ros`、`gazebo_msgs`、`rospkg`

VTOL 下视相机使用 PX4 的 `model://iris`。部分教程镜像中的
`~/airhust_ws/src/simulation/models/iris/model.sdf` 是自包含模型，会导致 Gazebo
递归加载并耗尽内存，因此本工程的模型搜索顺序始终把 PX4 模型放在前面。

## 构建与运行

```bash
git clone https://github.com/SiriD520/airhust_5level.git
cd airhust_5level/5level

source /opt/ros/noetic/setup.zsh
catkin_make
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo

roslaunch airhust_complete_mission mission.launch
```

常用参数：

```bash
roslaunch airhust_complete_mission mission.launch \
  conf:=0.5 \
  fly_z:=1.2 \
  px_tol:=45 \
  tol:=0.18
```

- `conf`：YOLO 置信度阈值
- `fly_z`：巡航高度，单位米
- `px_tol`：目标居中允许的像素误差
- `tol`：航点位置容差，单位米

## 重新训练

模型权重已包含在 `5level/src/airhust_complete_mission/models/pad_yolo.pt`。
如需重新生成数据并训练：

```bash
cd airhust_5level/5level/src/airhust_complete_mission
python3 scripts/train.py
```

训练集由脚本按需生成，不纳入 Git 仓库。

## 主要实现

- `seesee.py`：20 Hz 位置设定点、OFFBOARD 解锁、起飞、航点、二维码投票、YOLO 扫描、像素对准和降落。
- `pad_detect.py`：OpenCV 二维码解码和 Ultralytics YOLO 推理。
- `spawn_random.py`：随机生成柱子、门、方环、二维码和图片板。
- `mission.world`：第五关场地及无人机起飞点。

## License

MIT
