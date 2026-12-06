> 系统架构、任务流程与运行说明见 [`docs/final_integration.md`](docs/final_integration.md)。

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
│       │       ├── pad_detect.py       # 二维码与 YOLO 算法
│       │       ├── seesee.py           # 视觉识别节点
│       │       ├── spawn_random.py     # 随机场景
│       │       └── train.py
│       ├── avoidance_only
│       │   ├── src/mission_control.cpp # C++ 总控状态机
│       │   └── include/avoidance.h     # 人工势场避障
│       └── simulation
│           └── src/cloud_register_mapper.cpp # Livox 点云注册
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
if [ -f "$HOME/airhust_ws/devel/setup.zsh" ]; then
  source "$HOME/airhust_ws/devel/setup.zsh"
fi
catkin_make
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo

roslaunch airhust_complete_mission mission.launch gui:=true
```

`roslaunch` 启动后，在各节点和相机准备完成时，终端会显示：

```text
输入 1 确认起飞:
```

只有输入 `1` 并回车才会进入 OFFBOARD 和解锁流程。输入其他内容会取消任务。

### 虚拟机运行流程

在虚拟机里打开终端，完整执行：

```bash
cd ~/airhust_5level/5level

source /opt/ros/noetic/setup.zsh

if [ -f "$HOME/airhust_ws/devel/setup.zsh" ]; then
  source "$HOME/airhust_ws/devel/setup.zsh"
fi

catkin_make
source devel/setup.zsh

export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo

roslaunch airhust_complete_mission mission.launch gui:=true
```

等待终端出现：

```text
安全检查：输入 1 并回车后解锁起飞
```

输入 `1` 并回车，无人机才会进入 OFFBOARD、解锁并起飞。只有改过代码时才需要重新 `catkin_make`，只改 launch 参数时直接从 `cd` 和 `roslaunch` 那几步开始。

如果默认 shell 是 bash，把上面的 `setup.zsh` 换成 `setup.bash` 即可。每个新终端都要重新 `source` 和 `export`。

可调整参数：

```bash
roslaunch airhust_complete_mission mission.launch \
  gui:=true \
  conf:=0.5 \
  scan_tries:=15 \
  sign_x:=-1.0 \
  sign_y:=-1.0 \
  scale_x:=0.0031 \
  scale_y:=0.0026
```

- `conf`：YOLO 置信度阈值
- `scan_tries`：每块图片板最多检测次数
- `sign_x`、`sign_y`：图像像素偏差到本地坐标的修正方向
- `scale_x`、`scale_y`：图像像素偏差到本地坐标的缩放系数
- C++ 避障参数在 `5level/src/avoidance_only/config/avoidance.yaml`，包括安全半径、速度限幅和点云切片范围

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
