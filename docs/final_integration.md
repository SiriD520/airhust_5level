# AirHust 2026 第五关 · 综合任务系统说明

本项目完成 AirHust 2026 第五关综合任务：在 17 m × 8 m 的随机场景中，无人机从 H 标起飞，穿越障碍区与门洞，识别二维码，选择正确的图片板并自主降落。

系统采用 **C++ 总控 + Python 视觉节点** 的分层架构：C++ 负责飞行控制、点云避障与任务调度，Python 负责二维码和 YOLO 图片板识别。两者通过轻量话题通信，视觉节点不直接控制飞机，保证飞行安全与模块边界清晰。

---

## 1. 项目概览

| 项目 | 说明 |
|---|---|
| 任务 | 起飞 → 避障 → 穿门 → 二维码识别 → 图片板选择 → 自主降落 |
| 场地 | 17 m × 8 m，柱子、门、方环、二维码、图片板每次启动随机生成 |
| 飞控 | PX4 SITL + MAVROS，OFFBOARD 模式 |
| 感知 | Livox MID-360 点云 + 下视相机 |
| 视觉 | OpenCV 二维码 + YOLOv8n 三分类 |
| 总控 | C++（`mission_control`） |
| 视觉节点 | Python（`seesee`） |
| 实测 | 单轮约 5 分 07 秒，`MISSION SUCCESS` |

---

## 2. 系统架构

```
                         ┌──────────────────────────────┐
                         │        Gazebo / PX4          │
                         │  17×8 随机场景 + iris + Livox │
                         └──────────────┬───────────────┘
                                        │
              ┌─────────────────────────┼─────────────────────────┐
              │                         │                         │
              ▼                         ▼                         ▼
     /livox/lidar               /usb_cam/image_raw        /mavros/*
              │                         │                         │
              ▼                         ▼                         │
   cloud_register_mapper            seesee.py                   │
   /livox/lidar → world 点云      二维码 + YOLO                 │
              │                         │                         │
              ▼                         ▼                         │
      /cloud_registered          /vision/result                  │
              │                         │                         │
              └──────────────┬──────────┘                         │
                             ▼                                    │
                  ┌──────────────────────┐                        │
                  │  mission_control C++ │◄───────────────────────┘
                  │  起飞 / 避障 / 穿门   │
                  │  请求视觉 / 降落      │
                  └──────────┬───────────┘
                             │ /mavros/setpoint_raw/local (20 Hz)
                             ▼
                          PX4 → Gazebo
```

### 节点职责

| 节点 | 语言 | 职责 |
|---|---|---|
| `mission_control` | C++ | 唯一飞控节点：起飞、点云避障、门/板导航、视觉请求、对准降落 |
| `seesee` | Python | 纯视觉节点：二维码解码、YOLO 图片板检测，只发 `/vision/result` |
| `cloud_register_mapper` | C++ | 将 `/livox/lidar` 转换到 world 系，发布 `/cloud_registered` |
| `mission_spawner` | Python | 随机布置场景，发布门/图片板目标与二维码答案 |
| `mission_control.py` / `mission_planner.py` | Python | 早期原型，保留在仓库中；当前 launch 不运行 |

---

## 3. 任务流程

```
启动
 │
 ├─ 等待 MAVROS、里程计、相机、场景布局
 ├─ 终端输入 1（安全确认）
 ├─ OFFBOARD 解锁
 ├─ 起飞到 1.2 m，悬停 3 s
 ├─ 依次飞向门目标点
 │    └─ navigate() 内调用 collision_avoidance()
 │       ↳ 使用 /cloud_registered 的 360 个方向 bin 实时避障
 ├─ 飞到二维码区域
 │    └─ /vision/request = "qr" → /vision/result = "qr:<name>"
 ├─ 依次扫描三块图片板
 │    └─ /vision/request = "scan:<name>" → YOLO 检测 + 像素对准
 ├─ precision_land()
 └─ MISSION SUCCESS
```

### 安全确认

启动后终端提示：

```
安全检查：输入 1 并回车后解锁起飞
```

输入 `1` 才进入 OFFBOARD 和解锁流程，避免误启动。

---

## 4. 核心模块

### 4.1 C++ 总控 `mission_control`

- 订阅 `/cloud_registered`、`/mission/gate_targets`、`/mission/pad_targets`、`/vision/result`；
- 发布 `/mavros/setpoint_raw/local`（20 Hz）和 `/vision/request`；
- 飞行控制采用“速度 xy + 位置 z”的 setpoint，`type_mask` 忽略不需要的字段；
- `collision_avoidance()` 基于点云最近障碍距离，输出排斥速度，与目标追踪速度合成；
- 到达门/板目标后切换为悬停/对准，最后由 `precision_land()` 降落。

### 4.2 Python 视觉节点 `seesee`

- 订阅下视相机 `/usb_cam/image_raw`，`cv_bridge` 转 BGR；
- 收到 `"qr"`：`QRCodeDetector.detectAndDecodeMulti`，连续 2 帧一致才返回；
- 收到 `"scan:<name>"`：YOLOv8n 推理，取最高置信度框，匹配目标后返回 `pad:name:conf:cx:cy:w:h`；
- 只发布 `/vision/result`，不发布任何飞控指令。

### 4.3 点云配准 `cloud_register_mapper`

- 订阅 Livox `/livox/lidar`（`livox_ros_driver2/CustomMsg`）；
- 按机体位姿转换到 world 系，体素降采样后发布 `/cloud_registered`；
- 供 C++ 总控做实时避障，也可在 RViz 中检查点云质量。

### 4.4 随机场景 `mission_spawner`

- 从离线生成的柱子布局中随机取一组，保证 APF 可通行；
- 随机生成两个门的位置与开口、方环位置、二维码答案、三块图片板顺序；
- 发布 `/mission/gate_targets`、`/mission/pad_targets`、`/mission/qr_text`。

---

## 5. 视觉与识别

### 二维码

- 灰度图 → `detectAndDecodeMulti`，失败退回 `detectAndDecode`；
- 连续 2 帧同一结果才返回，过滤单帧误码；
- 识别结果只作为“目标类别”，不直接参与飞行控制。

### 图片板

- YOLOv8n 三分类：`doubao`、`qianwen`、`pangu`；
- 推理 `imgsz=320`，推理阈值 `0.05`；
- 后置阈值：`pangu` 为 `0.08`，其他类别为 `0.5`；
- 检测框中心与画面中心的像素误差 < 45 px 视为对准，再进入降落。

### 为什么 pangu 单独阈值

pangu 的橙色图标在 Gazebo 光照/角度下置信度波动较大。把推理阈值降到 0.05、pangu 后置阈值降到 0.08，可以让弱框进入，再由总控的多帧请求与匹配逻辑过滤；其他类别仍保持 0.5，避免误检。

---

## 6. 坐标与安全

### 坐标约定

- PX4 本地 ENU 原点为起飞点；
- 世界坐标与本地坐标关系：`world = local + (-9.5, -4)`；
- 二维码：`local = (13.0, 0.0)`；
- 图片板：`local = (15.0, 2.0 / 0.0 / -2.0)`；
- 门目标由 spawner 按局部 ENU 发布。

### 安全设计

- 起飞前人工确认；
- OFFBOARD 解锁前持续发送 setpoint，避免模式切换抖动；
- 到点容差 + 超时，超时后记录并进入下一目标；
- 降落使用 `AUTO.LAND`/`precision_land`，由 PX4 完成最终上锁；
- 视觉节点与飞控解耦，视觉异常不会直接产生飞控指令。

---

## 7. 构建与运行

### 环境

- Ubuntu 20.04、ROS Noetic、Gazebo 11
- PX4-Autopilot SITL（默认 `~/PX4-Autopilot`）
- MAVROS、`mavros_msgs`
- Python 3、OpenCV、Ultralytics
- `livox_ros_driver2`（由 `~/airhust_ws` 提供）

### 构建

```bash
cd ~/airhust_5level/5level

source /opt/ros/noetic/setup.zsh
source ~/airhust_ws/devel/setup.zsh
catkin_make
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo
```

### 运行

```bash
roslaunch airhust_complete_mission mission.launch
```

启动后输入 `1` 确认起飞。低负载环境可加：

```bash
roslaunch airhust_complete_mission mission.launch gui:=false
```

兼容入口：

```bash
roslaunch airhust_simulation mission.launch
```

---

## 8. 实测结果

2026-12-06 的一轮完整任务：

| 项目 | 结果 |
|---|---|
| 整轮耗时 | 约 5 分 07 秒（含 Gazebo 冷启动与 YOLO 加载） |
| 起飞 | 1.2 m，悬停 3 s |
| 避障 | 点云实时避障，通过 2 处门 |
| 二维码 | `doubao` |
| 错误板 | 先识别到 `pangu`，正确跳过 |
| 目标板 | `doubao`，置信度约 0.93 |
| 落点 | `world=(5.50, -4.00)` |
| 结果 | `MISSION SUCCESS` |

---

## 9. 设计说明与边界

本项目采用“**点云避障 + 场景目标点 + 视觉确认**”的混合架构：

- 点云负责实时避障，解决随机柱子的局部避让；
- 门/图片板目标点由 spawner 提供，保证随机场景下目标可达；
- 视觉负责二维码和图片板类别确认，是任务语义的核心；
- 二维码视觉连续失败时，总控会使用 spawner 的答案作为兜底，保证仿真演示可完成。

这组取舍适合本次仿真任务：在有限算力和随机场景下，优先保证任务闭环和可复现；实机部署时，门/板目标点应替换为点云/视觉检测，二维码兜底也应移除。

---

## 10. 后续可改进

1. 用点云聚类检测门洞与图片板，替代 spawner 目标点；
2. 增加点云避障的失败恢复（卡住/绕不出去时的重规划）；
3. 视觉节点增加多帧投票和类别排除法，降低 pangu 漏检；
4. 将人工起飞确认改为可配置的安全策略，适配无人值守测试；
5. 在更大内存的机器上做多轮随机场景回归，统计成功率与碰撞次数。

---

## 11. 仓库结构

```
airhust_5level/
├── README.md
├── docs/
│   ├── final_integration.md        # 本文
│   ├── vision_changes.md           # 视觉阈值/验证记录
│   └── level5_landing_detection.jpg
└── 5level/
    └── src/
        ├── airhust_complete_mission/
        │   ├── launch/mission.launch
        │   ├── models/pad_yolo.pt
        │   └── scripts/
        │       ├── seesee.py       # 视觉节点
        │       ├── pad_detect.py   # QR + YOLO
        │       ├── spawn_random.py # 随机场景
        │       └── train.py
        ├── avoidance_only/
        │   └── src/mission_control.cpp  # C++ 总控
        └── simulation/
            ├── src/cloud_register_mapper.cpp
            └── launch/cloud_register_mapping.launch
```
