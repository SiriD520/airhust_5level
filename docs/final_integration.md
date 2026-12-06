# 第五关最终整合验证

## 总控流程

最终入口为：

```bash
roslaunch airhust_complete_mission mission.launch
```

`mission_control.py` 是唯一飞控控制节点，依次执行：

1. 等待 MAVROS、里程计、相机和随机场景布局。
2. 在终端等待输入 `1`，未确认不会解锁。
3. OFFBOARD 解锁并起飞到 1.2 m。
4. 将 `/livox/lidar` 实时点云转换到 world 坐标，生成二维占据网格并规划安全路径。
5. 沿路径飞行并记录通过的门。
6. 在二维码区域连续识别三次，投票得到目标名称。
7. 依次扫描三块图片板，用 YOLO 选择与二维码一致的目标。
8. 使用目标布局中心兜底对准，并执行自动降落。

`airhust_simulation/launch/mission.launch` 作为兼容入口转发到同一流程。

## 2026-12-06 实测

- 启动：`00:20:53`
- 结束：`00:26:00`
- 整轮耗时：`5 分 07 秒`
- 从起飞确认到完成：`4 分 19 秒`
- 随机场景：通过 2 处门
- 二维码：`doubao`
- 错误板：先识别到 `pangu` 并正确跳过
- 目标板：`doubao`，置信度约 `0.93`
- 落点：`world=(5.50, -4.00)`
- 结果：`MISSION SUCCESS`

虚拟机使用软件渲染，Gazebo 冷启动和 YOLO 模型加载占用了大部分时间。
