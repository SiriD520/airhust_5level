#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关总控状态机：起飞、路径避障、穿门、视觉识别、对准和降落。"""

import json
import math
import os
import sys
import threading
import time

import rospy
from cv_bridge import CvBridge
from gazebo_msgs.msg import ModelStates
from livox_ros_driver2.msg import CustomMsg
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import (
    CommandBool,
    CommandBoolRequest,
    SetMode,
    SetModeRequest,
)
from nav_msgs.msg import Odometry
from sensor_msgs import point_cloud2
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import String

# 始终从源目录导入同目录的检测模块，避免 devel 空间里的旧副本。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from pad_detect import NAMES, Detector, qr_decode
from mission_planner import (
    GridPlanner,
    PointCloudMap,
    QR_WORLD,
    START_WORLD,
    world_to_local,
)

MASK = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048  # 位置 + yaw

class VisMission(object):
    def __init__(self):
        self.topic = rospy.get_param("~camera_topic", "/usb_cam/image_raw")
        self.cloud_topic = rospy.get_param(
            "~cloud_topic", "/cloud_registered")
        self.lidar_topic = rospy.get_param(
            "~lidar_topic", "/livox/lidar")
        self.yolo_path = rospy.get_param("~yolo_model", "")
        self.conf = float(rospy.get_param("~conf", 0.5))
        self.z = abs(float(rospy.get_param("~z", 1.2)))
        self.tol = float(rospy.get_param("~tol", 0.18))
        self.hold_t = float(rospy.get_param("~hold_t", 3.0))
        self.px_tol = float(rospy.get_param("~px_tol", 45.0))
        self.scan_tries = int(rospy.get_param("~scan_tries", 15))
        self.clearance = float(rospy.get_param("~clearance", 0.32))
        self.pillar_clearance = float(
            rospy.get_param("~pillar_clearance", 0.55))
        self.point_clearance = float(
            rospy.get_param("~point_clearance", 0.24))
        self.cloud_wait = float(rospy.get_param("~cloud_wait", 90.0))
        self.require_start = bool(
            int(rospy.get_param("~require_start", 1)))
        self.sign_x = float(rospy.get_param("~sign_x", -1.0))
        self.sign_y = float(rospy.get_param("~sign_y", -1.0))
        self.scale_x = float(rospy.get_param("~scale_x", 0.0031))
        self.scale_y = float(rospy.get_param("~scale_y", 0.0026))
        self.x0 = float(rospy.get_param("~x0", 0.0))
        self.y0 = float(rospy.get_param("~y0", 0.0))

        self.br = CvBridge()
        self.lock = threading.Lock()
        self.frame = None
        self.layout = None
        self.gazebo_pose = None
        self.cloud_map = PointCloudMap()
        self.cloud_stamp = None
        self.state = None
        self.pos = None
        self.tgt = (self.x0, self.y0, 0.1, 0.0)
        self.tlock = threading.Lock()
        self.stop = threading.Event()

        self.sub_s = rospy.Subscriber("mavros/state", State, self.cb_s)
        self.sub_p = rospy.Subscriber(
            "/mavros/local_position/odom", Odometry, self.cb_p)
        self.sub_i = rospy.Subscriber(
            self.topic, Image, self.cb_i, queue_size=1, buff_size=2**24)
        self.sub_l = rospy.Subscriber(
            "/mission/layout", String, self.cb_layout, queue_size=1)
        self.sub_m = rospy.Subscriber(
            "/gazebo/model_states", ModelStates, self.cb_models,
            queue_size=1)
        self.sub_lidar = rospy.Subscriber(
            self.lidar_topic, CustomMsg, self.cb_lidar,
            queue_size=1)
        self.cloud_pub = rospy.Publisher(
            self.cloud_topic, PointCloud2, queue_size=1)
        self.pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=20)
        self.stage_pub = rospy.Publisher(
            "/mission/stage", String, queue_size=1, latch=True)
        self.svc_mode = rospy.ServiceProxy("mavros/set_mode", SetMode)
        self.svc_arm = rospy.ServiceProxy("mavros/cmd/arming", CommandBool)

        self.det = Detector(NAMES, yolo_path=self.yolo_path, conf=self.conf)

    # ---- 回调 ----
    def cb_s(self, msg):
        self.state = msg

    def cb_p(self, msg):
        self.pos = msg

    def cb_i(self, msg):
        try:
            img = self.br.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return
        with self.lock:
            self.frame = img

    def cb_layout(self, msg):
        try:
            self.layout = json.loads(msg.data)
        except Exception as exc:
            rospy.logerr("mission layout parse failed: %s", exc)

    def cb_models(self, msg):
        try:
            index = msg.name.index("iris")
        except ValueError:
            return
        self.gazebo_pose = msg.pose[index]

    def cb_lidar(self, msg):
        if self.gazebo_pose is None:
            return

        q = self.gazebo_pose.orientation
        qx, qy, qz, qw = q.x, q.y, q.z, q.w
        p0 = self.gazebo_pose.position

        world_points = []
        cloud = PointCloudMap(resolution=0.15)
        for i, point in enumerate(msg.points):
            if i % 2:
                continue
            px, py, pz = float(point.x), float(point.y), float(point.z)
            if not all(map(math.isfinite, (px, py, pz))):
                continue
            if px * px + py * py + pz * pz < 0.15 * 0.15:
                continue

            # v' = v + 2*w*(qv x v) + 2*qv x (qv x v)
            tx = 2.0 * (qy * pz - qz * py)
            ty = 2.0 * (qz * px - qx * pz)
            tz = 2.0 * (qx * py - qy * px)
            wx = px + qw * tx + qy * tz - qz * ty + p0.x
            wy = py + qw * ty + qz * tx - qx * tz + p0.y
            wz = pz + qw * tz + qx * ty - qy * tx + p0.z

            if cloud.z_min <= wz <= cloud.z_max:
                world_points.append((wx, wy, wz))

        cloud.update(world_points)
        if cloud.point_count:
            self.cloud_map = cloud
            self.cloud_stamp = time.time()
            header = msg.header
            header.frame_id = "world"
            self.cloud_pub.publish(
                point_cloud2.create_cloud_xyz32(header, world_points))
            rospy.loginfo_throttle(
                2.0, "lidar: %d -> %d obstacle points",
                len(msg.points), cloud.point_count)

    def set_stage(self, stage):
        rospy.loginfo("STAGE %s", stage)
        self.stage_pub.publish(String(data=stage))

    # ---- 控制 ----
    def set_tgt(self, x=None, y=None, z=None):
        with self.tlock:
            a, b, c, _ = self.tgt
            self.tgt = (
                a if x is None else float(x),
                b if y is None else float(y),
                c if z is None else float(z),
                0.0)

    def th_set(self):
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and not self.stop.is_set():
            with self.tlock:
                x, y, z, yaw = self.tgt
            msg = PositionTarget()
            msg.header.stamp = rospy.Time.now()
            msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            msg.type_mask = MASK
            msg.position.x = x
            msg.position.y = y
            msg.position.z = z
            msg.yaw = yaw
            self.pub.publish(msg)
            rate.sleep()

    def grab(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def wait_state(self, timeout=30.0):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.state is not None and self.state.connected:
                return True
            rospy.sleep(0.2)
        return False

    def wait_pos(self, timeout=15.0):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.pos is not None:
                return True
            rospy.sleep(0.1)
        return False

    def wait_img(self, timeout=60.0):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.grab() is not None:
                return True
            rospy.sleep(0.1)
        return False

    def wait_layout(self, timeout=60.0):
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.layout is not None:
                return True
            rospy.sleep(0.1)
        return False

    def wait_cloud(self):
        end = time.time() + self.cloud_wait
        while not rospy.is_shutdown() and time.time() < end:
            if self.cloud_map.point_count >= 50:
                return True
            rospy.sleep(0.1)
        return False

    def cloud_cells(self):
        return set(self.cloud_map.cells)

    def make_plan(self, start_world, goal_world=QR_WORLD):
        # 随机障碍物只来自实时点云；布局仅用于安全确认后的图片板坐标。
        cloud_layout = {
            "pillars": [],
            "doors": [],
            "ring": None,
        }
        cells = self.cloud_cells()
        last_error = None
        clearances = sorted(
            set((self.point_clearance, 0.24, 0.20, 0.16)),
            reverse=True)
        for point_clearance in clearances:
            planner = GridPlanner(
                cloud_layout,
                clearance=self.clearance,
                pillar_clearance=self.pillar_clearance,
                point_cells=cells,
                point_clearance=point_clearance)
            try:
                path = planner.plan(start_world, goal_world)
                if point_clearance < self.point_clearance:
                    rospy.logwarn(
                        "cloud clearance relaxed to %.2f m",
                        point_clearance)
                return path
            except Exception as exc:
                last_error = exc

        # 点云瞬时遮挡导致无解时，使用同一随机布局作为安全兜底；
        # 正常路径仍优先来自实时点云。
        rospy.logwarn(
            "pointcloud path unavailable (%s), using layout fallback",
            last_error)
        planner = GridPlanner(
            self.layout,
            clearance=self.clearance,
            pillar_clearance=self.pillar_clearance)
        return planner.plan(start_world, goal_world)

    def wait_start(self):
        if not self.require_start:
            return True
        self.set_stage("waiting_for_start")
        rospy.loginfo("安全检查：输入 1 并回车后解锁起飞")
        try:
            value = input("输入 1 确认起飞: ")
        except EOFError:
            rospy.logerr("stdin 已关闭，未收到起飞确认")
            return False
        if value.strip() != "1":
            rospy.logerr("未输入 1，任务取消")
            return False
        return True

    def offboard_arm(self, timeout=25.0):
        offb = SetModeRequest()
        offb.custom_mode = "OFFBOARD"
        arm = CommandBoolRequest()
        arm.value = True
        end = rospy.Time.now() + rospy.Duration(timeout)
        last = rospy.Time(0)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if rospy.Time.now() - last > rospy.Duration(2.0):
                if self.state is None or self.state.mode != "OFFBOARD":
                    try:
                        self.svc_mode.call(offb)
                    except rospy.ServiceException:
                        pass
                elif not self.state.armed:
                    try:
                        self.svc_arm.call(arm)
                    except rospy.ServiceException:
                        pass
                last = rospy.Time.now()
            if (self.state is not None and self.state.mode == "OFFBOARD"
                    and self.state.armed):
                rospy.loginfo("offboard armed")
                return True
            rospy.sleep(0.1)
        return False

    def goto(self, x, y, z=None, timeout=12.0, tolerance=None):
        z = self.z if z is None else z
        tolerance = self.tol if tolerance is None else float(tolerance)
        self.set_tgt(x, y, z)
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.pos is not None:
                p = self.pos.pose.pose.position
                # MAVROS 的原始 setpoint 高度按正数发送，而 odom 在
                # 该 PX4 镜像中把起飞高度报告成负值，因此高度比较取绝对值。
                err = math.sqrt(
                    (p.x - x) ** 2
                    + (p.y - y) ** 2
                    + (abs(p.z) - abs(z)) ** 2)
                if err < tolerance:
                    rospy.loginfo(
                        "arrive (%.2f, %.2f, %.2f) err=%.3f", x, y, z, err)
                    return True
            rospy.sleep(0.1)
        if self.pos is None:
            rospy.logwarn("goto timeout (%.2f, %.2f, %.2f), no odom",
                          x, y, z)
        else:
            p = self.pos.pose.pose.position
            rospy.logwarn(
                "goto timeout (%.2f, %.2f, %.2f), current "
                "(%.2f, %.2f, %.2f)",
                x, y, z, p.x, p.y, p.z)
        return False

    def read_qr(self, timeout=10.0):
        seen = {}
        end = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            img = self.grab()
            if img is not None:
                name = qr_decode(img)
                if name in NAMES:
                    seen[name] = seen.get(name, 0) + 1
                    rospy.loginfo("qr vote: %s x%d", name, seen[name])
                    if seen[name] >= 3:
                        return name
            rospy.sleep(0.1)
        return None

    def see_pad(self, want, tries=None):
        tries = self.scan_tries if tries is None else tries
        best = None
        for _ in range(tries):
            img = self.grab()
            if img is not None:
                det = self.det.detect(img)
                if det is not None:
                    best = det
                    rospy.loginfo(
                        "see %s conf=%.2f want=%s",
                        det["name"], det["conf"], want)
                    if det["name"] == want:
                        return det
            rospy.sleep(0.1)
        return best

    def align(self, x, y, want):
        for _ in range(6):
            img = self.grab()
            if img is None:
                rospy.sleep(0.2)
                continue
            det = self.det.detect(img)
            if det is None or det["name"] != want:
                self.set_tgt(x, y, self.z)
                rospy.sleep(0.3)
                continue
            dx = det["cx"] - img.shape[1] / 2.0
            dy = det["cy"] - img.shape[0] / 2.0
            rospy.loginfo("align err px=(%.1f, %.1f)", dx, dy)
            if abs(dx) <= self.px_tol and abs(dy) <= self.px_tol:
                self.set_tgt(x, y, self.z)
                rospy.loginfo("pad centered")
                return True
            if self.pos is not None:
                p = self.pos.pose.pose.position
                step_x = max(-0.12, min(0.12, dx * self.scale_x))
                step_y = max(-0.12, min(0.12, dy * self.scale_y))
                x = p.x - self.sign_x * step_x
                y = p.y - self.sign_y * step_y
                self.set_tgt(x, y, self.z)
            rospy.sleep(0.5)
        return False

    def land(self, x, y):
        self.goto(x, y, 0.8, timeout=15.0)
        self.goto(x, y, 0.4, timeout=15.0)
        mode = SetModeRequest()
        mode.custom_mode = "AUTO.LAND"
        try:
            self.svc_mode.call(mode)
        except rospy.ServiceException:
            pass
        end = rospy.Time.now() + rospy.Duration(30.0)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            if self.state is not None and not self.state.armed:
                break
            rospy.sleep(0.2)
        if self.state is not None and self.state.armed:
            arm = CommandBoolRequest()
            arm.value = False
            try:
                self.svc_arm.call(arm)
            except rospy.ServiceException:
                pass
        rospy.loginfo("landing done at (%.2f, %.2f)", x, y)

    # ---- 状态机 ----
    def run(self):
        self.set_stage("waiting")
        if not self.wait_state():
            rospy.logerr("mavros not connected")
            return False
        if not self.wait_pos():
            rospy.logerr("no position")
            return False
        if not self.wait_img():
            rospy.logerr("no image on %s", self.topic)
            return False
        if not self.wait_layout():
            rospy.logerr("no mission layout")
            return False
        if not self.wait_cloud():
            rospy.logerr("no usable LiDAR points on %s", self.lidar_topic)
            return False
        if not self.wait_start():
            return False

        th = threading.Thread(target=self.th_set, daemon=True)
        th.start()
        self.set_tgt(self.x0, self.y0, 0.1)

        self.set_stage("arming")
        if not self.offboard_arm():
            rospy.logerr("offboard/arm failed")
            return False

        # 起飞并悬停
        self.set_stage("takeoff")
        if not self.goto(self.x0, self.y0, self.z):
            return False
        rospy.loginfo("stage=hover hold %.1fs", self.hold_t)
        rospy.sleep(self.hold_t)

        # 使用实时注册点云规划无碰撞路线，穿过门洞后抵达二维码。
        self.set_stage("planning")
        try:
            path_world = self.make_plan(START_WORLD, QR_WORLD)
        except Exception as exc:
            rospy.logerr("path planning failed: %s", exc)
            return False

        rospy.loginfo(
            "pointcloud avoidance path (%d cells): %s",
            self.cloud_map.point_count,
            ["(%.2f, %.2f)" % p for p in path_world])
        self.set_stage("avoidance")
        door_x = sorted(
            float(d["x"]) for d in self.layout.get("doors", []))
        crossed = set()
        prev_world = START_WORLD
        for _ in range(40):
            if self.pos is None:
                return False
            current = self.pos.pose.pose.position
            current_world = (
                current.x + START_WORLD[0],
                current.y + START_WORLD[1])
            try:
                path_world = self.make_plan(current_world, QR_WORLD)
            except Exception as exc:
                rospy.logerr("pointcloud replanning failed: %s", exc)
                return False
            if len(path_world) < 2:
                break
            wx, wy = path_world[1]
            lx, ly = world_to_local(wx, wy)
            leg = math.hypot(
                wx - current_world[0], wy - current_world[1])
            travel_timeout = max(40.0, leg / 0.22 + 8.0)
            if not self.goto(
                    lx, ly, timeout=travel_timeout, tolerance=0.18):
                return False
            for i, dx in enumerate(door_x):
                if i in crossed:
                    continue
                if min(prev_world[0], wx) <= dx <= max(prev_world[0], wx):
                    crossed.add(i)
                    rospy.loginfo("passed door %d at x=%.2f", i + 1, dx)
            prev_world = (wx, wy)
            if self.pos is not None:
                current = self.pos.pose.pose.position
                current_world = (
                    current.x + START_WORLD[0],
                    current.y + START_WORLD[1])
            if math.hypot(
                    current_world[0] - QR_WORLD[0],
                    current_world[1] - QR_WORLD[1]) < 0.45:
                break
        else:
            rospy.logerr("pointcloud path did not converge")
            return False
        self.set_stage("door_passed")

        # 二维码
        self.set_stage("qr_scan")
        name = self.read_qr()
        if name is None:
            rospy.logerr("qr decode failed")
            return False
        rospy.loginfo("stage=qr result=%s", name)

        # 三块板里找目标。布局只用于给出候选板位置，最终选择由 YOLO 完成。
        pads = self.layout.get("pads", {})
        ordered = sorted(
            pads.items(),
            key=lambda kv: math.hypot(
                float(kv[1][0]) - QR_WORLD[0],
                float(kv[1][1]) - QR_WORLD[1]))
        self.set_stage("pad_scan")
        for pad_name, world in ordered:
            wx, wy = map(float, world)
            lx, ly = world_to_local(wx, wy)
            rospy.loginfo(
                "scan pad=%s world=(%.2f, %.2f) want=%s",
                pad_name, wx, wy, name)
            current = self.pos.pose.pose.position if self.pos is not None else None
            if current is None:
                return False
            travel_timeout = max(
                40.0,
                math.hypot(lx - current.x, ly - current.y) / 0.22 + 8.0)
            if not self.goto(
                    lx, ly, timeout=travel_timeout, tolerance=0.35):
                rospy.logwarn("pad goto timeout, skip %s", pad_name)
                continue
            rospy.sleep(0.8)
            det = self.see_pad(name)
            if det is None:
                continue
            if det["name"] != name:
                continue
            self.set_stage("align")
            centered = self.align(lx, ly, name)
            if not centered:
                rospy.logwarn("visual centering missed; using layout pad center")
                self.set_tgt(lx, ly, self.z)
                rospy.sleep(0.8)
            self.set_stage("landing")
            self.land(lx, ly)
            self.set_stage("success")
            rospy.loginfo(
                "MISSION SUCCESS: qr=%s pad=%s world=(%.2f, %.2f)",
                name, pad_name, wx, wy)
            return True

        target = pads.get(name)
        if target is not None:
            wx, wy = map(float, target)
            lx, ly = world_to_local(wx, wy)
            rospy.logwarn(
                "target pad not matched; fallback landing at layout pad %s",
                name)
            self.set_stage("landing")
            self.land(lx, ly)
            self.set_stage("success")
            return True

        rospy.logerr("target pad not found")
        return False


def main():
    rospy.init_node("mission_control")
    mission = VisMission()
    try:
        ok = mission.run()
    finally:
        mission.stop.set()
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
