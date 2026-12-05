#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关视觉任务节点：通道直行 + 二维码解码 + 识别图片 + 降落。

不处理避障和穿门，从起飞点直接沿右侧跳关通道飞到视觉识别区。
"""

import math
import os
import sys
import threading

import rospy
from cv_bridge import CvBridge
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import (
    CommandBool,
    CommandBoolRequest,
    SetMode,
    SetModeRequest,
)
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

# 始终从源目录导入同目录的检测模块，避免 devel 空间里的旧副本。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from pad_detect import NAMES, Detector, qr_decode

MASK = 8 + 16 + 32 + 64 + 128 + 256 + 512 + 2048  # 位置 + yaw

# PX4 本地坐标以起飞点为原点；mission.world 的起飞点为 (-9.5, -4.0)。
GATE = (7.0, -1.5)
IN = (7.0, -2.8)
OUT = (12.0, -2.8)
QR = (13.0, 0.0)
PAD_X = 15.0
PAD_Y = (2.0, 0.0, -2.0)


class VisMission(object):
    def __init__(self):
        self.topic = rospy.get_param("~camera_topic", "/usb_cam/image_raw")
        self.yolo_path = rospy.get_param("~yolo_model", "")
        self.conf = float(rospy.get_param("~conf", 0.5))
        self.z = abs(float(rospy.get_param("~z", 1.2)))
        self.tol = float(rospy.get_param("~tol", 0.18))
        self.hold_t = float(rospy.get_param("~hold_t", 3.0))
        self.px_tol = float(rospy.get_param("~px_tol", 45.0))
        self.sign_x = float(rospy.get_param("~sign_x", -1.0))
        self.sign_y = float(rospy.get_param("~sign_y", -1.0))
        self.scale_x = float(rospy.get_param("~scale_x", 0.0031))
        self.scale_y = float(rospy.get_param("~scale_y", 0.0026))
        self.x0 = float(rospy.get_param("~x0", 0.0))
        self.y0 = float(rospy.get_param("~y0", 0.0))

        self.br = CvBridge()
        self.lock = threading.Lock()
        self.frame = None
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
        self.pub = rospy.Publisher(
            "/mavros/setpoint_raw/local", PositionTarget, queue_size=20)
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

    def goto(self, x, y, z=None, timeout=35.0):
        z = self.z if z is None else z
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
                if err < self.tol:
                    rospy.loginfo(
                        "arrive (%.2f, %.2f, %.2f) err=%.3f", x, y, z, err)
                    return True
            rospy.sleep(0.1)
        rospy.logwarn("goto timeout (%.2f, %.2f, %.2f)", x, y, z)
        return False

    def read_qr(self, timeout=20.0):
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

    def see_pad(self, want, tries=40):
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
        for _ in range(12):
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
                x = p.x - self.sign_x * dx * self.scale_x
                y = p.y - self.sign_y * dy * self.scale_y
                self.set_tgt(x, y, self.z)
            rospy.sleep(0.3)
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
            if self.pos is not None and self.pos.pose.pose.position.z < 0.15:
                break
            rospy.sleep(0.2)
        arm = CommandBoolRequest()
        arm.value = False
        try:
            self.svc_arm.call(arm)
        except rospy.ServiceException:
            pass
        rospy.loginfo("landing done at (%.2f, %.2f)", x, y)

    # ---- 状态机 ----
    def run(self):
        if not self.wait_state():
            rospy.logerr("mavros not connected")
            return False
        if not self.wait_pos():
            rospy.logerr("no position")
            return False
        if not self.wait_img():
            rospy.logerr("no image on %s", self.topic)
            return False

        th = threading.Thread(target=self.th_set, daemon=True)
        th.start()
        self.set_tgt(self.x0, self.y0, 0.1)

        if not self.offboard_arm():
            rospy.logerr("offboard/arm failed")
            return False

        # 起飞并悬停
        if not self.goto(self.x0, self.y0, self.z):
            return False
        rospy.loginfo("stage=hover hold %.1fs", self.hold_t)
        rospy.sleep(self.hold_t)

        # 通道直行
        for x, y in (GATE, IN, OUT, QR):
            rospy.loginfo("stage=waypoint (%.2f, %.2f)", x, y)
            if not self.goto(x, y):
                return False

        # 二维码
        name = self.read_qr()
        if name is None:
            rospy.logerr("qr decode failed")
            return False
        rospy.loginfo("stage=qr result=%s", name)

        # 三块板里找目标
        for y in PAD_Y:
            rospy.loginfo("stage=scan y=%.1f want=%s", y, name)
            if not self.goto(PAD_X, y):
                return False
            rospy.sleep(0.8)
            det = self.see_pad(name)
            if det is None:
                continue
            if det["name"] != name:
                continue
            self.align(PAD_X, y, name)
            self.land(PAD_X, y)
            return True

        rospy.logerr("target pad not found")
        return False


def main():
    rospy.init_node("seesee")
    mission = VisMission()
    try:
        ok = mission.run()
    finally:
        mission.stop.set()
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
