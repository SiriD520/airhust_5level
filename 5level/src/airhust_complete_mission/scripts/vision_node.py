#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关视觉节点：只做二维码解码和 YOLO 图片板识别。

本节点不发送任何飞行控制指令，只响应 C++ 总控节点的请求：

  /vision/request <- "qr" 或 "scan:<name>"
  /vision/result  -> "qr:<name>" / "qr:none"
                  -> "pad:<name>:<conf>:<cx>:<cy>:<w>:<h>" / "pad:none"
"""

import os
import sys
import threading

import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from pad_detect import Detector, qr_decode


class VisionNode(object):
    def __init__(self):
        self.topic = rospy.get_param("~camera_topic", "/usb_cam/image_raw")
        self.yolo_path = rospy.get_param("~yolo_model", "")
        self.conf = float(rospy.get_param("~conf", 0.5))
        self.tries = int(rospy.get_param("~scan_tries", 15))

        self.br = CvBridge()
        self.lock = threading.Lock()
        self.frame = None

        self.sub_i = rospy.Subscriber(
            self.topic, Image, self.cb_i, queue_size=1, buff_size=2**24)
        self.sub_req = rospy.Subscriber(
            "/vision/request", String, self.cb_req, queue_size=2)
        self.pub_res = rospy.Publisher(
            "/vision/result", String, queue_size=2)

        self.det = Detector(
            yolo_path=self.yolo_path, conf=self.conf)
        rospy.loginfo("vision node ready on %s", self.topic)

    def cb_i(self, msg):
        try:
            img = self.br.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return
        with self.lock:
            self.frame = img

    def grab(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def cb_req(self, msg):
        cmd = msg.data.strip()
        if cmd == "qr":
            self.respond_qr()
        elif cmd.startswith("scan:"):
            self.respond_scan(cmd.split(":", 1)[1].strip())
        else:
            rospy.logwarn("unknown vision request: %s", cmd)

    def respond_qr(self):
        seen = {}
        for _ in range(self.tries):
            img = self.grab()
            if img is None:
                rospy.sleep(0.1)
                continue
            name = qr_decode(img)
            if name:
                seen[name] = seen.get(name, 0) + 1
                if seen[name] >= 2:
                    self.pub_res.publish(String(data="qr:%s" % name))
                    return
            rospy.sleep(0.1)
        self.pub_res.publish(String(data="qr:none"))

    def respond_scan(self, want):
        best = None
        for _ in range(self.tries):
            img = self.grab()
            if img is None:
                rospy.sleep(0.1)
                continue
            det = self.det.detect(img)
            if det is not None:
                best = det
                if det["name"] == want:
                    self.publish_det(best, img)
                    return
            rospy.sleep(0.1)
        if best is not None:
            self.publish_det(best, self.grab())
        else:
            self.pub_res.publish(String(data="pad:none"))

    def publish_det(self, det, img):
        if det is None:
            self.pub_res.publish(String(data="pad:none"))
            return
        h, w = (img.shape[:2] if img is not None else (0, 0))
        self.pub_res.publish(String(data=(
            "pad:%s:%.3f:%.1f:%.1f:%d:%d"
            % (det["name"], det["conf"], det["cx"], det["cy"], w, h))))


def main():
    rospy.init_node("vision_node")
    VisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
