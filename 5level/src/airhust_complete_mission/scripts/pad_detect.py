#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关视觉检测：二维码解码 + YOLO 图片板识别。"""

import cv2
import rospy

NAMES = ("doubao", "qianwen", "pangu")


def qr_decode(img):
    """从 BGR 图像里解出二维码字符串，失败返回 None。"""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    det = cv2.QRCodeDetector()
    try:
        ok, texts, pts, _ = det.detectAndDecodeMulti(gray)
        if ok and texts is not None:
            for txt in texts:
                if txt:
                    return str(txt).strip().lower()
    except Exception:
        pass
    txt, pts, _ = det.detectAndDecode(gray)
    if not txt:
        return None
    return str(txt).strip().lower()


class Detector(object):
    """用 YOLO 识别 doubao/qianwen/pangu 三张图片板。

    detect(img) 返回 {"name", "conf", "cx", "cy"} 或 None。
    """

    def __init__(self, names=NAMES, yolo_path="", conf=0.5):
        self.names = list(names)
        self.conf = float(conf)
        self.yolo = None

        if not yolo_path:
            rospy.logwarn("no yolo_model param, detector will not detect")
            return
        try:
            from ultralytics import YOLO

            self.yolo = YOLO(yolo_path)
            rospy.loginfo("yolo model loaded: %s", yolo_path)
        except Exception as exc:
            rospy.logerr("yolo load failed: %s", exc)

    def detect(self, img):
        if self.yolo is None:
            return None
        try:
            res = self.yolo.predict(img, imgsz=320, conf=0.05, verbose=False)
        except Exception as exc:
            rospy.logwarn_throttle(10.0, "yolo detect failed: %s", exc)
            return None
        boxes = res[0].boxes
        if boxes is None or len(boxes) == 0:
            return None
        i = int(boxes.conf.argmax())
        idx = int(boxes.cls[i].item())
        conf = float(boxes.conf[i].item())
        if idx < len(self.names):
            name = self.names[idx]
        else:
            name = str(res[0].names.get(idx, idx))
        threshold = 0.08 if name == 'pangu' else self.conf
        if conf < threshold:
            return None
        x1, y1, x2, y2 = boxes.xyxy[i].tolist()
        return {
            "name": name,
            "conf": conf,
            "cx": (x1 + x2) / 2.0,
            "cy": (y1 + y2) / 2.0,
        }
