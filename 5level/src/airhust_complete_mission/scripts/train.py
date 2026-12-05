#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""train：生成图片板合成训练集，并用 YOLOv8n 微调识别 doubao/qianwen/pangu。

输出目录：
  <包目录>/train/images/train  训练图
  <包目录>/train/images/val    验证图
  <包目录>/train/labels/...    对应 YOLO 标注
  <包目录>/train/pad.yaml      训练配置
  <包目录>/train/run/weights/best.pt  最终权重
"""

import os
import random

import cv2
import numpy as np

NAMES = ("doubao", "qianwen", "pangu")
SIZE = 640
SPLIT = 0.8


def root_dir():
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def texture(name):
    path = os.path.join(
        root_dir(), "models", "pad_" + name,
        "materials", "textures", "pad_" + name + ".png")
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def write_img(path, img):
    ok, buf = cv2.imencode(".jpg", img)
    if ok:
        buf.tofile(path)


def pad(tex, side, angle, x, y):
    resized = cv2.resize(tex, (side, side))
    center = (side // 2, side // 2)
    rot = cv2.getRotationMatrix2D(center, angle, 1.0)
    rotated = cv2.warpAffine(
        resized, rot, (side, side),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_REPLICATE)
    x1 = int(x - side / 2)
    y1 = int(y - side / 2)
    canvas = np.full((SIZE, SIZE, 3), 245, dtype=np.uint8)
    canvas[y1:y1 + side, x1:x1 + side] = rotated
    return canvas


def sample(tex, cls_idx, bg_light):
    canvas = np.full((SIZE, SIZE, 3), bg_light, dtype=np.uint8)
    side = random.randint(140, 520)
    margin = side // 2 + 10
    x = random.randint(margin, SIZE - margin)
    y = random.randint(margin, SIZE - margin)
    angle = random.choice((0, 90, 180, 270)) + random.uniform(-15, 15)
    pasted = pad(tex, side, angle, x, y)
    out = pasted

    if random.random() < 0.8:
        factor = random.uniform(0.75, 1.25)
        out = cv2.convertScaleAbs(out, alpha=factor, beta=0)
    if random.random() < 0.5:
        k = random.choice((3, 5))
        out = cv2.GaussianBlur(out, (k, k), 0)
    if random.random() < 0.5:
        noise = np.random.normal(0, random.uniform(3, 12), out.shape)
        out = np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    return out, (cls_idx, x / SIZE, y / SIZE, side / SIZE, side / SIZE)


def sample_bg(bg_light):
    canvas = np.full((SIZE, SIZE, 3), bg_light, dtype=np.uint8)
    noise = np.random.normal(0, 6, canvas.shape)
    return np.clip(canvas.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def make_dirs(out):
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)


def main():
    out = os.path.abspath(os.path.join(root_dir(), "..", "..", "..", "train"))
    make_dirs(out)
    texs = {name: texture(name) for name in NAMES}
    for name, tex in texs.items():
        if tex is None:
            raise SystemExit("missing texture: " + name)

    per_class_train = 400
    per_class_val = 120
    bg_train = 200
    bg_val = 60

    def gen(img, label, split):
        if split == "train":
            idx = count[0]
            count[0] += 1
        else:
            idx = count[1]
            count[1] += 1
        stem = "img_%04d" % idx
        write_img(os.path.join(out, "images", split, stem + ".jpg"), img)
        with open(os.path.join(out, "labels", split, stem + ".txt"), "w") as fh:
            if label is not None:
                fh.write("%d %.6f %.6f %.6f %.6f\n" % label)

    count = [0, 0]
    for split, per_class, bg_n in (("train", per_class_train, bg_train),
                                   ("val", per_class_val, bg_val)):
        for cls_idx, name in enumerate(NAMES):
            for _ in range(per_class):
                img, label = sample(texs[name], cls_idx, random.randint(235, 255))
                gen(img, label, split)
        for _ in range(bg_n):
            gen(sample_bg(random.randint(230, 255)), None, split)

    cfg = os.path.join(out, "pad.yaml")
    with open(cfg, "w") as fh:
        fh.write("path: %s\n" % out.replace("\\", "/"))
        fh.write("train: images/train\n")
        fh.write("val: images/val\n")
        fh.write("names:\n")
        for i, name in enumerate(NAMES):
            fh.write("  %d: %s\n" % (i, name))

    print("dataset ready:", out)

    from ultralytics import YOLO

    model = YOLO("yolov8n.pt")
    model.train(
        data=cfg,
        epochs=80,
        imgsz=SIZE,
        batch=32,
        device=0,
        patience=20,
        seed=0,
        project=out,
        name="run",
    )
    print("best weights:", os.path.join(out, "run", "weights", "best.pt"))


if __name__ == "__main__":
    main()
