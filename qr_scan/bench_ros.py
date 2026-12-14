#!/usr/bin/env python3
"""板端：从 GS130W 的 JPEG 话题取图并解码二维码（板子无 pyzbar，用 OpenCV 解码器）。
协议：从 stdin 逐行读命令。  T <超时秒> = 开始一次尝试；Q = 退出。
每次尝试输出一行 JSON 结果。失败帧存到 /root/bench_fail/。
只用于演示码（DEMO- 开头），不接触真实付款码。
"""
import argparse
import collections
import json
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Cam(Node):
    def __init__(self, topic):
        super().__init__('bench_cam')
        self.q = collections.deque(maxlen=1)
        self.n = 0
        self.create_subscription(CompressedImage, topic, self.cb, qos_profile_sensor_data)

    def cb(self, m):
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if img is not None:
            self.n += 1
            self.q.clear()
            self.q.append((time.monotonic(), img))


def halves(img):
    """拼接帧切成左右眼：竖排按上下切，横排按左右切。"""
    h, w = img.shape[:2]
    if h > w * 1.5:
        return [('上', img[:h // 2]), ('下', img[h // 2:])]
    if w > h * 1.5:
        return [('左', img[:, :w // 2]), ('右', img[:, w // 2:])]
    return [('全', img)]


def trial(cam, dec, timeout):
    t0 = time.monotonic()
    n0, ndec, last = cam.n, 0, None
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(cam, timeout_sec=0.05)
        if not cam.q:
            continue
        ts, img = cam.q[-1]
        if time.monotonic() - ts > 0.3:      # 丢掉过期的帧
            continue
        last = img
        for eye, part in halves(img):
            data, _, _ = dec.detectAndDecode(part)
            ndec += 1
            if data:
                return data, eye, time.monotonic() - t0, last, ndec, cam.n - n0
    return None, None, time.monotonic() - t0, last, ndec, cam.n - n0


def main():
    sys.stdout.reconfigure(line_buffering=True)
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/image_combine_jpeg')
    p.add_argument('--decoder', default='aruco', choices=['aruco', 'plain'])
    p.add_argument('--save-dir', default='/root/bench_fail')
    a = p.parse_args()
    import os
    os.makedirs(a.save_dir, exist_ok=True)

    dec = cv2.QRCodeDetectorAruco() if a.decoder == 'aruco' else cv2.QRCodeDetector()
    rclpy.init()
    cam = Cam(a.topic)
    t0 = time.monotonic()
    while not cam.n and time.monotonic() - t0 < 10:
        rclpy.spin_once(cam, timeout_sec=0.2)
    if not cam.n:
        print(json.dumps({'fatal': 'no frame on %s' % a.topic}))
        return 1
    print(json.dumps({'ready': True, 'shape': list(cam.q[-1][1].shape)}))

    k = 0
    for line in sys.stdin:
        parts = line.split()
        if not parts:
            continue
        if parts[0] == 'Q':
            break
        if parts[0] != 'T':
            continue
        timeout = float(parts[1]) if len(parts) > 1 else 3.0
        text, eye, sec, frame, ndec, nframes = trial(cam, dec, timeout)
        sharp = 0.0
        if frame is None:
            k += 1
            fail = None
        else:
            sharp = float(cv2.Laplacian(frame, cv2.CV_64F).var())
            if text is None:
                k += 1
                fail = 'fail_%02d.jpg' % k
                cv2.imwrite(os.path.join(a.save_dir, fail), frame)
            else:
                fail = None
        print(json.dumps({'text': text, 'eye': eye, 'sec': round(sec, 3),
                          'sharp': round(sharp), 'frames': nframes,
                          'decodes': ndec, 'fail': fail}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
