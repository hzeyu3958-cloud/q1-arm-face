#!/usr/bin/env python3
"""板端：从 GS130W 的 JPEG 话题抓一帧存成图片，用于确认相机当前看到的画面。

python3 grab_frame.py --out /root/frame.jpg
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/image_combine_jpeg')
    p.add_argument('--out', default='/root/frame.jpg')
    p.add_argument('--timeout', type=float, default=10.0)
    a = p.parse_args()

    rclpy.init()
    n = Node('grab')
    got = []
    n.create_subscription(CompressedImage, a.topic, lambda m: got.append(m.data),
                          qos_profile_sensor_data)
    t = a.timeout
    while not got and t > 0:
        rclpy.spin_once(n, timeout_sec=0.5)
        t -= 0.5
    if got:
        with open(a.out, 'wb') as f:
            f.write(bytes(got[0]))
        print('saved', len(got[0]), 'bytes ->', a.out)
    else:
        print('no frame on', a.topic)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
