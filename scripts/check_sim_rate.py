#!/usr/bin/env python3
"""Measure an existing lab simulation without controlling it or opening a GUI."""

import argparse
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, LaserScan


def sample(node, seconds):
    clock = None
    counts = {'/scan': 0, '/inspection/camera/image_raw': 0}

    def on_clock(msg):
        nonlocal clock
        clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def counter(topic):
        def received(_):
            counts[topic] += 1
        return received

    node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)
    for topic, kind in zip(counts, (LaserScan, Image)):
        node.create_subscription(kind, topic, counter(topic), qos_profile_sensor_data, raw=True)
    deadline = time.monotonic() + 12
    while clock is None or not all(counts.values()):
        if time.monotonic() >= deadline:
            missing = ([] if clock is not None else ['/clock']) + [t for t in counts if not counts[t]]
            raise SystemExit('没有收到消息，请检查仿真及 ROS_DOMAIN_ID。缺失 ' + ', '.join(missing))
        rclpy.spin_once(node, timeout_sec=0.2)

    start, sim_start = time.monotonic(), clock
    initial = counts.copy()
    while time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
        if clock < sim_start:
            raise SystemExit('采样期间仿真时间已重置，请重新采样。')
    wall, sim = time.monotonic() - start, clock - sim_start
    if sim <= 0:
        raise SystemExit('仿真时间没有推进，请检查 Gazebo 是否处于暂停状态。')
    print(f'实时时间 {wall:.2f} s    仿真时间 {sim:.2f} s    RTF {sim / wall:.3f}')
    for topic, value in counts.items():
        n = value - initial[topic]
        print(f'{topic:<30} 每仿真秒 {n / sim:5.2f} 条    每现实秒 {n / wall:5.2f} 条')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=30, help='采样时长，单位为现实秒')
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('--seconds 须为正整数')
    rclpy.init()
    node = rclpy.create_node('lab_rate_check')
    try:
        sample(node, args.seconds)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
