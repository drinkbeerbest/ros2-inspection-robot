#!/usr/bin/env python3

import os
import re

SOURCE = os.path.expanduser(
    '~/ros2_ws/src/wpr_simulation2/models/wpb_home_lidar.model')


def strip_gazebo_blocks(text):
    pattern = re.compile(r'<gazebo reference="kinect2[^"]*">.*?</gazebo>', re.S)
    return pattern.sub('', text)


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out_dir = os.path.join(root, 'models')
    os.makedirs(out_dir, exist_ok=True)
    with open(SOURCE, 'r') as handle:
        text = handle.read()
    text = strip_gazebo_blocks(text)
    output = os.path.join(out_dir, 'wpb_inspection.model')
    with open(output, 'w') as handle:
        handle.write(text)
    print(output, len(text))


if __name__ == '__main__':
    main()
