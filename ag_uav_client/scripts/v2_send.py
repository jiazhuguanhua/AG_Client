#!/usr/bin/env python3
"""Send one local V2 intent to the UAV gateway."""
import argparse
import time
from pathlib import Path

import rospy
from sensor_msgs.msg import CompressedImage
from slicer_air_ground_msgs.msg import V2Command

from ag_uav_client.ros_runtime import init_ros, publish_intent
from ag_uav_client.v2 import INTENT, MAX_JPEG_BYTES, OPERATIONS, validate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('op', choices=OPERATIONS)
    parser.add_argument('task_id')
    parser.add_argument('--lat', type=float)
    parser.add_argument('--lon', type=float)
    parser.add_argument('--mvp-id')
    parser.add_argument('--before-id')
    parser.add_argument('--qr-id')
    parser.add_argument('--measured-at', type=float)
    parser.add_argument('--revision', type=int)
    parser.add_argument('--altitude-m', type=float)
    parser.add_argument('--image-id')
    parser.add_argument('--image', type=Path, help='JPEG to attach to REPORT_QR or SET_TARGET')
    args = parser.parse_args(rospy.myargv()[1:])
    command = dict(op=args.op, task_id=args.task_id)
    point = {key: getattr(args, key) for key in ('lat', 'lon', 'image_id')
             if getattr(args, key) is not None}
    if point:
        field = {'SET_TARGET': 'target', 'REPORT_QR': 'qr'}.get(args.op, 'point')
        command[field] = point
    metadata = {key: getattr(args, key) for key in ('qr_id', 'measured_at', 'revision', 'altitude_m')
                if getattr(args, key) is not None}
    if metadata:
        command.setdefault('qr', {}).update(metadata)
    if args.mvp_id is not None:
        command['mvp_id'] = args.mvp_id
    if args.before_id is not None:
        command['before_id'] = args.before_id
    if args.image:
        try:
            with args.image.open('rb') as stream:
                data = stream.read(MAX_JPEG_BYTES + 1)
            image = CompressedImage(format='jpeg', data=data)
            image.header.stamp = rospy.Time.from_sec(args.measured_at) if args.measured_at else rospy.Time.from_sec(time.time())
            command['image'] = image
        except (OSError, ValueError, OverflowError) as exc:
            parser.error(str(exc))
    try:
        validate(command, wire=False)
    except ValueError as exc:
        parser.error(str(exc))
    init_ros(rospy, name='ag_v2_send')
    publisher = rospy.Publisher(INTENT, V2Command, queue_size=1, latch=False)
    publish_intent(rospy, publisher, command)
    time.sleep(.2)
    print('一次意图已提交给 UAV gateway，请看 UAV/UGV state。')


if __name__ == '__main__':
    try:
        main()
    except (TimeoutError, rospy.ROSException) as exc:
        raise SystemExit(str(exc))
