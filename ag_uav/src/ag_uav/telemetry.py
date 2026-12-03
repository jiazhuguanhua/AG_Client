"""Collect local ROS messages into a vehicle state snapshot."""

from math import atan2, isfinite
from threading import Lock
from time import monotonic

import rospy

from .msg import DeviceState


class Collector:
    def __init__(self, inputs, output_topic, assemble):
        self.samples = {}
        self.lock = Lock()
        self.assemble = assemble
        self.timeout = float(rospy.get_param("~input_timeout_s", 3.0))
        hz = float(rospy.get_param("~state_hz", 2.0))
        self.publisher = rospy.Publisher(output_topic, DeviceState, queue_size=1, latch=True)
        self.subscribers = [
            rospy.Subscriber(topic, message_type, self.update, key, queue_size=1)
            for key, topic, message_type in inputs
        ]
        self.timer = rospy.Timer(rospy.Duration(1.0 / hz), self.publish)

    def update(self, message, key):
        with self.lock:
            self.samples[key] = message, monotonic()

    def publish(self, _event):
        now = monotonic()
        with self.lock:
            fresh = {key: message for key, (message, received) in self.samples.items()
                     if now - received <= self.timeout}
        state = self.assemble(fresh)
        state.header.stamp = rospy.Time.now()
        self.publisher.publish(state)


def valid_coordinates(latitude, longitude):
    return -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0


def yaw_enu(orientation):
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    norm_squared = x*x + y*y + z*z + w*w
    if not isfinite(norm_squared) or norm_squared <= 0.0:
        return None
    return atan2(2.0 * (w*z + x*y), norm_squared - 2.0 * (y*y + z*z))
