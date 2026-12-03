#!/usr/bin/env python3
"""Stamp local V2 intents and publish UAV telemetry."""
import threading
import time

import rospy
from sensor_msgs.msg import NavSatFix
from slicer_air_ground_msgs.msg import V2Command, V2State
from std_msgs.msg import String

from ag_uav_client.v2 import (
    COMMAND, INTENT, UAV_STATE, coordinates, snapshot, validate, vehicle_position,
)
from ag_uav_client.v2_ros import command_from_ros, command_to_ros, state_to_ros


class UavGateway:
    def __init__(self):
        self.lock = threading.Lock()
        self.sequence = 0
        self.last_command = None
        self.last_qr_report = None
        self.fix = None
        self.flight_phase = None
        self.command = rospy.Publisher(COMMAND, V2Command, queue_size=32, latch=False)
        self.state = rospy.Publisher(UAV_STATE, V2State, queue_size=1, latch=True)
        self.inputs = [
            rospy.Subscriber(INTENT, V2Command, self.send, queue_size=32),
            rospy.Subscriber(rospy.get_param('~fix_topic', '/uav/fix'), NavSatFix, self.on_fix, queue_size=1),
            rospy.Subscriber(rospy.get_param('~phase_topic', '/uav/phase'), String, self.on_phase, queue_size=1),
        ]
        self.timer = rospy.Timer(rospy.Duration(1), self.publish_state)

    def on_fix(self, fix):
        position = vehicle_position()
        if fix.status.status >= 0 and not fix.header.stamp.is_zero():
            try:
                location = coordinates(dict(lat=fix.latitude, lon=fix.longitude))
                position = vehicle_position(location['lat'], location['lon'], fix.header.stamp.to_sec())
            except ValueError:
                pass
        with self.lock:
            self.fix = position

    def on_phase(self, message):
        with self.lock:
            self.flight_phase = (message.data.strip() or None, time.monotonic())

    def send(self, message):
        try:
            command = validate(command_from_ros(message, wire=False), wire=False)
            with self.lock:
                if not self.command.get_num_connections():
                    rospy.logwarn('V2 intent not sent: no subscriber on %s', COMMAND)
                    return
                self.sequence = max(self.sequence + 1, time.time_ns() // 1000)
                command.update(version=2, seq=self.sequence, sent_at=rospy.Time.now().to_sec())
                self.command.publish(command_to_ros(command))
                receipt = {key: command[key] for key in ('task_id', 'op', 'seq', 'sent_at')}
                receipt.update(accepted=None, received_at=None, reason=None)
                if command['op'] == 'REPORT_QR':
                    receipt['qr_id'] = command['qr']['qr_id']
                    self.last_qr_report = receipt
                else:
                    self.last_command = receipt
                self._publish_state()
        except ValueError as exc:
            rospy.logwarn('Invalid V2 intent: %s', exc)

    def _publish_state(self):
        now = rospy.Time.now().to_sec()
        position = self.fix
        if not position or not position['valid'] or not 0 <= now - position['measured_at'] <= 2.0:
            position = vehicle_position()
        phase = self.flight_phase
        phase = phase[0] if phase and time.monotonic() - phase[1] <= 2.0 else None
        last = self.last_command
        data = snapshot('uav', now, position, phase=phase, task_id=last['task_id'] if last else None,
                        last_command=last, last_qr_report=self.last_qr_report)
        self.state.publish(state_to_ros(data))

    def publish_state(self, _event):
        with self.lock:
            self._publish_state()


if __name__ == '__main__':
    rospy.init_node('ag_uav_gateway')
    gateway = UavGateway()
    rospy.spin()
