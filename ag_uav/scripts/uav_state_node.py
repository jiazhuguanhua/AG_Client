#!/usr/bin/env python3
"""Collect autopilot mode, global position, and local ENU pose from MAVROS."""

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from sensor_msgs.msg import NavSatFix, NavSatStatus

from ag_uav.msg import DeviceState
from ag_uav.telemetry import Collector, valid_coordinates, yaw_enu


def assemble(samples):
    state = DeviceState()
    autopilot = samples.get("autopilot")
    if autopilot is not None:
        state.status_valid = True
        state.connected = autopilot.connected
        state.armed = autopilot.armed
        state.guided = autopilot.guided
        state.manual_input = autopilot.manual_input
        state.mode = autopilot.mode
        state.system_status = autopilot.system_status

    fix = samples.get("fix")
    if fix is not None:
        state.global_valid = (fix.status.status != NavSatStatus.STATUS_NO_FIX
                              and valid_coordinates(fix.latitude, fix.longitude))
        state.latitude_deg = fix.latitude
        state.longitude_deg = fix.longitude
        state.altitude_m = fix.altitude
        state.global_stamp = fix.header.stamp

    pose = samples.get("pose")
    if pose is not None:
        state.local_valid = True
        state.local_pose = pose
        heading = yaw_enu(pose.pose.orientation)
        if heading is not None:
            state.heading_valid = True
            state.heading_enu_rad = heading
            state.heading_stamp = pose.header.stamp
    return state


if __name__ == "__main__":
    rospy.init_node("ag_uav_state")
    collector = Collector(
        [
            ("autopilot", rospy.get_param("~state_topic", "/mavros/state"), State),
            ("fix", rospy.get_param("~global_position_topic", "/mavros/global_position/global"), NavSatFix),
            ("pose", rospy.get_param("~local_position_topic", "/mavros/local_position/pose"), PoseStamped),
        ],
        rospy.get_param("~output_topic", "/ag_uav/source_state"),
        assemble,
    )
    rospy.spin()
