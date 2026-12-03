#!/usr/bin/env python3
"""Collect the vehicle state already assembled by the Slicer status node."""

import rospy
from slicer_interfaces.msg import UgvStatus

from ag_uav.msg import DeviceState
from ag_uav.telemetry import Collector, valid_coordinates


def assemble(samples):
    status = samples.get("status")
    if status is None:
        return DeviceState()
    return DeviceState(
        status_valid=True,
        connected=status.base_online,
        phase=status.phase,
        estop=status.estop,
        hold=status.hold,
        stop_valid=status.stop_valid,
        stopped=status.stopped,
        manual_override=status.manual_override,
        reason=status.reason,
        gnss_valid=status.gnss_valid,
        gnss_fix_type=status.gnss_fix_type,
        global_valid=status.wgs84_valid and valid_coordinates(
            status.wgs84_latitude_deg, status.wgs84_longitude_deg),
        latitude_deg=status.wgs84_latitude_deg,
        longitude_deg=status.wgs84_longitude_deg,
        altitude_m=float("nan"),
        global_stamp=status.wgs84_stamp,
        local_valid=status.pose_valid,
        local_pose=status.pose,
        heading_valid=status.yaw_enu_valid,
        heading_enu_rad=status.yaw_enu_rad,
        heading_stamp=status.yaw_enu_stamp,
    )


if __name__ == "__main__":
    rospy.init_node("ag_ugv_state")
    collector = Collector(
        [("status", rospy.get_param("~status_topic", "/ugv/status"), UgvStatus)],
        rospy.get_param("~output_topic", "/ag_ugv/source_state"),
        assemble,
    )
    rospy.spin()
