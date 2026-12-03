#!/usr/bin/env python3
"""After sourcing the AG_Client catkin setup.bash, run this file with Python 3."""

import multiprocessing
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import traceback
import unittest
import warnings
from contextlib import ExitStack
from math import pi, sqrt
from pathlib import Path

import rospy
from ag_uav.msg import DeviceState, QrInfo, QrReport, QrReports
from ag_uav.srv import GetQrInfo, GetQrReports, UploadQrInfo, UploadQrReport
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool


UGV_STATUS_TOPIC = "/integration/slicer/status"
UAV_STATE_TOPIC = "/integration/mavros/state"
UAV_FIX_TOPIC = "/integration/mavros/fix"
UAV_POSE_TOPIC = "/integration/mavros/pose"
SERVICES = {
    "get_qr_info": GetQrInfo,
    "get_qr_reports": GetQrReports,
    "upload_qr_info": UploadQrInfo,
    "upload_qr_report": UploadQrReport,
}


def loopback_ports(count):
    with ExitStack() as stack:
        listeners = [stack.enter_context(socket.socket()) for _ in range(count)]
        for listener in listeners:
            listener.bind(("127.0.0.1", 0))
        return [listener.getsockname()[1] for listener in listeners]


def wait_for(description, check, timeout=15):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(0.1)
    raise AssertionError(f"Timed out waiting for {description}")


def listening(port):
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=0.3):
            return True
    except OSError:
        return False


def ros_environment(master_port, log_dir):
    log_dir.mkdir()
    env = os.environ.copy()
    for key in ("ROS_HOSTNAME", "ROS_NAMESPACE", "ROS_IPV6"):
        env.pop(key, None)
    env.update(
        ROS_MASTER_URI=f"http://127.0.0.1:{master_port}",
        ROS_IP="127.0.0.1",
        ROS_HOME=str(log_dir),
        ROS_LOG_DIR=str(log_dir),
    )
    return env


class RosProcess:
    def __init__(self, commands, env, log_path):
        with log_path.open("w") as output:
            self.process = subprocess.Popen(
                commands, env=env, stdout=output, stderr=subprocess.STDOUT,
                start_new_session=True,
            )

    def close(self):
        if self.process.poll() is not None:
            return
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
            self.process.wait(timeout=5)


def client_main(conn, parent_conn, env, role):
    parent_conn.close()
    os.environ.clear()
    os.environ.update(env)
    # rospy's XML-RPC helpers rely on garbage collection to close their sockets.
    warnings.filterwarnings("ignore", message="unclosed <socket.socket", category=ResourceWarning)
    try:
        rospy.init_node("ag_client_integration", disable_signals=True)
        name = f"ag_{role}"
        latest = {"ugv": None, "uav": None}

        def received(state, source):
            latest[source] = state

        subscribers = [
            rospy.Subscriber(f"/{name}/{source}_state", DeviceState, received, callback_args=source)
            for source in latest
        ]
        latest["qr_delivery"] = None
        subscribers.append(rospy.Subscriber(f"/{name}/qr_delivery_confirmed", Bool, received,
                                            callback_args="qr_delivery"))
        publishers = {}
        conn.send((True, None))
        while True:
            try:
                command, args = conn.recv()
            except EOFError:
                break
            try:
                if command == "wait":
                    for service in args:
                        rospy.wait_for_service(f"/{name}/{service}", timeout=15)
                    result = None
                elif command == "state":
                    result = latest[args[0]]
                elif command == "publish":
                    topic, message = args
                    if topic not in publishers:
                        publishers[topic] = rospy.Publisher(topic, type(message), latch=True, queue_size=1)
                    publishers[topic].publish(message)
                    result = None
                else:
                    result = rospy.ServiceProxy(f"/{name}/{command}", SERVICES[command])(*args)
                conn.send((True, result))
            except Exception:
                conn.send((False, traceback.format_exc()))
        for subscriber in subscribers:
            subscriber.unregister()
        rospy.signal_shutdown("integration test finished")
    except Exception:
        conn.send((False, traceback.format_exc()))
    finally:
        conn.close()


class RosClient:
    def __init__(self, env, role):
        # Fork before initializing rospy so both clients inherit catkin's loaded packages.
        context = multiprocessing.get_context("fork")
        self.conn, child = context.Pipe()
        self.process = context.Process(target=client_main, args=(child, self.conn, env, role))
        self.process.start()
        child.close()
        try:
            self.receive()
        except BaseException:
            self.close()
            raise

    def receive(self):
        if not self.conn.poll(20):
            raise AssertionError("ROS test client did not respond")
        ok, result = self.conn.recv()
        if not ok:
            raise AssertionError(result)
        return result

    def call(self, command, *args):
        self.conn.send((command, args))
        return self.receive()

    def close(self):
        self.conn.close()
        self.process.join(timeout=3)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(timeout=3)


def qr_report(kind, content, sequence):
    report = QrReport(
        kind=kind, content=content, scanned_at=rospy.Time(100 + sequence, 123456789),
        latitude_deg=39.95 + sequence * 0.001, longitude_deg=116.32 - sequence * 0.001,
    )
    report.local_position.header.stamp = report.scanned_at
    report.local_position.header.frame_id = "map"
    report.local_position.point.x = 1.5 + sequence
    report.local_position.point.y = -2.25
    report.local_position.point.z = 0.5
    report.photo.header.stamp = report.scanned_at
    report.photo.header.frame_id = "camera"
    report.photo.format = "jpeg"
    report.photo.data = bytes([0xFF, 0xD8, 0, sequence, 0xFF, 0xD9])
    return report


class RosIntegrationTest(unittest.TestCase):
    def test_two_masters(self):
        log_dir = Path(tempfile.mkdtemp(prefix="ag-client-ros-test-"))
        try:
            with ExitStack() as cleanup:
                self.exercise_bridges(cleanup, log_dir)
        except BaseException:
            print(f"ROS integration logs: {log_dir}", file=sys.stderr, flush=True)
            raise
        shutil.rmtree(log_dir)

    def exercise_bridges(self, cleanup, log_dir):
        ugv_master, uav_master, ugv_port, uav_port = loopback_ports(4)
        ugv_env = ros_environment(ugv_master, log_dir / "ugv")
        uav_env = ros_environment(uav_master, log_dir / "uav")
        for side, master, env in (("ugv", ugv_master, ugv_env), ("uav", uav_master, uav_env)):
            core = RosProcess(["roscore", "-p", str(master)], env, log_dir / f"{side}-core.log")
            cleanup.callback(core.close)
        wait_for("UGV ROS master", lambda: listening(ugv_master))
        wait_for("UAV ROS master", lambda: listening(uav_master))
        ugv = RosClient(ugv_env, "ugv")
        cleanup.callback(ugv.close)
        uav = RosClient(uav_env, "uav")
        cleanup.callback(uav.close)

        def launch(side, own_port, peer_port, env, log_name, *extra, start_state=False):
            proc = RosProcess(
                ["roslaunch", f"ag_{side}", f"{side}.launch", "bind_ip:=127.0.0.1",
                 "peer_ip:=127.0.0.1", f"port:={own_port}", f"peer_port:={peer_port}",
                 "poll_hz:=10", "connect_timeout_s:=0.4", f"start_state:={str(start_state).lower()}",
                 "state_hz:=10", "input_timeout_s:=8", *extra],
                env, log_dir / f"{log_name}.log",
            )
            cleanup.callback(proc.close)
            return proc

        def report_status(status, missing_mask):
            def check():
                snapshot = ugv.call("get_qr_reports").snapshot
                if (snapshot.status, snapshot.missing_mask) == (status, missing_mask):
                    return snapshot
                return None

            return wait_for(f"QR report status {status}, missing mask {missing_mask}", check)

        def qr_infos():
            return uav.call("get_qr_info").snapshot.infos

        def upload(client, service, *args):
            response = client.call(service, *args)
            self.assertTrue(response.accepted, response.message)

        def report_entries(snapshot):
            return {report.kind: report for report in snapshot.reports}

        def link_online(client, source):
            state = client.call("state", source)
            return state is not None and state.link_online

        ugv_bridge = launch(
            "ugv", ugv_port, uav_port, ugv_env, "ugv-bridge", "qr_timeout_s:=5",
            f"status_topic:={UGV_STATUS_TOPIC}", start_state=True,
        )
        ugv.call("wait", "get_qr_reports", "upload_qr_info")
        self.assertFalse(report_status(QrReports.WAITING_MSG, 0b111).reports)
        upload(ugv, "upload_qr_info", QrInfo.TARGET_QR, "target v1")
        upload(ugv, "upload_qr_info", QrInfo.REPORT_QR, "report mission")
        upload(ugv, "upload_qr_info", QrInfo.TARGET_QR, "目标 v2")
        self.assertFalse(report_status(QrReports.WAITING_MSG_TIMEOUT, 0b111).reports)
        wait_for("offline upload remains unconfirmed",
                 lambda: ugv.call("state", "qr_delivery") == Bool(False), timeout=4)

        expected_infos = {QrInfo.TARGET_QR: "目标 v2", QrInfo.REPORT_QR: "report mission"}

        def check_infos():
            return {info.kind: info.content for info in qr_infos()} == expected_infos

        uav_bridge = launch(
            "uav", uav_port, ugv_port, uav_env, "uav-bridge", f"state_topic:={UAV_STATE_TOPIC}",
            f"global_position_topic:={UAV_FIX_TOPIC}", f"local_position_topic:={UAV_POSE_TOPIC}",
            start_state=True,
        )
        uav.call("wait", "get_qr_info", "upload_qr_report")
        wait_for("both QR instructions sent before the UAV started", check_infos)
        wait_for("UGV sees confirmation of its QR snapshot",
                 lambda: ugv.call("state", "qr_delivery") == Bool(True))
        self.assertEqual(qr_infos(), qr_infos())

        self.check_state_exchange(ugv, uav)

        target_v1 = qr_report(QrReport.TARGET_QR, "same kind v1", 1)
        target_v2 = qr_report(QrReport.TARGET_QR, "same kind v2", 2)
        report_1 = qr_report(QrReport.REPORT_QR_1, "report 1", 3)
        report_2 = qr_report(QrReport.REPORT_QR_2, "report 2", 4)
        upload(uav, "upload_qr_report", report_2)
        self.assertEqual(
            report_entries(report_status(QrReports.GET_MSG_BAD, 0b011)),
            {report_2.kind: report_2},
        )
        upload(uav, "upload_qr_report", target_v1)
        self.assertEqual(
            report_entries(report_status(QrReports.GET_MSG_BAD, 0b010)),
            {report_2.kind: report_2, target_v1.kind: target_v1},
        )
        upload(uav, "upload_qr_report", target_v2)
        upload(uav, "upload_qr_report", report_1)
        expected_reports = {report.kind: report for report in (target_v2, report_1, report_2)}
        complete = report_status(QrReports.GET_MSG_GOOD, 0)
        self.assertEqual(report_entries(complete), expected_reports)
        self.assertEqual(ugv.call("get_qr_reports").snapshot.reports, complete.reports)
        wait_for("UAV sees confirmation of its QR snapshot",
                 lambda: uav.call("state", "qr_delivery") == Bool(True))

        uav_bridge.close()
        wait_for("UGV observes that the UAV link is offline", lambda: not link_online(ugv, "uav"))
        self.assertFalse(ugv.call("state", "uav").connected)
        self.assertEqual(ugv.call("get_qr_reports").snapshot.reports, complete.reports)
        self.assertEqual(ugv.call("state", "qr_delivery"), Bool(True))
        upload(ugv, "upload_qr_info", QrInfo.TARGET_QR, "目标 v3 while offline")
        expected_infos[QrInfo.TARGET_QR] = "目标 v3 while offline"
        wait_for("a newer snapshot clears the previous confirmation",
                 lambda: ugv.call("state", "qr_delivery") == Bool(False))
        launch("uav", uav_port, ugv_port, uav_env, "uav-restarted")
        uav.call("wait", "get_qr_info", "upload_qr_report")
        wait_for("restarted UAV retrieves the same QR instructions", check_infos)
        wait_for("UGV observes the restarted UAV link", lambda: link_online(ugv, "uav"))
        self.assertEqual(ugv.call("get_qr_reports").snapshot, complete)

        ugv_bridge.close()
        wait_for("UAV observes that the UGV link is offline", lambda: not link_online(uav, "ugv"))
        self.assertTrue(check_infos())
        launch("ugv", ugv_port, uav_port, ugv_env, "ugv-restarted", "qr_timeout_s:=30")
        ugv.call("wait", "get_qr_reports", "upload_qr_info")
        self.assertFalse(report_status(QrReports.WAITING_MSG, 0b111).reports)
        wait_for("UAV observes the restarted UGV link", lambda: link_online(uav, "ugv"))
        self.assertTrue(check_infos())
        upload(uav, "upload_qr_report", target_v1)
        self.assertEqual(
            report_entries(report_status(QrReports.WAITING_MSG, 0b110)),
            {target_v1.kind: target_v1},
        )
        upload(uav, "upload_qr_report", report_1)
        upload(uav, "upload_qr_report", report_2)
        self.assertEqual(
            report_entries(report_status(QrReports.GET_MSG_GOOD, 0)),
            {report.kind: report for report in (target_v1, report_1, report_2)},
        )

    def check_state_exchange(self, ugv, uav):
        from mavros_msgs.msg import State
        from slicer_interfaces.msg import UgvStatus

        stamp = rospy.Time(100, 123456789)
        ugv_status = UgvStatus(
            base_online=True, phase=UgvStatus.STOPPING, hold=True, stop_valid=True, stopped=True,
            reason="integration_hold", gnss_valid=True, gnss_fix_type=UgvStatus.GNSS_FIXED, wgs84_valid=True,
            wgs84_latitude_deg=39.96, wgs84_longitude_deg=116.33, wgs84_stamp=stamp,
            pose_valid=True, yaw_enu_valid=True, yaw_enu_rad=-0.75, yaw_enu_stamp=stamp,
        )
        ugv_status.pose.header.frame_id = "map"
        ugv_status.pose.pose.position.x = 5.25
        ugv_status.pose.pose.orientation.w = 1.0
        uav_state = State(connected=True, armed=True, guided=True, mode="GUIDED", system_status=4)
        uav_fix = NavSatFix(latitude=39.95, longitude=116.32, altitude=16.5)
        uav_fix.status.status = NavSatStatus.STATUS_FIX
        uav_fix.header.stamp = stamp
        uav_pose = PoseStamped()
        uav_pose.header.frame_id = "local_origin"
        uav_pose.header.stamp = stamp
        uav_pose.pose.position.x = -1.25
        uav_pose.pose.orientation.w = uav_pose.pose.orientation.z = sqrt(0.5)
        ugv.call("publish", UGV_STATUS_TOPIC, ugv_status)
        uav.call("publish", UAV_STATE_TOPIC, uav_state)
        uav.call("publish", UAV_FIX_TOPIC, uav_fix)
        uav.call("publish", UAV_POSE_TOPIC, uav_pose)

        def observed_state(client, source, expected_fields):
            state = client.call("state", source)
            if state and state.link_online and state.status_valid and all(
                getattr(state, name) == value for name, value in expected_fields.items()
            ):
                return state
            return None

        expected_states = {
            "uav": {"connected": True, "armed": True, "guided": True, "mode": "GUIDED",
                    "system_status": 4, "global_valid": True, "latitude_deg": 39.95,
                    "longitude_deg": 116.32, "altitude_m": 16.5, "global_stamp": stamp,
                    "local_valid": True, "heading_valid": True, "heading_enu_rad": pi / 2,
                    "heading_stamp": stamp},
            "ugv": {"connected": True, "phase": DeviceState.STOPPING, "hold": True,
                    "stopped": True, "reason": "integration_hold", "global_valid": True,
                    "latitude_deg": 39.96, "longitude_deg": 116.33, "global_stamp": stamp,
                    "stop_valid": True, "gnss_valid": True, "gnss_fix_type": UgvStatus.GNSS_FIXED,
                    "local_valid": True,
                    "heading_valid": True, "heading_enu_rad": -0.75, "heading_stamp": stamp},
        }
        expected_poses = {"uav": uav_pose, "ugv": ugv_status.pose}
        for side, client in (("UGV", ugv), ("UAV", uav)):
            for source, fields in expected_states.items():
                state = wait_for(f"{source.upper()} state on the {side} master",
                                 lambda: observed_state(client, source, fields))
                expected_pose = expected_poses[source]
                self.assertEqual(state.local_pose.header.frame_id, expected_pose.header.frame_id)
                self.assertEqual(state.local_pose.header.stamp, expected_pose.header.stamp)
                self.assertEqual(state.local_pose.pose, expected_pose.pose)


if __name__ == "__main__":
    unittest.main(verbosity=2)
