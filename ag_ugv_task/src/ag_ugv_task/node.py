"""Bridge V2 route edits to the UGV's existing single-Action executor."""
import copy
import importlib
from pathlib import Path
import queue
import sys
import time

import roslib.packages
import rospkg
import rospy
from slicer_air_ground_msgs.msg import V2Command, V2State

from ag_uav_client.v2 import COMMAND, QR_CAPTURE, STATE, number, snapshot, validate, vehicle_position
from ag_uav_client.v2_ros import command_from_ros, state_to_ros

from .executor import TaskExecutor
from .navigation import RosNavigation
from .route import Route


def load_vehicle_modules():
    """Find only the installed car geographic modules, not its task interface."""
    share = Path(rospkg.RosPack().get_path('ugv_navigation'))
    candidates = [share / 'scripts']
    candidates.extend(Path(path).resolve().parent for path in
                      (roslib.packages.find_resource('ugv_navigation', 'geographic.py')))
    for directory in candidates:
        if all((directory / (name + '.py')).is_file() for name in (
                'geographic', 'geographic_goal_core', 'geographic_core')):
            sys.path.insert(0, str(directory))
            return tuple(importlib.import_module(name) for name in
                         ('geographic', 'geographic_goal_core', 'geographic_core'))
    raise RuntimeError('Source the original UGV navigation workspace with its geographic modules installed')


class GroundNode:
    def __init__(self, backend, executor_type, position, executor_options=None):
        self.backend, self.position = backend, position
        self.route = Route()
        self.executor = executor_type(self.route, backend, **(executor_options or {}))
        self.last_command = None
        self.last_qr_report = None
        self.qr_task_id = None
        self.qr_reports = {}
        self.inbox = queue.Queue(maxsize=64)
        self.publisher = rospy.Publisher(STATE, V2State, queue_size=1, latch=True)
        self.qr_capture = rospy.Publisher(QR_CAPTURE, V2Command, queue_size=8, latch=True)
        self.subscriber = rospy.Subscriber(COMMAND, V2Command, self.receive, queue_size=64, buff_size=1024 * 1024)
        self.last_signature = None
        self.published = float('-inf')

    def receive(self, message):
        try:
            self.inbox.put_nowait((message, rospy.Time.now().to_sec()))
        except queue.Full:
            rospy.logwarn_throttle(2, 'V2 task command queue is full')

    def report_qr(self, command):
        command = validate(command)
        self.route.accept_sequence(command['seq'])
        task_id, report = command['task_id'], command['qr']
        if self.qr_task_id != task_id:
            self.qr_task_id = task_id
            self.qr_reports.clear()
        report = dict(report, task_id=task_id)
        if 'image' in command:
            report['image'] = command['image']
        previous = self.qr_reports.get(report['qr_id'])
        if previous is not None:
            if report['revision'] < previous['revision']:
                raise ValueError('STALE_QR_REVISION')
            if report['revision'] == previous['revision'] and report != previous:
                raise ValueError('QR_REVISION_CONFLICT')
        self.qr_reports[report['qr_id']] = report
        return dict(accepted=True)

    def process(self, message, received_at):
        command = command_from_ros(message)
        try:
            if command.get('op') == 'REPORT_QR':
                result = self.report_qr(command)
            else:
                result = self.executor.command(command)
        except ValueError as exc:
            result = dict(accepted=False, reason=str(exc))
        receipt = {
            key: command.get(key) if isinstance(command.get(key), str) else None
            for key in ('task_id', 'op')
        }
        seq, stamp = command.get('seq'), command.get('sent_at')
        receipt.update(seq=seq if type(seq) is int else None,
                       sent_at=stamp if number(stamp) else None,
                       received_at=received_at, accepted=result['accepted'],
                       reason=result.get('reason') or None)
        if command.get('op') == 'REPORT_QR':
            qr = command.get('qr')
            qr_id = qr.get('qr_id') if isinstance(qr, dict) else None
            receipt['qr_id'] = qr_id if isinstance(qr_id, str) else None
            self.last_qr_report = receipt
        else:
            self.last_command = receipt
        if result['accepted'] and 'image' in command:
            self.qr_capture.publish(message)
        self.publish_if_changed()

    def publish_if_changed(self):
        exec_ = self.executor
        active = exec_.active[0]['public'] if exec_.active else None
        phase = self.route.phase
        reason = self.route.reason or None
        if phase in ('CANCELING', 'CANCELED'):
            phase = {'CANCELING': 'STOPPING', 'CANCELED': 'STOPPED'}[phase]
        elif phase == 'READY' and active:
            phase = 'SWITCHING'
        if self.route.phase == 'READY' and not active:
            status = self.backend.active_server_goal()
            if status is not False:
                reason = 'WAITING_NAVIGATION' if status is None else 'NAVIGATION_BUSY'

        summary = dict(task_id=self.route.task_id, phase=phase, reason=reason,
                       active=active, mvps=self.route.mvps, target=self.route.target,
                       last_command=self.last_command, last_qr_report=self.last_qr_report,
                       qr_reports=[{key: value for key, value in report.items() if key != 'image'}
                                   for report in self.qr_reports.values()])
        now = time.monotonic()
        if summary != self.last_signature or now - self.published >= 1.0:
            data = snapshot('ugv', rospy.Time.now().to_sec(), self.position(), **summary)
            self.publisher.publish(state_to_ros(data))
            self.last_signature, self.published = copy.deepcopy(summary), now

    def run(self):
        try:
            while not rospy.is_shutdown():
                for _ in range(16):
                    try:
                        raw, stamp = self.inbox.get_nowait()
                    except queue.Empty:
                        break
                    self.process(raw, stamp)
                # Don't touch another goal when starting alongside an existing navigator.
                if (self.route.phase != 'READY' or self.executor.active is not None
                        or self.backend.active_server_goal() is False):
                    self.executor.tick()
                self.publish_if_changed()
                time.sleep(.05)
        finally:
            self.executor.shutdown()


def base_position(status, geometry, coordinates, fix_max_age):
    try:
        obs = status['latest_observation']
        stamp = obs['stamp']
        age = rospy.Time.now().to_sec() - stamp
        if (obs['fresh_rtk_usable'] is True and obs['gga_quality'] == 4
                and 0 <= age <= fix_max_age):
            x, y = obs['base_xy']
            origin = geometry.origin_record(status)
            lat, lon, _ = coordinates.enu_to_geodetic([x, y, 0.], origin)
            if number(lat) and number(lon):
                return vehicle_position(lat, lon, stamp)
    except (TypeError, KeyError, ValueError, ArithmeticError):
        pass
    return vehicle_position()


def main():
    rospy.init_node('ag_ugv_task')
    geographic_client, geographic, coordinates = load_vehicle_modules()
    backend = RosNavigation(rospy, rospy.get_param('~action', '/ugv/move_base'),
                            geographic_client.GeographicClient, geographic)

    def current_position():
        try:
            status = backend.status()
        except ValueError:
            return vehicle_position()
        return base_position(status, geographic, coordinates, backend.geo.fix_age)

    options = {key: rospy.get_param('~' + key, default) for key, default in (
        ('via_pass_radius_m', .25), ('segment_timeout_s', 120.),
        ('cancel_timeout_s', 3.), ('stop_timeout_s', 8.))}
    GroundNode(backend, TaskExecutor, current_position, options).run()
