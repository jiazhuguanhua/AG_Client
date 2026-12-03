"""ROS-facing services and state topics for two independent vehicle masters."""

from copy import copy
from threading import Event, Lock, Thread
from time import monotonic

import rospy
from std_msgs.msg import Bool

from .inventory import Inventory, missing_mask
from .msg import DeviceState, QrInfo, QrInfos, QrReport, QrReports
from .srv import (
    GetQrInfo, GetQrInfoResponse, GetQrReports, GetQrReportsResponse,
    UploadQrInfo, UploadQrInfoResponse, UploadQrReport, UploadQrReportResponse,
)
from .transport import QR_PATH, STATE_PATH, TRANSFER_ERRORS, fetch, serve


PORT = 17930
QR_TIMEOUT_S = 999 * 60
RADIO_IP = {"uav": "192.168.10.32", "ugv": "192.168.10.33"}


class Bridge:
    def __init__(self, role):
        self.role = role
        self.peer_role = "ugv" if role == "uav" else "uav"
        self.local_address = (rospy.get_param("~bind_ip", "0.0.0.0"),
                              int(rospy.get_param("~port", PORT)))
        self.peer_address = (rospy.get_param("~peer_ip", RADIO_IP[self.peer_role]),
                             int(rospy.get_param("~peer_port", PORT)))
        self.request_timeout = float(rospy.get_param("~connect_timeout_s", 1.0))
        self.period = 1.0 / float(rospy.get_param("~poll_hz", 2.0))
        self.source_timeout = float(rospy.get_param("~source_timeout_s", 3.0))
        self.qr_deadline = monotonic() + float(rospy.get_param("~qr_timeout_s", QR_TIMEOUT_S))
        self.outgoing = Inventory()
        self.incoming = Inventory()
        self.delivery_lock = Lock()
        self.delivery_confirmed = False
        self.stop = Event()
        self.state_lock = Lock()
        self.source_state = DeviceState()
        self.source_received_at = float("-inf")
        self.peer_state = DeviceState()
        self.last_qr_publication = None
        self.outgoing_type = QrReports if role == "uav" else QrInfos
        self.incoming_type = QrInfos if role == "uav" else QrReports
        self.local_state_pub = rospy.Publisher(f"~{role}_state", DeviceState, queue_size=1, latch=True)
        self.peer_state_pub = rospy.Publisher(f"~{self.peer_role}_state", DeviceState, queue_size=1, latch=True)
        self.source_sub = rospy.Subscriber("~source_state", DeviceState, self.update_source, queue_size=1)
        self.delivery_pub = rospy.Publisher("~qr_delivery_confirmed", Bool, queue_size=1, latch=True)
        self.delivery_pub.publish(False)
        if role == "uav":
            self.services = [
                rospy.Service("~upload_qr_report", UploadQrReport, self.upload_report),
                rospy.Service("~get_qr_info", GetQrInfo, self.read_info),
            ]
        else:
            self.qr_pub = rospy.Publisher("~qr_reports", QrReports, queue_size=1, latch=True)
            self.services = [
                rospy.Service("~upload_qr_info", UploadQrInfo, self.upload_info),
                rospy.Service("~get_qr_reports", GetQrReports, self.read_reports),
            ]
            self.publish_reports()

    def upload_report(self, request):
        report = request.report
        if report.kind not in (QrReport.TARGET_QR, QrReport.REPORT_QR_1, QrReport.REPORT_QR_2):
            return UploadQrReportResponse(False, "未知的二维码类别")
        if not report.content:
            return UploadQrReportResponse(False, "二维码内容为空")
        if report.scanned_at.is_zero():
            report.scanned_at = rospy.Time.now()
        self.store_outgoing(report)
        return UploadQrReportResponse(True, "已缓存，等待对端取回")

    def upload_info(self, request):
        if request.kind not in (QrInfo.TARGET_QR, QrInfo.REPORT_QR):
            return UploadQrInfoResponse(False, "未知的二维码类别")
        if not request.content:
            return UploadQrInfoResponse(False, "二维码内容为空")
        self.store_outgoing(QrInfo(kind=request.kind, content=request.content, scanned_at=rospy.Time.now()))
        return UploadQrInfoResponse(True, "已缓存，等待对端取回")

    def store_outgoing(self, entry):
        with self.delivery_lock:
            if self.outgoing.store([entry]):
                self.delivery_confirmed = False
                self.delivery_pub.publish(False)

    def confirm_delivery(self, path, etag):
        if path != QR_PATH:
            return
        with self.delivery_lock:
            revision, entries = self.outgoing.snapshot()
            if entries and etag == f'"{revision}"' and not self.delivery_confirmed:
                self.delivery_confirmed = True
                self.delivery_pub.publish(True)

    def read_info(self, _request):
        _, infos = self.incoming.snapshot()
        return GetQrInfoResponse(QrInfos(infos=infos))

    def read_reports(self, _request):
        return GetQrReportsResponse(self.report_snapshot()[1])

    def report_snapshot(self):
        revision, reports = self.incoming.snapshot()
        mask = missing_mask(reports)
        if not mask:
            status = QrReports.GET_MSG_GOOD
        elif monotonic() < self.qr_deadline:
            status = QrReports.WAITING_MSG
        elif reports:
            status = QrReports.GET_MSG_BAD
        else:
            status = QrReports.WAITING_MSG_TIMEOUT
        return revision, QrReports(status=status, missing_mask=mask, reports=reports)

    def publish_reports(self):
        revision, snapshot = self.report_snapshot()
        publication = revision, snapshot.status
        if publication != self.last_qr_publication:
            self.qr_pub.publish(snapshot)
            self.last_qr_publication = publication

    def update_source(self, message):
        with self.state_lock:
            self.source_state = message
            self.source_received_at = monotonic()

    def export_state(self):
        with self.state_lock:
            state = copy(self.source_state)
            recent = monotonic() - self.source_received_at <= self.source_timeout
        state.link_online = True
        if not recent:
            state.status_valid = state.global_valid = state.local_valid = state.heading_valid = False
            state.stop_valid = state.gnss_valid = False
        return None, state

    def export_qr(self):
        revision, entries = self.outgoing.snapshot()
        if self.role == "uav":
            snapshot = QrReports(reports=entries)
        else:
            snapshot = QrInfos(infos=entries)
        return f'"{revision}"', snapshot

    def poll_state(self):
        while not self.stop.is_set():
            self.local_state_pub.publish(self.export_state()[1])
            try:
                _, state = self.get_peer(STATE_PATH, DeviceState)
            except TRANSFER_ERRORS:
                if self.peer_state.link_online:
                    rospy.logwarn("空地链路中断，对端 %s", self.peer_role)
                self.peer_state.link_online = False
                self.peer_state.connected = False
            else:
                if not self.peer_state.link_online:
                    rospy.loginfo("空地链路已连接，对端 %s", self.peer_role)
                self.peer_state = state
                self.peer_state.link_online = True
            self.peer_state_pub.publish(self.peer_state)
            self.stop.wait(self.period)

    def poll_qr(self):
        etag = None
        while not self.stop.is_set():
            try:
                new_etag, snapshot = self.get_peer(QR_PATH, self.incoming_type, etag)
            except TRANSFER_ERRORS as error:
                rospy.logdebug_throttle(10, "对端二维码暂不可读 %s", error)
            else:
                if snapshot is not None:
                    self.incoming.store(snapshot.infos if self.role == "uav" else snapshot.reports)
                # The next request acknowledges this revision only after local caching.
                etag = new_etag
            if self.role == "ugv":
                self.publish_reports()
            self.stop.wait(self.period)

    def get_peer(self, path, message_type, etag=None):
        return fetch(self.peer_address, self.request_timeout, path, message_type, etag)

    def run(self):
        server = serve(self.local_address, {STATE_PATH: self.export_state, QR_PATH: self.export_qr},
                       on_not_modified=self.confirm_delivery)
        rospy.loginfo("空地桥监听 %s:%d，对端 %s:%d", *self.local_address, *self.peer_address)
        threads = [Thread(target=poll, daemon=True) for poll in (self.poll_state, self.poll_qr)]
        for thread in threads:
            thread.start()
        try:
            rospy.spin()
        finally:
            self.stop.set()
            server.shutdown()
            server.server_close()
            for thread in threads:
                thread.join(timeout=self.request_timeout)


def main(role):
    rospy.init_node(f"ag_{role}")
    Bridge(role).run()
