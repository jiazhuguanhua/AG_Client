"""从当前一侧的 ROS 接口读取状态和收发二维码。"""

import argparse
import math
from pathlib import Path
import time

import rospy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

from ag_uav.msg import DeviceState, QrInfo, QrReport, QrReports
from ag_uav.srv import GetQrInfo, GetQrReports, UploadQrInfo, UploadQrReport


INFO_KINDS = {QrInfo.TARGET_QR: "TARGET_QR", QrInfo.REPORT_QR: "REPORT_QR"}
REPORT_KINDS = {
    QrReport.TARGET_QR: "TARGET_QR",
    QrReport.REPORT_QR_1: "REPORT_QR_1",
    QrReport.REPORT_QR_2: "REPORT_QR_2",
}
REPORT_STATUS = {
    QrReports.WAITING_MSG: "等待上报（WAITING_MSG）",
    QrReports.WAITING_MSG_TIMEOUT: "等待超时（WAITING_MSG_TIMEOUT）",
    QrReports.GET_MSG_GOOD: "已收齐（GET_MSG_GOOD）",
    QrReports.GET_MSG_BAD: "上报异常（GET_MSG_BAD）",
}
PHASES = {
    DeviceState.IDLE: "空闲",
    DeviceState.PREPARING: "准备",
    DeviceState.PLANNING: "规划",
    DeviceState.NAVIGATING: "导航",
    DeviceState.VERIFYING: "到点验证",
    DeviceState.STOPPING: "停车中",
}


def format_time(stamp):
    if stamp.is_zero():
        return "未提供"
    return time.strftime("%Y-%m-%d %H:%M:%S %Z", time.localtime(stamp.to_sec()))


def choose_kind(kinds):
    for kind, name in kinds.items():
        print("  {}  {}".format(kind + 1, name))
    choice = input("类型（留空返回）> ").strip()
    if not choice:
        return None
    for kind in kinds:
        if choice in (str(kind + 1), kinds[kind]):
            return kind
    raise ValueError("请选择上面列出的二维码类型")


def read_content(prompt):
    content = input(prompt)
    if not content.strip():
        raise ValueError("二维码内容不能为空")
    return content


def read_coordinate(name, limit):
    try:
        value = float(input("{}（十进制度）> ".format(name)))
    except ValueError:
        raise ValueError("{}必须是数字".format(name)) from None
    if not -limit <= value <= limit:
        raise ValueError("{}范围为 -{} 到 {} 度".format(name, limit, limit))
    return value


def load_photo(path, stamp):
    data = Path(path).expanduser().read_bytes()
    if data.startswith(b"\xff\xd8\xff"):
        image_format = "jpeg"
    elif data.startswith(b"\x89PNG\r\n\x1a\n"):
        image_format = "png"
    else:
        raise ValueError("请选择 JPEG 或 PNG 照片")
    photo = CompressedImage(format=image_format, data=data)
    photo.header.stamp = stamp
    return photo


def print_state(vehicle, state):
    name = "无人机" if vehicle == "uav" else "无人车"
    if not state.link_online:
        print("{} · 链路离线".format(name))
        return
    print("{} · 链路在线".format(name))
    if not state.status_valid:
        print("  等待有效设备状态")
    elif vehicle == "uav":
        print("  设备连接 {}  飞行模式 {}  解锁 {}  引导 {}  手动输入 {}  系统状态 {}".format(
            state.connected, state.mode or "未提供", state.armed,
            state.guided, state.manual_input, state.system_status))
    else:
        stop = ("已停" if state.stopped else "未停") if state.stop_valid else "未知"
        fix = state.gnss_fix_type if state.gnss_valid else "未知"
        print("  设备连接 {}  导航 {}  急停 {}  Hold {}  停止 {}  手动接管 {}  GNSS fix_type {}".format(
            state.connected, PHASES.get(state.phase, state.phase), state.estop, state.hold,
            stop, state.manual_override, fix))
        if state.reason:
            print("  状态原因 {}".format(state.reason))
    if state.global_valid:
        altitude = ", {:.2f} m".format(state.altitude_m) if math.isfinite(state.altitude_m) else ""
        print("  全局位置 {:.7f}°, {:.7f}°{}  {}".format(
            state.latitude_deg, state.longitude_deg, altitude, format_time(state.global_stamp)))
    else:
        print("  当前没有有效全局位置")
    if state.local_valid:
        position = state.local_pose.pose.position
        print("  局部位置 {}  x {:.2f}, y {:.2f}, z {:.2f} m".format(
            state.local_pose.header.frame_id, position.x, position.y, position.z))
    if state.heading_valid:
        print("  ENU 航向 {:.1f}°  {}".format(math.degrees(state.heading_enu_rad),
                                            format_time(state.heading_stamp)))


class Operator:
    def __init__(self, role, timeout):
        self.role = role
        self.namespace = "/ag_{}".format(role)
        self.timeout = timeout

    def service(self, name, service_type, *args):
        address = "{}/{}".format(self.namespace, name)
        rospy.wait_for_service(address, timeout=self.timeout)
        return rospy.ServiceProxy(address, service_type)(*args)

    def read_states(self):
        for vehicle in ("uav", "ugv"):
            address = "{}/{}_state".format(self.namespace, vehicle)
            try:
                state = rospy.wait_for_message(address, DeviceState, timeout=self.timeout)
            except rospy.ROSException as error:
                print("读取 {} 失败（{}）".format(address, error))
            else:
                print_state(vehicle, state)

    def read_delivery(self):
        confirmation = rospy.wait_for_message(
            f"{self.namespace}/qr_delivery_confirmed", Bool, timeout=self.timeout)
        if confirmation.data:
            print("对端已确认缓存本端最新二维码")
        else:
            print("暂无对端接收确认")

    def read_reports(self):
        snapshot = self.service("get_qr_reports", GetQrReports).snapshot
        print("汇总 {}".format(REPORT_STATUS.get(snapshot.status, snapshot.status)))
        missing = [name for kind, name in REPORT_KINDS.items() if snapshot.missing_mask & (1 << kind)]
        if missing:
            print("缺失 {}".format("、".join(missing)))
        for report in snapshot.reports:
            print("{} · {} · {}".format(REPORT_KINDS.get(report.kind, report.kind),
                                         format_time(report.scanned_at), report.content))
            print("  经纬度 {:.7f}°, {:.7f}°".format(report.latitude_deg, report.longitude_deg))
            if report.local_position.header.frame_id:
                point = report.local_position.point
                print("  局部位置 {}  x {:.2f}, y {:.2f}, z {:.2f} m".format(
                    report.local_position.header.frame_id, point.x, point.y, point.z))
            if report.photo.data:
                print("  照片 {}（{} 字节）".format(report.photo.format, len(report.photo.data)))

    def read_infos(self):
        snapshot = self.service("get_qr_info", GetQrInfo).snapshot
        if not snapshot.infos:
            print("未收到地面端的二维码内容")
        for info in snapshot.infos:
            print("{} · {} · {}".format(INFO_KINDS.get(info.kind, info.kind),
                                         format_time(info.scanned_at), info.content))

    def send_info(self):
        kind = choose_kind(INFO_KINDS)
        if kind is not None:
            content = read_content("二维码内容> ")
            result = self.service("upload_qr_info", UploadQrInfo, kind, content)
            self.show_upload(result)

    def send_report(self, simulated=False):
        if simulated:
            kind = QrReport.TARGET_QR
            content = input("目标码内容（留空使用 SIM-TARGET-QR）> ")
            if not content.strip():
                content = "SIM-TARGET-QR"
        else:
            kind = choose_kind(REPORT_KINDS)
            if kind is None:
                return
            content = read_content("二维码内容> ")
        latitude = read_coordinate("纬度", 90)
        longitude = read_coordinate("经度", 180)
        photo_path = input("JPEG/PNG 照片路径（留空跳过）> ").strip()
        stamp = rospy.Time.now()
        report = QrReport(kind=kind, content=content, scanned_at=stamp,
                          latitude_deg=latitude, longitude_deg=longitude)
        if photo_path:
            report.photo = load_photo(photo_path, stamp)
        result = self.service("upload_qr_report", UploadQrReport, report)
        self.show_upload(result)

    @staticmethod
    def show_upload(result):
        print("{} {}".format("本端已接收" if result.accepted else "本端拒绝", result.message))
        if result.accepted:
            print("菜单 5 可查看对端接收确认")

    def run(self):
        if self.role == "ugv":
            menu = {
                "1": ("查看无人机扫码汇总", self.read_reports),
                "2": ("发送二维码内容到空端", self.send_info),
            }
        else:
            menu = {
                "1": ("读取地面端二维码内容", self.read_infos),
                "2": ("上报扫码结果到地面端", self.send_report),
                "3": ("模拟 TARGET_QR 扫码", lambda: self.send_report(simulated=True)),
            }
        menu["4"] = ("查看双方状态和位置", self.read_states)
        menu["5"] = ("查看二维码接收确认", self.read_delivery)
        title = "地面端" if self.role == "ugv" else "空端"
        while not rospy.is_shutdown():
            print("\n{}二维码工具".format(title))
            for key, (name, _) in menu.items():
                print("  {}  {}".format(key, name))
            print("  0  退出")
            choice = input("选择> ").strip()
            if choice == "0":
                return
            if choice not in menu:
                print("请选择菜单中的编号")
                continue
            try:
                menu[choice][1]()
            except (ValueError, OSError, rospy.ROSException, rospy.ServiceException) as error:
                print("操作失败（{}）".format(error))


def main(default_role):
    parser = argparse.ArgumentParser(
        description="通过当前端的 ROS 服务收发二维码、查看双方状态。",
        epilog="uav 模式可输入经纬度模拟 TARGET_QR，并可附上 JPEG 或 PNG 照片。")
    parser.add_argument("role", nargs="?", choices=("ugv", "uav"), default=default_role,
                        help="当前 ROS 端，默认 %(default)s")
    parser.add_argument("--timeout", type=float, default=3.0, metavar="秒",
                        help="等待 ROS 服务或状态消息的时长，默认 3 秒")
    args = parser.parse_args(rospy.myargv()[1:])
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout 必须为正数")
    try:
        rospy.init_node("ag_tool", anonymous=True, disable_signals=True)
        Operator(args.role, args.timeout).run()
    except (EOFError, KeyboardInterrupt):
        print()
    return 0
