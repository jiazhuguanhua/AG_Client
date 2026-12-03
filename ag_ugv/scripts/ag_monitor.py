#!/usr/bin/env python3
"""地面端只读监控。"""

import io
import math
import threading
import time
import tkinter as tk

import rospy
from PIL import Image, ImageTk

from ag_uav.msg import DeviceState, QrReport, QrReports


BACKGROUND = "#edf2f6"
PANEL = "#ffffff"
TEXT = "#172d42"
MUTED = "#4c6172"
BLUE = "#175ca4"
GREEN = "#217354"
AMBER = "#895c16"
RED = "#a83436"
FONT = "Noto Sans CJK SC"
STALE_SECONDS = 3

ROLES = ("uav", "ugv")
VEHICLES = {"uav": ("无人机", BLUE), "ugv": ("无人车", GREEN)}
QR_CARDS = (
    (QrReport.REPORT_QR_1, "REPORT_QR_1", "#16734c", "#105638"),
    (QrReport.REPORT_QR_2, "REPORT_QR_2", "#16734c", "#105638"),
    (QrReport.TARGET_QR, "TARGET_QR", "#1b60ad", "#144986"),
)
QR_STATUS = {
    QrReports.WAITING_MSG: ("等待上报", MUTED),
    QrReports.WAITING_MSG_TIMEOUT: ("等待超时", RED),
    QrReports.GET_MSG_GOOD: ("已收齐", GREEN),
    QrReports.GET_MSG_BAD: ("上报异常", RED),
}
PHASES = {
    DeviceState.IDLE: "空闲",
    DeviceState.PREPARING: "准备",
    DeviceState.PLANNING: "规划",
    DeviceState.NAVIGATING: "导航",
    DeviceState.VERIFYING: "到点验证",
    DeviceState.STOPPING: "停车中",
}
FIX_TYPES = {0: "未知", 1: "单点", 2: "浮点", 3: "固定"}


def label(parent, value="", size=11, color=TEXT, background=PANEL, bold=False):
    return tk.Label(parent, text=value, fg=color, bg=background, anchor="w",
                    justify="left", font=(FONT, size, "bold" if bold else "normal"))


def format_time(stamp):
    if stamp.is_zero():
        return "未提供"
    return time.strftime("%m-%d %H:%M:%S", time.localtime(stamp.to_sec()))


def coordinate_valid(latitude, longitude):
    return -90 <= latitude <= 90 and -180 <= longitude <= 180


def east_north_m(origin, target):
    """Project by surface distance and bearing from the common map origin."""
    latitude, longitude = map(math.radians, origin)
    target_latitude, target_longitude = map(math.radians, target)
    delta_longitude = target_longitude - longitude
    east = math.cos(target_latitude) * math.sin(delta_longitude)
    north = (math.cos(latitude) * math.sin(target_latitude)
             - math.sin(latitude) * math.cos(target_latitude) * math.cos(delta_longitude))
    dot = (math.sin(latitude) * math.sin(target_latitude)
           + math.cos(latitude) * math.cos(target_latitude) * math.cos(delta_longitude))
    distance = 6371008.8 * math.atan2(math.hypot(east, north), dot)
    bearing = math.atan2(east, north)
    return distance * math.sin(bearing), distance * math.cos(bearing)


def grid_step(units):
    magnitude = 10 ** math.floor(math.log10(units))
    return next(factor * magnitude for factor in (1, 2, 5, 10)
                if factor * magnitude >= units)


class ReportCard:
    def __init__(self, parent, name, background, image_background):
        frame = tk.Frame(parent, bg=background)
        frame.pack(fill="both", expand=True, pady=(0, 10))

        preview_frame = tk.Frame(frame, bg=image_background, width=184, height=124)
        preview_frame.pack(side="left", fill="y", padx=(10, 12), pady=10)
        preview_frame.pack_propagate(False)
        self.preview = label(preview_frame, "未上传照片", size=13, color=PANEL,
                             background=image_background)
        self.preview.configure(anchor="center")
        self.preview.pack(fill="both", expand=True)
        self.image = None
        self.report = None

        details = tk.Frame(frame, bg=background)
        details.pack(side="left", fill="both", expand=True, pady=7, padx=(0, 10))
        label(details, name, size=17, color=PANEL, background=background, bold=True).pack(fill="x")
        self.metadata = label(details, "未收到", size=12, color=PANEL, background=background)
        self.metadata.pack(fill="x")
        self.content = tk.Text(details, height=2, width=15, wrap="char", bg=background,
                               fg=PANEL, font=(FONT, 14), borderwidth=0,
                               highlightthickness=0, padx=0, pady=0, state="disabled")
        self.content.pack(fill="x", pady=(4, 0))

    def update(self, report):
        if self.report == report:
            return
        self.report = report
        self.image = None
        hint = "未上传照片"
        metadata = "未收到"
        content = ""
        if report is not None:
            content = report.content
            metadata = "扫码时间 {}".format(format_time(report.scanned_at))
            if coordinate_valid(report.latitude_deg, report.longitude_deg):
                metadata += "\n{:.7f}°, {:.7f}°".format(report.latitude_deg, report.longitude_deg)
            if report.local_position.header.frame_id:
                local = report.local_position.point
                metadata += "\n{}  {:.2f}, {:.2f}, {:.2f} m".format(
                    report.local_position.header.frame_id, local.x, local.y, local.z)
            if report.photo.data:
                try:
                    with Image.open(io.BytesIO(bytes(report.photo.data))) as picture:
                        picture.thumbnail((174, 118), Image.LANCZOS)
                        self.image = ImageTk.PhotoImage(picture)
                except (OSError, ValueError, Image.DecompressionBombError):
                    hint = "照片无法显示"
        self.preview.configure(image=self.image or "", text="" if self.image else hint)
        self.metadata.configure(text=metadata)
        self.content.configure(state="normal")
        self.content.delete("1.0", "end")
        self.content.insert("1.0", content)
        self.content.configure(state="disabled")


class PositionPlot:
    def __init__(self, parent):
        self.canvas = tk.Canvas(parent, bg="#f4f8fb", width=360, height=300,
                                highlightbackground="#dbe5ed", highlightthickness=1)
        self.canvas.pack(fill="both", expand=True, padx=14, pady=(0, 9))
        self.canvas.bind("<Configure>", self.draw)
        self.positions = {}
        self.offline = frozenset()

    def update(self, positions, offline):
        if self.positions == positions and self.offline == offline:
            return
        self.positions = positions.copy()
        self.offline = frozenset(offline)
        self.draw()

    def draw(self, _event=None):
        graph = self.canvas
        graph.delete("all")
        width, height = graph.winfo_width(), graph.winfo_height()
        if not self.positions:
            graph.create_text(width / 2, height / 2, text="等待有效全局位置",
                              fill=MUTED, font=(FONT, 11))
            return

        left, top, right, bottom = 48, 18, width - 44, height - 43
        if right <= left or bottom <= top:
            return
        origin = self.positions.get("ugv", next(iter(self.positions.values())))
        points = {role: east_north_m(origin, location)
                  for role, location in self.positions.items()}
        east, north = zip(*points.values())
        middle_east = (min(east) + max(east)) / 2
        middle_north = (min(north) + max(north)) / 2
        scale = min((right - left) / max(24, (max(east) - min(east)) * 1.4),
                    (bottom - top) / max(24, (max(north) - min(north)) * 1.4))
        center_x, center_y = (left + right) / 2, (top + bottom) / 2
        step = grid_step(44 / scale)

        east_min = middle_east + (left - center_x) / scale
        east_max = middle_east + (right - center_x) / scale
        north_min = middle_north + (center_y - bottom) / scale
        north_max = middle_north + (center_y - top) / scale
        for grid in range(math.ceil(east_min / step), math.floor(east_max / step) + 1):
            x = center_x + (grid * step - middle_east) * scale
            graph.create_line(x, top, x, bottom, fill="#dce7ef")
            graph.create_text(x, bottom + 10, text="{:g}".format(grid * step),
                              fill=MUTED, font=(FONT, 8))
        for grid in range(math.ceil(north_min / step), math.floor(north_max / step) + 1):
            y = center_y - (grid * step - middle_north) * scale
            graph.create_line(left, y, right, y, fill="#dce7ef")
            graph.create_text(left - 5, y, text="{:g}".format(grid * step),
                              anchor="e", fill=MUTED, font=(FONT, 8))

        graph.create_text(left, 5, text="北向 (m)", anchor="nw", fill=MUTED, font=(FONT, 9))
        graph.create_text(right, height - 5, text="东向 (m)", anchor="se", fill=MUTED, font=(FONT, 9))
        for role, (east_m, north_m) in points.items():
            x = center_x + (east_m - middle_east) * scale
            y = center_y - (north_m - middle_north) * scale
            name, color = VEHICLES[role]
            fill = "#f4f8fb" if role in self.offline else color
            if role == "uav":
                graph.create_polygon(x, y - 9, x - 8, y + 6, x + 8, y + 6,
                                     fill=fill, outline=color, width=2)
                graph.create_text(x + 11, y - 7, text=name, anchor="sw",
                                  fill=color, font=(FONT, 9, "bold"))
            else:
                graph.create_oval(x - 7, y - 7, x + 7, y + 7, fill=fill, outline=color, width=2)
                graph.create_text(x - 10, y + 7, text=name, anchor="ne",
                                  fill=color, font=(FONT, 9, "bold"))


class Monitor:
    def __init__(self, root):
        self.root = root
        self.received = {}
        self.lock = threading.Lock()
        self.positions = {}
        self.report_snapshot = None

        root.title("空地协同监控")
        width = min(1220, root.winfo_screenwidth() - 40)
        height = min(700, root.winfo_screenheight() - 70)
        root.geometry("{}x{}".format(width, height))
        root.minsize(900, 570)
        root.configure(bg=BACKGROUND)

        header = tk.Frame(root, bg="#183449", padx=20, pady=10)
        header.pack(fill="x")
        label(header, "空地协同监控", size=18, color=PANEL, background="#183449",
              bold=True).pack(side="left")

        body = tk.Frame(root, bg=BACKGROUND, padx=14, pady=12)
        body.pack(fill="both", expand=True)
        body.columnconfigure(0, weight=1, minsize=470)
        body.columnconfigure(1, weight=1, minsize=390)
        body.rowconfigure(0, weight=1)

        reports = tk.Frame(body, bg=BACKGROUND)
        reports.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        reports_header = tk.Frame(reports, bg=BACKGROUND)
        reports_header.pack(fill="x", pady=(0, 7))
        label(reports_header, "扫码上报", size=16, background=BACKGROUND, bold=True).pack(side="left")
        self.summary = label(reports_header, "等待扫码汇总", size=12, color=MUTED, background=BACKGROUND)
        self.summary.pack(side="right")
        self.cards = {kind: ReportCard(reports, name, background, image_background)
                      for kind, name, background, image_background in QR_CARDS}

        right = tk.Frame(body, bg=PANEL)
        right.grid(row=0, column=1, sticky="nsew", pady=(0, 10))
        label(right, "最新全局位置", size=14, bold=True).pack(fill="x", padx=14, pady=8)
        self.plot = PositionPlot(right)
        self.status = {}
        for role in ROLES:
            row = tk.Frame(right, bg=PANEL)
            row.pack(fill="x", padx=14, pady=(0, 8))
            name, color = VEHICLES[role]
            name_label = label(row, name, color=color, bold=True)
            name_label.pack(side="left", anchor="n", padx=(0, 10))
            self.status[role] = label(row, "等待状态", color=MUTED, size=10)
            self.status[role].pack(side="left", fill="x", expand=True, anchor="n")
            row.bind("<Configure>", lambda event, status=self.status[role], title=name_label:
                     status.configure(wraplength=max(1, event.width - title.winfo_reqwidth() - 12)))

        self.subscriptions = [rospy.Subscriber("/ag_ugv/{}_state".format(role), DeviceState,
                                               self.receive, callback_args=role, queue_size=1)
                              for role in ROLES]
        self.subscriptions.append(rospy.Subscriber("/ag_ugv/qr_reports", QrReports,
                                                   self.receive, callback_args="qr", queue_size=1))
        self.refresh()

    def receive(self, message, channel):
        with self.lock:
            self.received[channel] = message, time.monotonic()

    def refresh(self):
        if rospy.is_shutdown():
            self.root.destroy()
            return
        with self.lock:
            received = self.received.copy()
        now = time.monotonic()
        inactive_positions = set()
        for role in ROLES:
            state, received_at = received.get(role, (None, 0))
            live = state is not None and state.link_online and now - received_at < STALE_SECONDS
            current = (live and state.global_valid
                       and coordinate_valid(state.latitude_deg, state.longitude_deg))
            if current:
                self.positions[role] = (state.latitude_deg, state.longitude_deg,
                                        state.altitude_m, state.global_stamp)
            else:
                inactive_positions.add(role)
            self.update_status(role, state, received_at, now, current)
        self.plot.update({role: position[:2] for role, position in self.positions.items()},
                         inactive_positions)

        snapshot, _ = received.get("qr", (None, 0))
        if snapshot is not self.report_snapshot:
            self.report_snapshot = snapshot
            status, color = QR_STATUS.get(snapshot.status, ("未知状态", MUTED))
            missing = [name for kind, name, _, _ in QR_CARDS if snapshot.missing_mask & (1 << kind)]
            if missing:
                status += "  ·  缺 {} 项".format(len(missing))
            self.summary.configure(text=status, fg=color)
            by_kind = {report.kind: report for report in snapshot.reports}
            for kind, card in self.cards.items():
                card.update(by_kind.get(kind))
        self.root.after(200, self.refresh)

    def update_status(self, role, state, received_at, now, current_position):
        color = GREEN
        if state is None:
            status, color = "等待状态", MUTED
        elif now - received_at >= STALE_SECONDS:
            status, color = "状态过期", RED
        elif not state.link_online:
            status, color = "链路离线", RED
        elif not state.status_valid:
            status, color = "链路在线 · 等待设备状态", AMBER
        elif role == "uav":
            connection = "在线" if state.connected else "设备未连接"
            status = "{} · {} · {} · MAV 状态 {}".format(
                connection, state.mode or "模式未知", "已解锁" if state.armed else "未解锁",
                state.system_status)
            if not state.connected:
                color = RED
        else:
            connection = "在线" if state.connected else "底盘未连接"
            status = "{} · {}".format(connection, PHASES.get(state.phase, "阶段 {}".format(state.phase)))
            flags = [name for name, value in (("急停", state.estop), ("Hold", state.hold),
                     ("已停", state.stop_valid and state.stopped),
                     ("手动接管", state.manual_override)) if value]
            if state.gnss_valid:
                flags.append("GNSS {}".format(FIX_TYPES.get(state.gnss_fix_type, state.gnss_fix_type)))
            if flags:
                status += " · " + " · ".join(flags)
            if state.reason:
                status += " · " + state.reason
            if state.estop or not state.connected:
                color = RED
            elif state.hold:
                color = AMBER

        position = self.positions.get(role)
        if position is not None:
            latitude, longitude, altitude, stamp = position
            height = "  {:.1f} m".format(altitude) if math.isfinite(altitude) else ""
            status += "\n{} {:.7f}°, {:.7f}°{}  {}".format(
                "定位" if current_position else "上次定位", latitude, longitude, height, format_time(stamp))
        self.status[role].configure(text=status, fg=color)


def main():
    rospy.init_node("ag_monitor", anonymous=True)
    try:
        root = tk.Tk()
    except tk.TclError as error:
        rospy.logerr("无法打开监控窗口 %s", error)
        return 1
    Monitor(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
