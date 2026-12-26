"""Qt viewer. Picking and painting share one immutable sensor snapshot."""

from datetime import datetime

import cv2
import numpy as np
from PyQt5.QtCore import QPointF, QRect, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget
from scipy.spatial.transform import Rotation

from .model import CAMS, SIDES

NAMES = dict(head="场景", left_wrist="左腕", right_wrist="右腕", left="左臂", right="右臂")
ACCENT = dict(left="#56ded2", right="#ffbb67")
MUTED, GOOD, WARN = "#9cafc5", "#67e0b3", "#ffbb67"


def label(text="", size=14, color="#e7eef7", weight=400):
    w = QLabel(text)
    w.setTextFormat(Qt.PlainText)
    w.setStyleSheet(f"color:{color}; font-size:{size}px; font-weight:{weight}")
    return w


def panel():
    w = QFrame()
    w.setObjectName("panel")
    box = QVBoxLayout(w)
    box.setContentsMargins(12, 9, 12, 9)
    box.setSpacing(5)
    return w, box


def number(x):
    return "—" if x is None else f"{x:.1f}"


def xyz(p):
    return "    ".join(f"{x:+.1f}" for x in p)


def depth_rgb(depth):
    # Same metric scale for all cameras. Black is reserved for invalid pixels.
    mask = np.isfinite(depth) & (depth > 0)
    gray = np.clip((1.5 - np.where(mask, depth, 0)) * (255 / 1.4), 0, 255).astype("uint8")
    img = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)[:, :, ::-1].copy()
    img[~mask] = 0
    return img


class Tile(QWidget):
    def __init__(self, cam, kind, callback):
        super().__init__()
        self.cam, self.kind, self.callback = cam, kind, callback
        self.image = None
        self.cross = None
        self.setMinimumSize(100, 85)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setCursor(Qt.CrossCursor)

    def display(self, view, cross):
        self.view, self.cross = view, cross
        src = view.rgb if self.kind == "rgb" else view.depth
        self.image = None
        if src is not None:
            img = src if self.kind == "rgb" else depth_rgb(src)
            h, w = img.shape[:2]
            self.image = QImage(img.data, w, h, img.strides[0], QImage.Format_RGB888).copy()
        self.update()

    def target(self):
        size = self.image.size().scaled(self.size(), Qt.KeepAspectRatio)
        rect = QRect(0, 0, size.width(), size.height())
        rect.moveCenter(self.rect().center())
        return rect

    def pixel(self, pos):
        if not self.image:
            return None
        r = self.target()
        if r.contains(pos):
            return (
                (2 * (pos.x() - r.x()) + 1) * self.image.width() // (2 * r.width()),
                (2 * (pos.y() - r.y()) + 1) * self.image.height() // (2 * r.height()),
            )

    def mousePressEvent(self, event):
        uv = self.pixel(event.pos())
        if event.button() == Qt.LeftButton and uv is not None:
            self.callback(self.cam, uv)

    def paintEvent(self, event):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#0a111b"))
        tag = "RGB" if self.kind == "rgb" else "DEPTH"
        if self.image is None:
            p.setPen(QColor(MUTED))
            p.drawText(self.rect(), Qt.AlignCenter, "等待彩色图" if self.kind == "rgb" else "等待对齐深度")
            return
        r = self.target()
        p.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        p.drawImage(r, self.image)
        p.setClipRect(r)

        def screen(uv):
            return QPointF(
                r.x() + (uv[0] + 0.5) * r.width() / self.image.width(),
                r.y() + (uv[1] + 0.5) * r.height() / self.image.height(),
            )

        def mark(t, name, color, length):
            v = self.view

            def project(point):
                uv = v.lens.pixel(point, v.transform)
                return screen(uv) if uv is not None else None

            start = project(t[:3, 3])
            if start is None:
                return
            for axis, shade in zip(t[:3, :3].T, ("#ff5252", "#40ec86", "#468fff")):
                end = project(t[:3, 3] + axis * length)
                if end is not None:
                    for width, ink in ((4, "#273246"), (2.3, shade)):
                        p.setPen(QPen(QColor(ink), width))
                        p.drawLine(start, end)
            p.setPen(QPen(QColor("#111a28"), 1.6))
            p.setBrush(QColor(color))
            p.drawEllipse(start, 4, 4)
            rect = QRect(int(start.x()) + 6, int(start.y()) + 5, 56 if name != "W" else 22, 19)
            p.fillRect(rect, QColor("#dd0c1622"))
            p.setPen(QColor(color))
            p.drawText(rect, Qt.AlignCenter, name)

        v = self.view
        if self.kind == "rgb" and v.lens is not None and v.transform is not None:
            mark(np.eye(4), "W", "#ffffff", 0.064)
            for side, t in v.tcps.items():
                mark(t, side[0].upper() + " TCP", ACCENT[side], 0.041)
        if self.cross is not None:
            q = screen(self.cross)
            p.setBrush(Qt.NoBrush)
            for width, ink in ((4, "#111a28"), (2, "#ffffff")):
                p.setPen(QPen(QColor(ink), width))
                p.drawEllipse(q, 7, 7)
                p.drawLine(q - QPointF(11, 0), q + QPointF(11, 0))
                p.drawLine(q - QPointF(0, 11), q + QPointF(0, 11))
        tag_rect = QRect(r.x() + 7, r.y() + 7, 53, 21)
        p.fillRect(tag_rect, QColor("#d10c1522"))
        p.setPen(Qt.white)
        p.drawText(tag_rect, Qt.AlignCenter, tag)


class Window(QWidget):
    def __init__(self, source, cfg, demo, folder):
        super().__init__()
        self.source, self.cfg, self.folder = source, cfg, folder
        self.demo = demo
        self.selected = {}
        self.points = {}
        self.tiles, self.stats, self.notes, self.arms = {}, {}, {}, {}
        self.setWindowTitle("PiPER  ·  双臂只读观测" + ("  |  离线演示" if demo else "  |  ROS 2"))
        self.setStyleSheet("""
            QWidget {background:#0c131e; color:#e7eef7; font:13px "Noto Sans CJK SC"}
            QFrame#panel {background:#151f2d; border:1px solid #263449; border-radius:9px}
            QLabel {background:transparent; border:none}
            QPushButton {background:#233247; border:1px solid #37485e; border-radius:6px;
                         padding:7px 15px; font-weight:500}
            QPushButton:hover {background:#324965}
            QPushButton:checked {background:#86511a}
            QToolTip {background:#263449; color:white}
        """)
        self.resize(1420, 920)
        root = QVBoxLayout(self)
        root.setContentsMargins(17, 12, 17, 13)
        root.setSpacing(10)
        top = QHBoxLayout()
        top.addWidget(label("PiPER", 23, "#67dfd1", 700))
        top.addWidget(label("  双臂只读观测  ", 19, weight=600))
        top.addWidget(label("●  离线演示 · 合成数据" if demo else "●  ROS 2 · 仅订阅", 14, WARN if demo else GOOD))
        top.addStretch()
        self.health = label()
        top.addWidget(self.health)
        top.addSpacing(12)
        self.pause = QPushButton("冻结画面   Space")
        self.pause.setCheckable(True)
        self.pause.setMinimumWidth(162)
        self.pause.setShortcut(Qt.Key_Space)
        self.pause.toggled.connect(self.freeze)
        top.addWidget(self.pause)
        save = QPushButton("保存截图   S")
        save.setShortcut(Qt.Key_S)
        save.clicked.connect(self.save)
        top.addWidget(save)
        root.addLayout(top)

        columns = QHBoxLayout()
        columns.setSpacing(10)
        for cam in CAMS:
            frame, box = panel()
            row = QHBoxLayout()
            row.addWidget(label(NAMES[cam], 17, weight=600))
            row.addWidget(label("  " + cam, 13, MUTED))
            row.addStretch()
            self.stats[cam] = label("", 12, MUTED)
            row.addWidget(self.stats[cam])
            box.addLayout(row)
            for kind in ("rgb", "depth"):
                tile = self.tiles[cam, kind] = Tile(cam, kind, self.pick)
                box.addWidget(tile, 1)
            note = self.notes[cam] = label("", 12)
            note.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
            box.addWidget(note)
            columns.addWidget(frame, 1)
        root.addLayout(columns, 1)
        arms = QHBoxLayout()
        for side in SIDES:
            frame, box = panel()
            row = QHBoxLayout()
            row.addWidget(label(NAMES[side] + "   " + side.upper(), 16, ACCENT[side], 600))
            width, age = label("", 15, weight=600), label("", 12, MUTED)
            row.addStretch()
            row.addWidget(age)
            row.addSpacing(13)
            row.addWidget(width)
            box.addLayout(row)
            pose, tcp, q = label(), label(), label("", 12, MUTED)
            for item in (pose, tcp, q):
                item.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
                box.addWidget(item)
            self.arms[side] = width, age, pose, tcp, q
            arms.addWidget(frame, 1)
        root.addLayout(arms)
        frame, box = panel()
        line = QHBoxLayout()
        line.addWidget(label("测量点   ", 15, "#67dfd1", 600))
        self.result = label("点击彩色图或深度图，读取该帧的世界坐标", 15)
        self.result.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        line.addWidget(self.result, 1)
        self.comparison = label("", 14, "#67dfd1")
        line.addWidget(self.comparison)
        self.saved = label("", 12, MUTED)
        line.addWidget(self.saved)
        box.addLayout(line)
        root.addWidget(frame)
        legend = QHBoxLayout()
        for text, color in (
            ("W  世界原点    ", MUTED),
            ("━ X", "#ff6363"),
            ("━ Y", "#45df8a"),
            ("━ Z", "#649bff"),
            ("    L TCP  左工具", ACCENT["left"]),
            ("    R TCP  右工具", ACCENT["right"]),
        ):
            legend.addWidget(label(text, 12, color))
        legend.addStretch()
        legend.addWidget(label("深度色标   近  0.1 m", 12, MUTED))
        bar = QLabel()
        bar.setFixedSize(104, 8)
        bar.setStyleSheet(
            "background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #7a0403,"
            "stop:.2 #f66c19,stop:.4 #e1db38,stop:.6 #47f783,stop:.8 #3e9bfe,stop:1 #30123b)"
        )
        legend.addWidget(bar)
        legend.addWidget(label("1.5 m  远   ·   黑色为无效深度", 12, MUTED))
        root.addLayout(legend)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(66)
        self.refresh()

    def freeze(self, paused):
        self.pause.setText("已冻结 · 继续   Space" if paused else "冻结画面   Space")
        self.pause.setShortcut(Qt.Key_Space)
        if not paused:
            self.selected.clear()
            self.points.clear()
            self.comparison.clear()
            self.result.setText("点击彩色图或深度图，读取该帧的世界坐标")
            self.result.setToolTip("")
            self.refresh()

    def refresh(self):
        if self.pause.isChecked():
            return
        self.snap = self.source()
        s = self.snap
        status = "数据齐全" if s.ready else "检查数据或标定"
        if s.skew_ms is not None and s.skew_ms > self.cfg["cameras_ms"]:
            status = "三机不同步"
        self.health.setText(status + "    三机 Δ " + number(s.skew_ms) + " ms")
        self.health.setStyleSheet("color:" + (GOOD if s.ready else WARN))
        for cam, v in s.views.items():
            for kind in ("rgb", "depth"):
                self.tiles[cam, kind].display(v, self.selected.get(cam))
            age = (s.now - v.stamp) * 1000 if v.stamp else None
            self.stats[cam].setText(f"{v.fps:.0f} fps   帧龄 {number(age)} ms")
            info = (
                f"RGB-D Δ {number(v.depth_ms)}    左 Δ {number(v.pose_ms.get('left'))}"
                f"    右 Δ {number(v.pose_ms.get('right'))} ms"
            )
            note = self.notes[cam]
            detail = "  ·  ".join(v.issues)
            note.setText(detail or info)
            note.setToolTip(info + "\n" + detail + "\n" + self.cfg[cam]["prefix"])
            note.setStyleSheet("font-size:12px;color:" + (WARN if detail else MUTED))
        for side, a in s.arms.items():
            width, age, pose, tcp, joints = self.arms[side]
            width.setText("夹爪开度  " + (number(a.width * 1000) + " mm" if a.width is not None else "—"))
            age.setText(f"位姿 / 关节帧龄  {number(a.pose_age_ms)} / {number(a.joint_age_ms)} ms")
            if a.issues:
                age.setText("  ·  ".join(a.issues[:2]))
            age.setStyleSheet("font-size:12px;color:" + (WARN if a.issues else MUTED))
            if a.pose is not None:
                rotation = Rotation.from_matrix(a.pose[:3, :3])
                rpy = rotation.as_euler("xyz", degrees=True)
                pose.setText(f"基座系末端  mm    {xyz(a.pose[:3, 3] * 1000)}       RPY °    {xyz(rpy)}")
            else:
                pose.setText("基座系末端    —    " + "  ·  ".join(a.issues))
            source = self.cfg.get("calibration", {}).get("tcp_source", {}).get(side)
            suffix = "（模型估算）" if source == "urdf_pad_midpoint" else ""
            coords = xyz(a.tcp[:3, 3] * 1000) if a.tcp is not None else "—"
            tcp.setText(f"世界系 TCP{suffix}  mm    {coords}")
            joints.setText("J1 – J6  °     " + (xyz(np.degrees(a.joints)) if a.joints is not None else "—"))
            for item in self.arms[side]:
                item.setToolTip(item.text() + "\n" + "  ·  ".join(a.issues))

    def pick(self, cam, uv):
        v = self.snap.views[cam]
        self.pause.setChecked(True)
        self.selected[cam] = uv
        for kind in ("rgb", "depth"):
            self.tiles[cam, kind].display(v, uv)
        text = f"{NAMES[cam]}    像素 {uv}     "
        if v.depth is not None:
            z = v.depth[uv[1], uv[0]]
            if np.isfinite(z) and z > 0:
                text += f"深度 {z * 1000:.1f} mm     "
        try:
            p = v.pick(*uv)
            self.points[cam] = p
            text += f"世界 XYZ  mm    {xyz(p * 1000)}"
            table = self.cfg["table_z_m"]
            if table is not None:
                text += f"      距桌面 {(p[2] - table) * 1000:+.1f} mm"
        except ValueError as exc:
            self.points.pop(cam, None)
            text += str(exc)
        self.comparison.clear()
        if len(self.points) >= 2:
            values = np.stack(list(self.points.values()))
            gap = np.linalg.norm(values[:, None] - values[None, :], axis=2).max()
            stamps = [self.snap.views[k].depth_stamp for k in self.points]
            if (max(stamps) - min(stamps)) * 1000 <= self.cfg["cameras_ms"]:
                self.comparison.setText(f"{len(values)} 视角最大点距  {gap * 1000:.1f} mm")
            else:
                self.comparison.setText("时间差过大，暂停比较")
        self.result.setText(text)
        self.result.setToolTip(text + f"\nRGB  {v.stamp:.6f}   Depth  {v.depth_stamp}")

    def save(self):
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            prefix = "demo" if self.demo else "ros"
            path = self.folder / f"{prefix}_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
            if not self.grab().save(str(path)):
                raise OSError("无法写入截图")
            self.saved.setText("已保存 " + path.name)
            self.saved.setToolTip(str(path))
        except OSError as exc:
            self.saved.setText("保存失败")
            self.saved.setToolTip(str(exc))
