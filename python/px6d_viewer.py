#!/usr/bin/env python3
"""PX6D live view: six-axis plots + 3D force / torque direction.

    python px6d_viewer.py                 auto-detect USB2CAN
    python px6d_viewer.py --port /dev/cu.usbmodemXXXX --rate 500
    python px6d_viewer.py --demo          use simulated data when no hardware is attached
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from PySide6 import QtCore, QtGui, QtWidgets

from px6d import AXES, FORCE_RANGE_N, PX6D, TORQUE_RANGE_NM, add_arguments

PAGE, SURFACE, GRID = "#0b0b0b", "#191919", "#383838"
INK, INK2 = "#efefef", "#9c9c9c"
AXIS_COLORS = ("#eb6263", "#199e70", "#338ced")      # X, Y, Z
FORCE_COLOR, MOMENT_COLOR = "#efefef", "#d28e05"
GOOD, WARNING, CRITICAL = "#0aac23", "#fbb315", "#dc3c3d"

ARROW_MM = 80.0          # full arrow length in the 3D view
SENSOR_R, SENSOR_H = 37.5, 24.0
UNITS = ("N", "N", "N", "N·m", "N·m", "N·m")


def rgba(color: str, alpha: float = 1.0) -> tuple:
    c = QtGui.QColor(color)
    return (c.redF(), c.greenF(), c.blueF(), alpha)


def nice_ceil(x: float, floor: float) -> float:
    """A round tick value not smaller than x, and not smaller than floor."""
    x = max(x, floor)
    base = 10.0 ** math.floor(math.log10(x))
    for k in (1, 1.5, 2, 3, 5, 7.5, 10):
        if k * base >= x * (1 - 1e-9):
            return k * base
    return 10 * base


class Arrow:
    """A 3D arrow starting at the origin."""

    HEAD = 13.0

    def __init__(self, view: gl.GLViewWidget, color: str, radius: float) -> None:
        def mesh(r0: float, r1: float) -> gl.GLMeshItem:
            item = gl.GLMeshItem(meshdata=gl.MeshData.cylinder(1, 24, radius=[r0, r1], length=1.0),
                                 smooth=True, color=rgba(color), shader="shaded", glOptions="opaque")
            view.addItem(item)
            return item
        self.shaft, self.head = mesh(radius, radius), mesh(radius * 2.8, 0.0)
        self.set(np.zeros(3))

    def set(self, vec: np.ndarray) -> None:
        length = float(np.linalg.norm(vec))
        visible = length > 0.5
        self.shaft.setVisible(visible)
        self.head.setVisible(visible)
        if not visible:
            return
        z = vec / length
        helper = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x = np.cross(helper, z)
        x /= np.linalg.norm(x)
        rot = np.eye(4)
        rot[:3, 0], rot[:3, 1], rot[:3, 2] = x, np.cross(z, x), z
        head = min(self.HEAD, 0.5 * length)
        k = head / self.HEAD          # very short arrows are scaled down proportionally
        for item, start, size in ((self.shaft, 0.0, length - head), (self.head, length - head, head)):
            m = rot @ np.diag([k, k, size, 1.0])
            m[:3, 3] = z * start
            item.setTransform(pg.Transform3D(*m.flatten()))


class Scene3D(gl.GLViewWidget):
    """Axes follow the manual's dimension drawing: seen from the loaded face, X+ is up, Y+ is left, the cable exit is at Y-, and Z+ points outward by the right-hand rule."""

    def __init__(self) -> None:
        super().__init__()
        self.setBackgroundColor(SURFACE)
        self.setMinimumSize(420, 380)
        self.reset_view()

        self._labels: list[tuple[QtWidgets.QLabel, np.ndarray]] = []
        line = lambda pts, color, width=1.0, **kw: self._add(gl.GLLinePlotItem(
            pos=np.array(pts, float), color=color, width=width, antialias=True, **kw))

        for r in (0.5, 1.0):        # full-scale and half-scale reference circles
            a = np.linspace(0, 2 * np.pi, 97)
            line(np.c_[np.cos(a), np.sin(a), 0 * a] * r * ARROW_MM, rgba(INK2, 0.45))
        for i, name in enumerate("XYZ"):
            end = np.eye(3)[i] * (ARROW_MM + 12)
            line([-end if i < 2 else [0, 0, 0], end], rgba(AXIS_COLORS[i], 0.9), 2.0)
            self._labels.append((self._label(AXIS_COLORS[i], f"{name}+"), end * 1.08))

        self.trail = line([[0, 0, 0]] * 2, rgba(FORCE_COLOR, 0.5), 1.5)
        self.drop = line([[0, 0, 0]] * 2, rgba(INK2, 0.9), 1.5)
        self.force = Arrow(self, FORCE_COLOR, 2.4)
        self.moment = Arrow(self, MOMENT_COLOR, 1.7)
        self.force_text, self.moment_text = self._label(FORCE_COLOR), self._label(MOMENT_COLOR)

        # Sensor outline: translucent and drawn last, so arrows pointing to Z- stay visible
        body = gl.MeshData.cylinder(1, 64, radius=[SENSOR_R, SENSOR_R], length=SENSOR_H)
        self._body(body, (0, 0, -SENSOR_H), 0.16)
        a = np.linspace(0, 2 * np.pi, 65)[:-1]
        verts = np.r_[[[0, 0, 0]], np.c_[np.cos(a), np.sin(a), 0 * a] * SENSOR_R]
        faces = np.array([[0, i + 1, (i + 1) % 64 + 1] for i in range(64)])
        self._body(gl.MeshData(vertexes=verts, faces=faces), (0, 0, -0.2), 0.16)
        plug = gl.MeshData.cylinder(1, 20, radius=[4.0, 4.0], length=14.0)
        self._body(plug, (0, -SENSOR_R + 1, -SENSOR_H / 2), 0.5, rotate=(90, 1, 0, 0))

    def _add(self, item):
        self.addItem(item)
        return item

    def _body(self, mesh, shift, alpha, rotate=None) -> None:
        item = gl.GLMeshItem(meshdata=mesh, smooth=True, color=rgba("#b8bcc2", alpha), glOptions="translucent")
        if rotate:
            item.rotate(*rotate)
        item.translate(*shift)
        item.setDepthValue(10)
        self._add(item)

    def _label(self, color: str, text: str = "") -> QtWidgets.QLabel:
        # GLTextItem does not render on macOS, so text uses a plain QLabel overlaid on the 3D view
        label = QtWidgets.QLabel(text, self)
        label.setStyleSheet(f"background: transparent; color: {color}; font-size: 14px; font-weight: 600;")
        label.setAttribute(QtCore.Qt.WidgetAttribute.WA_TransparentForMouseEvents)
        label.adjustSize()
        return label

    def _place(self, label: QtWidgets.QLabel, point: np.ndarray) -> None:
        ndc = self.trail.mvpMatrix().map(QtGui.QVector3D(*map(float, point)))
        x, y = (ndc.x() + 1) / 2 * self.width(), (1 - ndc.y()) / 2 * self.height()
        label.move(round(x - label.width() / 2), round(y - label.height() / 2))

    def place_axis_labels(self) -> None:
        for label, point in self._labels:
            self._place(label, point)

    def reset_view(self) -> None:
        self.setCameraPosition(pos=pg.Vector(0, 0, 8), distance=285, elevation=24, azimuth=35)

    def update_wrench(self, w: np.ndarray, f_scale: float, m_scale: float, trail: np.ndarray) -> None:
        f, m = w[:3] / f_scale * ARROW_MM, w[3:] / m_scale * ARROW_MM
        self.force.set(f)
        self.moment.set(m)
        self.drop.setData(pos=np.array([[0, 0, 0], [f[0], f[1], 0], f]))
        if len(trail) >= 2:
            colors = np.tile(np.array(rgba(FORCE_COLOR)), (len(trail), 1))
            colors[:, 3] = np.linspace(0.0, 0.55, len(trail))
            self.trail.setData(pos=trail / f_scale * ARROW_MM, color=colors)
        for label, vec, text in ((self.force_text, f, f"F {np.linalg.norm(w[:3]):.2f} N"),
                                 (self.moment_text, m, f"M {np.linalg.norm(w[3:]):.3f} N·m")):
            n = float(np.linalg.norm(vec))
            label.setVisible(n > 4)
            if n > 4:
                label.setText(text)
                label.adjustSize()
                self._place(label, vec * (1 + 11 / n))


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, sensor: PX6D, window: float, demo: bool) -> None:
        super().__init__()
        self.sensor, self.window_s, self.demo = sensor, window, demo
        self.t = np.empty(0)
        self.w = np.empty((0, 6))            # raw values, software zero not subtracted
        self.offset = np.zeros(6)
        self.paused_at: float | None = None
        self.cursor: float | None = None
        self.tares_seen = 0

        self.setWindowTitle("PX6D six-axis force/torque" + (" (simulated data)" if demo else ""))
        self.resize(1360, 820)
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        outer.setContentsMargins(12, 10, 12, 12)
        outer.setSpacing(8)
        outer.addLayout(self._toolbar())

        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        split.setChildrenCollapsible(False)
        split.addWidget(self._plots())
        split.addWidget(self._scene_panel())
        split.setSizes([760, 580])
        outer.addWidget(split, 1)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(33)

    # -- UI

    def _toolbar(self) -> QtWidgets.QHBoxLayout:
        row = QtWidgets.QHBoxLayout()
        self.status = QtWidgets.QLabel()
        self.status.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        row.addWidget(self.status, 1)

        def button(text: str, tip: str, slot) -> QtWidgets.QPushButton:
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            row.addWidget(b)
            return b
        button("Zero", "Use the current reading as zero; affects this program's display only", self.soft_tare)
        button("Clear zero", "Show the raw sensor readings again", lambda: self.offset.fill(0))
        self.hw_button = button("Sensor tare", "Send the tare (zero) command 0x10 to the sensor; remove the load first",
                                self.sensor.hardware_tare)
        self.pause_button = button("Pause", "Freeze the display so history can be inspected with the mouse (Space key)", self.toggle_pause)
        self.pause_button.setShortcut("Space")
        button("Reset view", "Restore the default 3D view", lambda: self.scene.reset_view())
        return row

    def _plots(self) -> pg.GraphicsLayoutWidget:
        grid = self.grid = pg.GraphicsLayoutWidget()
        grid.setBackground(SURFACE)
        grid.ci.layout.setHorizontalSpacing(14)
        self.plots, self.curves, self.cursors = [], [], []
        for i, name in enumerate(AXES):
            row, col = i % 3, i // 3
            p = grid.addPlot(row=row, col=col)
            p.hideButtons()
            p.setMenuEnabled(False)
            p.setMouseEnabled(False, False)
            p.showGrid(x=False, y=True, alpha=0.18)
            p.setXRange(-self.window_s, 0, padding=0)
            for side in ("left", "bottom"):
                ax = p.getAxis(side)
                ax.setPen(GRID)
                ax.setTextPen(INK2)
            p.getAxis("left").setWidth(48)
            if row == 2:
                p.setLabel("bottom", "Time (s)", color=INK2)
            else:
                p.getAxis("bottom").setStyle(showValues=False)
            p.addItem(pg.InfiniteLine(0, angle=0, pen=pg.mkPen(INK2, width=1)))
            curve = p.plot(pen=pg.mkPen(AXIS_COLORS[row], width=2))
            curve.setDownsampling(auto=True, method="peak")
            curve.setClipToView(True)
            cursor = pg.InfiniteLine(0, angle=90, pen=pg.mkPen(INK2, width=1))
            cursor.setVisible(False)
            p.addItem(cursor)
            self.plots.append(p)
            self.curves.append(curve)
            self.cursors.append(cursor)
        grid.scene().sigMouseMoved.connect(self._mouse_moved)
        grid.viewport().installEventFilter(self)
        return grid

    def _scene_panel(self) -> QtWidgets.QWidget:
        panel = QtWidgets.QWidget()
        panel.setObjectName("panel")
        box = QtWidgets.QVBoxLayout(panel)
        box.setContentsMargins(12, 10, 12, 8)
        self.readout = QtWidgets.QLabel()
        self.readout.setTextFormat(QtCore.Qt.TextFormat.RichText)
        self.scene = Scene3D()
        self.legend = QtWidgets.QLabel()
        self.legend.setWordWrap(True)
        box.addWidget(self.readout)
        box.addWidget(self.scene, 1)
        box.addWidget(self.legend)
        return panel

    # -- interaction

    def soft_tare(self) -> None:
        if len(self.t):
            self.offset = self.w[self.t > self.t[-1] - 0.3].mean(axis=0)

    def toggle_pause(self) -> None:
        self.paused_at = None if self.paused_at is not None else time.perf_counter()
        self.pause_button.setText("Pause" if self.paused_at is None else "Resume")

    def _mouse_moved(self, pos) -> None:
        self.cursor = None
        for p in self.plots:
            if p.sceneBoundingRect().contains(pos):
                x = p.vb.mapSceneToView(pos).x()
                if -self.window_s <= x <= 0:
                    self.cursor = x

    def eventFilter(self, obj, event) -> bool:
        if event.type() == QtCore.QEvent.Type.Leave:
            self.cursor = None
        return super().eventFilter(obj, event)

    def closeEvent(self, event) -> None:
        self.timer.stop()
        self.sensor.close()      # sends "stop streaming"
        super().closeEvent(event)

    # -- refresh

    def refresh(self) -> None:
        self._update_status()
        self.scene.place_axis_labels()
        new = self.sensor.drain()
        if self.sensor.tare_count != self.tares_seen:
            self.tares_seen = self.sensor.tare_count
            self.offset = np.zeros(6)        # sensor has been zeroed, software zero is void
        if self.paused_at is None and new:
            self.t = np.append(self.t, [s.t for s in new])
            self.w = np.vstack((self.w, [s.wrench for s in new]))
            keep = self.t > self.t[-1] - self.window_s - 0.5
            self.t, self.w = self.t[keep], self.w[keep]
        if not len(self.t):
            self._readouts(None, None)
            return

        now = self.paused_at or time.perf_counter()
        x, y = self.t - now, self.w - self.offset
        shown = x >= -self.window_s
        for col, floor in ((0, 1.0), (1, 0.05)):      # each column shares a y-axis so the three directions are directly comparable
            block = y[shown][:, col * 3:col * 3 + 3]
            peak = nice_ceil(1.05 * np.nanmax(np.abs(block)), floor) if len(block) else floor
            for i in range(col * 3, col * 3 + 3):
                self.plots[i].setYRange(-peak, peak, padding=0.02)
                self.curves[i].setData(x, y[:, i])

        at = None
        if self.cursor is not None:
            k = int(np.argmin(np.abs(x - self.cursor)))
            if abs(x[k] - self.cursor) < 0.1:
                at = k
        for c in self.cursors:
            c.setVisible(at is not None)
            if at is not None:
                c.setValue(x[at])
        k = len(x) - 1 if at is None else at
        self._readouts(y[k], x[k] if at is not None else None)

        recent = y[(x > x[k] - 3.0) & (x <= x[k])]
        f_scale = nice_ceil(np.linalg.norm(recent[:, :3], axis=1).max(), 1.0)
        m_scale = nice_ceil(np.linalg.norm(recent[:, 3:], axis=1).max(), 0.05)
        trail = y[(x > x[k] - 1.5) & (x <= x[k]), :3]
        self.scene.update_wrench(y[k], f_scale, m_scale, trail[::max(1, len(trail) // 150)])
        self.legend.setText(
            f"<span style='color:{FORCE_COLOR}'>━▶</span> force F, outer ring = {f_scale:g} N&nbsp;&nbsp;&nbsp;&nbsp;"
            f"<span style='color:{MOMENT_COLOR}'>━▶</span> torque M (axis by right-hand rule), outer ring = {m_scale:g} N·m<br>"
            "Thin lines: force trail and its projection on the XY plane. Drag to rotate, scroll to zoom")

    def _readouts(self, w, at) -> None:
        for i, p in enumerate(self.plots):
            value = "—" if w is None else f"{w[i]:+.{2 if i < 3 else 3}f}"
            p.setTitle(f"<span style='color:{AXIS_COLORS[i % 3]}'>●</span> "
                       f"<span style='color:{INK2}'>{AXES[i]}</span> "
                       f"<span style='color:{INK}; font-size:15pt; font-family:Menlo,Consolas,monospace'>{value}</span> "
                       f"<span style='color:{INK2}'>{UNITS[i]}</span>", justify="left")
        if w is None:
            self.readout.setText(f"<span style='color:{INK2}'>Waiting for data...</span>")
            return
        f, m = np.linalg.norm(w[:3]), np.linalg.norm(w[3:])
        direction = "Force too small, direction meaningless"
        if f > 0.2:
            az = math.degrees(math.atan2(w[1], w[0]))
            el = math.degrees(math.asin(max(-1.0, min(1.0, w[2] / f))))
            direction = f"azimuth {az:+.0f}° (X+→Y+)  elevation {el:+.0f}° (→Z+)"
        when = "" if at is None else f"  cursor {at:.2f} s"
        self.readout.setText(
            f"<span style='font-size:20pt; color:{INK}'>|F| {f:.2f} N</span>&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;"
            f"<span style='font-size:20pt; color:{INK}'>|M| {m:.3f} N·m</span><br>"
            f"<span style='color:{INK2}'>{direction}{when}</span>")

    def _update_status(self) -> None:
        s = self.sensor
        color, text = (GOOD, "● " + s.status) if s.streaming else (WARNING, "▲ " + s.status)
        if s.streaming:
            recent = self.t[self.t > time.perf_counter() - 1.0] if self.paused_at is None else []
            if len(recent):
                text += f"  {len(recent)} Hz"
            if s.version:
                text += f"  firmware {s.version}"
            if s.dropped:
                text += f"  dropped {s.dropped} groups"
            if len(self.w):              # overload is judged on raw values, unaffected by zeroing
                limits = np.array([FORCE_RANGE_N] * 3 + [TORQUE_RANGE_NM] * 3)
                over = [n for n, bad in zip(AXES, np.abs(self.w[-1]) > limits) if bad]
                if over:
                    color, text = CRITICAL, f"⚠ Over range: {', '.join(over)}  " + text
        demo = "[Simulated data] " if self.demo else ""
        self.status.setText(f"{demo}<span style='color:{color}'>{text[:1]}</span>{text[1:]}")
        self.status.setToolTip(s.status)
        self.hw_button.setEnabled(s.streaming)


STYLE = f"""
QMainWindow, QWidget {{ background: {PAGE}; color: {INK}; font-size: 13px; }}
#panel, #panel QLabel {{ background: {SURFACE}; }}
QPushButton {{ background: {SURFACE}; border: 1px solid {GRID}; border-radius: 6px; padding: 5px 12px; }}
QPushButton:hover {{ border-color: {INK2}; }}
QPushButton:disabled {{ color: #666666; }}
QSplitter::handle {{ background: {PAGE}; width: 8px; }}
"""


def main() -> None:
    ap = argparse.ArgumentParser(description="PX6D live plots and 3D force direction")
    add_arguments(ap)
    ap.add_argument("--window", type=float, default=10.0, help="plot time window in seconds (default 10)")
    ap.add_argument("--demo", action="store_true", help="use simulated data")
    args = ap.parse_args()

    opener = None
    if args.demo:
        from px6d_sim import FakeAdapter
        opener = lambda: FakeAdapter(args.id)
    try:
        sensor = PX6D(args.port, args.rate, args.id, args.baud, opener=opener, auto_can=args.auto_can)
    except ValueError as exc:
        ap.error(str(exc))

    # In polling mode the reader thread needs the GIL often, otherwise GUI drawing drags the sample rate down to about 200 Hz
    sys.setswitchinterval(0.0005)
    pg.setConfigOptions(antialias=True)
    app = QtWidgets.QApplication(sys.argv[:1])
    app.setStyleSheet(STYLE)
    viewer = Viewer(sensor.start(), args.window, args.demo)
    viewer.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
