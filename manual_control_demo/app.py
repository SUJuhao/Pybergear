from __future__ import annotations

import argparse
import math
import sys
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import (
    QColor,
    QFont,
    QKeySequence,
    QPainter,
    QPainterPath,
    QPen,
    QShortcut,
)
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QMainWindow,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from manual_control_demo.models import (
    AxisRuntime,
    ControlState,
    DemoControlModel,
    create_default_model,
)


CYAN = QColor("#39c7f4")
CYAN_MUTED = QColor("#176b86")
GREEN = QColor("#42d392")
YELLOW = QColor("#e5bd50")
TEXT = QColor("#d8e6ef")
MUTED = QColor("#7890a0")
PANEL = QColor("#0b1723")
VIEWPORT = QColor("#07111b")
GRID = QColor("#142938")


AXIS_UI = {
    "slewing": {
        "short": "SLEW",
        "direction": "← COUNTER-CLOCKWISE  |  CLOCKWISE →",
        "keys": (("Q", "FAST ←", -2), ("W", "SLOW ←", -1), ("E", "STOP", 0), ("R", "SLOW →", 1), ("T", "FAST →", 2)),
        "track_left": "−180°",
        "track_right": "+180°",
    },
    "trolleying": {
        "short": "TROLLEY",
        "direction": "← INWARD  |  OUTWARD →",
        "keys": (("A", "FAST IN", -2), ("S", "SLOW IN", -1), ("D", "STOP", 0), ("F", "SLOW OUT", 1), ("G", "FAST OUT", 2)),
        "track_left": "ROOT",
        "track_right": "JIB TIP",
    },
    "hoisting": {
        "short": "HOIST",
        "direction": "← LOWERING  |  HOISTING →",
        "keys": (("Z", "FAST DOWN", -2), ("X", "SLOW DOWN", -1), ("C", "STOP", 0), ("V", "SLOW UP", 1), ("B", "FAST UP", 2)),
        "track_left": "LOWER",
        "track_right": "UPPER",
    },
}


class TagLabel(QLabel):
    def __init__(self, text: str, tone: str = "cyan") -> None:
        super().__init__(text)
        self.setProperty("class", "tag")
        self.setProperty("tone", tone)


class AxisControlPanel(QFrame):
    def __init__(self, axis_name: str, axis: AxisRuntime, on_gear) -> None:
        super().__init__()
        self.axis_name = axis_name
        self.axis = axis
        self.on_gear = on_gear
        self.setProperty("class", "panel")
        self._gear_buttons: dict[int, QPushButton] = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 10, 12, 11)
        layout.setSpacing(8)

        title_row = QHBoxLayout()
        title = QLabel(
            f"MOTOR ID {axis.config.motor_id} — {axis.config.dof_name.upper()}"
        )
        title.setProperty("class", "sectionTitle")
        title_row.addWidget(title)
        title_row.addStretch()
        title_row.addWidget(TagLabel("MANUAL BC"))
        layout.addLayout(title_row)

        direction = QLabel(AXIS_UI[axis_name]["direction"])
        direction.setProperty("class", "direction")
        layout.addWidget(direction)

        gear_row = QHBoxLayout()
        gear_row.setSpacing(5)
        for key, label, gear in AXIS_UI[axis_name]["keys"]:
            button = QPushButton(f"{key}\n{label}")
            button.setProperty("class", "gearButton")
            button.setProperty("activeGear", False)
            button.setToolTip(
                f"Set {axis.config.dof_name} gear to {gear:+d} (demo only)"
            )
            button.clicked.connect(
                lambda checked=False, selected_gear=gear: self.on_gear(
                    self.axis_name, selected_gear
                )
            )
            gear_row.addWidget(button, 1)
            self._gear_buttons[gear] = button
        layout.addLayout(gear_row)

        speed_row = QGridLayout()
        speed_row.setHorizontalSpacing(8)
        slow_label = QLabel("DEFAULT SLOW SPEED")
        slow_label.setProperty("class", "metricLabel")
        speed_row.addWidget(slow_label, 0, 0)

        self.speed_input = QDoubleSpinBox()
        self.speed_input.setRange(
            axis.config.minimum_default_speed,
            axis.config.maximum_default_speed,
        )
        self.speed_input.setDecimals(3)
        self.speed_input.setSingleStep(0.01)
        self.speed_input.setValue(axis.config.default_speed)
        self.speed_input.setSuffix(f" {axis.config.unit}")
        self.speed_input.setKeyboardTracking(False)
        self.speed_input.setAccessibleName(
            f"{axis.config.dof_name} default slow speed"
        )
        speed_row.addWidget(self.speed_input, 1, 0)

        fast_title = QLabel("DERIVED FAST SPEED")
        fast_title.setProperty("class", "metricLabel")
        speed_row.addWidget(fast_title, 0, 1)
        self.fast_speed = QLabel()
        self.fast_speed.setProperty("class", "derivedValue")
        speed_row.addWidget(self.fast_speed, 1, 1)
        speed_row.setColumnStretch(0, 1)
        speed_row.setColumnStretch(1, 1)
        layout.addLayout(speed_row)

        self.speed_input.valueChanged.connect(self._update_fast_speed)
        self._update_fast_speed(self.speed_input.value())

    def _update_fast_speed(self, value: float) -> None:
        self.fast_speed.setText(
            f"{value * self.axis.config.fast_ratio:.3f} {self.axis.config.unit}"
        )

    def set_editable(self, editable: bool) -> None:
        self.speed_input.setEnabled(editable)

    def proposed_speed(self) -> float:
        return float(self.speed_input.value())

    def update_gear(self, gear: int, enabled: bool) -> None:
        for value, button in self._gear_buttons.items():
            active = value == gear and enabled
            if button.property("activeGear") != active:
                button.setProperty("activeGear", active)
                button.style().unpolish(button)
                button.style().polish(button)


class PositionTrack(QWidget):
    def __init__(self, left_label: str, right_label: str) -> None:
        super().__init__()
        self.left_label = left_label
        self.right_label = right_label
        self.normalized = 0.5
        self.setMinimumHeight(42)

    def set_normalized(self, value: float) -> None:
        self.normalized = min(1.0, max(0.0, value))
        self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setFont(QFont("Consolas", 8))
        painter.setPen(MUTED)
        painter.drawText(0, 12, self.left_label)
        right_width = painter.fontMetrics().horizontalAdvance(self.right_label)
        painter.drawText(self.width() - right_width, 12, self.right_label)

        x0, x1, y = 8, self.width() - 8, 29
        painter.setPen(QPen(CYAN_MUTED, 1))
        painter.drawLine(x0, y, x1, y)
        for step in range(11):
            x = x0 + (x1 - x0) * step / 10
            length = 5 if step in (0, 5, 10) else 3
            painter.drawLine(QPointF(x, y - length), QPointF(x, y + length))

        marker_x = x0 + (x1 - x0) * self.normalized
        painter.setBrush(PANEL)
        painter.setPen(QPen(CYAN, 2))
        painter.drawEllipse(QPointF(marker_x, y), 5, 5)


class AxisStateCard(QFrame):
    def __init__(self, axis_name: str, axis: AxisRuntime) -> None:
        super().__init__()
        self.axis_name = axis_name
        self.axis = axis
        self.setProperty("class", "panel")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(6)

        row = QHBoxLayout()
        title = QLabel(
            f"ID {axis.config.motor_id} / {AXIS_UI[axis_name]['short']}"
        )
        title.setProperty("class", "sectionTitle")
        row.addWidget(title)
        row.addStretch()
        row.addWidget(TagLabel("SIMULATED RESPONSE", "neutral"))
        layout.addLayout(row)

        self.track = PositionTrack(
            AXIS_UI[axis_name]["track_left"],
            AXIS_UI[axis_name]["track_right"],
        )
        layout.addWidget(self.track)

        metrics = QGridLayout()
        metrics.setHorizontalSpacing(10)
        metrics.setVerticalSpacing(4)
        self.position_value = self._metric(metrics, 0, "POSITION")
        self.gear_value = self._metric(metrics, 1, "GEAR")
        self.reference_value = self._metric(metrics, 2, "REFERENCE")
        self.measured_value = self._metric(metrics, 3, "MEASURED")
        layout.addLayout(metrics)

    @staticmethod
    def _metric(layout: QGridLayout, row: int, label: str) -> QLabel:
        name = QLabel(label)
        name.setProperty("class", "metricLabel")
        value = QLabel("—")
        value.setProperty("class", "metricValue")
        layout.addWidget(name, row, 0)
        layout.addWidget(value, row, 1, alignment=Qt.AlignmentFlag.AlignRight)
        return value

    def update_values(self) -> None:
        self.track.set_normalized(self.axis.normalized_position)
        if self.axis_name == "slewing":
            position = f"{math.degrees(self.axis.position):+.1f}°"
        else:
            position = f"{self.axis.position:.3f} m"
        self.position_value.setText(position)
        self.gear_value.setText(f"{self.axis.gear:+d}")
        self.reference_value.setText(
            f"{self.axis.reference_speed:+.3f} {self.axis.config.unit}"
        )
        self.measured_value.setText(
            f"{self.axis.measured_speed:+.3f} {self.axis.config.unit}"
        )


class CraneViewport(QWidget):
    def __init__(self, model: DemoControlModel) -> None:
        super().__init__()
        self.model = model
        self.focus_axis = "all"
        self.scalar_field = "POSITION"
        self.setMinimumSize(560, 400)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_focus_axis(self, axis_name: str) -> None:
        self.focus_axis = axis_name
        self.update()

    def set_scalar_field(self, field: str) -> None:
        self.scalar_field = field
        self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), VIEWPORT)
        self._draw_grid(painter)

        width, height = self.width(), self.height()
        tower_x = width * 0.35
        top_y = height * 0.24
        ground_y = height * 0.84
        jib_start = width * 0.17
        jib_end = width * 0.89

        structure_pen = QPen(QColor("#6f8797"), 2)
        painter.setPen(structure_pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawLine(QPointF(tower_x, top_y), QPointF(tower_x, ground_y))
        painter.drawLine(QPointF(jib_start, top_y), QPointF(jib_end, top_y))
        painter.drawLine(QPointF(tower_x, top_y), QPointF(jib_start, top_y + 52))
        painter.drawLine(QPointF(tower_x, top_y), QPointF(jib_end, top_y + 55))
        painter.drawLine(QPointF(tower_x - 25, ground_y), QPointF(tower_x + 25, ground_y))
        for step in range(7):
            y = top_y + (ground_y - top_y) * step / 6
            painter.drawLine(QPointF(tower_x - 12, y), QPointF(tower_x + 12, y))

        trolley = self.model.axes["trolleying"]
        trolley_x = tower_x + (jib_end - tower_x) * trolley.normalized_position
        hoist = self.model.axes["hoisting"]
        hook_y = ground_y - (ground_y - top_y - 34) * hoist.normalized_position

        trolley_active = self.focus_axis in ("all", "trolleying")
        hoist_active = self.focus_axis in ("all", "hoisting")
        painter.setPen(QPen(CYAN if trolley_active else MUTED, 2))
        painter.setBrush(VIEWPORT)
        painter.drawRect(QRectF(trolley_x - 9, top_y - 6, 18, 12))
        painter.setPen(QPen(CYAN if hoist_active else MUTED, 1.5))
        painter.drawLine(QPointF(trolley_x, top_y + 7), QPointF(trolley_x, hook_y))
        painter.drawEllipse(QPointF(trolley_x, hook_y), 6, 6)

        slewing = self.model.axes["slewing"]
        inset_center = QPointF(width * 0.13, height * 0.72)
        radius = min(width, height) * 0.085
        painter.setPen(QPen(CYAN_MUTED, 1))
        painter.drawEllipse(inset_center, radius, radius)
        angle = slewing.position
        endpoint = QPointF(
            inset_center.x() + radius * 0.82 * math.cos(angle),
            inset_center.y() - radius * 0.82 * math.sin(angle),
        )
        painter.setPen(
            QPen(CYAN if self.focus_axis in ("all", "slewing") else MUTED, 2)
        )
        painter.drawLine(inset_center, endpoint)
        painter.drawEllipse(endpoint, 4, 4)

        painter.setFont(QFont("Consolas", 8))
        painter.setPen(MUTED)
        painter.drawText(14, 22, "KINEMATIC VIEW / DEMO GEOMETRY")
        painter.drawText(14, 39, f"DISPLAY FIELD: {self.scalar_field}")
        painter.drawText(
            QRectF(14, height - 35, width - 28, 24),
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
            "PROVENANCE: SIMULATED RESPONSE · NON-PHYSICAL · NO MODEL INFERENCE",
        )

        self._draw_marker_label(painter, trolley_x + 12, top_y - 12, "MOTOR 2 / TROLLEY")
        self._draw_marker_label(painter, trolley_x + 12, hook_y + 4, "MOTOR 3 / HOIST")
        self._draw_marker_label(
            painter, inset_center.x() - radius, inset_center.y() + radius + 14, "MOTOR 1 / SLEW"
        )

    def _draw_grid(self, painter: QPainter) -> None:
        painter.setPen(QPen(GRID, 1))
        for x in range(0, self.width(), 32):
            painter.drawLine(x, 0, x, self.height())
        for y in range(0, self.height(), 32):
            painter.drawLine(0, y, self.width(), y)

    @staticmethod
    def _draw_marker_label(painter: QPainter, x: float, y: float, text: str) -> None:
        painter.setFont(QFont("Consolas", 7))
        painter.setPen(TEXT)
        painter.drawText(QPointF(x, y), text)


class SpeedHistory(QWidget):
    def __init__(self) -> None:
        super().__init__()
        self.series = {
            "slewing": deque(maxlen=180),
            "trolleying": deque(maxlen=180),
            "hoisting": deque(maxlen=180),
        }
        self.setMinimumHeight(190)

    def append(self, model: DemoControlModel) -> None:
        for name, axis in model.axes.items():
            maximum = axis.config.default_speed * axis.config.fast_ratio
            normalized = axis.measured_speed / maximum if maximum else 0.0
            self.series[name].append(max(-1.0, min(1.0, normalized)))
        self.update()

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), PANEL)
        left, top, right, bottom = 42, 30, self.width() - 14, self.height() - 26

        painter.setFont(QFont("Consolas", 8))
        painter.setPen(MUTED)
        painter.drawText(12, 17, "NORMALIZED MEASURED SPEED  v / v_fast")
        painter.drawText(8, top + 4, "+1")
        painter.drawText(16, (top + bottom) / 2 + 4, "0")
        painter.drawText(8, bottom + 4, "−1")
        painter.setPen(QPen(GRID, 1))
        for ratio in (0.0, 0.25, 0.5, 0.75, 1.0):
            y = top + (bottom - top) * ratio
            painter.drawLine(left, y, right, y)

        styles = {
            "slewing": Qt.PenStyle.SolidLine,
            "trolleying": Qt.PenStyle.DashLine,
            "hoisting": Qt.PenStyle.DotLine,
        }
        for name, values in self.series.items():
            if len(values) < 2:
                continue
            path = QPainterPath()
            for index, value in enumerate(values):
                x = left + (right - left) * index / max(1, len(values) - 1)
                y = (top + bottom) / 2 - value * (bottom - top) / 2
                if index == 0:
                    path.moveTo(x, y)
                else:
                    path.lineTo(x, y)
            painter.setPen(QPen(CYAN, 1.5, styles[name]))
            painter.drawPath(path)

        legend_x = max(left, right - 330)
        for index, name in enumerate(("slewing", "trolleying", "hoisting")):
            x = legend_x + index * 110
            painter.setPen(QPen(CYAN, 1.5, styles[name]))
            painter.drawLine(x, 16, x + 22, 16)
            painter.setPen(TEXT)
            painter.drawText(x + 28, 19, name.upper())


class ManualControlWindow(QMainWindow):
    UPDATE_INTERVAL_MS = 10

    def __init__(self, model: DemoControlModel | None = None) -> None:
        super().__init__()
        self.model = model or create_default_model()
        self.setWindowTitle("Tower Crane Manual Control — Simulation Only")
        self.resize(1540, 960)
        self.setMinimumSize(820, 700)
        self._last_tick = time.monotonic()
        self._render_counter = 0
        self._last_state = self.model.state
        self._wide_layout: bool | None = None
        self._shortcuts: list[QShortcut] = []

        self._build_ui()
        self._install_shortcuts()
        self._apply_state_availability()
        self._refresh_display()
        self._add_event(self.model.last_status)

        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.setInterval(self.UPDATE_INTERVAL_MS)
        self.timer.timeout.connect(self._tick)
        self.timer.start()

    def _build_ui(self) -> None:
        root = QWidget()
        root.setObjectName("root")
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(12, 10, 12, 12)
        outer.setSpacing(9)

        outer.addWidget(self._build_header())

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.body = QWidget()
        self.body.setObjectName("body")
        self.body_grid = QGridLayout(self.body)
        self.body_grid.setContentsMargins(0, 0, 0, 0)
        self.body_grid.setSpacing(9)
        scroll.setWidget(self.body)
        outer.addWidget(scroll, 1)

        self.controls_column = self._build_controls_column()
        self.viewport_panel = self._build_viewport_panel()
        self.states_column = self._build_states_column()
        self.history_panel = self._build_history_panel()
        self.events_panel = self._build_events_panel()

        self.status_line = QLabel(self.model.last_status)
        self.status_line.setProperty("class", "statusLine")
        outer.addWidget(self.status_line)

        self._reflow(force=True)

    def _build_header(self) -> QFrame:
        header = QFrame()
        header.setProperty("class", "header")
        self.header = header
        self.header_layout = QGridLayout(header)
        self.header_layout.setContentsMargins(14, 10, 12, 10)
        self.header_layout.setHorizontalSpacing(10)
        self.header_layout.setVerticalSpacing(7)

        self.header_title = QWidget()
        title_stack = QVBoxLayout(self.header_title)
        title_stack.setContentsMargins(0, 0, 0, 0)
        title_stack.setSpacing(2)
        self.page_title = QLabel("TOWER CRANE MANUAL CONTROL")
        self.page_title.setProperty("class", "pageTitle")
        subtitle = QLabel("RESEARCH INSTRUMENT / OPERATOR INPUT DEMONSTRATOR")
        subtitle.setProperty("class", "pageSubtitle")
        title_stack.addWidget(self.page_title)
        title_stack.addWidget(subtitle)

        self.header_status = QWidget()
        status_layout = QHBoxLayout(self.header_status)
        status_layout.setContentsMargins(0, 0, 0, 0)
        status_layout.setSpacing(8)
        self.hardware_chip = TagLabel("HARDWARE DISCONNECTED", "neutral")
        self.output_chip = TagLabel("OUTPUT BLOCKED", "neutral")
        self.state_chip = TagLabel("CONTROL DISARMED", "yellow")
        status_layout.addWidget(self.hardware_chip)
        status_layout.addWidget(self.output_chip)
        status_layout.addWidget(self.state_chip)

        update_rate = QLabel("100 Hz")
        update_rate.setProperty("class", "headerValue")
        status_layout.addWidget(update_rate)

        self.header_actions = QWidget()
        action_layout = QHBoxLayout(self.header_actions)
        action_layout.setContentsMargins(0, 0, 0, 0)
        action_layout.setSpacing(8)
        arm = QPushButton("ENTER  ARM")
        arm.setProperty("class", "primaryAction")
        arm.clicked.connect(self._arm)
        action_layout.addWidget(arm)
        stop = QPushButton("SPACE  SOFT STOP")
        stop.setProperty("class", "stopAction")
        stop.clicked.connect(self._soft_stop)
        action_layout.addWidget(stop)
        self._reflow_header(True)
        return header

    def _build_controls_column(self) -> QFrame:
        container = QFrame()
        container.setProperty("class", "stackPanel")
        layout = QVBoxLayout(container)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(7)

        section = QLabel("MANUAL BOUNDARY CONDITIONS")
        section.setProperty("class", "columnHeading")
        layout.addWidget(section)
        note = QLabel("VALUES ARE SESSION-LOCAL AND NEVER SENT TO HARDWARE")
        note.setProperty("class", "columnNote")
        note.setWordWrap(True)
        layout.addWidget(note)

        self.control_panels = {}
        for name, axis in self.model.axes.items():
            panel = AxisControlPanel(name, axis, self._set_gear)
            self.control_panels[name] = panel
            layout.addWidget(panel)

        self.apply_button = QPushButton("APPLY SPEED SETTINGS")
        self.apply_button.setProperty("class", "applyAction")
        self.apply_button.clicked.connect(self._apply_speed_settings)
        layout.addWidget(self.apply_button)
        layout.addStretch()
        return container

    def _build_viewport_panel(self) -> QFrame:
        panel = QFrame()
        panel.setProperty("class", "panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(9, 8, 9, 9)
        layout.setSpacing(6)

        toolbar = QHBoxLayout()
        title = QLabel("PRIMARY ENGINEERING VIEWPORT")
        title.setProperty("class", "sectionTitle")
        toolbar.addWidget(title)
        toolbar.addWidget(TagLabel("SIMULATED RESPONSE", "neutral"))
        toolbar.addStretch()

        group = QButtonGroup(self)
        group.setExclusive(True)
        for key, label in (
            ("all", "ALL"),
            ("slewing", "SLEW"),
            ("trolleying", "TROLLEY"),
            ("hoisting", "HOIST"),
        ):
            button = QPushButton(label)
            button.setCheckable(True)
            button.setProperty("class", "segment")
            if key == "all":
                button.setChecked(True)
            button.clicked.connect(
                lambda checked=False, axis_name=key: self.viewport.set_focus_axis(
                    axis_name
                )
            )
            group.addButton(button)
            toolbar.addWidget(button)

        self.scalar_selector = QComboBox()
        self.scalar_selector.addItems(
            ("POSITION", "REFERENCE SPEED", "MEASURED SPEED")
        )
        self.scalar_selector.setAccessibleName("Viewport display field")
        self.scalar_selector.currentTextChanged.connect(
            lambda value: self.viewport.set_scalar_field(value)
        )
        toolbar.addWidget(self.scalar_selector)
        fit_button = QPushButton("⌖")
        fit_button.setProperty("class", "iconButton")
        fit_button.setToolTip("Fit demo geometry in viewport")
        fit_button.clicked.connect(lambda: self.viewport.update())
        toolbar.addWidget(fit_button)
        layout.addLayout(toolbar)

        self.viewport = CraneViewport(self.model)
        layout.addWidget(self.viewport, 1)
        return panel

    def _build_states_column(self) -> QFrame:
        container = QFrame()
        container.setProperty("class", "stackPanel")
        layout = QVBoxLayout(container)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(7)

        section = QLabel("SPATIAL SAMPLES / SELECTED RESULTS")
        section.setProperty("class", "columnHeading")
        layout.addWidget(section)
        note = QLabel("NON-PHYSICAL VALUES DERIVED BY THE LOCAL DEMO MODEL")
        note.setProperty("class", "columnNote")
        note.setWordWrap(True)
        layout.addWidget(note)

        self.state_cards = {}
        for name, axis in self.model.axes.items():
            card = AxisStateCard(name, axis)
            self.state_cards[name] = card
            layout.addWidget(card)

        availability = QFrame()
        availability.setProperty("class", "panel")
        av_layout = QGridLayout(availability)
        av_layout.setContentsMargins(12, 10, 12, 10)
        av_layout.addWidget(QLabel("PHYSICAL E-STOP"), 0, 0)
        unavailable = QLabel("UNAVAILABLE IN DEMO")
        unavailable.setProperty("class", "unavailableValue")
        av_layout.addWidget(unavailable, 0, 1, alignment=Qt.AlignmentFlag.AlignRight)
        av_layout.addWidget(QLabel("FAULT CHANNEL"), 1, 0)
        fault = QLabel("NOT CONNECTED")
        fault.setProperty("class", "unavailableValue")
        av_layout.addWidget(fault, 1, 1, alignment=Qt.AlignmentFlag.AlignRight)
        layout.addWidget(availability)
        layout.addStretch()
        return container

    def _build_history_panel(self) -> QFrame:
        panel = QFrame()
        panel.setProperty("class", "panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(9, 8, 9, 9)
        row = QHBoxLayout()
        title = QLabel("SPEED HISTORY")
        title.setProperty("class", "sectionTitle")
        row.addWidget(title)
        row.addStretch()
        row.addWidget(TagLabel("SIMULATED RESPONSE", "neutral"))
        layout.addLayout(row)
        self.history = SpeedHistory()
        layout.addWidget(self.history)
        return panel

    def _build_events_panel(self) -> QFrame:
        panel = QFrame()
        panel.setProperty("class", "panel")
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(9, 8, 9, 9)
        row = QHBoxLayout()
        title = QLabel("OPERATOR EVENT RECORD")
        title.setProperty("class", "sectionTitle")
        row.addWidget(title)
        row.addStretch()
        row.addWidget(TagLabel("LOCAL UI EVENT", "neutral"))
        layout.addLayout(row)
        self.event_list = QListWidget()
        self.event_list.setAlternatingRowColors(True)
        self.event_list.setMinimumHeight(190)
        layout.addWidget(self.event_list)
        return panel

    def _install_shortcuts(self) -> None:
        for axis_name, metadata in AXIS_UI.items():
            for key, _, gear in metadata["keys"]:
                shortcut = QShortcut(QKeySequence(key), self)
                shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
                shortcut.activated.connect(
                    lambda selected_axis=axis_name, selected_gear=gear: self._set_gear(
                        selected_axis, selected_gear
                    )
                )
                self._shortcuts.append(shortcut)

        for key_sequence in ("Return", "Enter"):
            shortcut = QShortcut(QKeySequence(key_sequence), self)
            shortcut.setContext(Qt.ShortcutContext.ApplicationShortcut)
            shortcut.activated.connect(self._arm)
            self._shortcuts.append(shortcut)

        stop = QShortcut(QKeySequence("Space"), self)
        stop.setContext(Qt.ShortcutContext.ApplicationShortcut)
        stop.activated.connect(self._soft_stop)
        self._shortcuts.append(stop)

    def _set_gear(self, axis_name: str, gear: int) -> None:
        self.model.set_gear(axis_name, gear)
        self._add_event(self.model.last_status)
        self._refresh_display()

    def _arm(self) -> None:
        self.model.arm()
        self._add_event(self.model.last_status)
        self._apply_state_availability()
        self._refresh_display()

    def _soft_stop(self) -> None:
        self.model.request_soft_stop()
        self._add_event(self.model.last_status)
        self._apply_state_availability()
        self._refresh_display()

    def _apply_speed_settings(self) -> None:
        proposed = {
            name: panel.proposed_speed()
            for name, panel in self.control_panels.items()
        }
        try:
            self.model.apply_speed_settings(proposed)
        except (RuntimeError, ValueError) as exc:
            self.model.last_status = str(exc)
        self._add_event(self.model.last_status)
        self._refresh_display()

    def _tick(self) -> None:
        now = time.monotonic()
        dt = min(0.05, max(0.0, now - self._last_tick))
        self._last_tick = now
        self.model.update(dt)
        self._render_counter += 1

        if self.model.state is not self._last_state:
            self._last_state = self.model.state
            self._add_event(self.model.last_status)
            self._apply_state_availability()

        if self._render_counter % 5 == 0:
            self._refresh_display()
        if self._render_counter % 10 == 0:
            self.history.append(self.model)

    def _apply_state_availability(self) -> None:
        editable = self.model.state is ControlState.DISARMED
        for panel in self.control_panels.values():
            panel.set_editable(editable)
        self.apply_button.setEnabled(editable)

    def _refresh_display(self) -> None:
        state = self.model.state
        self.state_chip.setText(f"CONTROL {state.value}")
        tone = (
            "green"
            if state is ControlState.ARMED
            else "yellow"
            if state is ControlState.DISARMED
            else "orange"
        )
        self.state_chip.setProperty("tone", tone)
        self.state_chip.style().unpolish(self.state_chip)
        self.state_chip.style().polish(self.state_chip)
        self.status_line.setText(self.model.last_status)

        for name, axis in self.model.axes.items():
            self.control_panels[name].update_gear(
                axis.gear, state is ControlState.ARMED
            )
            self.state_cards[name].update_values()
        self.viewport.update()

    def _add_event(self, message: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.event_list.insertItem(0, f"{stamp}  {message}")
        while self.event_list.count() > 40:
            self.event_list.takeItem(self.event_list.count() - 1)

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if hasattr(self, "body_grid"):
            self._reflow()

    def _reflow(self, force: bool = False) -> None:
        wide = self.width() >= 1180
        if not force and wide == self._wide_layout:
            return
        self._wide_layout = wide
        self._reflow_header(wide)
        while self.body_grid.count():
            self.body_grid.takeAt(0)

        if wide:
            self.body_grid.addWidget(self.controls_column, 0, 0)
            self.body_grid.addWidget(self.viewport_panel, 0, 1)
            self.body_grid.addWidget(self.states_column, 0, 2)
            self.body_grid.addWidget(self.history_panel, 1, 0, 1, 2)
            self.body_grid.addWidget(self.events_panel, 1, 2)
            self.body_grid.setColumnStretch(0, 4)
            self.body_grid.setColumnStretch(1, 7)
            self.body_grid.setColumnStretch(2, 4)
        else:
            self.body_grid.addWidget(self.viewport_panel, 0, 0, 1, 2)
            self.body_grid.addWidget(self.controls_column, 1, 0)
            self.body_grid.addWidget(self.states_column, 1, 1)
            self.body_grid.addWidget(self.history_panel, 2, 0, 1, 2)
            self.body_grid.addWidget(self.events_panel, 3, 0, 1, 2)
            self.body_grid.setColumnStretch(0, 1)
            self.body_grid.setColumnStretch(1, 1)

    def _reflow_header(self, wide: bool) -> None:
        if not hasattr(self, "header_layout"):
            return
        while self.header_layout.count():
            self.header_layout.takeAt(0)
        if wide:
            self.page_title.setText("TOWER CRANE MANUAL CONTROL")
            self.header_layout.addWidget(self.header_title, 0, 0)
            self.header_layout.addWidget(self.header_status, 0, 1)
            self.header_layout.addWidget(self.header_actions, 0, 2)
            self.header_layout.setColumnStretch(0, 1)
            self.header_layout.setColumnStretch(1, 0)
            self.header_layout.setColumnStretch(2, 0)
        else:
            self.page_title.setText("TOWER CRANE\nMANUAL CONTROL")
            self.header_layout.addWidget(self.header_title, 0, 0, 1, 2)
            self.header_layout.addWidget(self.header_status, 1, 0, 1, 2)
            self.header_layout.addWidget(
                self.header_actions,
                2,
                0,
                1,
                2,
                alignment=Qt.AlignmentFlag.AlignRight,
            )
            self.header_layout.setColumnStretch(0, 1)
            self.header_layout.setColumnStretch(1, 1)


STYLE_SHEET = """
QWidget {
    color: #d8e6ef;
}
QWidget#root {
    background: #050c14;
    color: #d8e6ef;
    font-family: Consolas, "Segoe UI";
    font-size: 11px;
}
QWidget#body, QScrollArea, QScrollArea > QWidget > QWidget {
    background: #050c14;
}
QLabel { background: transparent; color: #d8e6ef; }
QFrame[class="header"], QFrame[class="panel"] {
    background: #0b1723;
    border: 1px solid #1b5870;
    border-radius: 6px;
}
QFrame[class="header"] {
    background: #08131f;
    border-color: #237795;
}
QFrame[class="stackPanel"] { background: transparent; border: none; }
QLabel[class="pageTitle"] {
    color: #e4f2f8;
    font-size: 18px;
    font-weight: 700;
    letter-spacing: 1px;
}
QLabel[class="pageSubtitle"], QLabel[class="columnNote"] {
    color: #6f8797;
    font-size: 9px;
    letter-spacing: 0.8px;
}
QLabel[class="sectionTitle"], QLabel[class="columnHeading"] {
    color: #bcd8e5;
    font-size: 10px;
    font-weight: 700;
    letter-spacing: 0.7px;
}
QLabel[class="columnHeading"] { color: #39c7f4; }
QLabel[class="direction"] { color: #7890a0; font-size: 9px; }
QLabel[class="metricLabel"] { color: #7890a0; font-size: 9px; }
QLabel[class="metricValue"], QLabel[class="derivedValue"], QLabel[class="headerValue"] {
    color: #d8e6ef;
    font-family: Consolas;
    font-weight: 700;
}
QLabel[class="derivedValue"] {
    background: #08131f;
    border: 1px solid #183c4d;
    border-radius: 3px;
    padding: 6px 8px;
}
QLabel[class="unavailableValue"] { color: #e5bd50; font-weight: 700; }
QLabel[class="statusLine"] {
    background: #07111b;
    border: 1px solid #173a4b;
    border-radius: 4px;
    color: #9eb5c2;
    padding: 7px 10px;
}
QLabel[class="tag"] {
    border: 1px solid #176b86;
    border-radius: 3px;
    color: #77d9f6;
    font-size: 8px;
    font-weight: 700;
    padding: 3px 6px;
}
QLabel[class="tag"][tone="neutral"] { border-color: #405563; color: #93a6b2; }
QLabel[class="tag"][tone="green"] { border-color: #24835b; color: #42d392; }
QLabel[class="tag"][tone="yellow"] { border-color: #7b672e; color: #e5bd50; }
QLabel[class="tag"][tone="orange"] { border-color: #985b2c; color: #f09b52; }
QPushButton {
    background: #0d1d2a;
    border: 1px solid #24495d;
    border-radius: 4px;
    color: #a9bfcb;
    min-height: 28px;
    padding: 4px 8px;
}
QPushButton:hover { border-color: #39c7f4; color: #e4f2f8; }
QPushButton:pressed { background: #102b3a; }
QPushButton:disabled { color: #455a66; border-color: #1b303c; background: #0a151e; }
QPushButton[class="gearButton"] { min-height: 42px; font-size: 9px; padding: 3px; }
QPushButton[class="gearButton"][activeGear="true"] {
    border: 1px solid #42d392;
    color: #42d392;
    background: #0c251f;
}
QPushButton[class="primaryAction"] { border-color: #237795; color: #8de3fa; }
QPushButton[class="stopAction"] { border-color: #8c6b2e; color: #e5bd50; }
QPushButton[class="applyAction"] { border-color: #237795; color: #8de3fa; font-weight: 700; }
QPushButton[class="applyAction"]:disabled { color: #455a66; border-color: #1b303c; background: #0a151e; }
QPushButton[class="segment"] { min-height: 22px; padding: 2px 8px; font-size: 9px; }
QPushButton[class="segment"]:checked { border-color: #39c7f4; color: #39c7f4; background: #0d2633; }
QPushButton[class="iconButton"] { min-width: 26px; max-width: 26px; min-height: 24px; padding: 0; }
QDoubleSpinBox, QComboBox {
    background: #07111b;
    border: 1px solid #275369;
    border-radius: 3px;
    color: #d8e6ef;
    padding: 5px 7px;
    selection-background-color: #176b86;
}
QDoubleSpinBox:disabled { color: #617684; border-color: #1a3442; background: #09131c; }
QComboBox { min-height: 20px; font-size: 9px; }
QComboBox QAbstractItemView { background: #0b1723; color: #d8e6ef; selection-background-color: #123b4e; }
QListWidget {
    background: #07111b;
    border: 1px solid #173a4b;
    border-radius: 3px;
    color: #93a9b5;
    font-family: Consolas;
    font-size: 9px;
    outline: none;
}
QListWidget::item { padding: 5px 7px; border-bottom: 1px solid #102632; }
QListWidget::item:alternate { background: #091620; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: #07111b; width: 9px; margin: 0; }
QScrollBar::handle:vertical { background: #23495c; min-height: 30px; border-radius: 3px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Launch the simulation-only tower crane manual control page."
    )
    parser.add_argument(
        "--screenshot",
        type=Path,
        help="Save a demo screenshot and exit (for visual verification).",
    )
    parser.add_argument("--width", type=int, default=1540)
    parser.add_argument("--height", type=int, default=960)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE_SHEET)
    window = ManualControlWindow()
    window.resize(max(820, args.width), max(700, args.height))
    window.show()

    if args.screenshot is not None:
        args.screenshot.parent.mkdir(parents=True, exist_ok=True)
        window._arm()
        window._set_gear("slewing", 1)
        window._set_gear("trolleying", 0)
        window._set_gear("hoisting", -1)

        def capture() -> None:
            window.grab().save(str(args.screenshot))
            app.quit()

        QTimer.singleShot(750, capture)

    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
