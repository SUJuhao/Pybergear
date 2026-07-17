from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QKeySequence, QPainter, QPen, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from manual_control_demo.models import ControlState, DemoControlModel, create_default_model


CYAN = QColor("#39c7f4")
CYAN_MUTED = QColor("#176b86")
MUTED = QColor("#7890a0")
PANEL = QColor("#0b1723")


AXIS_UI = {
    "slewing": {
        "direction": "← COUNTER-CLOCKWISE  |  CLOCKWISE →",
        "keys": (
            ("Q", "FAST ←", -2),
            ("W", "SLOW ←", -1),
            ("E", "STOP", 0),
            ("R", "SLOW →", 1),
            ("T", "FAST →", 2),
        ),
        "track_left": "−180°",
        "track_right": "+180°",
    },
    "trolleying": {
        "direction": "← INWARD  |  OUTWARD →",
        "keys": (
            ("A", "FAST IN", -2),
            ("S", "SLOW IN", -1),
            ("D", "STOP", 0),
            ("F", "SLOW OUT", 1),
            ("G", "FAST OUT", 2),
        ),
        "track_left": "ROOT",
        "track_right": "JIB TIP",
    },
    "hoisting": {
        "direction": "← LOWERING  |  HOISTING →",
        "keys": (
            ("Z", "FAST DOWN", -2),
            ("X", "SLOW DOWN", -1),
            ("C", "STOP", 0),
            ("V", "SLOW UP", 1),
            ("B", "FAST UP", 2),
        ),
        "track_left": "LOWER",
        "track_right": "UPPER",
    },
}


class TagLabel(QLabel):
    def __init__(self, text: str, tone: str = "cyan") -> None:
        super().__init__(text)
        self.setProperty("class", "tag")
        self.setProperty("tone", tone)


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
            tick = 5 if step in (0, 5, 10) else 3
            painter.drawLine(QPointF(x, y - tick), QPointF(x, y + tick))

        marker_x = x0 + (x1 - x0) * self.normalized
        painter.setBrush(PANEL)
        painter.setPen(QPen(CYAN, 2))
        painter.drawEllipse(QPointF(marker_x, y), 5, 5)


class AxisChannelPanel(QFrame):
    def __init__(self, axis_name: str, axis, on_gear) -> None:
        super().__init__()
        self.axis_name = axis_name
        self.axis = axis
        self.on_gear = on_gear
        self._gear_buttons: dict[int, QPushButton] = {}
        self.setProperty("class", "panel")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(14, 11, 14, 12)
        layout.setSpacing(8)

        title_row = QHBoxLayout()
        title = QLabel(
            f"MOTOR ID {axis.config.motor_id} — {axis.config.dof_name.upper()}"
        )
        title.setProperty("class", "sectionTitle")
        title_row.addWidget(title)
        title_row.addStretch()
        title_row.addWidget(TagLabel("MANUAL BC"))
        title_row.addWidget(TagLabel("SIMULATED RESPONSE", "neutral"))
        layout.addLayout(title_row)

        direction = QLabel(f"DIRECTION CONVENTION: {AXIS_UI[axis_name]['direction']}")
        direction.setProperty("class", "direction")
        layout.addWidget(direction)

        gear_row = QHBoxLayout()
        gear_row.setSpacing(7)
        for key, label, gear in AXIS_UI[axis_name]["keys"]:
            button = QPushButton(f"{key}\n{label}")
            button.setProperty("class", "gearButton")
            button.setProperty("activeGear", False)
            button.clicked.connect(
                lambda checked=False, selected=gear: self.on_gear(
                    self.axis_name, selected
                )
            )
            self._gear_buttons[gear] = button
            gear_row.addWidget(button, 1)
        layout.addLayout(gear_row)

        values = QGridLayout()
        values.setHorizontalSpacing(12)
        values.setVerticalSpacing(5)

        self._add_label(values, 0, 0, "DEFAULT SLOW SPEED")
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
        values.addWidget(self.speed_input, 1, 0)

        self._add_label(values, 0, 1, "DERIVED FAST SPEED")
        self.fast_speed = QLabel()
        self.fast_speed.setProperty("class", "derivedValue")
        values.addWidget(self.fast_speed, 1, 1)

        self._add_label(values, 0, 2, "GEAR")
        self.gear_value = self._value_label()
        values.addWidget(self.gear_value, 1, 2)

        self._add_label(values, 0, 3, "REFERENCE")
        self.reference_value = self._value_label()
        values.addWidget(self.reference_value, 1, 3)

        self._add_label(values, 0, 4, "MEASURED · SIM")
        self.measured_value = self._value_label()
        values.addWidget(self.measured_value, 1, 4)

        values.setColumnStretch(0, 2)
        values.setColumnStretch(1, 2)
        values.setColumnStretch(2, 1)
        values.setColumnStretch(3, 2)
        values.setColumnStretch(4, 2)
        layout.addLayout(values)

        self.track = PositionTrack(
            AXIS_UI[axis_name]["track_left"],
            AXIS_UI[axis_name]["track_right"],
        )
        layout.addWidget(self.track)

        position_row = QHBoxLayout()
        position_name = QLabel("CURRENT POSITION · SIMULATED")
        position_name.setProperty("class", "metricLabel")
        self.position_value = QLabel("—")
        self.position_value.setProperty("class", "positionValue")
        position_row.addWidget(position_name)
        position_row.addStretch()
        position_row.addWidget(self.position_value)
        layout.addLayout(position_row)

        self.speed_input.valueChanged.connect(self._update_fast_speed)
        self._update_fast_speed(self.speed_input.value())
        self.update_values()

    @staticmethod
    def _add_label(layout: QGridLayout, row: int, column: int, text: str) -> None:
        label = QLabel(text)
        label.setProperty("class", "metricLabel")
        layout.addWidget(label, row, column)

    @staticmethod
    def _value_label() -> QLabel:
        value = QLabel("—")
        value.setProperty("class", "metricValue")
        return value

    def _update_fast_speed(self, value: float) -> None:
        self.fast_speed.setText(
            f"{value * self.axis.config.fast_ratio:.3f} {self.axis.config.unit}"
        )

    def set_editable(self, editable: bool) -> None:
        self.speed_input.setEnabled(editable)

    def proposed_speed(self) -> float:
        return float(self.speed_input.value())

    def update_values(self) -> None:
        self.track.set_normalized(self.axis.normalized_position)
        self.gear_value.setText(f"{self.axis.gear:+d}")
        self.reference_value.setText(
            f"{self.axis.reference_speed:+.3f} {self.axis.config.unit}"
        )
        self.measured_value.setText(
            f"{self.axis.measured_speed:+.3f} {self.axis.config.unit}"
        )
        if self.axis_name == "slewing":
            position = f"{math.degrees(self.axis.position):+.1f}°"
        else:
            position = f"{self.axis.position:.3f} m"
        self.position_value.setText(position)

    def update_gear(self, gear: int, enabled: bool) -> None:
        for value, button in self._gear_buttons.items():
            active = value == gear and enabled
            if button.property("activeGear") != active:
                button.setProperty("activeGear", active)
                button.style().unpolish(button)
                button.style().polish(button)


class ManualControlWindow(QMainWindow):
    UPDATE_INTERVAL_MS = 10

    def __init__(self, model: DemoControlModel | None = None) -> None:
        super().__init__()
        self.model = model or create_default_model()
        self.setWindowTitle("Tower Crane Manual Control — Simulation Only")
        self.resize(1180, 930)
        self.setMinimumSize(760, 680)
        self._last_tick = time.monotonic()
        self._render_counter = 0
        self._last_state = self.model.state
        self._wide_layout: bool | None = None
        self._shortcuts: list[QShortcut] = []

        self._build_ui()
        self._install_shortcuts()
        self._apply_state_availability()
        self._refresh_display()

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
        outer.setSpacing(8)
        outer.addWidget(self._build_header())

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        content = QWidget()
        content.setObjectName("body")
        channels = QVBoxLayout(content)
        channels.setContentsMargins(0, 0, 0, 0)
        channels.setSpacing(8)

        self.control_panels: dict[str, AxisChannelPanel] = {}
        for name, axis in self.model.axes.items():
            panel = AxisChannelPanel(name, axis, self._set_gear)
            self.control_panels[name] = panel
            channels.addWidget(panel)
        channels.addStretch()
        scroll.setWidget(content)
        outer.addWidget(scroll, 1)

        outer.addWidget(self._build_footer_controls())
        self.status_line = QLabel(self.model.last_status)
        self.status_line.setProperty("class", "statusLine")
        outer.addWidget(self.status_line)
        self._reflow(force=True)

    def _build_header(self) -> QFrame:
        self.header = QFrame()
        self.header.setProperty("class", "header")
        self.header_layout = QGridLayout(self.header)
        self.header_layout.setContentsMargins(14, 9, 12, 9)
        self.header_layout.setHorizontalSpacing(10)
        self.header_layout.setVerticalSpacing(6)

        self.header_title = QWidget()
        title_layout = QVBoxLayout(self.header_title)
        title_layout.setContentsMargins(0, 0, 0, 0)
        title_layout.setSpacing(1)
        self.page_title = QLabel("TOWER CRANE MANUAL CONTROL")
        self.page_title.setProperty("class", "pageTitle")
        subtitle = QLabel("SIMULATION-ONLY OPERATOR INPUT DEMONSTRATOR")
        subtitle.setProperty("class", "pageSubtitle")
        title_layout.addWidget(self.page_title)
        title_layout.addWidget(subtitle)

        self.header_status = QWidget()
        status_layout = QHBoxLayout(self.header_status)
        status_layout.setContentsMargins(0, 0, 0, 0)
        status_layout.setSpacing(7)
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
        action_layout.setSpacing(7)
        arm = QPushButton("ENTER  ARM")
        arm.setProperty("class", "primaryAction")
        arm.clicked.connect(self._arm)
        stop = QPushButton("SPACE  SOFT STOP")
        stop.setProperty("class", "stopAction")
        stop.clicked.connect(self._soft_stop)
        action_layout.addWidget(arm)
        action_layout.addWidget(stop)
        self._reflow_header(True)
        return self.header

    def _build_footer_controls(self) -> QFrame:
        footer = QFrame()
        footer.setProperty("class", "panel")
        layout = QHBoxLayout(footer)
        layout.setContentsMargins(12, 9, 12, 9)
        layout.setSpacing(12)

        self.apply_button = QPushButton("APPLY SPEED SETTINGS")
        self.apply_button.setProperty("class", "applyAction")
        self.apply_button.clicked.connect(self._apply_speed_settings)
        layout.addWidget(self.apply_button)

        instructions = QLabel(
            "SPACE — SOFT STOP AND DISARM    |    ENTER — RE-ARM CONTROL"
        )
        instructions.setProperty("class", "footerInstruction")
        layout.addWidget(instructions, 1)

        unavailable = QLabel("PHYSICAL E-STOP: UNAVAILABLE IN DEMO")
        unavailable.setProperty("class", "unavailableValue")
        layout.addWidget(unavailable)
        return footer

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
        self._refresh_display()

    def _arm(self) -> None:
        self.model.arm()
        self._apply_state_availability()
        self._refresh_display()

    def _soft_stop(self) -> None:
        self.model.request_soft_stop()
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
        self._refresh_display()

    def _tick(self) -> None:
        now = time.monotonic()
        dt = min(0.05, max(0.0, now - self._last_tick))
        self._last_tick = now
        self.model.update(dt)
        self._render_counter += 1
        if self.model.state is not self._last_state:
            self._last_state = self.model.state
            self._apply_state_availability()
        if self._render_counter % 5 == 0:
            self._refresh_display()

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
            panel = self.control_panels[name]
            panel.update_gear(axis.gear, state is ControlState.ARMED)
            panel.update_values()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if hasattr(self, "header_layout"):
            self._reflow()

    def _reflow(self, force: bool = False) -> None:
        wide = self.width() >= 980
        if force or wide != self._wide_layout:
            self._wide_layout = wide
            self._reflow_header(wide)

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


STYLE_SHEET = """
QWidget { color: #d8e6ef; }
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
QFrame[class="header"] { background: #08131f; border-color: #237795; }
QLabel[class="pageTitle"] {
    color: #e4f2f8;
    font-size: 18px;
    font-weight: 700;
    letter-spacing: 1px;
}
QLabel[class="pageSubtitle"] { color: #6f8797; font-size: 9px; letter-spacing: 0.8px; }
QLabel[class="sectionTitle"] {
    color: #bcd8e5;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.6px;
}
QLabel[class="direction"] { color: #7890a0; font-size: 9px; }
QLabel[class="metricLabel"] { color: #7890a0; font-size: 9px; }
QLabel[class="metricValue"], QLabel[class="positionValue"],
QLabel[class="derivedValue"], QLabel[class="headerValue"] {
    color: #d8e6ef;
    font-family: Consolas;
    font-weight: 700;
}
QLabel[class="metricValue"], QLabel[class="derivedValue"] {
    background: #07111b;
    border: 1px solid #183c4d;
    border-radius: 3px;
    padding: 6px 8px;
}
QLabel[class="positionValue"] { color: #8de3fa; }
QLabel[class="unavailableValue"] { color: #e5bd50; font-size: 9px; font-weight: 700; }
QLabel[class="footerInstruction"] { color: #91a8b5; font-size: 9px; }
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
QPushButton:disabled { color: #455a66; border-color: #1b303c; background: #0a151e; }
QPushButton[class="gearButton"] { min-height: 42px; font-size: 9px; padding: 3px; }
QPushButton[class="gearButton"][activeGear="true"] {
    border-color: #42d392;
    color: #42d392;
    background: #0c251f;
}
QPushButton[class="primaryAction"] { border-color: #237795; color: #8de3fa; }
QPushButton[class="stopAction"] { border-color: #8c6b2e; color: #e5bd50; }
QPushButton[class="applyAction"] { border-color: #237795; color: #8de3fa; font-weight: 700; }
QPushButton[class="applyAction"]:disabled { color: #455a66; border-color: #1b303c; }
QDoubleSpinBox {
    background: #07111b;
    border: 1px solid #275369;
    border-radius: 3px;
    color: #d8e6ef;
    padding: 5px 7px;
    selection-background-color: #176b86;
}
QDoubleSpinBox:disabled { color: #617684; border-color: #1a3442; background: #09131c; }
QScrollArea { background: transparent; border: none; }
QScrollBar:vertical { background: #07111b; width: 9px; margin: 0; }
QScrollBar::handle:vertical { background: #23495c; min-height: 30px; border-radius: 3px; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
"""


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Launch the simulation-only tower crane manual control page."
    )
    parser.add_argument("--screenshot", type=Path)
    parser.add_argument("--width", type=int, default=1180)
    parser.add_argument("--height", type=int, default=930)
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    app = QApplication(sys.argv[:1])
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE_SHEET)
    window = ManualControlWindow()
    window.resize(max(760, args.width), max(680, args.height))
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
