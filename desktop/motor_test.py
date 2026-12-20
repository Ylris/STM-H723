"""Hold-to-run detached motor test. The board independently times out the hold."""

from PyQt5 import QtCore as C
from PyQt5 import QtWidgets as W


class MotorTest(W.QDialog):
    def __init__(self, controller):
        super().__init__(controller)
        self.controller = controller
        self.port = controller.port
        self.running = False
        self.held = None
        self.setWindowTitle("ULN2003  ·  空载试转")
        self.setMinimumWidth(475)
        layout = W.QVBoxLayout(self)
        layout.setSpacing(12)
        layout.setContentsMargins(22, 20, 22, 18)
        layout.addWidget(W.QLabel("<b>仅限脱离进针机构的电机</b>"))
        layout.addWidget(
            W.QLabel(
                "固定使用 PD8～PD11、同相光耦和独立 5 V 电源。\n"
                "试转不使用电流保护、行程限位或整机步数设置。"
            )
        )
        self.confirm = W.QCheckBox("已脱开电机与进针机构，模拟板及偏置已断电")
        layout.addWidget(self.confirm)
        self.confirm.toggled.connect(self.refresh)
        self.buttons = {}
        layout.addWidget(
            W.QLabel(
                "按住连续转，松开即停  ·  约 2 转/分钟"
                if controller.can_run_motor
                else "当前固件仅支持 8 步点动，连续转需更新主控固件。"
            )
        )
        for continuous in (True, False):
            row = W.QHBoxLayout()
            layout.addLayout(row)
            for direction, name in ((1, "正序"), (-1, "反序")):
                button = W.QPushButton(
                    ("按住  ·  " + name) if continuous else (name + " 8 步")
                )
                self.buttons[continuous, direction] = button
                button.setFocusPolicy(C.Qt.NoFocus)
                button.setAutoDefault(False)
                button.setMinimumHeight(42 if continuous else 30)
                if continuous:
                    button.setStyleSheet(
                        "QPushButton:enabled { background: #086a61; color: white; "
                        "border-radius: 6px; font-weight: bold; }"
                        "QPushButton:pressed { background: #00463e; }"
                    )
                    button.installEventFilter(self)
                else:
                    button.clicked.connect(lambda _, d=direction: self.start(d, None))
                row.addWidget(button)
        self.status = W.QLabel()
        layout.addWidget(self.status)
        end = W.QHBoxLayout()
        layout.addLayout(end)
        halt = W.QPushButton("停止  Esc")
        halt.setAutoDefault(False)
        halt.setStyleSheet(
            "background:#ae2834;color:white;border-radius:5px;padding:7px 24px"
        )
        halt.clicked.connect(self.halt)
        close = W.QPushButton("关闭")
        close.clicked.connect(self.reject)
        end.addWidget(halt)
        end.addStretch()
        end.addWidget(close)
        self.timer = C.QTimer(self)
        self.timer.setInterval(60)
        self.timer.timeout.connect(self.keep)
        self.refresh()

    def refresh(self):
        w = self.controller
        ready = self.confirm.isChecked() and w.state == "LOCKED" and not self.running
        self.confirm.setEnabled(not self.running)
        for (continuous, _), button in self.buttons.items():
            button.setEnabled(
                button is self.held or (ready and (not continuous or w.can_run_motor))
            )
        if self.running:
            text = "连续试转中，松开停止" if self.held else "正在走 8 步"
        elif w.state == "LOCKED":
            text = "已停止" if self.confirm.isChecked() else "请先确认电机已脱开"
        else:
            text = "等待主控确认停止"
        self.status.setText(text)

    def start(self, direction, button):
        w = self.controller
        if (
            self.running
            or not self.confirm.isChecked()
            or not self.isActiveWindow()
            or not w.valid
            or w.port is not self.port
            or w.state != "LOCKED"
            or not w.can_test_motor
            or (button and not w.can_run_motor)
        ):
            return
        self.running = True
        self.held = button
        w.sync("STARTING")
        if button:
            self.timer.start()
            w.send(f"@ULNRUN {direction}")
        else:
            w.send(f"@ULNTEST {8 * direction}")

    def keep(self):
        if (
            not self.held
            or not self.isActiveWindow()
            or not self.isVisible()
            or not W.QApplication.mouseButtons() & C.Qt.LeftButton
            or self.controller.port is not self.port
        ):
            self.halt()
            return
        self.controller.send("@ULNKEEP")

    def clear_motion(self):
        self.timer.stop()
        if self.held:
            self.held.setDown(False)
        self.held = None
        self.running = False
        self.refresh()

    def halt(self):
        if self.running:
            self.clear_motion()
            if self.controller.port is self.port and self.controller.valid:
                self.controller.stop()

    def done(self, result):
        self.halt()
        super().done(result)

    def changeEvent(self, event):
        super().changeEvent(event)
        if event.type() == C.QEvent.ActivationChange and not self.isActiveWindow():
            self.halt()

    def eventFilter(self, obj, event):
        # Only an actual mouse press starts motion. Dragging back into a
        # button with the mouse still pressed must never restart the motor.
        if (
            event.type() == C.QEvent.MouseButtonPress
            and event.button() == C.Qt.LeftButton
        ):
            self.start(1 if obj is self.buttons[True, 1] else -1, obj)
        elif obj is self.held and (
            event.type()
            in (C.QEvent.MouseButtonRelease, C.QEvent.UngrabMouse, C.QEvent.Hide)
            or (
                event.type() == C.QEvent.MouseMove
                and not obj.rect().contains(event.pos())
            )
        ):
            self.halt()
        return super().eventFilter(obj, event)
