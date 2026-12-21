"""OpenSTM H723 controller. Original Qt Designer form and scan command layer.
Modified for H723. See COPYING (GPLv3) and ../NOTICE.md.
"""

import csv
import json
import time
from collections import deque
from pathlib import Path

import numpy as np

# PyQt5 may report question marks for non-ASCII installation paths on macOS.
import PyQt5
from calibration import Calibration
from CommandSend import CommandSendHandle
from current_filter import FilterView
from motor_test import MotorTest
from protocol import SPANS, VERSION, Scan, directory, frame
from PyQt5 import QtCore as C
from PyQt5 import QtGui as G
from PyQt5 import QtWidgets as W
from serial import Serial, SerialException
from serial.tools.list_ports import comports
from settings import Settings
from UI import Ui_MainWindow

C.QCoreApplication.addLibraryPath(str(Path(PyQt5.__file__).parent / "Qt5" / "plugins"))

BASE = Path.home() / "STM-H723-Data" / "runs"


class MainWindowController(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.ui = u = Ui_MainWindow()
        u.setupUi(self)
        self.setWindowTitle("OpenSTM   /   STM32H723   ·   整机联调 (分段进针版)")
        self.port = None
        self.state = "OFFLINE"
        self.rx = bytearray()
        self.valid = False
        self.config_from = None
        self.config_deadline = 0
        self.monitor_only = True
        self.can_test_motor = self.can_run_motor = False
        self.bench = None
        self.motor_dialog = None
        self.active = None
        self.last = None
        self.logfile = None
        self.telemetry = None
        self.cfg = {}
        self.curves = []
        self.history = deque(maxlen=240)
        self.codes = deque(maxlen=40)
        self.last_plot = self.last_ping = self.last_rx = 0
        self.commands = CommandSendHandle(self)
        self.can_fast = self.can_zero = self.zeroed = False
        self.can_raw = False
        self.fast_file = None
        self.filter_view = FilterView(self)
        self.layout_form()
        self.settings = Settings(u)
        self.settings.motor_test.clicked.connect(self.test_motor)
        self.refresh()
        self.sync("OFFLINE")
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(15)
        self.log("先连接并点「采集监视」。仅在确认接线、极性和限位后启用输出。")

    def layout_form(self):
        u = self.ui
        # Keep original desktop geometry and add scrolling for laptop displays.
        body = self.takeCentralWidget()
        body.setFixedSize(1084, 830)
        body.setStyleSheet(
            "QWidget {font-size:12px; font-family:Arial;} QGroupBox {font-weight:600;} QSpinBox {padding:0px;}"
        )
        scroll = W.QScrollArea()
        scroll.setWidget(body)
        scroll.setAlignment(C.Qt.AlignHCenter)
        self.setCentralWidget(scroll)
        self.resize(
            1120,
            min(916, W.QApplication.primaryScreen().availableGeometry().height() - 60),
        )
        bar = W.QToolBar("H723")
        bar.setMovable(False)
        self.addToolBar(bar)
        self.status = W.QLabel()
        self.status.setMinimumWidth(152)
        bar.setStyleSheet("QLabel {font-size: 13px;} QPushButton {font-size: 13px;}")
        bar.addWidget(self.status)

        def action(label, fn):
            b = W.QPushButton(label)
            b.clicked.connect(fn)
            bar.addWidget(b)
            return b

        self.connect_action = action("连接", self.quick_connect)
        self.monitor = action("采集监视", lambda: self.configure(True))
        self.filter_button = action("电流滤波", self.open_filter)
        self.arm = action("启用输出…", lambda: self.configure(False))
        self.stop_button = action("停止并退针  Esc", self.stop)
        self.stop_button.setStyleSheet(
            "background:#ae2834;color:white;padding:6px 12px;font-weight:bold;border-radius:4px"
        )
        W.QShortcut(G.QKeySequence("Esc"), self, activated=self.stop)
        self.calibrate = action("台架标定", self.calibration)
        action("联调参数", lambda: u.tabWidget.setCurrentIndex(4))
        action("数据目录", self.open_folder)
        self.reading = W.QLabel("  还没有采样")
        bar.addWidget(self.reading)
        u.tabWidget.setCurrentIndex(2)
        u.label_76.setText("上图 Z–I    /    下图 I–V")
        u.label_41.hide()
        u.pushButton_curve_load.hide()
        u.groupBox_11.setTitle("曲线自动保存")
        for w in (
            u.radioButton_X,
            u.radioButton_Y,
            u.radioButton_lineZ,
            u.radioButton_lineCH,
        ):
            w.resize(w.width() + 9, 22)
        u.groupBox_16.setGeometry(250, 20, 105, 61)
        u.groupBox_17.setGeometry(360, 20, 126, 61)
        u.radioButton_Y.move(58, 30)
        u.radioButton_lineCC.move(66, 30)
        u.groupBox_19.setGeometry(360, 90, 126, 61)
        u.radioButton_lineErr.move(63, 30)
        u.spinBox_settings_biasVoltage.setGeometry(204, 27, 90, 25)
        u.label_57.setGeometry(161, 27, 45, 24)
        u.label_57.setText("偏置")
        u.label_6.move(139, 30)
        u.label_7.move(139, 60)
        u.lineEdit_approach_setpoint.setGeometry(74, 29, 61, 22)
        u.lineEdit_crash.setGeometry(74, 59, 61, 22)
        u.pushButton_UART_Connect.setGeometry(86, 140, 100, 32)
        u.pushButton_UART_Refresh.setGeometry(5, 140, 78, 32)
        u.comboBox_UART_BaudRate.clear()
        u.comboBox_UART_BaudRate.addItem("115200")
        u.comboBox_UART_Port.setGeometry(8, 51, 174, 30)
        u.label_8.hide()
        u.pushButton_UART_Refresh.clicked.connect(self.refresh)
        u.pushButton_UART_Connect.clicked.connect(self.connect_port)
        u.pushButton_debug_clear.clicked.connect(u.textBrowser.clear)
        u.textBrowser.document().setMaximumBlockCount(500)
        u.pushButton_debug_save.clicked.connect(self.save_debug)
        u.label_6.setText("pA")
        u.label_7.setText("pA")
        u.label_4.setText("目标电流")
        u.label_5.setText("过流阈值")
        u.spinBox_settings_biasVoltage.setSuffix(" mV")
        u.spinBox_settings_biasVoltage.setRange(0, 4999)
        u.spinBox_settings_biasVoltage.setToolTip("样品偏置（mV），AD5721R 单极性")
        u.label_28.setText("± 步")
        u.spinBox_approach_fw.setValue(1)
        u.pushButton_approach_fw.setText("电机点动")
        u.pushButton_retract.setText("退针")
        u.pushButton_approach.setText("自动进针")
        u.pushButton_retract.clicked.connect(self.stop)
        u.pushButton_approach.clicked.connect(self.auto_approach)
        u.pushButton_approach_fw.clicked.connect(
            lambda: self.send(f"@JOG {u.spinBox_approach_fw.value()}")
        )
        u.label_approach_status.setGeometry(8, 94, 99, 30)
        u.checkBox_curve.setText("刷新实时曲线")
        u.checkBox_curve.setChecked(True)
        for lcd in (u.lcdNumber_curve_voltage, u.lcdNumber_curve_current):
            lcd.setDigitCount(8)
        u.label_29.setText("电流 · pA")
        u.label_30.setText("误差 · pA")
        u.label_33.setText("Z · DAC 码")
        self.traces = [
            w.plot(pen=color)
            for w, color in zip(
                (u.graphWidget, u.graphWidget_2, u.graphWidget_3),
                ("#ffaa32", "#50cddd", "#cda0ff"),
            )
        ]
        self.line = u.graphWidget_6.plot(pen="#ffb140")
        self.di = u.graphWidget_4.plot(pen="#4ad4be")
        self.iv = u.graphWidget_5.plot(pen="#ffb140")
        u.graphWidget_4.setLabel("bottom", "Z code")
        u.graphWidget_5.setLabel("bottom", "Bias (mV)")
        for plot in (u.graphWidget_4, u.graphWidget_5):
            plot.setLabel("left", "I (pA)")
        for w in (
            u.spinBox_scan_freq,
            u.spinBox_scan_freq_2,
            u.spinBox_curve_difreq,
            u.spinBox_curve_bfreq,
        ):
            w.setRange(1, 5000)
            w.setValue(10)
        for w in (u.spinBox_scan_inc, u.spinBox_scan_Tinc):
            w.setRange(1, 65535)
            w.setValue(10)
        for w in (
            u.spinBox_scan_origin_x,
            u.spinBox_scan_origin_y,
            u.spinBox_scan_origin_Tx,
            u.spinBox_scan_origin_Ty,
        ):
            w.setRange(0, 65535)
            w.setValue(32768)
        u.spinBox_scan_size.setRange(0, 65535)
        u.spinBox_scan_Ttarget.setRange(-32767, 32767)
        u.spinBox_scan_Ttarget.setValue(490)
        u.label_88.setText("跨度 ±")
        u.label_73.setText("跨度 / 码")
        u.comboBox_scan_mode.clear()
        u.comboBox_scan_mode.addItems(["UpLeft", "UpRight", "DownLeft", "DownRight"])
        for w in (
            u.radioButton_X,
            u.radioButton_lineCH,
            u.radioButton_scan_ch,
            u.radioButton_lineZ,
            u.radioButton_scan_z,
        ):
            w.setChecked(True)
        for w in (
            u.label_94,
            u.label_96,
            u.label_91,
            u.label_95,
            u.spinBox_scan_piderr,
            u.spinBox_scan_retract,
            u.spinBox_scan_line_piderr,
            u.spinBox_scan_line_retract,
            u.label_curve_diinc_hz_2,
            u.label_curve_diinc_hz_4,
            u.label_curve_diinc_mv_2,
            u.label_curve_diinc_mv_4,
            u.label_curve_diinc_mv,
            u.label_curve_diinc_hz,
            u.label_curve_biinc_mv,
            u.label_curve_biinc_hz,
            u.label_40,
            u.label_curve_dieta,
            u.label_bieta,
            u.checkBox_curve_bipolar,
        ):
            w.hide()
        u.label_44.setText("采样点数")
        u.label_74.setText("采样点数")
        for w in (
            u.spinBox_scan_inc,
            u.spinBox_scan_Tinc,
            u.spinBox_scan_size,
            u.spinBox_scan_Ttarget,
        ):
            w.valueChanged.connect(self.estimate)
        self.estimate()
        u.pushButton_scan_begin.clicked.connect(lambda: self.start_scan(False))
        u.pushButton_scan_Tbegin.clicked.connect(lambda: self.start_scan(True))
        u.scan_image.setAlignment(C.Qt.AlignCenter)
        u.scan_image.setText(
            "CH  电流图    /    CC  恒流形貌\n\n扫描时自动保存原始数据"
        )
        for w in (u.radioButton_scan_z, u.radioButton_lineZ):
            w.toggled.connect(lambda: self.preview(self.last))
        for w in (
            u.pushButton_scan_image_save,
            u.pushButton_scan_line_save,
            u.pushButton_curve_save,
            u.pushButton_curve_load,
        ):
            w.setText("打开")
            w.clicked.connect(self.open_folder)
        for w in (
            u.lineEdit_scan_line_filename,
            u.lineEdit_scan_image_filename,
            u.lineEdit_curve_filename,
            u.lineEdit_curve_path,
        ):
            w.setReadOnly(True)
            w.setText("自动保存到 runs")
        u.lineEdit_curve_path.setText(str(BASE))
        u.spinBox_curve_distop.setSuffix(" 码")
        u.spinBox_curve_distop.setRange(1, 65535)
        u.spinBox_curve_distop.setValue(32788)
        u.spinBox_curve_bstop.setRange(0, 4999)
        u.spinBox_curve_bstop.setValue(0)
        for w in (u.spinBox_curve_diinc, u.spinBox_curve_binc):
            w.setRange(1, 100)
            w.setValue(1)
            w.setSuffix(" 码")
        u.pushButton_curve_dibegin.clicked.connect(lambda: self.sweep(3))
        u.pushButton_curve_bbegin.clicked.connect(lambda: self.sweep(5))
        u.groupBox_manual_DACZ_4.hide()
        u.groupBox_manual_DACZ_9.setTitle("样品偏置 · 12 bit")
        u.pushButton_manual_reset.setText("退针并锁定")
        u.pushButton_manual_reset.clicked.connect(self.stop)
        for i, (key, ch, suffix, vs) in enumerate(
            [
                ("dacz", 3, "", ""),
                ("dacx", 1, "_2", "_3"),
                ("dacy", 2, "_3", "_5"),
                ("dac12b", 5, "_9", "_11"),
            ]
        ):
            box = getattr(u, "spinBox_manual_" + key + "_register")
            slider = getattr(u, "horizontalSlider_manual_" + key)
            btn = getattr(u, "pushButton_manual_" + key)
            getattr(u, "checkBox_manual_" + key).hide()
            getattr(u, "lcdNumber_manual_dacz_voltage" + vs).hide()
            code = getattr(u, "lcdNumber_manual_dacz_register" + suffix)
            volts = getattr(u, "lcdNumber_manual_" + key + "_voltage_2")
            for w in (box, slider):
                w.setRange(0, 4095 if ch == 5 else 65535)
            slider.valueChanged.connect(box.setValue)
            box.valueChanged.connect(slider.setValue)
            box.valueChanged.connect(code.display)
            box.valueChanged.connect(
                lambda v, lcd=volts, c=ch: lcd.display(
                    round(v * 5000 / 4096 if c == 5 else (v - 32768) * 20000 / 65536, 3)
                )
            )
            btn.clicked.connect(
                lambda _, b=box, c=ch: self.send(f"@SET {c} {b.value()}")
            )
            box.setValue(1)
            box.setValue(0 if ch == 5 else 32768)
        u.groupBox_manual_DACZ_9.move(10, 190)
        self.inputs = [
            u.lineEdit_approach_setpoint,
            u.lineEdit_crash,
            u.spinBox_settings_biasVoltage,
        ]

    def auto_approach(self):
        if not self.can_zero or self.state != "READY" or self.bench:
            return
        port = self.port
        if not self.zeroed:
            text = "确认针尖在已验证的退针位置、远离样品，TIA 已正确接入且无隧穿电流？\n主控保持当前偏置并采零约 3.12 秒。采完不会自动进针。"
            cmd = "@ZERO"
        else:
            motor = self.settings.auto_motor.isChecked() and self.cfg["driver"]
            span = self.settings.fast_span.value()
            step = self.settings.fast_step.value()
            text = "Z 每次仅走 1 码，停稳后用两个 20 ms 窗口判断。\n"
            if span:
                text = f"确认从退针码起的前 {span} 码已实测有间隙，允许每次最多走 {step} 码？\n达到目标的 25% 或走完初段后切回 1 码。电流不能预判距离。\n"
            if motor:
                text += f"允许到端点后退针并粗进，预算 {self.cfg['budget']} 步。已实测有效退针量覆盖电机最坏单步位移和余量？"
                cmd = "@AUTOCOARSE"
            else:
                text += (
                    "仅使用 Z，电机不会自动推进。确认端点、方向和机械余量，开始进针？"
                )
                cmd = "APPRE00001"
            if span:
                cmd = f"@ZFAST {step} {span} {int(bool(motor))}"
        if (
            W.QMessageBox.question(
                self,
                "主控采零与进针",
                text,
                W.QMessageBox.Yes | W.QMessageBox.No,
                W.QMessageBox.No,
            )
            != W.QMessageBox.Yes
        ):
            return
        if (
            self.port is port
            and self.state == "READY"
            and self.zeroed == (cmd != "@ZERO")
        ):
            self.zeroed = False
            self.ui.pushButton_approach.setEnabled(False)
            self.send(cmd)

    def estimate(self):
        u = self.ui
        for size, step, label, is_line in [
            (u.spinBox_scan_size, u.spinBox_scan_inc, u.label_scan_image_eta, False),
            (
                u.spinBox_scan_Ttarget,
                u.spinBox_scan_Tinc,
                u.label_scan_line_eta_2,
                True,
            ),
        ]:
            n, r = divmod(abs(size.value()), step.value())
            label.setText("不可整除" if r else str((n + 1) ** (1 if is_line else 2)))

    def log(self, text):
        self.ui.textBrowser.append(str(text))

    def open_filter(self):
        self.filter_view.show()
        self.filter_view.raise_()
        self.filter_view.draw()

    def open_folder(self):
        path = getattr(self, "folder", BASE)
        path.mkdir(parents=True, exist_ok=True)
        G.QDesktopServices.openUrl(C.QUrl.fromLocalFile(str(path)))

    def save_debug(self):
        self.folder = directory(BASE, "debug")
        (self.folder / "session.txt").write_text(
            self.ui.textBrowser.toPlainText(), encoding="utf8"
        )
        self.open_folder()

    def sync(self, state):
        self.state = state
        if state in ("LOCKED", "OFFLINE", "FAULT"):
            self.settings.auto_motor.setChecked(False)
            self.settings.fast_span.setValue(0)
            self.reading.setText("  未采集")
        self.status.setText("   H723   /   " + state)
        u = self.ui
        self.calibrate.setEnabled(state in ("LOCKED", "OFFLINE") and not self.bench)
        if self.bench:
            self.bench.refresh()
        ready = state == "READY" and not self.bench
        live = state in ("READY", "HOLD") and not self.bench
        locked = state in ("LOCKED", "MONITOR", "FAULT") and self.valid
        u.pushButton_UART_Connect.setText("Disconnect" if self.port else "Connect")
        self.connect_action.setText("断开" if self.port else "连接")
        u.pushButton_UART_Refresh.setEnabled(not self.port)
        u.comboBox_UART_Port.setEnabled(not self.port)
        self.filter_button.setEnabled(
            state == "MONITOR" and self.filter_view.stream is not None
        )
        self.monitor.setEnabled(locked)
        self.arm.setEnabled(locked)
        self.settings.motor_test.setEnabled(
            self.can_test_motor and state == "LOCKED" and locked
        )
        for w in [self.settings.page, *self.inputs]:
            w.setEnabled(locked or not self.port)
        u.label_approach_status.setText(state)
        u.tab_3.setEnabled(ready)
        if state in ("LOCKED", "FAULT", "OFFLINE", "SYNCING", "ZEROING", "STOPPING"):
            self.zeroed = False
        u.pushButton_approach.setText(
            {
                "ZEROING": "采零中…",
                "APPROACH": "进针中",
                "COARSE": "粗进中",
                "HOLD": "已闭环",
            }.get(state, "自动进针" if self.zeroed else "主控采零")
        )
        u.pushButton_approach.setEnabled(
            ready and self.can_zero and self.cfg.get("bias_mV", 0) > 0
        )
        if ready and not self.can_zero:
            self.log("主控未支持进针采零，已禁用自动进针。")
        u.pushButton_approach_fw.setEnabled(ready and bool(self.cfg.get("driver")))
        for w in (u.pushButton_curve_dibegin, u.pushButton_curve_bbegin):
            w.setEnabled(ready)
        for w in (u.pushButton_scan_begin, u.pushButton_scan_Tbegin):
            w.setEnabled(live and not self.active)

        if self.motor_dialog:
            if state in ("OFFLINE", "FAULT"):
                self.motor_dialog.clear_motion()
                self.motor_dialog.reject()
            else:
                self.motor_dialog.refresh()

    def calibration(self):
        if self.bench or self.state not in ("LOCKED", "OFFLINE"):
            return
        self.bench = Calibration(self)
        try:
            self.bench.exec_()
        finally:
            self.bench.deleteLater()
            self.bench = None
            self.sync(self.state)

    def test_motor(self):
        if not self.can_test_motor or self.state != "LOCKED" or self.motor_dialog:
            return
        dialog = self.motor_dialog = MotorTest(self)
        try:
            dialog.exec_()
        finally:
            dialog.halt()
            self.motor_dialog = None
            dialog.deleteLater()

    def refresh(self):
        p = self.ui.comboBox_UART_Port
        p.clear()
        for port in comports():
            if (port.vid, port.pid) == (0x483, 0x5740):
                p.addItem(port.device)

    def quick_connect(self):
        if not self.port:
            if not self.ui.comboBox_UART_Port.count():
                self.refresh()
            if self.ui.comboBox_UART_Port.count() != 1:
                W.QMessageBox.information(
                    self,
                    "串口",
                    "请检查 USB 连接，在底部 UART 区域刷新并选择正确的控制板。",
                )
                return
        self.connect_port()

    def connect_port(self):
        if self.port:
            self.disconnect()
            return
        try:
            name = self.ui.comboBox_UART_Port.currentText()
            if not name:
                raise ValueError("没有发现 STM32 虚拟串口，请连接后刷新")
            self.port = Serial(name, 115200, timeout=0, write_timeout=0.15)
            self.rx.clear()
            self.history.clear()
            self.last_rx = time.monotonic()
            self.sync("CONNECTING")
            self.write(b"VERSI00000\r\n")
        except (ValueError, OSError, SerialException) as e:
            self.disconnect(str(e))

    def write(self, b):
        if not self.port:
            raise OSError("串口已断开")
        if self.port.write(b) != len(b):
            raise OSError("USB 写入不完整")

    def send(self, s):
        if self.zeroed and s.startswith(("@SET ", "@JOG ", "@SWEEP ", "SC")):
            self.zeroed = False
            self.ui.pushButton_approach.setText("主控采零")
        if not self.valid:
            return
        try:
            self.write((s + "\r\n").encode("ascii"))
        except (OSError, SerialException) as e:
            self.disconnect(str(e))

    def stop(self):
        if self.motor_dialog:
            self.motor_dialog.clear_motion()
        self.send("@STOP")
        if self.port:
            self.sync("STOPPING")

    def end_record(self):
        if self.active:
            s = self.active
            self.active = None
            s.finish(False)
        self.filter_view.finish()
        if self.fast_file:
            f, self.fast_file = self.fast_file, None
            f.close()
        if self.telemetry:
            f = self.telemetry
            self.telemetry = None
            f.close()
        if self.logfile:
            f = self.logfile
            self.logfile = None
            f.close()

    def disconnect(self, reason=""):
        self.can_fast = self.can_zero = self.zeroed = False
        self.can_raw = False
        self.valid = False
        self.can_test_motor = self.can_run_motor = False
        if self.port:
            try:
                if self.state != "CONNECTING":
                    self.write(b"@STOP\r\n")
                self.port.close()
            except (OSError, SerialException):
                pass
        self.port = None
        self.sync("OFFLINE")
        self.end_record()
        self.log(reason or "已断开，若未收到退针回执请核实实物")

    def closeEvent(self, event):
        self.disconnect()
        event.accept()

    def configure(self, monitor):
        origin, port = self.state, self.port
        if not self.valid or origin not in ("LOCKED", "MONITOR", "FAULT"):
            return
        try:
            cfg = self.settings.values()
        except ValueError as e:
            self.log(str(e))
            return
        if not monitor:
            span = self.settings.fast_span.value()
            step = self.settings.fast_step.value()
            if span and (
                not self.can_fast or not step <= span < abs(cfg["park"] - cfg["end"])
            ):
                self.log(
                    "未启用。快进段需新版固件，且快步 ≤ 快进段 < Z 总跨度。设为 0 可关闭。"
                )
                self.ui.tabWidget.setCurrentIndex(4)
                return
            direction = self.settings.z_direction.currentIndex()
            if not direction or (direction == 1) != (cfg["park"] > cfg["end"]):
                self.log(
                    "未启用。请在联调参数核实实测方向。增码后退要求退针码大于靠近码，减码后退则相反。"
                )
                self.ui.tabWidget.setCurrentIndex(4)
                self.settings.z_direction.setFocus()
                return
            summary = f"Z 退针 {cfg['park']} → 靠近 {cfg['end']} 码，偏置 {cfg['bias_mV']} mV\n目标 {cfg['target_pA']} pA，过流 {cfg['trip_pA']} pA\n"
            summary += (
                "外接驱动已选，核对引脚、使能极性和方向。"
                if cfg["driver"]
                else "步进电机关闭。"
            )
            summary += "\n确认针尖已远离，零码、方向、接线、退针位置和电压限位均已核实？启用将复位 DAC 并施加偏置。"
            if (
                W.QMessageBox.question(
                    self,
                    "启用实机输出",
                    summary,
                    W.QMessageBox.Yes | W.QMessageBox.No,
                    W.QMessageBox.No,
                )
                != W.QMessageBox.Yes
            ):
                return
        if not self.valid or self.port is not port or self.state != origin:
            self.log("确认期间连接或状态变化，取消本次配置。")
            return
        self.start_config(cfg, monitor, "monitor" if monitor else "control")

    def start_config(self, cfg, monitor, kind):
        origin = self.state
        try:
            self.end_record()
            self.folder = directory(BASE, kind)
            (self.folder / "settings.json").write_text(json.dumps(cfg, indent=2))
            self.telemetry = (self.folder / "live.csv").open("w", buffering=1)
            self.telemetry.write("state,ms,adc,current_pA,filtered_pA,z,error_pA\n")
            if monitor and self.can_raw:
                self.fast_file = (self.folder / "current_1k.csv").open("w", newline="")
                self.writer = csv.writer(self.fast_file)
                self.writer.writerow(
                    [
                        "ms",
                        "adc",
                        "raw_pA",
                        "window_ms",
                        "mean_pA",
                        "offset_pA",
                        "corrected_pA",
                        "rail",
                    ]
                )
                self.filter_view.start(cfg)
        except OSError as e:
            self.log(str(e))
            return
        self.history.clear()
        self.codes.clear()
        self.cfg = cfg
        # CDC replies are ordered. The version echo separates old @STATUS
        # replies from the new request without discarding faults or stop events.
        self.monitor_only = monitor
        self.config_from = origin
        self.config_deadline = time.monotonic() + 1.5
        self.sync("SYNCING")
        self.send("VERSI00000")

    def configuring(self):
        return self.state in ("SYNCING", "CONFIGURING", "WAIT_CONFIG", "ARMING")

    def check_config_timeout(self):
        if self.configuring() and time.monotonic() >= self.config_deadline:
            self.log(f"{self.state} 等待主控确认超时，已请求停止，请核实实际输出。")
            self.stop()

    def poll(self):
        if not self.port:
            return
        try:
            t = time.monotonic()
            if self.zeroed and t >= self.zero_until:
                self.zeroed = False
                self.ui.pushButton_approach.setText("主控采零")
                self.log("进针零点已到期，请重新确认间隙并采零。")
            self.check_config_timeout()
            if (
                self.bench
                and self.bench.pending
                and self.state == "READY"
                and t >= self.bench.deadline
            ):
                self.log("标定指令超时，已请求停止，请核实实际输出。")
                self.stop()
            if not self.port:
                return
            if self.valid and t - self.last_ping > 0.18:
                self.last_ping = t
                self.write(
                    b"@PING\r\n" if self.configuring() else b"@PING\r\n@STATUS\r\n"
                )
            self.rx.extend(self.port.read(65536))
            while b"\n" in self.rx:
                data, _, self.rx = self.rx.partition(b"\n")
                self.handle(data.decode("ascii").strip())
                self.last_rx = t
                if not self.port:
                    return
            if len(self.rx) > 512 or t - self.last_rx > 2:
                raise ValueError("通信超时或帧损坏")
            if t - self.last_plot > 0.095:
                self.last_plot = t
                self.plot()
        except (ValueError, OSError, SerialException, KeyError, IndexError) as e:
            self.disconnect(str(e))

    def handle(self, line):
        key, _, data = line.partition("=")
        u = self.ui
        self.check_config_timeout()
        if key == "VERSI":
            if data != VERSION:
                raise ValueError("固件不匹配 " + data)
            if self.valid and self.state == "SYNCING":
                self.sync("CONFIGURING")
                self.log(
                    "发送采集监视配置"
                    if self.monitor_only
                    else "发送输出配置，等待主控确认"
                )
                request = frame(self.cfg, self.monitor_only)
                if self.fast_file:
                    request = request.replace("@MON ", "@RAW ")
                self.send(request)
                return
            self.valid = True
            self.log(line)
            self.stop()
            return
        if not self.valid:
            return
        if key == "CAP" and data == "ZFAST1":
            self.can_fast = True
            return
        if key == "FINE":
            self.log(
                "已切回 1 码精进，"
                + (
                    "电流达到目标的 25%"
                    if data.startswith("CURRENT")
                    else "到达快进段终点"
                )
                + "。"
            )
            return
        if key == "CAP" and data == "SAFEZ1":
            self.can_zero = True
            return
        if key == "ZERO" and self.state == "ZEROING":
            offset, noise = map(int, data.split(","))
            self.zeroed = True
            self.zero_until = time.monotonic() + 59
            self.log(
                f"主控采零完成，偏移 {offset / 1000:+.2f} pA，标准差 {noise / 1000:.2f} pA。60 秒内可启动进针。"
            )
            if self.telemetry:
                self.telemetry.flush()
                Path(self.telemetry.name).with_name("zero.json").write_text(
                    json.dumps(
                        {
                            "offset_pA": offset / 1000,
                            "noise_pA": noise / 1000,
                            "window_ms": 20,
                            "samples": 3000,
                        }
                    )
                )
            return
        if key == "CAP" and data == "RAW1K":
            self.can_raw = True
            return
        if key == "RAW":
            if self.fast_file and self.state == "MONITOR":
                self.writer.writerows(self.filter_view.stream.block(data))
            return
        if key == "CAP" and data == "ULNRUN":
            self.can_run_motor = True
            return
        if key == "CAP" and data == "ULNTEST":
            self.can_test_motor = True
            self.sync(self.state)
            return
        if key == "STATE":
            if data == self.state:
                return
            if self.state == "STOPPING" and data not in ("LOCKED", "FAULT"):
                return
            if self.configuring():
                if (
                    self.state == "SYNCING"
                    and data == self.config_from
                    and data != "FAULT"
                ):
                    return
                if self.state == "CONFIGURING" and data == "MONITOR":
                    if not self.monitor_only:
                        self.sync("WAIT_CONFIG")
                        return
                elif self.state == "ARMING" and data == "READY":
                    self.log("主控已确认输出启用")
                elif data != "FAULT":
                    self.log(f"配置期间收到意外状态 {data}，取消配置并请求停止。")
                    self.stop()
                    return
            if data in ("LOCKED", "FAULT"):
                self.end_record()
            self.sync(data)
            if data == "MONITOR" and self.fast_file:
                self.open_filter()
            self.log(line)
            if data == "HOLD":
                u.radioButton_lineCC.setChecked(True)
                u.radioButton_scan_cc.setChecked(True)
            return
        if self.bench and self.bench.running:
            if key == "ADC" and self.state == "WAIT_CONFIG":
                raw = int(data.split(",")[1])
                self.bench.baseline_ok = (
                    data.split(",")[0] == "1" and abs(raw - 32768) <= 64
                )
                if not self.bench.baseline_ok:
                    self.bench.warning = (
                        f"ADC {raw}，请核实量程和接线，启动前须在零点 ±20 mV 内。"
                    )
                    self.log(
                        f"标定前 ADC 偏离零点超过 20 mV ({raw})，取消启用，请检查接线。"
                    )
                    self.stop()
                return
            if key == "CONFIG" and not self.bench.baseline_ok:
                self.stop()
                return
            if key == "SET":
                self.bench.ack(data)
                return
        if key == "CONFIG":
            if data == "OK" and self.state == "WAIT_CONFIG" and not self.monitor_only:
                self.log("CONFIG=OK，发送 @ARM，等待 READY")
                self.sync("ARMING")
                self.send("@ARM")
            elif self.configuring():
                self.log("配置回执顺序异常，已取消。")
                self.stop()
            return
        if key in ("ERR", "FAULT"):
            self.log(line)
            self.log(
                {
                    "FAST_RANGE": "快进参数超出允许范围，已请求停止。",
                    "ZERO_LEVEL": "采零期间电流过大，检查间隙、TIA 和偏置。",
                    "ZERO_NOISE": "零点偏移或波动过大，不能用于进针。",
                    "ZERO_REQUIRED": "请在已确认的退针位置重新执行主控采零。",
                    "SAMPLE_GAP": "采样间隔异常，已中止运动。请核实 USB 和主控负载。",
                    "FILTER_HIGH": "扣零后电流已达两倍目标，已停止。",
                    "UNSTABLE_CURRENT": "两个窗口读数不一致，已停止，检查干扰和机械稳定性。",
                    "CONTACT_AT_PARK": "退针位置电流已达目标的一半，先核对间隙及电流基线。",
                    "UNSAFE_INPUT": "启用前电流越限或 ADC 饱和，未启用输出。",
                    "ADC_REGISTER": "检查模拟电源、隔离侧 3.3 V 和 ADC 片选、回读引脚。",
                    "ADC_FRAME": "检查 ADC 配置、供电和 SPI 返回帧。",
                    "CONFIG": "检查目标电流、量程、过流阈值、跨阻与限位。",
                    "APPROACH_LIMIT": "已到 Z 端点。请检查偏置、针尖距离和电极方向。",
                    "PARK_UNCONFIRMED_RESET": "退针指令未确认，保持远离，检查实际输出及供电。",
                    "OVERCURRENT_OR_RAIL": "过流或 ADC 饱和，先检查样品间隙。",
                    "STEP_BUDGET": "步进电机未启用、偏置为零或超出设定步数。",
                    "FEEDBACK_LOST": "反馈失稳，请检查方向、增益和采样。",
                    "ULN_HOLD_TIMEOUT": "按住信号超时，已停止空载试转。请检查连接。",
                    "HEARTBEAT": "上位机通信中断，检查实际位置。",
                }.get(data, "已停止，请检查参数及连接。")
            )
            self.end_record()
            if key == "ERR":
                self.stop()
            else:
                self.sync("FAULT")
            return
        if key == "LIVE":
            if self.configuring() or self.state == "STOPPING":
                return
            _ms, raw, pa, smooth, z, err = map(int, data.split(","))
            if self.telemetry:
                self.telemetry.write(self.state + "," + data + "\n")
            if self.bench:
                self.bench.sample(raw)
            self.history.append((smooth, err, z))
            if z < 0:
                self.codes.append(raw)
                avg = sum(self.codes) / len(self.codes)
                mv = (avg - 32768) * SPANS[self.cfg["adc"]] / 65536
                self.reading.setText(
                    f"  ADC {raw}   ·   均值 {avg:.1f}  /  {mv:+.2f} mV"
                )
            else:
                self.reading.setText(f"  原始 {pa}  /  滤波 {smooth} pA   ·   Z {z}")
            u.lcdNumber_curve_resister.display(raw)
            u.lcdNumber_curve_voltage.display(
                round((raw - 32768) * SPANS[self.cfg["adc"]] / 65536, 2)
            )
            u.lcdNumber_curve_current.display(pa / 1000)
            return
        if key in ("SCPOX", "SCPOY", "SCCUR", "PIX", "SCOKO"):
            if not self.active:
                return
            if key == "SCOKO":
                s = self.active
                self.active = None
                s.finish(True)
                self.preview(s)
                self.log(f"已保存 {s.count} 点至 {s.folder}")
            else:
                self.active.feed(key, data)
            return
        if key == "CURVE" and self.logfile:
            _ms, z, b, _adc, pa = map(int, data.split(","))
            self.curves.append((z if self.curve_ch == 3 else b * 5000 / 4096, pa))
            self.logfile.write(data + "\n")
            u.lcdNumber_curve_test_di.display(z)
            u.lcdNumber_curve_test_bi.display(round(b * 5000 / 4096))
            return
        if key == "DONE":
            self.end_record()
            if data == "ULNTEST":
                if self.motor_dialog:
                    self.motor_dialog.clear_motion()
                self.log("已发出 8 步相序并关闭励磁。请核对电机实际转动方向。")
                return
        self.log(line)

    def plot(self):
        if self.fast_file and self.state == "MONITOR":
            self.fast_file.flush()
            self.filter_view.draw()
        if self.history and self.ui.checkBox_curve.isChecked():
            for trace, values in zip(self.traces, np.array(self.history).T):
                trace.setData(values)
        if self.active:
            self.preview(self.active)
        if self.curves:
            a = np.array(self.curves)
            (self.di if self.curve_ch == 3 else self.iv).setData(a[:, 0], a[:, 1])

    def preview(self, s):
        if not s or not s.count:
            return
        u = self.ui
        u.progressBar.setValue(100 * s.count // s.total)
        show_z = (
            u.radioButton_lineZ if self.is_line else u.radioButton_scan_z
        ).isChecked()
        key = ("z" if show_z else "error_pA") if s.cc else "current_pA"
        a = s.channels[key]
        data = a.ravel()[: s.count].astype(float)
        if self.is_line:
            u.graphWidget_6.setLabel("left", key)
            self.line.setData(data)
        else:
            gray = np.zeros_like(a, dtype=np.uint8)
            gray.flat[: s.count] = 30 + 225 * (data - data.min()) / max(1, np.ptp(data))
            image = G.QImage(
                gray.data, s.width, s.height, s.width, G.QImage.Format_Grayscale8
            ).copy()
            u.scan_image.setPixmap(
                G.QPixmap.fromImage(image).scaled(
                    u.scan_image.size(), C.Qt.KeepAspectRatio
                )
            )
            u.scan_image.setToolTip(f"{key}   {data.min():.0f} ~ {data.max():.0f}")

    def start_scan(self, is_line):
        u = self.ui
        if self.active:
            return
        if is_line:
            x = u.spinBox_scan_origin_Tx.value()
            y = u.spinBox_scan_origin_Ty.value()
            size = u.spinBox_scan_Ttarget.value()
            coords = [
                x,
                x + size if u.radioButton_X.isChecked() else x,
                y,
                y if u.radioButton_X.isChecked() else y + size,
            ]
            ms = u.spinBox_scan_freq_2.value()
            step = u.spinBox_scan_Tinc.value()
            cc = u.radioButton_lineCC.isChecked()
            filename = u.lineEdit_scan_line_filename
        else:
            x = u.spinBox_scan_origin_x.value()
            y = u.spinBox_scan_origin_y.value()
            size = u.spinBox_scan_size.value()
            mode = u.comboBox_scan_mode.currentIndex()
            xs = [x, x + size]
            ys = [y, y + size]
            if mode & 1:
                xs.reverse()
            if mode & 2:
                ys.reverse()
            coords = xs + ys
            ms = u.spinBox_scan_freq.value()
            step = u.spinBox_scan_inc.value()
            cc = u.radioButton_scan_cc.isChecked()
            filename = u.lineEdit_scan_image_filename
        if cc and self.state != "HOLD":
            self.log("CC 扫描前请先自动进针，等待 HOLD")
            return
        if not cc and self.state == "HOLD":
            if (
                W.QMessageBox.question(
                    self,
                    "恒高扫描",
                    "恒高扫描将暂停 Z 反馈，确认已核实表面起伏和间隙？",
                    W.QMessageBox.Yes | W.QMessageBox.No,
                    W.QMessageBox.No,
                )
                != W.QMessageBox.Yes
            ):
                return
            if self.state != "HOLD":
                return
        try:
            self.folder = directory(BASE, "line" if is_line else "image")
            self.active = Scan(self.folder, self.cfg, coords, step, ms, cc)
            self.last = self.active
            self.is_line = is_line
            filename.setText(self.folder.name)
            u.progressBar.setValue(0)
            self.sync(self.state)
            cmd = self.commands
            cmd.send_to_scan_delay(ms)
            cmd.send_to_scan_x_begin(coords[0])
            cmd.send_to_scan_x_end(coords[1])
            cmd.send_to_scan_y_begin(coords[2])
            cmd.send_to_scan_y_end(coords[3])
            cmd.send_to_scan_inc(step)
            cmd.send_to_scan_ccch_mode(int(cc))
            cmd.send_to_scan_reg(1 if is_line else 2)
        except (OSError, ValueError, SerialException) as e:
            self.log(str(e))
            if self.active:
                self.stop()

    def sweep(self, ch):
        u = self.ui
        if ch == 3:
            end = u.spinBox_curve_distop.value()
            step = u.spinBox_curve_diinc.value()
            ms = u.spinBox_curve_difreq.value()
        else:
            end = round(u.spinBox_curve_bstop.value() * 4096 / 5000)
            step = u.spinBox_curve_binc.value()
            ms = u.spinBox_curve_bfreq.value()
        try:
            self.folder = directory(BASE, "ZI" if ch == 3 else "IV")
            (self.folder / "settings.json").write_text(
                json.dumps(
                    dict(self.cfg, channel=ch, stop_code=end, step=step, dwell_ms=ms),
                    indent=2,
                )
            )
            self.logfile = (self.folder / "curve.csv").open("w", buffering=1)
            self.logfile.write("ms,z,bias_code,adc,current_pA\n")
            self.curves = []
            self.curve_ch = ch
            u.lineEdit_curve_filename.setText(self.folder.name)
            self.send(f"@SWEEP {ch} {end} {step} {ms}")
        except OSError as e:
            self.log(str(e))
