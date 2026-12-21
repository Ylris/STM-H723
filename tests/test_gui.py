"""End-to-end: click actual Qt controls against the native C firmware. No hardware."""

import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

os.environ["QT_QPA_PLATFORM"] = "offscreen"
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "desktop"))
import MainController as gui
import settings
from PyQt5 import QtTest
from PyQt5 import QtWidgets as W


class Sim:
    def __init__(self, *args, **kwargs):
        self.proc = subprocess.Popen(
            [ROOT / "build/sim"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
        )

    def write(self, b):
        return self.proc.stdin.write(b)

    def read(self, _):
        self.write(b"!t15\n!p\n")
        reply = []
        while True:
            line = self.proc.stdout.readline()
            assert line
            if line.startswith(b"OUTPUT="):
                return b"".join(reply)
            reply.append(line)

    def close(self):
        self.proc.stdin.close()
        self.proc.wait(timeout=3)
        self.proc.stdout.close()


def test_gui(monkeypatch, tmp_path):
    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "Serial", Sim)
    monkeypatch.setattr(
        gui, "comports", lambda: [SimpleNamespace(vid=0x483, pid=0x5740, device="SIM")]
    )
    monkeypatch.setattr(W.QMessageBox, "question", lambda *args: W.QMessageBox.Yes)
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.settings.z_direction.setCurrentIndex(2)
    w.show()
    u = w.ui

    def wait(state):
        for _ in range(350):
            QtTest.QTest.qWait(15)
            if w.state == state:
                return
        raise AssertionError(u.textBrowser.toPlainText())

    try:
        u.pushButton_UART_Connect.click()
        wait("LOCKED")
        assert not u.pushButton_approach.isEnabled()
        w.monitor.click()
        wait("MONITOR")
        w.settings.z_direction.setCurrentIndex(1)
        w.arm.click()
        assert w.state == "MONITOR"
        w.settings.z_direction.setCurrentIndex(2)
        w.arm.click()
        wait("READY")
        u.pushButton_approach.click()
        wait("ZEROING")
        wait("READY")
        assert w.zeroed and (w.folder / "zero.json").exists()
        u.pushButton_approach.click()
        wait("HOLD")
        assert u.radioButton_scan_cc.isChecked()
        u.spinBox_scan_size.setValue(40)
        u.comboBox_scan_mode.setCurrentIndex(3)
        u.pushButton_scan_begin.click()
        wait("LOCKED")
        assert w.last.count == 25 and (w.folder / "z.tif").exists()
        w.arm.click()
        wait("READY")
        u.radioButton_lineCH.setChecked(True)
        u.spinBox_scan_Ttarget.setValue(-60)
        u.pushButton_scan_Tbegin.click()
        wait("LOCKED")
        assert w.last.count == 7 and (w.folder / "adc.tif").exists()
        w.arm.click()
        wait("READY")
        u.pushButton_curve_dibegin.click()
        wait("LOCKED")
        assert len(w.curves) == 21
        assert (w.folder / "curve.csv").is_file()
    finally:
        w.close()
        app.processEvents()


def test_detached_motor(monkeypatch, tmp_path):
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "Serial", Sim)
    monkeypatch.setattr(
        gui, "comports", lambda: [SimpleNamespace(vid=0x483, pid=0x5740, device="SIM")]
    )
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.show()
    button = w.settings.motor_test

    from motor_test import MotorTest

    qt = gui.C.Qt
    qtest = QtTest.QTest

    try:
        w.valid = True
        w.sync("LOCKED")
        assert not button.isEnabled()
        w.valid = False
        w.connect_action.click()
        qtest.qWait(150)
        assert w.state == "LOCKED" and button.isEnabled() and w.can_run_motor
        gui.C.QTimer.singleShot(50, lambda: w.motor_dialog.reject())
        button.click()
        assert w.motor_dialog is None and w.state == "LOCKED"

        d = w.motor_dialog = MotorTest(w)
        d.open()
        qtest.qWait(80)
        pos, neg = d.buttons[True, 1], d.buttons[True, -1]
        assert not pos.isEnabled() and not neg.isEnabled()
        d.confirm.click()
        w.can_run_motor = False
        d.refresh()
        assert not pos.isEnabled() and d.buttons[False, 1].isEnabled()
        w.can_run_motor = True
        d.refresh()
        d.buttons[False, 1].click()
        qtest.qWait(150)
        assert w.state == "ULNTEST" and not pos.isEnabled()
        qtest.qWait(1200)
        assert w.state == "LOCKED" and not d.running
        assert w.ui.textBrowser.toPlainText().count("已发出 8 步") == 1

        for b in (pos, neg):
            qtest.mousePress(b, qt.LeftButton)
            qtest.qWait(500)
            assert w.state == "ULNRUN" and d.running, w.ui.textBrowser.toPlainText()
            assert not w.arm.isEnabled() and not w.monitor.isEnabled()
            assert not (neg if b is pos else pos).isEnabled()
            qtest.mouseRelease(b, qt.LeftButton)
            qtest.qWait(100)
            assert w.state == "LOCKED" and not d.timer.isActive()
        qtest.mousePress(pos, qt.LeftButton)
        qtest.qWait(100)
        qtest.keyClick(d, qt.Key_Escape)
        qtest.mouseRelease(pos, qt.LeftButton)
        qtest.qWait(100)
        assert w.state == "LOCKED" and not d.running
        w.disconnect()
        assert not w.can_test_motor and not w.can_run_motor and not button.isEnabled()
    finally:
        w.close()
        app.processEvents()


def test_late_locked_before_config(monkeypatch, tmp_path):
    """A pending @STATUS reply can arrive only after the Yes dialog closes."""
    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "comports", list)
    monkeypatch.setattr(W.QMessageBox, "question", lambda *args: W.QMessageBox.Yes)
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.settings.z_direction.setCurrentIndex(2)
    w.timer.stop()
    w.port = Sim()
    w.valid = True
    w.sync("LOCKED")
    try:
        w.write(b"@STATUS\r\n")
        w.arm.click()
        for _ in range(8):
            w.poll()
        assert w.state == "READY"
        assert w.telemetry and not w.telemetry.closed
        assert w.ui.pushButton_approach.isEnabled()
    finally:
        w.close()
        app.processEvents()


def test_config_cancellation(monkeypatch, tmp_path):
    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "comports", list)
    monkeypatch.setattr(W.QMessageBox, "question", lambda *args: W.QMessageBox.Yes)
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.settings.z_direction.setCurrentIndex(2)
    w.timer.stop()
    w.port = SimpleNamespace(close=lambda: None)
    w.valid = True
    sent = []
    monkeypatch.setattr(w, "write", sent.append)
    try:
        for reason in ("stop", "fault", "timeout", "lock", "early_ack"):
            w.handle("STATE=LOCKED")
            w.arm.click()
            assert w.state == "SYNCING"
            w.handle("STATE=LOCKED")
            w.handle("VERSI=" + gui.VERSION)
            if reason != "early_ack":
                w.handle("STATE=MONITOR")
                assert w.state == "WAIT_CONFIG"
            if reason == "stop":
                w.stop_button.click()
            if reason == "fault":
                w.handle("FAULT=ADC_FRAME")
            if reason == "timeout":
                w.config_deadline = 0
            if reason == "lock":
                w.handle("STATE=LOCKED")
            w.handle("CONFIG=OK")
            assert w.state in ("STOPPING", "FAULT")
            assert not w.ui.pushButton_approach.isEnabled()
            assert b"@ARM\r\n" not in sent
        w.handle("STATE=LOCKED")
        w.arm.click()
        for line in ("VERSI=" + gui.VERSION, "STATE=MONITOR", "CONFIG=OK"):
            w.handle(line)
        assert w.state == "ARMING" and not w.ui.pushButton_approach.isEnabled()
        w.config_deadline = 0
        w.handle("STATE=READY")
        assert w.state == "STOPPING" and sent[-1] == b"@STOP\r\n"
        assert not w.ui.pushButton_approach.isEnabled()
    finally:
        w.close()
        app.processEvents()


def test_unsafe_input_keeps_approach_disabled(monkeypatch, tmp_path):
    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "comports", list)
    monkeypatch.setattr(W.QMessageBox, "question", lambda *args: W.QMessageBox.Yes)
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.settings.z_direction.setCurrentIndex(2)
    w.timer.stop()
    w.port = Sim()
    w.valid = True
    w.sync("LOCKED")
    try:
        w.write(b"!r40993\n")
        w.arm.click()
        for _ in range(8):
            w.poll()
            assert not w.ui.pushButton_approach.isEnabled()
        assert w.state == "FAULT" and "UNSAFE_INPUT" in w.ui.textBrowser.toPlainText()
    finally:
        w.close()
        app.processEvents()


def test_calibration(monkeypatch, tmp_path):
    import pytest
    from calibration import Calibration, limits

    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "Serial", Sim)
    monkeypatch.setattr(
        gui, "comports", lambda: [SimpleNamespace(vid=0x483, pid=0x5740, device="SIM")]
    )
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.show()

    def wait(condition):
        for _ in range(150):
            QtTest.QTest.qWait(15)
            if condition():
                return
        raise AssertionError(w.ui.textBrowser.toPlainText())

    try:
        w.quick_connect()
        wait(lambda: w.state == "LOCKED")
        w.settings.widgets["driver"].setCurrentIndex(1)
        w.settings.widgets["budget"].setValue(2000)
        d = w.bench = Calibration(w)
        d.show()
        d.check.setChecked(True)
        w.port.write(b"!r33000\n")
        d.start.click()
        wait(lambda: w.state == "LOCKED")
        assert not d.running
        w.port.write(b"!r32768\n")
        d.check.setChecked(True)
        d.start.click()
        wait(lambda: w.state == "READY")
        assert not w.ui.pushButton_approach.isEnabled()
        assert not any(w.cfg[k] for k in ("driver", "budget", "xy_limit", "bias_mV"))
        d.levels[1].click()
        w.port.write(b"!r32928\n")
        wait(lambda: d.code == 41 and "32928" in d.readout.text())
        assert "32928" in d.expect.text()
        d.stop.click()
        wait(lambda: w.state == "LOCKED")
        d.tabs.setCurrentIndex(1)
        w.port.write(b"!r32768\n")
        for side, sign in enumerate((1, -1)):
            d.side.setCurrentIndex(side)
            d.span.setValue(12)
            d.step.setValue(10)
            d.check.setChecked(True)
            d.start.click()
            wait(lambda: w.state == "READY")
            out, back = (d.plus, d.minus) if sign > 0 else (d.minus, d.plus)
            assert not back.isEnabled()
            out.click()
            assert not out.isEnabled()
            wait(lambda sign=sign: d.code == 32768 + sign * 10)
            out.click()
            wait(lambda sign=sign: d.code == 32768 + sign * 12)
            assert not out.isEnabled()
            back.click()
            wait(lambda sign=sign: d.code == 32768 + sign * 2)
            d.stop.click()
            wait(lambda: w.state == "LOCKED")
        d.tabs.setCurrentIndex(2)
        c = d.calc
        c.far.setValue(32868)
        c.near.setValue(32768)
        c.travel.setValue(200)
        c.wanted.setValue(101)
        c.apply.click()
        assert w.settings.widgets["end"].value() == 32818
        assert limits(32768, 32868, 200, 101, 0, 50) == (32768, 32818)
        with pytest.raises(ValueError):
            limits(32768, 32868, 200, 101, 1, 50)
        with pytest.raises(ValueError):
            limits(32768, 32868, 200, 201, 0, 100)
        d.tabs.setCurrentIndex(1)
        d.check.setChecked(True)
        d.start.click()
        d.reject()
        wait(lambda: w.state == "LOCKED")
    finally:
        w.close()
        app.processEvents()


def test_monitor_filter(monkeypatch, tmp_path):
    import numpy as np
    from current_filter import spectrum

    monkeypatch.setattr(gui, "BASE", tmp_path)
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "Serial", Sim)
    monkeypatch.setattr(
        gui, "comports", lambda: [SimpleNamespace(vid=0x483, pid=0x5740, device="SIM")]
    )
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.show()
    try:
        w.quick_connect()
        QtTest.QTest.qWait(150)
        w.monitor.click()
        QtTest.QTest.qWait(280)
        d = w.filter_view
        assert d.isVisible() and w.state == "MONITOR"
        s = d.stream
        assert len(s.history) > 20
        d.safe.setChecked(True)
        d.take.click()
        assert s.capture == []
        start = s.next_ms
        for i in range(0, 5200, 10):
            t = np.arange(i, i + 10)
            # 100 pA offset, 1000 pA at 50 Hz, then 500 pA DC signal.
            codes = (
                32768
                - 32
                - np.rint(320 * np.sin(t * np.pi / 10)).astype(int)
                - 160 * (t >= 3100)
            )
            w.handle(f"RAW={start + i}," + "".join(f"{val:04X}" for val in codes))
        w.plot()
        assert s.offset == 100 and s.history[-1][1] - s.offset == 500
        raw = np.array(s.history)[:, 0]
        f, a = spectrum(raw)
        assert f[a.argmax()] == 50 and abs(a.max() - 1000) < 1
        assert "50.0 Hz" in d.peak.text()
        w.handle(f"RAW={s.next_ms + 1}," + "8000" * 10)
        assert s.offset is None and s.gaps == 1 and len(s.history) == 10
        w.stop()
        QtTest.QTest.qWait(100)
        assert not d.isVisible()
        assert ",100.0,500.0,0" in (w.folder / "current_1k.csv").read_text()
    finally:
        w.close()
        app.processEvents()


def test_fast_selection(monkeypatch, tmp_path):
    monkeypatch.setattr(settings, "PREFS", tmp_path / "no-prefs")
    monkeypatch.setattr(gui, "comports", list)
    monkeypatch.setattr(W.QMessageBox, "question", lambda *args: W.QMessageBox.Yes)
    app = W.QApplication.instance() or W.QApplication([])
    w = gui.MainWindowController()
    w.timer.stop()
    w.valid = True
    w.can_zero = w.can_fast = True
    w.cfg = w.settings.values()
    w.sync("LOCKED")
    w.settings.z_direction.setCurrentIndex(2)
    sent = []
    monkeypatch.setattr(w, "send", sent.append)
    w.settings.fast_span.setValue(90)
    w.settings.fast_step.setValue(10)
    w.sync("READY")
    w.zeroed = True
    w.auto_approach()
    assert sent == ["@ZFAST 10 90 0"]
    w.sync("FAULT")
    assert w.settings.fast_span.value() == 0
    w.close()
    app.processEvents()
