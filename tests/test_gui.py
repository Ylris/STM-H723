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
    w.show()
    u = w.ui

    def wait(state):
        for _ in range(170):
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
        w.arm.click()
        wait("READY")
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
