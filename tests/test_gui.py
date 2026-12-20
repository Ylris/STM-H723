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
