"""Detached-load tests using the existing, interlocked H723 protocol."""

import time
from collections import deque

from protocol import DEFAULTS
from PyQt5 import QtWidgets as W

ZERO = 32768


def spin(low, high, value, suffix=""):
    w = W.QSpinBox()
    w.setRange(low, high)
    w.setValue(value)
    w.setSuffix(suffix)
    return w


def button(title, fn):
    w = W.QPushButton(title)
    w.setAutoDefault(False)
    w.clicked.connect(fn)
    return w


def limits(far, near, measured, wanted, xy, cap):
    if far == near or not 0 < wanted <= measured:
        raise ValueError("请输入不同的两端码，使用距离须大于零且不超过实测行程。")
    delta = abs(near - far) * wanted // measured
    if not delta:
        raise ValueError("使用距离不足一个 DAC 码。")
    end = far + (delta if near > far else -delta)
    if max(abs(far - ZERO), abs(end - ZERO)) + xy > cap:
        raise ValueError("Z 偏移加 XY 预留超过电极限幅。请缩小范围，勿盲目提高限幅。")
    return far, end


class Calculator(W.QWidget):
    def __init__(self, settings):
        super().__init__()
        self.fields = settings.widgets
        f = W.QFormLayout(self)
        f.addRow(
            W.QLabel(
                "离线换算  ·  从实测远端起算，按比例向下取整。\n请用同一方向、相同等待时间测量，留出回差和漂移余量。"
            )
        )
        self.far = spin(1, 65535, ZERO)
        self.near = spin(1, 65535, ZERO)
        self.travel = spin(0, 10000000, 0, " nm")
        self.wanted = spin(0, 10000000, 0, " nm")
        for title, w in zip(
            (
                "实测远端码（退针）",
                "实测近端码（靠近）",
                "两点间实测行程",
                "计划使用距离",
            ),
            (self.far, self.near, self.travel, self.wanted),
        ):
            f.addRow(title, w)
            w.valueChanged.connect(self.preview)
        self.result = W.QLabel()
        self.apply = button("仅填入联调参数的两个 Z 码", self.fill)
        f.addRow(self.result)
        f.addRow(self.apply)
        f.addRow(
            W.QLabel(
                "不发送指令、不自动保存。1 µm = 1000 nm。\n估算仅适用于这段行程，不能测出针尖到样品的间隙。"
            )
        )
        self.preview()

    def preview(self):
        try:
            pair = limits(
                self.far.value(),
                self.near.value(),
                self.travel.value(),
                self.wanted.value(),
                self.fields["xy_limit"].value(),
                self.fields["electrode"].value(),
            )
        except ValueError as e:
            self.result.setText(str(e))
            self.apply.setEnabled(False)
            return
        self.result.setText(f"Z 退针位置  {pair[0]}     →     Z 靠近端点  {pair[1]}")
        self.apply.setEnabled(True)
        return pair

    def fill(self):
        pair = self.preview()
        if pair:
            for key, value in zip(("park", "end"), pair):
                self.fields[key].setValue(value)
            self.result.setText(self.result.text() + "   ·   已填入，未保存")


class Calibration(W.QDialog):
    def __init__(self, owner):
        super().__init__(owner)
        self.owner = owner
        self.setWindowTitle("台架标定   /   H723")
        self.setMinimumWidth(560)
        self.running = False
        self.warning = ""
        self.pending = None
        self.samples = deque(maxlen=10)
        layout = W.QVBoxLayout(self)
        self.tabs = W.QTabWidget()
        layout.addWidget(self.tabs)
        adc, z = W.QWidget(), W.QWidget()
        self.tabs.addTab(adc, "1   ADC 回接")
        self.tabs.addTab(z, "2   Z 点动")
        self.calc = Calculator(owner.settings)
        self.tabs.addTab(self.calc, "3   限位换算")
        a = W.QVBoxLayout(adc)
        a.addWidget(
            W.QLabel(
                "断电改线  ·  只用模拟控制板，切勿按转接板同名编号接线。\n断开 TIA、样品、压电片和电机。确认无外部电压。\n12Bit-DAC (RF10) → ADC IN (RF6)，信号接信号，共模拟地。\n若测到十几伏，立即停测并检查接线和供电。"
            )
        )
        row = W.QHBoxLayout()
        a.addLayout(row)
        self.levels = []
        for mv in (0, 50, 80):
            b = button(
                f"输出 {mv} mV", lambda _, m=mv: self.issue(5, round(m * 4096 / 5000))
            )
            row.addWidget(b)
            self.levels.append(b)
        self.expect = W.QLabel("等待启用  ·  ±10.24 V 量程，零输入理想码 32768")
        a.addWidget(self.expect)
        a.addWidget(
            W.QLabel(
                "用万用表直流电压档复核 ADC IN 对模拟地。\n回接时只看电压和原始码，主窗口的电流没有物理意义。"
            )
        )
        a.addStretch()
        f = W.QFormLayout(z)
        f.addRow(
            W.QLabel(
                "取走样品，断开电机、偏置负载和 TIA，保留 Z 驱动。\n仅将独立 ADC IN 接模拟地。禁止短接任何输出。\n每次从 32768 向一侧测试，再逐步返回。换侧前先停止。"
            )
        )
        self.side = W.QComboBox()
        self.side.addItems(["增码侧  (+)", "减码侧  (−)"])
        self.direction = W.QComboBox()
        self.direction.addItems(
            ["未确认  ·  仅按码测试", "实测增码后退", "实测增码前进"]
        )
        self.span = spin(0, owner.settings.widgets["electrode"].value(), 0, " 码")
        self.step = spin(1, 100, 1, " 码")
        f.addRow("测试侧", self.side)
        f.addRow("针尖方向", self.direction)
        f.addRow("已核实允许的最大偏移", self.span)
        f.addRow("单击步长", self.step)
        self.position = W.QLabel()
        f.addRow(self.position)
        self.plus = button("", lambda: self.jog(1))
        self.minus = button("", lambda: self.jog(-1))
        f.addRow(self.plus, self.minus)
        f.addRow(W.QLabel("显示的是 DAC 指令，放大级可能反相。无位移传感器。"))
        self.panel = W.QWidget()
        p = W.QVBoxLayout(self.panel)
        self.readout = W.QLabel()
        p.addWidget(self.readout)
        self.check = W.QCheckBox(
            "已按本页隔离接线，确认各 DAC 初始化及停止时直接回零安全"
        )
        p.addWidget(self.check)
        row = W.QHBoxLayout()
        self.start = button("启用本页测试", self.begin)
        self.stop = button("停止并回电气零点   Esc", owner.stop)
        self.stop.setStyleSheet("background:#a62833;color:white;padding:6px")
        row.addWidget(self.start)
        row.addWidget(self.stop)
        p.addLayout(row)
        layout.addWidget(self.panel)
        self.status = W.QLabel()
        layout.addWidget(self.status)
        layout.addWidget(button("关闭", self.reject))
        self.tabs.currentChanged.connect(self.changed)
        self.check.toggled.connect(self.refresh)
        for widget in (self.span, self.step):
            widget.valueChanged.connect(self.refresh)
        for widget in (self.side, self.direction):
            widget.currentIndexChanged.connect(self.refresh)
        self.changed()

    def changed(self):
        self.check.setChecked(False)
        self.warning = ""
        self.panel.setVisible(self.tabs.currentIndex() != 2)
        self.readout.setText("等待采集")
        self.refresh()

    def endpoint(self):
        return ZERO + (-1 if self.side.currentIndex() else 1) * self.span.value()

    def refresh(self):
        o = self.owner
        page = self.tabs.currentIndex()
        if o.state in ("LOCKED", "FAULT", "OFFLINE") and self.running:
            self.running = False
            self.pending = None
            self.check.setChecked(False)
            self.readout.setText("采集已停止，请核实实际输出")
            self.expect.setText("等待启用")
        ready = self.running and o.state == "READY" and self.pending is None
        for i in range(3):
            self.tabs.setTabEnabled(i, not self.running or i == page)
        for w in (self.side, self.direction, self.span, self.check):
            w.setEnabled(not self.running)
        self.start.setEnabled(
            o.valid
            and o.state == "LOCKED"
            and self.check.isChecked()
            and (page == 0 or page == 1 and self.span.value() > 0)
        )
        self.stop.setEnabled(self.running or o.state == "FAULT")
        self.status.setText(
            o.state
            + "   ·   "
            + (
                "检查主窗口日志，核实实物输出"
                if o.state == "FAULT"
                else self.warning
                or (
                    "换线前先停止并断电。"
                    if self.running
                    else "连接后在 LOCKED 启用测试。换线前先停止并断电。"
                )
            )
        )
        for b in self.levels:
            b.setEnabled(ready and page == 0)
        code = self.code if page == 1 and self.running else ZERO
        end = self.endpoint()
        self.position.setText(
            f"指令 {code}  /  {(code - ZERO) * 20000 / 65536:+.3f} mV     端点 {end}  /  {(end - ZERO) * 20000 / 65536:+.3f} mV"
        )
        d = self.direction.currentIndex()
        self.plus.setText(["增码 +", "后退（增码）", "前进（增码）"][d])
        self.minus.setText(["减码 −", "前进（减码）", "后退（减码）"][d])
        self.plus.setEnabled(ready and page == 1 and code < max(end, ZERO))
        self.minus.setEnabled(ready and page == 1 and code > min(end, ZERO))

    def begin(self):
        if not self.start.isEnabled():
            return
        adc = self.tabs.currentIndex() == 0
        end = ZERO + 1 if adc else self.endpoint()
        cfg = dict(
            DEFAULTS,
            bias_mV=0,
            bias_max_mV=80 if adc else 1,
            xy_limit=0,
            end=end,
            electrode=abs(end - ZERO),
        )
        try:
            cfg["trip_pA"] = min(
                cfg["trip_pA"], int(self.owner.ui.lineEdit_crash.text())
            )
            cfg["bias_max_mV"] = min(
                cfg["bias_max_mV"], self.owner.settings.widgets["bias_max_mV"].value()
            )
        except ValueError:
            self.status.setText("请检查过流阈值")
            return
        if cfg["trip_pA"] <= cfg["target_pA"] or adc and cfg["bias_max_mV"] < 80:
            self.status.setText("当前保护值不支持此测试，请使用独立信号源与采集监视。")
            return
        self.code = 0 if adc else ZERO
        self.samples.clear()
        self.warning = ""
        self.baseline_ok = False
        self.running = True
        self.owner.start_config(cfg, False, "adc-loop" if adc else "z-test")
        self.refresh()

    def jog(self, sign):
        lo, hi = sorted((ZERO, self.endpoint()))
        self.issue(3, max(lo, min(hi, self.code + sign * self.step.value())))

    def issue(self, ch, value):
        if not self.running or self.owner.state != "READY" or self.pending is not None:
            return
        self.pending = f"{ch},{value}"
        self.deadline = time.monotonic() + 1
        self.refresh()
        self.owner.send("@SET " + self.pending.replace(",", " "))

    def ack(self, data):
        if self.owner.state != "READY" or not self.running:
            return
        if data != self.pending:
            self.owner.stop()
            return
        self.code = int(data.split(",")[1])
        self.pending = None
        self.samples.clear()
        self.readout.setText("等待新采样")
        self.refresh()

    def sample(self, raw):
        if self.running and self.owner.state == "READY" and self.pending is None:
            self.samples.append(raw)
            mean = sum(self.samples) / len(self.samples)
            self.readout.setText(
                f"ADC {raw}    最近 {len(self.samples)} 点均值 {mean:.1f}    {(mean - ZERO) * 0.3125:+.3f} mV"
            )
            if self.tabs.currentIndex() == 0:
                mv = self.code * 5000 / 4096
                self.expect.setText(
                    f"DAC {self.code}  ·  理论 {mv:.3f} mV   /   ADC 理想码 ≈ {ZERO + mv / 0.3125:.0f}"
                )

    def done(self, result):
        if self.running:
            self.owner.stop()
        super().done(result)
