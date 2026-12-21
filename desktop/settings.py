"""Apply H723 settings to the original OpenSTM Settings tab."""

import json
from pathlib import Path

from protocol import DEFAULTS
from PyQt5 import QtWidgets as W

PREFS = Path.home() / ".stm-h723.local.json"
BANKS = [0x11F, 0x3C7, 0x1FFF, 0xFFFF, 0xFFE0, 0xFFDF, 0xFF7F]
PINS = {
    f"P{chr(65 + i)}{j}": 16 * i + j
    for i, b in enumerate(BANKS)
    for j in range(16)
    if b & (1 << j)
}
CHOICES = {
    "adc": {"±10.24 V": 1, "±6.144 V": 2, "±5.12 V": 3, "±2.56 V": 4},
    "driver": {
        "关闭 · 手动粗调": 0,
        "ULN2003 四输入": 1,
        "STEP/DIR · EN 低有效": 2,
        "STEP/DIR · EN 高有效": 3,
    },
    "direction": {"正向靠近": 1, "反向靠近": -1},
    **{f"pin{i}": PINS for i in range(1, 5)},
}
GROUPS = [
    (
        "采集与 PI 反馈",
        [
            ("adc", "ADS8685 量程"),
            ("zero", "零输入码", 28672, 36864),
            ("r_kohm", "跨阻 kΩ（含符号）", -1000000, 1000000),
            ("alpha", "常规显示滤波 ×1000", 1, 1000),
            ("kp", "Kp ×10⁶", 0, 1000000),
            ("ki", "Ki ×10⁶ / 次", 1, 1000000),
            ("bias_max_mV", "偏置上限 mV", 1, 4999),
        ],
    ),
    (
        "位移与限位 · DAC 码",
        [
            ("park", "Z 退针位置", 1, 65535),
            ("end", "Z 靠近端点", 1, 65535),
            ("z_step", "曲线步长上限", 1, 100),
            ("z_ms", "Z 静置 ms（至少10）", 10, 1000),
            ("xy_limit", "XY 最大偏移", 0, 32767),
            ("electrode", "电极最大偏移", 1, 32767),
        ],
    ),
    (
        "粗进针 · 外接驱动",
        [
            ("driver", "驱动方式"),
            ("pin1", "IN1 / STEP"),
            ("pin2", "IN2 / DIR"),
            ("pin3", "IN3 / EN"),
            ("pin4", "IN4"),
            ("direction", "靠近方向"),
            ("budget", "每次解锁总步数", 0, 10000),
            ("period", "步间隔 ms", 5, 1000),
        ],
    ),
]


class Settings:
    def __init__(self, u):
        self.u = u
        idx = u.tabWidget.indexOf(u.tab_4)
        u.tabWidget.removeTab(idx)
        self.page = W.QWidget()
        u.tabWidget.addTab(self.page, "Settings · 联调参数")
        grid = W.QGridLayout(self.page)
        self.widgets = {}
        for j, (title, rows) in enumerate(GROUPS):
            box = W.QGroupBox(title)
            form = W.QFormLayout(box)
            form.setFieldGrowthPolicy(W.QFormLayout.AllNonFixedFieldsGrow)
            form.setVerticalSpacing(4)
            grid.addWidget(box, 0, j)
            for key, label, *bounds in rows:
                if bounds:
                    widget = W.QSpinBox()
                    widget.setRange(*bounds)
                else:
                    widget = W.QComboBox()
                    for text, value in CHOICES[key].items():
                        widget.addItem(text, value)
                self.widgets[key] = widget
                form.addRow(label, widget)
        hints = W.QLabel(
            "Z 靠近方向由端点相对退针码的大小决定。1 码 ≈ 0.305 mV，电极限幅须覆盖 |Z 偏移| + XY 偏移。\n"
            "PI 初值来自小熊猫 GUI（0.0001 / 0.0001）。限位与引脚仅为示例。实际接线、极性和退针位置需现场确认。"
        )
        grid.addWidget(hints, 1, 0, 1, 3)
        bar = W.QHBoxLayout()
        grid.addLayout(bar, 2, 0, 1, 3)
        for text, fn in [
            ("OpenSTM · 50×50 / 80 mV", lambda: self.preset(50)),
            ("OpenSTM · 60×60 / 50 mV", lambda: self.preset(60)),
            ("恢复参考值", lambda: self.apply(DEFAULTS)),
            ("保存本机参数", self.save),
        ]:
            button = W.QPushButton(text)
            button.clicked.connect(fn)
            bar.addWidget(button)
        self.motor_test = W.QPushButton("ULN2003 空载试转…")
        self.motor_test.setToolTip(
            "需支持试转的新固件和 LOCKED 状态。固定使用 PD8～PD11。"
        )
        bar.addWidget(self.motor_test)
        guard = W.QHBoxLayout()
        self.z_direction = W.QComboBox()
        self.z_direction.addItems(
            ["请选择实测 Z 方向", "增码后退（退针码较大）", "减码后退（退针码较小）"]
        )
        self.auto_motor = W.QCheckBox("允许电机粗进（已验余量）")
        guard.addWidget(self.z_direction)
        guard.addWidget(self.auto_motor)
        self.fast_span = W.QSpinBox()
        self.fast_span.setRange(0, 65533)
        self.fast_span.setSpecialValueText("关闭")
        self.fast_step = W.QSpinBox()
        self.fast_step.setRange(2, 100)
        self.fast_step.setValue(2)
        self.fast_span.setToolTip(
            "从退针码起算，仅填已验证无接触的初段长度，单位为 DAC 码。电机推进后不重复。"
        )
        self.fast_step.setToolTip(
            "仅用于初段。达到目标电流的 25% 或走完初段后固定 1 码。"
        )
        guard.addWidget(W.QLabel("已验证快进段 / 码"))
        guard.addWidget(self.fast_span)
        guard.addWidget(W.QLabel("快步 / 码"))
        guard.addWidget(self.fast_step)
        for w in (self.widgets["park"], self.widgets["end"], self.z_direction):
            (
                w.valueChanged if isinstance(w, W.QSpinBox) else w.currentIndexChanged
            ).connect(lambda: self.fast_span.setValue(0))
        grid.addLayout(guard, 3, 0, 1, 3)
        self.preset(50)
        self.apply(DEFAULTS)
        if PREFS.exists():
            try:
                obj = json.loads(PREFS.read_text())
                if set(obj) == set(DEFAULTS) and all(
                    type(v) == int and abs(v) <= 1000000 for v in obj.values()
                ):
                    self.apply(obj)
            except (OSError, ValueError, TypeError):
                pass
        self.widgets["driver"].currentIndexChanged.connect(self.sync_motor)
        self.z_direction.currentIndexChanged.connect(
            lambda: self.auto_motor.setChecked(False)
        )
        self.sync_motor()

    def sync_motor(self):
        mode = self.widgets["driver"].currentData()
        self.auto_motor.setChecked(False)
        self.auto_motor.setEnabled(bool(mode))
        for key in ("pin1", "pin2", "pin3", "pin4", "direction", "budget", "period"):
            self.widgets[key].setEnabled(mode != 0 and (key != "pin4" or mode == 1))

    def preset(self, n):
        u = self.u
        u.spinBox_settings_biasVoltage.setValue(80 if n == 50 else 50)
        u.spinBox_scan_size.setValue((n - 1) * 10)
        u.spinBox_scan_inc.setValue(10)
        u.spinBox_scan_origin_x.setValue(32768)
        u.spinBox_scan_origin_y.setValue(32768)
        u.spinBox_scan_freq.setValue(10)

    def apply(self, cfg):
        for k, w in self.widgets.items():
            if k in CHOICES:
                w.setCurrentIndex(w.findData(cfg[k]))
            else:
                w.setValue(cfg[k])
        self.u.lineEdit_approach_setpoint.setText(str(cfg["target_pA"]))
        self.u.lineEdit_crash.setText(str(cfg["trip_pA"]))
        self.u.spinBox_settings_biasVoltage.setValue(cfg["bias_mV"])

    def values(self):
        v = {
            k: (w.currentData() if k in CHOICES else w.value())
            for k, w in self.widgets.items()
        }
        v.update(
            target_pA=int(self.u.lineEdit_approach_setpoint.text()),
            trip_pA=int(self.u.lineEdit_crash.text()),
            bias_mV=self.u.spinBox_settings_biasVoltage.value(),
        )
        if not v["driver"]:
            v["budget"] = 0
        if any(type(x) != int or abs(x) > 1000000 for x in v.values()):
            raise ValueError("请检查所有数值和引脚")
        if not 0 < v["target_pA"] < v["trip_pA"]:
            raise ValueError("过流阈值应大于目标电流，单位 pA")
        if (
            v["end"] == v["park"]
            or max(abs(v[k] - 32768) for k in ("park", "end")) + v["xy_limit"]
            > v["electrode"]
        ):
            raise ValueError("检查 Z 两端点和电极限幅")
        if v["bias_mV"] > v["bias_max_mV"]:
            raise ValueError("偏置超过限幅")
        if v["driver"]:
            n = 4 if v["driver"] == 1 else 3
            if not v["budget"] or len({v[f"pin{i + 1}"] for i in range(n)}) != n:
                raise ValueError("请设置步数上限且避免引脚重复")
        return v

    def save(self):
        try:
            PREFS.write_text(json.dumps(self.values(), indent=2))
            W.QMessageBox.information(
                self.page, "参数已保存", "下次启动自动载入，输出仍会锁定。"
            )
        except (OSError, ValueError) as e:
            W.QMessageBox.warning(self.page, "未保存", str(e))
