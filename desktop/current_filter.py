"""Read-only current diagnostics. No commands or changes to the feedback loop."""

from collections import deque

import numpy as np
import pyqtgraph as pg
from protocol import SPANS
from PyQt5 import QtWidgets as W


class CurrentStream:
    def __init__(self, cfg, window=20):
        self.scale = SPANS[cfg["adc"]] * 1e6 / 65536 / cfg["r_kohm"]
        self.zero = cfg["zero"]
        self.target = cfg["target_pA"]
        self.next_ms = None
        self.gaps = 0
        self.reset(window)

    def reset(self, window):
        self.window = window
        self.queue = deque(maxlen=window)
        self.history = deque(maxlen=2000)
        self.clear_zero()

    def clear_zero(self):
        self.offset = None
        self.capture = None

    def begin_zero(self):
        self.clear_zero()
        self.queue.clear()
        self.capture = []

    def block(self, data):
        stamp, payload = data.split(",")
        start = int(stamp)
        if len(payload) != 40 or not 0 <= start < 2**32:
            raise ValueError("高速采集帧损坏")
        if self.next_ms is not None and self.next_ms != start:
            self.gaps += 1
            self.reset(self.window)
        self.next_ms = (start + 10) % 2**32
        rows = []
        for i in range(10):
            code = int(payload[i * 4 : i * 4 + 4], 16)
            pa = (code - self.zero) * self.scale
            rail = code <= 1 or code >= 65534
            if rail:
                self.queue.clear()
                self.clear_zero()
            else:
                self.queue.append(pa)
            avg = adjusted = None
            if len(self.queue) == self.window:
                avg = sum(self.queue) / self.window
                if self.capture is not None:
                    self.capture.append(avg)
                    if len(self.capture) == 3000:
                        self.offset = sum(self.capture) / len(self.capture)
                        self.capture = None
                adjusted = avg - (self.offset or 0)
            self.history.append(
                (
                    pa,
                    avg if avg is not None else np.nan,
                    rail,
                    adjusted if adjusted is not None else np.nan,
                )
            )
            rows.append(
                (
                    (start + i) % 2**32,
                    code,
                    pa,
                    self.window,
                    avg,
                    self.offset,
                    adjusted,
                    int(rail),
                )
            )
        return rows


def spectrum(raw):
    window = np.hanning(len(raw))
    amp = 2 * np.abs(np.fft.rfft((raw - raw.mean()) * window)) / window.sum()
    return np.fft.rfftfreq(len(raw), 0.001), amp


class FilterView(W.QDialog):
    def __init__(self, owner):
        super().__init__(owner)
        self.setWindowTitle("电流滤波  /  只读监视")
        self.resize(780, 600)
        layout = W.QVBoxLayout(self)
        layout.addWidget(
            W.QLabel(
                "每秒 1000 点    ·    先做滑动平均，再扣固定零点    ·    仅影响本窗口和导出数据"
            )
        )
        row = W.QHBoxLayout()
        self.width = W.QComboBox()
        for n in (20, 40, 100, 200):
            self.width.addItem(f"{n} ms 平均", n)
        row.addWidget(self.width)
        self.safe = W.QCheckBox("已确认针尖远离，输入为零电流")
        row.addWidget(self.safe)
        self.take = W.QPushButton("采零 3 秒")
        self.clear = W.QPushButton("清除零点")
        for b in (self.take, self.clear):
            b.setAutoDefault(False)
            row.addWidget(b)
        layout.addLayout(row)
        self.info = W.QLabel()
        layout.addWidget(self.info)
        self.graph = pg.PlotWidget(background="#101b2a")
        self.graph.setLabel("left", "电流 (pA)")
        self.graph.getAxis("left").setWidth(86)
        self.graph.setLabel("bottom", "时间", units="s")
        self.graph.setTitle(
            "<span style='color:#ffb455'>原始电流</span>　 <span style='color:#47e5cb'>滤波后（已采零时扣零）</span>",
            size="11pt",
        )
        self.raw = self.graph.plot(pen="#ffb455", name="原始")
        self.result = self.graph.plot(
            pen=pg.mkPen("#47e5cb", width=2), name="滤波后（已采零时扣零）"
        )
        layout.addWidget(self.graph, 3)
        self.stats = W.QLabel()
        layout.addWidget(self.stats)
        self.fft = pg.PlotWidget(background="#101b2a")
        self.fft.setLabel("left", "原始幅值 (pA)")
        self.fft.getAxis("left").setWidth(86)
        self.fft.setLabel("bottom", "频率", units="Hz")
        self.fft.setXRange(0, 150, padding=0)
        self.fft.addLine(x=50, pen="#ad7544")
        self.freq = self.fft.plot(pen="#8fbaff")
        layout.addWidget(self.fft, 2)
        self.peak = W.QLabel()
        layout.addWidget(self.peak)
        layout.addWidget(
            W.QLabel(
                "主窗口仍显示原有电流。滤波不改变偏置电压、自动进针、PI 或保护阈值。"
            )
        )
        stop = W.QPushButton("停止采集")
        stop.setAutoDefault(False)
        stop.clicked.connect(owner.stop)
        layout.addWidget(stop)
        self.take.clicked.connect(self.begin)
        self.clear.clicked.connect(self.clear_zero)
        self.width.currentIndexChanged.connect(self.change)
        self.safe.toggled.connect(self.buttons)
        self.stream = None
        self.finish()

    def start(self, cfg):
        self.stream = CurrentStream(cfg, self.width.currentData())
        self.safe.setChecked(False)
        self.draw()

    def finish(self):
        self.stream = None
        self.safe.setChecked(False)
        self.hide()

    def buttons(self):
        s = self.stream
        self.take.setEnabled(
            bool(
                s
                and self.safe.isChecked()
                and s.capture is None
                and len(s.queue) == s.window
            )
        )
        self.clear.setEnabled(
            bool(s and (s.capture is not None or s.offset is not None))
        )

    def change(self):
        if self.stream:
            self.stream.reset(self.width.currentData())
            self.safe.setChecked(False)
            self.draw()

    def begin(self):
        if self.stream and self.safe.isChecked():
            self.stream.begin_zero()
            self.safe.setChecked(False)
            self.draw()

    def clear_zero(self):
        if self.stream:
            self.stream.clear_zero()
            self.draw()

    def draw(self):
        s = self.stream
        if not s or not self.isVisible():
            return
        self.buttons()
        self.freq.clear()
        self.peak.setText("等待连续 2 秒数据计算频谱")
        if not s.history:
            self.raw.clear()
            self.result.clear()
            self.info.setText("等待高速采样")
            self.stats.clear()
            return
        raw, _, rail, adjusted = np.array(s.history).T
        t = (np.arange(len(raw)) + 1 - len(raw)) / 1000
        self.raw.setData(t, raw)
        self.result.setData(t, adjusted, connect="finite")
        status = "未扣零"
        if s.capture is not None:
            status = f"采零中 {len(s.capture) / 1000:.1f} / 3 秒"
        elif s.offset is not None:
            status = f"已扣固定零点 {s.offset:+.1f} pA"
        value = (
            f"{adjusted[-1]:+.1f} pA" if np.isfinite(adjusted[-1]) else "等待完整窗口"
        )
        self.info.setText(
            f"原始 {raw[-1]:+.1f} pA     处理后 {value}     {status}     数据中断 {s.gaps} 次"
        )
        valid = adjusted[np.isfinite(adjusted)]
        noise = f"{valid.std():.1f}" if len(valid) else "—"
        ratio = 100 * np.mean(np.abs(raw) >= s.target)
        self.stats.setText(
            f"标准差   原始 {raw.std():.1f} pA   /   处理后 {noise} pA      原始绝对值 ≥ {s.target} pA 占 {ratio:.1f}%"
        )
        if rail.any():
            self.peak.setText("ADC 饱和，已取消扣零。请检查接线和供电。")
        elif len(raw) == 2000:
            f, a = spectrum(raw)
            self.freq.setData(f, a)
            idx = 2 + np.argmax(a[2:])
            self.peak.setText(
                f"最近 2 秒原始频谱   ·   1–500 Hz 最大峰 {f[idx]:.1f} Hz     50 Hz 幅值 {a[100]:.1f} pA     100 Hz 幅值 {a[200]:.1f} pA"
            )
