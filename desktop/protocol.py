"""USB frames, validated scan coordinates and physical channels for OpenSTM."""

import csv
import json
from datetime import datetime
from pathlib import Path

import numpy as np
from PIL import Image

VERSION = "H723-STM-1"
# Names in firmware wire order. Kp/Ki in millionths of a DAC code per log-table unit.
DEFAULTS = dict(
    adc=1,
    zero=32768,
    r_kohm=-100000,
    target_pA=500,
    trip_pA=25000,
    bias_mV=80,
    bias_max_mV=100,
    park=32768,
    end=32868,
    xy_limit=600,
    electrode=750,
    z_step=1,
    kp=100,
    ki=100,
    alpha=500,
    z_ms=2,
    driver=0,
    pin1=56,
    pin2=57,
    pin3=58,
    pin4=59,
    direction=1,
    budget=0,
    period=15,
)
SPANS = (0, 20480, 12288, 10240, 5120)


def frame(cfg, monitor=False):
    return (
        ("@MON" if monitor else "@CFG") + " " + " ".join(str(cfg[k]) for k in DEFAULTS)
    )


def directory(base, kind):
    folder = Path(base) / (datetime.now().strftime("%Y%m%d-%H%M%S-%f") + "-" + kind)
    folder.mkdir(parents=True)
    return folder


class Scan:
    def __init__(self, folder, cfg, coords, step, ms, cc):
        self.folder = folder
        self.cc = cc
        self.parts = []
        self.count = 0
        self.x0, x1, self.y0, y1 = coords
        self.dx = step if x1 >= self.x0 else -step
        self.dy = step if y1 >= self.y0 else -step
        if (
            min(coords) < 0
            or max(coords) > 65535
            or step <= 0
            or (x1 - self.x0) % step
            or (y1 - self.y0) % step
        ):
            raise ValueError("端点越界或跨度不能被步长整除")
        self.width = (x1 - self.x0) // self.dx + 1
        self.height = (y1 - self.y0) // self.dy + 1
        if (
            max(self.width, self.height) > 1024
            or max(abs(v - 32768) for v in coords) > cfg["xy_limit"]
        ):
            raise ValueError("超过 XY 限位或单轴超过 1024 点")
        self.total = self.width * self.height
        self.channels = {
            k: np.zeros((self.height, self.width), dtype=t)
            for k, t in [
                ("adc", "uint16"),
                ("z", "uint16"),
                ("current_pA", "int32"),
                ("error_pA", "int32"),
            ]
        }
        self.meta = dict(
            firmware=VERSION,
            settings=cfg,
            endpoints=coords,
            step=step,
            dwell_ms=ms,
            mode="CC" if cc else "CH",
            shape=[self.height, self.width],
        )
        self.file = (folder / "pixels.csv").open("w", newline="", encoding="utf8")
        self.csv = csv.writer(self.file)
        self.csv.writerow(
            "row col x y ms z adc current_pA filtered_pA error_pA".split()
        )
        self.mark("partial")

    def mark(self, status):
        (self.folder / "scan.json").write_text(
            json.dumps(dict(self.meta, status=status, received=self.count), indent=2)
        )

    def feed(self, key, data):
        if (
            self.count >= self.total
            or key != ("SCPOX", "SCPOY", "SCCUR", "PIX")[len(self.parts)]
        ):
            raise ValueError("像素字段次序错误")
        if key != "PIX":
            self.parts.append(int(data))
            return
        x, y, channel = self.parts
        self.parts = []
        ms, z, adc, pa, filt, err = map(int, data.split(","))
        row, col = divmod(self.count, self.width)
        if (
            (x, y) != (self.x0 + col * self.dx, self.y0 + row * self.dy)
            or channel != (z if self.cc else adc)
            or not (0 <= adc <= 65535 and 0 <= z <= 65535)
        ):
            raise ValueError("坐标或通道不一致")
        for array, val in zip(self.channels.values(), (adc, z, pa, err)):
            array[row, col] = val
        self.csv.writerow((row, col, x, y, ms, z, adc, pa, filt, err))
        self.count += 1
        if col == self.width - 1:
            self.file.flush()

    def finish(self, ok):
        self.file.close()
        if not ok:
            self.mark("partial")
            return
        if self.count != self.total or self.parts:
            self.mark("partial")
            raise ValueError("点数不完整，保留原始记录")
        for key, array in self.channels.items():
            Image.fromarray(array).save(self.folder / (key + ".tif"))
        self.mark("complete")
