import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "desktop"))
import numpy as np
from PIL import Image
from protocol import DEFAULTS, Scan, frame


def run(*args):
    return subprocess.run(
        [ROOT / "build/sim"],
        input="\n".join(args) + "\n",
        text=True,
        capture_output=True,
        check=True,
    ).stdout.splitlines()


def arm(**updates):
    return frame(DEFAULTS | updates) + "\n@ARM"


def advance(ms):
    return "@PING\n!t400\n" * (ms // 400) + f"@PING\n!t{ms % 400}"


def zero():
    return "@ZERO\n" + advance(3200)


def scan(cc=1, n=60):
    return f"SCXBE32768\nSCXEN{32768 + 10 * (n - 1)}\nSCYBE32768\nSCYEN{32768 + 10 * (n - 1)}\nSCINC00010\nSCDLY00004\nSCCMO{cc:05d}\nSCREG00002"


def test_full_scan(tmp_path):
    frames = run(
        arm(), zero(), "APPRE00001", advance(2200), scan(), advance(160000), "!p"
    )
    assert "STATE=HOLD" in frames
    assert "SCOKO=00000" in frames
    assert frames[-1] == "OUTPUT=32768,32768,32768,0,0"
    out = Scan(tmp_path, DEFAULTS, [32768, 33358, 32768, 33358], 10, 4, True)
    for line in frames:
        if line.startswith(("SCPOX", "SCPOY", "SCCUR", "PIX")):
            out.feed(*line.split("="))
    out.finish(True)
    assert out.count == 3600
    for k, a in out.channels.items():
        assert np.array_equal(np.array(Image.open(tmp_path / (k + ".tif"))), a)
    assert not np.array_equal(out.channels["adc"], out.channels["z"])


@pytest.mark.parametrize(
    "cmd,reason",
    [
        ("!t751", "HEARTBEAT"),
        ("!r0\n!t1", "OVERCURRENT_OR_RAIL"),
        ("!e1\n!t1", "ADC_FRAME"),
        ("!e2\n!t1\n@STOP", "PARK_UNCONFIRMED_RESET"),
        ("!r32768\n" + zero() + "\nAPPRE00001\n" + advance(5100), "APPROACH_LIMIT"),
        ("@SET 3 40000", "COMMAND_OR_RANGE"),
        ("@JOG 1", "STEP_BUDGET"),
        ("x" * 325, "BAD_FRAME"),
        ("!b1\n" + scan(0) + "\n!t400\n!b0", "USB_OVERFLOW"),
    ],
)
def test_fault(cmd, reason):
    lines = run(arm(), cmd, "!p")
    assert "FAULT=" + reason in lines
    assert "OUTPUT=32768,32768,32768,0,0" in lines


def test_step():
    lines = run(arm(driver=1, budget=2), "@JOG 2", "!t55", "!p", "@JOG 1")
    assert "STEPS=2" in lines and "FAULT=STEP_BUDGET" in lines


def test_disconnect():
    assert run(arm(), "@SET 3 32780", "!d", "!p")[-1] == "OUTPUT=32768,32768,32768,0,0"


def test_locked():
    lines = run(frame(DEFAULTS, True), "@ARM", "APPRE00001", scan(0), "!p")
    assert "STATE=READY" not in lines and "STATE=SCAN" not in lines


def test_config():
    for cfg in [
        dict(z_step=-1),
        dict(adc=0),
        dict(trip_pA=20),
        dict(electrode=600),
        dict(r_kohm=0),
        dict(bias_mV=200),
    ]:
        assert "ERR=CONFIG" in run(arm(**cfg))


def test_sweep():
    assert "DONE=CURVE" in run(arm(), "@SWEEP 5 0 4 5", "!t100")


def test_ch():
    lines = run(arm(), scan(0, 3), "!t50")
    assert lines.count("SCOKO=00000") == 1
    assert len([s for s in lines if s.startswith("PIX=")]) == 9


def test_auto_step():
    lines = run(
        arm(driver=1, budget=5, end=32793),
        zero(),
        "@AUTOCOARSE",
        advance(1595),
        "!r32598",
        "!t60",
        "!p",
    )
    assert "STATE=COARSE" in lines and "STATE=HOLD" in lines


def test_stale_arm():
    assert "STATE=READY" not in run(frame(DEFAULTS), "!t2100", "@ARM")


def test_incomplete_packet(tmp_path):
    scan = Scan(tmp_path, DEFAULTS, [32768, 32778, 32768, 32778], 10, 4, True)
    with pytest.raises(ValueError):
        scan.feed("PIX", "1")
    with pytest.raises(ValueError):
        scan.finish(True)
    assert not list(tmp_path.glob("*.tif"))


def test_gpio_driver(tmp_path):
    import os

    binary = tmp_path / "motor"
    subprocess.run(
        [
            os.getenv("CC", "cc"),
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Itests/mock",
            "-Ifirmware",
            "tests/motor_gpio.c",
            "firmware/motor.c",
            "-o",
            binary,
        ],
        cwd=ROOT,
        check=True,
    )
    subprocess.run([binary], check=True)


@pytest.mark.parametrize("steps", [8, -8])
def test_motor_only(steps):
    lines = run(
        "VERSI00000", "!e1", f"@ULNTEST {steps}", "!t450", "@PING", "!t450", "!p", "!m"
    )
    assert "CAP=ULNTEST" in lines and "STATE=ULNTEST" in lines
    assert "DONE=ULNTEST" in lines and "STATE=LOCKED" in lines
    assert f"OUTPUT=32768,32768,32768,0,{steps}" in lines
    assert lines[-1] == "MOTOR=0,0"  # coils off, no analog calls


@pytest.mark.parametrize("interrupt", ["@STOP", "!d", "!t800", "@ARM", frame(DEFAULTS)])
def test_motor_interrupt(interrupt):
    lines = run("@ULNTEST 8", "!t220", interrupt, "!t1200", "!p", "!m")
    assert "DONE=ULNTEST" not in lines
    assert lines[-1] == "MOTOR=0,0"
    assert lines[-2].endswith(",7" if interrupt == "!t800" else ",2")
    if interrupt == "!t800":
        assert "FAULT=HEARTBEAT" in lines


def test_motor_interlocks():
    for setup in [
        frame(DEFAULTS, True),
        frame(DEFAULTS),
        arm(),
        "!e1\n" + frame(DEFAULTS),
    ]:
        assert "STATE=ULNTEST" not in run(setup, "@ULNTEST 8")
    for arg in ["0", "1", "9", "-1000", "8 1"]:
        assert "STATE=ULNTEST" not in run("@ULNTEST " + arg)


@pytest.mark.parametrize("direction", [1, -1])
def test_continuous_motor(direction):
    lines = run(
        "VERSI00000",
        "!e1",
        f"@ULNRUN {direction}",
        *["!t150\n@PING\n@ULNKEEP"] * 10,
        "!p",
        "!m",
        "@STOP",
        "@ULNKEEP",
        "!t500",
        "!p",
        "!m",
    )
    assert "CAP=ULNRUN" in lines and "STATE=ULNRUN" in lines
    assert lines.count(f"OUTPUT=32768,32768,32768,0,{100 * direction}") == 2
    assert "MOTOR=1,0" in lines and lines[-1] == "MOTOR=0,0"
    assert "STATE=LOCKED" in lines


@pytest.mark.parametrize(
    "interrupt", ["!d", "@ULNRUN -1", "@ARM", frame(DEFAULTS), "@ULNTEST 8"]
)
def test_continuous_interrupt(interrupt):
    lines = run("@ULNRUN 1", "!t90", interrupt, "@ULNKEEP", "!t500", "!p", "!m")
    assert lines[-2].endswith(",6")
    assert lines[-1] == "MOTOR=0,0"


def test_hold_timeout_even_with_normal_heartbeat():
    lines = run("@ULNRUN 1", "!t200", "@PING", "!t50", "@ULNKEEP", "!t500", "!p", "!m")
    assert "FAULT=ULN_HOLD_TIMEOUT" in lines and lines[-2].endswith(",16")
    assert lines[-1] == "MOTOR=0,0"
    lines = run("@ULNRUN 1", *["!t100\n@ULNKEEP"] * 8, "!m")
    assert "FAULT=HEARTBEAT" in lines and lines[-1] == "MOTOR=0,0"


def test_continuous_interlocks():
    for setup in [
        frame(DEFAULTS, True),
        frame(DEFAULTS),
        arm(),
        "!e1\n" + frame(DEFAULTS),
    ]:
        assert "STATE=ULNRUN" not in run(setup, "@ULNRUN 1")
    for arg in ["0", "8", "-8", "1 1"]:
        assert "STATE=ULNRUN" not in run("@ULNRUN " + arg)


def test_raw_monitor_only():
    cmd = frame(DEFAULTS, True)
    fast = cmd.replace("@MON", "@RAW")
    lines = run(
        "VERSI00000",
        "!r32769",
        fast,
        "!t9",
        "!r32770",
        "!t11",
        "@STOP",
        cmd,
        "!t50",
        "!p",
    )
    assert "CAP=RAW1K" in lines
    assert [v for v in lines if v.startswith("RAW=")] == [
        "RAW=1," + "8001" * 9 + "8002",
        "RAW=11," + "8002" * 10,
    ]
    assert lines[-1] == "OUTPUT=32768,32768,32768,0,0"
    assert "ERR=CONFIG_FIRST" in run(fast, "@ARM")
    assert not any(v.startswith("RAW=") for v in run(fast, "!t9", arm(), "!t100"))


def test_zero_and_waits():
    lines = run(
        arm(park=32768, end=32760, z_step=50, z_ms=1),
        "!r32736",
        zero(),
        "APPRE00001",
        "!t49",
        "!p",
        "!t1",
        "!p",
        "!r32576",
        "!t49",
        "!p",
        "!t1",
        "!p",
    )
    assert "ZERO=100000,0" in lines
    assert [v for v in lines if v.startswith("OUTPUT=")] == [
        "OUTPUT=32768,32768,32768,66,0"
    ] + ["OUTPUT=32768,32768,32767,66,0"] * 3
    assert "STATE=HOLD" in lines
    assert sum(s.startswith("OUTPUT=") for s in lines[: lines.index("STATE=HOLD")]) == 3


@pytest.mark.parametrize(
    "cmd,reason",
    [
        ("APPRE00001", "ZERO_REQUIRED"),
        ("!r32608\n@ZERO\n!t120", "ZERO_LEVEL"),
        ("!r32720\n" + zero(), "ZERO_NOISE"),
        (zero() + "\n@SET 5 60\nAPPRE00001", "ZERO_REQUIRED"),
        (zero() + "\nAPPRE00001\n!g2", "SAMPLE_GAP"),
        (zero() + "\nAPPRE00001\n!t51\n!r24000\n!t1", "OVERCURRENT_OR_RAIL"),
        (zero() + "\nAPPRE00001\n!t51\n!r65535\n!t1", "OVERCURRENT_OR_RAIL"),
        ("@ZERO\n!r0\n!t1", "OVERCURRENT_OR_RAIL"),
        (zero() + "\n!r32608\nAPPRE00001\n!t30", "CONTACT_AT_PARK"),
        (zero() + "\nAPPRE00001\n!t80\n!r32600\n!t20", "UNSTABLE_CURRENT"),
    ],
)
def test_filtered_protection(cmd, reason):
    lines = run(arm(), cmd, "!p")
    assert "FAULT=" + reason in lines
    assert lines[-1] == "OUTPUT=32768,32768,32768,0,0"


def test_no_implicit_motor_and_raw_trip_during_step():
    base = [arm(end=32769, driver=1, budget=50), "!r32768", zero()]
    assert "FAULT=APPROACH_LIMIT" in run(*base, "APPRE00001", "!t200")
    lines = run(*base, "@AUTOCOARSE", "!t239", "!p", "!t1", "!p", "!r0", "!t1", "!m")
    assert "OUTPUT=32768,32768,32768,66,0" in lines
    assert "OUTPUT=32768,32768,32768,66,1" in lines
    assert "FAULT=OVERCURRENT_OR_RAIL" in lines and lines[-1].startswith("MOTOR=0,")


def test_filtered_window_crossing_and_deadline():
    lines = run(
        arm(),
        "!r32768",
        zero(),
        "APPRE00001",
        "!t70",
        "!r32576",
        "!t20",
        "!r32768",
        "!t10",
        "!p",
    )
    assert "FAULT=UNSTABLE_CURRENT" in lines
    assert "FAULT=ZERO_REQUIRED" in run(arm(), zero(), advance(60001), "APPRE00001")
    assert "FAULT=FILTER_HIGH" in run(
        arm(), zero(), "APPRE00001", "!t51", "!r32128", "!t30"
    )
    assert "FAULT=HEARTBEAT" in run(arm(), "@ZERO", "!t751")
    assert "STATE=HOLD" not in run(
        arm(), zero(), "APPRE00001", "!t49", "@STOP", "!t500"
    )


@pytest.mark.parametrize("direction", [1, -1])
def test_fast_boundary(direction):
    lines = run(
        arm(end=32768 + direction * 25),
        "!r32768",
        zero(),
        "@ZFAST 10 23 0",
        "!t49",
        "!p",
        "!t1",
        "!p",
        "!t50",
        "!p",
        "!t50",
        "!p",
        "!t50",
        "!p",
        "!t50",
        "!p",
        "!t50",
    )
    assert [int(s.split(",")[2]) for s in lines if s.startswith("OUTPUT=")] == [
        32768 + direction * n for n in (0, 10, 20, 23, 24, 25)
    ]
    assert f"FINE=BOUNDARY,{32768 + direction * 23}" in lines
    assert "FAULT=APPROACH_LIMIT" in lines


def test_fast_latch():
    lines = run(
        arm(),
        "!r32768",
        zero(),
        "@ZFAST 10 90 0",
        "!t50",
        "!r32720",
        "!t50",
        "!p",
        "!r32768",
        "!t50",
        "!p",
        "!r0",
        "!t1",
        "!p",
    )
    assert "FINE=CURRENT,32778,150" in lines
    assert [int(s.split(",")[2]) for s in lines if s.startswith("OUTPUT=")] == [
        32779,
        32780,
        32768,
    ]
    assert "FAULT=OVERCURRENT_OR_RAIL" in lines


@pytest.mark.parametrize(
    "arg", ["0 90 0", "101 50 0", "10 100 0", "10 9 0", "10 90 2", "10 90"]
)
def test_fast_reject(arg):
    assert "FAULT=FAST_RANGE" in run(arm(), zero(), "@ZFAST " + arg)


def test_fast_motor_no_repeat():
    lines = run(
        arm(end=32773, driver=1, budget=1),
        "!r32768",
        zero(),
        "@ZFAST 4 4 1",
        "!t445",
        "!p",
    )
    assert lines.count("FINE=BOUNDARY,32772") == 1
    assert "OUTPUT=32768,32768,32769,66,1" in lines
