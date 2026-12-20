"""Build either H723 firmware or a native version of the same controller."""

import os
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from subprocess import run

root = Path(__file__).resolve().parent
os.chdir(root)
fw = Path("firmware")
st = fw / "st"
build = Path("build")
build.mkdir(exist_ok=True)
if "--sim" in sys.argv:
    run(
        [
            os.getenv("CC", "cc"),
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Ifirmware",
            "firmware/control.c",
            "tests/sim.c",
            "-lm",
            "-o",
            str(build / "sim"),
        ],
        check=True,
    )
    run(
        [
            os.getenv("CC", "cc"),
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-Ifirmware",
            "firmware/adc.c",
            "tests/adc_frames.c",
            "-o",
            str(build / "test_adc"),
        ],
        check=True,
    )
    run([build / "test_adc"], check=True)
    sys.exit()
pio = Path.home() / ".platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-"
prefix = os.getenv(
    "ARM_GCC_PREFIX", str(pio) if Path(str(pio) + "gcc").exists() else "arm-none-eabi-"
)
gcc = prefix + "gcc"
flags = ["-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard"]
inc = [fw] + sorted(
    p
    for p in st.rglob("*")
    if p.is_dir() and p.name in ("Inc", "Include", "Legacy", "App", "Target")
)
cflags = [
    "-Os",
    "-std=gnu11",
    "-ffunction-sections",
    "-fdata-sections",
    "-DSTM32H723xx",
    "-DUSER_VECT_TAB_ADDRESS",
    "-DUSE_HAL_DRIVER",
    "-MMD",
    *["-I" + str(p) for p in inc],
]


def compile_source(src):
    obj = build / (src.stem + ".o")
    opts = cflags.copy() if src.suffix == ".c" else []
    if src.parent == fw and opts:
        opts.extend(["-Wall", "-Wextra", "-Werror"])
    run([gcc, *flags, *opts, "-c", src, "-o", obj], check=True)
    return obj


with ThreadPoolExecutor(max_workers=8) as pool:
    objects = list(
        pool.map(compile_source, sorted(fw.rglob("*.c")) + list(fw.glob("*.s")))
    )
elf = build / "STM-H723.elf"
run(
    [
        gcc,
        *flags,
        "--specs=nano.specs",
        "--specs=nosys.specs",
        "-T",
        fw / "stm32h723zg.ld",
        "-Wl,--gc-sections",
        *objects,
        "-lm",
        "-o",
        elf,
    ],
    check=True,
)
run([prefix + "objcopy", "-O", "binary", elf, elf.with_suffix(".bin")], check=True)
run([prefix + "size", elf], check=True)
