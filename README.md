# STM-H723

适用于 LXB723ZG-P1（STM32H723ZGT6）和本组改版模拟控制板的扫描隧道显微镜软件。电脑端沿用 OpenSTM 的 Qt 窗口和扫描命令，实时采集、进针、对数 PI 和保护在控制板上运行。

**第一次用请先读 [打开程序与 ADC 零点测试](docs/ADC.md)。** 固件启动不初始化 DAC 和电机。连接只查询版本并请求锁定。ADC 监视与输出使能分开，勿用未知极性、行程及接线试针。

## 启动

- Mac 可直接打开本地打包的 OpenSTM-H723.app，或双击仓库内的「启动OpenSTM.command」。后者需要已有的 .venv 或安装 [uv](https://docs.astral.sh/uv/)。
- macOS 或 Windows 源码运行可用 Python 3.11。在仓库根目录执行以下命令。

```sh
python -m pip install -r requirements.txt
python desktop/main.py
```

点击连接，核对 H723-STM-1 和 LOCKED。原版上位机与早期模拟固件不能单独代替这一对程序。数据目录为用户主目录下的 STM-H723-Data/runs。参数保存在用户主目录的 .stm-h723.local.json。

## 操作顺序

**28BYJ-48 / ULN2003** 的接线见 [一页飞线表](docs/ULN2003.pdf) 和 [隔离要求](docs/HARDWARE.md)。独立空载试转仅在电机已与机构脱开、模拟侧断电时使用。连接后等 LOCKED，点「联调参数 → ULN2003 空载试转」。勾选脱开确认后按住正序或反序匀速转动，松开停止，按 Esc 退出。也可点一次走 8 步。旧版固件仅有 CAP=ULNTEST 时只能走 8 步。无需为此点击「启用输出」。

1. **采集监视**。先验证已知电压、零点、TIA 极性，再检查电流读数。LIVE 为约 20 Hz 抽取记录，不用于估计高频噪声。
2. **联调参数**。核实 Z 退针位置、靠近端点、偏置、叠加后的电极电压限幅、过流阈值、TIA 跨阻和方向。保持步进驱动关闭，直到型号、接线、方向、断使能后机械自锁均确认。详见 [硬件和参数依据](docs/HARDWARE.md)。
3. **启用输出**。仅在针尖远离、负载和限位确认后操作。会复位所用 DAC、归中 X/Y、写入退针位置、施加偏置。READY 后可以使用 Manual Control 按 SET 写单通道、Curve Test 做 Z–I 或 I–V，或在假负载下走 CH 扫描。手动 SET 直接跳到选定码，不能用来盲找针。I–V 从当前偏置开始，限于正电压。曲线测试完成会锁定。
4. **主控采零和自动进针**。在「联调参数」底部选择实测方向，增码后退要求退针码大于靠近码，反之亦然。方向和端点未经实测时请停留在监视。启用输出后，确认针尖远离、TIA 输入有效、实际退针余量足够，点「主控采零」。约 3.12 秒后回到 READY，60 秒内另点「自动进针」。默认只动 Z，每次 1 码（可选[分段进针](docs/PROTOCOL.md#可选分段进针)，仅用于实测有余量的初段），至少静置 10 ms，再比较两个完整的 20 ms 窗口。到端点仍未达到目标会停机退回。只有验证退针行程、最坏单步位移、断励磁自锁及余量后才能勾选自动粗进，启动时另行确认。没有机械限位或位置传感器。保护无法防止单步撞针。详见[主控判断和停顿](docs/PROTOCOL.md#主控采零和运动时序)。
5. **Line Scan / Image Scan**。恒流须先等 HOLD。CH 暂停 Z 反馈，先用假负载测试。跨度用 DAC 码，点数为跨度除以步长再加一。建议先一条短线，再小范围面扫。Delay 是每点最低停留毫秒数。扫描结束自动发退针和锁定命令。Esc 或顶部红色按钮可请求停止。保护只在系统有电、固件正常执行、接线正确时有效，必须保留独立硬件断能和手动退针手段。
6. **数据目录**。监视与控制目录有 live.csv。扫描目录有 scan.json、pixels.csv、adc.tif、z.tif、current_pA.tif、error_pA.tif。图按采集顺序排列，翻转扫描时按 CSV 坐标复原。中断保留部分记录。原始 Z 是 DAC 码，尚未转换为纳米。曲线测试有独立 curve.csv。

## 构建与验证

| 入口 | 用途 |
|---|---|
| firmware/ | 控制逻辑、H7 SPI、ADS8685、USB CDC、可选步进驱动和必要的 ST 源码 |
| desktop/ | OpenSTM Qt 窗口、参数、通信、扫描导出 |
| images/STM-H723.bin | 已上板镜像，可用 SHA256SUMS 校验 |
| tests/ | 原生 C 模拟器、ADC 帧测试和 GUI 回归 |
| [通信与保护](docs/PROTOCOL.md) | 字段、时序、停止与故障行为 |

```sh
# 本机 C 编译器和 Python 3.11。Mac 如默认 Xcode 尚未配置，可先设置 DEVELOPER_DIR=/Library/Developer/CommandLineTools
python -m pip install -r requirements.txt pytest
python build.py --sim
python -m pytest -q
# H723 需要 Arm GNU Toolchain（验证版本 12.3.Rel1，含 newlib-nano）
python build.py
```

可通过 ARM_GCC_PREFIX 指向完整工具链前缀。脚本优先使用本机 PlatformIO 的 Arm 工具链，其次从 PATH 查找。编译不会操作设备。macOS 下安装 uv 后可用 ./package-mac.sh 打包至 build/dist。Windows 上位机未做实机验证。

重新烧录仅适用于相同硬件，先断开执行器和偏置，保留 USB。按住 BOOT0 点按 RST 再松 BOOT0，执行 dfu-util -l 核对序列号和 Internal Flash。用 dfu-util 的 -S 选择该设备，-a 0 选择内部 Flash，先双读备份 0x08000000 起始的 1048576 字节并比较，再写入镜像。读回验证后正常复位，核对版本。勿使用整片擦除或改写选项字节。

## 实测范围

早期版本已在一块 H723 上烧录并核对 Flash，USB 和 GUI 握手、LOCKED 状态及 ADC 连续回传通过。实机已验证 8 步空载转动。连续试转版已烧录并回读核对，主控返回 CAP=ULNRUN 和 LOCKED，连续运动及停止逻辑已做离线测试，尚待空载实测。合成表面测试覆盖恒流扫描和文件还原。真实 ADC 标定、带载电机动作、进退针、反馈稳定性和真实样品成像尚待现场验证。

来源和许可见 [NOTICE](NOTICE.md)。仓库不包含个人设备备份、课程报告、原始硬件工程和实验照片。
