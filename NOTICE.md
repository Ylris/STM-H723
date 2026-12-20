# 来源与许可范围

- desktop/ 基于 [Dimsmary/OpenSTM](https://github.com/Dimsmary/OpenSTM/tree/main/PythonScript)，Copyright © 2023 Ma weilin。随附 [GPLv3 原文](desktop/COPYING)。保留原 GUI_Design.ui、UI.py、资源和 CommandSend，改写窗口控制、串口状态、参数与扫描数据处理，调整启动入口。修改后的桌面程序按上游 GPLv3 条款提供。该程序通过串口与独立固件交互。
- 控制思路参考 [机械小熊猫 red-panda-stm](https://github.com/MechRedPanda/red-panda-stm) 和 Daniel Berard 的对数电流方法。固件独立实现控制算法，未打包小熊猫固件及查找表。OpenSTM 的命令和信号时序用于互操作。
- firmware/st/ 取自 LXB723ZG-P1 的 STM32H723 USB CDC 例程，保留所需的 ST HAL、CMSIS、USB Device Library 及 Cube 生成文件。启动文件、链接脚本和时钟树适配本板。各组件按所附版权和许可分别使用。USB 库受 [SLA0044](firmware/st/Middlewares/ST/STM32_USB_Device_Library/LICENSE.txt) 约束，只用于 ST 器件。另见 [CMSIS](firmware/st/Drivers/CMSIS/LICENSE.txt)、[ST 器件头](firmware/st/Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt)、[HAL](firmware/st/Drivers/STM32H7xx_HAL_Driver/LICENSE.txt)。桌面 GPL 不适用于固件及 ST 库。
- 器件资料见 [TI ADS8685](https://www.ti.com/lit/ds/symlink/ads8685.pdf) 和 [ADI AD5761R / AD5721R](https://www.analog.com/media/en/technical-documentation/data-sheets/ad5761r_5721r.pdf)。
