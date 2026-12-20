# H723-STM-1 协议

USB CDC 0483:5740，115200 8N1。ASCII，逐行 CR/LF，支持拆包。唯一可省略结尾的是 VERSI00000。控制逻辑在 H723 前台循环按 SysTick 变化采样，目标周期 1 ms，SPI 轮询、USB 中断等会带来抖动。没有硬实时保证。

| 上位机命令 | 行为 |
|---|---|
| VERSI00000、@STATUS | 回报版本、状态 |
| @ULNTEST 8 或 @ULNTEST -8 | 仅支持 CAP=ULNTEST 的固件，从 LOCKED 启动脱离机构的电机试转 |
| @ULNRUN 1 或 @ULNRUN -1 | CAP=ULNRUN，LOCKED 下启动正序或反序连续空载试转，固定 15 ms/整步 |
| @ULNKEEP | 仅在 ULNRUN 期间更新按住信号，单独发送不会启动电机 |
| @MON + 参数 | 设置并读回 ADC 量程及量程标记开关。仅监视 |
| @CFG + 参数 | 校验参数、准备采集，成功回 CONFIG=OK |
| @ARM | 配置确认后 2 秒内有效，重新检查输入并启用 DAC |
| @PING | GUI 每约 180 ms 发送。输出开启后超过 750 ms 无心跳，主控主动停机 |
| @STOP | 请求停止、停电机、退 Z、偏置置零、XY 回中及锁定 |
| @SET 通道 码 | READY 时手动输出。1、2、3 为 X、Y、Z，5 为 12 位偏置 |
| @JOG 有符号步数 | 在 Z 退针位置点动。正数为靠近方向 |
| APPRE00001 | 从 Z 退针位置启动接近。电流达到目标切换 HOLD |
| @SWEEP 通道 终码 步长 延时 | 通道 3 或 5，从当前值逐步扫描。回 CURVE=ms,z,bias_code,adc,pA |
| SCXBE、SCXEN、SCYBE、SCYEN、SCINC、SCDLY、SCCMO | 逐一发送 5 字符命令和 5 位十进制值。坐标含两端，延时单位 ms，模式 0 恒高、1 恒流 |
| SCREG00001、SCREG00002、SCREG00000 | 按已设置的矩形执行线扫或面扫，线扫固定一个轴。0 停止 |

新固件在版本行后声明 CAP=ULNTEST。旧固件缺少此行时，上位机禁用空载试转。试转固定 PD8～PD11、双相整步，正反仅指相序。进入 ULNTEST 后每隔 100 ms 换相一次，共 8 步，末相保持 100 ms 后断励磁，返回 LOCKED 和 DONE=ULNTEST。停止命令、USB 复位、心跳超时（超过 750 ms）或冲突控制命令会中止试转。无 ADC 采样或 DAC 操作，必须物理脱开进针机构并断开模拟供电。整机下使用 @JOG 和自动进针的原有保护。

连续版另发 CAP=ULNRUN。窗口在保持按下时约每 60 ms 发 @ULNKEEP。松手、指针移出、窗口失焦或退出时发 @STOP。主控距最近一次按住信号达到 250 ms 即停机并报告 ULN_HOLD_TIMEOUT，普通 @PING 不可延长这段时间。按住信号也不能替代常规心跳。必须先停才能换向，不会自动重启。

上位机每次提交参数前用 VERSI00000 的回执区分上轮状态查询和新配置。同步期间暂停 @STATUS，心跳继续。仅在本次 @CFG 依次收到 MONITOR 和 CONFIG=OK 后发一次 @ARM，收到 READY 才开放进针按钮。点击停止、故障、回执乱序或等待超过 1.5 秒会取消流程，不自动重试。@MON 只采集。READY 表示主控接受了输出指令，针尖间隙、反馈方向和电流基线仍需独立核实。

@CFG 和 @MON 后依次为空格分隔的整数。顺序与 desktop/protocol.py 的 DEFAULTS 一致。

```
adc zero r_kohm target_pA trip_pA bias_mV bias_max_mV park end xy_limit electrode
z_step kp ki alpha z_ms driver pin1 pin2 pin3 pin4 direction budget period
```

以上实际为一行。adc 为 1、2、3、4，对应双极 ±10.24、6.144、5.12、2.56 V。GPIO 编号为 16 × 端口序号 + 引脚序号，A 为 0。driver 为 0 禁用、1 四输入、2 低有效 EN、3 高有效 EN。方向为 ±1。

ADS8685 采用 32 位帧，0x10 写 0x0100，0x14 写量程。寄存器读数取下一帧高 16 位。每次采集发送两帧 NOP 丢弃旧值，核对第二帧低 16 位的量程标志和填充。过流保护使用未滤波绝对电流。滤波为一阶指数平滑，权重 alpha/1000。反馈使用目标与测量的绝对值在 ADC 码域经 log(1+x) 后的差，按 524287/log(32769) 缩放。PI 以进入 HOLD 的 Z 为基准，步长限幅并抑制积分饱和。连续偏离目标 20% 超过 500 ms 会停止。现场要实测控制周期、延迟、增益和机械响应。

- LIVE=ms,adc,pA,filtered_pA,z,error_pA。未启用输出时 z 为 −1。误差为目标电流减滤波后电流绝对值，和 PI 内部对数误差不同。
- 每像素先回 SCPOX、SCPOY、SCCUR，再回 PIX=ms,z,adc,pA,filtered_pA,error_pA。SCCUR 在 CH 为 ADC，在 CC 为 Z。完成回 SCOKO=00000。上位机校验字段顺序、逐点位置、主通道和总数。
- STATE、ERR、FAULT 分别报告状态、请求错误和保护停机。采样故障、过流、端点越界、步数耗尽、通信拥塞和断连均触发停止请求。若出现 PARK_UNCONFIRMED_RESET，先确认机械安全并断能，检查实际电压与 SPI，排障后再复位。外部 DAC 无电压回读，硬件断电、CPU 停摆或导线断开不能靠软件保证安全。
