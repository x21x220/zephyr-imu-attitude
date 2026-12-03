# Zephyr 六轴姿态仪 v1.1

NUCLEO-F446RE 以 I²C 400 kHz 采集 LSM6DSV16X 的六轴数据。FIFO 达到水位后，INT1 唤醒 Sensor 线程。Sensor 按采样时隙组合数据，经 RingBuf 送入 Fusion。Fusion 在 STM32 上运行 Madgwick，再通过 MsgQ 让 Output 输出姿态、事件和统计。电脑通过板载 ST-LINK 的虚拟串口绘图。

## IMU 接线

断电后接线。实测黑色模块的电源针标为 `3V3–5V`，本项目接 Nucleo 的 3.3 V。以模块背面的长排为准，从 GND 端数第 7 针是 INT1。

| IMU 模块 | Nucleo 正面内侧插座 |
|---|---|
| 3V3–5V | 3V3 |
| GND | GND |
| SCL | D15 / PB8 |
| SDA | D14 / PB9 |
| INT1 | D2 / PA10 |

如果模块已经给 CS 和 AD0 上下拉，以上五根线即可。若 CS 悬空，把它接 3.3 V 以选择 I²C。若 AD0 悬空，把它接 GND 选择地址 0x6A。固件探测 0x6A 和 0x6B。若模块没有 SDA/SCL 上拉，按模块电路补上到 I/O 电源的上拉。

## 构建与烧录

`firmware/` 目录中的预编译固件随项目 ZIP 提供。使用源码仓库时，也可按下文构建固件。

- `firmware/nucleo-f446re-imu.hex` 读取真实的 LSM6DSV16X。
- `firmware/nucleo-f446re-imu.bin` 可复制到板载 `STLINKV2-1` 虚拟磁盘烧录真实 IMU 固件。
- `firmware/nucleo-f446re-mock.hex` 在开发板上生成模拟六轴数据。

在已安装 Zephyr SDK 的 Zephyr **v4.4.0** 工作区终端运行。把命令中的项目目录替换为本 README 所在目录。

首次搭建时，在 Windows 上按入门说明安装 west 和 Zephyr SDK **1.0.1** 的 ARM 工具链，再用以下命令创建工作区。 [Zephyr 4.4.0 入门说明](https://github.com/zephyrproject-rtos/zephyr/blob/v4.4.0/doc/develop/getting_started/index.rst)

    west init -m https://github.com/zephyrproject-rtos/zephyr --mr v4.4.0 zephyr-ws
    cd zephyr-ws
    west update cmsis cmsis_6 hal_stm32

    west build -b nucleo_f446re -d build-real 路径\zephyr-imu-attitude
    west flash -d build-real

Windows 上默认烧录工具是 STM32CubeProgrammer。已安装 OpenOCD 的环境也可以执行 `west flash -d build-real -r openocd`。预编译固件可在 STM32CubeProgrammer 中通过 ST-LINK 打开并烧录 `.hex`。烧录后复位，并让 IMU 静置至少一秒以估计陀螺仪零偏。

模拟版固件重复生成约 10 秒的动作，依次静止、横滚到 90°、保持、回正。它运行在同一块开发板上，并走同一条 RingBuf、融合、MsgQ 和串口链路。

    west build -b nucleo_f446re -d build-mock 路径\zephyr-imu-attitude -- -DEXTRA_CONF_FILE=mock.conf
    west flash -d build-mock

## Windows 实时曲线

进入项目目录。把示例里的 COM5 替换为设备管理器中 ST-LINK 的端口号。

    python -m pip install -r tools\requirements.txt
    python tools\plot_serial.py --port COM5 --csv pose.csv

窗口中的 **imu status** 按钮查询板子状态。手持 IMU 绕 X 轴缓慢转动，观察横滚曲线。偏航是相对启动朝向，会随时间漂移。只预览电脑端窗口时，可执行 `python tools\plot_serial.py --demo` 播放本地参考曲线。

串口设为 115200、8N1。同一 COM 口应由绘图程序或串口终端其中之一打开。

### 回放实测数据

Windows 安装 Python 后，双击 `replay_demo.pyw` 可打开随项目附送的实测曲线。用窗口上方的下拉框选择 X 轴或 Y 轴，可暂停、继续或从头播放。回放按 CSV 内的相对时间推进，可离线演示。

在项目目录中也可以指定上位机之前保存的 CSV。`--replay` 支持项目演示文件的 `test_axis` 分段和串口采集文件的 `session` 分段。

    python tools\plot_serial.py --replay nucleo-imu-demo.csv
    python tools\plot_serial.py --replay pose.csv

### 串口格式

| 记录 | 字段顺序 |
|---|---|
| DATA | 样本序号、横滚、俯仰、偏航，角度单位为毫度 |
| EVENT | 事件名、附加数值 |
| STATS | 当前样本率、累计完整样本、INT1 次数、等待 INT1 超时次数、FIFO 溢出、FIFO 时隙丢失、I²C 错误、RingBuf 丢帧、MsgQ 丢消息 |
| STATUS | 模式、状态、I²C 地址、WHO_AM_I、配置采样率、FIFO 水位 |

## 真实硬件联调

1. `imu status` 应显示地址 `0x6a` 或 `0x6b`，`whoami=0x70`，静置后状态从 `keep_still` 转为 `running`。
2. 样本率应在 120 Hz 附近，INT1 计数持续增加，超时计数正常保持为零。若有数据但 INT1 计数为零，检查 D2 到 INT1 的连线。超时后固件会主动读 FIFO，便于识别这个问题。
3. 绕 X 轴做约 90° 翻转，观察横滚曲线。再静置运行一分钟，查看 FIFO 溢出、RingBuf 丢帧和 MsgQ 丢消息三项是否保持为零。

## 实机演示记录

真实模式读到 I²C 地址 `0x6B` 和 `WHO_AM_I = 0x70`。一次连续 84 秒的记录中，实际采样约 118 Hz，INT1 增加 1,239 次，I²C 错误、FIFO 溢出、RingBuf 丢帧和 MsgQ 丢消息均为零。后续操作中出现一次 I²C 读错误，固件重新初始化后恢复采样。

v1.0 烧录后完成实机复验。连续 60 秒内读取 7,072 组完整六轴样本，平均采样率约 117.9 Hz，INT1 增加 884 次。I²C 错误、INT1 超时、FIFO 溢出、FIFO 时隙丢失、RingBuf 丢帧和 MsgQ 丢消息均为零。COM7 上的 `imu status` 和实时姿态窗均有实机输出。

| 手动动作 | 主观察量 | 起始读数 | 峰值 | 放回后读数 |
|---|---|---:|---:|---:|
| 绕 X 轴翻转 | 横滚 | 4.7° | 89.1° | 4.1° |
| 绕 Y 轴倾斜 | 俯仰 | 7.6° | 55.6° | 16.7° |

[两段实测串口数据](nucleo-imu-demo.csv)共 400 帧。每段的相对时间从零开始，按样本序号和 120 Hz 配置值换算。手动动作验证了轴向和响应。俯仰放回后的读数与起始值相差 9.1°，量化回位误差需要固定治具与角度基准。

## RTOS 压力验收

压力配置在 Cortex-M4 的 QEMU 环境中运行模拟采集，并两次暂停 Fusion 线程，每次 1.5 秒。验收程序检查暂停期间 Sensor 样本计数持续增加、每次积压都有 `RING_FULL` 和 `SAMPLE_GAP`、RingBuf 丢帧总数与缺失样本数一致，以及恢复后 UART 继续输出姿态。

本次运行中两次积压各丢 49 帧。两次都记录了 RingBuf 填满和样本序号断档事件，MsgQ 丢消息计数为零，姿态输出恢复。

在 Zephyr 工作区构建压力版，再用 Python 运行验收脚本。将命令中的三个路径替换为本机的项目目录、QEMU 可执行文件和 ELF。

    west build -b mps2/an386 -d build-stress 路径\zephyr-imu-attitude -- -DEXTRA_CONF_FILE=tests/fusion-stress.conf
    python 路径\zephyr-imu-attitude\tests\check_fusion_stress.py 路径\qemu-system-arm.exe build-stress\zephyr\zephyr.elf

[Nucleo 用户手册](https://www.st.com/resource/en/user_manual/um1724-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf) · [LSM6DSV16X 数据手册](https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf) · [ST FIFO 应用笔记](https://www.st.com/resource/en/application_note/DM00851721.pdf) · [Madgwick 原始报告](https://x-io.co.uk/downloads/madgwick_internal_report.pdf)
