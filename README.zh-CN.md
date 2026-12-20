<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
基于 ESP32-S3 的单轴 BLDC 夹爪（picker）：FOC 固件、3D 数字孪生上位机、驱动板硬件设计与 3D 结构文件。
</p>

<p align="center">
<a href="README.md">English</a> | <b>简体中文</b>
</p>

---

## 展示

<p align="center">
<img src="images/easypicker-3d-structure.png" alt="EasyPicker 三维结构图" width="720" />
</p>

<p align="center">
  <sub>EasyPicker 三维结构：单轴 BLDC 经齿条-齿轮与微型直线导轨驱动双指夹爪。</sub>
</p>

<p align="center">
  <a href="images/showcase-device-gripper.jpg"><img src="images/showcase-device-gripper.jpg" width="42%" alt="EasyPicker v1.1 夹爪整机" /></a>
  &nbsp;
  <a href="images/showcase-device-prototype.jpg"><img src="images/showcase-device-prototype.jpg" width="42%" alt="EasyPicker v1.1 手持样机" /></a>
  <br />
  <a href="images/showcase-device-open.jpg"><img src="images/showcase-device-open.jpg" width="42%" alt="EasyPicker v1.1 装在机械臂上，夹爪张开" /></a>
  &nbsp;
  <a href="images/showcase-device-closed.jpg"><img src="images/showcase-device-closed.jpg" width="42%" alt="EasyPicker v1.1 装在机械臂上，夹爪闭合" /></a>
</p>

<p align="center">
  <sub>EasyPicker v1.1 实物：夹爪整机、手持样机，以及装在机械臂上张开与闭合的状态。</sub>
</p>

<p align="center">
  演示视频：<a href="https://www.bilibili.com/video/BV1LLU5zuECw">【EasyPicker】给夹爪添加数字孪生</a> &emsp;|&emsp; <a href="https://www.bilibili.com/video/BV1R4C9ziEQw">【EasyPicker】给大家表演一手夹住AirPodsPro充电仓</a>
</p>

## 项目概览

EasyPicker 是一款由单颗 2808 BLDC 电机经齿条-齿轮与微型直线导轨机构驱动的双指夹爪（picker）。本仓库包含 ESP32-S3 固件（ESP-IDF 5.4.1 与
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)）、EasyPicker Twin 上位机，以及硬件与结构设计文件。

- **FOC 驱动**：MP6540GU 三相功率级，电流（iq/id）、速度、位置三环闭环控制。
- **14 位绝对角度**：MT6816 磁编码器，SPI 接口，带奇偶校验。
- **夹爪控制**：回零与行程标定、带力度控制的张开 / 闭合、接触检测、保持与状态遥测。
- **控制接口**：UART0 与 BLE（PIN 锁定）共用一套文本指令（`!` `#` `>`）；CAN（TWAI，1 Mbit/s）走独立的帧协议，与 [Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) 机械臂使用同一套 CAN 总线协议。
- **板载反馈**：24 颗 RGB 灯环、QMI8658 IMU、母线电压与温度监测。
- **上位机**：EasyPicker Twin 提供 3D 孪生、实时遥测与曲线，以及会话录制 / 回放。

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| [`firmware/`](firmware/) | ESP32-S3 的 ESP-IDF 5.4.1 固件 |
| [`desktop/`](desktop/) | EasyPicker Twin 上位机（Tauri 2、TypeScript、Three.js） |
| [`hardware/`](hardware/) | 核心驱动板与 RGB Ring 的 PCB 工程、Gerber 与 3D 视图 |
| [`structure/`](structure/) | 整机结构 STEP 模型 |
| [`docs/`](docs/) | 协议文档：底层调参、夹爪协议、CAN |
| [`scripts/`](scripts/) | 主机侧抓取、扫参与探测脚本 |

## 硬件

| 信号 | 引脚 | 说明 |
| --- | --- | --- |
| PWM A / B / C | IO17 / IO18 / IO21 | MP6540GU，MCPWM |
| nSLEEP / nFAULT | IO47 / IO48 | |
| 相电流 A / B | IO1 / IO2 | ADC1，低边采样电阻，271.2 mV/A |
| 编码器 CS / SCK / MISO / MOSI | IO38 / IO13 / IO12 / IO11 | MT6816，SPI2，mode 3 |
| CAN TX / RX | IO6 / IO7 | TWAI，1 Mbit/s |
| RGB 灯带数据 | IO14 | 24 颗灯环 |
| IMU SDA / SCL | IO4 / IO5 | QMI8658 |
| 母线电压 / NTC | IO8 / IO10 | ADC |
| 节点号拨码 | IO40 / IO41 / IO42 | node = 拨码值 + 1 |

2808 电机：7 对极，24 V 标称供电（母线高于 17 V 才允许运动），电流限幅 1.0 A。

## 快速开始

### 固件

环境要求：ESP-IDF 5.4.1，以及 16 MB flash、8 MB 八线 PSRAM 的 ESP32-S3（N16R8）。

```sh
cd firmware
idf.py set-target esp32s3     # 仅首次需要
idf.py build
idf.py -p PORT flash          # ROM 下载器在 USB Serial/JTAG 口上
```

控制台位于 **UART0**（TX IO43 / RX IO44，115200 8N1），与烧录口不是同一个口；输入 `h` 可列出底层调参指令。
`sdkconfig.defaults` 已设定 16 MB flash、80 MHz 八线 PSRAM 和 1 kHz FreeRTOS 节拍；移动工程目录后需执行一次 `idf.py fullclean`。

首次运行（通过 UART0）：

```text
!CAL        # 标定电角度零点与行程，期间保持夹爪行程内无遮挡
!START      # 使能驱动
>50         # 走到 50% 开度
#STATUS     # 状态、开度、力度、电流、温度、故障码
!STOP       # 停止运动并断开输出级
```

### 上位机

EasyPicker Twin 在 Windows 上通过 BLE 连接。构建环境与使用说明见 [`desktop/README.md`](desktop/README.md)。

## 协议与文档

UART0 与 BLE 共用一套文本指令（`!` 控制、`#` 查询 / 配置、`>` 运动）和同一条 16 深串行命令队列；UART0 同时承载单字母底层调参指令。
CAN 是独立的二进制帧协议。协议文档统一收在 [`docs/`](docs/README.md)。

| 接口 | 传输 | 文档 |
| --- | --- | --- |
| 底层调参 | UART0，单字母指令 | [`docs/serial-commands.md`](docs/serial-commands.md) |
| 夹爪控制 | UART0 或 BLE，`!` `#` `>` 前缀 | [`docs/gripper-protocol.md`](docs/gripper-protocol.md) |
| 现场总线 | CAN（TWAI），1 Mbit/s，11 位标准帧 | [`docs/can-protocol.md`](docs/can-protocol.md) |

CAN 帧协议沿用 [Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) 机械臂的 CAN 总线协议。

BLE 广播名为 `EasyPicker-<MAC 后 3 字节>`，连接后默认锁定，需发送 `!UNLOCK <pin>` 解锁（6 位 PIN 打印在 UART0 启动日志中）；UART0 始终处于解锁状态。

## 固件架构

### 分层

| 层 | 模块 | 职责 |
| --- | --- | --- |
| 业务层 | `picker_gripper` | 夹爪状态机：启动自检、回零与行程标定、带力度控制的张开 / 闭合、接触检测、保持与空闲停泊、过温降额、参数持久化与状态汇总。对下通过 `BoardHooks` 回调访问硬件。 |
| 接入层 | `picker_proto`、`picker_link`、`picker_ble`、`picker_can` | `picker_proto` 解析 `!` `#` `>` 文本并分发控制、查询、运动与调参行；`picker_link` 管理 16 深队列、按通道 PIN 锁定、限速与 `!STOP` 中止标志；`picker_ble` 负责 GATT 应答与遥测通知；`picker_can` 处理 TWAI 帧与总线静默看门狗。 |
| 运动层 | SimpleFOC（`foc_current`）、MT6816 编码器、低边电流采样、MP6540GU 驱动 | 电流（iq/id）、速度、位置三环在 `foc` 任务中运行，消费状态机给出的目标与限幅。 |
| 反馈层 | `picker_led`、`picker_power`、`picker_imu` | 24 颗灯环的灯语（由夹爪状态驱动）、母线电压与 NTC 温度、QMI8658 姿态。 |
| 平台层 | ESP-IDF MCPWM、SPI2、I2C、ADC1、TWAI、NimBLE、RMT | 外设驱动与 RTOS 调度。 |

### 任务

| 任务 | 核心 / 优先级 | 栈 | 周期 / 唤醒 | 工作 |
| --- | --- | --- | --- | --- |
| `foc` | 1 / 20 | 8 KB | 100 µs 截止时间，实际约 4 kHz | 依次执行 `motor.loopFOC()` 与 `motor.move(target)`：读编码器、采相电流、三环运算、更新 PWM。 |
| `uart` | 0 / 5 | 4 KB | 2 ms 读轮询 | 拼 UART0 行并提交到链路队列；顺带输出 `X` 录制的波形缓冲。 |
| `command` | 0 / 5 | 6 KB | 16 深队列 | 调参行走底层调试处理；`!` `#` `>` 行经锁定检查后交给 `proto::execute`。 |
| `picker` | 0 / 4 | 3 KB | 10 ms | `gripper::update()`，轮询 IMU / 电源 / CAN，CAN 静默看门狗，状态与流遥测，自动灯语模式。 |
| `bletx` | 0 / 6 | 3 KB | 应答 / 遥测队列 | 按协商 MTU 分片发送排队的 GATT 应答与遥测通知。 |
| `led` | 0 / 3 | 3 KB | 20 ms | 按当前模式渲染 24 颗灯环，并发布遥测帧 `0x04` 使用的灯环数据。 |

NimBLE 主机任务与 ESP-IDF 空闲任务未列出。

### 数据流

| 路径 | 拓扑 |
| --- | --- |
| 文本指令 | `UART0 或 BLE → proto::parse → link 队列（16 深，BLE ≤ 40 条/s）→ command 任务 → proto::execute → picker_gripper` |
| 调参指令 | `UART0 行 → proto::parse（debug）→ 同一条队列 → command 任务 → main.cpp handleLine → 电机 / 编码器 / ADC` |
| CAN | `TWAI RX → can::poll（picker 任务）→ picker_gripper`（不经 link 队列，共用同一业务状态机） |
| 运动输出 | `picker_gripper → BoardHooks → foc 任务（电流 / 速度 / 位置三环）→ MP6540GU` |
| 遥测 | `picker_gripper + IMU + 电源 + 灯环帧 → picker 任务 → BLE 通知 / CAN 0x33 / UART 应答` |
| 灯语 | `夹爪状态 → led::setMode → led 任务（20 ms）→ 24 颗灯环` |

灯语由业务状态自动驱动：上电暖白扫环、三项自检青绿递进、就绪绿色呼吸、运动中蓝色弧光（弧长即开度）、夹持橙色双脉冲、故障红色方波、阻塞红色闪码（欠压 / 过温 / 驱动 / 编码器分别为 1–4 下）、主动停止白灯低亮、未标定品红心跳；`#LED r g b` 可切入手动色，`#LED 0` 归还自动。

`foc` 任务用 `esp_timer` 截止时间定节拍，而不是 `vTaskDelay`；实际环路频率由 `LowsideCurrentSense` 在下一个 MCPWM full 事件上阻塞等待决定，约 4 kHz（编码器 SPI 53 µs、低边电流采样约 105 µs、FOC 运算约 38 µs）。

## 实测性能

环路整定参数（在未装夹爪、仅电机轴的状态下整定；装上夹爪机构后惯量与摩擦增加，需用 `X` 阶跃录制重新检查响应）：

| 环路 | 参数 |
| --- | --- |
| 电流（iq / id） | P = 1.0，I = 50，LPF Tf = 1.5 ms |
| 速度 | P = 0.12，I = 1.0，LPF Tf = 4 ms |
| 位置 | P = 15，速度限幅 10 rad/s |

采用上述参数时：

| 检查项 | 结果 |
| --- | --- |
| 静止位置保持 | 峰峰值 0.20 - 0.57°，iq 在 ±40 mA 以内 |
| 速度阶跃 1 rev/s | t90 12 - 13 ms，超调 +71 - 75 % |
| 速度 0.3 / 1.0 / 2.0 rev/s | 纹波 5 / 4 / 3 %，无反转、无停顿 |
| 位置步进 ±30°、+90°、+5° | 误差 ≤ 0.14° |

## 许可证

基于 [Apache License 2.0](LICENSE) 授权。

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
