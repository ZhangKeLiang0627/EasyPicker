<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
基于 ESP32-S3 的单轴 BLDC 夹爪（picker）：MCU 固件、3D 数字孪生上位机、驱动板硬件设计与 3D 结构文件。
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
  <a href="images/showcase-device-gripper.jpg"><img src="images/showcase-device-gripper.jpg" width="42%" alt="EasyPicker 夹爪整机" /></a>
  &nbsp;
  <a href="images/showcase-device-prototype.jpg"><img src="images/showcase-device-prototype.jpg" width="42%" alt="EasyPicker 手持样机" /></a>
  <br />
  <a href="images/showcase-device-open.jpg"><img src="images/showcase-device-open.jpg" width="42%" alt="EasyPicker 装在机械臂上，夹爪张开" /></a>
  &nbsp;
  <a href="images/showcase-device-closed.jpg"><img src="images/showcase-device-closed.jpg" width="42%" alt="EasyPicker 装在机械臂上，夹爪闭合" /></a>
</p>

<p align="center">
  <sub>EasyPicker 实物：夹爪整机、手持样机，以及装在机械臂上张开与闭合的状态。</sub>
</p>

<p align="center">
  演示视频：<a href="https://www.bilibili.com/video/BV1LLU5zuECw">【EasyPicker】给夹爪添加数字孪生</a> &emsp;|&emsp; <a href="https://www.bilibili.com/video/BV1R4C9ziEQw">【EasyPicker】给大家表演一手夹住AirPodsPro充电仓</a>
</p>

## 项目概览

EasyPicker 是一款由单颗 2808 BLDC 电机经齿条-齿轮与微型直线导轨机构驱动的双指夹爪（picker）。本仓库包含 ESP32-S3 固件（ESP-IDF 5.4.1 与
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)）、EasyPicker Twin 上位机，以及硬件与结构设计文件。

- **FOC 驱动**：MP6540GU 三相功率级（30 V / 3 A max），电流（iq/id）、速度、位置三环闭环控制。
- **14 位绝对角度**：MT6816 磁编码器，SPI 接口，带奇偶校验。
- **夹爪控制**：回零与行程标定、带力度控制的张开 / 闭合、接触检测、保持与状态遥测。
- **控制接口**：UART0 与 BLE（PIN 锁定）共用一套文本指令 [**Gripper Command**](docs/gripper-protocol.md)（`!` `#` `>`）；CAN（TWAI，1 Mbit/s）走独立的帧协议，与 [Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) 机械臂使用同一套 CAN 总线协议。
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

**电机（Motor）：** 当前使用 2808，7 对极，24 V 标称供电，电流限幅 1.0 A。

## 快速开始

### 固件

环境要求：ESP-IDF 5.4.1，以及 16 MB flash、8 MB 八线 PSRAM 的 ESP32-S3（N16R8）。

```sh
cd firmware
idf.py set-target esp32s3     # 仅首次需要
idf.py build
idf.py -p PORT flash          # 通过 USB 口（USB Serial/JTAG）烧录
```

固件通过 USB 口烧录；控制台位于 **UART0**（TX IO43 / RX IO44，115200 8N1），输入 `h` 可列出底层调参指令。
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

EasyPicker Twin 在 Windows / macOS 上通过 BLE 连接。构建环境与使用说明见 [`desktop/README.md`](desktop/README.md)。

## 协议与文档

UART0 与 BLE 共用同一套文本指令集 [**Gripper Command**](docs/gripper-protocol.md)（`!` 控制、`#` 查询 / 配置、`>` 运动），由同一条容量 16 条的命令队列串行执行；UART0 同时承载单字母底层调参指令。
CAN 是独立的二进制帧协议。协议文档统一收在 [`docs/`](docs/README.md)。

| 接口 | 传输 | 文档 |
| --- | --- | --- |
| 底层调参 | UART0，单字母指令 | [`docs/serial-commands.md`](docs/serial-commands.md) |
| 夹爪控制 | UART0 或 BLE，`!` `#` `>` 前缀 | [`docs/gripper-protocol.md`](docs/gripper-protocol.md) |
| 现场总线 | CAN（TWAI），1 Mbit/s，11 位标准帧 | [`docs/can-protocol.md`](docs/can-protocol.md) |

CAN 帧协议沿用 [Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) 机械臂的 CAN 总线协议。

BLE 广播名为 `EasyPicker-<MAC 后 3 字节>`，连接后默认锁定，需发送 `!UNLOCK <pin>` 解锁（6 位 PIN 打印在 UART0/USB 启动日志中）。

## 固件架构

固件运行在 ESP32-S3（ESP-IDF + FreeRTOS）上，共 7 个任务：`foc` 独占 core1 跑三环（4 kHz），core0 承载 `uart`、`nimble_host`、`command`、`picker`、`led`、`bletx` 六个任务。UART0 与 BLE 共用 Gripper Command，经容量 16 条的命令队列串行执行；CAN 使用独立的 TWAI 帧协议，由 `picker` 任务每 10 ms 轮询后直接调用同一个 `picker_gripper` 状态机，不经过命令队列。

两幅图中浅蓝框为 FreeRTOS 任务，灰色圆柱为队列，绿色框为共享的夹爪状态机，白框为处理阶段或外设接口，虚线为应答 / 状态回传。

### 指令通路

```mermaid
flowchart TB
    subgraph PCS["输入 · Gripper Command"]
        UART["UART0 串口<br/>115200 8N1"]
        BLE["BLE 无线<br/>GATT 写入"]
    end

    subgraph CANIN["输入 · CAN 帧协议"]
        CAN["CAN 总线<br/>1 Mbit/s · 11 位标准帧"]
    end

    subgraph ACCESS["接入层"]
        UARTRX["UART 接收任务 · uart<br/>逐字节读取 · 2 ms 超时<br/>按行拼接"]
        NIMBLE["BLE 协议栈任务 · nimble_host<br/>事件驱动 · 写回调逐行提交"]
        PARSE["指令解析<br/>控制 / 查询 / 运动 / 调参"]
        QUEUE[("命令队列<br/>容量 16 条")]
        CMD["命令任务 · command<br/>逐条出队执行"]
        EXEC["指令执行<br/>鉴权 → 控制 / 查询 / 运动"]
        TUNING["底层调参<br/>仅 UART0"]
        CANRX["CAN 帧处理<br/>picker 任务每 10 ms 轮询<br/>节点号 / 广播过滤"]
    end

    subgraph APP["业务层"]
        GRIPPER["夹爪状态机<br/>自检 · 标定 · 开合<br/>保压 · 故障"]
    end

    subgraph OUT["应答出口"]
        RESP["应答回填<br/>按来源通道返回"]
        UARTOUT["UART0 输出"]
        REPLYQ[("BLE 应答队列<br/>容量 8 条")]
        BLETX["BLE 发送任务 · bletx<br/>按 MTU 分片"]
        CANOUT["CAN 应答 / 状态事件<br/>picker 任务内直接发送"]
    end

    UART --> UARTRX --> PARSE
    BLE --> NIMBLE --> PARSE
    PARSE --> QUEUE --> CMD
    CMD -->|调参指令| TUNING
    CMD -->|控制 / 查询 / 运动| EXEC --> GRIPPER
    EXEC -.->|应答| RESP
    RESP --> UARTOUT
    RESP --> REPLYQ --> BLETX
    CAN --> CANRX -->|独立帧协议 · 不经队列| GRIPPER
    GRIPPER -.->|查询应答 / 状态事件| CANOUT

    classDef task fill:#e9f1fb,stroke:#4a6fa5,stroke-width:1.5px,color:#16233a
    classDef queue fill:#eef2f7,stroke:#7f90a6,stroke-width:1.2px,color:#16233a
    classDef stage fill:#ffffff,stroke:#b9c7d8,stroke-width:1.2px,color:#1f2d3d
    classDef state fill:#e8f5ef,stroke:#3f8f7a,stroke-width:1.5px,color:#14352c
    class UARTRX,NIMBLE,CMD,BLETX task
    class QUEUE,REPLYQ queue
    class GRIPPER state
    class UART,BLE,CAN,PARSE,EXEC,TUNING,CANRX,RESP,UARTOUT,CANOUT stage
    style PCS fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style CANIN fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style ACCESS fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style APP fill:#eff8f4,stroke:#c9e3d9,stroke-width:1px,color:#2f6b5c
    style OUT fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    linkStyle default stroke:#8494a8,stroke-width:1.1px
```

CAN 总线使用独立的 Dummy-Robot 帧协议：帧由 `picker` 任务每 10 ms 轮询读入，直接交给同一个夹爪状态机，不经过命令队列；应答与状态事件也由该任务直接发回 CAN 总线。

### 任务与数据流

固件共 7 个任务：`uart`、`nimble_host`、`command`、`picker`、`led`、`bletx` 在 core 0，`foc` 独占 core 1（下图浅蓝框）。`nimble_host` 由 NimBLE 端口创建，其余 6 个由固件代码创建；命令队列、夹爪状态机和各采样环节不是任务，IMU、母线、NTC、CAN 均在 `picker` 任务内轮询。ESP-IDF 系统任务（IDLE0、IDLE1、Tmr Svc 等）未画出。

```mermaid
flowchart TB
    IMU["IMU 姿态采样"]
    VBUS["母线电压采样"]
    NTC["NTC 温度采样"]
    CANRX["CAN 总线接收"]

    UART["UART 接收任务 · uart<br/>逐字节读取 · 2 ms 超时<br/>按行提交"]
    NIMBLE["BLE 协议栈任务 · nimble_host<br/>事件驱动 · 写回调按行提交"]
    QCMD[("命令队列<br/>容量 16 条")]
    CMD["命令任务 · command<br/>阻塞取命令 · 逐条执行<br/>含 UART0 底层调参"]

    PICKER["picker 任务<br/>10 ms 周期（100 Hz）<br/>采样 · 步进状态机 · CAN · 组帧"]
    GRIPPER["夹爪状态机<br/>自检 · 标定 · 开合<br/>保压 · 故障"]
    FOC["foc 任务<br/>4 kHz<br/>电流环 · 速度环 · 位置环"]
    MOTOR["电机 · 编码器 · 相电流采样"]

    CANOUT["CAN 应答 / 状态事件（0x33）"]
    LED["LED 任务 · led<br/>20 ms 周期（50 Hz）<br/>刷新 24 颗灯环"]
    RING["24 颗灯环"]
    TQ[("BLE 遥测队列<br/>容量 8 条")]
    RQ[("BLE 应答队列<br/>容量 8 条")]
    BLETX["BLE 发送任务 · bletx<br/>事件驱动（任务通知）<br/>按 MTU 分片发送"]
    HOST["上位机"]

    UART -->|文本行| QCMD
    NIMBLE -->|文本行| QCMD
    QCMD -->|逐条| CMD
    CMD -->|下发请求| GRIPPER
    CMD -.->|应答| RQ --> BLETX
    PICKER -->|每 10 ms 步进| GRIPPER
    GRIPPER -->|目标值 / 限幅| FOC
    FOC -->|PWM 驱动| MOTOR
    MOTOR -.->|编码器 / 相电流反馈| FOC
    MOTOR -.->|编码器角度| PICKER
    IMU --> PICKER
    VBUS --> PICKER
    NTC --> PICKER
    CANRX --> PICKER
    PICKER -->|状态变化 / 查询应答| CANOUT
    PICKER -->|模式与进度| LED
    LED -->|RMT 像素流| RING
    PICKER -->|"状态 / 姿态 / 同步 / 灯环帧"| TQ --> BLETX
    BLETX -->|BLE 通知| HOST

    classDef task fill:#e9f1fb,stroke:#4a6fa5,stroke-width:1.5px,color:#16233a
    classDef queue fill:#eef2f7,stroke:#7f90a6,stroke-width:1.2px,color:#16233a
    classDef stage fill:#ffffff,stroke:#b9c7d8,stroke-width:1.2px,color:#1f2d3d
    classDef state fill:#e8f5ef,stroke:#3f8f7a,stroke-width:1.5px,color:#14352c
    class UART,NIMBLE,CMD,PICKER,LED,BLETX,FOC task
    class QCMD,TQ,RQ queue
    class GRIPPER state
    class IMU,VBUS,NTC,CANRX,MOTOR,CANOUT,RING,HOST stage
    linkStyle default stroke:#8494a8,stroke-width:1.1px
```

灯语由业务状态自动驱动：上电暖白扫环、三项自检青绿递进、就绪绿色呼吸、运动中蓝色弧光（弧长即开度）、夹持橙色双脉冲、故障红色方波、阻塞红色闪码（欠压 / 过温 / 驱动 / 编码器分别为 1–4 下）、主动停止白灯低亮、未标定品红心跳；`#LED r g b` 可切入手动色，`#LED 0` 归还自动。

`foc` 任务用 `esp_timer` 截止时间定节拍，而不是 `vTaskDelay`；实际环路频率由 `LowsideCurrentSense` 在下一个 MCPWM full 事件上阻塞等待决定，为 4 kHz（编码器 SPI 53 µs、低边电流采样约 105 µs、FOC 运算约 38 µs）。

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
