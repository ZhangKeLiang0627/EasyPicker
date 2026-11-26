<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn&desc=ESP-IDF%20%7C%20ESP32-S3&descAlignY=72&descSize=18" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
基于 ESP32-S3 的单轴 BLDC 取放控制器：14 位磁编码器、集成三相功率级、六轴 IMU 与 CAN。
</p>

<p align="center">
<a href="README.md">English</a> | <b>简体中文</b>
</p>

---

## 仓库结构

- `firmware/` —— ESP-IDF 实现。默认分支构建的就是它。
  其内部细节、调参过程与实测数据见 [`firmware/README.md`](firmware/README.md)（英文）。
- Arduino/PlatformIO 实现在 `main` 分支上（`src/` 加 `platformio.ini`）。本文档余下的
  内容——特性、电流采样说明、构建说明与状态——描述的都是那套实现，它的实测数据和
  特性不能直接套用到 `firmware/`。引脚表两边通用。

### 固件快速上手

```sh
cd firmware
idf.py set-target esp32s3     # 仅首次需要
idf.py build
idf.py -p COMx flash
```

控制台在 UART0，115200 波特率。串口下输入 `h` 可列出命令。

## 特性

- **为 FOC 设计的驱动**：基于 [SimpleFOC](https://github.com/simplefoc/Arduino-FOC)，驱动 MP6540 三相功率级
- **14 位绝对角度**：MT6816 磁编码器，SPI 接口
- **六轴运动感知**：QMI8658A，I2C 接口
- **CAN 总线**：ESP32-S3 原生 TWAI 控制器，1 Mbps
- **板级 ADC 校准**：在 eFuse 两点数据之上做多点分段线性校正
- **Rachel 风格 HAL**：单实例 HAL 配静态转发，每个外设一个组件

## 外设

| 芯片 | 功能 | 接口 | 引脚 |
| --- | --- | --- | --- |
| MP6540GU | 三相 BLDC 功率级 | 3× PWM | PWMA/B/C = IO17/18/21，nSLEEP = IO47，nFAULT = IO48 |
| MT6816 | 14 位磁编码器 | SPI mode 3 | CS = IO38，SCK = IO13，MISO = IO12，MOSI = IO11 |
| QMI8658A | 六轴 IMU | I2C 0x6B | SDA = IO5，SCL = IO4，INT1 = IO39 |
| SIT3051 | CAN 收发器 | TWAI | TX = IO6，RX = IO7 |
| — | 输入电压 | ADC1 | IO8（10k/1k 分压，×11） |
| — | NTC 温度 | ADC1 | IO10 |
| WS2812 | RGB 灯带 | RMT | IO14 |
| — | 板卡 ID | GPIO | ID0/1/2 = IO42/41/40 |

## 电流采样

MP6540 仅在下桥 MOSFET 导通时才把相电流镜像到 SO 引脚上，因此采样必须落在这个窗口内。
MCPWM 定时器工作在中心对齐模式，低边窗口对称分布在载波峰值两侧，宽度为 `(1 - D) * T`。
采样器在载波谷点同步，从 `Dmax * T/2 + 消隐时间` 开始，也就是窗口边沿，这样随着占空比
升高，两次连续的 12 位转换仍能留在窗口内。

如果某次转换会超出窗口，它会被**丢弃并沿用上一次的采样值**，绝不送入电流 PI。没有这个
处理时，占空比偏高的情况下约有 23% 的周期会读到高边侧的垃圾数据，把电流环推入极限环
（iq 在 -0.9..+1.2 A 之间摆动，uq 撞限幅），转子随之抖动。每周期的占空比会从驱动器读回，
并且每个周期都会报告转换是否装得下（`m` 输出里的 `ovr` / `drop`）。

**这同时限定了可用的相电压和载波频率：**

```
低边窗口 = (1 - D) * T      必须大于两相转换耗时（18 µs）
```

| 载波 | 周期 | D=0.5 时的窗口 | 18 µs 对应的最大占空比 | 12 V 下的最大 \|U\| |
| --- | --- | --- | --- | --- |
| 10 kHz | 100 µs | 50 µs | 0.82 | 3.8 V |
| 15 kHz | 66.7 µs | 33 µs | 0.73 | **2.8 V** |
| 20 kHz | 50 µs | 25 µs | 0.64 | 1.7 V |

所以更高的载波能换来更快的环路，但要牺牲电压余量，而两者都被同一个慢速转换器卡住。
在采用的 3.0 V 限幅和轻载下实测，占空比稳定在 0.52 附近，因此 15 kHz 仍留下 33 µs 的
窗口——这就是选定的工作点。

### ADC 吞吐能力实测

采样器直接驱动 RTC 控制器。单次 12 位转换的实测耗时：

| SAR 时钟分频 | 单次转换 | 忙等轮询次数 |
| --- | --- | --- |
| 1 | 7.0 µs | 11 |
| 2 | 8.2 µs | 14 |
| 4 | 10.5 µs | 20 |
| 8 | 15.2 µs | 32 |

外推到分频 0 仍有约 5.9 µs 的下限，说明开销主要来自 RTC 域的往返，而不是 SAR 本身。
分频 1 是采用的设置：它既更快，也与早先的假设相反，并不更吵（空闲偏移可重复到 1 LSB）。

面向 IDF 的 API 要差得多，因此在这个场景下可以排除：

| 路径 | 单次转换 |
| --- | --- |
| 直接驱动 RTC 控制器 | 7.0 µs |
| `adc1_get_raw`，RTC 模式 | 25.6 µs |
| `adc1_get_raw`，数字控制器模式 | 25.5 µs |

两条 `adc1_get_raw` 路径开销相同，都是 25.5 µs，说明瓶颈在驱动层（仲裁器加锁、校准），
而不在任何一个控制器上。因此想利用更快的 APB 数字控制器，就需要带 DMA 的
`adc_continuous`，而那是 ESP-IDF 5.x 的 API——Arduino-ESP32 3.0.x 封装的是 IDF 4.4，
并不提供 `esp_adc`。换到 IDF 4.4 不会改变任何东西；要做到约 2 µs 的转换必须上 IDF 5.x。

### 为什么不能跳过窗口同步

常见的省事做法是在环路里任意位置调用 `adc1_get_raw()` 再多次平均。这只在电流环没有闭合
时才成立：在低边窗口之外，分流放大器的输出并不代表相电流，那样的读数用来显示可以，
用来做控制则毫无意义。这个设计要求力矩精度和过流保护，所以窗口同步必须保留。

### MCPWM 占空比写入

`mcpwm_set_duty()` 每次调用耗时 7.5 µs，三相一周就是 22 µs。直接写比较寄存器只需 1.5 µs。
**坑在这里：** `TSTMP_A` 只保存比较值，影子传输标志 `A_SHDW_FULL` 位于另一个寄存器
（`STMP_CFG` 第 8 位）。只写比较值而不置这个标志，新的占空比会留在影子寄存器里，PWM 继续
输出旧值，悄无声息地破坏换相。两处写入缺一不可。15 kHz 下的实测效果：`setPwm`
7.54 → 1.46 µs，`loopFOC` 25.7 → 6.8 µs。

## 控制结构

三个环路，在时间上明确分层：

| 环路 | 频率 | 说明 |
| --- | --- | --- |
| 电流（iq/id） | 10 kHz | 每个载波周期一次，位于 `loopFOC()` 内 |
| 速度 | 1 kHz | 独立 PI，输出作为 iq 指令，`HAL_FOC_OUTER_DIVIDER` |
| 位置 | 1 kHz | 平方根速度曲线，馈入速度环 |

速度环用的是自己实现的估计器，而不是 `shaft_velocity`：编码器内部 PLL 的积分项没有限幅，
在负载反转时会发散，而对绝对角度取 8 ms 窗口则保持稳定。它的积分被限制在一个很小的
预算内（`HAL_MOTOR_VEL_INTEGRAL_LIMIT`），而不是整个电流限幅——限到 1 A 时，转子卡住
期间积分器会累积，然后猛地把它顶开。

## 构建说明（Arduino 实现，`main` 分支）

改动版本前值得知道两条依赖约束：
- **SimpleFOC 锁定在 2.3.3。** 从 2.3.4 起 ESP32 驱动从 LEDC 改为 MCPWM，并要求
  ESP-IDF 5.x，而本平台不提供。

- **`Arduino-FOC-drivers` v1.0.9 里有一个模块编译不过。** 它的 `motors/HybridStepperMotorOld`
  仍然用 `int init()` 覆写，而 SimpleFOC 2.3.3 声明的是 `void init()`。该目录由
  `scripts/prune_focdrivers.py` 通过 `extra_scripts` 排除在构建之外，会自动执行——**无需手动
  步骤，全新克隆上直接 `pio run` 即可**。注意这是*步进*电机驱动；本项目驱动的是 BLDC 电机，
  从不引用它，所以被移除的部分没有任何在用的东西。SimpleFOC 本身未做修改。等上游修正了
  签名后即可移除这个钩子（`master` 上目前仍存在）。

### 上手（Arduino 实现，`main` 分支）

```sh
pio run                                  # 构建
pio run -t upload --upload-port COMx     # 烧录
pio device monitor --baud 115200         # 串口输出
```

串口按各自独立的节奏输出 IMU、编码器、电源、CAN 和电机状态。

## 状态（Arduino 实现，`main` 分支）

| 子系统 | 状态 |
| --- | --- |
| 工程骨架 / HAL | 完成 |
| IMU QMI8658A | 完成 |
| CAN TWAI 1 Mbps | 完成 |
| 外设（ADC / NTC / RGB / 板卡 ID） | 完成 |
| 编码器 MT6816 | 完成 |
| 电机 MP6540 开环 | 完成 |
| 电流环 | 完成，iq 跟踪误差在 1 mA 以内 |
| 速度环 | 0.5 rev/s 以上可用，±5 % |
| 位置环 | 保持精度 2° 以内，残余摆动 <4° |

已知限制，均为实测而非推测：

- **约 1 rev/s 以下**，转速会以约 15 Hz 的周期摆动并偶尔反转。在 0.5 rev/s 时，目标
  180 deg/s，实际速度偏差达 80-130 deg/s，并有 0-3% 的采样在倒退。把速度窗口在 3.8 到
  30 ms 之间调，去不掉；做增益整形，也去不掉。所以剩下的怀疑对象是齿槽转矩加静摩擦在
  喂给环路——下一步该试的是齿槽前馈或基于观测器的速度估计，而不是继续折腾 PID。
- **在 15 kHz 载波下 FOC 任务跑到约 7.6 kHz**，并非满速：剩余开销是 18 µs 的 ADC 转换
  加上任务抖动（当核 1 上的 Arduino loop 任务被调度时，`cycle` 峰值可达 548 µs）。
  20 kHz 载波能把更新率推到 9.9 kHz，但会丢弃 11-21% 的采样，所以 15 kHz 是平衡点。
  实测速率由 `m` 报告。
- **相电压超过 3.8 V** 时，低边窗口就装不下两次转换了。
- 小的位置步进（<15°）会超调，因为打破静摩擦需要的力矩，闭环无法缓慢施加。

## 许可证

基于 [Apache License 2.0](LICENSE) 授权。

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
