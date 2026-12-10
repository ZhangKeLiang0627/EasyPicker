<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn&desc=ESP-IDF%20%7C%20ESP32-S3&descAlignY=72&descSize=18" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
基于 ESP32-S3 的单轴 BLDC 取放控制器：14 位磁编码器、集成三相功率级、电流/速度/位置三环闭环控制。
</p>

<p align="center">
<a href="README.md">English</a> | <b>简体中文</b>
</p>

---

## 这是什么

ESP32-S3 上单轴 BLDC 的固件，基于 ESP-IDF 5.4.1 与官方
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)
组件。唯一手写的驱动是编码器。

- **FOC 驱动**：MP6540GU 三相功率级，带真正的 iq/id 电流控制
- **14 位绝对角度**：MT6816，SPI 接口，带奇偶校验
- **三环级联**：电流环、速度环、位置环
- **片上诊断**：只用一个串口就能看实时增益与电流、阶跃响应、抖动、分段耗时、片上波形

## 硬件

| 信号 | 引脚 | 说明 |
| --- | --- | --- |
| PWMA / B / C | IO17 / 18 / 21 | MP6540GU，MCPWM |
| nSLEEP / nFAULT | IO47 / IO48 | |
| 相电流 A / B | IO1 / IO2 | ADC1，低边采样电阻，271.2 mV/A |
| 编码器 CS / SCK / MISO / MOSI | IO38 / 13 / 12 / 11 | MT6816，SPI2，mode 3 |

7 对极，12 V 供电，3 V 电压限幅，0.8 A 电流限幅。

## 构建

```sh
idf.py set-target esp32s3     # 仅首次需要
idf.py build
idf.py -p COMx flash          # ROM 下载器在 USB Serial/JTAG 口上
```

控制台在 **UART0**，115200 波特率，与烧录用的不是同一个口。串口下输入 `h` 可列出命令。

`sdkconfig.defaults` 设定了目标芯片、16 MB flash、80 MHz 八线 PSRAM 和 1 kHz 的 FreeRTOS
节拍——组件要求这个节拍率，否则电机会异常。`build/` 里存的是绝对路径，所以移动目录后
要执行一次 `idf.py fullclean`。

## 运行方式

两个绑核任务。**`foc`** 在核 1、优先级 20，以 100 µs 周期执行 `motor.loopFOC()` 再
`motor.move(target)`，用 `esp_timer` 截止时间定节拍而不是 `vTaskDelay`，这样周期不会被
凑整到节拍边界上；它永不阻塞，这也是设置 `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n`
的原因。**`console`** 在核 0，从 UART0 解析单字母命令。

力矩控制用 `foc_current`：组件的 `LowsideCurrentSense` 跑真正的 iq/id 环。它的采样方式是
等下一个 MCPWM full 事件——那一刻三相下桥保证全部导通——而这段等待正是决定环路周期的
因素。

| 环路 | 参数 |
| --- | --- |
| 电流（iq/id） | P = 2.0，I = 100 |
| 速度 | P = 0.25，I = 1.0，LPF Tf = 0.03 |
| 位置 | P = 8，速度限幅 10 rad/s |

电流环参数值得说明一下：库自带的带宽公式（`P = L·2π·BW`，`I = R·2π·BW`）在这台电机上
即使 20 Hz 也不稳定，因为采样延迟吃掉了相位裕度。实测参数是 R = 5.563 Ω、L = 1.598 mH，
用稳定性网格找到 2.0 / 100 是可用且较快的点。降到 0.2 / 20 静止更安静（0.04°），但力矩
建立时间从 14 ms 变成 32 ms。

## 实测

环路周期由电流采样的等待决定，而不是那个 100 µs 的任务周期：

| 阶段 | 耗时 |
| --- | --- |
| 编码器 SPI（16 MHz 下两帧） | 53 µs |
| 低边电流采样 | ~105 µs |
| 其余 FOC 运算 | ~38 µs |

因此实际落在 **约 4 kHz**。用当前采用的参数：

| 检查项 | 结果 |
| --- | --- |
| 静止位置保持 | 峰峰值 0.20-0.57°，iq 在 ±40 mA 以内 |
| 速度阶跃 1 rev/s | t90 12-13 ms，超调 +71-75% |
| 速度 0.3 / 1.0 / 2.0 rev/s | 纹波 5 / 4 / 3%，无反转，无停顿 |
| 位置步进 ±30°、+90°、+5° | 误差 ≤ 0.14° |

## 已知限制

- **载波是 20 kHz，而 `driver.pwm_frequency` 是无效的。** 组件从编译期宏 `_PWM_FREQUENCY`
  推导 `period_ticks`，所以给成员赋值没有作用。要改高必须打组件补丁，而且它与低边窗口
  直接冲突：占空比 0.6 时，20 kHz 载波只剩约 20 µs 留给两通道转换。
- **4 kHz 正好是载波的 1/5，不是巧合。** 环路每轮都阻塞在一个载波事件上，所以周期被量化成
  载波周期的整数倍。
- **那 ~105 µs 大约一半是等、一半是转换。** 等待不可能超过一个载波周期（50 µs），所以两次
  `adc_oneshot` 读取占掉其余部分，约每通道 24 µs。

另外做过两种采样替代方案，都放弃了，各自在侧分支上、理由写在对应提交里：ISR 定时采样
（单次读取 5.2 µs）和 DMA `adc_continuous` 采样（4.2 µs，甚至把环路推到 10 kHz）。两者
都没能给出足以闭环的可信电流。连续模式没有 PWM 触发，采样无法保证落在低边窗口内，而且
A、B 两相相差 12 µs。那个阻塞等待买到的是正确性，不只是延迟。

## 串口命令

`h` 列出简表。

| 命令 | 含义 |
| --- | --- |
| `e<0\|1>` | 使能 / 禁用驱动器 |
| `v<rev/s>` `t<rad/s>` | 速度目标 |
| `x<deg>` | 相对位置步进 |
| `n<volts>` | 电压模式下的力矩目标 |
| `p<> i<> k<>` | 速度 P、速度 I、位置 P |
| `q<> u<>` | 电流环 P、电流环 I |
| `o<> z<>` | 电流 LPF、速度 LPF |
| `a<> l<> j<> w<>` | 位置速度限幅、电压限幅、电流限幅、速度斜率 |
| `c<0\|1>` | 切换电压或电流力矩控制 |
| `M` | 模式、全部增益、实时 iq/id/uq/ud |
| `s` `r` `g` `C` | 状态行、编码器计数、循环计数、电流采样状态 |
| `V` | 静止抖动：角度峰峰值与 iq 范围 |
| `Y<rev/s>` | 速度阶跃响应：t10/t90、超调、稳态均值与标准差 |
| `Z` | 分段耗时 |
| `U` | 各任务 CPU 占比、按核统计 |
| `K` `B<hz>` | 电机参数辨识、按库的带宽法整定电流环 |
| `T` 再 `A` | 1 kHz 片上波形采集，然后转储 |
| `R` `W[volts]` | 原始编码器字、MCPWM 定时器与比较寄存器 |
| `F` `I` | 重跑 `initFOC`（`I` 会先禁用驱动器） |
| `L` `P<pin>` `S<volts>` `D<volts>` | 驱动器电平、GPIO 直接驱动、开环旋转磁场、单相探测 |

`V` 的存在是因为串口日志看不出抖动：它是几十赫兹下几度的摆动，而以约 16 Hz 轮询 `s`
既会混叠掉它，也会错过尖峰。

## 夹爪协议（M0 骨架）

`Picker` 分支在调参命令之上接了一层业务协议，前缀风格与 Dummy 一致，两者共用 UART0：
首字符是 `!` `#` `>` 的行交给业务层，其余照旧走上面的调参命令。

| 命令 | 含义 | 响应 |
| --- | --- | --- |
| `!START` | 使能并保持当前角度 | `Started ok` |
| `!STOP` | 急停：目标置为当前角度后断使能（与 Dummy 一致，会松爪） | `Stopped ok` |
| `!DISABLE` | 断使能 | `Disabled ok` |
| `#STATUS` | 状态、抓取状态、开口、iq、温度、故障码 | `ok <state> <obj> <open> <iq> <temp> <fault>` |

`>` 运动命令在 M1 接上，当前回 `error motion not implemented`。`#STATUS` 的开口与温度暂为
`nan`：行程还没标定，NTC 与 nFAULT 在 M2 才接。

## 值得记下的坑

- **MT6816 需要 CS 建立/保持时间。** 没有的话，CS 拉低后的第一位采样过早，角度最高位读回
  为 0，表现为角度瞬间跳 180°，同时 `initFOC()` 以 `zero_elec = -12345` 失败。
  `cs_ena_pretrans = 8`、`cs_ena_posttrans = 4`。
- **SPI 字节序。** IDF 驱动按字节发送 `tx_buffer`，所以用 `uint16_t` 命令字会先发低字节。
  帧必须显式构造成 `uint8_t[2]` 数组。
- **不要在周期中途挂起 FOC 任务。** 在轮询式 SPI 事务传输过程中挂起它会让驱动卡住，之后
  每次读取都失败。要用环路会检查的暂停标志。
- **nSLEEP 在引脚仅作输出时读回 0。** `GPIO_MODE_OUTPUT` 会关掉输入通路，`gpio_get_level()`
  永远返回 0，看起来像驱动器处于睡眠。要读就先重配成 `GPIO_MODE_INPUT_OUTPUT`。
- **FOC 环路会覆盖开环测试。** `motor.move()` 每 100 µs 执行一次，所以从控制台写入的电压
  会立刻被替换。开环探测必须先暂停环路。

## 许可证

基于 [Apache License 2.0](LICENSE) 授权。

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
