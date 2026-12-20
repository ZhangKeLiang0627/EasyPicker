# EasyPicker 协议文档

固件对外有三套协议，按层分开：

| 层 | 传输 | 面向 | 文档 |
| --- | --- | --- | --- |
| 底层调参 | UART0，单字母指令 | 电机、FOC、编码器、ADC、PWM 整定与诊断 | [serial-commands.md](serial-commands.md) |
| 夹爪业务控制 | 同一路 UART0，`!` `#` `>` 前缀 | 夹爪运动、标定、参数、状态查询 | [gripper-protocol.md](gripper-protocol.md) |
| CAN 总线 | TWAI 1 Mbit/s，11 位标准帧 | 上位机 / 机械臂总线控制 | [can-protocol.md](can-protocol.md) |

## 串口入口与分发

- 控制台在 **UART0**（TX=GPIO43 / RX=GPIO44），115200 8N1，一行一条，`\r` 或 `\n` 结尾；单行缓冲 64 字节。命令只从 UART0 读取；`sdkconfig` 另开了 USB Serial/JTAG 作副控制台（secondary），日志可能同时镜像一份到原生 USB 口，但该口不接收命令。
- 首字符是 `!` `#` `>` 的行交给夹爪业务层（`picker_proto`）；其余行按“首字符 + 数值”交给底层调参（`picker_motor` 的 `handleLine`）。两套协议共用同一根串口，不需要切换模式。
- 底层指令把首个字符之后的全部内容交给 `atof`，所以 `v1.0`、`v 1.0` 都行，`v=1.0` 会解析成 0。
- 底层指令 `x` 会挂起夹爪业务状态机（停掉正在跑的任务）；之后的下一条控制/运动类业务指令（`!START` / `!CAL` / `!FOC` / `>` / `#GRIP` / `#RELEASE`）会重新接管，纯查询不会解除挂起。
- 所有打印都走 UART0（`printf`）。
