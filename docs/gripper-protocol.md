# 夹爪业务串口协议（`!` / `#` / `>`）

夹爪业务层（`picker_proto` + `picker_gripper`）通过 **UART0**（115200 8N1）或 **BLE**（见第 8 节）控制，
两路共用同一套指令与同一条命令队列（串行执行）。与底层单字母调参共用串口，不需要切换模式。
一行一条指令，`\r` 或 `\n` 结尾（BLE 按 ATT 写入分包，一次写入一条）。

| 首字符 | 层 | 用途 |
| --- | --- | --- |
| `!` | 控制 | 启动 / 停止 / 标定 / 电角度零点 |
| `#` | 查询与配置 | 状态、位置、力、参数、灯语、IMU、温度、CAN |
| `>` | 运动 | 走到指定开度 |
| 其他 | 底层调参 | 见 [serial-commands.md](serial-commands.md) |

语法约定：

- `!` / `#` 后的关键词不区分大小写（固件统一转大写），关键词到空格或逗号结束。
- 参数之间用空格、逗号或制表符分隔（`#LED r g b` 与 `#LED r,g,b` 等价）。
- 回复都是单行文本：成功 `ok ...`，失败 `error ...`。运动类指令是异步的，先收指令、完成时再回一行结果。
- 控制台单行缓冲 64 字节。

---

## 1. 就绪与阻塞

上电自检通过后夹爪进入 `idle`；未标定（缺电角度零点或行程）时进入 `block = notCalibrated`（`state = 0 disabled`，灯语 `setup`）。所有会使能电机的命令都要过就绪判定：

| BlockReason | 值 | 条件 | 灯语 |
| --- | --- | --- | --- |
| `none` | 0 | 就绪 | — |
| `noSupply` | 1 | 母线电压 < 17.0 V（恢复到 > 19.5 V 才解除，带迟滞）；或无母线读数且尚未恢复电角度零点 | 红闪 1 下 |
| `driverFault` | 2 | 驱动 nFAULT 拉低 | 红闪 3 下 |
| `overtemperature` | 3 | 板温 ≥ 85 °C | 红闪 2 下 |
| `encoder` | 4 | 编码器角度持续读不到有效值 | 红闪 4 下 |
| `notCalibrated` | 5 | 缺电角度零点，或缺行程标定 | 品红 1.6 s 心跳（`setup`） |

- 判定在运行期每 100 ms 复评，连续 2 个采样确认才动作；**阻塞会立即断桥**（`state=0 disabled`）。
- 闭环使能前有两道独立的门：**电角度零点**（SimpleFOC `initFOC()` 的结果，含方向与电流采样极性/相序，连同零点存 NVS；上电读到有效记录直接恢复，不重算）和**行程标定**（`open/closed/reference` 存在 NVS，20–350° 内有效）。上电缺电角度零点或行程标定即停在 `notCalibrated`，需发 `!FOC` / `!CAL`。
- 缺任一门的统一结果就是 `notCalibrated`：桥断开，只接受标定类指令（`!CAL` / `!CALIBRATE` / `!HOME` / `!FOC` / `#HOME`）以及查询、`#PARAM`；使能和运动类指令会被拒绝；成功执行 `!FOC` 或 `!CAL` 后桥保持断开，需 `!START` 才重新使能。
- 若阻塞切断了正在运行的整机，条件解除后会自动回到 `idle`；若是已停泊状态，解除后留在 `disabled`（白灯低亮），需 `!START` 才恢复。
- 故障码（`#STATUS` 最后一列）与阻塞不同：故障锁存后 `state=6 fault`。`0x08` 过温、`0x09` CAN 静默超时、`0x0C` 保持丢失/内部、`0x0D` 编码器、`0x0E` 过流。**清除方式：先 `!STOP` 回到 disabled，再 `!START`。**
- ⚠️ 固件里的故障提示文案写的是 `send !START to clear`，这条不准确：故障态直接 `!START` 只会回 `error not ready 0`，必须先 `!STOP` 再 `!START`。

---

## 2. 控制命令

| 命令 | 行为 | 回复 |
| --- | --- | --- |
| `!START` | 过就绪检查后使能，进入 `idle`，保持当前角度 | `Started ok`；未标定 `error not calibrated, send !CAL`；其他 `error not ready <BlockReason>` |
| `!STOP` | 停掉当前任务、松开保持、断桥，`state=disabled`（不保存目标） | `Stopped ok` |
| `!DISABLE` | 同 `!STOP` | `Disabled ok` |
| `!CAL`（别名 `!CALIBRATE` / `!HOME`） | 一体化标定：电角度零点未就绪时先跑 `initFOC()`（约 1–2 s），再双向回零标定行程，成功后写 NVS；母线只需 ≥ 10 V（运动期仍按 17 V 判定） | 先回 `ok calibrating travel`（缺零点时先回一行 `foc: sweeping electrical zero, keep the ring clear`）；完成后异步回 `Homed ok <span> <open> <closed>`；失败回 `error foc failed: ...`（`bus x.x V < 10 V` / `fault, ...` / `current sense align` / `driver fault` / `overtemperature` / `encoder`）、`error home travel <span>` / `error home timeout` / `error home overcurrent` / `error busy` / `error fault, send !START to clear` |
| `!FOC` | 只重跑 `initFOC()` 重测电角度零点，不动行程标定；**每次都实际重跑**，不管零点是否已有效；失败或启动前先擦除旧零点记录，成功后写入并保持桥断开（需 `!START`） | `ok electrical zero set`；失败 `error foc failed: ...`（见上，母线门槛同为 10 V）/ `error busy`（运动过程中）/ `error foc failed: fault, send !STOP then !START`（故障态）；被 `!STOP`/`!DISABLE` 中止 `error foc aborted`（零点不保存，需重跑 `!FOC`） |
| `!UNLOCK <pin>` | 解锁**当前通道**（6 位数字 PIN）；仅对 BLE 等受限通道有意义，串口永远解锁，回 `ok unlocked` | `ok unlocked` / `error bad pin` / `error locked out`（连续错 5 次后锁 10 s，期间正确 PIN 也回 locked out） |
| `!LOCK` | 重新锁定当前通道（串口不受影响，仍回 `ok locked`） | `ok locked` |

运动类命令（`>`、`#GRIP`、`#RELEASE`）自身会尝试使能，不一定需要先 `!START`；但如果过不了就绪判定会被拒绝。

**中断（`!STOP` / `!DISABLE`）**：生产者入队 `!STOP` / `!DISABLE` 时同时置 `abortRequested`，正在阻塞执行的命令会尽快退出：`X` 录制循环 ≤ 10 ms；`!FOC` 的电流采样阶段 ≤ 20 ms；`!CAL` 的回零在 `pickerTask` 异步推进，`!STOP` 被消费后立即停；只有 SimpleFOC 的 `initFOC()` 扫掠本身不可抢占，`!FOC` 期间 `!STOP` 会让零点不保存并在扫掠结束（约 2–3 s）后回 `error foc aborted`，紧接着执行 `Stopped ok`（`!CAL` 的 FOC 阶段同样回 `error foc aborted`）。`X` 被中止时 `xstep begin` 行带 ` aborted=1`，只转储已录样本。

---

## 3. 运动命令

### `>P[,I[,S]]`

走到指定开度并停在目标位置。

| 参数 | 含义 | 默认 |
| --- | --- | --- |
| `P` | 目标开度 %，**0 = 闭合，100 = 张开**，超出会钳到 0–100 | 必填 |
| `I` | 运动力度 A | `force` 参数（0.50 A） |
| `S` | 速度 %（5–100），最大角速度 9.0 rad/s × S% | `speed` 参数（35%） |

- 回复是**异步**的，完成时回一行：
  - `ok pos <open%> <iq A> <err>`
  - 中途碰撞/被挡住：`ok contact <open%> <iq A> <err>`
  - 超时：`error timeout pos <open%> <iq A> <err>`
  - 第三个数值是剩余角度（目标 − 当前，度，带符号）。
- 到达判据：误差 ≤ max(0.25°, 行程 1%) 且速度 ≤ 0.7 rad/s 持续 80 ms；或者起动 400 ms 后连续 4 个 200 ms 窗口位移 ≤ 0.2°（此时误差在 10% 行程内判到达，否则判接触）；或超时但误差 ≤ max(0.25°, 行程 10%) 且速度 ≤ 1.0 rad/s 也判到达。
- 运动限流：远离闭合端时自动抬到 `min(max(0.90, I), maxcur)`，进入闭合端最后 12% 行程回落到设定力度（钳位后的 `I`，且受过温降额缩放），避免夹持过冲。
- 运行期间 `state = 2 closing / 5 opening`，`object = 0 moving`，灯环蓝色弧长随开度变化。
- 忙时发来新运动命令回 `error busy`；行程未标定回 `error not calibrated`；其他被就绪闸门拒绝（缺电角度零点、欠压等）按 `error disabled` / `error busy` / `error fault, send !START to clear` 返回，可用 `#LED` 的 `mode`（`setup` / `blocked`）判断原因。

### `#GRIP [I]`

闭合到 `closed` 限位，力度缺省 `force`（经钳位到 `stall`–`maxcur`）。碰到物体（`contact`）后自动进入 `holding`：状态 `4`，以 `hold` 比例压住目标，橙色灯环带双脉冲。

- 接触时回 `ok contact <open%> <iq A> <err>`；到限位回 `ok pos ...`。
- 保持期若检测到向张开方向滑移超过 max(1.2°, 1.2% 行程) 持续 200 ms，自动重新夹紧并回 `ok slipped regrip <n>`（`n` = 1..3）；累计 3 次重夹后再次滑移则锁存故障 `0x0C`，回 `error object lost`。稳定 4 s 后计数清零。

### `#RELEASE`

张开到软限位（张开端向内 1.5% 行程处），力度取 `force`，速度取 `speed`；完成回 `ok pos ...`。

---

## 4. 查询与配置

| 命令 | 说明 / 回复 |
| --- | --- |
| `#STATUS` | `ok <state> <object> <open%> <iq A> <temp °C> <fault>`，例：`ok 1 3 0.0 0.015 44.6 0x00` |
| `#GETPOS` / `#POS` | `ok <open%> <motorDeg>`，当前开度与电机行程角度（度） |
| `#FORCE [A]` | `ok cur=<A> force=<N>`；夹持力 N = kt × A / radius(m)，默认 kt=0.0764、radius=4.0mm 时 0.50 A ≈ 9.55 N |
| `#CONFIG` / `#PARAM`（不带参数） | `ok cal=.. open=.. closed=.. force=.. maxcur=.. stall=.. speed=.. hold=.. polar=.. backlash=.. kt=.. radius=.. node=..` |
| `#PARAM <key> <value>` | 改一个参数（仅 RAM），回 `ok <key>=<applied>`；未知键 `error unknown param`，缺值 `error param needs value`；值越界一般钳位（`polar=0`、`node` 越界也回 `error unknown param`） |
| `#SAVE` | 整套夹爪配置写 NVS，`Saved ok` / `error save failed`（不含 `led*` 四个键，它们各自立即落盘） |
| `#RESET` | 夹爪参数恢复默认（含标定字段，随后回到未标定阻塞态；仅 RAM，不自动落盘），`Reset ok` |
| `#NODE` | `ok node=<N>`（配置字段；`#CAN` 里的 `node=` 才是 TWAI 实际节点号） |
| `#INFO` | `ok proto=1 fw=<版本> name=<BLE 广播名> mac=<BT MAC> imu=<0\|1> stream=<hz> lock=<0\|1>`（`lock=1` 表示当前通道处于锁定态，BLE 新连接默认 1；串口恒为 0） |
| `#STREAM [hz]` | 无参查询遥测流频率 `ok stream=<hz>`（锁定态也允许）；带参设置需通道已解锁，`0` 停发，`5-50` 有效，`error stream range` 越界；默认 20 |
| `#CAN` | `ok can run=<0\|1> busoff=<0\|1> node=<N> rx=<..> tx=<..> err=<..> rej=<..> short=<..>` |
| `#CAN <id>` | 切节点号（1–15）并立即重启 TWAI；`ok can restarted`，越界 `error node out of range` |
| `#LED`（参数不足 3 个） | 灯环状态：`ok leds=<N> peak=<..> ma=<..> off=<..> rev=<0\|1> mode=<..> reason=<..> manual=<0\|1>` |
| `#LED <r> <g> <b> [index]` | 手动锁色（0–255）；`index` 省略 = 整环，给出 = 只点该序号灯（越界按整环输出，但回复仍回原 `at n`）；回 `ok led manual r g b [at n]` |
| `#LED 0` | 交还状态机控制，`ok led auto` |
| `#IMU` | `ok imu=0x<ID> a=x,y,z g=x,y,z rp=roll,pitch yaw=<°> t=<°C>`；未检测到 `ok imu=absent` |
| `#IMUREG` | `ok ctrl1=.. ctrl2=.. ... st=.. raw=a,b,c,d,e,f` |
| `#TAP` | `ok tap` / `ok still` |
| `#TEMP` | `ok temp=<°C> mv=<mV> ohm=<Ω> vin=<V> vinraw=<raw> ntcraw=<raw>`（`vin` 为母线电压） |

### `#STATUS` 字段取值

| 字段 | 取值 |
| --- | --- |
| `state` | `0 disabled`、`1 idle`、`2 closing`、`3 contact`、`4 holding`、`5 opening`、`6 fault` |
| `object` | `0 moving`、`1 contactOpen`、`2 contactClose`、`3 atTarget` |
| `fault` | `0x00 none`、`0x08 overtemperature`、`0x09 commandTimeout`、`0x0A undervoltage`、`0x0C internal`、`0x0D encoder`、`0x0E overcurrent` |

> `0x0A undervoltage` 在枚举中保留，但当前固件没有路径置位它 —— 欠压走的是阻塞 `noSupply`（`BlockReason=1`），不是故障码。

### `#PARAM` 键表

| key | 含义 | 默认 | 范围 / 说明 |
| --- | --- | --- | --- |
| `force` | 默认力度 | 0.50 A | 0.05 – `maxcur` |
| `maxcur` | 电流上限 | 1.00 A | 0.05 – 1.00 A |
| `stall` / `stallcur` | 力度下限（低于它抬到它，避免齿条粘滑区误判卡住） | 0.20 A | 0.02 – `maxcur` |
| `speed` | 默认速度 | 35 % | 5 – 100 |
| `hold` | 保持力度占夹持力度的比例 | 1.00 | 0.20 – 1.00 |
| `polar` | 张开端极性 | -1 | +1 / -1；修改会令标定失效（需重新 `!CAL`） |
| `backlash` | 背隙补偿角 | 0.0° | 0 – 20° |
| `kt` | 力矩常数 | 0.0764 N·m/A | 0.001 – 1.0 |
| `radius` | 齿轮节圆半径 | 4.0 mm | 0.5 – 50 |
| `node` | 节点号 | 上电由拨码决定（拨码+1） | 1 – 15；**只改配置字段**，不重启 CAN、当前节点号不变；重启回拨码值。要立即切节点用 `#CAN <id>` 或 CAN `0x11` |
| `led` | 灯环最高亮度 | 200 | 0 – 255；**立即写 NVS** |
| `ledma` | 灯环总电流预算 mA | 1440 | 0 – 5000；0 = 不限；**立即写 NVS** |
| `ledoff` | 灯环 0 号偏移（几何标定） | 0 | 对 24 取模；**立即写 NVS** |
| `ledrev` | 灯环方向反转 | 0 | >0.5 为 1；**立即写 NVS** |

> `!CAL` / 回零只把标定相关字段写盘（保留已保存的运行参数）；`#SAVE` 才会把整套夹爪 RAM 参数写盘。
> 底层 `j<A>` 会写 `maxcur` 并整套落盘，效果等同于改 `maxcur` 再 `#SAVE`。
> `led` / `ledma` / `ledoff` / `ledrev` 存在独立的 NVS namespace（`picker_led`），修改立即落盘，不受 `#SAVE` / `#RESET` 影响。

---

## 5. 灯语

正常运行时灯环模式由业务状态决定（`#LED` 里的 `mode`）：

| mode | 名称 | 颜色 | 表现 | 对应状态 |
| --- | --- | --- | --- | --- |
| 1 | boot | 暖白 | 逐盏点亮灌满整环（1.4 s，亮头 + 暗底），随后慢涨落（1 s 周期） | 上电初始化 |
| 2 | align | 青蓝 | 5 盏拖尾流水灯，1.8 s/圈（前 320 ms 淡出暖白底光） | 保留（当前未触发，`!FOC` 不再切灯语） |
| 3 | check | 青绿 | 三段递进亮起，已通过段 55%，收尾 110 ms 封成绿 | 启动自检三项判定 |
| 4 | idle | 绿 | 85% 常亮，每 4 s 一次 1 s 余弦呼吸（下探到 30% 再回 85%） | 就绪待机 |
| 5 | moving | 蓝 | 弧长 = 开度%（底光近黑，弧内亮度递减），弧头提亮 | 正在闭合/张开 |
| 6 | holding | 橙 | 常亮，每 2.4 s 两次暗脉冲（约 110 ms/次，降到约 16%） | 夹持/接触保持 |
| 7 | fault | 红 | 500 ms 亮 / 500 ms 灭方波 | 故障态 |
| 8 | blocked | 红 | 闪码 1/2/3/4 下，每下 150 ms、间隔 170 ms、停 1500 ms | 被阻塞（原因 1–4） |
| 9 | standby | 白低亮（46/255） | 常亮 | 主动停止 `disabled` |
| 10 | setup | 品红 | 1.6 s 心跳（220 ms 起、620 ms 落、底光 10%） | 未标定 `notCalibrated` |

- 阻塞原因与闪码/模式对应：`noSupply`=红闪 1 下、`overtemperature`=红闪 2 下、`driverFault`=红闪 3 下、`encoder`=红闪 4 下（均 `mode=8`）；`notCalibrated` 不走闪码，固定 `mode=10`（`setup`）。
- `reason` 字段仅在 `blocked` 模式（`mode=8`）有值：1 欠压、2 驱动故障、3 过温、4 编码器；`setup`（`mode=10`）及其他模式的 `reason=0`。
- `manual=1` 时灯环完全由 `#LED r g b [index]` 控制，不走状态机；需 `#LED 0` 归还。
- `peak` 对自动动效整体等比缩放；手动色按绝对值输出，不受 `peak` 压暗（仍受 `ledma` 电流预算限制）。

---

## 6. 坐标系与标定

- MT6816 是单圈绝对编码器，上电 `full_rotations = 0`，不能用多圈轴角存标定值。固件在 NVS 里存 `referenceDeg`（张开端机械硬限位处的原始角），`motorDeg()` 返回 `wrap(raw - referenceDeg)` 并落在行程窗口内，所以与多圈计数无关。
- 标定后 `openAngleDeg = 0`，`closedAngleDeg = ±span`（默认 `polar=-1` 时 `closed = +span`，实测 span 约 210–226°）。`Homed ok <span> <open> <closed>` 三个数即 `closed - open`、`open`、`closed`。
- 开度换算：0% = `closed` 端，100% = 张开端向内 1.5% 行程的软限位；两端 8% 内分别吸附到 0% / 100%。
- 目标下发按增量换回原始帧（`raw + (目标 - 当前)`），不取“最近的 360° 等价角”，避免行程超过 180° 时朝反方向打一整圈。
- 回零流程：先朝闭合方向推 420° 上限（回零限流 0.45 A、限速 0.8 rad/s），判接触条件为 `|iq| ≥ 0.30 A` 且速度 ≤ 0.25 rad/s 持续 100 ms（起步 300 ms 内不计），判到即记为闭合端并反向推 420° 到张开端，同样判定后记张开端；单阶段 10 s 超时或 `|iq| ≥ 0.60 A` 持续 200 ms 直接停机报错（`error home timeout` / `error home overcurrent`），不保存。量得 span 在 20–350° 才接受，写 NVS 后回 `Homed ok ...`。每次 200 ms 打印一行 `home seek: raw=.. iq=.. vel=..`。重复回零的行程散布约 ±0.3°（实测 5 轮 199.1–199.7°），开口百分比随之稳定。

---

## 7. 运行期行为摘要

- **通道锁定与 PIN**：BLE 连接默认锁定，断连/重连/`!LOCK` 都重新锁定；串口是信任根、永不锁定。6 位 PIN 首次启动由随机数生成并存入 NVS（命名空间 `picker_sec`，键 `pin`），之后每次启动从 NVS 读取，并在串口启动日志打印：`picker_link: BLE PIN <6 位> (generated|stored; serial is the trust root)`。`#RESET` 只恢复夹爪参数，不会清除 PIN。
- **锁定态能力门**（仅 BLE 等非串口通道生效，未解锁时统一回 `error locked`）：只读查询放行——`#STATUS #GETPOS/#POS #FORCE #CONFIG #NODE #IMU #IMUREG #TAP #TEMP #INFO`，以及无参的 `#PARAM` / `#CAN` / `#LED` / `#STREAM`；安全指令放行——`!STOP !DISABLE !UNLOCK !LOCK`；其余一律拦截：运动（`!START`、`>P`、`#GRIP`、`#RELEASE`）、标定（`!FOC`、`!CAL`）、配置（带参 `#PARAM`/`#CAN`/`#LED`/`#STREAM`、`#SAVE`、`#RESET`）。未知关键词在锁定态仍回原来的 `error unknown control/query`。
- **解锁限速**：同一通道连续 5 次 `!UNLOCK` 失败后锁 10 s（`error locked out`），期间正确 PIN 也拒绝；成功后失败计数清零。
- **通道限速**：非串口通道（BLE）的安全指令之外，每 1 s 窗口最多 40 条入队，超出回 `error busy rate limit`（不进入队列）；`!STOP`/`!DISABLE`/`!UNLOCK`/`!LOCK` 不受限；串口不限速。队列（16 深）满仍回 `error busy queue full`。
- **空闲端点停泊**：到达行程端点（目标距两端 max(1°, 5% 行程) 内）400 ms 后断使能，位置仍由编码器监视；偏离超过 1.2° 持续 50 ms 自动重新上电拉回。若被齿条弹醒立刻唤醒，则放弃停泊改为持续通电保持。
- **空闲中段保持**：限流 0.08 A，目标冻结；被外力推离超过 1.5° 抬限流到 1.0 A（受 `maxcur` 钳位）拉回，拉不动会退避重试。
- **过温降额**：55 °C 起线性降额，80 °C 降到 35%，85 °C 置故障 `0x08` 并断桥。
- **欠压**：母线 < 17.0 V 判 `noSupply` 阻塞并断桥；恢复到 > 19.5 V 自动解除。
- **CAN 静默超时**：仅在运动中且 1 s 内没收到本节点帧时置故障 `0x09` 并断使能；空闲/保持期间不检查。
- **手动色 / 底层挂起**：`#LED r g b` 会锁住灯环，需 `#LED 0` 归还；底层 `x` 会挂起业务状态机，需下一条控制/运动类业务指令重新接管。

---

## 8. BLE 通道

NimBLE 外设，单连接；广播名 `EasyPicker-<BT MAC 后 3 字节 hex>`（如 `EasyPicker-CF2496`）。
未连接时持续广播，断开或连接失败自动重新广播；断开不会停机或自动松爪。

| 项 | UUID | 属性 | 说明 |
| --- | --- | --- | --- |
| 服务 | `7b1e2808-0001-4a11-8c3e-7069636b6572` | — | 主服务 |
| `cmd` | `7b1e2808-0002-4a11-8c3e-7069636b6572` | Write / Write Without Response | 一次 ATT 写入 = 一条指令，≤ 63 字节，末尾 `\r`/`\n` 自动剥掉；空写入忽略 |
| `reply` | `7b1e2808-0003-4a11-8c3e-7069636b6572` | Notify | UTF-8 文本行，每条以 `\n` 结尾；超过 `MTU-3`（MTU 默认 23，协商到 247 后为 244）自动分段，接收端按 `\n` 重新拼行 |
| `telemetry` | `7b1e2808-0004-4a11-8c3e-7069636b6572` | Notify | 二进制遥测帧，状态 / 姿态各 `#STREAM` Hz，同步 1 Hz，LED 灯环 min(`#STREAM`, 20) Hz（见第 9 节） |
| `info` | `7b1e2808-0005-4a11-8c3e-7069636b6572` | Read | `name=<广播名> mac=<BT MAC>` |

- 指令集与串口完全一致，但通道默认锁定：连接后先 `!UNLOCK <pin>` 才能运动/标定/改配（见第 7 节能力门）。BLE 上只接受 `!` / `#` / `>` 三类，调试命令等其它行回 `error syntax`。
- 超长（≥ 64 字节）回 `error line too long`；队列已满（16 深）回 `error busy queue full`；超过通道限速（40 条/s）回 `error busy rate limit`；关闭 notify 订阅期间产生的同步回复直接丢弃。
- 回复路由：同步回复（`ok ...` / `error ...`）只发回发起该指令的通道；异步事件（`ok pos ...`、`Homed ok ...` 等）广播到所有已注册通道（串口 + BLE）。串口的 `ESP_LOG` 日志不上 BLE。
- 串口与 BLE 可同时发送，全部进入同一条命令队列串行执行。


---

## 9. 遥测帧（BLE `telemetry` Notify）

二进制小端（little-endian）。状态/姿态/同步帧定长（≤ 18 B，默认 MTU 23 也不拆包）；LED 灯环帧为变长（`5 + 3N` B，24 灯 77 B），仅在协商 MTU 足够（`MTU ≥ 长度 + 3`）时发送，否则跳过该帧。`#STREAM` 为 0 或未订阅 CCCD 时不发。

帧头：

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 0 | u8 | `type`：`0x01` 状态、`0x02` 姿态、`0x03` 同步/心跳、`0x04` LED 灯环；未知 type 忽略 |
| 1 | u8 | `seq`：同 type 递增，回绕 256（丢帧用 seq 跳变判断） |
| 2 | u16 | `uptimeLow16`：`esp_timer_get_time()/1000` 低 16 位（ms） |

**状态帧 `0x01`（18 B）**

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 4 | u8 | `state`（低 4 位）+ `object`（高 4 位） |
| 5 | u8 | `flags`：bit0 已标定行程、bit1 电角度零点就绪、bit2 处于阻塞、bit3 IMU 有效 |
| 6 | u8 | `fault` 故障码（同 `#STATUS` 最后一列） |
| 7 | u8 | `blockReason`（同 1 节取值） |
| 8 | u16 | `opening × 100`（0.01 %） |
| 10 | i16 | `current × 1000`（mA） |
| 12 | u16 | `force × 100`（0.01 N） |
| 14 | u16 | `bus × 1000`（mV） |
| 16 | i16 | `temp × 100`（0.01 °C） |

**姿态帧 `0x02`（18 B）**

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 4 | i16 | `roll × 100`（0.01°） |
| 6 | i16 | `pitch × 100`（0.01°） |
| 8 | i16 | `yaw × 100`（0.01°，相对量，无磁力计会慢漂） |
| 10 | i16 | `gyroX × 10`（0.1 °/s，未扣零偏的原始读数） |
| 12 | i16 | `gyroY × 10` |
| 14 | i16 | `gyroZ × 10` |
| 16 | u16 | `accelMag × 100`（0.01 m/s²） |

**同步帧 `0x03`（8 B，1 Hz）**

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 0 | u8 | `0x03` |
| 1 | u8 | `seq` |
| 2 | u32 | `uptimeMs` 全 32 位（ms，约 49.7 天回绕） |
| 6 | u8 | `streamHz` 当前遥测频率 |
| 7 | u8 | `flags`（同位定义同状态帧） |

**LED 灯环帧 `0x04`（`5 + 3N` B，24 灯 77 B；频率 min(`#STREAM`, 20 Hz)）**

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 4 | u8 | `ledCount`（N，1–64） |
| 5 + 3i | 3 × u8 | 第 i 盏灯当前渲染 RGB（0–255，实际输出值，已含 `peak`/`ledma` 缩放与 `ledoff`/`ledrev` 映射，物理灯序） |

- 内容就是 `picker_led` 20 ms 渲染任务最终写入灯带的整环帧，心呼吸/脉冲/流水/闪码等动效全部跟随；帧率上限 20 Hz（`#STREAM` 低于 20 时跟随流频率），只发最近一帧，不累积。
- `ledrev`/`ledoff` 已在固件内映射到物理灯序（0 号灯即灯带数据链首灯）；主机孪生按序号映射到环上位置即可。
- 硬件不支持环形灯（`readFrame` 返回 0）时不发。

**时间还原**：同一 type 用相邻帧低 16 位差值 `(u16)(newLow16 - lastLow16)` 累加还原 32 位设备时间（帧间隔 < 65.5 s 成立）；首帧或间隔过大时等下一帧 `0x03` 对齐完整 32 位时间。主机时钟偏移取最近若干帧 `(接收时刻 - 设备采样时刻)` 的滑动最小值，缓慢向上跟踪晶振漂移；超过 1.5-2 s 无同步帧视为数据过期。
