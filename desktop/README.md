# EasyPicker Twin（上位机）

Tauri 2 桌面应用：Rust `btleplug` 做 BLE 桥（WinRT），Web 前端做 3D 数字孪生、遥测与录放。

- 连接 `EasyPicker-<MAC 后 6 位>`，自动订阅 `reply` / `telemetry` Notify，读 `info`，握手发 `#INFO` / `#STATUS` / `#CONFIG` / `#STREAM`
- 左侧 3D：`structure/easypicker-shell-2808.step` 转出的 GLB；夹爪按开度开合（齿条/齿轮联动）、holding/contact 高亮、姿态相对参考倾斜
- RGB 灯环：GLB 含 Ring 外壳/扩散罩（无 PCB），24 颗灯位置按 STEP 实测排布；遥测帧 `0x04` 驱动每颗灯实时颜色（呼吸/脉冲/流水/闪码/手动 `#LED` 全部跟随）
- 右侧：状态 / 姿态 / 60 s 曲线（开度 %、力 N、电流 mA）。三条曲线各自独立自适应量程（开度 0–100%；力下限 2 N、电流对称量程下限 ±400 mA，按窗口峰值取 1/1.5/2/2.5/3/4/5/6/8/10×10ⁿ 整档），力的填充面积 + 电流中心零线让抓取/加载时的抬升清晰可见；右缘标注实时值，图下注明当前满量程
- 安全解锁：BLE 通道连接后默认锁定（固件 fail-closed）。顶栏锁定徽标与控制卡徽标显示状态；在控制卡输入 6 位 PIN（见 UART0/USB 启动日志 `BLE PIN xxxxxx`，锁定态点「?」可查看获取方式）发送 `!UNLOCK`，解锁后本次连接内可控制，`!LOCK` 或断开/重连后自动重锁。锁定态控制按钮置灰、仅 `!STOP` 与只读查询可用；连续输错 5 次按 `error locked out` 显示 10 s 倒计时；PIN 在日志与 JSONL 录制中掩码为 `••••••`
- 底部：日志 + 任意指令输入；顶部 `!STOP` 常驻；`!FOC` / `!CAL` 需确认，母线 < 10 V 或运动期间置灰
- 界面布局：3D 视图与右侧栏之间、主区域与日志面板之间各有一条可拖动分割线——左右拖动调状态栏宽度（320–560 px，且不超过窗口宽度的 42%）、上下拖动调日志高度（最小约 108 px，最大取 440 px 与可用高度的 46% 中较小值，保证 3D 视图始终占主区域）；分割线悬停/拖动时高亮，双击复位默认尺寸（状态栏 400 px、日志 186 px），聚焦后可用方向键微调（Shift 步长 48 px、Home/End 到端点），尺寸记在 `localStorage`（`easypicker.ui.layout`）并在窗口缩小时自动收敛
- 控制卡的数值输入（目标 % / 力度 A / 速度 %）使用深色定制步进器（▲▼ 按钮，悬停/按下反馈琥珀色，长按可连续增减，`min`/`max`/`step` 自动夹紧）；空值按下取 `min` 作为起点
- 录制：所有 BLE 收（`telem`/`reply` 原始 hex）与发出指令按时间戳写 JSONL 到导出目录（默认 `Documents/EasyPicker/recordings/`，可在 设置 → 工作区 → 导出路径 自定义）
- 回放：选择 JSONL 按原时间轴离线复现遥测、曲线、姿态与日志；回放控制条支持暂停/继续、拖动进度条定位（重建该时刻的状态与曲线窗口）、0.5×/1×/2×/4× 调速与退出
- 快捷指令与历史：命令栏 `☆ 收藏` 把输入框指令存为快捷芯片（最多 16 条，点击发送、× 删除）；输入框 ↑/↓ 浏览最近 50 条指令历史，`!UNLOCK` 不入历史；分别存于 `localStorage` 的 `easypicker.quickCommands.v1` / `easypicker.cmdHistory.v1`
- 曲线交互：横轴时间窗口 15/30/60/120 s（设置 → 曲线与 3D），悬停显示十字线与最近采样点的开度/力/电流；设置页可导出当前窗口 CSV（`curve-*.csv`）；日志可在 设置 → 工作区 导出为 `log-*.txt`。日志、曲线与录制三类导出统一读取 设置 → 工作区 → 导出路径（绝对路径，如 `D:\EasyPickerExport`，可点击「选择…」在系统文件夹选择框中选取，也可手动输入；留空则分别落在 `Documents/EasyPicker/exports` 与 `recordings`）
- 3D 视角：底栏视角预设（等轴/正视/侧视/俯视，平滑过渡，双击视图区复位）、自动旋转开关、悬停部件显示名称（机身主体/左夹爪/右夹爪/驱动齿轮/灯环扩散罩）；单击部件打开 设置 → 外观 并定位高亮对应配色行
- 3D 模型配色（设置 → 外观 → 3D 模型配色）：6 套预设（原厂橙 / 极地冰川 / 极光青 / 熔岩黑金 / 赛博紫 / 珊瑚粉）、左/右夹爪、机身主体、驱动齿轮、灯环扩散罩逐件色板与自定义取色（8×2 色板 + 系统取色器）、单件复位、左右夹爪联动开关；夹爪只替换本体色保留金属衬套，机身/齿轮保留明暗层次；灯环扩散罩只改罩壳色调（原厂色仍随深浅主题，改色后固定），24 颗 LED 仍按遥测 `0x04` 着色；换色只重写对应部件顶点色（CPU 侧一次性毫秒级），不改 GLB、不下发设备
- 设置（顶栏齿轮或 `Ctrl+,`）：外观（跟随系统 / 白天 / 黑色，原生标题栏与启动首帧同步；3D 模型配色与主题调整时，3D 视图自动嵌入外观页左侧实时预览，可拖动旋转/缩放/切换视角/自动旋转/双击复位，切到其他页或关闭弹窗后回到主视图）、工作区（布局滑杆、日志行数/滚动/时间戳、导出路径）、曲线与 3D 开关、连接与遥测、夹爪参数（`#CONFIG` / `#PARAM` / `#LED` / `#STREAM` / `#CAN` / `#SAVE` / `#RESET`，草稿点标记、按依赖顺序应用、改极性/复位/CAN 二次确认，锁定或运动中只读并带「去解锁」）、关于；本机偏好存 `localStorage`（`easypicker.settings.v1`）

## 构建 / 运行

需要：Node 20+、Rust（MSVC）、WebView2（Win10/11 自带）。

窗口配置为 `visible: false` + 背景色 `#0a0e14`，页面加载完成（`PageLoadEvent::Finished`）后才显示（6 s 超时兜底强制显示）；前端内置同色启动画面（`#boot-screen`，在模型初始化完成后淡出），冷启动不再出现白屏/黑屏闪烁。

> 若从受限的自动化环境（把子进程关进 Job Object 的沙箱）启动，WebView2 的 renderer 子进程可能被系统拒绝创建，窗口只有背景色而无内容；在桌面直接双击或从资源管理器启动不受影响。

```
cd desktop
npm install
npm run tauri dev                            # 开发
npm run tauri build -- --no-bundle           # 生成 src-tauri/target/release/easypicker-twin.exe
```

单 exe 位于 `src-tauri/target/release/easypicker-twin.exe`。

## 3D 模型

`public/assets/easypicker.glb` 由 `tools/step_to_glb.py` 从仓库 STEP 重新生成（需 `pip install cadquery-ocp numpy`）：

```
python desktop/tools/step_to_glb.py
```

脚本跳过 EasyEDA PCB 装配（主 PCB 与 RGB-Ring 的 PCB/贴片）以及 2804 电机（本机为 2808），将机械件合并为 5 个节点：`body`、`gripL`、`gripR`、`gear`、`ring`（RGB-Ring 扩散罩外壳；毫米单位，Y 轴朝上）。节点在装配坐标中建模，运行时：
`gripL.x = +(1 − opening)×24.1`，`gripR.x = −(1 − opening)×24.1`，`gear.rotation.y = −(1 − opening)×24.1 / 7.2`（0.8 模 18 齿节圆半径 7.2 mm）。

灯环在 `twin.ts` 中按 24 颗、半径 21.22 mm、CAD 角 −90° 每 −15° 排列（与 GLB 坐标系一致）；遥测帧 `0x04` 给出物理灯序 RGB，`twin.setLedFrame()` 更新灯珠自发光与光晕 Sprite，外壳材质同步叠加平均色自发光。

## JSONL 录制格式

每行一个 JSON：

| 字段 | 说明 |
| --- | --- |
| `t` | 主机 Unix 毫秒时间戳 |
| `k` | `telem`（BLE telemetry Notify 原始字节）、`reply`（BLE reply Notify 原始字节）、`cmd`（发出的指令文本） |
| `d` | `telem`/`reply` 的原始字节 hex |
| `s` | `cmd` 的指令文本（`!UNLOCK <pin>` 掩码为 `!UNLOCK ••••••`） |

## 协议参考

见 `docs/gripper-protocol.md` 第 8 节（BLE 通道）与第 9 节（遥测帧）。
