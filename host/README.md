# EasyPicker Twin（上位机）

Tauri 2 桌面应用：Rust `btleplug` 做 BLE 桥（WinRT），Web 前端做 3D 数字孪生、遥测与录放。

- 连接 `EasyPicker-<MAC 后 6 位>`，自动订阅 `reply` / `telemetry` Notify，读 `info`，握手发 `#INFO` / `#STATUS` / `#CONFIG` / `#STREAM`
- 左侧 3D：`structure/easypicker-shell-2808.step` 转出的 GLB；夹爪按开度开合（齿条/齿轮联动）、holding/contact 高亮、姿态相对参考倾斜
- 右侧：状态 / 姿态 / 60 s 曲线（开度、力、电流）
- 底部：日志 + 任意指令输入；顶部 `!STOP` 常驻；`!FOC` / `!CAL` 需确认，母线 < 10 V 或运动期间置灰
- 录制：所有 BLE 收（`telem`/`reply` 原始 hex）与发出指令按时间戳写 JSONL 到 `Documents/EasyPicker/recordings/`
- 回放：选择 JSONL 按原时间轴离线复现遥测、曲线、姿态与日志（0.5×/1×/2×/4×）

## 构建 / 运行

需要：Node 20+、Rust（MSVC）、WebView2（Win10/11 自带）。

```
cd host
npm install
npm run tauri dev                            # 开发
npm run tauri build -- --no-bundle           # 生成 src-tauri/target/release/easypicker-twin.exe
```

单 exe 位于 `src-tauri/target/release/easypicker-twin.exe`。

## 3D 模型

`public/assets/easypicker.glb` 由 `tools/step_to_glb.py` 从仓库 STEP 重新生成（需 `pip install cadquery-ocp numpy`）：

```
python host/tools/step_to_glb.py
```

脚本会跳过 EasyEDA PCB 装配（丝印与贴片元件），将机械件合并为 4 个节点：`body`、`gripL`、`gripR`、`gear`（毫米单位，Y 轴朝上）。节点在装配坐标中建模，运行时：
`gripL.x = +(1 − opening)×24.1`，`gripR.x = −(1 − opening)×24.1`，`gear.rotation.y = −(1 − opening)×24.1 / 7.2`（0.8 模 18 齿节圆半径 7.2 mm）。

## JSONL 录制格式

每行一个 JSON：

| 字段 | 说明 |
| --- | --- |
| `t` | 主机 Unix 毫秒时间戳 |
| `k` | `telem`（BLE telemetry Notify 原始字节）、`reply`（BLE reply Notify 原始字节）、`cmd`（发出的指令文本） |
| `d` | `telem`/`reply` 的原始字节 hex |
| `s` | `cmd` 的指令文本 |

## 协议参考

见 `docs/gripper-protocol.md` 第 8 节（BLE 通道）与第 9 节（遥测帧）。
