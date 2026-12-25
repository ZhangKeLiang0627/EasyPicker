<p align="center">
  <img src="app-icon.png" width="88" alt="EasyPicker Twin" />
</p>

<h1 align="center">EasyPicker Twin</h1>

<p align="center">
  EasyPicker 上位机：3D 数字孪生、实时遥测与录放控制台
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Tauri-2-24C8DB?logo=tauri&logoColor=white" alt="Tauri 2" />
  <img src="https://img.shields.io/badge/Windows-10%20%7C%2011-0078D6?logo=windows&logoColor=white" alt="Windows 10/11" />
  <img src="https://img.shields.io/badge/macOS-13%2B-000000?logo=apple&logoColor=white" alt="macOS 13+" />
  <a href="../LICENSE"><img src="https://img.shields.io/badge/License-Apache%202.0-blue.svg" alt="Apache 2.0" /></a>
</p>

<p align="center">
  <a href="images/showcase-twin.png"><img src="images/showcase-twin.png" width="100%" alt="3D 数字孪生模型" /></a>
</p>

<p align="center">
  <a href="images/showcase-main.png"><img src="images/showcase-main.png" width="49%" alt="主界面" /></a>
  &nbsp;
  <a href="images/showcase-appearance.png"><img src="images/showcase-appearance.png" width="49%" alt="设置 · 外观" /></a>
</p>

<p align="center">
  <sub>上：3D 数字孪生模型&emsp;｜&emsp;左下：主界面 · 实时遥测与控制&emsp;｜&emsp;右下：设置 · 外观与模型配色（内嵌实时预览）</sub>
</p>

## 功能

- **3D 数字孪生**：夹爪随开度实时开合（齿条 / 齿轮联动），24 颗 RGB 灯跟随遥测逐颗着色；支持视角预设、自动旋转与部件点选。
- **实时遥测**：开度、夹持力、电流、母线电压与姿态；三条自适应曲线（开度 / 力 / 电流），悬停读数，可导出 CSV。
- **安全控制**：连接后默认锁定，输入 6 位 PIN 解锁（启动日志 `BLE PIN xxxxxx`，UART0 / USB 均可查看）；`!STOP` 常驻，`!FOC` / `!CAL` 需二次确认。
- **录制与回放**：BLE 帧与指令按时间戳录制为 JSONL，可按原时间轴离线回放，支持暂停、拖动定位与 0.5× / 1× / 2× / 4× 变速。
- **外观定制**：跟随系统 / 白天 / 黑色主题；6 套模型配色预设与逐部件取色，仅影响孪生外观、不改设备。
- **界面语言**：简体中文 / English，默认跟随系统，切换即时生效且不打断 BLE 连接；协议指令与设备返回保持原样。
- **设备调参**：设置页覆盖 `#CONFIG` / `#PARAM` / `#LED` / `#STREAM` / `#CAN` / `#SAVE` / `#RESET`，按依赖顺序应用。

## 构建与运行

环境要求：Node.js 20+、Rust 工具链；Windows 另需 MSVC 工具链与 WebView2（Windows 10 / 11 自带），macOS 另需 Xcode Command Line Tools（WebKit 由系统提供）。

### Windows

```bash
cd desktop
npm install
npm run tauri dev                       # 开发模式
npm run tauri build -- --no-bundle      # 构建免安装可执行文件
```

产物位于 `src-tauri/target/release/easypicker-twin.exe`，前端与 3D 模型已内嵌，单文件即可运行。

### macOS

```bash
cd desktop
npm install
npm run tauri dev                       # 开发模式
npm run tauri build                     # 打包 .app 与 .dmg
```

产物位于 `src-tauri/target/release/bundle/macos/EasyPicker Twin.app` 与 `src-tauri/target/release/bundle/dmg/`。平台相关的打包配置在 `src-tauri/tauri.macos.conf.json`，蓝牙与「文稿」目录用途说明在 `src-tauri/Info.plist`。

- 首次扫描会弹出蓝牙授权，需在「系统设置 → 隐私与安全性 → 蓝牙」中允许。
- `npm run tauri dev` 直接运行裸二进制，蓝牙权限记在启动终端上；验收或日常使用建议用 `tauri build` 产出的 `.app`。
- macOS 不向应用暴露蓝牙 MAC 地址，设备列表显示的是系统分配的设备标识（UUID）前 8 位；完整标识只在本机稳定，保存的「上次设备」不能跨机器通用。
- 默认导出目录同为 `~/Documents/EasyPicker/`，首次保存会请求访问「文稿」文件夹。
- DMG 打包阶段会用 AppleScript 调整 Finder 窗口布局，首次在交互式终端执行 `npm run tauri build` 时需在弹窗中允许「控制 Finder」；CI 或无人值守环境只打包 `.app`：`npm run tauri build -- --bundles app`。

## 3D 模型

`public/assets/easypicker.glb` 由仓库 STEP 文件经 `tools/step_to_glb.py` 生成（需 `pip install cadquery-ocp numpy`）：

```bash
python desktop/tools/step_to_glb.py
```

脚本按装配名称筛选出参与运动与着色的部件，输出 `body`、`gripL`、`gripR`、`gear`、`ring`（灯环扩散罩）五个节点。运行时按开度 `opening` 驱动：

- `gripL.x = +(1 - opening) × 24.1`
- `gripR.x = -(1 - opening) × 24.1`
- `gear.rotation.y = -(1 - opening) × 24.1 / 7.2`（0.8 模 18 齿，节圆半径 7.2 mm）

灯环 24 颗按半径 21.22 mm、每 -15° 排布，颜色来自遥测帧 `0x04` 的 RGB 数据。

## 录制与协议

- **JSONL 录制**：每行一个事件，`t` 为 Unix 毫秒时间戳，`k` 为 `telem` / `reply` / `cmd`，`d` 为 `telem` / `reply` 的原始字节 hex，`s` 为 `cmd` 的指令文本。
- **协议文档**：见 [`docs/gripper-protocol.md`](../docs/gripper-protocol.md) 第 8 节（BLE 通道）与第 9 节（遥测帧）。
