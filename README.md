# 🥁✨ 双棒空气架子鼓 + 智能魔棒 + 空气旋律乐器（XIAO ESP32-C3）

专为 **2 × Seeed Studio XIAO ESP32-C3 + 2 × GY-87（满血 10 轴）+ 荧光棒 + LiPo 电池 + 按钮** 打造的零基础完整项目。

- **电脑端零第三方依赖**：纯 Python 3 标准库 + 离线单文件网页，不用 `pip install`
- **棒子端只需装 1 个库**：`MPU6050_light`（其他全部是 ESP32 自带库）
- **免改 Mac IP、免拆壳调参**：开机自动局域网发现电脑，网页滑块无线调参并存入 Flash，支持 Wi-Fi OTA 无线更新固件

---

## 一、核心功能一览

> 📚 **文档导航**：USB 面包板验证 [BREADBOARD_USB_TEST.md](docs/BREADBOARD_USB_TEST.md) · 手势小白图解 [GESTURES_GUIDE.md](docs/GESTURES_GUIDE.md) · 完整功能与协议 [FEATURES_GUIDE.md](docs/FEATURES_GUIDE.md) · 电路原理图与选型 [CIRCUIT_DESIGN.md](docs/CIRCUIT_DESIGN.md) · 焊接与装壳 [HARDWARE_GUIDE.md](docs/HARDWARE_GUIDE.md) · 选做进阶 [OPTIONAL_UPGRADES.md](docs/OPTIONAL_UPGRADES.md)

### 必做核心（已全部完成并测试）
| 模块 | 功能亮点 |
| :--- | :--- |
| **🥁 空气架子鼓** | 摇滚真鼓 / 808 电子鼓 / 搞笑梗音效（木鱼、金币、跳跃）+ 支持上传自定义 WAV/MP3；**节奏跟打小游戏 + 节拍器**；**Loop Station 循环叠录**（2/4 小节 + 自动节拍对齐）；下挥角速度 + 刹停检测防乱响、轻敲不漏，按“停住那一刻”的指向判定鼓面。 |
| **✨ 智能控制魔棒** | 哈利波特式**发光粒子轨迹画布**；左手按住按钮纯拧手腕当**连续音量旋钮**；**双手组合大招**（交叉静音 / 拉开播停 / 双手上挑音量+15）；6 种基础规则手势 + **DTW 自定义咒语录制**；支持控 Mac 音量/PPT/音乐、快捷指令、智能家居 HTTP Webhook。 |
| **🎶 空气旋律乐器** | 内置**古风五声音阶 / 流行大调 / 电音小调**与古筝/合成器/八音盒音色，右手抬高放低控音高、左手倾斜控音量，**怎么挥都不跑调**。 |
| **🧭 满血 10 轴 & MIDI** | 自动唤醒 MPU6050 并开启直通，识别 **HMC5883L (`0x1E`) / QMC5883L (`0x0D`) / QMC5883P (`0x2C`)** + **BMP180 气压温度计**；网页一键 **10 秒 8 字校准**开启 9 轴防飘；内置 **macOS 原生虚拟 MIDI** 一键借用库乐队（GarageBand）逼真音色。 |

### 选做拓展（详见 [docs/OPTIONAL_UPGRADES.md](docs/OPTIONAL_UPGRADES.md)）
- **纯蓝牙 BLE MIDI 独立固件**：不依赖 Wi-Fi/Python 直连库乐队或 iPhone/iPad。
- **端侧 TinyML 神经网络**：网页一键导出 Edge Impulse CSV，训练 Int8 模型烧进 ESP32-C3 离线施法。
- **低成本硬件扩展**：WS2812B 幻彩灯带 / 微型震动马达 / 红外发射管。
- **双按键操控升级（暂未实装）**：利用手头多余微动开关改为每棒 2 颗按键（`D2` 发招 + `D3` 一键切模式/回正），告别双击/三击。

---

## 二、目录结构

```text
Drum/
├── README.md                                  # 项目总览与快速上手指南（本文）
├── start_hub.command                          # Mac 一键启动控制台（双击或终端运行）
├── .gitignore                                 # 忽略缓存与临时导出文件
├── docs/
│   ├── BREADBOARD_USB_TEST.md                 # USB 供电测试版：免电池面包板 5 分钟验证指导
│   ├── breadboard_usb_test_zh.png             # USB 面包板接线图（中文高清 2000×1265 PNG）
│   ├── breadboard_usb_test_zh.svg             # USB 面包板接线图（中文矢量 SVG）
│   ├── CIRCUIT_DESIGN.md                      # 电路原理图、元器件选型、BOM 与 800mAh 功耗预算
│   ├── circuit_schematic_zh.png               # 高清电路原理图（中文版 2000×1258 PNG）
│   ├── circuit_schematic_zh.svg               # 矢量电路原理图（中文版，无损缩放/印刷）
│   ├── circuit_schematic.png                  # 高清电路原理图（英文版 2000×1258 PNG）
│   ├── circuit_schematic.svg                  # 矢量电路原理图（英文版，无损缩放/印刷）
│   ├── GESTURES_GUIDE.md                      # 小白必看：手势、按键与大招全图解
│   ├── FEATURES_GUIDE.md                      # 完整功能说明、操作细则与协议速查
│   ├── HARDWARE_GUIDE.md                      # 接线表、焊接技巧、避坑提醒与荧光棒组装
│   ├── soldering_wiring_zh.png                # 实物焊接接线图（中文高清 2000×1286 PNG）
│   ├── soldering_wiring_zh.svg                # 实物焊接接线图（中文矢量 SVG）
│   ├── glowstick_assembly_zh.png              # 26 cm 荧光棒内部装配图（中文高清 2000×1088 PNG）
│   ├── glowstick_assembly_zh.svg              # 26 cm 荧光棒内部装配图（中文矢量 SVG）
│   ├── CHANGELOG_20261221.md                  # 固件更新说明：V2.0 → V2.1
│   ├── 实体照片.jpg                            # 实物板卡正反面核对照片（XIAO + HW-290）
│   └── OPTIONAL_UPGRADES.md                   # 选做：BLE MIDI、TinyML AI、灯带/震动/红外
├── firmware/
│   ├── 01_i2c_scanner/
│   │   └── 01_i2c_scanner.ino                 # 第 1 步：接线体检（自动探测磁力计型号）
│   ├── 02_sensor_calibration/
│   │   └── 02_sensor_calibration.ino          # 第 2 步：串口绘图仪观察 6 轴波形
│   ├── 03_stick_main/
│   │   ├── 03_stick_main.ino                  # 主固件：鼓 + 魔棒 + 旋律 + 自动发现 + OTA
│   │   └── gy87_10dof.h                       # 零依赖 10 轴驱动 + 抗冲击姿态融合 + 击打检测
│   └── optional/
│       └── ble_midi_garageband/
│           └── ble_midi_garageband.ino        # 选做：纯蓝牙直连 Mac 库乐队
└── mac_hub/
    ├── server.py                              # 主服务（UDP 自动发现 + 双向调参 + SSE）
    ├── core/
    │   ├── action_runner.py                   # 执行 Mac 快捷键 / 旋钮 / 快捷指令 / Webhook
    │   ├── gesture_engine.py                  # 规则识别 / 双手大招 / DTW 咒语 / CSV 导出
    │   └── midi_bridge.py                     # macOS CoreMIDI 虚拟端口（ctypes 零依赖）
    ├── tools/
    │   └── simulate_sticks.py                 # 无硬件双棒全功能模拟器
    ├── config/
    │   ├── actions.json                       # 动作映射配置（网页保存自动更新）
    │   └── spells.json                        # 录制的自定义 DTW 咒语库
    └── web/
        └── index.html                         # 离线 4 标签页控制台（Web Audio 合成）
```

---

## 三、30 秒零硬件先玩起来

还没有焊板子？现在就能在 Mac 上体验全部 4 个标签页：

```bash
cd /path/to/Drum   # 进入解压后的 Drum 文件夹（或直接双击 start_hub.command）
./start_hub.command --dry-run
```
*(也可以直接运行 `python3 mac_hub/server.py --dry-run`；去掉 `--dry-run` 就会真实控制你的 Mac 音量、音乐与 PPT。)*

网页自动打开 **http://127.0.0.1:8765** 后：
1. 点击右上角 **「开启声音」**。
2. 直接点击鼓垫或按键盘 `A/S/D/F/J/K/L/空格` 打鼓，也可切换顶部标签页体验跟打游戏、循环编曲、鼠标画发光魔法和空气旋律琴键。
3. 新开一个终端窗口，运行双棒全功能模拟器观看自动演示：
   ```bash
   python3 mac_hub/tools/simulate_sticks.py --demo
   ```
   *(还支持 `--discover`、`--beat`、`--knob`、`--combo cross|spread|raise`、`--melody`、`--spell circle`)*

---

## 四、从零到成品的 5 步硬件流程

> 焊接前请务必先看一遍 [docs/HARDWARE_GUIDE.md](docs/HARDWARE_GUIDE.md) 与 [docs/CIRCUIT_DESIGN.md](docs/CIRCUIT_DESIGN.md)（特别是 **`3.3V` 供电** 和 **电池红黑正负极与船型开关接法**）！想先用 USB 供电 + 面包板免电池验证？直接看 [docs/BREADBOARD_USB_TEST.md](docs/BREADBOARD_USB_TEST.md)。

### 第 1 步：焊排针 + 安装 Arduino IDE 2.x
1. 只焊排针（**先别焊电池**），扣好黑色 U.FL 贴片天线，用 USB-C 数据线连电脑。
2. 打开 Arduino IDE 2.x → `Settings` → `Additional boards manager URLs` 添加：
   ```text
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
3. 开发板管理器安装 **`esp32` (by Espressif Systems)**；开发板选 **`XIAO_ESP32C3`**，`Tools -> USB CDC On Boot` 设为 **`Enabled`**。
4. 库管理器安装 **`MPU6050_light`**（作者：`rfetick`）——主固件只需这 1 个库。

### 第 2 步：硬件体检（`01_i2c_scanner`）
打开 `firmware/01_i2c_scanner/01_i2c_scanner.ino` 上传并打开串口监视器（`115200`）。
看到 `0x68`（MPU6050）、`0x77`（BMP180）以及 **`0x1E`（HMC5883L）/ `0x0D`（QMC5883L）/ `0x2C`（QMC5883P）** 之一，且按下按钮打印 `D2 = LOW`，即代表硬件接线 100% 正常。

### 第 3 步：烧录主固件（`03_stick_main`）
打开 `firmware/03_stick_main/03_stick_main.ino`，**只需改顶部 3 行**：
```cpp
const char* WIFI_SSID  = "你的2.4GHz WiFi名"; // 手机热点记得开“最大兼容性”
const char* WIFI_PASS  = "你的WiFi密码";
const char  STICK_SIDE = 'R';                 // 右手填 'R'，烧录左手时改成 'L'
```
*(无需手填 Mac IP，开机自动发现！若路由器禁用局域网广播，才需填入 `STATIC_MAC_IP`。)*

上传后**把棒子平放在桌上静止约 1 秒**再拿起（开机校准）。然后在网页抬起棒尖，确认「姿态」里的 `Pitch` 变为**正数**；若为负数，到「设置」切换「反转上下挥击方向」。

### 第 4 步：网页做「10 秒 8 字校准」& 试玩四大模式
1. 启动 `./start_hub.command` 后，两根棒子会自动在网页右上角亮起绿灯。
2. 切到第 4 个标签页 **「设置」** → 点击 **「10 秒 8 字校准」**，拿着棒子在空中以中等速度画**立体的“8”字**（让棒尖朝上下左右前后都转到），远离音箱/电脑/钢桌。完成后自动识别磁力计轴向、开启 9 轴防飘并存入闪存；失败时串口会提示原因，重做即可。*(从 V2.0 升级到 V2.1 的棒子必须重做一次。)*
3. 没打过鼓？见 [GESTURES_GUIDE.md 第二节「架子鼓模式：零基础完整打法」](docs/GESTURES_GUIDE.md)（认识 8 个鼓 → 精确鼓阵地图 → 6 个分步练习 → 排查表）。一句话版：平放开机 → 指向正前方单击回正 → 往下挥并在鼓面位置刹停，停在高处 = 镲。
4. *(可选)* 点击右上角 **「MIDI」**，打开 Mac 自带「库乐队 GarageBand」新建软件乐器轨道，即可直接借用专业真鼓与乐器音色。

### 第 5 步：焊上电池 & 装进荧光棒
按 [docs/HARDWARE_GUIDE.md](docs/HARDWARE_GUIDE.md) 焊好背面 `BAT+ / BAT-`（黑线直连 `BAT-`，红线经**船型开关 `SW2`** 接 `BAT+`），并包好防压海绵固定进荧光棒。开关按向 **`I`** 为开机，按向 **`O`** 为断电；**插 USB-C 充电时开关必须在 `I`**。装壳后依然可以在网页拖滑块实时调参，或通过 Arduino IDE 网络端口（`AirDrum-L` / `AirDrum-R`）**Wi-Fi OTA 无线更新固件**。

---

## 五、一颗按钮操作速查表

> 看不懂网页里的 `SWIPE_RIGHT`、`COMBO_CROSS` 等英文手势代码？请直接查看图文大白话说明书：[docs/GESTURES_GUIDE.md](docs/GESTURES_GUIDE.md)。

| 操作 | 🥁 架子鼓模式 | ✨ 魔棒模式 | 🎶 旋律模式 |
| :--- | :--- | :--- | :--- |
| **单击** | 回正鼓面中心方向（重置 Yaw） | — | — |
| **双击** | 切换到「魔棒模式」 | 切换回「架子鼓模式」 | 切换回「架子鼓模式」 |
| **三击** | 切换到「旋律模式」 | 切换到「旋律模式」 | 切换到「旋律模式」 |
| **按住挥动** | 挥击触发 **底鼓 (Kick)** | 挥动松开识别手势/咒语；**左手纯拧手腕** = 连续调音量 | 右手按住上下移动发声；左手倾斜控制音量 |

---

## 六、常见问题快速排查

| 现象 | 解决办法 |
| :--- | :--- |
| 串口监视器一片空白 | Arduino 菜单 `Tools -> USB CDC On Boot` 改为 `Enabled` 后重新上传。 |
| `01_i2c_scanner` 找不到 `0x68` | 检查是否接 `3.3V`（不是 `VCC_IN`）、`D4=SDA / D5=SCL` 有无接反、排针有无虚焊连锡。 |
| 连不上 Wi-Fi | ESP32-C3 只支持 **2.4GHz Wi-Fi**；确认密码正确且已扣好黑色贴片天线。 |
| 连上 Wi-Fi 但网页显示离线 | 检查 Mac 防火墙是否放行 Python UDP `4210` 端口；若路由器禁广播，在 `03_stick_main.ino` 填入 `STATIC_MAC_IP`。 |
| 挥棒方向反了 / 太容易误响 | 不用拆壳改代码！直接去网页第 4 个标签页调滑块、勾选「对调/反转」并点击「下发并保存到棒子」。 |
| PPT 翻页或键盘模拟无反应 | 到 Mac **系统设置 → 隐私与安全性 → 辅助功能** 中勾选运行本程序的终端或 VS Code。 |
| 网页没声音 | 浏览器要求用户先点击一次页面，点右上角 **「开启声音」** 即可。 |

---

## 七、参考的开源项目与依赖库

本项目代码针对 **XIAO ESP32-C3 + GY-87 + macOS** 量身编写，设计思路参考以下开源项目：
- **空气架子鼓**：[Arpanmondalz/Space-Drums](https://github.com/Arpanmondalz/Space-Drums)、[araa47/esp32_midi_over_ble](https://github.com/araa47/esp32_midi_over_ble)、[max22-/ESP32-BLE-MIDI](https://github.com/max22-/ESP32-BLE-MIDI)
- **智能控制魔棒**：[dimo333/Electromagic_Wand_ESP32](https://github.com/dimo333/Electromagic_Wand_ESP32)、[flooxo/MagicWand-Gesture-recognition](https://github.com/flooxo/MagicWand-Gesture-recognition)、[stefan-spiss/MagicWand-TFLite-ESP32-MPU6050](https://github.com/stefan-spiss/MagicWand-TFLite-ESP32-MPU6050)
- **必需 Arduino 库**：[rfetick/MPU6050_light](https://github.com/rfetick/MPU6050_light)（选做蓝牙固件额外需要 `ESP32-BLE-MIDI` + `NimBLE-Arduino`）
