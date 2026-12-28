# ESP32 触屏数据采集节点与双端协同上位机（esp32-daq）

基于 **ESP32-WROOM-32E（Arduino C++）** 与 **Python（PySide6 + pyqtgraph + pyserial）** 的传感器数据采集与自动化测试项目。系统包含 **PC 上位机** 与 **开发板触屏本地 HMI** 两端：两端通过 USB 串口以 JSON 行通信，支持**阈值双向同步、采样周期下发、本地/远程双端监控**，并能一键执行定时自动测试、导出 CSV 与 PASS/FAIL Markdown 测试报告。

## 演示与截图

### PC 上位机运行实拍

![上位机运行截图](docs/images/main_window.png)

### 自动测试运行演示（约 22 秒，含阈值双向同步与报警切换）

![演示动图](docs/images/demo.gif)

> 高清视频版：[docs/images/demo.mp4](docs/images/demo.mp4)（约 22 秒）

### 开发板触屏本地 HMI

![开发板触屏界面实拍](docs/images/touch_hmi.jpg)

## 核心功能

### 下位机（ESP32 固件 `ntc_lcd_hmi`）

- **传感器采集**：NTC 热敏电阻（10KΩ、B=3950，带芯片校准的 `analogReadMilliVolts` + B 值公式换算温度），按键 SW3 状态采集，板载 LED 报警/按键指示。
- **触屏本地 HMI**（ST7789 240×280 横屏显示 + CST816T 电容触摸，基于 Adafruit GFX 自绘界面）：
  - 实时温度大字显示（超温变红）、ADC 原始值与按键状态显示；
  - 阈值设定显示与 **`Lim -` / `Lim +` 触摸按钮**（步进 0.5℃，范围 -10~85℃）；
  - **`PAUSE` / `START` 触摸按钮**：控制 USB 串口采样流开关（暂停时本地屏幕照常刷新温度与曲线，实现板子控制电脑数据源）；
  - **实时温度曲线 + 阈值黄色虚线**（超温段变红，点击曲线区清空重画），曲线栏显示当前采样周期；
  - **4 点触摸校准**：使用实测校准系数做坐标变换，触控位置精确对应显示。
- **串口命令解析**：`millis()` 非阻塞定时 + 串口缓存按行解析命令，随时响应上位机命令。

### 上位机（Python + PySide6，v0.7）

- 串口枚举、打开/关闭；`QThread` 子线程阻塞读串口 + Qt 信号槽跨线程投递，界面不卡顿；写串口加锁防多行交错。
- 实时曲线：温度（℃）与按键（0/1 阶梯）双图，60 秒滑动窗口。
- 超温阈值：输入框与图上**可拖动黄虚线**双向同步；超温实时标红提示。
- **双端阈值同步**：
  - PC 改输入框或拖黄虚线 → 250ms 防抖自动下发 `SET_LIMIT` → 板子屏幕阈值与曲线同步更新并回执；
  - 板子触屏按 `Lim ±` → 板子上报 `touch_limit` → PC 阈值框与黄虚线自动跟随更新；
  - 使用 `_limit_guard` 标志位阻断回环重发；打开串口收到 `hello` 时自动把 PC 当前阈值与采样周期对齐到开发板。
- 采样周期下发（20~5000 ms）：PC 下发 `SET_INTERVAL` 后，板子屏幕曲线栏周期值同步刷新。
- **采集状态机**：IDLE / RUNNING / PAUSED；支持开始、暂停、继续（追加写同一 CSV）、结束；逐行 `flush()` 防丢数据。
- **一键自动测试**：设定 5~3600 s，自动建 CSV、倒计时、结束自动生成 Markdown 报告（PASS/FAIL）并弹出摘要。

## 系统架构

```text
                   ┌─────────────── 开发板（ESP32-WROOM-32E） ───────────────┐
  NTC (GPIO36) ──> │  NTC 换算 / 按键 SW3 / LED / millis 非阻塞定时          │
  SW3 (GPIO39) ──> │  ST7789 触屏本地 HMI：温度、阈值、曲线、PAUSE/阈值按钮  │
                   └──────────────────────┬─────────────────────────────────┘
                                          │ USB 串口（CH340, 115200, JSON 一行一帧）
                                          │ 上行：采样 JSON / ack / 触屏事件上报
                                          │ 下行：SET_INTERVAL / SET_LIMIT / STREAM / PING
                                          ▼
                   ┌──────────── Python 上位机（PySide6） ────────────────────┐
                   │  SerialReader(QThread)：后台读串口 + 加锁写命令          │
                   │  主线程 on_line：协议分流、状态机、双端阈值同步(_guard)   │
                   │  pyqtgraph：实时曲线 60s 窗口                            │
                   │  CSV 落盘 + 自动测试报告（Markdown PASS/FAIL）           │
                   └────────────────────────────────────────────────────────┘
```

## 硬件与引脚

引脚均已对照开发板原理图（1.1）与厂商例程核实：

| 外设 | 接口 | GPIO | 说明 |
|---|---|---|---|
| NTC（10K, B=3950） | JP4 | GPIO36 (ADC1_CH0) | 3.3V—NTC—IO36—10K—GND；开路/超量程时温度报 `-99.9` |
| 板载按键 SW3 | 按键 | GPIO39 | 按下为低电平（代码转为 `btn=1`）；纯输入脚无内部上拉，板载外部 10K 上拉，故 `pinMode(INPUT)` |
| 板载 LED | — | GPIO27 | 高电平亮；按键按下或超温时点亮 |
| 屏幕 ST7789V（1.69", 240×280） | 板载 LCD 排线座 | SCK=18, MOSI=19, CS=5, DC=17, RST=21 | 4 线 SPI（Mode 0）；横屏 `setRotation(3)`（MADCTL=0x60，逻辑 280×240） |
| 屏幕背光 BL | — | GPIO26 | 高电平亮；**与 JP3 WS2812 灯环共用 GPIO26**，用屏时勿插 WS2812 灯环 |
| 触摸 CST816T | 板载 LCD 排线座 | SDA=23, SCL=22 | I2C 地址 `0x15`，寄存器 0x02 点数 / 0x03 X / 0x05 Y（各 12 位） |

## 两种固件说明

仓库提供两份固件，**默认推荐触屏完整版**：

| 固件路径 | 适用场景 | 说明 |
|---|---|---|
| `firmware/ntc_lcd_hmi/ntc_lcd_hmi.ino` | **完整项目（推荐）** | 触屏 HMI + 阈值双向同步 + 采样流控制 + 全部串口命令，与 PC v0.7 完整联动 |
| `firmware/ntc_btn/ntc_btn.ino` | 无屏快速验证 / 最小采集 | 仅串口输出 NTC 温度与按键，支持 `SET_INTERVAL` 和 `PING`；不支持 `SET_LIMIT` 与触屏同步（连接 PC v0.7 时采集/曲线/CSV/自动测试仍可用） |

## 串口协议

115200 bps，UTF-8，`\n` 结尾。

### 上行（ESP32 → PC）

- 启动标识：`{"hello":"lx-esp32-lcd-hmi"}`（PC 收到后自动下发当前阈值与采样周期做初始对齐）
- 采样帧：`{"ts":34922,"ntc_raw":1972,"temp":23.8,"btn":0}`
- 命令应答与同步上报：
  - `{"ack":"set_interval","interval_ms":500}`
  - `{"ack":"set_limit","limit_c":28.5}` —— PC 下发阈值确认
  - `{"ack":"touch_limit","limit_c":29.0}` —— 板子触屏改阈值主动上报，PC 据此同步界面
  - `{"ack":"stream","on":0}` —— 串口采样流开关状态变化
  - `{"ack":"pong"}` / `{"ack":"error","msg":"unknown_cmd"}`

### 下行（PC → ESP32）

| 命令 | 作用 |
|---|---|
| `SET_INTERVAL 500` | 设置采样周期 500 ms（限幅 20~5000），刷新屏幕周期显示并返回 `set_interval` 回执 |
| `SET_LIMIT 28.5` | 设置板端超温阈值（限幅 -10~85℃），刷新屏幕显示并返回 `set_limit` 回执 |
| `STREAM 0` / `STREAM 1` | 暂停 / 恢复向电脑发送采样 JSON（本地屏幕始终刷新） |
| `PING` | 链路心跳测试，返回 `pong` |

## 快速开始

### 1. 烧录固件（Arduino IDE 2.x）

1. 在开发板管理器安装 **esp32 by Espressif Systems**（本项目实测核心版本 `4.0.0`）。
2. 在库管理器安装 **`Adafruit ST7735 and ST7789 Library`**（实测 `1.12.0`），依赖 `Adafruit GFX Library`、`Adafruit BusIO` 会自动安装。若只烧无屏版 `ntc_btn.ino` 则无需安装屏幕库。
3. 用 Arduino IDE 打开 `firmware/ntc_lcd_hmi/ntc_lcd_hmi.ino`，选择 **ESP32 Dev Module** 与对应 COM 口上传。
4. 若上传卡在 `Connecting...`：按住 `SW2(BOOT)` → 点一下 `SW1(RST)` → 松开 `SW2` → 重新上传。
5. 烧完后**关闭 Arduino 串口监视器**（串口独占，否则上位机打不开 COM 口）。

> 命令行编译烧录（可选）：使用 Arduino IDE 自带 `arduino-cli`，`arduino-cli compile --fqbn esp32:esp32:esp32 <路径>`、`arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 <路径>`。

### 2. 运行上位机

需要 Python 3.10+（实测 Miniconda Python `3.10.20`、PySide6 `6.12.1`、pyqtgraph `0.14.0`、pyserial `3.5`）。

```bash
python -m pip install -r requirements.txt
python host/mini_monitor.py
```

> 若使用 PyCharm，请确认项目解释器指向已安装依赖的 Python（而不是新建的空 `.venv`）。

### 3. 推荐演示流程（适合录屏/面试演示）

1. 打开串口 → 日志显示已把采样周期、阈值自动对齐到板子；
2. 在电脑拖动温度图上的黄色虚线 → 板子屏幕阈值同步变化；
3. 在板子屏幕上按 `Lim +` / `Lim -` → 电脑端阈值输入框和黄虚线同步跟随；
4. 设置采样周期为 500 点「下发」→ 板子屏幕曲线栏周期变为 500ms；
5. 在板子上按 `PAUSE` → 板子屏幕仍刷新温度但电脑停止收到新数据，再按 `START` 恢复；
6. 电脑上点击「自动测试」（默认 10 s）→ 结束后查看自动生成的 PASS 报告。

## 自动测试判定逻辑

- **理论样本数** `expected = max(1, round(目标时长s × 1000 / 设定周期ms))`
- **样本完整度** `min(100, 实收样本数 / expected × 100%)`
- **采样间隔**由设备时间戳 `ts` 差值计算（平均 / 最大间隔，反映下位机真实发送节奏，而非 PC 接收抖动）。
- **按键次数**按 `btn` 0→1 上升沿计数。
- **PASS 条件（针对采集链路质量）**：
  1. 样本完整度 ≥ 98%；
  2. 最大采样间隔 ≤ 3 × 设定采样周期（无长时间断流）。

> 注意：「超温样本数」是按报告生成时的最终阈值单独统计的观测指标，不直接决定链路 PASS/FAIL；若中途改动过阈值，该项反映的是最终阈值口径下的统计值。

仓库附带本次真实运行（v0.7 上位机 + `ntc_lcd_hmi` 固件，20 s 自动测试）产生的报告与数据：

- [样例测试报告](docs/sample_report.md)：实收 100 / 应到 100，完整度 100%，平均间隔 200.7 ms、最大 248 ms，结论 **PASS**
- [样例 CSV 数据](docs/sample_data.csv)

## 目录结构

```text
esp32-daq/
├── firmware/
│   ├── ntc_lcd_hmi/ntc_lcd_hmi.ino   # 主推：触屏 HMI + 双端同步固件
│   └── ntc_btn/ntc_btn.ino           # 备选：无屏最小采集固件
├── host/mini_monitor.py              # Python 上位机（v0.7，单文件）
├── docs/
│   ├── images/
│   │   ├── main_window.png           # PC 上位机截图
│   │   ├── touch_hmi.jpg             # 开发板触屏实拍
│   │   ├── demo.gif                  # 演示动图
│   │   └── demo.mp4                  # 高清演示视频
│   ├── sample_report.md              # 真实自动测试报告样例
│   └── sample_data.csv               # 对应 CSV 样例
├── requirements.txt
└── README.md
```

## 踩坑与解决记录（面试可直接展开）

1. **NTC 恒为 4095 / 温度异常低**：代表 ADC 饱和（分压点接近 3.3V），原因是 NTC 未插或接触不良，而非引脚错误；插紧后回到正常分压区间。代码对超量程返回 `-99.9` 做保护。
2. **GPIO39 上拉警告**：GPIO39 为 input-only 脚，无内部上拉（打印 `input-only pad has no internal PU`），改 `INPUT` 使用板载外部 10K 上拉后消除。
3. **屏幕横屏偏移与触摸坐标翻转**：
   - ST7789 物理显存 240×320，240×280 面板竖屏行偏移 20；切横屏后旋转矩阵与触摸原始坐标方向不一致，手推映射出现两轴反向。
   - 解决：做**四点实测校准**，确定屏幕 X 对应芯片 `rawY`、屏幕 Y 对应反相 `rawX` 的真实关系，并将实测仿射系数固化到固件，触控一次对齐。
4. **背光引脚复用**：背光 BL 占用 GPIO26，与 JP3 WS2812 灯环信号脚相同；文档明确互斥使用，避免灯环与背光互相干扰。
5. **串口读写卡界面**：读串口阻塞 IO 放进 `QThread`，通过 Qt `Signal` 回主线程处理；写命令加互斥锁，避免多线程写字节流串包。
6. **双端阈值同步死循环风险**：两端都能改同一参数时，直接互相 setValue 会触发无限循环重发。采用「`_limit_guard` 标志阻断回写重发 + 250ms 单发防抖」解决打字中间值和回环问题，打开串口通过 `hello` 握手做初始状态对齐。
7. **中途拔线/暂停丢数据**：CSV 每行 `flush()`，暂停关闭句柄、继续以 `"a"` 模式追加且不重写表头；关闭串口或退出程序时自动结束采集并关闭文件。

## 后续可扩展方向

- 接入 HC-SR04 超声波（JP2，Trig=32/Echo=33）或 DHT11 湿度（JP1，IO25），屏幕分页显示多通道数据；
- 串口帧增加序号与 CRC 校验，统计并报告丢包率；
- 为协议解析与报告统计模块补充 pytest 单元测试，并支持通过命令行参数无界面跑自动测试（CI 友好）。
