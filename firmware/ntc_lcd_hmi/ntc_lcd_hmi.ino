// LX ESP32 数据采集节点 - v3 触屏 HMI 版（NTC 温度 + SW3 + LED + 本地触屏界面 + 串口 JSON）
// 屏幕：ST7789 240x280（横屏显示 280x240，Adafruit setRotation(3)，视觉方向已实测确认）
// 触摸：CST816T I2C（SDA=23, SCL=22, 地址 0x15），使用四点实测校准系数换算屏幕坐标
// 串口：115200，兼容电脑端 PySide6 上位机 mini_monitor.py：
//   上行采样：{"ts":1234,"ntc_raw":1972,"temp":23.8,"btn":0}（USB TX 暂停时停止发送采样，屏幕仍实时刷新）
//   上行应答：{"ack":"set_interval",...} / {"ack":"pong"} / {"ack":"set_limit",...} / {"ack":"stream",...}
//   下行命令：SET_INTERVAL 200、PING、SET_LIMIT 28.5、STREAM 0 / STREAM 1（均以 \n 结尾）

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

// ---------------- 引脚定义（原理图 + 厂商源码核对） ----------------
const int PIN_NTC = 36;   // ADC1_CH0，分压 3.3V--NTC--IO36--10K--GND
const int PIN_BTN = 39;   // SW3，纯输入脚，板载外部 10K 上拉，按下=0（须用 INPUT）
const int PIN_LED = 27;   // 高电平亮

const int TFT_CS   = 5;
const int TFT_DC   = 17;
const int TFT_RST  = 21;
const int TFT_SCK  = 18;
const int TFT_MOSI = 19;
const int TFT_BL   = 26;  // 背光高电平亮（与 JP3 WS2812 共用，用屏时勿插灯环）

const int TP_SDA = 23;
const int TP_SCL = 22;
const uint8_t TP_ADDR = 0x15;

const int LCD_W = 280;
const int LCD_H = 240;

// 触摸四点校准系数（实测采集，笔迹已验证准确）
const float TP_CX[3] = {0.04853f, 1.07792f, -17.82f};
const float TP_CY[3] = {-0.95331f, -0.06187f, 232.67f};

// ---------------- 界面布局坐标（与触摸命中区域严格一致） ----------------
const int BTN_Y = 103, BTN_H = 34;
const int BX_MINUS = 4,  BW_MINUS = 86;   // x: 4..90
const int BX_PLUS  = 97, BW_PLUS  = 86;   // x: 97..183
const int BX_STRM  = 190, BW_STRM = 86;   // x: 190..276

const int PX = 4, PY = 154, PW = 272, PH = 82;  // 曲线绘制区 y: 154..236

const uint16_t C_PANEL = 0x18E6;   // 深蓝灰面板色（RGB565）
const uint16_t C_DIM   = 0x7BEF;   // 灰色说明文字

Adafruit_ST7789 tft = Adafruit_ST7789(&SPI, TFT_CS, TFT_DC, TFT_RST);

// ---------------- 运行状态 ----------------
unsigned long sampleIntervalMs = 200;
unsigned long lastSampleMs = 0;
String cmdBuf = "";

float tempLimit = 30.0f;         // 超温阈值（℃）
float lastTemp = NAN;
int lastRaw = 0;
int lastBtn = 0;
bool streamEnabled = true;       // USB 串口采样流开关（屏幕 PAUSE 按钮控制）

// 曲线环形缓冲
const int HIST_N = 135;
float hist[HIST_N];
int histCount = 0;
int histHead = 0;                // 下一个写入位置（满时指向最老数据）

// ---------------- 触摸底层读取 ----------------
bool tpReadRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(TP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(TP_ADDR, len);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// 返回是否有手指按下，并输出校准后的屏幕坐标 x(0~279)、y(0~239)
bool readTouchScreen(int16_t &x, int16_t &y) {
  uint8_t count = 0;
  if (!tpReadRegs(0x02, &count, 1) || count != 1) return false;
  uint8_t bx[2] = {0}, by[2] = {0};
  if (!tpReadRegs(0x03, bx, 2) || !tpReadRegs(0x05, by, 2)) return false;

  int rx = ((bx[0] & 0x0F) << 8) | bx[1];
  int ry = ((by[0] & 0x0F) << 8) | by[1];

  float fx = TP_CX[0] * rx + TP_CX[1] * ry + TP_CX[2];
  float fy = TP_CY[0] * rx + TP_CY[1] * ry + TP_CY[2];
  int ix = (int)(fx + (fx >= 0 ? 0.5f : -0.5f));
  int iy = (int)(fy + (fy >= 0 ? 0.5f : -0.5f));

  x = constrain(ix, 0, LCD_W - 1);
  y = constrain(iy, 0, LCD_H - 1);
  return true;
}

bool inRect(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x <= rx + rw && y >= ry && y <= ry + rh;
}

// ---------------- NTC 温度换算（B 值公式） ----------------
float readTempC(int &rawOut) {
  rawOut = analogRead(PIN_NTC);
  long mvSum = 0;
  for (int i = 0; i < 4; i++) mvSum += analogReadMilliVolts(PIN_NTC);
  float mv = mvSum / 4.0f;
  if (mv <= 0 || mv >= 3200) return NAN;
  float r = 10000.0f * mv / (3300.0f - mv);      // 10K 分压电阻
  return 1.0f / (1.0f / 298.15f + log(r / 10000.0f) / 3950.0f) - 273.15f;
}

// ---------------- 界面绘制 ----------------
void drawHeader() {
  tft.fillRect(0, 0, LCD_W, 24, C_PANEL);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  tft.setCursor(8, 4);
  tft.print("LX ESP32 DAQ");

  uint16_t badgeBg = streamEnabled ? ST77XX_GREEN : ST77XX_ORANGE;
  tft.fillRoundRect(190, 3, 86, 18, 3, badgeBg);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_BLACK);
  tft.setCursor(196, 8);
  tft.print(streamEnabled ? "USB TX: ON " : "USB TX: PAUSE");
}

void drawTempArea() {
  bool over = (!isnan(lastTemp) && lastTemp > tempLimit);
  uint16_t valColor = over ? ST77XX_RED : ST77XX_CYAN;

  tft.fillRect(10, 41, 158, 37, ST77XX_BLACK);
  tft.setTextSize(5);
  tft.setTextColor(valColor);
  tft.setCursor(12, 42);
  if (isnan(lastTemp)) tft.print("--.-");
  else tft.print(lastTemp, 1);

  tft.fillRect(8, 84, 160, 12, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(12, 86);
  tft.print("raw:");
  tft.print(lastRaw);
  tft.print("  SW3:");
  tft.print(lastBtn);
}

void drawLimitArea() {
  bool over = (!isnan(lastTemp) && lastTemp > tempLimit);
  tft.fillRect(180, 44, 92, 28, ST77XX_BLACK);
  tft.setTextSize(3);
  tft.setTextColor(ST77XX_YELLOW);
  tft.setCursor(184, 46);
  tft.print(tempLimit, 1);

  tft.fillRect(180, 77, 92, 14, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(186, 80);
  if (isnan(lastTemp)) {
    tft.setTextColor(C_DIM);
    tft.print("NO DATA");
  } else if (over) {
    tft.setTextColor(ST77XX_RED);
    tft.print("!! OVER TEMP");
  } else {
    tft.setTextColor(ST77XX_GREEN);
    tft.print("STATUS OK");
  }
}

void drawStaticFrames() {
  tft.fillScreen(ST77XX_BLACK);
  // 温度框
  tft.drawRect(4, 27, 168, 73, ST77XX_CYAN);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(12, 30);
  tft.print("TEMP (C)");
  // 阈值框
  tft.drawRect(176, 27, 100, 73, ST77XX_CYAN);
  tft.setTextColor(C_DIM);
  tft.setCursor(184, 30);
  tft.print("LIMIT (C)");
  // 曲线区外框
  tft.drawRect(PX, PY, PW, PH, C_DIM);
}

void drawButton(int x, int w, const char *label, uint16_t bg, uint16_t border) {
  tft.fillRect(x, BTN_Y, w, BTN_H, bg);
  tft.drawRect(x, BTN_Y, w, BTN_H, border);
  tft.setTextSize(2);
  tft.setTextColor(ST77XX_WHITE);
  int tw = strlen(label) * 12;
  tft.setCursor(x + (w - tw) / 2, BTN_Y + (BTN_H - 16) / 2);
  tft.print(label);
}

void drawButtons() {
  drawButton(BX_MINUS, BW_MINUS, "Lim -", C_PANEL, ST77XX_CYAN);
  drawButton(BX_PLUS,  BW_PLUS,  "Lim +", C_PANEL, ST77XX_CYAN);
  if (streamEnabled) {
    drawButton(BX_STRM, BW_STRM, "PAUSE", tft.color565(20, 80, 45), ST77XX_GREEN);
  } else {
    drawButton(BX_STRM, BW_STRM, "START", tft.color565(95, 55, 10), ST77XX_ORANGE);
  }
}

void pushHist(float t) {
  hist[histHead] = t;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

int curveY(float v, float lo, float hi) {
  float r = (v - lo) / (hi - lo);
  if (r < 0) r = 0;
  if (r > 1) r = 1;
  int y = (PY + PH - 3) - (int)(r * (PH - 6));
  return y;
}

void drawCurve() {
  float lo = tempLimit, hi = tempLimit;
  if (histCount > 0) {
    lo = hi = hist[(histHead - histCount + HIST_N) % HIST_N];
    for (int i = 0; i < histCount; i++) {
      float v = hist[(histHead - histCount + i + HIST_N) % HIST_N];
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
  }
  if (lo > tempLimit) lo = tempLimit;
  if (hi < tempLimit) hi = tempLimit;
  lo -= 1.0f;
  hi += 1.0f;
  if (hi - lo < 4.0f) hi = lo + 4.0f;

  // 曲线区顶部标尺说明
  tft.fillRect(6, 141, PW, 11, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(8, 143);
  tft.print(sampleIntervalMs);
  tft.print("ms tap=clear");

  tft.fillRect(162, 141, 114, 11, ST77XX_BLACK);
  tft.setCursor(172, 143);
  tft.print(hi, 1);
  tft.print("/");
  tft.print(lo, 1);
  tft.print("C");

  // 清空并重画曲线内部
  tft.fillRect(PX + 1, PY + 1, PW - 2, PH - 2, ST77XX_BLACK);

  // 阈值黄色虚线
  int ty = curveY(tempLimit, lo, hi);
  for (int x = PX + 3; x < PX + PW - 4; x += 7) {
    tft.drawLine(x, ty, x + 3, ty, ST77XX_YELLOW);
  }

  // 折线
  for (int i = 1; i < histCount; i++) {
    float v0 = hist[(histHead - histCount + i - 1 + HIST_N) % HIST_N];
    float v1 = hist[(histHead - histCount + i + HIST_N) % HIST_N];
    int x0 = PX + 3 + (int)((long)(i - 1) * (PW - 8) / (HIST_N - 1));
    int x1 = PX + 3 + (int)((long)i * (PW - 8) / (HIST_N - 1));
    uint16_t col = (v1 > tempLimit) ? ST77XX_RED : ST77XX_GREEN;
    tft.drawLine(x0, curveY(v0, lo, hi), x1, curveY(v1, lo, hi), col);
  }
}

// ---------------- 串口命令（与上位机协议兼容） ----------------
void processCommand(const String &cmd) {
  if (cmd.startsWith("SET_INTERVAL")) {
    String arg = cmd.substring(12);
    arg.trim();
    long v = arg.toInt();
    if (v < 20) v = 20;
    if (v > 5000) v = 5000;
    sampleIntervalMs = (unsigned long)v;
    drawCurve();   // 刷新屏幕曲线栏左上角的周期显示
    Serial.printf("{\"ack\":\"set_interval\",\"interval_ms\":%lu}\n", sampleIntervalMs);
  } else if (cmd.startsWith("SET_LIMIT")) {
    String arg = cmd.substring(9);
    arg.trim();
    float v = arg.toFloat();
    if (v < -10) v = -10;
    if (v > 85) v = 85;
    tempLimit = v;
    drawLimitArea();
    drawCurve();
    Serial.printf("{\"ack\":\"set_limit\",\"limit_c\":%.1f}\n", tempLimit);
  } else if (cmd.startsWith("STREAM")) {
    String arg = cmd.substring(6);
    arg.trim();
    streamEnabled = (arg.toInt() != 0);
    drawHeader();
    drawButtons();
    Serial.printf("{\"ack\":\"stream\",\"on\":%d}\n", streamEnabled ? 1 : 0);
  } else if (cmd == "PING") {
    Serial.println("{\"ack\":\"pong\"}");
  } else if (cmd.length() > 0) {
    Serial.println("{\"ack\":\"error\",\"msg\":\"unknown_cmd\"}");
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdBuf.length() > 0) {
        processCommand(cmdBuf);
        cmdBuf = "";
      }
    } else if (cmdBuf.length() < 64) {
      cmdBuf += c;
    }
  }
}

void handleTouch() {
  static bool wasTouching = false;
  static unsigned long lastActionMs = 0;
  uint32_t now = millis();

  int16_t x = 0, y = 0;
  bool down = readTouchScreen(x, y);
  if (!down) {
    wasTouching = false;      // 松手后解锁，下一次按下再触发
    return;
  }
  if (wasTouching) return;    // 按住不连发
  if (now - lastActionMs < 150) return;

  wasTouching = true;
  lastActionMs = now;

  if (inRect(x, y, BX_MINUS, BTN_Y, BW_MINUS, BTN_H)) {
    tempLimit -= 0.5f;
    if (tempLimit < -10.0f) tempLimit = -10.0f;
    drawLimitArea();
    drawCurve();
    drawButtons();
    Serial.printf("{\"ack\":\"touch_limit\",\"limit_c\":%.1f}\n", tempLimit);
  } else if (inRect(x, y, BX_PLUS, BTN_Y, BW_PLUS, BTN_H)) {
    tempLimit += 0.5f;
    if (tempLimit > 85.0f) tempLimit = 85.0f;
    drawLimitArea();
    drawCurve();
    drawButtons();
    Serial.printf("{\"ack\":\"touch_limit\",\"limit_c\":%.1f}\n", tempLimit);
  } else if (inRect(x, y, BX_STRM, BTN_Y, BW_STRM, BTN_H)) {
    streamEnabled = !streamEnabled;
    drawHeader();
    drawButtons();
    Serial.printf("{\"ack\":\"stream\",\"on\":%d}\n", streamEnabled ? 1 : 0);
  } else if (inRect(x, y, PX, PY, PW, PH)) {
    // 点曲线区清空历史曲线
    histCount = 0;
    histHead = 0;
    drawCurve();
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(PIN_BTN, INPUT);      // GPIO39 无内部上拉，板载外部 10K
  pinMode(PIN_LED, OUTPUT);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
  SPI.begin(TFT_SCK, -1, TFT_MOSI, TFT_CS);
  tft.init(240, 280, SPI_MODE0);
  tft.setRotation(3);
  tft.invertDisplay(true);

  Wire.begin(TP_SDA, TP_SCL, 300000);

  drawStaticFrames();
  drawHeader();
  drawButtons();
  drawLimitArea();
  drawTempArea();
  drawCurve();

  Serial.println("{\"hello\":\"lx-esp32-lcd-hmi\"}");
  lastSampleMs = millis();
}

void loop() {
  pollSerial();      // 串口命令随时响应
  handleTouch();     // 触摸按钮轮询

  uint32_t now = millis();
  static uint32_t lastCurveMs = 0;

  if (now - lastSampleMs >= sampleIntervalMs) {
    lastSampleMs = now;

    int raw = 0;
    float t = readTempC(raw);
    int btn = (digitalRead(PIN_BTN) == LOW) ? 1 : 0;
    lastTemp = t;
    lastRaw = raw;
    lastBtn = btn;

    bool over = (!isnan(t) && t > tempLimit);
    digitalWrite(PIN_LED, (btn == 1 || over) ? HIGH : LOW);  // 按键或超温亮灯

    // 屏幕本地实时显示始终更新（即使暂停了 USB 数据流）
    drawTempArea();
    drawLimitArea();

    if (!isnan(t)) pushHist(t);
    if (now - lastCurveMs >= 300) {
      lastCurveMs = now;
      drawCurve();
    }

    // USB 串口数据流（格式与电脑上位机完全兼容）
    if (streamEnabled) {
      Serial.printf("{\"ts\":%lu,\"ntc_raw\":%d,\"temp\":%.1f,\"btn\":%d}\n",
                    now, raw, isnan(t) ? -99.9f : t, btn);
    }
  }
}
