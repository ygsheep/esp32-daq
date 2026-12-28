// LX ESP32 数据采集节点 - v4 多传感器触屏 HMI 版
// 通道：NTC 温度(GPIO36) + DHT11 温湿度(GPIO25) + SR602 人体感应(GPIO34) + SW3 按键(GPIO39)
// 屏幕：ST7789 横屏 280x240（setRotation(3)），CST816T 触摸（SDA=23, SCL=22，四点实测校准系数）
// 依赖库：Adafruit ST7735 and ST7789 Library、DHT sensor library（库管理器均可安装）
// 串口 115200（兼容 PySide6 上位机 mini_monitor.py）：
//   采样 JSON：{"ts":...,"ntc_raw":...,"temp":17.4,"hum":40,"pir":0,"btn":0}（hum=-1 表示尚未稳定）
//   命令：SET_INTERVAL <ms> / SET_LIMIT <℃> / STREAM <0|1> / PING（返回 ack JSON）
// 特性：DHT11 每 2s 读一次且丢弃开机前 2 次读数（过滤上电首读 0% 伪值）；PIR 上电前 2~3s 自稳属正常

#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <DHT.h>

// ---------------- 引脚 ----------------
const int PIN_NTC  = 36;
const int PIN_BTN  = 39;   // 外部上拉，INPUT，按下=0
const int PIN_LED  = 27;
const int PIN_DHT  = 25;   // JP1 S
const int PIN_PIR  = 34;   // JP6 S（SR602 主动驱动 0/3.3V）

const int TFT_CS   = 5;
const int TFT_DC   = 17;
const int TFT_RST  = 21;
const int TFT_SCK  = 18;
const int TFT_MOSI = 19;
const int TFT_BL   = 26;   // 背光（与 JP3 WS2812 共用）

const int TP_SDA = 23;
const int TP_SCL = 22;
const uint8_t TP_ADDR = 0x15;

const int LCD_W = 280;
const int LCD_H = 240;

const float TP_CX[3] = {0.04853f, 1.07792f, -17.82f};
const float TP_CY[3] = {-0.95331f, -0.06187f, 232.67f};

// 布局（3 个按钮位置与已验证版本一致）
const int BTN_Y = 103, BTN_H = 34;
const int BX_MINUS = 4,  BW_MINUS = 86;
const int BX_PLUS  = 97, BW_PLUS  = 86;
const int BX_STRM  = 190, BW_STRM = 86;

const int PX = 4, PY = 154, PW = 272, PH = 82;

const uint16_t C_PANEL = 0x18E6;
const uint16_t C_DIM   = 0x7BEF;

Adafruit_ST7789 tft = Adafruit_ST7789(&SPI, TFT_CS, TFT_DC, TFT_RST);
DHT dht(PIN_DHT, DHT11);

// ---------------- 状态 ----------------
unsigned long sampleIntervalMs = 200;
unsigned long lastSampleMs = 0;
String cmdBuf = "";

float tempLimit = 30.0f;
float lastTemp = NAN;
int lastRaw = 0;
int lastBtn = 0;

float lastHum = NAN;            // 尚未拿到稳定湿度前为 NAN
float lastDhtTemp = NAN;
int dhtGoodCount = 0;           // 有效 DHT 帧计数，前 2 帧丢弃防上电伪值
unsigned long lastDhtMs = 0;

int lastPir = -1;               // 记录当前 PIR 状态，-1 强制首次绘制
bool streamEnabled = true;

const int HIST_N = 135;
float hist[HIST_N];
uint8_t pirHist[HIST_N];        // 同步记录每帧 PIR 状态，用于曲线底部打点
int histCount = 0;
int histHead = 0;

// ---------------- 触摸 ----------------
bool tpReadRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(TP_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom(TP_ADDR, len);
  if (got != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool readTouchScreen(int16_t &x, int16_t &y) {
  uint8_t count = 0;
  if (!tpReadRegs(0x02, &count, 1) || count != 1) return false;
  uint8_t bx[2] = {0}, by[2] = {0};
  if (!tpReadRegs(0x03, bx, 2) || !tpReadRegs(0x05, by, 2)) return false;

  int rx = ((bx[0] & 0x0F) << 8) | bx[1];
  int ry = ((by[0] & 0x0F) << 8) | by[1];
  float fx = TP_CX[0] * rx + TP_CX[1] * ry + TP_CX[2];
  float fy = TP_CY[0] * rx + TP_CY[1] * ry + TP_CY[2];
  x = constrain((int)(fx + (fx >= 0 ? 0.5f : -0.5f)), 0, LCD_W - 1);
  y = constrain((int)(fy + (fy >= 0 ? 0.5f : -0.5f)), 0, LCD_H - 1);
  return true;
}

bool inRect(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x <= rx + rw && y >= ry && y <= ry + rh;
}

// ---------------- 传感器读取 ----------------
float readTempC(int &rawOut) {
  rawOut = analogRead(PIN_NTC);
  long mvSum = 0;
  for (int i = 0; i < 4; i++) mvSum += analogReadMilliVolts(PIN_NTC);
  float mv = mvSum / 4.0f;
  if (mv <= 0 || mv >= 3200) return NAN;
  float r = 10000.0f * mv / (3300.0f - mv);
  return 1.0f / (1.0f / 298.15f + log(r / 10000.0f) / 3950.0f) - 273.15f;
}

void pollDHT(unsigned long now) {
  // 上电 1.5s 后首读，之后每 2s 一次（DHT11 规格要求间隔 >=1s）
  bool due = (lastDhtMs == 0 && now >= 1500) || (lastDhtMs > 0 && now - lastDhtMs >= 2000);
  if (!due) return;
  lastDhtMs = now;

  float h = dht.readHumidity();
  float t = dht.readTemperature();
  if (isnan(h) || isnan(t) || h < 0.0f || h > 100.0f) return;  // 校验/超范围失败丢弃

  dhtGoodCount++;
  // 丢弃开机前 2 帧（实测首帧可能返回合法的 0.0%/0.7℃ 伪值）
  if (dhtGoodCount <= 2) return;
  // 双保险：过滤极端组合伪值（hum=0 且温度异常低）
  if (h == 0.0f && t < 5.0f) return;

  lastHum = h;
  lastDhtTemp = t;
  drawHumArea();   // 湿度只在 DHT 更新时重绘一次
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

void drawStaticFrames() {
  tft.fillScreen(ST77XX_BLACK);
  // 温度卡 x:4..114
  tft.drawRect(4, 27, 110, 72, ST77XX_CYAN);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(10, 30);
  tft.print("TEMP (C)");
  // 湿度卡 x:118..206
  tft.drawRect(118, 27, 88, 72, ST77XX_CYAN);
  tft.setTextColor(C_DIM);
  tft.setCursor(124, 30);
  tft.print("HUM (%)");
  // PIR 卡静态文字（边框随状态变）
  tft.setCursor(232, 30);
  tft.setTextColor(C_DIM);
  tft.print("PIR");
}

void drawTempArea() {
  bool over = (!isnan(lastTemp) && lastTemp > tempLimit);
  tft.fillRect(8, 43, 102, 35, ST77XX_BLACK);
  tft.setTextSize((lastTemp < -9.9f || lastTemp >= 100.0f) ? 3 : 4);
  tft.setTextColor(over ? ST77XX_RED : ST77XX_CYAN);
  tft.setCursor(10, 46);
  if (isnan(lastTemp)) tft.print("--.-");
  else tft.print(lastTemp, 1);

  tft.fillRect(8, 86, 102, 11, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(10, 88);
  tft.print("raw:");
  tft.print(lastRaw);
  tft.print(" b:");
  tft.print(lastBtn);
}

void drawHumArea() {
  tft.fillRect(122, 43, 80, 35, ST77XX_BLACK);
  tft.setTextSize(4);
  tft.setTextColor(ST77XX_GREEN);
  tft.setCursor(124, 46);
  if (isnan(lastHum)) tft.print("--");
  else {
    tft.print((int)(lastHum + 0.5f));
    tft.print("%");
  }

  tft.fillRect(122, 86, 80, 11, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(124, 88);
  if (isnan(lastDhtTemp)) tft.print("DHT warm");
  else {
    tft.print("D:");
    tft.print(lastDhtTemp, 1);
    tft.print("C");
  }
}

void drawPirCard(int p) {
  uint16_t border = (p == 1) ? ST77XX_ORANGE : C_DIM;
  tft.fillRect(209, 26, 68, 74, ST77XX_BLACK);   // 含边框清掉重画
  tft.drawRect(210, 27, 66, 72, border);
  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(232, 30);
  tft.print("PIR");

  tft.setTextSize(2);
  tft.setTextColor((p == 1) ? ST77XX_ORANGE : ST77XX_GREEN);
  tft.setCursor((p == 1) ? 224 : 220, 50);       // "ON" / "OFF" 大致居中
  tft.print((p == 1) ? "ON" : "OFF");

  tft.setTextSize(1);
  tft.setTextColor(C_DIM);
  tft.setCursor(222, 86);
  tft.print("human");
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
  if (streamEnabled) drawButton(BX_STRM, BW_STRM, "PAUSE", tft.color565(20, 80, 45), ST77XX_GREEN);
  else               drawButton(BX_STRM, BW_STRM, "START", tft.color565(95, 55, 10), ST77XX_ORANGE);
}

void pushHist(float t, int pir) {
  hist[histHead] = t;
  pirHist[histHead] = (uint8_t)pir;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

int curveY(float v, float lo, float hi) {
  float r = (v - lo) / (hi - lo);
  if (r < 0) r = 0;
  if (r > 1) r = 1;
  return (PY + PH - 6) - (int)(r * (PH - 10));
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
  lo -= 0.6f;
  hi += 0.6f;
  if (hi - lo < 3.0f) hi = lo + 3.0f;

  // 标尺行：左侧黄色阈值值 + 周期，右侧温度范围
  tft.fillRect(6, 140, PW, 12, ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setCursor(8, 143);
  tft.setTextColor(ST77XX_YELLOW);
  tft.print("LIM:");
  tft.print(tempLimit, 1);
  tft.print("C");
  tft.setTextColor(C_DIM);
  tft.print("  ");
  tft.print(sampleIntervalMs);
  tft.print("ms");

  tft.fillRect(168, 140, 106, 12, ST77XX_BLACK);
  tft.setCursor(172, 143);
  tft.print(hi, 1);
  tft.print("/");
  tft.print(lo, 1);

  tft.fillRect(PX + 1, PY + 1, PW - 2, PH - 2, ST77XX_BLACK);
  tft.drawRect(PX, PY, PW, PH, C_DIM);

  int ty = curveY(tempLimit, lo, hi);
  for (int x = PX + 3; x < PX + PW - 4; x += 7) {
    tft.drawLine(x, ty, x + 3, ty, ST77XX_YELLOW);
  }

  // PIR 触发样本在底部画青色小竖条标记
  for (int i = 0; i < histCount; i++) {
    if (pirHist[(histHead - histCount + i + HIST_N) % HIST_N]) {
      int xp = PX + 3 + (int)((long)i * (PW - 8) / (HIST_N - 1));
      tft.drawLine(xp, PY + PH - 4, xp, PY + PH - 2, ST77XX_CYAN);
    }
  }

  for (int i = 1; i < histCount; i++) {
    float v0 = hist[(histHead - histCount + i - 1 + HIST_N) % HIST_N];
    float v1 = hist[(histHead - histCount + i + HIST_N) % HIST_N];
    int x0 = PX + 3 + (int)((long)(i - 1) * (PW - 8) / (HIST_N - 1));
    int x1 = PX + 3 + (int)((long)i * (PW - 8) / (HIST_N - 1));
    uint16_t col = (v1 > tempLimit) ? ST77XX_RED : ST77XX_GREEN;
    tft.drawLine(x0, curveY(v0, lo, hi), x1, curveY(v1, lo, hi), col);
  }
}

// ---------------- 串口命令 ----------------
void processCommand(const String &cmd) {
  if (cmd.startsWith("SET_INTERVAL")) {
    String arg = cmd.substring(12);
    arg.trim();
    long v = arg.toInt();
    if (v < 20) v = 20;
    if (v > 5000) v = 5000;
    sampleIntervalMs = (unsigned long)v;
    drawCurve();
    Serial.printf("{\"ack\":\"set_interval\",\"interval_ms\":%lu}\n", sampleIntervalMs);
  } else if (cmd.startsWith("SET_LIMIT")) {
    String arg = cmd.substring(9);
    arg.trim();
    float v = arg.toFloat();
    if (v < -10) v = -10;
    if (v > 85) v = 85;
    tempLimit = v;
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
  if (!down) { wasTouching = false; return; }
  if (wasTouching) return;
  if (now - lastActionMs < 150) return;

  wasTouching = true;
  lastActionMs = now;

  if (inRect(x, y, BX_MINUS, BTN_Y, BW_MINUS, BTN_H)) {
    tempLimit = max(-10.0f, tempLimit - 0.5f);
    drawCurve();
    Serial.printf("{\"ack\":\"touch_limit\",\"limit_c\":%.1f}\n", tempLimit);
  } else if (inRect(x, y, BX_PLUS, BTN_Y, BW_PLUS, BTN_H)) {
    tempLimit = min(85.0f, tempLimit + 0.5f);
    drawCurve();
    Serial.printf("{\"ack\":\"touch_limit\",\"limit_c\":%.1f}\n", tempLimit);
  } else if (inRect(x, y, BX_STRM, BTN_Y, BW_STRM, BTN_H)) {
    streamEnabled = !streamEnabled;
    drawHeader();
    drawButtons();
    Serial.printf("{\"ack\":\"stream\",\"on\":%d}\n", streamEnabled ? 1 : 0);
  } else if (inRect(x, y, PX, PY, PW, PH)) {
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
  pinMode(PIN_BTN, INPUT);
  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_LED, OUTPUT);
  dht.begin();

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
  drawTempArea();
  drawHumArea();
  drawPirCard(0);
  lastPir = 0;
  drawCurve();

  Serial.println("{\"hello\":\"lx-esp32-v4-multi\"}");
  lastSampleMs = millis();
}

void loop() {
  pollSerial();
  handleTouch();

  uint32_t now = millis();
  static uint32_t lastCurveMs = 0;

  pollDHT(now);   // DHT 独立 2s 节奏，内部自动限频

  if (now - lastSampleMs >= sampleIntervalMs) {
    lastSampleMs = now;

    int raw = 0;
    float t = readTempC(raw);
    int btn = (digitalRead(PIN_BTN) == LOW) ? 1 : 0;
    int pir = digitalRead(PIN_PIR) ? 1 : 0;

    lastTemp = t;
    lastRaw = raw;
    lastBtn = btn;

    bool over = (!isnan(t) && t > tempLimit);
    digitalWrite(PIN_LED, (btn || over || pir == 1) ? HIGH : LOW);

    drawTempArea();   // raw/SW3 也在这里面，跟着采样周期刷新

    if (pir != lastPir) {   // 只在状态变化时重绘 PIR 卡
      lastPir = pir;
      drawPirCard(pir);
    }

    if (!isnan(t)) pushHist(t, pir);
    if (now - lastCurveMs >= 400) {
      lastCurveMs = now;
      drawCurve();
    }

    if (streamEnabled) {
      int humOut = isnan(lastHum) ? -1 : (int)(lastHum + 0.5f);
      Serial.printf("{\"ts\":%lu,\"ntc_raw\":%d,\"temp\":%.1f,\"hum\":%d,\"pir\":%d,\"btn\":%d}\n",
                    now, raw, isnan(t) ? -99.9f : t, humOut, pir, btn);
    }
  }
}
