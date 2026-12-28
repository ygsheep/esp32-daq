// LX ESP32 采集节点 - v2：NTC 温度 + 按键 + 串口命令控制采样周期
// 引脚（来自开发板原理图 + gitee.com/vi-iot/esp32-board）：
//   NTC   = IO36 (ADC1_CH0)  电路：3.3V -- NTC --(IO36)-- 10K -- GND
//   按键  = IO39 (SW3，板上已有外部 10K 上拉，按下=0)
//   LED   = IO27 (高电平亮)
//
// 串口 115200，向上位机输出 JSON 行：
//   {"ts":1234,"ntc_raw":1972,"temp":23.8,"btn":0}
//
// 上位机可下发命令（一行一条，换行结尾）：
//   SET_INTERVAL 500  -> 改采样周期(20~5000ms)，回 {"ack":"set_interval","interval_ms":500}
//   PING              -> 回 {"ack":"pong"}

const int PIN_NTC = 36;
const int PIN_BTN = 39;
const int PIN_LED = 27;

unsigned long sampleIntervalMs = 200;  // 采样周期，可用 SET_INTERVAL 改
unsigned long lastSampleMs = 0;        // 上次采样的时刻
String cmdBuf = "";                    // 串口命令缓存

// 用 B 值公式把分压电压换算成温度（NTC：25℃=10KΩ，B=3950）
float readTempC() {
  float mv = analogReadMilliVolts(PIN_NTC);   // 带芯片校准的电压 mV
  if (mv <= 0 || mv >= 3200) return NAN;      // 超量程保护
  float r = 10000.0 * mv / (3300.0 - mv);     // 分压公式算 NTC 阻值
  return 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 3950.0) - 273.15;
}

// 处理一条完整的命令
void processCommand(const String &cmd) {
  if (cmd.startsWith("SET_INTERVAL")) {
    String arg = cmd.substring(12);
    arg.trim();
    long v = arg.toInt();
    if (v < 20) v = 20;          // 最小 20ms，再快串口和上位机都顶不住
    if (v > 5000) v = 5000;      // 最大 5s
    sampleIntervalMs = (unsigned long)v;
    Serial.printf("{\"ack\":\"set_interval\",\"interval_ms\":%lu}\n", sampleIntervalMs);
  } else if (cmd == "PING") {
    Serial.println("{\"ack\":\"pong\"}");
  } else {
    Serial.println("{\"ack\":\"error\",\"msg\":\"unknown_cmd\"}");
  }
}

// 非阻塞地读串口命令：收到 '\n' 就处理一行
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

void setup() {
  Serial.begin(115200);
  delay(300);
  analogReadResolution(12);        // 12 位，读数 0~4095
  analogSetAttenuation(ADC_11db);  // 11dB 衰减，线性区约 0~2.45V
  pinMode(PIN_BTN, INPUT);         // GPIO39 只能输入，板上已有外部上拉（不要用 INPUT_PULLUP）
  pinMode(PIN_LED, OUTPUT);
  Serial.println("{\"hello\":\"lx-esp32\"}");
  lastSampleMs = millis();
}

void loop() {
  pollSerial();  // 随时看有没有上位机发来的命令

  unsigned long now = millis();
  if (now - lastSampleMs >= sampleIntervalMs) {  // 用 millis 定时，不用 delay 卡住串口
    lastSampleMs = now;

    int raw = analogRead(PIN_NTC);
    int btn = (digitalRead(PIN_BTN) == LOW) ? 1 : 0;  // 按下=1
    digitalWrite(PIN_LED, btn);                        // 按下时灯亮
    float t = readTempC();

    Serial.printf("{\"ts\":%lu,\"ntc_raw\":%d,\"temp\":%.1f,\"btn\":%d}\n",
                  now, raw, isnan(t) ? -99.9 : t, btn);
  }
}
