/*
 * ============================================================
 *  01_i2c_scanner.ino —— 硬件接线体检程序（I2C 扫描 + 按钮检测）
 *  适用硬件：Seeed Studio XIAO ESP32-C3 + GY-87 + 轻触按钮
 * ============================================================
 *
 *  接线对照表（重要！先不要焊电池，只插 USB-C 供电调试）：
 *    GY-87  3.3V  --->  XIAO  3V3   （不要接 VCC_IN！）
 *    GY-87  GND   --->  XIAO  GND
 *    GY-87  SDA   --->  XIAO  D4    （GPIO6）
 *    GY-87  SCL   --->  XIAO  D5    （GPIO7）
 *    按钮一脚     --->  XIAO  D2    （GPIO4）
 *    按钮另一脚   --->  XIAO  GND
 *    （GY-87 上的 INTA / DRDY / FSYNC 悬空不接）
 *
 *  Arduino IDE 设置提醒：
 *    1. 开发板选择：XIAO_ESP32C3
 *    2. 工具 -> USB CDC On Boot -> Enabled（否则串口看不到打印！）
 *    3. 打开右上角「串口监视器」，波特率选择 115200
 *
 *  提示：XIAO ESP32-C3 没有可编程板载 LED（红灯仅用于充电指示），
 *        请直接观察串口监视器输出，不要使用 LED_BUILTIN。
 */

#include <Arduino.h>
#include <Wire.h>

// 若误选了 ESP32C3 Dev Module 而非 XIAO_ESP32C3，兜底映射真实 GPIO 编号
#ifndef D2
  #define D2 4
#endif
#ifndef D4
  #define D4 6
#endif
#ifndef D5
  #define D5 7
#endif

static const int PIN_SDA    = D4;  // GPIO6
static const int PIN_SCL    = D5;  // GPIO7
static const int PIN_BUTTON = D2;  // GPIO4

unsigned long lastScanMs = 0;
const unsigned long SCAN_INTERVAL_MS = 3000;

int lastButtonState = HIGH;
unsigned long lastBtnChangeMs = 0;
const unsigned long DEBOUNCE_MS = 30;

void enableMpuBypassIfPresent() {
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() != 0) return;

  // 先唤醒 MPU6050（上电默认处于睡眠模式 PWR_MGMT_1 0x6B = 0x40），否则部分芯片直通不生效！
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  delay(10);

  // 关闭 MPU6050 内部 I2C Master 模式 (USER_CTRL 0x6A = 0x00)
  Wire.beginTransmission(0x68);
  Wire.write(0x6A);
  Wire.write(0x00);
  Wire.endTransmission();

  // 开启 I2C Bypass 直通模式 (INT_PIN_CFG 0x37 = 0x02)，让藏在后面的磁力计现身！
  Wire.beginTransmission(0x68);
  Wire.write(0x37);
  Wire.write(0x02);
  Wire.endTransmission();
  delay(10);
}

void scanI2C() {
  Serial.println("\n----------------------------------------");
  Serial.println("[体检] 开启 MPU6050 直通并扫描 I2C 总线 (D4=SDA, D5=SCL)...");
  enableMpuBypassIfPresent();

  int foundCount = 0;
  bool foundMPU6050 = false;
  bool foundBMP180  = false;
  bool foundHMC      = false;
  bool foundQMC      = false;
  bool foundQMC5883P = false;

  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      foundCount++;
      Serial.print("  -> 发现设备，地址: 0x");
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);

      if (address == 0x68 || address == 0x69) {
        foundMPU6050 = true;
        Serial.println("  [OK: GY-87 的 MPU6050 姿态传感器正常!]");
      } else if (address == 0x77) {
        foundBMP180 = true;
        Serial.println("  [OK: GY-87 的 BMP180 气压温度计正常!]");
      } else if (address == 0x1E) {
        foundHMC = true;
        Serial.println("  [OK: GY-87 的 HMC5883L 原版磁力计(指南针)正常!]");
      } else if (address == 0x0D) {
        foundQMC = true;
        Serial.println("  [OK: GY-87 的 QMC5883L 兼容磁力计(指南针)正常!]");
      } else if (address == 0x2C) {
        foundQMC5883P = true;
        Serial.println("  [OK: GY-87 的 QMC5883P 新版磁力计(指南针)正常!]");
      } else if (address == 0x0C) {
        Serial.println("  [发现: VCM5883L / 兼容磁力计! 请告诉 AI 把 0x0C 驱动加进主固件]");
      } else {
        Serial.println("  [其他 I2C 设备]");
      }
    } else if (error == 4) {
      Serial.print("  -> 地址 0x");
      if (address < 16) Serial.print("0");
      Serial.print(address, HEX);
      Serial.println(" 发生未知通信错误，请检查杜邦线是否松动！");
    }
  }

  Serial.print("[体检结果] 共发现 ");
  Serial.print(foundCount);
  Serial.println(" 个设备。");

  if (foundMPU6050 && foundBMP180 && (foundHMC || foundQMC || foundQMC5883P)) {
    Serial.print("  🎉 满血 10 轴 GY-87！MPU6050 + BMP180 + ");
    Serial.println(foundHMC ? "HMC5883L" : (foundQMC ? "QMC5883L" : "QMC5883P"));
    Serial.println("     直接烧录 02_sensor_calibration 或 03_stick_main 即可！");
  } else if (foundMPU6050) {
    Serial.println("  ✅ MPU6050 (0x68) 已就绪，可以继续下一步！");
    if (!foundHMC && !foundQMC && !foundQMC5883P) {
      Serial.println("     （提示：未检测到磁力计，主固件会自动降级到 6 轴模式，完全不影响玩！）");
    }
  } else {
    Serial.println("  ❌ 没有检测到 MPU6050 (0x68)！请按顺序排查：");
    Serial.println("     1. 排针焊点是否虚焊或连锡（重点看 3V3 / GND / D4 / D5）");
    Serial.println("     2. GY-87 是否接到了 3.3V 引脚（不是 VCC_IN）");
    Serial.println("     3. SDA 是否接 D4、SCL 是否接 D5（不要接反！）");
    Serial.println("     4. 杜邦线是否插紧，或尝试换 4 根杜邦线");
  }
  Serial.println("----------------------------------------");
}

void setup() {
  Serial.begin(115200);
  // 等待 USB CDC 串口连接（最多等 2.5 秒，避免不插电脑时卡死）
  unsigned long startWait = millis();
  while (!Serial && millis() - startWait < 2500) {
    delay(10);
  }

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  Serial.println("\n=== XIAO ESP32-C3 + GY-87 硬件体检程序启动 ===");
  Serial.println("提示：随时按下 D2 按钮测试按键是否灵敏（每 3 秒自动扫描一次 I2C）。");

  scanI2C();
  lastScanMs = millis();
}

void loop() {
  // 1. 实时检测按钮（D2 按下为 LOW，松开为 HIGH）
  int reading = digitalRead(PIN_BUTTON);
  if (reading != lastButtonState && (millis() - lastBtnChangeMs > DEBOUNCE_MS)) {
    lastBtnChangeMs = millis();
    lastButtonState = reading;
    if (reading == LOW) {
      Serial.println("[按钮测试] ✅ 检测到按下 (D2 = LOW)");
    } else {
      Serial.println("[按钮测试]    检测到松开 (D2 = HIGH)");
    }
  }

  // 2. 周期性扫描 I2C 总线
  if (millis() - lastScanMs >= SCAN_INTERVAL_MS) {
    lastScanMs = millis();
    scanI2C();
  }
}
