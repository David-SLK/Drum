/*
 * ============================================================
 *  02_sensor_calibration.ino —— 传感器校准与挥动曲线观察
 *  适用硬件：Seeed Studio XIAO ESP32-C3 + GY-87 (MPU6050)
 * ============================================================
 *
 *  依赖库（在 Arduino IDE 左侧「库管理器」搜索安装）：
 *    - MPU6050_light (作者: rfetick)
 *
 *  使用方法：
 *    1. 烧录前/刚上电时，把 GY-87 平放在桌面上静止 3 秒（自动校准零偏）。
 *    2. 打开 Arduino IDE 右上角「串口绘图仪 (Serial Plotter)」，波特率 115200。
 *    3. 拿起来模仿“打鼓下挥”、“左右甩动”，观察哪一根轴变化最大。
 *    4. 如果后续感觉打鼓方向反了，不用改代码！烧录 03_stick_main 后，
 *       直接到网页第 4 个标签页「设置」勾选对调/反转即可。
 */

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <math.h>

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

static const int PIN_SDA = D4;  // GPIO6
static const int PIN_SCL = D5;  // GPIO7

MPU6050 mpu(Wire);

unsigned long lastPrintMs = 0;
const unsigned long PRINT_INTERVAL_MS = 50; // 20Hz 输出，方便串口绘图仪观看

void setup() {
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && millis() - startWait < 2500) {
    delay(10);
  }

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  // 量程设置：gyro_config=2 (±1000°/s 适合快速挥棒), acc_config=2 (±8g)
  byte status = mpu.begin(2, 2);
  Serial.print("MPU6050 初始化状态码 (0 代表成功): ");
  Serial.println(status);

  if (status != 0) {
    Serial.println("❌ MPU6050 连接失败！请先运行 01_i2c_scanner 检查接线。");
    while (true) {
      delay(500);
    }
  }

  Serial.println("正在校准陀螺仪与加速度计，请保持传感器静止平放 2 秒...");
  delay(1000);
  mpu.calcOffsets(true, true);
  Serial.println("✅ 校准完成！请打开「串口绘图仪 (Serial Plotter)」晃动传感器查看曲线。\n");
}

void loop() {
  mpu.update();

  unsigned long now = millis();
  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;

    float ax = mpu.getAccX();
    float ay = mpu.getAccY();
    float az = mpu.getAccZ();
    float accMag = sqrtf(ax * ax + ay * ay + az * az);

    // 使用 Arduino IDE 2.x 串口绘图仪兼容的 label:value 空格分隔格式
    Serial.print("AngleX:");
    Serial.print(mpu.getAngleX(), 1);
    Serial.print(" AngleY:");
    Serial.print(mpu.getAngleY(), 1);
    Serial.print(" AngleZ:");
    Serial.print(mpu.getAngleZ(), 1);
    Serial.print(" GyroX:");
    Serial.print(mpu.getGyroX(), 1);
    Serial.print(" GyroY:");
    Serial.print(mpu.getGyroY(), 1);
    Serial.print(" GyroZ:");
    Serial.print(mpu.getGyroZ(), 1);
    Serial.print(" AccMag:");
    Serial.println(accMag * 20.0f, 1); // 放大 20 倍便于和角度曲线同屏对比
  }
}
