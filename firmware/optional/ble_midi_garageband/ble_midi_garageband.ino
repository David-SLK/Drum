/*
 * ============================================================
 *  ble_midi_garageband.ino —— 蓝牙 BLE MIDI 直连 Mac 库乐队（可选独立固件）
 *  适用硬件：Seeed Studio XIAO ESP32-C3 + GY-87 + 按钮
 * ============================================================
 *
 *  依赖库与版本配对说明（非常重要！配错会编译报错）：
 *    - MPU6050_light (作者: rfetick)
 *    - 组合 A（推荐新版）：ESP32-BLE-MIDI >= v0.4.0  +  NimBLE-Arduino v2.x
 *    - 组合 B（稳定旧版）：ESP32-BLE-MIDI v0.3.2     +  NimBLE-Arduino v1.4.3
 *
 *  Mac 库乐队（GarageBand）连接步骤：
 *    1. 烧录本程序（左手棒把 STICK_SIDE 改为 'L'，右手棒改为 'R'）。
 *    2. 打开 Mac 自带「音频 MIDI 设置」(Audio MIDI Setup)。
 *    3. 顶部菜单：窗口 -> 显示 MIDI 工作室 -> 点击工具栏「蓝牙」图标。
 *    4. 找到 "AirDrum-R" / "AirDrum-L"，点击「连接」。
 *    5. 打开「库乐队 GarageBand」，新建「软件乐器」轨道并选任意架子鼓音色，挥棒即响！
 *
 *  按钮功能：
 *    - 短按 D2：重置鼓面朝向（Yaw 零偏回正）
 *    - 按住 D2 并挥击：发送底鼓（Kick, MIDI Note 36）
 */

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <BLEMidi.h>

// ===================== 可选配置 =====================
const char     STICK_SIDE         = 'R';      // 左手棒填 'L'，右手棒填 'R'
const float    HIT_GYRO_THRESHOLD = 220.0f;   // 敲击灵敏度阈值 (°/s)
const unsigned long HIT_COOLDOWN_MS = 110;    // 防连击冷却 (ms)
const bool     SWAP_PITCH_ROLL    = false;
const bool     INVERT_HIT_AXIS    = false;
// ====================================================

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

// 标准 GM 架子鼓 MIDI 音符表（MIDI 通道 10，在库里通道编号从 0 开始所以传 9）
static const uint8_t DRUM_CHANNEL     = 9;
static const uint8_t NOTE_KICK        = 36;
static const uint8_t NOTE_SNARE       = 38;
static const uint8_t NOTE_HIHAT_CLOSE = 42;
static const uint8_t NOTE_HIHAT_OPEN  = 46;
static const uint8_t NOTE_TOM_HIGH    = 48;
static const uint8_t NOTE_TOM_FLOOR   = 43;
static const uint8_t NOTE_CRASH       = 49;
static const uint8_t NOTE_RIDE        = 51;

MPU6050 mpu(Wire);

float yawOffset = 0.0f;
unsigned long lastImuMs = 0;

bool hitTracking = false;
float peakGyro = 0.0f;
unsigned long peakStartMs = 0;
unsigned long lastHitMs = 0;

bool btnLast = HIGH;
unsigned long btnPressMs = 0;
unsigned long lastBtnChangeMs = 0;
bool kickFiredDuringPress = false;

uint8_t noteOffPending = 0;
unsigned long noteOffDueMs = 0;
bool hasNoteOffPending = false;

void sendDrumMidi(uint8_t note, uint8_t velocity) {
  if (!BLEMidiServer.isConnected()) return;
  if (hasNoteOffPending) {
    BLEMidiServer.noteOff(DRUM_CHANNEL, noteOffPending, 0);
    hasNoteOffPending = false;
  }
  BLEMidiServer.noteOn(DRUM_CHANNEL, note, velocity);
  noteOffPending = note;
  noteOffDueMs = millis() + 45;
  hasNoteOffPending = true;
}

uint8_t selectMidiNote(float relYaw, float pitch, bool buttonHeld) {
  if (buttonHeld) return NOTE_KICK;
  if (STICK_SIDE == 'L') {
    if (pitch > 28.0f)   return NOTE_CRASH;
    if (relYaw > 22.0f)  return NOTE_HIHAT_OPEN;
    if (relYaw < -18.0f) return NOTE_SNARE;
    return NOTE_HIHAT_CLOSE;
  } else {
    if (pitch > 28.0f)   return NOTE_RIDE;
    if (relYaw < -25.0f) return NOTE_TOM_FLOOR;
    if (relYaw < -5.0f)  return NOTE_TOM_HIGH;
    return NOTE_SNARE;
  }
}

void setup() {
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && millis() - startWait < 2000) {
    delay(10);
  }

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  byte status = mpu.begin(2, 2);
  if (status != 0) {
    Serial.printf("❌ MPU6050 初始化失败 (status=%u)\n", status);
    while (true) delay(500);
  }

  Serial.println("请保持传感器静止平放 2 秒，正在校准...");
  delay(800);
  mpu.calcOffsets(true, true);
  mpu.update();
  yawOffset = mpu.getAngleZ();

  const char* devName = (STICK_SIDE == 'L') ? "AirDrum-L" : "AirDrum-R";
  BLEMidiServer.begin(devName);
  Serial.printf("✅ 蓝牙 MIDI 服务已广播：%s（请打开 Mac 音频 MIDI 设置连接）\n", devName);
}

void loop() {
  unsigned long now = millis();

  // 处理异步 NoteOff（不阻塞主循环）
  if (hasNoteOffPending && now >= noteOffDueMs) {
    if (BLEMidiServer.isConnected()) {
      BLEMidiServer.noteOff(DRUM_CHANNEL, noteOffPending, 0);
    }
    hasNoteOffPending = false;
  }

  // 简单按钮消抖：短按回正方向，按住挥击触发底鼓
  bool rawBtn = digitalRead(PIN_BUTTON);
  if (rawBtn != btnLast && now - lastBtnChangeMs > 25) {
    lastBtnChangeMs = now;
    btnLast = rawBtn;
    if (rawBtn == LOW) {
      btnPressMs = now;
      kickFiredDuringPress = false;
    } else if (!kickFiredDuringPress && (now - btnPressMs < 350)) {
      yawOffset = mpu.getAngleZ();
      Serial.println("[鼓面回正] Yaw 零偏已重置");
    } else {
      kickFiredDuringPress = false;
    }
  }

  // 100Hz 检测挥棒击打
  if (now - lastImuMs >= 10) {
    lastImuMs = now;
    mpu.update();

    float angleX = mpu.getAngleX();
    float angleY = mpu.getAngleY();
    float rawPitchAngle = SWAP_PITCH_ROLL ? angleX : angleY;
    float sign = INVERT_HIT_AXIS ? -1.0f : 1.0f;
    float pitch = -sign * rawPitchAngle; // 抬头向上为正 (+)，低头向下为负 (-)
    float relYaw = mpu.getAngleZ() - yawOffset;

    float rawGyro = SWAP_PITCH_ROLL ? mpu.getGyroX() : mpu.getGyroY();
    float gyroDown = sign * rawGyro;

    if (!hitTracking) {
      if (now - lastHitMs >= HIT_COOLDOWN_MS && gyroDown > HIT_GYRO_THRESHOLD) {
        hitTracking = true;
        peakGyro = gyroDown;
        peakStartMs = now;
      }
    } else {
      if (gyroDown > peakGyro) peakGyro = gyroDown;
      if (gyroDown < peakGyro * 0.78f || (now - peakStartMs >= 30)) {
        float norm = (peakGyro - HIT_GYRO_THRESHOLD) / (850.0f - HIT_GYRO_THRESHOLD);
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        uint8_t vel = static_cast<uint8_t>(45 + norm * 82.0f);

        bool buttonHeld = (btnLast == LOW);
        if (buttonHeld) {
          kickFiredDuringPress = true;
        }
        uint8_t note = selectMidiNote(relYaw, pitch, buttonHeld);
        sendDrumMidi(note, vel);
        Serial.printf("[BLE MIDI] Note=%u Vel=%u Connected=%d\n",
                      note, vel, BLEMidiServer.isConnected() ? 1 : 0);

        hitTracking = false;
        peakGyro = 0.0f;
        lastHitMs = now;
      }
    }
  }
}
