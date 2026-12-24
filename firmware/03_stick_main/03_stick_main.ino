/*
 * ============================================================
 *  03_stick_main.ino —— V2.2：双棒空气架子鼓 + 智能魔棒 + 空气旋律乐器
 *  适用硬件：2 × Seeed Studio XIAO ESP32-C3 + 2 × GY-87 (10轴) + 按钮
 * ============================================================
 *
 *  只需安装 1 个第三方库（Arduino IDE 库管理器搜索安装）：
 *    - MPU6050_light (作者: rfetick)
 *  （Wire / WiFi / Preferences / ArduinoOTA 全部是 ESP32 自带库！）
 *
 *  V2 全部特性：
 *    1. 免改 Mac IP：开机自动通过局域网 UDP 广播寻找电脑，换 Wi-Fi/热点无需重烧代码！
 *    2. 免拆壳调参 + OTA：网页拖滑块实时修改灵敏度/防误触门槛并保存到 Flash；支持 Wi-Fi 无线更新固件。
 *    3. 满血 GY-87 10轴：自动识别 HMC5883L (0x1E) / QMC5883L (0x0D) / QMC5883P (0x2C) + 10秒8字校准 + 9轴融合防飘 + BMP180 测温/相对高度。
 *    4. 防乱响：角速度过峰 + 急停冲击 (Jerk) 多特征融合判别。
 *    5. 连续体感旋钮：魔棒模式下，左手棒按住按钮纯拧手腕即可丝滑调节 Mac 音量。
 *    6. 第三种乐器形态：支持切换「空气旋律模式 (melody)」，挥棒拉出不跑调旋律！
 *
 *  V2.1 姿态解算与击打判定重构（UDP 协议与网页调参字段完全不变）：
 *    - 采样 100Hz → 200Hz，打开 MPU6050 DLPF(42Hz) 抗混叠；陀螺量程 ±1000 → ±2000°/s（用力挥不再削顶）
 *    - 统一 Mahony 四元数融合：挥棒时自动停止信任加速度计（离心力不再把俯仰拉低 → 吊镲不再被判成军鼓）
 *    - 偏航 = 棒尖在水平面的真实指向（旧版积分机体 Z 轴，抬棒/拧腕后会交叉耦合、越敲越偏）
 *    - 静止时在线重估陀螺零偏；开机只在“确实平放”时才校准加速度零偏（旧版手持开机会把倾斜当零点）
 *    - 磁力计只修正航向 + 干扰门控 + 限速；8 字校准自动识别磁力计轴向
 *    - 下挥角速度改为世界系仰角变化率：拧着手腕斜着打也能正常触发（旧版只看单轴，拧 60° 灵敏度减半）
 *    - 击打状态机：急停证据窗口覆盖整个减速段（旧版窗口太短，轻敲的冲击落在窗口外被丢弃）
 *    - 鼓区判定：取“急停被确认那一刻”的棒尖姿态；中间鼓区加宽 + 同鼓连击迟滞防串鼓
 *
 *  按钮交互（一颗按钮搞定）：
 *    - 双击：架子鼓 <-> 魔棒（从旋律模式双击回到架子鼓）
 *    - 三击：直接切到「空气旋律模式」
 *    - 架子鼓模式：单击回正方向；按住挥击 = 底鼓 (kick)
 *    - 魔棒模式：按住挥动再松开 = 释放手势/咒语；左手按住纯拧手腕 = 音量旋钮
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <lwip/sockets.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <MPU6050_light.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "gy87_10dof.h"

// ===================== 只需要改这 3 项！ =====================
const char* WIFI_SSID  = "Staff";  // 必须为 2.4GHz Wi-Fi（或手机热点开“最大兼容性”）
const char* WIFI_PASS  = "xmu10384";  // Wi-Fi 密码
const char  STICK_SIDE = 'R';             // 左手棒填 'L'，右手棒填 'R'
// =============================================================

// 可选：如果路由器禁用局域网广播，可在这里填入 Mac IP 作为兜底（平时留空即可自动发现！）
const char* STATIC_MAC_IP = "";
const uint16_t HUB_UDP_PORT = 4210;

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

// 运行节拍
static const unsigned long IMU_INTERVAL_US    = 5000;  // 200Hz 采样与敲击检测（旧版 100Hz：快速轻敲只有 2~3 个采样点）
static const uint8_t       MAG_EVERY_N        = 4;     // 磁力计 50Hz
static const unsigned long POSE_INTERVAL_MS   = 100;   // 10Hz 姿态/环境遥测
static const unsigned long WAND_INTERVAL_MS   = 20;    // 50Hz 魔棒轨迹上传
static const unsigned long KNOB_INTERVAL_MS   = 50;    // 20Hz 体感旋钮上报
static const unsigned long MEL_INTERVAL_MS    = 40;    // 25Hz 空气旋律上报
static const unsigned long DISCOVER_RETRY_MS  = 1500;  // 自动寻找 Mac IP 重试间隔
static const unsigned long WIFI_RETRY_MS      = 10000; // Wi-Fi 断线重连间隔
static const unsigned long NET_INTERVAL_MS    = 1000;  // 1Hz 网络健康遥测
static const unsigned long HUB_SILENT_MS      = 3000;  // Wi-Fi 上这么久没收到 Hub 心跳 → 重新自动发现
static const unsigned long MAG_CAL_NOTIFY_MS  = 400;   // 8 字校准进度播报间隔
static const unsigned long MAX_WAND_MS        = 3000;  // 魔棒单次最长 3 秒
static const uint16_t      MAX_WAND_FRAMES    = 150;   // 最多 150 帧
static const unsigned long AHRS_BOOST_MS      = 1500;  // 开机后姿态快速收敛时间

// MPU6050 量程与滤波：±2000°/s（旧版 ±1000°/s 用力挥会削顶 → 积分丢角度 → 越敲越偏）、±16g、DLPF 42Hz
static const int     MPU_GYRO_RANGE_CFG = 3;
static const int     MPU_ACC_RANGE_CFG  = 3;
static const float   MPU_GYRO_LSB       = 16.4f;
static const float   MPU_ACC_LSB        = 2048.0f;
static const uint8_t MPU_DLPF_CFG       = 3;

// -------------------- 鼓区布局（相对“回正”方向；左转为 +，抬头为 +，单位 °） --------------------
//   左棒 L：抬高 = 吊镲 crash；平打时  yaw ≥ +20 开音踩镲 | -20 < yaw < +20 闭音踩镲 | yaw ≤ -20 军鼓
//   右棒 R：抬高 = 叮叮镲 ride；平打时 yaw ≥ -15 军鼓 | -45 ≤ yaw < -15 高音通鼓 | yaw < -45 落地通鼓
// 击打姿态取“急停被确认那一刻”的棒尖姿态（≈ 棒子停住的位置 = 虚拟鼓面所在高度）。
// 旧版在下挥途中（起跟踪 35ms 超时或刚过峰）就取姿态，且俯仰被离心力拉偏：
// 大幅度挥军鼓会被判成叮叮镲，敲镲时的取样高度又不稳定 → 高低鼓互串。
static const float CYMBAL_PITCH_DEG  = 22.0f;   // 击打仰角 ≥ 22° 判为镲
static const float L_HIHAT_OPEN_YAW  = 20.0f;
static const float L_SNARE_YAW       = -20.0f;
static const float R_TOM_HIGH_YAW    = -15.0f;  // 旧版 -5°：正前方军鼓只有 ±5° 宽，稍偏一点就串到通鼓
static const float R_TOM_FLOOR_YAW   = -45.0f;  // 旧版 -25°
static const float ZONE_HYST_YAW     = 5.0f;    // 连续敲同一个鼓时，边界向它让 5°（防串鼓）
static const float ZONE_HYST_PITCH   = 4.0f;
static const unsigned long ZONE_STICKY_MS = 2000;
static const float VEL_FULL_DPS      = 1100.0f; // 达到该下挥角速度即为最大力度

static const unsigned long BTN_DEBOUNCE_MS      = 25;
static const unsigned long SHORT_CLICK_MAX_MS   = 350;
static const unsigned long MULTI_CLICK_GAP_MS   = 430;
static const unsigned long WAND_HOLD_START_MS   = 140;
static const unsigned long KNOB_HOLD_START_MS   = 160;

enum StickMode {
  MODE_DRUM   = 0,
  MODE_WAND   = 1,
  MODE_MELODY = 2
};

// -------------------- 可热更新并掉电保存的配置 --------------------
struct StickConfig {
  float    hitGyroThresh = 220.0f; // 击打下挥角速度门槛 (°/s)
  float    hitJerkThresh = 0.90f;  // 急停冲击门槛（10ms 内加速度矢量变化量 g；设 0 = 只要过峰回落就出声）
  uint16_t hitCooldownMs = 110;    // 防连击冷却 (ms)
  bool     useMagFusion  = false;  // 是否开启 9 轴磁力计防偏（8 字校准后会自动开启）
  bool     swapPR        = false;  // 棒身沿传感器 Y 轴（横装）时勾选
  bool     invertHit     = false;  // 棒尖方向与默认相反时勾选（下挥不响、上抬反响）
};

MPU6050 mpu(Wire);
GY87Mag magSensor;
GY87Bmp180 bmpSensor;
StickAHRS ahrs;
GyroBiasTracker gyroBias;
StrokeDetector stroke;
Preferences prefs;
int udpFd = -1;  // 直接用 lwIP 套接字：可设优先级，也省掉 WiFiUDP 每包一次的内存分配

StickConfig cfg;
StickMode currentMode = MODE_DRUM;
float yawOffset = 0.0f;
bool yawInitialized = false;

// 目标 Mac 地址（自动发现得到，无需手改！）
IPAddress macIp;
uint16_t macPort = HUB_UDP_PORT;
bool macDiscovered = false;
unsigned long lastDiscoverMs = 0;
unsigned long lastHubUdpMs = 0;           // 最近一次从 Wi-Fi 收到 Hub 数据
bool otaStarted = false;

// 节拍计时器
unsigned long nextImuUs = 0;
unsigned long lastImuMicros = 0;
unsigned long lastPoseMs = 0;
unsigned long lastWandMs = 0;
unsigned long lastKnobMs = 0;
unsigned long lastMelMs  = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastMagCalNotifyMs = 0;
bool wasWifiConnected = false;

// IMU / 融合状态
float accOffset[3] = {0.0f, 0.0f, 0.0f};
float accHist[2][3] = {{0, 0, 1}, {0, 0, 1}};  // 前 1、2 帧加速度（算 10ms Jerk）
uint8_t accHistCount = 0;
uint8_t magTick = 0;
uint16_t imuFailCount = 0;
bool magFusionWasActive = false;
bool magCalJustFinished = false;
unsigned long ahrsBoostUntilMs = 0;
bool yawUnwrapInit = false;
float lastYawWrapped = 0.0f;
bool lastSwapPR = false;
bool lastInvertHit = false;

// 鼓区迟滞
char lastZone[16] = {0};
unsigned long lastZoneMs = 0;

// 按钮状态机变量（支持单击 / 双击 / 三击 / 长按）
bool btnRawLast = HIGH;
bool btnStable = HIGH;
unsigned long btnLastDebounceMs = 0;
unsigned long btnPressStartMs = 0;
unsigned long lastShortReleaseMs = 0;
uint8_t clickCount = 0;
bool kickFiredDuringPress = false;

// 魔棒 & 体感旋钮状态
bool wandCapturing = false;
unsigned long wandStartMs = 0;
uint16_t wandFrameCount = 0;
float wandMaxGyro = 0.0f;
bool knobUsedDuringPress = false;
float knobAccumDeg = 0.0f;

// 当前一帧标准化传感器数据
float curAx = 0, curAy = 0, curAz = 1.0f;   // g（已减加速度零偏）
float curGx = 0, curGy = 0, curGz = 0;      // °/s（已减陀螺零偏）
float curPitch = 0, curRoll = 0, curYaw = 0;
float curAccMag = 1.0f, curAccJerk = 0.0f;
float curSwingDps = 0.0f;                   // 棒尖向下的角速度（世界系，拧腕无关）

// -------------------- 极简零依赖 JSON 解析小工具 --------------------
bool jsonExtractStr(const char* json, const char* key, char* out, size_t outSize) {
  char pattern[32];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (!p) return false;
  p = strchr(p + strlen(pattern), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (*p != '\"') return false;
  p++;
  size_t i = 0;
  while (*p && *p != '\"' && i + 1 < outSize) {
    out[i++] = *p++;
  }
  out[i] = '\0';
  return (i > 0);
}

bool jsonExtractNumber(const char* json, const char* key, float& outVal) {
  char pattern[32];
  snprintf(pattern, sizeof(pattern), "\"%s\"", key);
  const char* p = strstr(json, pattern);
  if (!p) return false;
  p = strchr(p + strlen(pattern), ':');
  if (!p) return false;
  p++;
  while (*p == ' ' || *p == '\t') p++;
  if (strncmp(p, "true", 4) == 0)  { outVal = 1.0f; return true; }
  if (strncmp(p, "false", 5) == 0) { outVal = 0.0f; return true; }
  char* endPtr = nullptr;
  float v = strtof(p, &endPtr);
  if (endPtr == p) return false;
  outVal = v;
  return true;
}

// -------------------- 持久化配置（Flash NVS，键名 <= 15 字符） --------------------
void loadConfig() {
  prefs.begin("airdrum", false);
  cfg.hitGyroThresh = prefs.getFloat("h_gyro", 220.0f);
  cfg.hitJerkThresh = prefs.getFloat("h_jerk", 0.90f);
  cfg.hitCooldownMs = static_cast<uint16_t>(prefs.getUInt("h_cool", 110));
  cfg.useMagFusion  = prefs.getBool("use_mag", false);
  cfg.swapPR        = prefs.getBool("swap_pr", false);
  cfg.invertHit     = prefs.getBool("inv_hit", false);
  magSensor.loadFromPrefs(prefs);
}

void saveConfig() {
  prefs.putFloat("h_gyro", cfg.hitGyroThresh);
  prefs.putFloat("h_jerk", cfg.hitJerkThresh);
  prefs.putUInt("h_cool", cfg.hitCooldownMs);
  prefs.putBool("use_mag", cfg.useMagFusion);
  prefs.putBool("swap_pr", cfg.swapPR);
  prefs.putBool("inv_hit", cfg.invertHit);
}

// -------------------- UDP 通信工具 --------------------
const char* modeToStr(StickMode m) {
  if (m == MODE_WAND)   return "wand";
  if (m == MODE_MELODY) return "melody";
  return "drum";
}

void openUdp(uint16_t localPort) {
  if (udpFd >= 0) lwip_close(udpFd);
  udpFd = lwip_socket(AF_INET, SOCK_DGRAM, 0);
  if (udpFd < 0) return;
  // 0xC0 → Wi-Fi 语音级优先队列 (WMM AC_VO)：信道拥挤时比普通流量更早抢到发送机会
  int tos = 0xC0, on = 1;
  lwip_setsockopt(udpFd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));
  lwip_setsockopt(udpFd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
  sockaddr_in local = {};
  local.sin_family = AF_INET;
  local.sin_port = htons(localPort);
  local.sin_addr.s_addr = INADDR_ANY;
  if (lwip_bind(udpFd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) != 0) {
    lwip_close(udpFd);
    udpFd = -1;
  }
}

bool sendUdpRaw(const IPAddress& ip, uint16_t port, const char* json) {
  if (udpFd < 0 || WiFi.status() != WL_CONNECTED) return false;
  sockaddr_in to = {};
  to.sin_family = AF_INET;
  to.sin_port = htons(port);
  to.sin_addr.s_addr = static_cast<uint32_t>(ip);
  int len = strlen(json);
  return lwip_sendto(udpFd, json, len, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == len;
}

// -------------------- 带序号发送 + 关键事件补发 --------------------
struct ResendSlot {
  char json[260];
  unsigned long dueMs;
  uint8_t left;
};
static ResendSlot resendSlots[6];
static uint8_t resendNext = 0;
static uint32_t txSeq = 0;
static uint32_t txFailCount = 0;
static uint32_t bootId = 0;
static uint32_t wifiDropCount = 0;
static uint8_t  wifiLastReason = 0;
static uint32_t loopMaxUs = 0;
static unsigned long lastNetMs = 0;

// critical=true 用于丢一包就会丢声音/丢动作的事件：Wi-Fi 下在 6ms / 25ms 后各补发一次，
// Hub 按序号 q 去重，所以不会重复出声。
void sendToHub(const char* json, bool critical = false) {
  if (!macDiscovered) return;

  char buf[340];
  size_t len = strlen(json);
  if (len < 2 || json[len - 1] != '}') return;
  int n = snprintf(buf, sizeof(buf), "%.*s,\"q\":%lu,\"b\":%lu}", static_cast<int>(len - 1), json,
                   static_cast<unsigned long>(++txSeq), static_cast<unsigned long>(bootId));
  if (n <= 0 || n >= static_cast<int>(sizeof(buf))) return;

  if (!sendUdpRaw(macIp, macPort, buf)) txFailCount++;
  if (critical && n < static_cast<int>(sizeof(resendSlots[0].json))) {
    ResendSlot& r = resendSlots[resendNext];
    resendNext = (resendNext + 1) % 6;
    memcpy(r.json, buf, n + 1);
    r.dueMs = millis() + 6;
    r.left = 2;
  }
}

void serviceResends(unsigned long now) {
  for (ResendSlot& r : resendSlots) {
    if (r.left == 0 || static_cast<long>(now - r.dueMs) < 0) continue;
    if (macDiscovered) sendUdpRaw(macIp, macPort, r.json);
    r.left--;
    r.dueMs = now + 19;
  }
}

void sendNetStatus() {
  bool up = WiFi.status() == WL_CONNECTED;
  char buf[230];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"net\",\"s\":\"%c\",\"fw\":\"2.2\",\"wifi\":%d,\"rssi\":%d,\"ch\":%d,\"ip\":\"%s\",\"hub\":%d,"
           "\"drops\":%lu,\"reason\":%u,\"up\":%lu,\"loop_us\":%lu,\"fail\":%lu}",
           STICK_SIDE, up ? 1 : 0, up ? static_cast<int>(WiFi.RSSI()) : 0, up ? static_cast<int>(WiFi.channel()) : 0,
           up ? WiFi.localIP().toString().c_str() : "", macDiscovered ? 1 : 0,
           static_cast<unsigned long>(wifiDropCount), wifiLastReason, millis() / 1000UL,
           static_cast<unsigned long>(loopMaxUs), static_cast<unsigned long>(txFailCount));
  loopMaxUs = 0;
  sendToHub(buf);
}

void sendDiscover() {
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"t\":\"discover\",\"s\":\"%c\",\"m\":\"%s\"}",
           STICK_SIDE, modeToStr(currentMode));
  IPAddress bcast(255, 255, 255, 255);
  sendUdpRaw(bcast, HUB_UDP_PORT, buf);
  if (STATIC_MAC_IP[0] != '\0') {
    IPAddress staticIp;
    if (staticIp.fromString(STATIC_MAC_IP)) {
      sendUdpRaw(staticIp, HUB_UDP_PORT, buf);
    }
  }
}

void sendHello() {
  char buf[300];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"hello\",\"s\":\"%c\",\"m\":\"%s\",\"fw\":\"2.2\","
           "\"mag\":\"%s\",\"mag_cal\":%d,\"use_mag\":%d,"
           "\"temp\":%.1f,\"alt\":%.2f,"
           "\"cfg\":{\"hit_gyro\":%.0f,\"hit_jerk\":%.2f,\"cooldown\":%u,\"use_mag\":%d,\"swap_pr\":%d,\"invert_hit\":%d}}",
           STICK_SIDE, modeToStr(currentMode),
           magSensor.typeName(), magSensor.calibrated ? 1 : 0, cfg.useMagFusion ? 1 : 0,
           bmpSensor.tempC, bmpSensor.relAltM,
           cfg.hitGyroThresh, cfg.hitJerkThresh, cfg.hitCooldownMs,
           cfg.useMagFusion ? 1 : 0, cfg.swapPR ? 1 : 0, cfg.invertHit ? 1 : 0);
  sendToHub(buf);
  Serial.printf("[UDP] hello -> %s\n", buf);
}

void sendCfgAck() {
  char buf[220];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"cfg_ack\",\"s\":\"%c\","
           "\"cfg\":{\"hit_gyro\":%.0f,\"hit_jerk\":%.2f,\"cooldown\":%u,\"use_mag\":%d,\"swap_pr\":%d,\"invert_hit\":%d}}",
           STICK_SIDE,
           cfg.hitGyroThresh, cfg.hitJerkThresh, cfg.hitCooldownMs,
           cfg.useMagFusion ? 1 : 0, cfg.swapPR ? 1 : 0, cfg.invertHit ? 1 : 0);
  sendToHub(buf, true);
  Serial.printf("[配置已保存] %s\n", buf);
}

void sendMode() {
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"t\":\"mode\",\"s\":\"%c\",\"m\":\"%s\"}",
           STICK_SIDE, modeToStr(currentMode));
  sendToHub(buf, true);
  Serial.printf("[模式切换] -> %s\n", modeToStr(currentMode));
}

void sendCal() {
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"t\":\"cal\",\"s\":\"%c\"}", STICK_SIDE);
  sendToHub(buf, true);
  Serial.printf("[鼓面回正] yawOffset=%.1f pitch=%.1f\n", yawOffset, curPitch);
}

void sendMagCalProgress(int pct, int done) {
  char buf[110];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"mag_cal\",\"s\":\"%c\",\"pct\":%d,\"done\":%d,\"mag_cal\":%d}",
           STICK_SIDE, pct, done, magSensor.calibrated ? 1 : 0);
  sendToHub(buf);
}

float relativeYaw() {
  return gy87Wrap180(curYaw - yawOffset);
}

void sendPose() {
  char buf[200];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"pose\",\"s\":\"%c\",\"yaw\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"m\":\"%s\","
           "\"temp\":%.1f,\"alt\":%.2f,\"mag\":\"%s\",\"mag_cal\":%d,\"use_mag\":%d}",
           STICK_SIDE, relativeYaw(), curPitch, curRoll, modeToStr(currentMode),
           bmpSensor.tempC, bmpSensor.relAltM,
           magSensor.typeName(), magSensor.calibrated ? 1 : 0, cfg.useMagFusion ? 1 : 0);
  sendToHub(buf);
}

void sendHit(const char* zone, int vel, float relYaw, float pitch, float jerk) {
  char buf[190];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"hit\",\"s\":\"%c\",\"zone\":\"%s\",\"vel\":%d,\"yaw\":%.1f,\"pitch\":%.1f,\"jerk\":%.2f}",
           STICK_SIDE, zone, vel, relYaw, pitch, jerk);
  sendToHub(buf, true);
}

void sendWandStart() {
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"t\":\"ws\",\"s\":\"%c\"}", STICK_SIDE);
  sendToHub(buf, true);
  Serial.println("[魔棒] 开始采集手势...");
}

void sendWandCancel() {
  char buf[64];
  snprintf(buf, sizeof(buf), "{\"t\":\"wc\",\"s\":\"%c\"}", STICK_SIDE);
  sendToHub(buf, true);
  Serial.println("[魔棒] 已取消短按误触采集");
}

void sendWandFrame() {
  float sign = cfg.invertHit ? -1.0f : 1.0f;
  float ax = sign * (cfg.swapPR ? curAy : curAx);
  float ay = sign * (cfg.swapPR ? curAx : curAy);
  float gx = sign * (cfg.swapPR ? curGy : curGx);
  float gy = sign * (cfg.swapPR ? curGx : curGy);

  char buf[210];
  unsigned long elapsed = millis() - wandStartMs;
  snprintf(buf, sizeof(buf),
           "{\"t\":\"wf\",\"s\":\"%c\",\"t_ms\":%lu,\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f}",
           STICK_SIDE, elapsed, ax, ay, curAz, gx, gy, curGz);
  sendToHub(buf);
}

void sendWandEnd() {
  char buf[80];
  snprintf(buf, sizeof(buf), "{\"t\":\"we\",\"s\":\"%c\",\"n\":%u}", STICK_SIDE, wandFrameCount);
  sendToHub(buf, true);
  Serial.printf("[魔棒] 采集结束，共 %u 帧\n", wandFrameCount);
}

void sendKnobDelta(int delta) {
  char buf[100];
  snprintf(buf, sizeof(buf), "{\"t\":\"knob\",\"s\":\"%c\",\"delta\":%d,\"roll\":%.1f}",
           STICK_SIDE, delta, curRoll);
  sendToHub(buf, true);
}

void sendMelody() {
  char buf[140];
  snprintf(buf, sizeof(buf),
           "{\"t\":\"mel\",\"s\":\"%c\",\"pitch\":%.1f,\"roll\":%.1f,\"btn\":%d,\"alt\":%.2f}",
           STICK_SIDE, curPitch, curRoll, (btnStable == LOW) ? 1 : 0, bmpSensor.relAltM);
  sendToHub(buf);
}

// -------------------- 回正 / 状态复位 --------------------
void clearZoneMemory() {
  lastZone[0] = '\0';
  lastZoneMs = 0;
}

void recenterYaw() {
  yawOffset = curYaw;
  clearZoneMemory();
  bmpSensor.resetBaseline();
  sendCal();
}

// 棒身轴向改变（网页切换 swap_pr / invert_hit）后，偏航基准需要重新建立
void resetYawReference() {
  yawUnwrapInit = false;
  yawInitialized = false;
  stroke.reset();
  clearZoneMemory();
}

// -------------------- 接收来自 Mac 网页控制台的双向指令 --------------------
void stopWandCaptureIfActive() {
  if (wandCapturing) {
    wandCapturing = false;
    sendWandEnd();
  }
}

void switchMode(StickMode target) {
  stopWandCaptureIfActive();
  stroke.reset();
  knobUsedDuringPress = false;
  knobAccumDeg = 0.0f;
  currentMode = target;
  sendMode();
}

void handleCommand(const char* rx);

// 每次循环把积压的 UDP 包收完（旧版一次循环只收一个）
void handleIncomingUdp() {
  for (int i = 0; i < 8 && udpFd >= 0; i++) {
    char rx[360];
    sockaddr_in from = {};
    socklen_t fromLen = sizeof(from);
    int len = lwip_recvfrom(udpFd, rx, sizeof(rx) - 1, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &fromLen);
    if (len <= 0) return;
    rx[len] = '\0';
    IPAddress fromIp(from.sin_addr.s_addr);
    uint16_t fromPort = ntohs(from.sin_port);

    char tStr[24] = {0};
    if (jsonExtractStr(rx, "t", tStr, sizeof(tStr)) && strcmp(tStr, "discover_ack") == 0) {
      // 以回包的真实来源地址为准：Mac 换网后，报文里写的 IP 可能是旧的
      macIp = fromIp;
      macPort = fromPort;
      lastHubUdpMs = millis();
      bool firstFound = !macDiscovered;
      macDiscovered = true;
      if (firstFound) {
        Serial.printf("[自动发现] ✅ 已找到 Mac Hub: %s:%u\n", macIp.toString().c_str(), macPort);
        sendHello();
      }
      continue;
    }

    if (macDiscovered && fromIp == macIp) lastHubUdpMs = millis();
    float n = 0;
    char cmd[8] = {0};
    if (jsonExtractStr(rx, "cmd", cmd, sizeof(cmd)) && strcmp(cmd, "ping") == 0 && jsonExtractNumber(rx, "n", n)) {
      char pong[56];
      snprintf(pong, sizeof(pong), "{\"t\":\"pong\",\"s\":\"%c\",\"n\":%ld}", STICK_SIDE, static_cast<long>(n));
      sendUdpRaw(fromIp, fromPort, pong);
      continue;
    }
    handleCommand(rx);
  }
}

void handleCommand(const char* rx) {
  char cmd[24] = {0};
  if (!jsonExtractStr(rx, "cmd", cmd, sizeof(cmd))) return;

  if (strcmp(cmd, "cfg") == 0) {
    float v = 0;
    if (jsonExtractNumber(rx, "hit_gyro", v))   cfg.hitGyroThresh = constrain(v, 90.0f, 600.0f);
    if (jsonExtractNumber(rx, "hit_jerk", v))   cfg.hitJerkThresh = constrain(v, 0.0f, 5.0f);
    if (jsonExtractNumber(rx, "cooldown", v))   cfg.hitCooldownMs = static_cast<uint16_t>(constrain(v, 50.0f, 400.0f));
    if (jsonExtractNumber(rx, "use_mag", v))    cfg.useMagFusion  = (v > 0.5f) && (magSensor.type != MAG_NONE);
    if (jsonExtractNumber(rx, "swap_pr", v))    cfg.swapPR        = (v > 0.5f);
    if (jsonExtractNumber(rx, "invert_hit", v)) cfg.invertHit     = (v > 0.5f);
    if (cfg.swapPR != lastSwapPR || cfg.invertHit != lastInvertHit) {
      lastSwapPR = cfg.swapPR;
      lastInvertHit = cfg.invertHit;
      resetYawReference();
    }
    saveConfig();
    sendCfgAck();
  } else if (strcmp(cmd, "cal_yaw") == 0) {
    recenterYaw();
  } else if (strcmp(cmd, "cal_mag") == 0) {
    if (magSensor.type == MAG_NONE) {
      sendMagCalProgress(0, 1);
      Serial.println("[磁力计] 未检测到 HMC5883L/QMC5883L/QMC5883P，跳过校准");
    } else {
      magSensor.startCalibration(millis(), 10000);
      lastMagCalNotifyMs = millis();
      sendMagCalProgress(0, 0);
      Serial.println("[磁力计] 开始 10 秒 8 字校准：请拿着棒子在空中画立体的 8 字，让棒尖朝上/下/左/右/前/后都转到...");
    }
  } else if (strcmp(cmd, "mode") == 0) {
    char mStr[16] = {0};
    if (jsonExtractStr(rx, "m", mStr, sizeof(mStr))) {
      if (strcmp(mStr, "wand") == 0)        switchMode(MODE_WAND);
      else if (strcmp(mStr, "melody") == 0) switchMode(MODE_MELODY);
      else                                  switchMode(MODE_DRUM);
    }
  }
}

// -------------------- 10 轴读取与姿态融合 --------------------
// 棒尖在 MPU6050 机体系中的方向。与旧版（芯片面朝上）时的手感完全一致：
//   swap_pr=0 invert_hit=0 → 棒尖 = +X     swap_pr=0 invert_hit=1 → 棒尖 = -X
//   swap_pr=1 invert_hit=0 → 棒尖 = -Y     swap_pr=1 invert_hit=1 → 棒尖 = +Y
// 由于俯仰/下挥角速度都由同一根棒尖轴推出，芯片朝上或朝下安装都能自洽。
void getTipAxis(float s[3]) {
  float sign = cfg.invertHit ? -1.0f : 1.0f;
  if (cfg.swapPR) { s[0] = 0.0f; s[1] = -sign; s[2] = 0.0f; }
  else            { s[0] = sign; s[1] = 0.0f;  s[2] = 0.0f; }
}

bool magFusionActive() {
  return cfg.useMagFusion && magSensor.calibrated && magSensor.type != MAG_NONE && !magSensor.isCalibrating();
}

// 由融合四元数推出鼓棒语义的 pitch / roll / yaw 与下挥角速度
void computeStickPose() {
  float s[3];
  getTipAxis(s);
  float u[3];
  ahrs.upVector(u[0], u[1], u[2]);

  // 俯仰 = 棒尖仰角（抬头为 +），与拧腕横滚无关
  float sinE = gy87Clamp(s[0] * u[0] + s[1] * u[1] + s[2] * u[2], -1.0f, 1.0f);
  curPitch = asinf(sinE) * GY87_RAD2DEG;

  // 横滚 = 绕棒身的转角（符号约定与旧版保持一致，旋律模式/旋钮无需改动）
  float sign = cfg.invertHit ? -1.0f : 1.0f;
  if (cfg.swapPR) curRoll = -sign * atan2f(u[0], u[2]) * GY87_RAD2DEG;
  else            curRoll =  sign * atan2f(u[1], u[2]) * GY87_RAD2DEG;

  // 偏航 = 棒尖在水平面的指向（世界系），左转为 +；棒尖接近竖直时航向无定义 → 保持上一值
  float t[3];
  ahrs.bodyToWorld(s, t);
  if (fabsf(t[2]) < 0.97f) {
    float yawWrapped = atan2f(t[1], t[0]) * GY87_RAD2DEG;
    if (!yawUnwrapInit) {
      curYaw = yawWrapped;
      lastYawWrapped = yawWrapped;
      yawUnwrapInit = true;
    } else {
      curYaw += gy87Wrap180(yawWrapped - lastYawWrapped);
      lastYawWrapped = yawWrapped;
    }
  }
  if (!yawInitialized && yawUnwrapInit) {
    yawOffset = curYaw;
    yawInitialized = true;
  }

  // 下挥角速度 = -d(仰角)/dt = ω·(up × s) / cos(仰角)：拧着手腕斜着打也不会掉灵敏度
  float h[3] = {u[1] * s[2] - u[2] * s[1],
                u[2] * s[0] - u[0] * s[2],
                u[0] * s[1] - u[1] * s[0]};
  float hn = sqrtf(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
  float proj = curGx * h[0] + curGy * h[1] + curGz * h[2];
  curSwingDps = proj / (hn > 0.2f ? hn : 0.2f);
}

void recoverImuBus() {
  imuFailCount = 0;
  Serial.println("[IMU] ⚠️ 连续读取失败，正在重置 I2C 总线...");
  Wire.end();
  delay(2);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  mpu.begin(MPU_GYRO_RANGE_CFG, MPU_ACC_RANGE_CFG);
  mpuConfigureLowPass(Wire, MPU_DLPF_CFG);
  if (magSensor.type != MAG_NONE) magSensor.begin(Wire);
  if (bmpSensor.present) bmpSensor.begin(Wire);
}

bool readImu10DOF(float dt, unsigned long now) {
  ImuRaw raw;
  if (!mpuReadRaw(Wire, MPU_ACC_LSB, MPU_GYRO_LSB, raw)) {
    if (++imuFailCount >= 25) recoverImuBus();
    return false;  // 丢弃坏帧，不把垃圾积分进姿态
  }
  imuFailCount = 0;

  float acc[3] = {raw.acc[0] - accOffset[0], raw.acc[1] - accOffset[1], raw.acc[2] - accOffset[2]};
  bool resting = gyroBias.feed(raw.gyro, acc);

  curAx = acc[0];
  curAy = acc[1];
  curAz = acc[2];
  curGx = raw.gyro[0] - gyroBias.bias[0];
  curGy = raw.gyro[1] - gyroBias.bias[1];
  curGz = raw.gyro[2] - gyroBias.bias[2];

  // 10ms 加速度矢量变化量（Jerk）：与旧版 100Hz 帧差同一量纲，网页 hit_jerk 门槛含义不变
  curAccMag = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (accHistCount >= 2) {
    float dx = acc[0] - accHist[1][0], dy = acc[1] - accHist[1][1], dz = acc[2] - accHist[1][2];
    curAccJerk = sqrtf(dx * dx + dy * dy + dz * dz);
  } else {
    curAccJerk = 0.0f;
    accHistCount++;
  }
  for (int i = 0; i < 3; i++) {
    accHist[1][i] = accHist[0][i];
    accHist[0][i] = acc[i];
  }

  const float gxr = curGx * GY87_DEG2RAD, gyr = curGy * GY87_DEG2RAD, gzr = curGz * GY87_DEG2RAD;

  // 磁力计：校准中喂样本；融合开启时 50Hz 提供新数据
  bool magActive = magFusionActive();
  if (magActive && !magFusionWasActive) ahrs.resetMagReference();
  magFusionWasActive = magActive;

  float magImu[3];
  const float* magPtr = nullptr;
  if (magSensor.isCalibrating()) magSensor.accumulateGyro(gxr, gyr, gzr, dt);
  if (magSensor.type != MAG_NONE && ++magTick >= MAG_EVERY_N) {
    magTick = 0;
    if (magSensor.isCalibrating()) {
      if (magSensor.feedCalibration(now)) magCalJustFinished = true;
    } else if (magActive) {
      bool isNew = false;
      if (magSensor.readImuFrame(magImu, isNew) && isNew) magPtr = magImu;
    }
  }

  float gain = (now < ahrsBoostUntilMs) ? 5.0f : 1.0f;
  ahrs.update(gxr, gyr, gzr, acc[0], acc[1], acc[2], dt, resting, magPtr, magSensor.expectedNorm, gain);

  computeStickPose();
  return true;
}

// -------------------- 鼓区判定（带迟滞） --------------------
const char* rawDrumZone(float relYaw, float pitch) {
  if (STICK_SIDE == 'L') {
    if (pitch >= CYMBAL_PITCH_DEG)  return "crash";
    if (relYaw >= L_HIHAT_OPEN_YAW) return "hihat_open";
    if (relYaw <= L_SNARE_YAW)      return "snare";
    return "hihat_closed";
  } else {
    if (pitch >= CYMBAL_PITCH_DEG)  return "ride";
    if (relYaw >= R_TOM_HIGH_YAW)   return "snare";
    if (relYaw >= R_TOM_FLOOR_YAW)  return "tom_high";
    return "tom_floor";
  }
}

const char* determineDrumZone(float relYaw, float pitch, unsigned long now) {
  const char* zone = rawDrumZone(relYaw, pitch);
  bool recent = (lastZone[0] != '\0') && (now - lastZoneMs <= ZONE_STICKY_MS);
  if (recent && strcmp(zone, lastZone) != 0) {
    // 离上一次的鼓只差几度 → 仍算同一个鼓（连续敲同一鼓时不会在边界上来回串）
    const float dy[3] = {0.0f, -ZONE_HYST_YAW, ZONE_HYST_YAW};
    const float dp[3] = {0.0f, -ZONE_HYST_PITCH, ZONE_HYST_PITCH};
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        const char* z = rawDrumZone(relYaw + dy[i], pitch + dp[j]);
        if (strcmp(z, lastZone) == 0) return z;
      }
    }
  }
  return zone;
}

// -------------------- 多特征抗误触敲击检测 --------------------
void emitDrumHit(const StrokeEvent& ev, unsigned long now) {
  float span = VEL_FULL_DPS - cfg.hitGyroThresh;
  float norm = (span > 1.0f) ? (ev.peakDps - cfg.hitGyroThresh) / span : 1.0f;
  norm = gy87Clamp(norm, 0.0f, 1.0f);
  int vel = 42 + static_cast<int>(85.0f * powf(norm, 0.6f) + 0.5f);  // 轻敲也有足够音量
  vel = constrain(vel, 1, 127);

  // 击打姿态 = 急停被确认这一刻的棒尖指向
  float zoneYaw = relativeYaw();
  float zonePitch = curPitch;

  bool buttonHeld = (btnStable == LOW);
  const char* zone;
  if (buttonHeld) {
    kickFiredDuringPress = true;
    zone = "kick";
  } else {
    zone = determineDrumZone(zoneYaw, zonePitch, now);
    strncpy(lastZone, zone, sizeof(lastZone) - 1);
    lastZone[sizeof(lastZone) - 1] = '\0';
    lastZoneMs = now;
  }

  sendHit(zone, vel, zoneYaw, zonePitch, ev.peakJerk);
  Serial.printf("[击打] side=%c zone=%s vel=%d yaw=%.1f pitch=%.1f (起挥 yaw %.1f / pitch %.1f) peak=%.0f°/s jerk=%.2f by=%s %lums\n",
                STICK_SIDE, zone, vel, zoneYaw, zonePitch, ev.startYaw, ev.startPitch,
                ev.peakDps, ev.peakJerk, strokeReasonName(ev.reason), ev.durationMs);
}

void processDrumHit(unsigned long now) {
  stroke.thresholdDps = cfg.hitGyroThresh;
  stroke.jerkThresh = cfg.hitJerkThresh;
  stroke.cooldownMs = cfg.hitCooldownMs;

  StrokeEvent ev;
  if (stroke.update(now, curSwingDps, curAccJerk, curPitch, relativeYaw(), ev)) {
    emitDrumHit(ev, now);
  } else if (ev.rejected) {
    // 串口诊断：漏触发时看这里就知道是哪个门槛拦下的
    Serial.printf("[未出声] reason=%s peak=%.0f°/s jerk=%.2f (门槛 %.0f°/s / %.2fg) %lums\n",
                  strokeReasonName(ev.reason), ev.peakDps, ev.peakJerk,
                  cfg.hitGyroThresh, cfg.hitJerkThresh, ev.durationMs);
  }
}

// -------------------- 按钮状态机（单击 / 双击 / 三击 / 长按） --------------------
void handleButton(unsigned long now) {
  bool raw = digitalRead(PIN_BUTTON);
  if (raw != btnRawLast) {
    btnRawLast = raw;
    btnLastDebounceMs = now;
  }

  if (now - btnLastDebounceMs >= BTN_DEBOUNCE_MS) {
    if (raw != btnStable) {
      btnStable = raw;
      if (btnStable == LOW) {
        btnPressStartMs = now;
        kickFiredDuringPress = false;
        knobUsedDuringPress = false;
        knobAccumDeg = 0.0f;
      } else {
        unsigned long pressDur = now - btnPressStartMs;

        if (currentMode == MODE_WAND && knobUsedDuringPress) {
          // 刚才在拧手腕旋钮，松开不触发咒语识别
          knobUsedDuringPress = false;
          knobAccumDeg = 0.0f;
          clickCount = 0;
        } else if (currentMode == MODE_WAND && wandCapturing) {
          if (pressDur < SHORT_CLICK_MAX_MS && wandMaxGyro < 70.0f) {
            wandCapturing = false;
            sendWandCancel();
            clickCount = (now - lastShortReleaseMs <= MULTI_CLICK_GAP_MS) ? (clickCount + 1) : 1;
            lastShortReleaseMs = now;
          } else {
            stopWandCaptureIfActive();
            clickCount = 0;
          }
        } else if (currentMode == MODE_DRUM && kickFiredDuringPress) {
          kickFiredDuringPress = false;
          clickCount = 0;
        } else if (pressDur < SHORT_CLICK_MAX_MS) {
          clickCount = (now - lastShortReleaseMs <= MULTI_CLICK_GAP_MS) ? (clickCount + 1) : 1;
          lastShortReleaseMs = now;
        }
      }
    }
  }

  // 多击判定窗口结束 -> 执行单击 / 双击 / 三击
  if (clickCount > 0 && btnStable == HIGH && (now - lastShortReleaseMs > MULTI_CLICK_GAP_MS)) {
    uint8_t clicks = clickCount;
    clickCount = 0;
    if (clicks >= 3) {
      switchMode(MODE_MELODY);
    } else if (clicks == 2) {
      if (currentMode == MODE_DRUM) switchMode(MODE_WAND);
      else switchMode(MODE_DRUM);
    } else if (clicks == 1 && currentMode == MODE_DRUM) {
      recenterYaw();
    }
  }

  // 魔棒模式：按住超过 140ms 开始采集手势（若是左手纯拧手腕则切为连续旋钮）
  if (currentMode == MODE_WAND && btnStable == LOW && !wandCapturing && !knobUsedDuringPress) {
    unsigned long heldMs = now - btnPressStartMs;
    if (STICK_SIDE == 'L' && heldMs >= KNOB_HOLD_START_MS) {
      float rollRate = fabsf(curGx);
      if (rollRate > 45.0f && fabsf(curGy) < 85.0f && fabsf(curGz) < 85.0f) {
        knobUsedDuringPress = true;
        clickCount = 0;
        lastKnobMs = now;
      }
    }
    if (!knobUsedDuringPress && heldMs >= WAND_HOLD_START_MS) {
      wandCapturing = true;
      wandStartMs = now;
      wandFrameCount = 0;
      wandMaxGyro = 0.0f;
      lastWandMs = now;
      sendWandStart();
    }
  }

  if (currentMode == MODE_WAND && wandCapturing) {
    if ((now - wandStartMs >= MAX_WAND_MS) || (wandFrameCount >= MAX_WAND_FRAMES)) {
      stopWandCaptureIfActive();
    }
  }
}

// -------------------- Wi-Fi + 自动发现 + OTA 管理 --------------------
void maintainWiFi(unsigned long now) {
  wl_status_t status = WiFi.status();
  if (status == WL_CONNECTED) {
    if (!wasWifiConnected) {
      wasWifiConnected = true;
      macDiscovered = false;
      lastDiscoverMs = 0;
      uint16_t localPort = (STICK_SIDE == 'L') ? 4211 : 4212;
      openUdp(localPort);

      Serial.print("[WiFi] ✅ 已连接! 本机 IP: ");
      Serial.print(WiFi.localIP());
      Serial.printf(" (UDP:%u) 正在自动寻找 Mac Hub...\n", localPort);

      if (!otaStarted) {
        ArduinoOTA.setHostname(STICK_SIDE == 'L' ? "AirDrum-L" : "AirDrum-R");
        ArduinoOTA.begin();
        otaStarted = true;
      }
    }

    // Hub 重启 / Mac 换了 IP：旧版会一直往旧地址发，直到手动复位；现在自动重新寻找
    if (macDiscovered && now - lastHubUdpMs >= HUB_SILENT_MS) {
      macDiscovered = false;
      Serial.println("[自动发现] Hub 无响应，重新寻找...");
    }
    if (!macDiscovered && (now - lastDiscoverMs >= DISCOVER_RETRY_MS)) {
      lastDiscoverMs = now;
      sendDiscover();
    }
    return;
  }

  if (wasWifiConnected) {
    wasWifiConnected = false;
    macDiscovered = false;
    lastWifiAttemptMs = now;  // 先让系统自动重连，避免立刻 disconnect() 把它打断
    Serial.println("[WiFi] 连接断开，正在尝试后台重连...");
  }

  if (now - lastWifiAttemptMs >= WIFI_RETRY_MS) {
    lastWifiAttemptMs = now;
    Serial.printf("[WiFi] 正在连接 %s ...\n", WIFI_SSID);
    WiFi.disconnect(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}

// -------------------- 开机静止校准 --------------------
// 旧版 calcOffsets(true, true) 无条件假设“芯片朝上平放”：手持或斜放开机时，会把真实倾斜
// 当成加速度零点永久扣掉（俯仰偏几十度）。现在：
//   - 陀螺零偏：取 1 秒窗口平均，要求窗口足够安静；5 秒内都不安静就用最安静的窗口
//   - 加速度零偏：只有检测到确实接近水平平放（芯片朝上或朝下，倾斜 < ~7°）时才校准
void calibrateImuAtBoot() {
  Serial.println("请保持棒子静止约 1 秒（平放桌面最佳），正在校准陀螺零偏...");
  const int N = 200;
  float bestRange = 1e9f;
  float bestG[3] = {0, 0, 0};
  float bestA[3] = {0, 0, 1};
  bool found = false;
  unsigned long deadline = millis() + 5000;

  while (!found && millis() < deadline) {
    float sumG[3] = {0, 0, 0}, sumA[3] = {0, 0, 0};
    float mnG[3] = {1e9f, 1e9f, 1e9f}, mxG[3] = {-1e9f, -1e9f, -1e9f};
    float anMin = 1e9f, anMax = -1e9f;
    int n = 0, fails = 0;
    while (n < N && fails < 50) {
      delay(5);
      ImuRaw r;
      if (!mpuReadRaw(Wire, MPU_ACC_LSB, MPU_GYRO_LSB, r)) { fails++; continue; }
      float an = sqrtf(r.acc[0] * r.acc[0] + r.acc[1] * r.acc[1] + r.acc[2] * r.acc[2]);
      if (an < anMin) anMin = an;
      if (an > anMax) anMax = an;
      for (int i = 0; i < 3; i++) {
        sumG[i] += r.gyro[i];
        sumA[i] += r.acc[i];
        if (r.gyro[i] < mnG[i]) mnG[i] = r.gyro[i];
        if (r.gyro[i] > mxG[i]) mxG[i] = r.gyro[i];
      }
      n++;
    }
    if (n < N / 2) break;  // I2C 异常，放弃
    float range = 0.0f;
    for (int i = 0; i < 3; i++) range = fmaxf(range, mxG[i] - mnG[i]);
    if (range < bestRange) {
      bestRange = range;
      for (int i = 0; i < 3; i++) {
        bestG[i] = sumG[i] / n;
        bestA[i] = sumA[i] / n;
      }
    }
    if (range < 3.0f && (anMax - anMin) < 0.06f) found = true;
  }

  if (bestRange < 12.0f) {
    gyroBias.setBias(bestG);
    Serial.printf("✅ 陀螺零偏 = (%.2f, %.2f, %.2f) °/s%s\n", bestG[0], bestG[1], bestG[2],
                  found ? "" : "（开机时没完全静止，之后放在桌上静止 2 秒会自动修正）");
  } else {
    float zero[3] = {0, 0, 0};
    gyroBias.setBias(zero);
    Serial.println("⚠️ 开机时一直在动，暂不扣陀螺零偏；放在桌上静止 2 秒会自动校准");
  }

  bool flatUp   = fabsf(bestA[0]) < 0.12f && fabsf(bestA[1]) < 0.12f && fabsf(bestA[2] - 1.0f) < 0.12f;
  bool flatDown = fabsf(bestA[0]) < 0.12f && fabsf(bestA[1]) < 0.12f && fabsf(bestA[2] + 1.0f) < 0.12f;
  if (found && (flatUp || flatDown)) {
    accOffset[0] = bestA[0];
    accOffset[1] = bestA[1];
    accOffset[2] = bestA[2] - (flatUp ? 1.0f : -1.0f);
    Serial.printf("✅ 已平放：加速度零偏 = (%.3f, %.3f, %.3f) g\n", accOffset[0], accOffset[1], accOffset[2]);
  } else {
    accOffset[0] = accOffset[1] = accOffset[2] = 0.0f;
    Serial.println("ℹ️ 开机时未水平平放，跳过加速度零偏校准（不会把倾斜误当零点）");
  }

  curAx = bestA[0] - accOffset[0];
  curAy = bestA[1] - accOffset[1];
  curAz = bestA[2] - accOffset[2];
}

// -------------------- 初始化与主循环 --------------------
void setup() {
  // 旧版默认：USB 插着但没人读串口时，每行日志最多卡住主循环约 2 秒（击打/姿态全部停摆）。
  // 现在缓冲区满就直接丢日志，绝不阻塞。
  Serial.setTxBufferSize(2048);
  Serial.setTxTimeoutMs(0);
  bootId = esp_random() & 0xFFFFFF;
  Serial.begin(115200);
  unsigned long startWait = millis();
  while (!Serial && millis() - startWait < 2000) {
    delay(10);
  }

  Serial.println("\n==========================================================");
  Serial.printf("  AirDrum + Smart Wand + Melody V2.2 启动 (Side = %c)\n", STICK_SIDE);
  Serial.println("==========================================================");

  pinMode(PIN_BUTTON, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);

  loadConfig();
  lastSwapPR = cfg.swapPR;
  lastInvertHit = cfg.invertHit;

  byte status = mpu.begin(MPU_GYRO_RANGE_CFG, MPU_ACC_RANGE_CFG); // ±2000°/s, ±16g
  if (status != 0) {
    Serial.printf("❌ MPU6050 初始化失败 (status=%u)，请先运行 01_i2c_scanner 检查接线！\n", status);
    while (true) delay(500);
  }
  mpuConfigureLowPass(Wire, MPU_DLPF_CFG);
  delay(50);

  // 开启直通并探测 GY-87 的磁力计与 BMP180 气压温度计
  if (magSensor.begin(Wire)) {
    Serial.printf("✅ 检测到磁力计：%s (已校准=%d)\n", magSensor.typeName(), magSensor.calibrated ? 1 : 0);
    if (magSensor.calibrated) {
      char mapName[8];
      GY87Mag::axisMapName(magSensor.axisMap, mapName, sizeof(mapName));
      Serial.printf("   轴向映射 %s，9 轴防偏 %s\n", mapName, cfg.useMagFusion ? "开启" : "关闭");
    } else if (magSensor.legacyCalibration) {
      Serial.println("   ⚠️ 检测到旧版固件的 8 字校准（不含轴向信息），已停用 9 轴；请在网页重新做一次「10 秒 8 字校准」");
    }
  } else {
    cfg.useMagFusion = false;
    Serial.println("ℹ️ 未检测到磁力计，将使用稳定的 6 轴模式");
  }
  if (bmpSensor.begin(Wire)) {
    Serial.println("✅ 检测到 BMP180 气压温度计");
  }

  calibrateImuAtBoot();
  ahrs.initFromAccel(curAx, curAy, curAz);
  ahrsBoostUntilMs = millis() + AHRS_BOOST_MS;
  resetYawReference();
  computeStickPose();
  Serial.printf("当前棒尖俯仰 %.1f°（抬起棒尖应为正；若为负请在网页勾/取消「反转上下挥击方向」）\n", curPitch);

  lastImuMicros = micros();
  nextImuUs = lastImuMicros + IMU_INTERVAL_US;

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // 关闭休眠确保最低敲击延迟
  WiFi.setAutoReconnect(true);
  // 校园网同名热点很多：默认连“最先扫到的”，这里改为扫完全部信道后连信号最强的
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    if (wasWifiConnected) wifiDropCount++;
    wifiLastReason = info.wifi_sta_disconnected.reason;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  lastWifiAttemptMs = millis();
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] 开始连接 %s（请确认已扣上 U.FL 天线）...\n", WIFI_SSID);
}

void handleMagCalibrationStatus(unsigned long now) {
  if (magCalJustFinished) {
    magCalJustFinished = false;
    stroke.reset();  // 校准期间没有做击打检测，丢弃残留的跟踪状态
    if (magSensor.lastCalibrationOk) {
      magSensor.saveToPrefs(prefs);
      cfg.useMagFusion = true;
      saveConfig();
      sendCfgAck();
      ahrs.resetMagReference();
      char mapName[8];
      GY87Mag::axisMapName(magSensor.axisMap, mapName, sizeof(mapName));
      Serial.printf("[磁力计] 🎉 8 字校准完成：样本 %u，轴向 %s，残差 %.2f（次优 %.2f），%s拟合；已自动开启 9 轴防偏！\n",
                    magSensor.calSampleCount, mapName, magSensor.calFitRatio, magSensor.calSecondRatio,
                    magSensor.calUsedEllipsoid ? "椭球" : "min/max");
    } else {
      Serial.printf("[磁力计] ⚠️ 校准失败（样本 %u，残差 %.2f / 次优 %.2f）：%s\n",
                    magSensor.calSampleCount, magSensor.calFitRatio, magSensor.calSecondRatio,
                    magSensor.calFailReason);
    }
    sendMagCalProgress(100, 1);
  } else if (magSensor.isCalibrating() && now - lastMagCalNotifyMs >= MAG_CAL_NOTIFY_MS) {
    lastMagCalNotifyMs = now;
    sendMagCalProgress(magSensor.progressPercent(now), 0);
  }
}

void loop() {
  unsigned long now = millis();
  static unsigned long prevLoopUs = 0;
  unsigned long loopUs = micros();
  if (prevLoopUs && loopUs - prevLoopUs > loopMaxUs) loopMaxUs = loopUs - prevLoopUs;
  prevLoopUs = loopUs;

  maintainWiFi(now);
  if (otaStarted) ArduinoOTA.handle();
  if (wasWifiConnected) handleIncomingUdp();
  serviceResends(now);
  handleButton(now);

  // 非阻塞更新 BMP180 室温与相对高度 (4Hz)
  bmpSensor.update(now);

  // 200Hz 主传感器循环（按 micros 定时，dt 取真实采样间隔）
  unsigned long nowUs = micros();
  if (static_cast<long>(nowUs - nextImuUs) >= 0) {
    nextImuUs += IMU_INTERVAL_US;
    if (static_cast<long>(nowUs - nextImuUs) > static_cast<long>(4 * IMU_INTERVAL_US)) {
      nextImuUs = nowUs + IMU_INTERVAL_US;  // 落后太多（如 OTA）直接追平，不连续补帧
    }
    float dt = (nowUs - lastImuMicros) * 1e-6f;
    if (dt <= 0.0005f || dt > 0.05f) dt = IMU_INTERVAL_US * 1e-6f;

    if (readImu10DOF(dt, now)) {
      lastImuMicros = nowUs;
      if (currentMode == MODE_DRUM && !magSensor.isCalibrating()) {
        processDrumHit(now);
      } else if (currentMode == MODE_WAND && wandCapturing) {
        float gyroMag = sqrtf(curGx * curGx + curGy * curGy + curGz * curGz);
        if (gyroMag > wandMaxGyro) wandMaxGyro = gyroMag;
      } else if (currentMode == MODE_WAND && knobUsedDuringPress) {
        knobAccumDeg += curGx * dt;
      }
    }
  }

  // 磁力计 10 秒 8 字校准进度播报 / 完成处理
  handleMagCalibrationStatus(now);

  // 魔棒连续旋钮 20Hz 上报（每转 8° 触发一格音量变化）
  if (currentMode == MODE_WAND && knobUsedDuringPress && (now - lastKnobMs >= KNOB_INTERVAL_MS)) {
    lastKnobMs = now;
    int steps = static_cast<int>(knobAccumDeg / 8.0f);
    if (steps != 0) {
      knobAccumDeg -= steps * 8.0f;
      sendKnobDelta(steps);
    }
  }

  // 魔棒模式 50Hz 上报手势轨迹帧
  if (currentMode == MODE_WAND && wandCapturing && (now - lastWandMs >= WAND_INTERVAL_MS)) {
    lastWandMs = now;
    if (wandFrameCount < MAX_WAND_FRAMES) {
      sendWandFrame();
      wandFrameCount++;
    }
  }

  // 空气旋律模式 25Hz 上报音高与力度控制
  if (currentMode == MODE_MELODY && (now - lastMelMs >= MEL_INTERVAL_MS)) {
    lastMelMs = now;
    sendMelody();
  }

  // 10Hz 姿态 + 环境遥测
  if (now - lastPoseMs >= POSE_INTERVAL_MS) {
    lastPoseMs = now;
    sendPose();
  }

  if (now - lastNetMs >= NET_INTERVAL_MS) {
    lastNetMs = now;
    sendNetStatus();
  }
}
