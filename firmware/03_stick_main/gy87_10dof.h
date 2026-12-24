/*
 * ============================================================
 *  gy87_10dof.h —— GY-87 10 轴驱动 + 抗冲击姿态融合 + 击打检测（V2.1）
 *  包含：
 *    1. MPU6050 寄存器级配置（打开 DLPF 抗混叠）+ 带校验的 14 字节突发读取
 *    2. 磁力计自动识别：HMC5883L (0x1E) / QMC5883L (0x0D) / QMC5883P (0x2C)
 *       + 10 秒 8 字校准（椭球拟合 + 陀螺辅助自动识别磁力计轴向）+ NVS 掉电保存
 *    3. BMP180 气压温度计非阻塞状态机（测室温 + 相对举高高度变化）
 *    4. StickAHRS：Mahony 四元数融合
 *         - 挥棒时自动停止信任加速度计（离心/切向加速度不再把俯仰拉偏）
 *         - 磁力计只修正“航向”，磁干扰不会污染俯仰/横滚，且修正速率限幅、不会跳变
 *    5. GyroBiasTracker：放在桌上静止时在线重估陀螺零偏（越用越准，不再越敲越偏）
 *    6. StrokeDetector：峰值 + 急停多证据击打状态机（带重新上膛，防漏击/防双击）
 *
 *  说明：只依赖 ESP32 Arduino 自带的 Wire / Preferences / math，无需额外装库！
 * ============================================================
 */

#ifndef GY87_10DOF_H
#define GY87_10DOF_H

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>

static const uint8_t GY87_MPU6050_ADDR  = 0x68;
static const uint8_t GY87_HMC5883L_ADDR = 0x1E;
static const uint8_t GY87_QMC5883L_ADDR = 0x0D;
static const uint8_t GY87_QMC5883P_ADDR = 0x2C;
static const uint8_t GY87_BMP180_ADDR   = 0x77;

static const float GY87_DEG2RAD = 0.0174532925f;
static const float GY87_RAD2DEG = 57.2957795f;

enum GY87MagType {
  MAG_NONE     = 0,
  MAG_HMC5883L = 1,
  MAG_QMC5883L = 2,
  MAG_QMC5883P = 3
};

inline float gy87Clamp(float v, float lo, float hi) {
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float gy87Wrap180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

inline float gy87WrapPi(float rad) {
  const float pi = 3.14159265f;
  while (rad > pi) rad -= 2.0f * pi;
  while (rad < -pi) rad += 2.0f * pi;
  return rad;
}

inline bool i2cProbe(TwoWire& wire, uint8_t addr) {
  wire.beginTransmission(addr);
  return (wire.endTransmission() == 0);
}

inline bool gy87WriteReg(TwoWire& wire, uint8_t addr, uint8_t reg, uint8_t val) {
  wire.beginTransmission(addr);
  wire.write(reg);
  wire.write(val);
  return (wire.endTransmission() == 0);
}

inline void enableMpuBypass(TwoWire& wire) {
  if (!i2cProbe(wire, GY87_MPU6050_ADDR)) return;
  // 唤醒 MPU6050 并选用 X 轴陀螺 PLL 作时钟（旧版写 0x00 会退回精度较差的内部 RC 振荡器）
  gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x6B, 0x01);
  delay(10);
  // 关闭 MPU6050 内部 I2C 主控模式 (USER_CTRL 0x6A = 0x00)
  gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x6A, 0x00);
  // 开启 I2C Bypass 直通模式 (INT_PIN_CFG 0x37 = 0x02)
  gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x37, 0x02);
  delay(10);
}

// ============================================================
//  MPU6050：抗混叠配置 + 带校验的原始数据读取
// ============================================================
// MPU6050_light::begin() 会把 CONFIG 写成 0x00（DLPF 关闭，带宽 260Hz）。
// 旧版以 100Hz 采样这样的信号会严重混叠：挥棒急停的冲击尖峰随机落在两个采样点之间，
// Jerk 时有时无 → “轻敲偶发不响”。DLPF_CFG=3 → 陀螺 42Hz / 加速度 44Hz 带宽（约 5ms 延迟）。
inline bool mpuConfigureLowPass(TwoWire& wire, uint8_t dlpfCfg) {
  bool ok = gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x6B, 0x01);            // PLL 时钟
  ok = gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x19, 0x00) && ok;           // SMPLRT_DIV = 0 → 1kHz
  ok = gy87WriteReg(wire, GY87_MPU6050_ADDR, 0x1A, dlpfCfg & 0x07) && ok; // CONFIG.DLPF_CFG
  return ok;
}

struct ImuRaw {
  float acc[3];        // 单位 g
  float gyro[3];       // 单位 °/s
  bool gyroSaturated;  // 任一轴打满量程
};

// 一次性突发读取 14 字节。读取失败 / 总线卡死（全 0x00 或全 0xFF）时返回 false，
// 调用方直接丢弃这一帧，而不是像旧版那样把垃圾数据积分进姿态里（姿态“乱跳”的来源之一）。
inline bool mpuReadRaw(TwoWire& wire, float accLsbPerG, float gyroLsbPerDps, ImuRaw& out) {
  wire.beginTransmission(GY87_MPU6050_ADDR);
  wire.write(0x3B);
  if (wire.endTransmission(false) != 0) return false;
  if (wire.requestFrom(static_cast<uint8_t>(GY87_MPU6050_ADDR), static_cast<uint8_t>(14)) != 14) return false;

  uint8_t b[14];
  bool allSame = true;
  for (int i = 0; i < 14; i++) {
    int v = wire.read();
    if (v < 0) return false;
    b[i] = static_cast<uint8_t>(v);
    if (b[i] != b[0]) allSame = false;
  }
  if (allSame) return false;

  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    r[i] = static_cast<int16_t>((static_cast<uint16_t>(b[2 * i]) << 8) | b[2 * i + 1]);
  }
  for (int i = 0; i < 3; i++) out.acc[i] = static_cast<float>(r[i]) / accLsbPerG;
  out.gyroSaturated = false;
  for (int i = 0; i < 3; i++) {
    int16_t g = r[4 + i];
    if (g >= 32700 || g <= -32700) out.gyroSaturated = true;
    out.gyro[i] = static_cast<float>(g) / gyroLsbPerDps;
  }
  return true;
}

// ============================================================
//  三轴磁力计驱动（自动兼容 HMC5883L / QMC5883L / QMC5883P）
// ============================================================
static const uint16_t GY87_MAG_CAL_MAX = 600;  // 50Hz × 12s，约 14KB

class GY87Mag {
public:
  GY87MagType type = MAG_NONE;
  bool calibrated = false;

  float bx = 0.0f, by = 0.0f, bz = 0.0f;  // 硬铁偏置（磁力计原始坐标）
  float sx = 1.0f, sy = 1.0f, sz = 1.0f;  // 轴对齐软铁缩放
  uint8_t axisMap = 0;                    // 磁力计轴 → MPU6050 轴的带符号置换（0 = 原样）
  float expectedNorm = 0.0f;              // 校准后的磁场模长，用来实时剔除磁干扰

  // 旧版固件留下的校准没有轴向信息 → 需要重新做一次 8 字校准
  bool legacyCalibration = false;

  // 最近一次 8 字校准的诊断信息
  bool lastCalibrationOk = false;
  const char* calFailReason = "";
  float calFitRatio = -1.0f;     // 最佳轴向的相对残差（越小越好，正常 < 0.3）
  float calSecondRatio = -1.0f;  // 次优轴向的相对残差（应明显更大）
  uint16_t calSampleCount = 0;
  bool calUsedEllipsoid = false;

  bool begin(TwoWire& wire) {
    _wire = &wire;
    enableMpuBypass(wire);

    if (i2cProbe(wire, GY87_HMC5883L_ADDR)) {
      type = MAG_HMC5883L;
      writeReg(GY87_HMC5883L_ADDR, 0x00, 0x70); // 8次平均, 15Hz, 正常测量
      writeReg(GY87_HMC5883L_ADDR, 0x01, 0x20); // ±1.3 Ga 增益
      writeReg(GY87_HMC5883L_ADDR, 0x02, 0x00); // 连续测量模式
      return true;
    }

    if (i2cProbe(wire, GY87_QMC5883L_ADDR)) {
      type = MAG_QMC5883L;
      writeReg(GY87_QMC5883L_ADDR, 0x0B, 0x01); // 推荐 SET/RESET 周期
      writeReg(GY87_QMC5883L_ADDR, 0x09, 0x1D); // 连续模式, 200Hz, ±8G, OSR=512
      return true;
    }

    if (i2cProbe(wire, GY87_QMC5883P_ADDR)) {
      type = MAG_QMC5883P;
      // QST 官方初始化序列（QMC5883P, 地址 0x2C）
      writeReg(GY87_QMC5883P_ADDR, 0x29, 0x06); // 配置三轴极性
      writeReg(GY87_QMC5883P_ADDR, 0x0B, 0x08); // 开启 Set/Reset，量程 ±8G
      writeReg(GY87_QMC5883P_ADDR, 0x0A, 0xCD); // Normal 连续测量，200Hz ODR，OSR1=8
      delay(10);
      return true;
    }

    type = MAG_NONE;
    return false;
  }

  const char* typeName() const {
    if (type == MAG_HMC5883L) return "HMC5883L";
    if (type == MAG_QMC5883L) return "QMC5883L";
    if (type == MAG_QMC5883P) return "QMC5883P";
    return "NONE";
  }

  bool readRaw(float& mx, float& my, float& mz) {
    if (!_wire || type == MAG_NONE) return false;

    if (type == MAG_HMC5883L) {
      _wire->beginTransmission(GY87_HMC5883L_ADDR);
      _wire->write(0x03);
      if (_wire->endTransmission(false) != 0) return false;
      if (_wire->requestFrom(static_cast<uint8_t>(GY87_HMC5883L_ADDR), static_cast<uint8_t>(6)) != 6) return false;
      int16_t rx = (static_cast<int16_t>(_wire->read()) << 8) | _wire->read();
      int16_t rz = (static_cast<int16_t>(_wire->read()) << 8) | _wire->read(); // HMC 顺序是 X, Z, Y!
      int16_t ry = (static_cast<int16_t>(_wire->read()) << 8) | _wire->read();
      if (rx == -4096 || ry == -4096 || rz == -4096) return false;
      mx = static_cast<float>(rx);
      my = static_cast<float>(ry);
      mz = static_cast<float>(rz);
      return true;
    }

    if (type == MAG_QMC5883L) {
      _wire->beginTransmission(GY87_QMC5883L_ADDR);
      _wire->write(0x00);
      if (_wire->endTransmission(false) != 0) return false;
      if (_wire->requestFrom(static_cast<uint8_t>(GY87_QMC5883L_ADDR), static_cast<uint8_t>(6)) != 6) return false;
      uint8_t xLo = _wire->read(), xHi = _wire->read(); // QMC 是 X, Y, Z 小端序
      uint8_t yLo = _wire->read(), yHi = _wire->read();
      uint8_t zLo = _wire->read(), zHi = _wire->read();
      mx = static_cast<float>(static_cast<int16_t>((xHi << 8) | xLo));
      my = static_cast<float>(static_cast<int16_t>((yHi << 8) | yLo));
      mz = static_cast<float>(static_cast<int16_t>((zHi << 8) | zLo));
      return true;
    }

    if (type == MAG_QMC5883P) {
      _wire->beginTransmission(GY87_QMC5883P_ADDR);
      _wire->write(0x01); // QMC5883P 数据起始寄存器为 0x01 (XOUT_LSB..ZOUT_MSB)
      if (_wire->endTransmission(false) != 0) return false;
      if (_wire->requestFrom(static_cast<uint8_t>(GY87_QMC5883P_ADDR), static_cast<uint8_t>(6)) != 6) return false;
      uint8_t xLo = _wire->read(), xHi = _wire->read(); // X, Y, Z 小端序
      uint8_t yLo = _wire->read(), yHi = _wire->read();
      uint8_t zLo = _wire->read(), zHi = _wire->read();
      mx = static_cast<float>(static_cast<int16_t>((xHi << 8) | xLo));
      my = static_cast<float>(static_cast<int16_t>((yHi << 8) | yLo));
      mz = static_cast<float>(static_cast<int16_t>((zHi << 8) | zLo));
      return true;
    }

    return false;
  }

  // 带符号轴置换：code = 置换序号(0..5) × 8 + 符号位(bit0=X 取反, bit1=Y, bit2=Z)
  static void applyAxisMap(uint8_t code, const float in[3], float out[3]) {
    static const uint8_t PERMS[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    const uint8_t* p = PERMS[(code >> 3) % 6];
    out[0] = (code & 1) ? -in[p[0]] : in[p[0]];
    out[1] = (code & 2) ? -in[p[1]] : in[p[1]];
    out[2] = (code & 4) ? -in[p[2]] : in[p[2]];
  }

  // 人类可读的轴向映射，如 "+X+Y+Z" / "+Y-X+Z"（依次是 MPU 的 X/Y/Z 取自磁力计哪一轴）
  static void axisMapName(uint8_t code, char* buf, size_t len) {
    static const uint8_t PERMS[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
    const uint8_t* p = PERMS[(code >> 3) % 6];
    const char axes[3] = {'X', 'Y', 'Z'};
    snprintf(buf, len, "%c%c%c%c%c%c",
             (code & 1) ? '-' : '+', axes[p[0]],
             (code & 2) ? '-' : '+', axes[p[1]],
             (code & 4) ? '-' : '+', axes[p[2]]);
  }

  // 读取一帧：硬/软铁校准 + 轴向映射到 MPU6050 坐标系。
  // isNew=false 表示传感器还没出新数据（与上一帧完全相同），融合时应跳过。
  bool readImuFrame(float out[3], bool& isNew) {
    float r[3];
    if (!readRaw(r[0], r[1], r[2])) return false;
    isNew = (r[0] != _lastRaw[0] || r[1] != _lastRaw[1] || r[2] != _lastRaw[2]);
    _lastRaw[0] = r[0]; _lastRaw[1] = r[1]; _lastRaw[2] = r[2];
    float c[3] = {(r[0] - bx) * sx, (r[1] - by) * sy, (r[2] - bz) * sz};
    applyAxisMap(axisMap, c, out);
    return true;
  }

  // -------------------- 非阻塞 10 秒 8 字校准 --------------------
  void startCalibration(unsigned long now, unsigned long durationMs = 10000) {
    _calibrating = true;
    _calStartMs = now;
    _calDurationMs = durationMs;
    _calN = 0;
    _rotAcc[0] = _rotAcc[1] = _rotAcc[2] = 0.0f;
    _haveLastCalRaw = false;
    lastCalibrationOk = false;
    calFailReason = "";
  }

  bool isCalibrating() const { return _calibrating; }

  int progressPercent(unsigned long now) const {
    if (!_calibrating) return calibrated ? 100 : 0;
    unsigned long elapsed = now - _calStartMs;
    if (elapsed >= _calDurationMs) return 100;
    return static_cast<int>((elapsed * 100UL) / _calDurationMs);
  }

  // 每个 IMU 采样周期调用：累计两次磁力计采样之间的旋转（MPU 坐标系，单位 rad）
  void accumulateGyro(float gxRad, float gyRad, float gzRad, float dt) {
    if (!_calibrating) return;
    _rotAcc[0] += gxRad * dt;
    _rotAcc[1] += gyRad * dt;
    _rotAcc[2] += gzRad * dt;
  }

  // 每次读磁力计时调用；返回 true 表示 10 秒到了、校准刚刚结束（成功与否看 lastCalibrationOk）
  bool feedCalibration(unsigned long now) {
    if (!_calibrating) return false;
    float r[3];
    if (readRaw(r[0], r[1], r[2])) {
      bool isNew = !_haveLastCalRaw ||
                   r[0] != _lastCalRaw[0] || r[1] != _lastCalRaw[1] || r[2] != _lastCalRaw[2];
      if (isNew && _calN < GY87_MAG_CAL_MAX) {
        MagCalSample& s = _cal[_calN++];
        for (int i = 0; i < 3; i++) {
          s.m[i] = r[i];
          s.rot[i] = _haveLastCalRaw ? _rotAcc[i] : 0.0f;
          _lastCalRaw[i] = r[i];
          _rotAcc[i] = 0.0f;
        }
        _haveLastCalRaw = true;
      }
    }
    if (now - _calStartMs >= _calDurationMs) {
      finishCalibration();
      return true;
    }
    return false;
  }

  // 计算校准结果（约 0.3~0.5 s）。只有全部检查通过才覆盖旧的校准参数。
  bool finishCalibration() {
    _calibrating = false;
    lastCalibrationOk = false;
    calSampleCount = _calN;
    calFitRatio = calSecondRatio = -1.0f;

    if (_calN < 60) {
      calFailReason = "有效样本太少（磁力计没有数据？）";
      return false;
    }

    // 1) min/max 粗估
    float mn[3] = {1e9f, 1e9f, 1e9f}, mx[3] = {-1e9f, -1e9f, -1e9f};
    for (uint16_t k = 0; k < _calN; k++) {
      for (int i = 0; i < 3; i++) {
        if (_cal[k].m[i] < mn[i]) mn[i] = _cal[k].m[i];
        if (_cal[k].m[i] > mx[i]) mx[i] = _cal[k].m[i];
      }
    }
    float span[3], maxSpan = 0.0f, minSpan = 1e9f;
    for (int i = 0; i < 3; i++) {
      span[i] = mx[i] - mn[i];
      if (span[i] > maxSpan) maxSpan = span[i];
      if (span[i] < minSpan) minSpan = span[i];
    }
    if (maxSpan < 20.0f || minSpan < 0.45f * maxSpan) {
      calFailReason = "转动不充分：请让棒尖朝各个方向都画到（8 字要立体）";
      return false;
    }
    float c0[3] = {(mx[0] + mn[0]) * 0.5f, (mx[1] + mn[1]) * 0.5f, (mx[2] + mn[2]) * 0.5f};
    float s0 = (span[0] + span[1] + span[2]) / 6.0f;

    // 2) 轴对齐椭球最小二乘拟合（比 min/max 抗毛刺），失败退回 min/max
    float center[3], radii[3];
    calUsedEllipsoid = fitEllipsoid(c0, s0, center, radii);
    if (!calUsedEllipsoid) {
      for (int i = 0; i < 3; i++) {
        center[i] = c0[i];
        radii[i] = span[i] * 0.5f;
      }
    }
    float rAvg = (radii[0] + radii[1] + radii[2]) / 3.0f;
    float nb[3] = {center[0], center[1], center[2]};
    float ns[3] = {rAvg / radii[0], rAvg / radii[1], rAvg / radii[2]};

    // 3) 用陀螺数据自动识别磁力计相对 MPU6050 的轴向（GY-87 各批次磁力计芯片朝向不一）
    uint8_t map = 0;
    if (!detectAxisMap(nb, ns, map)) {
      if (calFailReason[0] == '\0') calFailReason = "轴向识别不可靠：请远离金属/音箱，并画得更快更大一些";
      return false;
    }

    bx = nb[0]; by = nb[1]; bz = nb[2];
    sx = ns[0]; sy = ns[1]; sz = ns[2];
    axisMap = map;
    expectedNorm = rAvg;
    calibrated = true;
    legacyCalibration = false;
    lastCalibrationOk = true;
    return true;
  }

  // 使用 <= 15 字符短键名持久化到 ESP32 NVS Flash
  void loadFromPrefs(Preferences& prefs) {
    bool ok = prefs.getBool("mag_ok", false);
    bool hasMap = prefs.isKey("m_map");
    legacyCalibration = ok && !hasMap;
    calibrated = ok && hasMap;
    if (calibrated) {
      bx = prefs.getFloat("mbx", 0.0f);
      by = prefs.getFloat("mby", 0.0f);
      bz = prefs.getFloat("mbz", 0.0f);
      sx = prefs.getFloat("msx", 1.0f);
      sy = prefs.getFloat("msy", 1.0f);
      sz = prefs.getFloat("msz", 1.0f);
      axisMap = prefs.getUChar("m_map", 0);
      expectedNorm = prefs.getFloat("m_norm", 0.0f);
    }
  }

  void saveToPrefs(Preferences& prefs) const {
    prefs.putBool("mag_ok", calibrated);
    prefs.putFloat("mbx", bx);
    prefs.putFloat("mby", by);
    prefs.putFloat("mbz", bz);
    prefs.putFloat("msx", sx);
    prefs.putFloat("msy", sy);
    prefs.putFloat("msz", sz);
    prefs.putUChar("m_map", axisMap);
    prefs.putFloat("m_norm", expectedNorm);
  }

private:
  struct MagCalSample {
    float m[3];    // 原始磁场读数
    float rot[3];  // 与上一个样本之间陀螺积分得到的旋转矢量（MPU 坐标，rad）
  };

  TwoWire* _wire = nullptr;
  bool _calibrating = false;
  unsigned long _calStartMs = 0;
  unsigned long _calDurationMs = 10000;
  MagCalSample _cal[GY87_MAG_CAL_MAX];
  uint16_t _calN = 0;
  float _rotAcc[3] = {0, 0, 0};
  float _lastCalRaw[3] = {0, 0, 0};
  bool _haveLastCalRaw = false;
  float _lastRaw[3] = {0, 0, 0};

  void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    gy87WriteReg(*_wire, addr, reg, val);
  }

  // A·u² + B·v² + C·w² + D·u + E·v + F·w = 1（数据先归一化到 ±1 附近以保证数值稳定）
  bool fitEllipsoid(const float c0[3], float s0, float center[3], float radii[3]) const {
    double M[6][7];
    memset(M, 0, sizeof(M));
    for (uint16_t k = 0; k < _calN; k++) {
      double u = (_cal[k].m[0] - c0[0]) / s0;
      double v = (_cal[k].m[1] - c0[1]) / s0;
      double w = (_cal[k].m[2] - c0[2]) / s0;
      double row[6] = {u * u, v * v, w * w, u, v, w};
      for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) M[i][j] += row[i] * row[j];
        M[i][6] += row[i];
      }
    }
    // 高斯消元（列主元）
    for (int col = 0; col < 6; col++) {
      int piv = col;
      for (int r = col + 1; r < 6; r++) {
        if (fabs(M[r][col]) > fabs(M[piv][col])) piv = r;
      }
      if (fabs(M[piv][col]) < 1e-12) return false;
      if (piv != col) {
        for (int j = 0; j < 7; j++) {
          double t = M[col][j]; M[col][j] = M[piv][j]; M[piv][j] = t;
        }
      }
      for (int r = 0; r < 6; r++) {
        if (r == col) continue;
        double f = M[r][col] / M[col][col];
        if (f == 0.0) continue;
        for (int j = col; j < 7; j++) M[r][j] -= f * M[col][j];
      }
    }
    double p[6];
    for (int i = 0; i < 6; i++) p[i] = M[i][6] / M[i][i];
    if (p[0] <= 0.0 || p[1] <= 0.0 || p[2] <= 0.0) return false;

    double uc[3] = {-p[3] / (2.0 * p[0]), -p[4] / (2.0 * p[1]), -p[5] / (2.0 * p[2])};
    double G = 1.0 + p[0] * uc[0] * uc[0] + p[1] * uc[1] * uc[1] + p[2] * uc[2] * uc[2];
    if (G <= 0.0) return false;

    double r[3];
    double rMin = 1e30, rMax = 0.0;
    for (int i = 0; i < 3; i++) {
      r[i] = sqrt(G / p[i]);
      if (r[i] < rMin) rMin = r[i];
      if (r[i] > rMax) rMax = r[i];
      if (fabs(uc[i]) > 0.5) return false;  // 中心离 min/max 中心太远 → 拟合不可信
    }
    if (rMax / rMin > 1.8) return false;
    for (int i = 0; i < 3; i++) {
      center[i] = c0[i] + static_cast<float>(uc[i]) * s0;
      radii[i] = static_cast<float>(r[i]) * s0;
    }
    return true;
  }

  // 固定的地磁场在传感器坐标里满足 dm/dt = -ω × m。对 48 种带符号轴置换 P 逐一计算
  //   残差 = P·Δm + θ × (P·m̄)    （θ = 两次采样之间的陀螺旋转矢量）
  // 残差最小且明显优于次优者即为正确的轴向。
  bool detectAxisMap(const float b[3], const float s[3], uint8_t& outMap) {
    // 原地换算成校准后的磁场（原始值之后不再需要）
    for (uint16_t k = 0; k < _calN; k++) {
      _cal[k].m[0] = (_cal[k].m[0] - b[0]) * s[0];
      _cal[k].m[1] = (_cal[k].m[1] - b[1]) * s[1];
      _cal[k].m[2] = (_cal[k].m[2] - b[2]) * s[2];
    }

    double denom = 0.0;
    uint16_t used = 0;
    for (uint16_t k = 1; k < _calN; k++) {
      const float* th = _cal[k].rot;
      float th2 = th[0] * th[0] + th[1] * th[1] + th[2] * th[2];
      if (th2 > 0.25f) continue;  // 两次采样间转过 > 28.6°（丢帧），线性化不成立
      for (int i = 0; i < 3; i++) {
        float d = _cal[k].m[i] - _cal[k - 1].m[i];
        denom += d * d;
      }
      used++;
    }
    if (used < 40 || denom <= 0.0) {
      calFailReason = "有效样本太少";
      return false;
    }

    double err[48];
    for (uint8_t c = 0; c < 48; c++) {
      double e = 0.0;
      for (uint16_t k = 1; k < _calN; k++) {
        const float* th = _cal[k].rot;
        float th2 = th[0] * th[0] + th[1] * th[1] + th[2] * th[2];
        if (th2 > 0.25f) continue;
        float dm[3], mm[3], pd[3], pm[3];
        for (int i = 0; i < 3; i++) {
          dm[i] = _cal[k].m[i] - _cal[k - 1].m[i];
          mm[i] = 0.5f * (_cal[k].m[i] + _cal[k - 1].m[i]);
        }
        applyAxisMap(c, dm, pd);
        applyAxisMap(c, mm, pm);
        float rx = pd[0] + (th[1] * pm[2] - th[2] * pm[1]);
        float ry = pd[1] + (th[2] * pm[0] - th[0] * pm[2]);
        float rz = pd[2] + (th[0] * pm[1] - th[1] * pm[0]);
        e += rx * rx + ry * ry + rz * rz;
      }
      err[c] = e;
      yield();
    }

    uint8_t best = 0;
    for (uint8_t c = 1; c < 48; c++) {
      if (err[c] < err[best]) best = c;
    }
    // dm/dt = -ω×m 对 m 是线性的：P 与 -P（三轴全反 = code^7）残差完全相同、无法区分。
    // 这不影响使用——航向修正用的是“相对参考航向”，整体反号只是恒定 180° 偏移。
    // 所以次优者要排除这个孪生解，并统一取行列式为 +1 的那一个（真正的旋转）。
    uint8_t twin = best ^ 7;
    double second = 1e30;
    for (uint8_t c = 0; c < 48; c++) {
      if (c != best && c != twin && err[c] < second) second = err[c];
    }
    calFitRatio = static_cast<float>(err[best] / denom);
    calSecondRatio = static_cast<float>(second / denom);

    if (calFitRatio > 0.45f || err[best] > 0.5 * second) return false;
    outMap = (axisMapDet(best) > 0) ? best : twin;
    return true;
  }

  static int axisMapDet(uint8_t code) {
    static const int8_t PARITY[6] = {1, -1, -1, 1, 1, -1};
    int det = PARITY[(code >> 3) % 6];
    for (int i = 0; i < 3; i++) {
      if (code & (1 << i)) det = -det;
    }
    return det;
  }
};

// ============================================================
//  BMP180 气压温度计非阻塞状态机（测室温 + 相对举高高度）
// ============================================================
class GY87Bmp180 {
public:
  bool present = false;
  bool hasBaseline = false;
  float tempC = 0.0f;
  float pressurePa = 101325.0f;
  float basePressurePa = 101325.0f;
  float relAltM = 0.0f;

  bool begin(TwoWire& wire) {
    _wire = &wire;
    if (!i2cProbe(wire, GY87_BMP180_ADDR)) {
      present = false;
      return false;
    }
    _ac1 = readInt16(0xAA);
    _ac2 = readInt16(0xAC);
    _ac3 = readInt16(0xAE);
    _ac4 = readUInt16(0xB0);
    _ac5 = readUInt16(0xB2);
    _ac6 = readUInt16(0xB4);
    _b1  = readInt16(0xB6);
    _b2  = readInt16(0xB8);
    _mb  = readInt16(0xBA);
    _mc  = readInt16(0xBC);
    _md  = readInt16(0xBE);
    present = (_ac1 != 0 && _ac1 != -1);
    _state = ST_IDLE;
    _lastCycleMs = 0;
    return present;
  }

  void resetBaseline() {
    if (pressurePa > 30000.0f) {
      basePressurePa = pressurePa;
      hasBaseline = true;
      relAltM = 0.0f;
    }
  }

  void update(unsigned long now) {
    if (!present || !_wire) return;

    if (_state == ST_IDLE) {
      if (now - _lastCycleMs >= 250) { // 4Hz 轻量采样，不影响打鼓实时性
        writeReg(0xF4, 0x2E); // 启动温度转换
        _waitStartMs = now;
        _state = ST_WAIT_TEMP;
      }
    } else if (_state == ST_WAIT_TEMP) {
      if (now - _waitStartMs >= 6) {
        _ut = static_cast<int32_t>(readUInt16(0xF6));
        writeReg(0xF4, 0x34); // 启动气压转换 (oss=0，最快 4.5ms)
        _waitStartMs = now;
        _state = ST_WAIT_PRESS;
      }
    } else if (_state == ST_WAIT_PRESS) {
      if (now - _waitStartMs >= 6) {
        uint8_t buf[2] = {0, 0};
        readBytes(0xF6, buf, 2);
        int32_t up = (static_cast<int32_t>(buf[0]) << 8) | buf[1];
        compute(up);
        _lastCycleMs = now;
        _state = ST_IDLE;
      }
    }
  }

private:
  enum State { ST_IDLE = 0, ST_WAIT_TEMP = 1, ST_WAIT_PRESS = 2 };
  TwoWire* _wire = nullptr;
  State _state = ST_IDLE;
  unsigned long _waitStartMs = 0;
  unsigned long _lastCycleMs = 0;
  int32_t _ut = 0;

  int16_t _ac1 = 0, _ac2 = 0, _ac3 = 0, _b1 = 0, _b2 = 0, _mb = 0, _mc = 0, _md = 0;
  uint16_t _ac4 = 0, _ac5 = 0, _ac6 = 0;

  void compute(int32_t up) {
    int32_t x1 = ((_ut - static_cast<int32_t>(_ac6)) * static_cast<int32_t>(_ac5)) >> 15;
    int32_t denom = x1 + _md;
    if (denom == 0) return;
    int32_t x2 = (static_cast<int32_t>(_mc) << 11) / denom;
    int32_t b5 = x1 + x2;
    tempC = ((b5 + 8) >> 4) * 0.1f;

    int32_t b6 = b5 - 4000;
    x1 = (_b2 * ((b6 * b6) >> 12)) >> 11;
    x2 = (_ac2 * b6) >> 11;
    int32_t x3 = x1 + x2;
    int32_t b3 = (((static_cast<int32_t>(_ac1) * 4 + x3)) + 2) >> 2;
    x1 = (_ac3 * b6) >> 13;
    x2 = (_b1 * ((b6 * b6) >> 12)) >> 16;
    x3 = ((x1 + x2) + 2) >> 2;
    uint32_t b4 = (static_cast<uint32_t>(_ac4) * static_cast<uint32_t>(x3 + 32768)) >> 15;
    if (b4 == 0) return;
    uint32_t b7 = static_cast<uint32_t>(up - b3) * 50000UL;
    int32_t p = (b7 < 0x80000000UL) ? static_cast<int32_t>((b7 * 2) / b4)
                                    : static_cast<int32_t>((b7 / b4) * 2);
    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    p = p + ((x1 + x2 + 3791) >> 4);

    if (p > 30000 && p < 120000) {
      float pFloat = static_cast<float>(p);
      if (!hasBaseline) {
        pressurePa = pFloat;
        basePressurePa = pFloat;
        hasBaseline = true;
      } else {
        // 一阶低通滤波平滑气压噪声
        pressurePa = pressurePa * 0.7f + pFloat * 0.3f;
      }
      relAltM = 44330.0f * (1.0f - powf(pressurePa / basePressurePa, 0.1903f));
    }
  }

  void writeReg(uint8_t reg, uint8_t val) {
    gy87WriteReg(*_wire, GY87_BMP180_ADDR, reg, val);
  }

  void readBytes(uint8_t reg, uint8_t* out, uint8_t len) {
    _wire->beginTransmission(GY87_BMP180_ADDR);
    _wire->write(reg);
    _wire->endTransmission(false);
    _wire->requestFrom(static_cast<uint8_t>(GY87_BMP180_ADDR), len);
    for (uint8_t i = 0; i < len && _wire->available(); i++) {
      out[i] = _wire->read();
    }
  }

  uint16_t readUInt16(uint8_t reg) {
    uint8_t buf[2] = {0, 0};
    readBytes(reg, buf, 2);
    return (static_cast<uint16_t>(buf[0]) << 8) | buf[1];
  }

  int16_t readInt16(uint8_t reg) {
    return static_cast<int16_t>(readUInt16(reg));
  }
};

// ============================================================
//  GyroBiasTracker：静止窗口在线估计陀螺零偏
// ============================================================
// 只有“放在桌上”级别的静止（1 秒窗口内每轴峰峰值 < 1.2°/s、加速度几乎不变）才更新零偏，
// 手持时的微颤不会被误当成零偏。开机升温带来的零偏漂移会在每次放下棒子时被自动吸收。
class GyroBiasTracker {
public:
  float bias[3] = {0.0f, 0.0f, 0.0f};
  bool resting = false;
  uint32_t updates = 0;

  static constexpr uint16_t kWindow = 200;     // 1 s @ 200Hz
  static constexpr float kGyroRange = 1.2f;    // °/s 峰峰值
  static constexpr float kAccRange = 0.05f;    // g 峰峰值
  static constexpr float kMoveExit = 4.0f;     // 去零偏后任一轴 > 4°/s 立即视为在动

  void setBias(const float b[3]) {
    for (int i = 0; i < 3; i++) bias[i] = b[i];
    restartWindow();
  }

  // gyroRaw：未去零偏的陀螺 (°/s)；acc：g。返回当前是否静止。
  bool feed(const float gyroRaw[3], const float acc[3]) {
    float an = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (_n == 0) {
      for (int i = 0; i < 3; i++) { _min[i] = _max[i] = gyroRaw[i]; _sum[i] = 0.0f; }
      _anMin = _anMax = an;
    }
    for (int i = 0; i < 3; i++) {
      _sum[i] += gyroRaw[i];
      if (gyroRaw[i] < _min[i]) _min[i] = gyroRaw[i];
      if (gyroRaw[i] > _max[i]) _max[i] = gyroRaw[i];
      if (fabsf(gyroRaw[i] - bias[i]) > kMoveExit) resting = false;
    }
    if (an < _anMin) _anMin = an;
    if (an > _anMax) _anMax = an;
    _n++;

    if (_n >= kWindow) {
      bool still = (_anMax - _anMin) < kAccRange;
      for (int i = 0; i < 3; i++) {
        if (_max[i] - _min[i] > kGyroRange) still = false;
      }
      if (still) {
        float mean[3];
        bool plausible = true;
        for (int i = 0; i < 3; i++) {
          mean[i] = _sum[i] / static_cast<float>(_n);
          if (fabsf(mean[i] - bias[i]) > 6.0f) plausible = false;
        }
        if (plausible) {
          float a = (_stillWindows == 0) ? 0.3f : 0.6f;
          for (int i = 0; i < 3; i++) bias[i] += a * (mean[i] - bias[i]);
          updates++;
        }
        _stillWindows++;
      } else {
        _stillWindows = 0;
      }
      resting = still;
      _n = 0;
    }
    return resting;
  }

private:
  uint16_t _n = 0;
  uint16_t _stillWindows = 0;
  float _sum[3] = {0, 0, 0};
  float _min[3] = {0, 0, 0};
  float _max[3] = {0, 0, 0};
  float _anMin = 0.0f, _anMax = 0.0f;

  void restartWindow() { _n = 0; _stillWindows = 0; }
};

// ============================================================
//  StickAHRS：Mahony 四元数融合（挥棒抗冲击 + 磁力计只修航向）
// ============================================================
// 坐标约定：世界系 Z 轴朝上；四元数 q 把机体（MPU6050）坐标旋转到世界坐标。
class StickAHRS {
public:
  float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;

  // 调参
  float kpAcc = 1.0f;         // 加速度计修正增益 (rad/s / 单位误差)，可信时 ≈1s 时间常数
  float kpMag = 0.4f;         // 磁力计航向修正增益
  float maxMagRate = 0.15f;   // 磁修正最大转速 (rad/s ≈ 8.6°/s)：被磁干扰骗了也不会跳变
  static constexpr float kLeverArmM = 0.35f;  // 估算动态加速度用的力臂（宁大勿小）

  // 诊断（串口打印用）
  float accTrust = 0.0f;
  float magTrust = 0.0f;
  bool magRefValid = false;
  float magErrDeg = 0.0f;

  void initFromAccel(float ax, float ay, float az) {
    float an = sqrtf(ax * ax + ay * ay + az * az);
    if (an < 0.3f) { q0 = 1.0f; q1 = q2 = q3 = 0.0f; return; }
    float roll = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    q0 = cr * cp;
    q1 = sr * cp;
    q2 = cr * sp;
    q3 = -sr * sp;
    normalize();
    _prevAccValid = false;
    _prevGyroValid = false;
    resetMagReference();
  }

  void resetMagReference() {
    magRefValid = false;
    _magRate = 0.0f;
    _learnedNorm = 0.0f;
  }

  // 机体系下的“上”方向（= 静止时加速度计应读到的单位向量）
  void upVector(float& ux, float& uy, float& uz) const {
    ux = 2.0f * (q1 * q3 - q0 * q2);
    uy = 2.0f * (q0 * q1 + q2 * q3);
    uz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  }

  void bodyToWorld(const float v[3], float out[3]) const {
    float r00 = 1.0f - 2.0f * (q2 * q2 + q3 * q3), r01 = 2.0f * (q1 * q2 - q0 * q3), r02 = 2.0f * (q1 * q3 + q0 * q2);
    float r10 = 2.0f * (q1 * q2 + q0 * q3), r11 = 1.0f - 2.0f * (q1 * q1 + q3 * q3), r12 = 2.0f * (q2 * q3 - q0 * q1);
    float r20 = 2.0f * (q1 * q3 - q0 * q2), r21 = 2.0f * (q2 * q3 + q0 * q1), r22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    out[0] = r00 * v[0] + r01 * v[1] + r02 * v[2];
    out[1] = r10 * v[0] + r11 * v[1] + r12 * v[2];
    out[2] = r20 * v[0] + r21 * v[1] + r22 * v[2];
  }

  // gx..gz：去零偏角速度 (rad/s)；ax..az：加速度 (g)；mag：已校准并映射到 MPU 坐标的磁场，
  // 本周期没有新磁力计数据时传 nullptr；gainScale：开机快速收敛时 > 1。
  void update(float gx, float gy, float gz, float ax, float ay, float az, float dt,
              bool resting, const float* mag, float magExpectedNorm, float gainScale) {
    float ux, uy, uz;
    upVector(ux, uy, uz);

    // ---- 1) 加速度计：只在它“像重力”的时候才信 ----
    float an = sqrtf(ax * ax + ay * ay + az * az);
    float gyroDps = sqrtf(gx * gx + gy * gy + gz * gz) * GY87_RAD2DEG;
    float jerk = 0.0f;
    if (_prevAccValid) {
      float dx = ax - _prevAcc[0], dy = ay - _prevAcc[1], dz = az - _prevAcc[2];
      jerk = sqrtf(dx * dx + dy * dy + dz * dz);
    }
    _prevAcc[0] = ax; _prevAcc[1] = ay; _prevAcc[2] = az;
    _prevAccValid = true;

    // 用陀螺估算传感器处的“非重力加速度”：向心 ω²r + 切向 |α|r（r 取棒上传感器到手腕的典型距离）。
    // 只看 |a|≈1g 不够：挥棒换向时切向加速度与重力合成后模长也可能恰好≈1g，会把俯仰一点点拉偏、越敲越偏。
    float alpha = 0.0f;
    if (_prevGyroValid && dt > 1e-4f) {
      float dx = gx - _prevGyro[0], dy = gy - _prevGyro[1], dz = gz - _prevGyro[2];
      alpha = sqrtf(dx * dx + dy * dy + dz * dz) / dt;
    }
    _prevGyro[0] = gx; _prevGyro[1] = gy; _prevGyro[2] = gz;
    _prevGyroValid = true;
    float wn2 = gx * gx + gy * gy + gz * gz;
    float dynG = (wn2 + alpha) * kLeverArmM / 9.81f;

    float normErr = fabsf(an - 1.0f);
    float wA = (normErr <= 0.03f) ? 1.0f : ((normErr >= 0.12f) ? 0.0f : 1.0f - (normErr - 0.03f) / 0.09f);
    float wD = (dynG <= 0.02f) ? 1.0f : ((dynG >= 0.08f) ? 0.0f : 1.0f - (dynG - 0.02f) / 0.06f);
    float wJ = (jerk <= 0.04f) ? 1.0f : ((jerk >= 0.15f) ? 0.0f : 1.0f - (jerk - 0.04f) / 0.11f);
    float wG = (gyroDps <= 50.0f) ? 1.0f : ((gyroDps >= 300.0f) ? 0.0f : 1.0f - (gyroDps - 50.0f) / 250.0f);
    accTrust = wA * wD * wJ;

    if (an > 0.3f && accTrust > 0.0f) {
      float inv = 1.0f / an;
      float axn = ax * inv, ayn = ay * inv, azn = az * inv;
      float ex = ayn * uz - azn * uy;
      float ey = azn * ux - axn * uz;
      float ez = axn * uy - ayn * ux;
      float k = kpAcc * accTrust * gainScale * (resting ? 3.0f : 1.0f);
      gx += k * ex;
      gy += k * ey;
      gz += k * ez;
    }

    // ---- 2) 磁力计：只绕世界竖直轴修正航向 ----
    if (mag) {
      updateMagRate(mag, magExpectedNorm, wG);
    } else if (++_magStale > 40) {  // 200ms 没有新数据就停止修正
      _magRate = 0.0f;
      magTrust = 0.0f;
    }
    if (_magRate != 0.0f) {
      // 世界系绕 Z 的转速 Ω 对应机体系角速度 Ω·up
      gx += _magRate * ux;
      gy += _magRate * uy;
      gz += _magRate * uz;
    }

    // ---- 3) 精确四元数积分（±2000°/s 大角速度下也不失真）----
    integrate(gx, gy, gz, dt);
  }

private:
  float _prevAcc[3] = {0, 0, 1};
  bool _prevAccValid = false;
  float _prevGyro[3] = {0, 0, 0};
  bool _prevGyroValid = false;
  float _magRate = 0.0f;
  uint16_t _magStale = 0;
  float _magRefHeading = 0.0f;
  float _magRefDip = 0.0f;
  float _learnedNorm = 0.0f;

  void updateMagRate(const float m[3], float expectedNorm, float calmWeight) {
    _magStale = 0;
    float mn = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    if (mn < 1e-3f) { _magRate = 0.0f; magTrust = 0.0f; return; }

    float w[3];
    bodyToWorld(m, w);
    float h = sqrtf(w[0] * w[0] + w[1] * w[1]);
    float dip = atan2f(w[2], h);
    float heading = atan2f(w[1], w[0]);

    float refNorm = (expectedNorm > 0.0f) ? expectedNorm : _learnedNorm;
    bool normOk = (refNorm <= 0.0f) || (fabsf(mn / refNorm - 1.0f) < 0.20f);
    bool horizOk = h > 0.25f * mn;

    if (!magRefValid) {
      // 在“安静、磁场正常”的时刻锚定参考航向：开启 9 轴时不会把偏航拽到磁北造成跳变
      if (normOk && horizOk && calmWeight > 0.8f) {
        _magRefHeading = heading;
        _magRefDip = dip;
        if (refNorm <= 0.0f) _learnedNorm = mn;
        magRefValid = true;
      }
      _magRate = 0.0f;
      magTrust = 0.0f;
      return;
    }

    bool dipOk = fabsf(dip - _magRefDip) < (12.0f * GY87_DEG2RAD);
    if (!(normOk && horizOk && dipOk) || calmWeight <= 0.0f) {
      _magRate = 0.0f;  // 磁干扰（音箱、电脑、钢桌）→ 暂停修正，纯陀螺保持
      magTrust = 0.0f;
      return;
    }

    float err = gy87WrapPi(heading - _magRefHeading);
    magErrDeg = err * GY87_RAD2DEG;
    _magRate = gy87Clamp(-kpMag * err * calmWeight, -maxMagRate, maxMagRate);
    magTrust = calmWeight;
    _magRefDip += 0.002f * (dip - _magRefDip);  // 慢慢跟随环境变化
  }

  void integrate(float gx, float gy, float gz, float dt) {
    float wn = sqrtf(gx * gx + gy * gy + gz * gz);
    float d0, d1, d2, d3;
    if (wn * dt > 1e-6f) {
      float half = 0.5f * wn * dt;
      float s = sinf(half) / wn;
      d0 = cosf(half);
      d1 = gx * s;
      d2 = gy * s;
      d3 = gz * s;
    } else {
      d0 = 1.0f;
      d1 = 0.5f * gx * dt;
      d2 = 0.5f * gy * dt;
      d3 = 0.5f * gz * dt;
    }
    float n0 = q0 * d0 - q1 * d1 - q2 * d2 - q3 * d3;
    float n1 = q0 * d1 + q1 * d0 + q2 * d3 - q3 * d2;
    float n2 = q0 * d2 - q1 * d3 + q2 * d0 + q3 * d1;
    float n3 = q0 * d3 + q1 * d2 - q2 * d1 + q3 * d0;
    q0 = n0; q1 = n1; q2 = n2; q3 = n3;
    normalize();
  }

  void normalize() {
    float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (n > 1e-6f) {
      float inv = 1.0f / n;
      q0 *= inv; q1 *= inv; q2 *= inv; q3 *= inv;
    } else {
      q0 = 1.0f; q1 = q2 = q3 = 0.0f;
    }
  }
};

// ============================================================
//  StrokeDetector：击打状态机
// ============================================================
// 输入是“棒尖向下的角速度”（世界系仰角变化率取负，与拧腕/横滚无关）。
//   ARMED  → 超过门槛开始跟踪一次下挥
//   RISING → 追踪峰值
//   DECEL  → 已过峰，等待“急停”证据：
//              a) Jerk 冲击 ≥ hit_jerk，或峰值 ≥ 1.55×门槛 → 降到峰值 70% 立即出声（低延迟）
//              b) 没有冲击证据，但在过峰 60ms 内降到 55%（真急停）→ 出声（轻敲不再漏）
//              c) 过峰 110ms 仍未急停 → 判定为慢速挪棒，不出声
//   REARM  → 下挥角速度回落到门槛 40% 以下（棒子回弹/抬起）才允许下一击（防一挥双响）
enum StrokeReason : uint8_t {
  STROKE_NONE         = 0,
  STROKE_HIT_JERK     = 1,
  STROKE_HIT_STRONG   = 2,
  STROKE_HIT_DECEL    = 3,
  STROKE_REJ_SLOW     = 10,
  STROKE_REJ_LONG     = 11,
  STROKE_REJ_COOLDOWN = 12
};

inline const char* strokeReasonName(uint8_t r) {
  switch (r) {
    case STROKE_HIT_JERK:     return "jerk";
    case STROKE_HIT_STRONG:   return "strong";
    case STROKE_HIT_DECEL:    return "decel";
    case STROKE_REJ_SLOW:     return "no-stop(slow move)";
    case STROKE_REJ_LONG:     return "too-long";
    case STROKE_REJ_COOLDOWN: return "cooldown";
    default:                  return "-";
  }
}

struct StrokeEvent {
  bool fired = false;
  bool rejected = false;
  uint8_t reason = STROKE_NONE;
  float peakDps = 0.0f;
  float peakJerk = 0.0f;
  float startPitch = 0.0f;
  float startYaw = 0.0f;
  unsigned long durationMs = 0;
};

class StrokeDetector {
public:
  float thresholdDps = 220.0f;
  float jerkThresh = 0.90f;
  uint16_t cooldownMs = 110;

  static constexpr float kDecelEnter = 0.85f;
  static constexpr float kFireFrac = 0.70f;
  static constexpr float kStopFrac = 0.55f;
  static constexpr unsigned long kStopWindowMs = 60;
  static constexpr unsigned long kRejectMs = 110;
  static constexpr unsigned long kMaxStrokeMs = 320;
  static constexpr float kStrongFactor = 1.55f;
  static constexpr float kRearmFrac = 0.40f;

  void reset() { _state = ST_ARMED; }
  bool tracking() const { return _state == ST_RISING || _state == ST_DECEL; }

  // 返回 true 表示这一帧应当出声；ev.rejected=true 表示刚放弃了一次候选（用于串口诊断）
  bool update(unsigned long now, float swingDps, float jerk, float pitch, float relYaw, StrokeEvent& ev) {
    ev = StrokeEvent();
    if (_state == ST_REARM) {
      if (swingDps < thresholdDps * kRearmFrac) _state = ST_ARMED;
      return false;
    }
    if (_state == ST_ARMED) {
      if (swingDps > thresholdDps) {
        _state = ST_RISING;
        _peak = swingDps;
        _tStart = _tPeak = now;
        _maxJerk = jerk;
        _startPitch = pitch;
        _startYaw = relYaw;
      }
      return false;
    }

    if (jerk > _maxJerk) _maxJerk = jerk;
    if (swingDps >= _peak) {
      _peak = swingDps;
      _tPeak = now;
      _state = ST_RISING;
    } else if (_state == ST_RISING && swingDps < _peak * kDecelEnter) {
      _state = ST_DECEL;
    }

    if (_state == ST_DECEL) {
      unsigned long sincePeak = now - _tPeak;
      bool jerkOk = (jerkThresh <= 0.01f) || (_maxJerk >= jerkThresh);
      bool strongOk = _peak >= thresholdDps * kStrongFactor;
      uint8_t reason = STROKE_NONE;
      if (swingDps <= _peak * kFireFrac && (jerkOk || strongOk)) {
        reason = jerkOk ? STROKE_HIT_JERK : STROKE_HIT_STRONG;
      } else if (swingDps <= _peak * kStopFrac && sincePeak <= kStopWindowMs) {
        reason = STROKE_HIT_DECEL;
      }
      if (reason != STROKE_NONE) return finish(now, reason, ev);
      if (sincePeak > kRejectMs || swingDps < _peak * 0.30f) return reject(now, STROKE_REJ_SLOW, ev);
    }
    if (now - _tStart > kMaxStrokeMs) return reject(now, STROKE_REJ_LONG, ev);
    return false;
  }

private:
  enum State { ST_ARMED = 0, ST_RISING = 1, ST_DECEL = 2, ST_REARM = 3 };
  State _state = ST_ARMED;
  float _peak = 0.0f;
  float _maxJerk = 0.0f;
  float _startPitch = 0.0f;
  float _startYaw = 0.0f;
  unsigned long _tStart = 0;
  unsigned long _tPeak = 0;
  unsigned long _lastHitMs = 0;
  bool _hasHit = false;

  void fill(unsigned long now, StrokeEvent& ev) const {
    ev.peakDps = _peak;
    ev.peakJerk = _maxJerk;
    ev.startPitch = _startPitch;
    ev.startYaw = _startYaw;
    ev.durationMs = now - _tStart;
  }

  bool finish(unsigned long now, uint8_t reason, StrokeEvent& ev) {
    fill(now, ev);
    _state = ST_REARM;
    if (_hasHit && (now - _lastHitMs < cooldownMs)) {
      ev.rejected = true;
      ev.reason = STROKE_REJ_COOLDOWN;
      return false;
    }
    _lastHitMs = now;
    _hasHit = true;
    ev.fired = true;
    ev.reason = reason;
    return true;
  }

  bool reject(unsigned long now, uint8_t reason, StrokeEvent& ev) {
    fill(now, ev);
    _state = ST_REARM;
    ev.rejected = true;
    ev.reason = reason;
    return false;
  }
};

#endif // GY87_10DOF_H
