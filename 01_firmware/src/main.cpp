/**********************************************************************
 * XIAO ESP32S3 Sense 无人机固件 —— PCB 版 (PlatformIO)
 * 放到工程的 src/main.cpp
 *
 * ★ 电机引脚按 Drone_small_FINAL PCB 接线：D0=左前 D1=右前 D2=左后 D3=右后
 * ★ 手工接线的原型请用工程根目录的 prototype_main.cpp（D0/D3 相反，已验证可用）
 *   切回原型：把 prototype_main.cpp 覆盖到 src/main.cpp 再编译。
 *
 * 功能：
 *   1. 摄像头实时视频流（手机/电脑浏览器直接看）
 *   2. 网页滑块控制四个电机：
 *        D0 = 右后, D1 = 右前, D2 = 左前, D3 = 左后
 *   3. MPU6050 (D4=SDA, D5=SCL) 加速度 + 陀螺仪数据实时显示
 *      ★ 上电自动校准陀螺仪零偏（保持静止约 1 秒）
 *      ★ 网页"校准"按钮可随时重新校准
 *   4. 网页 3D 线框无人机实时跟随姿态（俯仰/横滚/偏航，互补滤波）
 *   5. 失联保护：网页断开 1.5 秒后电机自动全停
 *
 * ★ 使用方法（默认热点模式）：
 *   1. 烧录后打开串口监视器 (115200)
 *   2. 手机连接 WiFi 热点 "XIAO-Drone"，密码 12345678
 *   3. 浏览器打开 http://192.168.4.1
 *
 * ★ 安全提醒：先拆桨！建议先 USB 供电调试。
 **********************************************************************/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// ================== WiFi 模式二选一 ==================
#define USE_AP 1   // 1 = 直接开热点(更快); 0 = 先连 STA_SSID，连不上再开热点
const char* STA_SSID = "EIM Technology";
const char* STA_PASS = "eim@2016";
const char* AP_SSID  = "XIAO-Drone";
const char* AP_PASS  = "12345678";

// ================== 引脚定义 ==================
const int MPU_ADDR     = 0x68;
// ★ PCB 版引脚映射（与 Drone_small_FINAL PCB 一致）
//   D0=左前 D1=右前 D2=左后 D3=右后
//   手工接线原型请改用 prototype_main.cpp（D0/D3 与此相反）
// ★ 实测修正：板子在机架里是转了 180° 装的，四个电机全是对角线互换
//   实测 D0→右后, D1→左后, D2→右前, D3→左前
const int MOTOR_RR_PIN = D0;   // 右后 ← D0 (实测)
const int MOTOR_LR_PIN = D1;   // 左后 ← D1 (实测)
const int MOTOR_RF_PIN = D2;   // 右前 ← D2 (实测)
const int MOTOR_LF_PIN = D3;   // 左前 ← D3 (实测)
// I2C: D4=SDA, D5=SCL (MPU6050 陀螺仪)

// 摄像头 XCLK 占用 LEDC 通道0/定时器0，电机用通道 2~5
const int CH_RR = 2;
const int CH_RF = 3;
const int CH_LF = 4;
const int CH_LR = 5;
const int PWM_FREQ = 5000;
const int PWM_RES  = 8;   // 0-255

// XIAO ESP32S3 Sense 摄像头引脚（官方定义，别改）
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   10
#define SIOD_GPIO_NUM   40
#define SIOC_GPIO_NUM   39
#define Y9_GPIO_NUM     48
#define Y8_GPIO_NUM     11
#define Y7_GPIO_NUM     12
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     16
#define Y4_GPIO_NUM     18
#define Y3_GPIO_NUM     17
#define Y2_GPIO_NUM     15
#define VSYNC_GPIO_NUM  38
#define HREF_GPIO_NUM   47
#define PCLK_GPIO_NUM   13

// ================== 全局状态 ==================
WebServer server(80);               // 控制页面 + 指令
httpd_handle_t stream_httpd = NULL; // 端口81 视频流（独立任务）

volatile int spdRR = 0, spdRF = 0, spdLF = 0, spdLR = 0;
volatile unsigned long lastCmdMs = 0;
int16_t g_ax = 0, g_ay = 0, g_az = 0;   // 加速度原始值
float   g_gx = 0, g_gy = 0, g_gz = 0;   // 陀螺仪 °/s（已减零偏）
float   gyroOffX = 0, gyroOffY = 0, gyroOffZ = 0; // 校准得到的零偏
float   g_pitch = 0, g_roll = 0, g_yaw = 0;       // 姿态角 °（互补滤波）
bool    attInit = false;                          // 首帧用加速度计给姿态角赋初值，避免开机 roll/pitch 慢慢爬
// 诊断用：RTC 内存里的启动计数（复位不清零，真正断电才清零）
RTC_DATA_ATTR uint32_t bootCount = 0;
bool mpuOK = false;
bool gyroCalibrated = false;
unsigned long lastImuMs = 0;

const float GYRO_LSB = 131.0f;  // ±250°/s 量程下每 °/s 对应的 LSB

// ================== 板载状态 LED ==================
// XIAO ESP32S3 的用户 LED 在 GPIO21，且是"低电平点亮"（LOW=亮，HIGH=灭）
#ifndef LED_BUILTIN
#define LED_BUILTIN 21
#endif
const int LED_PIN = LED_BUILTIN;
inline void ledOn()  { digitalWrite(LED_PIN, LOW);  }   // 低电平点亮
inline void ledOff() { digitalWrite(LED_PIN, HIGH); }
unsigned long lastBlinkMs = 0;
bool ledState = false;

// ================== 自动稳定 (self-leveling) ==================
bool  autoMode = false;
int   autoBase = 0;                  // 基础油门 0-255，网页设定
float Kp = 1.8f, Ki = 0.0f, Kd = 0.35f;
float iPitch = 0, iRoll = 0;         // 积分项
float outLF = 0, outRF = 0, outRR = 0, outLR = 0;  // 实际输出，回传给网页显示
float targetPitch = 0, targetRoll = 0;  // 摇杆设定的目标角度（前后/左右）
// 微调偏移（trim）：修正传感器安装倾斜/推力不均导致的"起飞就往一边偏"
// 往左偏 → 加正的 roll trim（往右修）。保存在 NVS，断电不丢。
float trimPitch = 0, trimRoll = 0;
Preferences prefs;

// 如果修正方向反了，把对应的 SIGN 改成 -1 即可
const int   PITCH_SIGN     = +1;
const int   ROLL_SIGN      = +1;
const int   AUTO_MAX_CORR  = 60;     // PID 最多允许增减的 PWM 量
const int   AUTO_MAX_BASE  = 200;    // 自动模式下基础油门上限
const float AUTO_I_LIMIT   = 80.0f;  // 积分饱和限制
const float STICK_MAX_DEG  = 20.0f;  // 摇杆最大倾角（±度）
const float TRIM_MAX_DEG   = 10.0f;  // 微调偏移上限（±度）

// ================== 单电机测试（一次只转一个，用来确认哪个桨对应哪个引脚） ==================
int  testMotorIdx = -1;              // -1=关闭, 0=左前 1=右前 2=左后 3=右后
int  testSpd      = 60;
unsigned long testUntilMs = 0;
const unsigned long TEST_MAX_MS = 4000;   // 安全：4 秒后自动停

// 最大油门限幅：台式电源/电池带不动满油门时用来护住电压轨（存 NVS）
int maxThrottle = 255;

// ================== 卡尔曼滤波 ==================
// 姿态：2 状态 [角度, 陀螺零漂]。比互补滤波多估一个零漂，长期不跑偏。
struct Kalman1D {
  float angle = 0, bias = 0;
  float P00 = 0, P01 = 0, P10 = 0, P11 = 0;
  bool  init = false;
  float Qa = 0.001f, Qb = 0.003f, R = 0.03f;
  float step(float meas, float rate, float dt) {
    if (!init) { angle = meas; init = true; }
    rate -= bias;                       // 预测
    angle += dt * rate;
    P00 += dt * (dt * P11 - P01 - P10 + Qa);
    P01 -= dt * P11;  P10 -= dt * P11;  P11 += Qb * dt;
    float S = P00 + R;                  // 更新
    float K0 = P00 / S, K1 = P10 / S;
    float y = meas - angle;
    angle += K0 * y;  bias += K1 * y;
    float p00 = P00, p01 = P01;
    P00 -= K0 * p00;  P01 -= K0 * p01;
    P10 -= K1 * p00;  P11 -= K1 * p01;
    return angle;
  }
  void reset() { angle = bias = 0; P00 = P01 = P10 = P11 = 0; init = false; }
};
Kalman1D kfRoll, kfPitch;

// 高度：2 状态 [高度 m, 垂直速度 m/s]，用垂直加速度驱动，用气压计修正
struct KalmanAlt {
  float alt = 0, vz = 0;
  float P00 = 1, P01 = 0, P10 = 0, P11 = 1;
  float Qa = 0.03f, Qv = 0.30f, R = 0.60f;
  void predict(float acc, float dt) {
    alt += vz * dt + 0.5f * acc * dt * dt;
    vz  += acc * dt;
    P00 += dt * (P10 + P01) + dt * dt * P11 + Qa * dt;
    P01 += dt * P11;  P10 += dt * P11;  P11 += Qv * dt;
  }
  void correct(float meas) {
    float S = P00 + R, K0 = P00 / S, K1 = P10 / S, y = meas - alt;
    alt += K0 * y;  vz += K1 * y;
    float p00 = P00, p01 = P01;
    P00 -= K0 * p00;  P01 -= K0 * p01;
    P10 -= K1 * p00;  P11 -= K1 * p01;
  }
  void zero() { alt = 0; vz = 0; P00 = P11 = 1; P01 = P10 = 0; }
};
KalmanAlt kfAlt;
float g_alt = 0, g_vz = 0;          // 融合后的高度 / 垂直速度
float altZeroRef = 0;               // 起飞点气压高度，用来把高度归零

// ================== BMP280 气压计（可选，插上就自动用） ==================
int   bmpAddr = 0;                  // 0 = 没找到
uint16_t dT1; int16_t dT2, dT3;
uint16_t dP1; int16_t dP2,dP3,dP4,dP5,dP6,dP7,dP8,dP9;
int32_t  t_fine = 0;

uint8_t  bmpR8 (uint8_t r){ Wire.beginTransmission(bmpAddr); Wire.write(r);
                            Wire.endTransmission(false); Wire.requestFrom(bmpAddr,1);
                            return Wire.read(); }
uint16_t bmpR16(uint8_t r){ Wire.beginTransmission(bmpAddr); Wire.write(r);
                            Wire.endTransmission(false); Wire.requestFrom(bmpAddr,2);
                            uint16_t lo=Wire.read(), hi=Wire.read(); return (hi<<8)|lo; }

bool bmpInit() {
  for (int a = 0x76; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() != 0) continue;
    bmpAddr = a;
    uint8_t id = bmpR8(0xD0);
    if (id != 0x58 && id != 0x60) { bmpAddr = 0; continue; }   // BMP280 / BME280
    dT1=bmpR16(0x88); dT2=bmpR16(0x8A); dT3=bmpR16(0x8C);
    dP1=bmpR16(0x8E); dP2=bmpR16(0x90); dP3=bmpR16(0x92);
    dP4=bmpR16(0x94); dP5=bmpR16(0x96); dP6=bmpR16(0x98);
    dP7=bmpR16(0x9A); dP8=bmpR16(0x9C); dP9=bmpR16(0x9E);
    Wire.beginTransmission(bmpAddr); Wire.write(0xF5); Wire.write(0x10); Wire.endTransmission();
    Wire.beginTransmission(bmpAddr); Wire.write(0xF4); Wire.write(0x57); Wire.endTransmission();
    Serial.printf(">> BMP280 found @0x%02X (id 0x%02X)\n", bmpAddr, id);
    return true;
  }
  Serial.println(">> No barometer found - altitude will DRIFT (accel only)");
  return false;
}

// 返回气压高度（米），失败返回 NAN
float bmpAltitude() {
  if (!bmpAddr) return NAN;
  Wire.beginTransmission(bmpAddr); Wire.write(0xF7);
  if (Wire.endTransmission(false) != 0) return NAN;
  if (Wire.requestFrom(bmpAddr, 6) != 6) return NAN;
  int32_t praw = ((int32_t)Wire.read()<<12)|((int32_t)Wire.read()<<4)|(Wire.read()>>4);
  int32_t traw = ((int32_t)Wire.read()<<12)|((int32_t)Wire.read()<<4)|(Wire.read()>>4);
  int32_t v1 = ((((traw>>3)-((int32_t)dT1<<1)))*((int32_t)dT2))>>11;
  int32_t v2 = (((((traw>>4)-(int32_t)dT1)*((traw>>4)-(int32_t)dT1))>>12)*((int32_t)dT3))>>14;
  t_fine = v1+v2;
  int64_t p1 = ((int64_t)t_fine)-128000;
  int64_t p2 = p1*p1*(int64_t)dP6 + ((p1*(int64_t)dP5)<<17) + (((int64_t)dP4)<<35);
  p1 = ((p1*p1*(int64_t)dP3)>>8) + ((p1*(int64_t)dP2)<<12) + (((int64_t)1)<<47);
  p1 = (((((int64_t)1)<<47)+p1))*((int64_t)dP1)>>33;
  if (p1 == 0) return NAN;
  int64_t pp = 1048576 - praw;
  pp = (((pp<<31)-p2)*3125)/p1;
  p1 = (((int64_t)dP9)*(pp>>13)*(pp>>13))>>25;
  p2 = (((int64_t)dP8)*pp)>>19;
  pp = ((pp+p1+p2)>>8)+(((int64_t)dP7)<<4);
  float hPa = (float)pp/25600.0f;
  return 44330.0f*(1.0f-powf(hPa/1013.25f, 0.1903f));
}

// ================== 悬停（定高） ==================
bool  hoverMode = false;
float targetAlt = 0;                 // 目标高度 m
float KpA = 90.0f, KiA = 25.0f, KdA = 45.0f;
float iAlt = 0;
int   hoverBase = 70;                // 悬停基础油门（起点，会被积分项修正）

// PWM helpers compatible with ESP32 Arduino core 2.x / 3.x
void motorAttach(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_FREQ, PWM_RES, ch);
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
#endif
}
void motorWrite(int pin, int ch, int val) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, val);
#else
  ledcWrite(ch, val);
#endif
}
// At speed 0 the pin is detached from LEDC and driven hard LOW —
// some core versions keep glitching at duty 0, which makes motors creep.
void applyMotors() {
  const int pins[4] = {MOTOR_RR_PIN, MOTOR_RF_PIN, MOTOR_LF_PIN, MOTOR_LR_PIN};
  const int chs[4]  = {CH_RR, CH_RF, CH_LF, CH_LR};
  int lim = constrain(maxThrottle, 0, 255);
  const int spds[4] = {min((int)spdRR, lim), min((int)spdRF, lim),
                       min((int)spdLF, lim), min((int)spdLR, lim)};
  static bool on[4] = {false, false, false, false};
  for (int i = 0; i < 4; i++) {
    if (spds[i] > 0) {
      if (!on[i]) { motorAttach(pins[i], chs[i]); on[i] = true; }
      motorWrite(pins[i], chs[i], spds[i]);
    } else if (on[i]) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcDetach(pins[i]);
#else
      ledcDetachPin(pins[i]);
#endif
      pinMode(pins[i], OUTPUT);
      digitalWrite(pins[i], LOW);
      on[i] = false;
    }
  }
}

// ================== MPU6050 ==================
// 一次读出加速度(6字节) + 温度(2字节) + 陀螺仪(6字节)
bool readMpuRaw(int16_t &ax, int16_t &ay, int16_t &az,
                int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();            // 跳过温度
  gx = Wire.read() << 8 | Wire.read();
  gy = Wire.read() << 8 | Wire.read();
  gz = Wire.read() << 8 | Wire.read();
  return true;
}

// 上电陀螺仪校准：静止状态下采集 500 次求平均作为零偏
void calibrateGyro() {
  if (!mpuOK) return;
  Serial.println(">> Calibrating gyro, keep the drone still...");
  const int N = 500;
  long sx = 0, sy = 0, sz = 0;
  int good = 0;
  int16_t ax, ay, az, gx, gy, gz;
  for (int i = 0; i < N; i++) {
    if (readMpuRaw(ax, ay, az, gx, gy, gz)) {
      sx += gx; sy += gy; sz += gz;
      good++;
    }
    delay(2);
  }
  if (good > N / 2) {
    gyroOffX = (float)sx / good;
    gyroOffY = (float)sy / good;
    gyroOffZ = (float)sz / good;
    gyroCalibrated = true;
    Serial.printf(">> Calibration done (%d samples), offsets: X=%.1f Y=%.1f Z=%.1f LSB\n",
                  good, gyroOffX, gyroOffY, gyroOffZ);
  } else {
    Serial.println(">> Calibration failed: I2C read errors, check D4/D5 wiring");
  }
}

// ================== 视频流（MJPEG，端口81） ==================
#define PART_BOUNDARY "123456789000000000000987654321"
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  char part_buf[64];
  esp_err_t res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) { Serial.println(">> Camera frame capture failed"); res = ESP_FAIL; }
    else {
      size_t hlen = snprintf(part_buf, 64, _STREAM_PART, fb->len);
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, part_buf, hlen);
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
      esp_camera_fb_return(fb);
    }
    if (res != ESP_OK) break;  // 浏览器关闭时退出
  }
  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port   = 32769;
  httpd_uri_t uri = {};
  uri.uri = "/stream";
  uri.method = HTTP_GET;
  uri.handler = stream_handler;
  uri.user_ctx = NULL;
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &uri);
    Serial.println(">> Video stream server started (port 81)");
  }
}

// ================== 控制网页 ==================
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>XIAO Drone Test Bench</title>
<style>
 *{box-sizing:border-box}
 body{font-family:system-ui,-apple-system,sans-serif;background:#0d1216;color:#e6edf3;
      margin:0;padding:8px;font-size:14px}
 .app{max-width:1060px;margin:0 auto}
 /* 顶部条：模式 + 主要按钮 */
 .bar{display:flex;align-items:center;gap:6px;flex-wrap:wrap;margin-bottom:8px}
 .bar h1{font-size:16px;margin:0;margin-right:auto;color:#4fc3f7}
 .badge{padding:5px 10px;border-radius:12px;font-size:12px;background:#2e7d32;color:#fff}
 .badge.off{background:#546e7a}
 button{background:#37474f;color:#fff;border:none;border-radius:8px;
        padding:9px 12px;font-size:14px;cursor:pointer}
 button:active{filter:brightness(1.35)}
 button:disabled{background:#455a64;opacity:.5}
 #btnAuto{background:#455a64;font-weight:bold}
 #btnAuto.on{background:#2e7d32}
 #btnStop{background:#d32f2f;font-weight:bold}
 #btnCal{background:#1976d2}
 /* 卡片网格 —— 一页式布局 */
 .grid{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;align-items:start}
 @media(max-width:980px){.grid{grid-template-columns:1fr 1fr}}
 @media(max-width:640px){.grid{grid-template-columns:1fr}}
 .card{background:#131c22;border:1px solid #22303a;border-radius:10px;padding:8px}
 .card h2{font-size:11px;color:#4fc3f7;margin:0 0 6px;letter-spacing:.6px;
          text-transform:uppercase;text-align:left}
 /* 摄像头：原始方向，不旋转 */
 #camwrap{overflow:hidden;border-radius:8px;background:#000;display:flex;
          align-items:center;justify-content:center;min-height:120px}
 #cam{width:100%;max-width:100%;height:auto;display:block}
 canvas{width:100%;max-width:280px;margin:0 auto;border-radius:8px;background:#000;display:block}
 /* 摇杆（前后左右） */
 #stickPad{width:180px;height:180px;margin:6px auto;border-radius:50%;
           background:radial-gradient(circle,#1c2b33,#0b1216);border:2px solid #2f4351;
           position:relative;touch-action:none}
 #stickPad .cross{position:absolute;background:#2a3a42}
 #stickPad .cx{left:50%;top:8%;width:2px;height:84%;transform:translateX(-1px)}
 #stickPad .cy{top:50%;left:8%;height:2px;width:84%;transform:translateY(-1px)}
 #stickKnob{position:absolute;width:52px;height:52px;border-radius:50%;
            background:radial-gradient(circle at 35% 35%,#66bb6a,#2e7d32);
            border:2px solid #a5d6a7;left:50%;top:50%;
            transform:translate(-50%,-50%);box-shadow:0 2px 8px #000}
 #stickPad.dis{opacity:.3}
 .stickLbl{color:#78909c;font-size:11px;position:absolute}
 .lblF{top:4px;left:50%;transform:translateX(-50%)}
 .lblB{bottom:4px;left:50%;transform:translateX(-50%)}
 .lblL{left:6px;top:50%;transform:translateY(-50%)}
 .lblR{right:6px;top:50%;transform:translateY(-50%)}
 /* 微调 trim */
 .trow{display:flex;align-items:center;gap:6px;margin:6px 0}
 .trow .tlbl{flex:1;text-align:left;font-size:13px;color:#b0bec5}
 .trow button{padding:7px 12px;font-size:14px;background:#2f4351}
 .tval{width:56px;text-align:center;color:#ffca28;font-family:monospace;font-weight:bold}
 .trow2{display:flex;gap:6px;margin-top:8px}
 .trow2 button{flex:1;font-size:12px;padding:8px 4px}
 #btnLevel{background:#00695c}
 /* 实时功率条 */
 .pw{display:flex;align-items:center;gap:6px;margin:5px 0;font-size:12px}
 .pw .tag{width:74px;text-align:left;font-family:monospace}
 .pw .tag small{color:#78909c}
 .pw .bar{flex:1;height:12px;background:#22303a;border-radius:6px;overflow:hidden}
 .pw .fill{height:100%;width:0;background:linear-gradient(90deg,#2e7d32,#66bb6a);
           border-radius:6px;transition:width .12s linear}
 .pw .fill.hi{background:linear-gradient(90deg,#ef6c00,#ffa726)}
 .pw .num{width:68px;text-align:right;color:#4fc3f7;font-family:monospace}
 /* 通用 */
 .row{text-align:left;margin:6px 0;font-size:13px}
 input[type=range]{width:100%;margin-top:2px}
 input[type=range]:disabled{opacity:.3}
 .row.locked{opacity:.4}
 .val{color:#4fc3f7;font-weight:bold}
 /* 单电机测试：按无人机俯视方位排成 X */
 /* 高度表 */
 .altbox{display:flex;gap:10px;align-items:center;margin:4px 0}
 .altnum{font-size:30px;font-weight:bold;color:#4fc3f7;font-family:monospace;line-height:1}
 .altnum small{font-size:13px;color:#78909c;font-weight:normal}
 .altbar{width:26px;height:96px;background:#22303a;border-radius:5px;position:relative;overflow:hidden}
 .altfill{position:absolute;left:0;right:0;bottom:0;height:0;
          background:linear-gradient(180deg,#4fc3f7,#1565c0);transition:height .15s linear}
 .altmark{position:absolute;left:0;right:0;height:2px;background:#ffca28}
 #btnHover{width:100%;background:#455a64;margin-top:4px;font-size:13px;padding:9px}
 #btnHover.on{background:#00695c}
 .warnbox{background:#3a2a00;border:1px solid #7a5b00;border-radius:6px;
          padding:6px;font-size:11px;color:#ffca28;margin-top:5px}
 .mtgrid{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin:6px 0}
 .mt{background:#2f4351;padding:10px 4px;font-size:13px;line-height:1.25;border-radius:8px}
 .mt small{display:block;color:#90a4ae;font-size:11px}
 .mt.on{background:#2e7d32;box-shadow:0 0 0 2px #a5d6a7 inset}
 #btnTestStop{width:100%;background:#d32f2f;margin-top:4px;font-size:13px;padding:8px}
 #testMsg{font-size:12px;color:#ffca28;font-family:monospace;margin-top:5px;min-height:15px}
 .hint{font-size:11px;color:#78909c;margin-top:4px}
 .warn{color:#ffb300;font-size:12px;margin:4px 0}
 #lockMsg{display:none;color:#ffb300;font-size:12px;margin:4px 0}
 #lockMsg.show{display:block}
 #att,#stickVal{color:#4fc3f7;font-size:12px;font-family:monospace;margin-top:4px}
 #imu,#gyro,#autoOut{color:#90a4ae;font-size:12px;font-family:monospace;margin-top:3px}
 .cal-ok{color:#66bb6a}.cal-bad{color:#ef5350}
 details{margin-top:8px}
 summary{cursor:pointer;color:#4fc3f7;font-size:12px;padding:6px;
         background:#131c22;border:1px solid #22303a;border-radius:8px}
 .pid{display:flex;gap:8px;justify-content:center;margin:6px 0}
 .pid label{font-size:12px;color:#90a4ae}
 .pid input{width:58px;background:#0d1216;color:#eee;border:1px solid #37474f;
            border-radius:4px;padding:4px;text-align:center}
</style></head><body>
<div class="app">

<div class="bar">
 <h1>XIAO Drone</h1>
 <span class="badge off" id="modeBadge">DISARMED</span>
 <button id="btnAuto" onclick="toggleAuto()">✈ ARM</button>
 <button id="btnStop" onclick="stopAll()">■ STOP</button>
 <button id="btnCal" onclick="doCal()">⟳ Calibrate</button>
</div>
<div class="warn">⚠ Remove propellers before arming.</div>

<div class="grid">

 <div class="card">
  <h2>Camera</h2>
  <div id="camwrap"><img id="cam"></div>
 </div>

 <div class="card">
  <h2>Attitude</h2>
  <canvas id="drone" width="480" height="300"></canvas>
  <div id="att">Attitude: --</div>
 </div>

 <div class="card">
  <h2>Flight Control — Stable Mode</h2>
  <div class="row">Throttle: <span class="val" id="vBase">0</span>
   <input type="range" id="sBase" min="0" max="200" value="0"></div>
  <div class="row">Max power limit: <span class="val" id="vLim">255</span>
   <input type="range" id="sLim" min="0" max="255" value="255"></div>
  <div class="hint">Caps every motor. Lower it if your supply/battery sags.</div>
  <div id="stickPad" class="dis">
   <span class="cross cx"></span><span class="cross cy"></span>
   <span class="stickLbl lblF">FWD ▲</span><span class="stickLbl lblB">▼ BACK</span>
   <span class="stickLbl lblL">◀ L</span><span class="stickLbl lblR">R ▶</span>
   <div id="stickKnob"></div>
  </div>
  <div id="stickVal">stick  pitch:0°  roll:0°</div>
 </div>

 <div class="card">
  <h2>Trim / Offsets</h2>
  <div class="hint">Drifts left on takeoff? Tap <b>R ▶</b> a few times.</div>
  <div class="trow"><span class="tlbl">Roll (left / right)</span>
   <button onclick="trimAdj('tr',-0.5)">◀ L</button>
   <span class="tval" id="trVal">0.0°</span>
   <button onclick="trimAdj('tr',0.5)">R ▶</button></div>
  <div class="trow"><span class="tlbl">Pitch (back / fwd)</span>
   <button onclick="trimAdj('tp',-0.5)">▼ B</button>
   <span class="tval" id="tpVal">0.0°</span>
   <button onclick="trimAdj('tp',0.5)">F ▲</button></div>
  <div class="trow2">
   <button id="btnLevel" onclick="trimLevel()">⊙ Set current as level</button>
   <button onclick="trimReset()">↺ Reset</button></div>
  <div class="hint" id="trimMsg">Saved to flash — survives reboot.</div>
 </div>

 <div class="card">
  <h2>Live Motor Power</h2>
  <div class="pw"><span class="tag">D0 <small>R-Rear</small></span>
   <span class="bar"><span class="fill" id="fD0"></span></span><span class="num" id="nD0">0</span></div>
  <div class="pw"><span class="tag">D1 <small>R-Front</small></span>
   <span class="bar"><span class="fill" id="fD1"></span></span><span class="num" id="nD1">0</span></div>
  <div class="pw"><span class="tag">D2 <small>L-Rear</small></span>
   <span class="bar"><span class="fill" id="fD2"></span></span><span class="num" id="nD2">0</span></div>
  <div class="pw"><span class="tag">D3 <small>L-Front</small></span>
   <span class="bar"><span class="fill" id="fD3"></span></span><span class="num" id="nD3">0</span></div>
  <div class="hint">D4=SDA / D5=SCL are the MPU6050 I2C pins, not motors.</div>
 </div>

 <div class="card">
  <h2>Altitude &amp; Hover</h2>
  <div class="altbox">
   <div class="altbar"><div class="altfill" id="altFill"></div>
    <div class="altmark" id="altMark" style="bottom:0"></div></div>
   <div>
    <div class="altnum"><span id="altVal">0.00</span><small> m</small></div>
    <div class="hint" id="vzVal">vz 0.00 m/s</div>
    <div class="hint" id="baroVal">baro: --</div>
   </div>
  </div>
  <div class="row">Target altitude: <span class="val" id="vTgt">1.0</span> m
   <input type="range" id="sTgt" min="0" max="30" value="10"></div>
  <div class="row">Hover base power: <span class="val" id="vHb">70</span>
   <input type="range" id="sHb" min="0" max="200" value="70"></div>
  <button id="btnHover" onclick="toggleHover()">⇧ HOVER: OFF</button>
  <button onclick="altZero()" style="width:100%;margin-top:4px;font-size:12px;padding:7px">
   ⌖ Set current altitude = 0</button>
  <div class="warnbox" id="altWarn">No barometer detected — altitude is dead-reckoned
   from the accelerometer and <b>will drift within seconds</b>. Hover needs a BMP280
   (I²C, same D4/D5 bus).</div>
 </div>

 <div class="card">
  <h2>Motor Test — one at a time</h2>
  <div class="warn">⚠ Props off. Auto-stops after 4 s.</div>
  <div class="mtgrid">
   <button class="mt" data-m="0">◤ FRONT-LEFT<small>pin D3</small></button>
   <button class="mt" data-m="1">FRONT-RIGHT ◥<small>pin D2</small></button>
   <button class="mt" data-m="2">◣ REAR-LEFT<small>pin D1</small></button>
   <button class="mt" data-m="3">REAR-RIGHT ◢<small>pin D0</small></button>
  </div>
  <div class="row">Test power: <span class="val" id="vTest">60</span>
   <input type="range" id="sTest" min="0" max="200" value="60"></div>
  <button id="btnTestStop" onclick="testStop()">■ STOP TEST</button>
  <div id="testMsg">idle</div>
  <div class="hint">Click a button, watch which prop spins. Mismatch? Tell me and I'll remap.</div>
 </div>

 <div class="card">
  <h2>Telemetry</h2>
  <div id="imu">Accel: --</div>
  <div id="gyro">Gyro: --</div>
  <div id="autoOut">out LF:0 RF:0 RR:0 LR:0</div>
 </div>

</div>

<details><summary>▸ Advanced — PID tuning &amp; manual motor test</summary>
 <div class="card" style="margin-top:6px">
  <div class="pid">
   <label>Kp <input id="kp" type="number" step="0.1" value="1.8"></label>
   <label>Ki <input id="ki" type="number" step="0.01" value="0"></label>
   <label>Kd <input id="kd" type="number" step="0.05" value="0.35"></label>
  </div>
  <div id="lockMsg">🔒 Locked — stable mode is in control.</div>
  <div class="row">Front-Left D3: <span class="val" id="vLF">0</span>
   <input type="range" id="sLF" min="0" max="255" value="0"></div>
  <div class="row">Front-Right D2: <span class="val" id="vRF">0</span>
   <input type="range" id="sRF" min="0" max="255" value="0"></div>
  <div class="row">Rear-Left D1: <span class="val" id="vLR">0</span>
   <input type="range" id="sLR" min="0" max="255" value="0"></div>
  <div class="row">Rear-Right D0: <span class="val" id="vRR">0</span>
   <input type="range" id="sRR" min="0" max="255" value="0"></div>
 </div>
</details>

</div>
<script>
const cam=document.getElementById('cam');
cam.src = 'http://' + location.hostname + ':81/stream';   // 画面固定旋转 90°（见 CSS）
const ids=['RF','RR','LF','LR'];
const s={}, v={};
ids.forEach(k=>{ s[k]=document.getElementById('s'+k); v[k]=document.getElementById('v'+k); });
function send(){
  ids.forEach(k=>v[k].textContent=s[k].value);
  fetch(`/motor?rf=${s.RF.value}&rr=${s.RR.value}&lf=${s.LF.value}&lr=${s.LR.value}`).catch(()=>{});
}
ids.forEach(k=>s[k].oninput=send);
function stopAll(){
  ids.forEach(k=>s[k].value=0);
  if(autoOn) toggleAuto();     // 紧急停止同时退出自动模式
  send();
}
setInterval(send, 500);

// ---------- 自动稳定 ----------
let autoOn=false;
const sBase=document.getElementById('sBase');
function autoParams(){
  return `base=${sBase.value}&kp=${document.getElementById('kp').value}` +
         `&ki=${document.getElementById('ki').value}&kd=${document.getElementById('kd').value}`;
}
function pushAuto(extra){
  fetch('/auto?'+autoParams()+(extra||'')).then(r=>r.json()).then(d=>{
    autoOn = d.on;
    const b=document.getElementById('btnAuto');
    b.textContent = d.on ? '■ DISARM' : '✈ ARM (enable stable mode)';
    b.className = d.on ? 'on' : '';
    const badge=document.getElementById('modeBadge');
    badge.textContent = 'STABLE MODE: ' + (d.on?'ARMED':'DISARMED');
    badge.className = 'badge' + (d.on?'':' off');
    if(d.err) alert(d.err);
    // 稳定模式下锁住手动滑块 + 摇杆解锁
    ids.forEach(k=>{
      s[k].disabled = d.on;
      s[k].parentElement.classList.toggle('locked', d.on);
    });
    document.getElementById('lockMsg').classList.toggle('show', d.on);
    document.getElementById('stickPad').classList.toggle('dis', !d.on);
    if(!d.on) resetStick();   // 解除武装时摇杆归中
  }).catch(()=>{});
}
function toggleAuto(){ pushAuto('&on=' + (autoOn?0:1)); }

// ---------- 高度 / 悬停 ----------
let hoverOn=false;
const sTgt=document.getElementById('sTgt'), sHb=document.getElementById('sHb');
sTgt.oninput=()=>document.getElementById('vTgt').textContent=(sTgt.value/10).toFixed(1);
sHb.oninput =()=>document.getElementById('vHb').textContent=sHb.value;
function hoverParams(){ return `alt=${(sTgt.value/10).toFixed(2)}&base=${sHb.value}`; }
function pushHover(extra){
  fetch('/hover?'+hoverParams()+(extra||'')).then(r=>r.json()).then(d=>{
    hoverOn=d.on;
    const b=document.getElementById('btnHover');
    b.textContent='⇧ HOVER: '+(d.on?'ON':'OFF');
    b.className=d.on?'on':'';
    if(d.err) alert(d.err);
  }).catch(()=>{});
}
function toggleHover(){ pushHover('&on='+(hoverOn?0:1)); }
function altZero(){ fetch('/hover?zero=1').catch(()=>{}); }
[sTgt,sHb].forEach(e=>e.onchange=()=>{ if(hoverOn) pushHover(''); });
setInterval(()=>{ if(hoverOn) pushHover(''); },600);   // 悬停心跳

// ---------- 最大油门限幅 ----------
const sLim=document.getElementById('sLim');
let limEditMs=0;
sLim.oninput=()=>{ limEditMs=Date.now();
  document.getElementById('vLim').textContent=sLim.value; };
sLim.onchange=()=>{ limEditMs=Date.now();
  fetch('/limit?v='+sLim.value).catch(()=>{}); };

// ---------- 单电机测试 ----------
const MOTNAME=['FRONT-LEFT (D3)','FRONT-RIGHT (D2)','REAR-LEFT (D1)','REAR-RIGHT (D0)'];
const sTest=document.getElementById('sTest');
let testTimer=null;
sTest.oninput=()=>document.getElementById('vTest').textContent=sTest.value;
function paintTest(m,txt){
  document.querySelectorAll('.mt').forEach(x=>x.classList.toggle('on',+x.dataset.m===m));
  document.getElementById('testMsg').textContent=txt;
}
function testRun(m){
  fetch(`/test?m=${m}&spd=${sTest.value}`).then(r=>r.json()).then(d=>{
    clearTimeout(testTimer);
    if(d.m>=0){
      paintTest(d.m,`▶ RUNNING ${MOTNAME[d.m]} @ ${d.spd}`);
      testTimer=setTimeout(()=>paintTest(-1,'idle (auto-stopped)'),d.ms);
    } else paintTest(-1,'idle');
  }).catch(()=>paintTest(-1,'request failed'));
}
function testStop(){
  clearTimeout(testTimer);
  fetch('/test?stop=1').then(()=>paintTest(-1,'stopped')).catch(()=>{});
}
document.querySelectorAll('.mt').forEach(b=>b.onclick=()=>testRun(+b.dataset.m));

// ---------- 微调 trim（修正"起飞就往一边偏"） ----------
const TRIM_MAX=10;
let trimP=0, trimR=0, trimEditMs=0;
function updTrim(){
  document.getElementById('tpVal').textContent=trimP.toFixed(1)+'°';
  document.getElementById('trVal').textContent=trimR.toFixed(1)+'°';
}
function trimMsg(t){ document.getElementById('trimMsg').textContent=t; }
function trimAdj(ax,d){
  trimEditMs=Date.now();
  if(ax==='tp') trimP=Math.max(-TRIM_MAX,Math.min(TRIM_MAX,trimP+d));
  else          trimR=Math.max(-TRIM_MAX,Math.min(TRIM_MAX,trimR+d));
  updTrim();
  fetch(`/trim?tp=${trimP.toFixed(1)}&tr=${trimR.toFixed(1)}&save=1`)
    .then(r=>r.json()).then(d=>{trimP=d.tp;trimR=d.tr;updTrim();trimMsg('Trim saved.');})
    .catch(()=>trimMsg('Save failed.'));
}
// 把当前姿态记为水平（放平后一键消除安装倾斜）—— 不能带 tp/tr，否则会覆盖
function trimLevel(){
  trimEditMs=Date.now();
  fetch('/trim?level=1').then(r=>r.json()).then(d=>{
    trimP=d.tp; trimR=d.tr; updTrim(); trimMsg('Captured current attitude as level.');
  }).catch(()=>trimMsg('Failed.'));
}
function trimReset(){
  trimEditMs=Date.now();
  fetch('/trim?reset=1').then(r=>r.json()).then(d=>{
    trimP=d.tp; trimR=d.tr; updTrim(); trimMsg('Trim reset to 0.');
  }).catch(()=>trimMsg('Failed.'));
}

// ---------- 摇杆（前后=pitch，左右=roll） ----------
const STICK_MAX=20;   // 与固件 STICK_MAX_DEG 一致
const pad=document.getElementById('stickPad'), knob=document.getElementById('stickKnob');
let stickP=0, stickR=0, dragging=false;
function sendStick(){
  document.getElementById('stickVal').textContent =
    `stick  pitch:${stickP.toFixed(0)}°  roll:${stickR.toFixed(0)}°`;
  if(autoOn) fetch(`/stick?sp=${stickP.toFixed(1)}&sr=${stickR.toFixed(1)}`).catch(()=>{});
}
function moveKnob(px,py){   // px,py 为 -1..1
  knob.style.left = (50 + px*38) + '%';
  knob.style.top  = (50 - py*38) + '%';   // 屏幕 y 向下，取反让"上=前"
}
function setStickFromXY(clientX,clientY){
  const r=pad.getBoundingClientRect();
  let px=(clientX-r.left)/r.width*2-1, py=(clientY-r.top)/r.height*2-1;
  px=Math.max(-1,Math.min(1,px)); py=Math.max(-1,Math.min(1,py));
  stickR = px*STICK_MAX;        // 右为正 roll
  stickP = -py*STICK_MAX;       // 上为正 pitch(前)
  moveKnob(px,-py); sendStick();
}
function resetStick(){ stickP=0; stickR=0; moveKnob(0,0); sendStick(); }
pad.addEventListener('pointerdown',e=>{
  if(!autoOn) return;           // 未武装时摇杆无效
  dragging=true; pad.setPointerCapture(e.pointerId); setStickFromXY(e.clientX,e.clientY);
});
pad.addEventListener('pointermove',e=>{ if(dragging) setStickFromXY(e.clientX,e.clientY); });
pad.addEventListener('pointerup',  ()=>{ dragging=false; resetStick(); });   // 松手回中
pad.addEventListener('pointercancel',()=>{ dragging=false; resetStick(); });
setInterval(()=>{ if(autoOn) sendStick(); }, 400);   // 摇杆心跳，喂失联保护
sBase.oninput=()=>{
  document.getElementById('vBase').textContent=sBase.value;
  if(autoOn) pushAuto('');
};
['kp','ki','kd'].forEach(id=>document.getElementById(id).onchange=()=>pushAuto(''));
setInterval(()=>{ if(autoOn) pushAuto(''); }, 500);   // 自动模式心跳，喂失联保护

let tgt={p:0,r:0,y:0}, att={p:0,r:0,y:0}, mOut=[0,0,0,0];
// mOut/m 的顺序是 [LF,RF,RR,LR]，这里把它映射回物理引脚编号
const PINMAP=[{pin:'D0',idx:2},{pin:'D1',idx:1},{pin:'D2',idx:3},{pin:'D3',idx:0}];
setInterval(()=>fetch('/imu').then(r=>r.json()).then(d=>{
  tgt={p:d.pitch, r:d.roll, y:d.yaw};
  document.getElementById('att').textContent =
   `Attitude  Pitch:${d.pitch}°  Roll:${d.roll}°  Yaw:${d.yaw}°`;
  document.getElementById('imu').textContent =
   `Accel  ax:${d.ax}  ay:${d.ay}  az:${d.az}` + (d.ok ? '' : '  (not connected!)');
  document.getElementById('gyro').innerHTML =
   `Gyro  gx:${d.gx}  gy:${d.gy}  gz:${d.gz} °/s  ` +
   (d.cal ? '<span class="cal-ok">calibrated</span>' : '<span class="cal-bad">not calibrated</span>');
  // 从固件同步 trim（刚点过按钮的 1 秒内不覆盖，避免闪烁）
  if(d.alt!==undefined){
    document.getElementById('altVal').textContent=d.alt.toFixed(2);
    document.getElementById('vzVal').textContent=`vz ${d.vz.toFixed(2)} m/s`;
    document.getElementById('altFill').style.height=
      Math.max(0,Math.min(100,d.alt/3*100))+'%';
    document.getElementById('altMark').style.bottom=
      Math.max(0,Math.min(100,(sTgt.value/10)/3*100))+'%';
    const bw=document.getElementById('baroVal');
    bw.textContent='baro: '+(d.baro?'BMP280 OK':'none (drift!)');
    bw.style.color=d.baro?'#66bb6a':'#ef5350';
    document.getElementById('altWarn').style.display=d.baro?'none':'block';
    if(d.hov!==undefined && d.hov!==hoverOn){
      hoverOn=d.hov;
      const b=document.getElementById('btnHover');
      b.textContent='⇧ HOVER: '+(d.hov?'ON':'OFF'); b.className=d.hov?'on':'';
    }
  }
  if(d.lim!==undefined && Date.now()-limEditMs>1500){
    sLim.value=d.lim; document.getElementById('vLim').textContent=d.lim;
  }
  if(d.tp!==undefined && Date.now()-trimEditMs>1000){
    trimP=d.tp; trimR=d.tr; updTrim();
  }
  if(d.m){
    mOut=d.m;    // [LF,RF,RR,LR] 实际输出，自动模式下驱动桨叶动画
    document.getElementById('autoOut').textContent =
      `out LF:${d.m[0]} RF:${d.m[1]} RR:${d.m[2]} LR:${d.m[3]}`;
    // 实时功率条：m 是 [LF,RF,RR,LR]，映射到引脚 D3/D1/D0/D2
    PINMAP.forEach(p=>{
      const val = d.m[p.idx], pct = Math.round(val/255*100);
      const f = document.getElementById('f'+p.pin);
      f.style.width = pct + '%';
      f.className = 'fill' + (pct >= 75 ? ' hi' : '');
      document.getElementById('n'+p.pin).textContent = `${val} · ${pct}%`;
    });
  }
}).catch(()=>{}), 150);

function doCal(){
  const b=document.getElementById('btnCal');
  b.disabled=true; b.textContent='Calibrating, keep the drone still...';
  stopAll();
  fetch('/calibrate').then(r=>r.json()).then(d=>{
    b.textContent = d.ok ? '⟳ Calibrate Gyro (done!)' : '⟳ Calibration failed, tap to retry';
  }).catch(()=>{ b.textContent='⟳ Calibrate Gyro'; })
  .finally(()=>{ b.disabled=false; });
}

// ---------- 3D 线框无人机 ----------
const cv=document.getElementById('drone'), ctx=cv.getContext('2d');
const D2R=Math.PI/180, VA=35*D2R, S=cv.height*0.30;   // VA=视角俯角
// 模型坐标: x=右, y=前, z=上；臂端顺序对应电机 [左前,右前,右后,左后]
const armEnd=[[-1,1,0],[1,1,0],[1,-1,0],[-1,-1,0]];
const armId=['LF','RF','RR','LR'];
let propA=[0,0.5,1,1.5];
function rot3(v,p,r,yw){
  p*=D2R; r*=D2R; yw*=D2R;
  let x=v[0], y=v[1], z=v[2];
  let x1= x*Math.cos(r)+z*Math.sin(r), z1=-x*Math.sin(r)+z*Math.cos(r); // 横滚 绕y
  let y1= y*Math.cos(p)-z1*Math.sin(p), z2= y*Math.sin(p)+z1*Math.cos(p); // 俯仰 绕x
  let x2= x1*Math.cos(yw)-y1*Math.sin(yw), y2= x1*Math.sin(yw)+y1*Math.cos(yw); // 偏航 绕z
  return [x2,y2,z2];
}
function proj(v){
  const depth = v[1]*Math.cos(VA) - v[2]*Math.sin(VA);
  const f = 1/(1 + depth*0.10);                        // 轻微透视
  const zv = v[1]*Math.sin(VA) + v[2]*Math.cos(VA);
  return [cv.width/2 + v[0]*S*f, cv.height/2 - zv*S*f];
}
function line(a,b){ const A=proj(a),B=proj(b); ctx.beginPath(); ctx.moveTo(A[0],A[1]); ctx.lineTo(B[0],B[1]); ctx.stroke(); }
function poly(pts,close){ ctx.beginPath(); pts.forEach((p,i)=>{ const q=proj(p); i?ctx.lineTo(q[0],q[1]):ctx.moveTo(q[0],q[1]); }); if(close)ctx.closePath(); ctx.stroke(); }
function draw(){
  // 平滑插值追踪目标姿态
  att.p+=(tgt.p-att.p)*0.15; att.r+=(tgt.r-att.r)*0.15;
  let dy=tgt.y-att.y; if(dy>180)dy-=360; if(dy<-180)dy+=360; att.y+=dy*0.15;
  ctx.fillStyle='#000'; ctx.fillRect(0,0,cv.width,cv.height);
  // 地面参考网格（固定不动，方便看出姿态变化）
  ctx.strokeStyle='#263238'; ctx.lineWidth=1;
  for(let i=-2;i<=2;i++){
    line([i*0.8,-1.6,-1.1],[i*0.8,1.6,-1.1]);
    line([-1.6,i*0.8,-1.1],[1.6,i*0.8,-1.1]);
  }
  const R=(v)=>rot3(v,att.p,att.r,att.y);
  // 机臂
  for(let i=0;i<4;i++){
    ctx.strokeStyle = i<2 ? '#4fc3f7' : '#9e9e9e';   // 前臂蓝色
    ctx.lineWidth=3;
    line(R([0,0,0]), R(armEnd[i]));
    // 电机圈 + 旋转的桨叶
    // armId 和 mOut 的顺序一致 [LF,RF,RR,LR]；自动模式下用固件回传的实际输出
    const spd = autoOn ? mOut[i] : +s[armId[i]].value;
    propA[i] += 0.12 + spd/255*1.2;
    const c=armEnd[i], ring=[];
    for(let a=0;a<=12;a++){
      const t=a/12*2*Math.PI;
      ring.push(R([c[0]+0.42*Math.cos(t), c[1]+0.42*Math.sin(t), c[2]]));
    }
    ctx.lineWidth=1.5; ctx.strokeStyle = spd>0 ? '#66bb6a' : '#616161';
    poly(ring,false);
    const b1=R([c[0]+0.40*Math.cos(propA[i]), c[1]+0.40*Math.sin(propA[i]), c[2]]);
    const b2=R([c[0]-0.40*Math.cos(propA[i]), c[1]-0.40*Math.sin(propA[i]), c[2]]);
    ctx.lineWidth=2.5; ctx.strokeStyle = spd>0 ? '#aed581' : '#757575';
    line(b1, b2);
  }
  // 机身方块
  ctx.strokeStyle='#eeeeee'; ctx.lineWidth=2;
  poly([R([-0.3,0.3,0.1]),R([0.3,0.3,0.1]),R([0.3,-0.3,0.1]),R([-0.3,-0.3,0.1])],true);
  // 机头箭头（指向前方）
  ctx.strokeStyle='#4fc3f7'; ctx.lineWidth=2;
  poly([R([-0.15,0.95,0]),R([0,1.3,0]),R([0.15,0.95,0])],false);
  requestAnimationFrame(draw);
}
draw();
</script></body></html>
)HTML";

void handleRoot()  { server.send_P(200, "text/html", INDEX_HTML); }

void handleMotor() {
  lastCmdMs = millis();               // 自动模式下这个请求仍然充当心跳
  if (!autoMode && testMotorIdx < 0) { // 自动模式/单电机测试时忽略手动滑块
    if (server.hasArg("rf")) spdRF = constrain(server.arg("rf").toInt(), 0, 255);
    if (server.hasArg("rr")) spdRR = constrain(server.arg("rr").toInt(), 0, 255);
    if (server.hasArg("lf")) spdLF = constrain(server.arg("lf").toInt(), 0, 255);
    if (server.hasArg("lr")) spdLR = constrain(server.arg("lr").toInt(), 0, 255);
    applyMotors();
  }
  server.send(200, "text/plain", autoMode ? "auto" : "ok");
}

// 自动稳定开关 + 基础油门 + PID 参数
void handleAuto() {
  lastCmdMs = millis();
  if (server.hasArg("kp")) Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki")) Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd")) Kd = server.arg("kd").toFloat();
  if (server.hasArg("base")) autoBase = constrain(server.arg("base").toInt(), 0, AUTO_MAX_BASE);

  if (server.hasArg("on")) {
    bool want = server.arg("on").toInt() != 0;
    // 没有 IMU 或没校准就开自动模式是危险的，直接拒绝
    if (want && (!mpuOK || !gyroCalibrated)) {
      server.send(200, "application/json",
                  "{\"on\":false,\"err\":\"IMU not ready - calibrate first\"}");
      return;
    }
    if (want && !autoMode) { iPitch = iRoll = 0; }   // 开启时清空积分
    autoMode = want;
    if (!autoMode) { hoverMode = false; iAlt = 0; }   // 解除武装同时退出悬停
    if (!autoMode) {                                  // 关闭时立即全停 + 摇杆归中
      spdRR = spdRF = spdLF = spdLR = 0;
      outLF = outRF = outRR = outLR = 0;
      targetPitch = targetRoll = 0;
      applyMotors();
    }
  }
  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"on\":%s,\"base\":%d,\"kp\":%.2f,\"ki\":%.3f,\"kd\":%.2f}",
           autoMode ? "true" : "false", autoBase, Kp, Ki, Kd);
  server.send(200, "application/json", buf);
}

// 微调偏移 trim：
//   tp/tr  = 直接设定 pitch/roll 偏移（度）
//   level=1 = 把当前姿态记为"水平"（放平后一键校正安装倾斜）
//   reset=1 = 清零
//   save=1  = 写入 NVS，断电不丢
void handleTrim() {
  lastCmdMs = millis();
  if (server.hasArg("level")) {          // 当前读数即为零点
    trimPitch = g_pitch;
    trimRoll  = g_roll;
  }
  if (server.hasArg("reset")) trimPitch = trimRoll = 0;
  if (server.hasArg("tp")) trimPitch = server.arg("tp").toFloat();
  if (server.hasArg("tr")) trimRoll  = server.arg("tr").toFloat();
  trimPitch = constrain(trimPitch, -TRIM_MAX_DEG, TRIM_MAX_DEG);
  trimRoll  = constrain(trimRoll,  -TRIM_MAX_DEG, TRIM_MAX_DEG);

  bool saved = false;
  if (server.hasArg("save") || server.hasArg("level") || server.hasArg("reset")) {
    prefs.begin("drone", false);
    prefs.putFloat("tp", trimPitch);
    prefs.putFloat("tr", trimRoll);
    prefs.end();
    saved = true;
    Serial.printf(">> Trim saved: pitch=%.1f roll=%.1f\n", trimPitch, trimRoll);
  }
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"tp\":%.1f,\"tr\":%.1f,\"saved\":%s}",
           trimPitch, trimRoll, saved ? "true" : "false");
  server.send(200, "application/json", buf);
}

// 摇杆：设定目标俯仰/横滚角（稳定模式下无人机会倾到这个角度）
// sp = 前后(pitch)，sr = 左右(roll)，单位：度，范围 ±STICK_MAX_DEG
void handleStick() {
  lastCmdMs = millis();               // 摇杆指令也充当失联心跳
  if (server.hasArg("sp")) targetPitch = constrain(server.arg("sp").toFloat(), -STICK_MAX_DEG, STICK_MAX_DEG);
  if (server.hasArg("sr")) targetRoll  = constrain(server.arg("sr").toFloat(), -STICK_MAX_DEG, STICK_MAX_DEG);
  server.send(200, "text/plain", "ok");
}

// PID 姿态稳定：目标是俯仰/横滚都为 0（水平）
// X 型混控：pitch 修正量加到后侧、减到前侧；roll 修正量加到右侧、减到左侧
void autoStabilize(float dt) {
  if (!autoMode || testMotorIdx >= 0) return;
  if (autoBase <= 0 && !hoverMode) {   // 基础油门为 0 且非悬停时不转，方便安全启动
    spdRR = spdRF = spdLF = spdLR = 0;
    outLF = outRF = outRR = outLR = 0;
    applyMotors();
    return;
  }

  // 误差 = 当前角度 −（摇杆目标 + 微调偏移）
  float pitchErr = g_pitch - (targetPitch + trimPitch);
  float rollErr  = g_roll  - (targetRoll  + trimRoll);
  iPitch = constrain(iPitch + pitchErr * dt, -AUTO_I_LIMIT, AUTO_I_LIMIT);
  iRoll  = constrain(iRoll  + rollErr  * dt, -AUTO_I_LIMIT, AUTO_I_LIMIT);

  // D 项直接用陀螺仪角速度（对测量求导，避免摇杆突变时的微分冲击）
  float pitchRate =  g_gx;             // 与重映射后机体轴一致（g_pitch 积分的是 -bgy=g_gx）
  float rollRate  =  g_gy;             // = bgx

  float pc = PITCH_SIGN * (Kp * pitchErr + Ki * iPitch + Kd * pitchRate);
  float rc = ROLL_SIGN  * (Kp * rollErr  + Ki * iRoll  + Kd * rollRate);
  pc = constrain(pc, (float)-AUTO_MAX_CORR, (float)AUTO_MAX_CORR);
  rc = constrain(rc, (float)-AUTO_MAX_CORR, (float)AUTO_MAX_CORR);

  // ---- 悬停：高度 PID 自动决定基础油门 ----
  int b;
  if (hoverMode) {
    float e = targetAlt - g_alt;
    iAlt = constrain(iAlt + e * dt, -3.0f, 3.0f);
    float u = KpA * e + KiA * iAlt - KdA * g_vz;      // D 用垂直速度，抗噪
    b = constrain((int)(hoverBase + u), 0, AUTO_MAX_BASE);
  } else {
    b = constrain(autoBase, 0, AUTO_MAX_BASE);
  }
  outLF = constrain((int)(b - pc - rc), 0, 255);
  outRF = constrain((int)(b - pc + rc), 0, 255);
  outLR = constrain((int)(b + pc - rc), 0, 255);
  outRR = constrain((int)(b + pc + rc), 0, 255);

  spdLF = (int)outLF; spdRF = (int)outRF;
  spdLR = (int)outLR; spdRR = (int)outRR;
  applyMotors();
}

// 只驱动一个电机，其余强制 0
void applyTestMotor() {
  spdLF = spdRF = spdLR = spdRR = 0;
  if      (testMotorIdx == 0) spdLF = testSpd;
  else if (testMotorIdx == 1) spdRF = testSpd;
  else if (testMotorIdx == 2) spdLR = testSpd;
  else if (testMotorIdx == 3) spdRR = testSpd;
  applyMotors();
}

// /test?m=0..3&spd=N  单电机测试；/test?stop=1 停止
void handleTest() {
  lastCmdMs = millis();
  autoMode = false;                       // 测试期间强制退出稳定模式
  if (server.hasArg("stop")) {
    testMotorIdx = -1;
  } else {
    if (server.hasArg("m"))   testMotorIdx = constrain(server.arg("m").toInt(), -1, 3);
    if (server.hasArg("spd")) testSpd      = constrain(server.arg("spd").toInt(), 0, 255);
    testUntilMs = millis() + TEST_MAX_MS;
  }
  applyTestMotor();
  if (testMotorIdx >= 0)
    Serial.printf(">> TEST motor %d @ %d\n", testMotorIdx, testSpd);
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"m\":%d,\"spd\":%d,\"ms\":%lu}",
           testMotorIdx, testSpd, (unsigned long)TEST_MAX_MS);
  server.send(200, "application/json", buf);
}

// /limit?v=N  设置最大油门（0-255），存 NVS
void handleLimit() {
  lastCmdMs = millis();
  if (server.hasArg("v")) {
    maxThrottle = constrain(server.arg("v").toInt(), 0, 255);
    prefs.begin("drone", false); prefs.putInt("maxthr", maxThrottle); prefs.end();
    applyMotors();
    Serial.printf(">> Max throttle = %d\n", maxThrottle);
  }
  char buf[48];
  snprintf(buf, sizeof(buf), "{\"v\":%d}", maxThrottle);
  server.send(200, "application/json", buf);
}

// /hover?on=1&alt=1.2  定高悬停；alt 单位米。/hover?zero=1 把当前高度设为 0
void handleHover() {
  lastCmdMs = millis();
  if (server.hasArg("zero")) {
    float m = bmpAltitude();
    if (!isnan(m)) altZeroRef = m;
    kfAlt.zero();  g_alt = g_vz = 0;
  }
  if (server.hasArg("alt"))  targetAlt = constrain(server.arg("alt").toFloat(), 0.0f, 3.0f);
  if (server.hasArg("base")) hoverBase = constrain(server.arg("base").toInt(), 0, AUTO_MAX_BASE);
  if (server.hasArg("on")) {
    bool want = server.arg("on").toInt() != 0;
    if (want && !autoMode) {                 // 悬停必须先进稳定模式
      server.send(200, "application/json",
                  "{\"on\":false,\"err\":\"ARM stable mode first\"}");
      return;
    }
    if (want && !hoverMode) iAlt = 0;
    hoverMode = want;
    if (!hoverMode) iAlt = 0;
  }
  char buf[128];
  snprintf(buf, sizeof(buf),
           "{\"on\":%s,\"alt\":%.2f,\"base\":%d,\"baro\":%s}",
           hoverMode ? "true" : "false", targetAlt, hoverBase,
           bmpAddr ? "true" : "false");
  server.send(200, "application/json", buf);
}

void handleImu() {
  char buf[448];
  snprintf(buf, sizeof(buf),
           "{\"ax\":%d,\"ay\":%d,\"az\":%d,"
           "\"gx\":%.1f,\"gy\":%.1f,\"gz\":%.1f,"
           "\"pitch\":%.1f,\"roll\":%.1f,\"yaw\":%.1f,"
           "\"tp\":%.1f,\"tr\":%.1f,\"lim\":%d,"
           "\"alt\":%.2f,\"vz\":%.2f,\"baro\":%s,\"hov\":%s,"
           "\"ok\":%s,\"cal\":%s,\"auto\":%s,"
           "\"m\":[%d,%d,%d,%d]}",
           g_ax, g_ay, g_az, g_gx, g_gy, g_gz,
           g_pitch, g_roll, g_yaw,
           trimPitch, trimRoll, maxThrottle,
           g_alt, g_vz, bmpAddr ? "true" : "false", hoverMode ? "true" : "false",
           mpuOK ? "true" : "false", gyroCalibrated ? "true" : "false",
           autoMode ? "true" : "false",
           (int)spdLF, (int)spdRF, (int)spdRR, (int)spdLR);
  server.send(200, "application/json", buf);
}

// 网页"校准"按钮：停机 → 重新校准零偏 → 姿态角归零
void handleCalibrate() {
  autoMode = false;                    // 校准期间必须停掉自动模式
  spdRR = spdRF = spdLF = spdLR = 0;   // 先停电机，振动会毁掉校准
  applyMotors();
  gyroCalibrated = false;
  calibrateGyro();
  g_pitch = g_roll = g_yaw = 0;
  attInit = false;                     // 下一帧用加速度计重新给姿态角赋初值
  kfRoll.reset();  kfPitch.reset();    // 卡尔曼状态一起复位
  kfAlt.zero();
  { float m = bmpAltitude(); if (!isnan(m)) altZeroRef = m; }
  char buf[112];
  snprintf(buf, sizeof(buf),
           "{\"ok\":%s,\"offX\":%.1f,\"offY\":%.1f,\"offZ\":%.1f}",
           gyroCalibrated ? "true" : "false", gyroOffX, gyroOffY, gyroOffZ);
  server.send(200, "application/json", buf);
}

// ================== 摄像头初始化 ==================
bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href  = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn  = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.grab_mode    = CAMERA_GRAB_LATEST;

  if (psramFound()) {
    c.frame_size   = FRAMESIZE_VGA;   // 640x480
    c.jpeg_quality = 12;
    c.fb_count     = 2;
    c.fb_location  = CAMERA_FB_IN_PSRAM;
  } else {
    Serial.println(">> WARNING: no PSRAM detected! Check memory_type=qio_opi and BOARD_HAS_PSRAM in platformio.ini");
    c.frame_size   = FRAMESIZE_QVGA;
    c.jpeg_quality = 15;
    c.fb_count     = 1;
    c.fb_location  = CAMERA_FB_IN_DRAM;
  }

  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf(">> Camera init failed 0x%x (check ribbon cable / PSRAM settings)\n", err);
    return false;
  }
  return true;
}

// ================== setup ==================
void setup() {
  Serial.begin(115200);
  delay(300);

  // ★ 诊断：打印上次复位原因 + 启动次数
  //   如果推油门后这里再次打印，说明芯片重启了（供电问题）；
  //   BROWNOUT = 掉电复位铁证；PANIC/TASK_WDT = 软件崩溃；POWERON = 真正断电重上电。
  bootCount++;
  esp_reset_reason_t rr = esp_reset_reason();
  const char* rrs = "?";
  switch (rr) {
    case ESP_RST_POWERON:  rrs = "POWERON (正常上电)";       break;
    case ESP_RST_BROWNOUT: rrs = "BROWNOUT (掉电复位!!供电不足)"; break;
    case ESP_RST_SW:       rrs = "SW (软件重启)";            break;
    case ESP_RST_PANIC:    rrs = "PANIC (程序崩溃)";         break;
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT:      rrs = "WDT (看门狗超时)";          break;
    case ESP_RST_EXT:      rrs = "EXT (外部复位脚)";          break;
    default:               rrs = "OTHER";                    break;
  }
  Serial.printf("\n===== BOOT #%lu  reset reason: %s (%d) =====\n",
                (unsigned long)bootCount, rrs, (int)rr);

  // 板载 LED：上电先常亮 3 下，肉眼确认板子有在跑
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) { ledOn(); delay(120); ledOff(); delay(120); }
  ledOn();   // setup 期间保持常亮，跑完进 loop 后才开始心跳闪烁

  // Motor pins driven LOW immediately at boot; LEDC attaches only when speed > 0
  const int mpins[4] = {MOTOR_RR_PIN, MOTOR_RF_PIN, MOTOR_LF_PIN, MOTOR_LR_PIN};
  for (int i = 0; i < 4; i++) { pinMode(mpins[i], OUTPUT); digitalWrite(mpins[i], LOW); }
  spdRR = spdRF = spdLF = spdLR = 0;
  Serial.println(">> 4 motors ready (PCB map): D0=front-left D1=front-right D2=rear-left D3=rear-right");

  // 读回上次保存的微调偏移
  prefs.begin("drone", true);
  trimPitch = prefs.getFloat("tp", 0.0f);
  trimRoll  = prefs.getFloat("tr", 0.0f);
  maxThrottle = prefs.getInt("maxthr", 255);
  prefs.end();
  Serial.printf(">> Trim loaded: pitch=%.1f roll=%.1f\n", trimPitch, trimRoll);

  // MPU6050 (D4=SDA, D5=SCL)
  Wire.begin(D4, D5);
  Serial.println(">> Waking up MPU6050...");
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  mpuOK = (Wire.endTransmission(true) == 0);
  delay(100);
  Serial.println(mpuOK ? ">> MPU6050 online" : ">> MPU6050 not found (camera test still works)");

  // 气压计（可选）
  bmpInit();
  { float m = bmpAltitude(); if (!isnan(m)) altZeroRef = m; }

  // ★ 上电陀螺仪校准（约 1 秒，期间保持静止）
  calibrateGyro();

  // 摄像头
  bool camOK = initCamera();

  // WiFi
#if USE_AP
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf(">> Hotspot started: %s (password %s)\n", AP_SSID, AP_PASS);
  Serial.println(">> Connect your phone to the hotspot, then open: http://192.168.4.1");
#else
  WiFi.begin(STA_SSID, STA_PASS);
  Serial.print(">> Connecting to WiFi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n>> Connected! Open in browser: http://%s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n>> WiFi connection failed, falling back to hotspot mode");
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.println(">> Open in browser: http://192.168.4.1");
  }
#endif

  // 网页服务器
  server.on("/", handleRoot);
  server.on("/motor", handleMotor);
  server.on("/imu", handleImu);
  server.on("/calibrate", handleCalibrate);
  server.on("/auto", handleAuto);
  server.on("/stick", handleStick);
  server.on("/trim", handleTrim);
  server.on("/test", handleTest);
  server.on("/limit", handleLimit);
  server.on("/hover", handleHover);
  server.begin();
  if (camOK) startStreamServer();

  Serial.println(">> Init complete!");
}

// ================== loop ==================
void loop() {
  server.handleClient();

  // 板载 LED 心跳，闪烁频率同时表示状态：
  //   快闪(120ms) = MPU 未连接/未校准（异常）
  //   慢闪(800ms) = 一切正常、待机
  //   常亮        = 自动稳定模式已开启
  unsigned long blinkMs = (!mpuOK || !gyroCalibrated) ? 120 : 800;
  if (autoMode) {
    ledOn();                                   // 自动模式常亮，最显眼
  } else if (millis() - lastBlinkMs >= blinkMs) {
    lastBlinkMs = millis();
    ledState = !ledState;
    ledState ? ledOn() : ledOff();
  }

  // ★ 诊断：WiFi 客户端数量一变化就打印（不重启但掉线 = EMI 干扰，而非掉电）
  {
    static int lastSta = -1;
    static unsigned long lastStaChk = 0;
    if (millis() - lastStaChk >= 250) {
      lastStaChk = millis();
      int sta = WiFi.softAPgetStationNum();
      if (sta != lastSta) {
        Serial.printf("[WIFI] clients %d -> %d  @%lums  (motors LF%d RF%d RR%d LR%d)\n",
                      lastSta, sta, (unsigned long)millis(),
                      (int)spdLF, (int)spdRF, (int)spdRR, (int)spdLR);
        lastSta = sta;
      }
    }
  }

  // 每 50ms 读一次 MPU6050（只做遥测，不参与电机控制）
  if (mpuOK && millis() - lastImuMs >= 50) {
    float dt = (millis() - lastImuMs) / 1000.0f;
    if (dt > 0.2f) dt = 0.05f;   // 首次/校准后间隔异常大，用标称值
    lastImuMs = millis();
    int16_t ax, ay, az, gx, gy, gz;
    if (readMpuRaw(ax, ay, az, gx, gy, gz)) {
      g_ax = ax; g_ay = ay; g_az = az;
      g_gx = (gx - gyroOffX) / GYRO_LSB;   // 减零偏后换算成 °/s
      g_gy = (gy - gyroOffY) / GYRO_LSB;
      g_gz = (gz - gyroOffZ) / GYRO_LSB;

      // 互补滤波：陀螺仪积分 + 加速度计长期修正 → 俯仰/横滚
      // Pitch sign matches the sensor's mounting orientation: nose up = positive
      // ★ IMU 安装旋转了 90°：先把传感器轴重映射到机体轴，再套用原公式。
      //   机体前轴 = 传感器 +Y；机体侧轴 = -传感器 X；Z 不变。
      //   （之前"往前=往左、往左=往后"正是这个 90° 没补偿导致的轴对调）
      float bax =  (float)ay;      // 机体前后轴加速度
      float bay = -(float)ax;      // 机体左右轴加速度
      float baz =  (float)az;
      float bgx =  g_gy;           // 机体横滚角速度 ← 传感器 Y
      float bgy = -g_gx;           // 机体俯仰角速度 ← -传感器 X
      float accRoll  = atan2f(bay, baz) * 57.2958f;
      float accPitch = atan2f(bax, sqrtf(bay * bay + baz * baz)) * 57.2958f;
      // ★ 卡尔曼滤波（替代原来的互补滤波）：同时估计角度和陀螺零漂
      g_roll  = kfRoll .step(accRoll,   bgx, dt);
      g_pitch = kfPitch.step(accPitch, -bgy, dt);
      attInit = true;

      // ---- 高度：垂直加速度驱动的卡尔曼，气压计（若有）做修正 ----
      {
        float pr = g_pitch * 0.0174533f, rl = g_roll * 0.0174533f;
        float axg = bax / 16384.0f, ayg = bay / 16384.0f, azg = baz / 16384.0f;
        // 机体加速度旋到地理系的 Z 分量，再减掉 1g
        float aZ = -axg * sinf(pr) + ayg * cosf(pr) * sinf(rl) + azg * cosf(pr) * cosf(rl);
        kfAlt.predict((aZ - 1.0f) * 9.80665f, dt);
        static unsigned long lastBaro = 0;
        if (bmpAddr && millis() - lastBaro >= 100) {      // 气压计 10Hz 修正
          lastBaro = millis();
          float m = bmpAltitude();
          if (!isnan(m)) kfAlt.correct(m - altZeroRef);
        }
        g_alt = kfAlt.alt;  g_vz = kfAlt.vz;
      }
      g_yaw  += g_gz * dt;                 // 偏航只能积分（无磁力计）
      if (g_yaw >  180) g_yaw -= 360;
      if (g_yaw < -180) g_yaw += 360;

      static unsigned long lastDbgMs = 0;   // TEMP DEBUG - 排查 roll 持续增长
      if (millis() - lastDbgMs >= 200) {
        lastDbgMs = millis();
        Serial.printf("[DBG] roll=%.2f accRoll=%.2f gx=%.2f dt=%.3f ax=%d ay=%d az=%d cal=%d offX=%.1f offY=%.1f offZ=%.1f\n",
                      g_roll, accRoll, g_gx, dt, ax, ay, az, gyroCalibrated, gyroOffX, gyroOffY, gyroOffZ);
      }

      autoStabilize(dt);               // 姿态更新后立刻跑一次 PID
    }
  }

  // 单电机测试超时自动停
  if (testMotorIdx >= 0 && (long)(millis() - testUntilMs) > 0) {
    testMotorIdx = -1;
    applyTestMotor();
    Serial.println(">> Motor test auto-stop");
  }

  // 失联保护：1.5 秒没收到网页指令且电机在转 → 全停（并退出自动模式）
  if ((spdRR > 0 || spdRF > 0 || spdLF > 0 || spdLR > 0) && millis() - lastCmdMs > 1500) {
    autoMode = false;  hoverMode = false;  iAlt = 0;
    spdRR = spdRF = spdLF = spdLR = 0;
    outLF = outRF = outRR = outLR = 0;
    applyMotors();
    Serial.println(">> Failsafe triggered: all motors stopped!");
  }

  delay(2);
}
