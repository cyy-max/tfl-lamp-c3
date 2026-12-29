/*
 * ESP32-C3 · GC9A01 1.28" 圆屏（LovyanGFX）· 左转 + 直行 双灯显示 + 蜂鸣器
 * BLE NUS 透传（TflLamp），红绿灯领航 tfl 协议
 *   {"t":"tfl","ls":1,"lsec":9,"ss":2,"ssec":12,"dist":86}
 *   ls/ss  灯色: 0灭 1红 2绿 3黄 4黄闪
 *   lsec/ssec 剩余秒数, -1 = 无倒计时
 *   dist   距离(米)
 *
 * 接线（屏幕直插排针，同一排连续 7 孔）:
 *   GC9A01  RST=GPIO0  CS=GPIO1  DC=GPIO2  MOSI=GPIO3  SCLK=GPIO4
 *   DHT20   SDA=GPIO6  SCL=GPIO7  (原 1/0 已被屏幕占用)
 *   蜂鸣器  GPIO20（无源，PWM，保留，可不接）
 *   离线语音模块 DY-SV17F：绿灯最后3秒 -> GPIO5(IO0/00001.wav)，红灯最后3秒 -> GPIO10(IO1/00002.wav)
 *   语音模块 IO 为低电平脉冲触发（IO独立模式0），模块5V供电，与C3共地
 *
 * 显示: 左半边 左转箭头+倒计时，右半边 直行箭头+倒计时，中间竖线分隔，底部距离
 *       最后 3 秒闪烁、黄灯常亮、黄闪 400ms 交替；15 秒无新帧 -> NO SIGNAL
 */
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <LovyanGFX.hpp>
#include <Wire.h>
#include <DHT20.h>
#include <BLEDevice.h>
#include <esp_gap_ble_api.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Update.h>

// ---------- 引脚 ----------
#define PIN_SDA    6
#define PIN_SCL    7
#define PIN_BUZZ   20
// 蜂鸣模式（编译时选择）：
//   0 = 无蜂鸣器（GPIO20 完全不驱动）
//   1 = 仅黄灯最后 3 秒加速响（3s 500ms -> 2s 300ms -> 1s 100ms，绿灯不响）
//   2 = 绿灯最后 3 秒 + 黄灯最后 3 秒都响（原版）
#ifndef BUZZ_MODE
#define BUZZ_MODE 2
#endif
#undef BUZZ_MODE
#define BUZZ_MODE 1
// 本次构建：仅黄灯最后3秒加速滴滴
#undef BUZZ_MODE
#define BUZZ_MODE 1
#define PIN_VOICE_GREEN 5   // DY-SV17F IO0：绿灯最后3秒
#define PIN_VOICE_RED   10  // DY-SV17F IO1：红灯最后3秒

// ---------- BLE 配置（必须与手机 App 一致） ----------
#define BLE_DEVICE_NAME  "TflLamp"
#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_RX_UUID      "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_TX_UUID      "6E400005-B5A3-F393-E0A9-E50E24DCCA9E"
#define LEGACY_SERVICE_UUID "0000FFE0-0000-1000-8000-00805F9B34FB"
#define LEGACY_RX_UUID      "0000FFE1-0000-1000-8000-00805F9B34FB"
#define LEGACY_PHOTO_UUID   "0000FFE2-0000-1000-8000-00805F9B34FB"  // 电子相册图片通道

// ---------- BLE OTA 配置（仅手机升级 App 使用，与红绿灯数据通道分开） ----------
#define OTA_SERVICE_UUID "6E4F0001-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_CTRL_UUID    "6E4F0002-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_DATA_UUID    "6E4F0003-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_SLOT_MAX_SIZE 0x180000UL

#define FRAME_TIMEOUT_MS 2000UL
#define BLINK_PERIOD_MS  1000UL
#define BLINK_ON_MS      500UL
#define YELLOW_FLASH_MS  400UL

// ---------- 屏幕引脚与面板配置（GC9A01 240x240） ----------
static constexpr int PIN_LCD_SCLK = 4;  // scl -> GPIO4
static constexpr int PIN_LCD_MOSI = 3;  // sda -> GPIO3
static constexpr int PIN_LCD_CS   = 1;  // cs  -> GPIO1
static constexpr int PIN_LCD_DC   = 2;  // dc  -> GPIO2
static constexpr int PIN_LCD_RST  = 0;  // rst -> GPIO0

static constexpr uint32_t LCD_FREQ_WRITE = 40000000UL;

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel;
  lgfx::Bus_SPI      _bus;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = LCD_FREQ_WRITE;
      cfg.freq_read   = 16000000UL;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = PIN_LCD_SCLK;
      cfg.pin_mosi    = PIN_LCD_MOSI;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = PIN_LCD_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs           = PIN_LCD_CS;
      cfg.pin_rst          = PIN_LCD_RST;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 240;
      cfg.memory_width     = 240;
      cfg.memory_height    = 240;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = false;
      cfg.invert           = true;    // 该 GC9A01 模块需 invert=true
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = true;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};
static LGFX tft;
static DHT20 dht20(&Wire);

// ---------- 颜色 ----------
static constexpr uint16_t COL_BLACK  = 0x0000;
static constexpr uint16_t COL_WHITE  = 0xFFFF;
static constexpr uint16_t COL_CYAN   = 0x07EF;
static constexpr uint16_t COL_GRAY   = 0x4208;

static inline uint16_t colRed()    { return tft.color565(255, 0, 0); }
static inline uint16_t colYellow() { return tft.color565(255, 255, 0); }
static inline uint16_t colGreen()  { return tft.color565(0, 255, 0); }
static inline uint16_t colDimGray(){ return tft.color565(80, 80, 80); }

// ---------- 状态 ----------
struct Lamp { int state; int sec; };
static Lamp leftLamp = {0, -1};
static Lamp straightLamp = {0, -1};
static int g_dist = -1;
static unsigned long g_lastFrameMs = 0;
// BLE 回调线程会写灯态，loop 绘图时必须在同一把锁内取一份完整快照，
// 否则可能刚用黄色画完箭头、又用红色画倒计时，造成颜色不一致。
static portMUX_TYPE g_lampMux = portMUX_INITIALIZER_UNLOCKED;
struct LampSnapshot {
  Lamp left;
  Lamp straight;
  int dist;
  unsigned long lastFrameMs;
};
static LampSnapshot takeLampSnapshot() {
  LampSnapshot s;
  portENTER_CRITICAL(&g_lampMux);
  s.left = leftLamp;
  s.straight = straightLamp;
  s.dist = g_dist;
  s.lastFrameMs = g_lastFrameMs;
  portEXIT_CRITICAL(&g_lampMux);
  return s;
}

// BLE 链路恢复时手机可能把积压的旧帧一次性灌进来。这里只保留最新一帧，
// 等收到最后一条后安静约 80ms 再应用（最长 300ms 强制应用），避免屏幕快速倒放旧秒数。
static portMUX_TYPE g_frameMux = portMUX_INITIALIZER_UNLOCKED;
static char g_pendingTfl[512];
static size_t g_pendingLen = 0;
static bool g_pendingValid = false;
static unsigned long g_pendingAt = 0;
static unsigned long g_pendingFirstAt = 0;

static void clearPendingTflFrame() {
  portENTER_CRITICAL(&g_frameMux);
  g_pendingValid = false;
  g_pendingLen = 0;
  portEXIT_CRITICAL(&g_frameMux);
}

static void queueTflFrame(const String &line) {
  unsigned long nowMs = millis();
  portENTER_CRITICAL(&g_frameMux);
  if (!g_pendingValid) g_pendingFirstAt = nowMs;
  size_t n = line.length();
  if (n >= sizeof(g_pendingTfl)) n = sizeof(g_pendingTfl) - 1;
  memcpy(g_pendingTfl, line.c_str(), n);
  g_pendingTfl[n] = 0;
  g_pendingLen = n;
  g_pendingAt = nowMs;
  g_pendingValid = true;
  portEXIT_CRITICAL(&g_frameMux);
}

static bool g_bleConnected = false;
static String g_rxBuf;
static unsigned long g_lastBeep = 0;
static unsigned long g_leftBlinkBase = 0;
static unsigned long g_straightBlinkBase = 0;
static int g_lastLeftSec = -99;
static int g_lastStraightSec = -99;
static bool g_needAdv = false;
static unsigned long g_disconnectedAt = 0;
static float g_temp = NAN;
static float g_humi = NAN;
static bool  g_dhtOk = false;
static int   g_dhtGoodCount = 0;
static unsigned long g_lastDhtRead = 0;

// ---------- 电子相册（与高德固件相同：FFE2 接收 'NP' 分块 RGB565 图片，边收边写屏） ----------
// 包格式(小端): 'N' 'P' | ver | type(0x20) | w(2) | h(2) | seq(2) | total(2) | len(2) | payload
// payload = RGB565 小端、逐行排列，每块最大 480 字节 = 240 像素；不缓存整幅图。
static constexpr int LCD_W = 240;
static constexpr int LCD_H = 240;
static constexpr uint16_t kPhotoChunkBytes  = 480;
static constexpr uint16_t kPhotoChunkPixels = kPhotoChunkBytes / 2;  // 240

static constexpr int kBinSlots = 16;
static constexpr int kBinMax   = 512;   // 单包最大 14+480=494 < 512
struct PhotoPkt { uint8_t data[kBinMax]; uint16_t len = 0; };
static PhotoPkt   g_binQ[kBinSlots];
static volatile uint8_t g_binHead = 0, g_binTail = 0;
static portMUX_TYPE g_binMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool g_albumMode = false;          // true=相册模式（停止显示红绿灯/温湿度）
static volatile bool g_albumPhotoShown = false;    // 相册画面当前是否在屏上
static volatile bool g_albumClearPending = false;  // 进入/重开相册时在 loop 中清屏，避免 BLE 回调里做 SPI
static volatile bool g_forceFullRedraw = false;    // 退出相册后强制整屏重绘一次
static bool     g_photoBusy = false;               // 正在接收一张图
static uint16_t g_photoW = 0, g_photoH = 0, g_photoTotal = 0, g_photoGot = 0;
static unsigned long g_photoLastMs = 0;
static uint16_t g_photoLine[kPhotoChunkPixels];

// ---------- 蜂鸣器（拆掉模块后直接驱动两脚无源蜂鸣器，GPIO20 PWM） ----------
// LEDC 输出 2.4kHz 方波驱动无源电磁蜂鸣器；占空比 0 = 静音，50% = 发声。
// 注意：裸蜂鸣器电流较大时建议用 S8050/2N2222 三极管 + 1k 基极电阻驱动，不要长时间直灌 GPIO。
static constexpr int BUZZ_LEDC_CH = 0;
static constexpr uint32_t BUZZ_FREQ = 2400;   // 无源电磁蜂鸣器常用谐振频率 2~3kHz

static void buzzInit() {
#if BUZZ_MODE == 0
  (void)PIN_BUZZ;                             // 无蜂鸣器版：GPIO20 不初始化、不输出
#else
  ledcSetup(BUZZ_LEDC_CH, BUZZ_FREQ, 10);     // 10 位分辨率
  ledcAttachPin(PIN_BUZZ, BUZZ_LEDC_CH);
  ledcWrite(BUZZ_LEDC_CH, 0);                 // 占空比 0 -> 静音
#endif
}
static void buzzTone(uint32_t freq) {
#if BUZZ_MODE == 0
  (void)freq;                                 // 无蜂鸣器版：彻底静音
#else
  if (freq == 0) {
    ledcWrite(BUZZ_LEDC_CH, 0);               // 停止：输出恒低
    return;
  }
  ledcSetup(BUZZ_LEDC_CH, freq, 10);
  ledcWrite(BUZZ_LEDC_CH, 512);               // 50% 占空比方波 -> 发声
#endif
}
static void buzzStop() { buzzTone(0); }

// 蜂鸣规则（不再长鸣）：
//   绿灯最后 3 秒：滴滴，越接近 0 越快；
//   黄灯 3 秒（含黄闪）：更快的滴滴；
//   红灯全程静音（红灯最后 3 秒也不响）；其它情况静音。
static void handleBuzzer(bool active) {
#if BUZZ_MODE == 0
  (void)active;
  buzzStop();
  return;
#endif
  if (!active) { buzzStop(); return; }

  int greenSec  = 99;   // 绿灯且在最后 3 秒内的最小剩余秒数
  int yellowSec = 99;   // 黄灯/黄闪且在倒计时内的最小剩余秒数

  auto checkLamp = [&](const Lamp& lp) {
    if (lp.sec < 1 || lp.sec > 3) return;      // 只在最后 3 秒窗口内
    if (lp.state == 2) {                       // 绿灯
      if (lp.sec < greenSec) greenSec = lp.sec;
    } else if (lp.state == 3 || lp.state == 4) { // 黄灯 / 黄闪
      if (lp.sec < yellowSec) yellowSec = lp.sec;
    }
    // 红灯 state==1 不参与 -> 永远不响
  };
  checkLamp(leftLamp);
  checkLamp(straightLamp);

  unsigned long interval;
  if (yellowSec != 99) {
#if BUZZ_MODE == 1
    interval = 100UL + (unsigned long)(yellowSec - 1) * 200UL; // 黄灯加速版：3s=500ms -> 2s=300ms -> 1s=100ms
#else
    interval = 100UL + (unsigned long)yellowSec * 30UL;   // 黄灯：3s≈190ms -> 1s≈130ms
#endif
  } else if (greenSec != 99) {
#if BUZZ_MODE == 1
    buzzStop();
    return;                                             // 黄灯加速版：绿灯静音
#else
    interval = 200UL + (unsigned long)greenSec * 80UL;    // 绿灯最后3秒：3s≈440ms -> 1s≈280ms
#endif
  } else {
    buzzStop();
    return;
  }

  if (millis() - g_lastBeep >= interval) {
    buzzTone(BUZZ_FREQ);
    delay(50);
    buzzStop();
    g_lastBeep = millis();
  }
}

// ---------- 离线语音模块（DY-SV17F，IO独立模式0：低电平脉冲触发一次） ----------
// IO0 -> GPIO5 播放 00001.wav（绿灯最后3秒）；IO1 -> GPIO10 播放 00002.wav（红灯最后3秒）。
// GPIO 空闲保持高电平，触发时拉低 150ms 再恢复高电平。
static constexpr unsigned long VOICE_PULSE_MS = 150;
static constexpr unsigned long VOICE_GAP_MS   = 3000;  // 留足一段语音播放时间，避免两段互相打断
static unsigned long g_voiceBusyUntil = 0;
static bool g_voiceGreenDone = false;
static bool g_voiceRedDone = false;
static bool g_voiceGreenPending = false;
static bool g_voiceRedPending = false;

static void voiceInit() {
  // 先写高电平再设为输出，避免上电瞬间产生误触发低脉冲
  digitalWrite(PIN_VOICE_GREEN, HIGH);
  pinMode(PIN_VOICE_GREEN, OUTPUT);
  digitalWrite(PIN_VOICE_RED, HIGH);
  pinMode(PIN_VOICE_RED, OUTPUT);
}

static void voicePulse(uint8_t pin) {
  digitalWrite(pin, LOW);
  delay(VOICE_PULSE_MS);
  digitalWrite(pin, HIGH);
}

static bool lampInFinal3(const Lamp &l, int state) {
  return l.state == state && l.sec >= 1 && l.sec <= 3;
}

static void handleVoice(bool active) {
  if (!active) {
    g_voiceGreenDone = false;
    g_voiceRedDone = false;
    g_voiceGreenPending = false;
    g_voiceRedPending = false;
    return;
  }

  bool greenFinal = lampInFinal3(leftLamp, 2) || lampInFinal3(straightLamp, 2);
  bool redFinal   = lampInFinal3(leftLamp, 1) || lampInFinal3(straightLamp, 1);

  if (!greenFinal) {
    g_voiceGreenDone = false;
    g_voiceGreenPending = false;
  } else if (!g_voiceGreenDone) {
    g_voiceGreenPending = true;
  }

  if (!redFinal) {
    g_voiceRedDone = false;
    g_voiceRedPending = false;
  } else if (!g_voiceRedDone) {
    g_voiceRedPending = true;
  }

  if (millis() < g_voiceBusyUntil) return;

  // 绿灯优先；如果红绿同时进入最后3秒，先播绿灯，间隔后再补播红灯
  if (g_voiceGreenPending) {
    g_voiceGreenPending = false;
    g_voiceGreenDone = true;
    Serial.println("VOICE GREEN");
    voicePulse(PIN_VOICE_GREEN);
    g_voiceBusyUntil = millis() + VOICE_GAP_MS;
  } else if (g_voiceRedPending) {
    g_voiceRedPending = false;
    g_voiceRedDone = true;
    Serial.println("VOICE RED");
    voicePulse(PIN_VOICE_RED);
    g_voiceBusyUntil = millis() + VOICE_GAP_MS;
  }
}

// ---------- 极简 JSON 整数解析 ----------
static int jsonInt(const String &s, const char *key, int def) {
  String k = String("\"") + key + "\"";
  int p = s.indexOf(k);
  if (p < 0) return def;
  p = s.indexOf(':', p + k.length());
  if (p < 0) return def;
  p++;
  while (p < (int)s.length() && isspace((unsigned char)s[p])) p++;
  int sign = 1;
  if (p < (int)s.length() && s[p] == '-') { sign = -1; p++; }
  long v = 0; bool any = false;
  while (p < (int)s.length() && isdigit((unsigned char)s[p])) {
    v = v * 10 + (s[p] - '0'); p++; any = true;
  }
  return any ? (int)(sign * v) : def;
}

static void parseFrame(const String &line) {
  // 显示模式切换：{"mode":2} 进入电子相册；{"mode":1} 回到红绿灯/温湿度界面
  if (line.indexOf("\"mode\"") >= 0) {
    clearPendingTflFrame();
    int mode = jsonInt(line, "mode", 0);
    bool newAlbum = (mode == 2);
    if (newAlbum) {
      // 每次推送图片先发 mode=2：清空环形队列与流式状态
      portENTER_CRITICAL(&g_binMux);
      g_binHead = 0; g_binTail = 0;
      portEXIT_CRITICAL(&g_binMux);
      g_photoBusy = false;
      g_photoW = 0; g_photoH = 0; g_photoTotal = 0; g_photoGot = 0;
      g_albumPhotoShown = false;
      g_albumClearPending = true;
      g_albumMode = true;
      Serial.println("[MODE] ALBUM");
    } else {
      g_albumMode = false;
      g_albumClearPending = false;
      g_forceFullRedraw = true;
      Serial.println("[MODE] TRAFFIC");
    }
    return;
  }
  if (line.indexOf("\"tfl\"") < 0) return;
  Lamp nl;
  Lamp ns;
  nl.state = jsonInt(line, "ls", 0);
  nl.sec   = jsonInt(line, "lsec", -1);
  ns.state = jsonInt(line, "ss", 0);
  ns.sec   = jsonInt(line, "ssec", -1);
  int nd   = jsonInt(line, "dist", -1);
  unsigned long nowMs = millis();
  portENTER_CRITICAL(&g_lampMux);
  leftLamp = nl;
  straightLamp = ns;
  g_dist = nd;
  g_lastFrameMs = nowMs;
  portEXIT_CRITICAL(&g_lampMux);
}

static void servicePendingTflFrame(unsigned long now) {
  bool has;
  unsigned long lastAt, firstAt;
  portENTER_CRITICAL(&g_frameMux);
  has = g_pendingValid;
  lastAt = g_pendingAt;
  firstAt = g_pendingFirstAt;
  portEXIT_CRITICAL(&g_frameMux);
  if (!has) return;
  bool quiet = (now - lastAt >= 80);
  bool waitedTooLong = (now - firstAt >= 300);
  if (!quiet && !waitedTooLong) return;

  char buf[512];
  size_t len;
  portENTER_CRITICAL(&g_frameMux);
  if (!g_pendingValid) { portEXIT_CRITICAL(&g_frameMux); return; }
  len = g_pendingLen;
  memcpy(buf, g_pendingTfl, len);
  buf[len] = 0;
  g_pendingValid = false;
  g_pendingLen = 0;
  portEXIT_CRITICAL(&g_frameMux);
  parseFrame(String(buf));
}

static uint16_t lampColor(int st) {
  if (st == 1) return colRed();
  if (st == 2) return colGreen();
  if (st == 3 || st == 4) return colYellow();
  return colDimGray();
}

static bool lampVisible(const Lamp &l, unsigned long base) {
  if (l.state == 0) return false;
  if (l.state == 4) return (millis() / YELLOW_FLASH_MS) % 2 == 0;
  if (l.sec >= 1 && l.sec <= 3)
    return (millis() - base) % BLINK_PERIOD_MS < BLINK_ON_MS;
  return true;
}

// ---------- 绘图 ----------
static void drawLeftArrow(int x, int y, uint16_t c) {
  // L 形左转箭头：中心线圆弧弯头（半径18、线宽20），内外圆滑过渡，无黑洞
  const int W = 20, HW = W / 2, RC = 18;
  const int cxv = x + 6;          // 竖杆中心线 x = 86
  const int yh  = y - 4;          // 横杆中心线 y = 68
  const int Cx  = cxv - RC;       // 弯头圆心 x = 68
  const int Cy  = yh + RC;        // 弯头圆心 y = 86
  const int yBot = y + 54;        // 竖杆底端 y = 126
  const int armL = x - 24;        // 横杆左端 x = 56

  // 竖杆直段
  tft.fillRect(cxv - HW, Cy, W, yBot - Cy, c);
  // 横杆直段
  tft.fillRect(armL, yh - HW, Cx - armL, W, c);
  // 弯头：沿 1/4 圆弧等距叠圆，形成圆滑拐角
  for (int a = 0; a <= 90; a += 3) {
    float rad = (float)a * 3.14159265f / 180.0f;
    int px = (int)lroundf((float)Cx + (float)RC * cosf(rad));
    int py = (int)lroundf((float)Cy - (float)RC * sinf(rad));
    tft.fillCircle(px, py, HW, c);
  }
  // 左侧三角箭头（干净尖角，不叠加圆球）
  int ax = x - 50, ay = y - 4;                  // 箭头尖 (30,68)
  int bx = x - 22, by1 = y - 28, by2 = y + 16;  // 底边 (58,44)/(58,88)
  tft.fillTriangle(ax, ay, bx, by1, bx, by2, c);
}

static void drawStraightArrow(int x, int y, uint16_t c) {
  // 直行箭头：竖杆和箭头整体放大，干净尖角（不加角球）
  const int SW = 20;
  tft.fillRect(x - SW / 2, y - 12, SW, 64, c);       // 竖杆 20 宽，y 62..126，底部平直无圆弧
  int ay = y - 44, bx = x - 26, by = y - 10;         // 尖 (160,30)，底 (134,64)/(186,64)
  tft.fillTriangle(x, ay, bx, by, x + 26, by, c);
}

// 红绿灯页底部：只显示距离（大号白字、居中），不显示温湿度
static void drawTrafficBottom(int dist) {
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  char dbuf[12];
  if (dist >= 0) snprintf(dbuf, sizeof(dbuf), "%dm", dist);
  else           snprintf(dbuf, sizeof(dbuf), "--m");
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextColor(COL_WHITE, COL_BLACK);
  tft.drawString(dbuf, 120, 208);
}

// 左转箭头单独绘制（分居两边的原布局）
static void drawLeftArrowPart(uint16_t c) { drawLeftArrow(80, 72, c); }
// 直行箭头单独绘制（分居两边的原布局）
static void drawRightArrowPart(uint16_t c) { drawStraightArrow(160, 74, c); }
// 单个信号灯时居中绘制：直行箭头中心线 x=120；左转箭头整体右移 57px，视觉中心也在 x=120
static void drawLeftArrowCenterPart(uint16_t c) { drawLeftArrow(137, 72, c); }
static void drawStraightArrowCenterPart(uint16_t c) { drawStraightArrow(120, 74, c); }

static void drawLaneCountdown(int cx, const Lamp &l, uint16_t c) {
  char buf[8];
  if (l.sec >= 0) snprintf(buf, sizeof(buf), "%02d", l.sec);
  else            snprintf(buf, sizeof(buf), "--");
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setTextColor(c, COL_BLACK);
  tft.drawString(buf, cx, 160);
}

// 局部刷新用：各区域互不重叠，只用黑底清掉自己那块
static void clearLeftArrowArea()   { tft.fillRect(26, 40, 76, 90, COL_BLACK); }
static void clearRightArrowArea()  { tft.fillRect(130, 26, 60, 106, COL_BLACK); }
static void clearLeftNumArea()     { tft.fillRect(24, 132, 84, 54, COL_BLACK); }
static void clearRightNumArea()    { tft.fillRect(114, 132, 108, 54, COL_BLACK); }
static void clearCenterArrowArea() { tft.fillRect(76, 26, 88, 106, COL_BLACK); }
static void clearCenterNumArea()   { tft.fillRect(76, 132, 88, 54, COL_BLACK); }
static void clearDistanceArea()    { tft.fillRect(40, 186, 160, 50, COL_BLACK); }

static void drawLeftLaneAll(const Lamp &l, uint16_t lc, bool visible) {
  if (!visible) return;
  drawLeftArrowPart(lc);
  drawLaneCountdown(66, l, lc);
}
static void drawRightLaneAll(const Lamp &l, uint16_t sc, bool visible) {
  if (!visible) return;
  drawRightArrowPart(sc);
  drawLaneCountdown(162, l, sc);
}
static void drawLeftCenterAll(const Lamp &l, uint16_t lc, bool visible) {
  if (!visible) return;
  drawLeftArrowCenterPart(lc);
  drawLaneCountdown(120, l, lc);
}
static void drawStraightCenterAll(const Lamp &l, uint16_t sc, bool visible) {
  if (!visible) return;
  drawStraightArrowCenterPart(sc);
  drawLaneCountdown(120, l, sc);
}

// 信号灯布局：
//   LANE_STRAIGHT_ONLY —— 只收到直行灯：直行箭头和倒计时居中在 x=120
//   LANE_LEFT_ONLY     —— 只收到左转灯：左转箭头和倒计时同样居中
//   LANE_BOTH          —— 左转 + 直行都有：左转在左（x≈66），直行在右（x≈162）
enum LaneLayout : uint8_t { LANE_NONE = 0, LANE_LEFT_ONLY, LANE_STRAIGHT_ONLY, LANE_BOTH };
static LaneLayout currentLaneLayout(const Lamp &l, const Lamp &r) {
  bool hasLeft = (l.state != 0);
  bool hasStraight = (r.state != 0);
  if (hasLeft && hasStraight) return LANE_BOTH;
  if (hasStraight) return LANE_STRAIGHT_ONLY;
  if (hasLeft) return LANE_LEFT_ONLY;
  return LANE_NONE;
}

// 红绿灯页：整帧只使用同一份 LampSnapshot，箭头、数字、距离的颜色和数值
// 全部来自这份快照；灯色一变就整屏重绘，彻底避免箭头与倒计时颜色不同步。
static void renderTraffic(bool full, const LampSnapshot &snap) {
  static bool cInited = false;
  static bool lastLv = false, lastRv = false;
  static int lastLs = -1, lastRs = -1;
  static int lastLsec = -999, lastRsec = -999;
  static int lastDist = -999;
  static LaneLayout lastLayout = LANE_NONE;

  const Lamp &l = snap.left;
  const Lamp &r = snap.straight;
  bool lv = lampVisible(l, g_leftBlinkBase);
  bool rv = lampVisible(r, g_straightBlinkBase);
  uint16_t lc = lampColor(l.state);
  uint16_t sc = lampColor(r.state);
  LaneLayout layout = currentLaneLayout(l, r);
  bool layoutChanged = (layout != lastLayout);
  bool lampStateChanged = (l.state != lastLs) || (r.state != lastRs);
  bool doFull = full || !cInited || layoutChanged || lampStateChanged;

  if (doFull) {
    tft.fillScreen(COL_BLACK);
    if (layout == LANE_BOTH) {
      drawLeftLaneAll(l, lc, lv);
      drawRightLaneAll(r, sc, rv);
    } else if (layout == LANE_STRAIGHT_ONLY) {
      drawStraightCenterAll(r, sc, rv);
    } else if (layout == LANE_LEFT_ONLY) {
      drawLeftCenterAll(l, lc, lv);
    }
    drawTrafficBottom(snap.dist);
  } else if (cInited) {
    if (layout == LANE_BOTH) {
      bool lvChg = (lv != lastLv);
      bool lsChg = (l.state != lastLs);
      bool lsecChg = (l.sec != lastLsec);
      if (lvChg || lsChg) {
        clearLeftArrowArea();
        clearLeftNumArea();
        drawLeftLaneAll(l, lc, lv);
      } else if (lv) {
        if (lsecChg) { clearLeftNumArea(); drawLaneCountdown(66, l, lc); }
      }

      bool rvChg = (rv != lastRv);
      bool rsChg = (r.state != lastRs);
      bool rsecChg = (r.sec != lastRsec);
      if (rvChg || rsChg) {
        clearRightArrowArea();
        clearRightNumArea();
        drawRightLaneAll(r, sc, rv);
      } else if (rv) {
        if (rsecChg) { clearRightNumArea(); drawLaneCountdown(162, r, sc); }
      }
    } else if (layout == LANE_STRAIGHT_ONLY) {
      bool rvChg = (rv != lastRv);
      bool rsChg = (r.state != lastRs);
      bool rsecChg = (r.sec != lastRsec);
      if (rvChg || rsChg) {
        clearCenterArrowArea();
        clearCenterNumArea();
        drawStraightCenterAll(r, sc, rv);
      } else if (rv) {
        if (rsecChg) { clearCenterNumArea(); drawLaneCountdown(120, r, sc); }
      }
    } else if (layout == LANE_LEFT_ONLY) {
      bool lvChg = (lv != lastLv);
      bool lsChg = (l.state != lastLs);
      bool lsecChg = (l.sec != lastLsec);
      if (lvChg || lsChg) {
        clearCenterArrowArea();
        clearCenterNumArea();
        drawLeftCenterAll(l, lc, lv);
      } else if (lv) {
        if (lsecChg) { clearCenterNumArea(); drawLaneCountdown(120, l, lc); }
      }
    }

    if (snap.dist != lastDist) {
      clearDistanceArea();
      drawTrafficBottom(snap.dist);
    }
  }

  cInited = true;
  lastLv = lv; lastRv = rv;
  lastLs = l.state; lastRs = r.state;
  lastLsec = l.sec; lastRsec = r.sec;
  lastDist = snap.dist;
  lastLayout = layout;
}

static void resetTrafficDrawCache() {
  g_lastLeftSec = -99;
  g_lastStraightSec = -99;
}

// 温度颜色分级：冷蓝 -> 凉青 -> 舒适绿 -> 热橙 -> 高温红
static uint16_t tempColor(float t) {
  if (isnan(t))                return COL_CYAN;
  if (t < 10.0f)               return tft.color565(0, 128, 255);
  if (t < 20.0f)               return tft.color565(0, 255, 255);
  if (t < 27.0f)               return tft.color565(0, 255, 0);
  if (t < 33.0f)               return tft.color565(255, 160, 0);
  return tft.color565(255, 0, 0);
}

// 湿度颜色分级：干燥橙 -> 偏干黄 -> 舒适绿 -> 偏湿青 -> 潮湿蓝
static uint16_t humiColor(float h) {
  if (isnan(h))                 return COL_CYAN;
  if (h < 30.0f)                return tft.color565(255, 140, 0);    // <30%  干燥 橙
  if (h < 40.0f)                return tft.color565(255, 220, 0);    // 30-39% 偏干 黄
  if (h <= 65.0f)               return tft.color565(0, 255, 0);      // 40-65% 舒适 绿
  if (h <= 79.0f)               return tft.color565(0, 220, 255);    // 66-79% 偏湿 青
  return tft.color565(80, 120, 255);                                  // >=80% 潮湿 蓝
}

// 画一个水滴图标（纯图形扫描线绘制，不依赖 emoji 字体）
// 轮廓：上方两条切线收尖 + 下方圆弧饱满的水滴，固定水蓝色，不跟随湿度变色。
static void drawWaterDrop(int x, int y, int w, int h, uint16_t color) {
  const float R  = w * 0.5f;
  const float cx = x + R;
  const float cy = y + (h - R);
  const float d  = h - R;
  const float tangentY = cy - (R * R) / d;
  const float coneK = R / sqrtf(d * d - R * R);

  for (int py = y; py < y + h; ++py) {
    float hw = 0.0f;
    if (py <= tangentY) {
      hw = (py - y) * coneK;
    } else {
      float dy = py - cy;
      if (fabsf(dy) <= R) hw = sqrtf(R * R - dy * dy);
    }
    if (hw < 0.35f) continue;
    int x0 = (int)lroundf(cx - hw);
    int x1 = (int)lroundf(cx + hw);
    if (x1 >= x0) tft.fillRect(x0, py, x1 - x0 + 1, 1, color);
  }
  int hr = (w >= 18) ? 2 : 1;
  tft.fillCircle((int)(cx - R * 0.38f), (int)(cy - R * 0.15f), hr, COL_WHITE);
}

// 按字符实际宽度排版：数字统一用 "0" 的固定格宽（保证 0-9 互换时位置不跳），
// 小数点和 % 用各自实际宽度（% 本身很宽，不能拿来当所有数字的格宽，否则整行会被撑出圆屏）。
static int noSignalCharWidth(char c) {
  char b[2] = {c, 0};
  int w = (int)tft.textWidth(b);
  if (c >= '0' && c <= '9') {
    int w0 = (int)tft.textWidth("0");
    if (w0 > w) w = w0;
  }
  return w > 0 ? w : 24;
}

static int noSignalStringLayout(const char* s, int* xs, int* ws) {
  int n = (int)strlen(s);
  int cur = 0;
  for (int i = 0; i < n; ++i) {
    int w = noSignalCharWidth(s[i]);
    if (xs) xs[i] = cur;
    if (ws) ws[i] = w;
    cur += w;
  }
  return cur;
}

static void noSignalDrawChar(char c, int x, int w, int y, uint16_t color) {
  char b[2] = {c, 0};
  tft.setTextColor(color, COL_BLACK);
  tft.drawString(b, x + w / 2, y);
}

static void drawNoSignalValues(bool force) {
  static int lastTq = -9999, lastHq = -9999;
  static int8_t lastOk = -1;

  int tq = isnan(g_temp) ? -999 : (int)lroundf(g_temp * 10.0f);
  int hq = isnan(g_humi) ? -999 : (int)lroundf(g_humi * 10.0f);
  int8_t okNow = g_dhtOk ? 1 : 0;
  if (!force && okNow == lastOk && tq == lastTq && hq == lastHq) return;
  lastOk = okNow; lastTq = tq; lastHq = hq;

  // 每次刷新整块温湿度区域：大号数字 + 小号单位的混排，整块重绘最稳，不会残留旧字形
  tft.setTextSize(1.0f);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.fillRect(12, 76, 216, 130, COL_BLACK);

  if (!g_dhtOk) {
    tft.setFont(&lgfx::fonts::FreeSansBold18pt7b);
    tft.setTextColor(colYellow(), COL_BLACK);
    tft.drawString("Sensor Err", 120, 136);
    tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
    tft.setTextSize(1.0f);
    return;
  }

  uint16_t tc = tempColor(g_temp);
  uint16_t hc = humiColor(g_humi);
  char tbuf[16], hbuf[16];
  // 数字与单位分开：数字 24pt 放大 1.2 倍，单位 C / % 用 12pt 小字
  if (isnan(g_temp)) snprintf(tbuf, sizeof(tbuf), "--.-");
  else               snprintf(tbuf, sizeof(tbuf), "%04.1f", g_temp);
  if (isnan(g_humi)) snprintf(hbuf, sizeof(hbuf), "--.-");
  else               snprintf(hbuf, sizeof(hbuf), "%04.1f", g_humi);

  const float NUM_SCALE = 1.20f;
  const int TY = 101, HY = 159;              // 整体上移并居中
  const int GAP_UNIT = 3;
  const int RING_D = 6;                      // 度符号小圆环直径
  const int DROP_W = 14, DROP_H = 22, DROP_GAP = 5;
  const uint16_t C_WATER = tft.color565(0, 170, 255);

  // ---------- 温度行 ----------
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextSize(NUM_SCALE);
  int txs[16], tws[16];
  int tnw = noSignalStringLayout(tbuf, txs, tws);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextSize(1.0f);
  int cw = (int)tft.textWidth("C");
  int totalW = tnw + GAP_UNIT + RING_D + 2 + cw;
  int tLeft = 120 - totalW / 2;
  if (tLeft < 18) tLeft = 18;

  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextSize(NUM_SCALE);
  tft.setTextColor(tc, COL_BLACK);
  int tn = (int)strlen(tbuf);
  for (int i = 0; i < tn; ++i) {
    noSignalDrawChar(tbuf[i], tLeft + txs[i], tws[i], TY, tc);
  }
  int ringCx = tLeft + tnw + GAP_UNIT + RING_D / 2;
  int ringCy = TY - 16;
  tft.fillCircle(ringCx, ringCy, 3, tc);
  tft.fillCircle(ringCx, ringCy, 1, COL_BLACK);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextSize(1.0f);
  tft.setTextColor(tc, COL_BLACK);
  tft.drawString("C", tLeft + tnw + GAP_UNIT + RING_D + 2 + cw / 2, TY + 13);

  // ---------- 湿度行 ----------
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextSize(NUM_SCALE);
  int hxs[16], hws[16];
  int hnw = noSignalStringLayout(hbuf, hxs, hws);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextSize(1.0f);
  int pw = (int)tft.textWidth("%");
  int htotalW = hnw + GAP_UNIT + pw;
  int hLeft = 120 - htotalW / 2;
  const int minHLeft = DROP_W + DROP_GAP + 4;
  if (hLeft < minHLeft) hLeft = minHLeft;

  drawWaterDrop(hLeft - DROP_GAP - DROP_W, HY - DROP_H / 2, DROP_W, DROP_H, C_WATER);
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextSize(NUM_SCALE);
  tft.setTextColor(hc, COL_BLACK);
  int hn = (int)strlen(hbuf);
  for (int i = 0; i < hn; ++i) {
    noSignalDrawChar(hbuf[i], hLeft + hxs[i], hws[i], HY, hc);
  }
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextSize(1.0f);
  tft.setTextColor(hc, COL_BLACK);
  tft.drawString("%", hLeft + hnw + GAP_UNIT + pw / 2, HY + 13);

  // 恢复默认字体/比例，避免影响后续其他界面绘制
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextSize(1.0f);
}

// 画粗线（多条 1px 线叠出厚度）
static void drawThickLine(int x0, int y0, int x1, int y1, int th, uint16_t color) {
  int half = th / 2;
  for (int i = -half; i <= half; ++i) {
    tft.drawLine(x0 + i, y0, x1 + i, y1, color);
    tft.drawLine(x0, y0 + i, x1, y1 + i, color);
  }
}

// 顶部蓝牙状态图标（矢量绘制，不依赖中文字体）：
//   蓝牙已连接   -> 亮蓝色蓝牙符号
//   蓝牙未连接   -> 灰色蓝牙符号 + 红色斜杠
static void drawBleStateIcon(bool connected, int cx = 120, int cy = 50) {
  const uint16_t C_BT_ON  = tft.color565(0, 190, 255);   // 已连接：亮蓝牙蓝
  const uint16_t C_BT_OFF = tft.color565(120, 120, 120); // 未连接：灰色
  const uint16_t C_OFF    = tft.color565(255, 60, 60);   // 断开：红色斜杠
  const uint16_t C_BT = connected ? C_BT_ON : C_BT_OFF;
  const int S = 15, W = 10;                              // 半高 15，半宽 10

  // 蓝牙符文：竖线 + 上/下两个三角折线
  drawThickLine(cx, cy - S, cx, cy + S, 2, C_BT);
  drawThickLine(cx, cy - S, cx + W, cy - S / 3, 2, C_BT);
  drawThickLine(cx + W, cy - S / 3, cx - W, cy + S / 3 + 2, 2, C_BT);
  drawThickLine(cx, cy + S, cx + W, cy + S / 3, 2, C_BT);
  drawThickLine(cx + W, cy + S / 3, cx - W, cy - S / 3 - 2, 2, C_BT);

  if (!connected) {
    // 红色斜杠：表示蓝牙未连接
    drawThickLine(cx - 17, cy - 16, cx + 17, cy + 16, 3, C_OFF);
  }
}

static void drawNoSignal(bool full) {
  if (full) {
    tft.fillScreen(COL_BLACK);
    // 顶部状态图标：根据蓝牙是否连接显示两种状态
    drawBleStateIcon(g_bleConnected, 120, 50);
  }
  drawNoSignalValues(full);
}

// ---------- 电子相册绘制（移植自高德桥接固件） ----------
static inline uint16_t photoRd16(const uint8_t* p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void photoPushRun(int x, int y, int n, const uint8_t* src) {
  if (n <= 0 || y < 0 || y >= LCD_H) return;
  if (x < 0 || x >= LCD_W) return;
  if (x + n > LCD_W) n = LCD_W - x;
  if (n > kPhotoChunkPixels) n = kPhotoChunkPixels;
  for (int i = 0; i < n; ++i) {
    g_photoLine[i] = (uint16_t)((uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8));
  }
  tft.pushImage(x, y, n, 1, g_photoLine, true);
}

static void photoFeed(const uint8_t* pkt, uint16_t len) {
  if (pkt == nullptr || len < 14) return;
  if (pkt[0] != 'N' || pkt[1] != 'P') return;
  if (pkt[2] != 1 || pkt[3] != 0x20) return;  // 只认 ver=1,type=0x20 相册包

  uint16_t w     = photoRd16(pkt + 4);
  uint16_t h     = photoRd16(pkt + 6);
  uint16_t seq   = photoRd16(pkt + 8);
  uint16_t total = photoRd16(pkt + 10);
  uint16_t plen  = photoRd16(pkt + 12);

  if ((uint32_t)len < 14u + plen) return;
  if (w == 0 || h == 0 || w > LCD_W || h > LCD_H) return;
  if (total == 0 || plen == 0) return;

  if (seq == 0) {
    g_photoW = w; g_photoH = h; g_photoTotal = total; g_photoGot = 0;
    g_photoBusy = true;
    g_photoLastMs = millis();
    tft.setSwapBytes(true);
    tft.fillScreen(0x0000);
    Serial.printf("[PHOTO] start %ux%u %u chunk(s)\n", w, h, total);
  }
  if (!g_photoBusy) return;
  if (w != g_photoW || h != g_photoH) return;

  const uint32_t totalPx = (uint32_t)g_photoW * g_photoH;
  uint32_t pixOff = (uint32_t)seq * kPhotoChunkPixels;
  if (pixOff >= totalPx) return;

  int npx = plen / 2;
  if (pixOff + (uint32_t)npx > totalPx) npx = (int)(totalPx - pixOff);

  int done = 0;
  while (done < npx) {
    const uint32_t pos = pixOff + (uint32_t)done;
    const int y = (int)(pos / g_photoW);
    const int x = (int)(pos % g_photoW);
    int run = (int)g_photoW - x;
    if (run > npx - done) run = npx - done;
    photoPushRun(x, y, run, pkt + 14 + done * 2);
    done += run;
  }
  g_photoGot++;
  g_photoLastMs = millis();
  if (seq == (uint16_t)(total - 1)) {
    g_photoBusy = false;
    g_albumPhotoShown = true;
    Serial.printf("[PHOTO] done %ux%u %u/%u chunks\n", w, h, g_photoGot, total);
  }
}

static void photoPump() {
  while (true) {
    portENTER_CRITICAL(&g_binMux);
    if (g_binTail == g_binHead) { portEXIT_CRITICAL(&g_binMux); break; }
    uint16_t len = g_binQ[g_binTail].len;
    uint8_t buf[kBinMax];
    memcpy(buf, g_binQ[g_binTail].data, len);
    g_binTail = (uint8_t)((g_binTail + 1) % kBinSlots);
    portEXIT_CRITICAL(&g_binMux);
    if (len >= 2 && buf[0] == 'N' && buf[1] == 'P') photoFeed(buf, len);
  }
}

// ---------- BLE OTA ----------
static bool g_otaActive = false;
static uint32_t g_otaTotal = 0;
static uint32_t g_otaRecv = 0;
static uint32_t g_otaExpectedCrc = 0;
static uint32_t g_otaCrc = 0;
static unsigned long g_otaRebootAt = 0;
static BLECharacteristic *g_otaCtrlChar = nullptr;
static uint8_t g_otaBuf[4096];           // OTA 写缓存：攒满再落 Flash，减少擦写次数、提高速度
static size_t g_otaBufLen = 0;

static bool otaFlushBuf() {
  if (g_otaBufLen == 0) return true;
  size_t n = Update.write(g_otaBuf, g_otaBufLen);
  bool ok = (n == g_otaBufLen);
  g_otaBufLen = 0;
  return ok;
}

static uint32_t otaCrc32Update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  while (len--) {
    crc ^= *data++;
    for (int i = 0; i < 8; ++i)
      crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)(-(int32_t)(crc & 1U)));
  }
  return ~crc;
}

static void otaNotify(uint8_t type, uint8_t status, uint32_t a = 0, uint32_t b = 0) {
  if (!g_otaCtrlChar) return;
  uint8_t buf[10];
  buf[0] = type;
  buf[1] = status;
  buf[2] = (uint8_t)(a); buf[3] = (uint8_t)(a >> 8);
  buf[4] = (uint8_t)(a >> 16); buf[5] = (uint8_t)(a >> 24);
  buf[6] = (uint8_t)(b); buf[7] = (uint8_t)(b >> 8);
  buf[8] = (uint8_t)(b >> 16); buf[9] = (uint8_t)(b >> 24);
  g_otaCtrlChar->setValue(buf, 10);
  g_otaCtrlChar->notify();
  Serial.printf("[OTA] notify type=%02X status=%u a=%lu b=%lu\n", type, status, (unsigned long)a, (unsigned long)b);
}

static void otaFail(uint8_t code) {
  Update.abort();
  g_otaActive = false;
  otaNotify(0x83, code, g_otaRecv, g_otaTotal);
  Serial.printf("[OTA] FAIL code=%u recv=%lu total=%lu\n", code, (unsigned long)g_otaRecv, (unsigned long)g_otaTotal);
}

class OtaCtrlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    std::string v = pChar->getValue();
    if (v.empty()) return;
    const uint8_t *d = (const uint8_t *)v.data();
    size_t n = v.size();
    uint8_t cmd = d[0];

    if (cmd == 0x01) {                       // START: 01 + total(4 LE) + crc32(4 LE)
      if (n < 9) { otaNotify(0x83, 1, 0, 0); return; }
      if (g_otaActive) { otaNotify(0x83, 2, g_otaRecv, g_otaTotal); return; }
      uint32_t total = (uint32_t)d[1] | ((uint32_t)d[2] << 8) | ((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 24);
      uint32_t crc   = (uint32_t)d[5] | ((uint32_t)d[6] << 8) | ((uint32_t)d[7] << 16) | ((uint32_t)d[8] << 24);
      if (total < 1024 || total > OTA_SLOT_MAX_SIZE) { otaNotify(0x83, 3, total, OTA_SLOT_MAX_SIZE); return; }
      g_otaTotal = total;
      g_otaExpectedCrc = crc;
      g_otaRecv = 0;
      g_otaCrc = 0;
      g_otaRebootAt = 0;
      g_otaBufLen = 0;
      if (!Update.begin(total, U_FLASH)) {
        g_otaActive = false;
        otaNotify(0x83, 4, Update.getError(), total);
        Serial.printf("[OTA] Update.begin failed err=%u\n", Update.getError());
        return;
      }
      g_otaActive = true;
      Serial.printf("[OTA] START total=%lu crc=%08lX\n", (unsigned long)total, (unsigned long)crc);
      otaNotify(0x81, 0, total, OTA_SLOT_MAX_SIZE);
    } else if (cmd == 0x02) {                // END
      if (!g_otaActive) { otaNotify(0x83, 5, g_otaRecv, g_otaTotal); return; }
      if (!otaFlushBuf()) { otaFail(12); return; }
      if (g_otaRecv != g_otaTotal) { otaFail(6); return; }
      if (g_otaCrc != g_otaExpectedCrc) { otaFail(7); return; }
      if (!Update.end(true)) {
        Serial.printf("[OTA] Update.end failed err=%u\n", Update.getError());
        otaFail(8); return;
      }
      g_otaActive = false;
      Serial.println("[OTA] SUCCESS, reboot in 1.2s");
      otaNotify(0x82, 0, g_otaRecv, g_otaCrc);
      g_otaRebootAt = millis() + 1200;
    } else if (cmd == 0x03) {                // ABORT
      Update.abort();
      g_otaActive = false;
      g_otaBufLen = 0;
      g_otaRecv = 0; g_otaTotal = 0;
      otaNotify(0x84, 0, 0, 0);
      Serial.println("[OTA] ABORT");
    } else if (cmd == 0x04) {                // STATUS
      otaNotify(0x84, g_otaActive ? 1 : 0, g_otaRecv, g_otaTotal);
    }
  }
};

class OtaDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    std::string v = pChar->getValue();
    if (v.size() <= 4) return;
    if (!g_otaActive) { otaNotify(0x83, 9, 0, 0); return; }
    const uint8_t *d = (const uint8_t *)v.data();
    uint32_t off = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    size_t len = v.size() - 4;
    if (off != g_otaRecv) { otaNotify(0x83, 10, g_otaRecv, off); return; }
    if (g_otaRecv + len > g_otaTotal) { otaFail(11); return; }
    g_otaCrc = otaCrc32Update(g_otaCrc, d + 4, len);
    size_t pos = 0;
    const uint8_t *src = d + 4;
    while (pos < len) {
      size_t space = sizeof(g_otaBuf) - g_otaBufLen;
      size_t take = (len - pos < space) ? (len - pos) : space;
      memcpy(g_otaBuf + g_otaBufLen, src + pos, take);
      g_otaBufLen += take;
      pos += take;
      if (g_otaBufLen == sizeof(g_otaBuf)) {
        if (!otaFlushBuf()) { otaFail(12); return; }
      }
    }
    g_otaRecv += len;
  }
};

// ---------- BLE ----------
// FFE2 相册图片写入回调：只把数据拷进环形队列，解析/绘制全部放到 loop 中
class PhotoWriteCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    const uint8_t* p = pChar->getData();
    size_t len = (p == nullptr) ? 0 : pChar->getLength();
    if (len == 0 || len > kBinMax) return;
    portENTER_CRITICAL(&g_binMux);
    uint8_t next = (uint8_t)((g_binHead + 1) % kBinSlots);
    if (next != g_binTail) {
      memcpy(g_binQ[g_binHead].data, p, len);
      g_binQ[g_binHead].len = (uint16_t)len;
      g_binHead = next;
    }
    portEXIT_CRITICAL(&g_binMux);
  }
};
static PhotoWriteCb g_photoCb;

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    std::string raw = pChar->getValue();
    for (size_t i = 0; i < raw.size(); ++i) {
      char ch = raw[i];
      if (ch == '\n' || ch == '\r') {
        if (g_rxBuf.length() > 0) {
          if (g_rxBuf.indexOf("\"tfl\"") >= 0) queueTflFrame(g_rxBuf);
          else parseFrame(g_rxBuf);
          g_rxBuf = "";
        }
      } else if (g_rxBuf.length() == 0 && ch != '{') {
        // 忽略旧相册/二进制通道的杂数据
        continue;
      } else {
        g_rxBuf += ch;
        if (ch == '}') {
          if (g_rxBuf.indexOf("\"tfl\"") >= 0) queueTflFrame(g_rxBuf);
          else parseFrame(g_rxBuf);
          g_rxBuf = "";
        }
        else if (g_rxBuf.length() > 512) g_rxBuf = "";
      }
    }
  }
};

class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    g_bleConnected = true;
    Serial.println("BLE connected");
  }
  void onConnect(BLEServer* server, esp_ble_gatts_cb_param_t *param) override {
    if (param) server->updateConnParams(param->connect.remote_bda, 6, 12, 0, 400);
  }
  void onDisconnect(BLEServer*) override {
    if (g_otaActive && g_otaRebootAt == 0) {
      Update.abort();
      g_otaActive = false;
      g_otaBufLen = 0;
      g_otaRecv = 0;
      g_otaTotal = 0;
      Serial.println("[OTA] disconnected -> aborted");
    }
    g_bleConnected = false;
    portENTER_CRITICAL(&g_lampMux);
    g_lastFrameMs = 0;
    portEXIT_CRITICAL(&g_lampMux);
    clearPendingTflFrame();
    g_rxBuf = "";
    buzzStop();
    g_needAdv = true;
    g_disconnectedAt = millis();
    Serial.println("BLE disconnected");
  }
};

void setup() {
  Serial.begin(115200);
  delay(200);

  // 蓝牙最先起广播：蜂鸣器 / 屏幕任何一步初始化卡住，都不影响被搜到和连接
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(517);   // 关键：App 的单帧 JSON 超过 20 字节，MTU 不放大写入会失败
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCallbacks());

  BLEService *svc = server->createService(NUS_SERVICE_UUID);

  BLECharacteristic *rx = svc->createCharacteristic(
      NUS_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  rx->setCallbacks(new RxCallbacks());

  BLECharacteristic *tx = svc->createCharacteristic(
      NUS_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  tx->addDescriptor(new BLE2902());

  svc->start();

  // 兼容旧款 FFE0/FFE1 写通道，避免部分车机 App 只识别 FFE0 服务
  BLEService *legacy = server->createService(LEGACY_SERVICE_UUID);
  BLECharacteristic *legacyRx = legacy->createCharacteristic(
      LEGACY_RX_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  legacyRx->setCallbacks(new RxCallbacks());
  // FFE2：电子相册图片分块通道（与高德固件一致）
  BLECharacteristic *photoChar = legacy->createCharacteristic(
      LEGACY_PHOTO_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  photoChar->setCallbacks(&g_photoCb);
  legacy->start();

  // OTA 专用服务：控制命令 0x01/0x02/0x03/0x04 + 数据流写特征
  BLEService *otaSvc = server->createService(OTA_SERVICE_UUID);
  BLECharacteristic *otaCtrl = otaSvc->createCharacteristic(
      OTA_CTRL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  otaCtrl->setCallbacks(new OtaCtrlCallbacks());
  otaCtrl->addDescriptor(new BLE2902());
  BLECharacteristic *otaData = otaSvc->createCharacteristic(
      OTA_DATA_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  otaData->setCallbacks(new OtaDataCallbacks());
  otaSvc->start();
  g_otaCtrlChar = otaCtrl;

  // 传统 BLE 广播包上限 31 字节：不要把 128 位服务 UUID 塞进广播数据
  // （Arduino BLE 库会把 addServiceUUID 的每个 UUID 都按 16 字节展开，
  //  NUS + FFE0 两枚就是 32 字节，配置广播会失败且失败被静默吞掉）。
  // 直接把设备名放进主广播包：Flags(3) + Complete Local Name(9) = 12 字节，
  // 不依赖扫描响应，手机被动/主动扫描都能直接看到 TflLamp。
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  BLEAdvertisementData advData;
  advData.setFlags(ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT);
  advData.setName(BLE_DEVICE_NAME);
  adv->setAdvertisementData(advData);
  BLEAdvertisementData scanRespData;
  scanRespData.setName(BLE_DEVICE_NAME);
  adv->setScanResponseData(scanRespData);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.println("BLE advertising started: TflLamp");

  // 以下外设在广播之后初始化
  buzzInit();
  buzzStop();
#if BUZZ_MODE != 0
  // 上电自检：短促响一声，用来确认蜂鸣器硬件和 GPIO20 接线是否正常
  buzzTone(BUZZ_FREQ);
  delay(250);
  buzzStop();
#endif

  // 语音模块输出脚初始化（蜂鸣器保留，可不接）
  voiceInit();

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(COL_BLACK);
}

void loop() {
  unsigned long now = millis();

  // OTA 收完并校验通过：留时间把成功通知发给手机，然后重启进新固件
  if (g_otaRebootAt != 0 && (long)(now - g_otaRebootAt) >= 0) {
    delay(100);
    ESP.restart();
  }
  // OTA 进行中：屏幕/蜂鸣器/语音保持安静，避免占用 SPI 和 Flash，把时间让给 BLE 写固件
  if (g_otaActive || g_otaRebootAt != 0) {
    buzzStop();
    delay(5);
    return;
  }

  if (g_needAdv && now - g_disconnectedAt >= 500) {
    g_needAdv = false;
    BLEDevice::startAdvertising();
  }

  // 串口（USB CDC）也接收同样的 tfl JSON，与蓝牙共用解析
  static String g_serBuf;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (g_serBuf.length() > 0) { parseFrame(g_serBuf); g_serBuf = ""; }
    } else {
      g_serBuf += ch;
      if (ch == '}') { parseFrame(g_serBuf); g_serBuf = ""; }
      else if (g_serBuf.length() > 512) g_serBuf = "";
    }
  }
  servicePendingTflFrame(millis());

  // 电子相册模式：只消化 FFE2 队列并流式写屏，不刷新红绿灯/温湿度/蜂鸣器
  static bool albumActiveLast = false;
  if (g_albumMode) {
    albumActiveLast = true;
    if (g_albumClearPending) {
      g_albumClearPending = false;
      tft.setSwapBytes(true);
      tft.fillScreen(0x0000);
      g_albumPhotoShown = true;
    }
    photoPump();
    if (!g_albumPhotoShown && !g_photoBusy) {
      tft.fillScreen(0x0000);
      g_albumPhotoShown = true;
    }
    buzzStop();
    handleVoice(false);
    delay(10);
    return;
  }
  if (albumActiveLast) {
    albumActiveLast = false;
    g_forceFullRedraw = true;
    tft.setSwapBytes(false);
    resetTrafficDrawCache();
  }

  // 每轮先取一份原子快照；判断是否无信号、闪烁计时和整帧绘制都用它，
  // 避免 BLE 回调在绘制中途改灯态导致箭头与数字颜色/数值来自不同帧。
  LampSnapshot snap = takeLampSnapshot();
  bool noSignal = (snap.lastFrameMs == 0) ||
                  (now - snap.lastFrameMs > FRAME_TIMEOUT_MS) ||
                  (snap.left.state == 0 && snap.straight.state == 0);

  // 红绿灯界面期间不读 DHT20；只有进入无信号(断开)页面后才开始读温湿度
  static bool dhtInited = false;
  if (noSignal) {
    if (!dhtInited) {
      Wire.begin(PIN_SDA, PIN_SCL);
      Wire.setTimeOut(50);
      dht20.begin();
      dhtInited = true;
      g_lastDhtRead = 0;          // 进入无信号页立即读第一次
    }
    if (g_lastDhtRead == 0 || now - g_lastDhtRead >= 2000) {
      g_lastDhtRead = now;
      bool ok = false;
      float t = NAN, h = NAN;
      if (dht20.read() == DHT20_OK) {
        t = dht20.getTemperature();
        h = dht20.getHumidity();
        ok = !isnan(t) && !isnan(h) && t > -40.0f && t < 85.0f && h >= 0.0f && h <= 100.0f;
      }
      if (ok) { g_temp = t; g_humi = h; g_dhtOk = true; }
      else    { g_temp = NAN; g_humi = NAN; g_dhtOk = false; }
    }
  }

  // 只在内容变化时重绘；红绿灯页只局部刷新数字/箭头/距离，温湿度页只局部刷新变化行
  static bool lastNoSignal = false;
  static bool lastBleConnected = false;
  static bool lastInit = false;
  static int lastTq = -9999, lastHq = -9999;
  static bool lastDhtOk = false;
  int tq = isnan(g_temp) ? -999 : (int)lroundf(g_temp * 10.0f);
  int hq = isnan(g_humi) ? -999 : (int)lroundf(g_humi * 10.0f);
  bool dhtChanged = (tq != lastTq || hq != lastHq || g_dhtOk != lastDhtOk);

  if (!noSignal) {
    // 闪烁起点计时必须每轮检查（使用同一份灯态快照）
    if (snap.left.sec >= 1 && snap.left.sec <= 3 && snap.left.sec != g_lastLeftSec)
      g_leftBlinkBase = millis();
    g_lastLeftSec = snap.left.sec;
    if (snap.straight.sec >= 1 && snap.straight.sec <= 3 && snap.straight.sec != g_lastStraightSec)
      g_straightBlinkBase = millis();
    g_lastStraightSec = snap.straight.sec;

    bool full = (!lastInit || lastNoSignal || g_forceFullRedraw);
    g_forceFullRedraw = false;
    renderTraffic(full, snap);
  } else {
    if (g_forceFullRedraw || !lastInit || !lastNoSignal) {
      g_forceFullRedraw = false;
      drawNoSignal(true);
      resetTrafficDrawCache();
    } else if (g_bleConnected != lastBleConnected) {
      // 温湿度页期间蓝牙连接状态变化：只清顶部图标区域并重画
      tft.fillRect(40, 26, 160, 46, COL_BLACK);
      drawBleStateIcon(g_bleConnected, 120, 50);
      if (dhtChanged) drawNoSignalValues(false);
    } else if (dhtChanged) {
      drawNoSignalValues(false);
    }
  }
  lastInit = true;
  lastNoSignal = noSignal;
  lastBleConnected = g_bleConnected;
  lastTq = tq;
  lastHq = hq;
  lastDhtOk = g_dhtOk;

  handleBuzzer(!noSignal);
  handleVoice(!noSignal);
  delay(20);
}