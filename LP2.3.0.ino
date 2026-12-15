/*
  LP 2.3  |  ESP32-C3 Super Mini  |  SSD1306 128x64
  Arduino IDE: ESP32C3 Dev Module. USB orqali Serial uchun "USB CDC On Boot"
  yoqiladi. 4 MB fleshli platada Partition Scheme: Minimal SPIFFS
  (1.9MB APP with OTA/128KB SPIFFS). HTML, CSS va JavaScript ushbu fayl ichida.

  Zarur kutubxonalar (Library Manager):
    - Adafruit GFX Library
    - Adafruit SSD1306
    - Adafruit BusIO
    - DHT sensor library (Adafruit)
    - Adafruit Unified Sensor

  Wi-Fi AP: LP / 12345678
  Brauzer:  http://192.168.4.1/  yoki  http://lp.local/
  Tugma:    asosiy ekran -> harorat -> namlik -> qorongʻilik -> asosiy ekran
            (har bir haqiqiy bosishda 1 marta juda qisqa signal).

  Apparat ulanishlari:
    - GPIO2 (Buzzer): Aktiv HIGH boshqaruv (HIGH = ON, LOW = OFF).
      FAQAT tugma bosilganda 1 marta juda qisqa (45 ms) signal beradi.
      Sensorlar, LEDlar va ishga tushish bilan hech qanday ovozli bogʻlanishi yoʻq.
    - LEDlar (oʻzaro istisno, faqat joriy ochilgan boʻlim holatini koʻrsatadi):
        - Qizil LED:  GPIO1
        - Sariq LED:  GPIO3
        - Yashil LED: GPIO4
      Asosiy ekranda (page = 0) barcha LEDlar oʻchiq. Startup animatsiyasi yoʻq.
    - Tugma: GPIO7 dan GND ga (INPUT_PULLUP).
    - OLED I2C: 0x3C yoki 0x3D, SDA = GPIO5, SCL = GPIO6.
    - DHT11: GPIO10 (3.3V tortuvchi rezistor bilan).
    - LDR (GPIO0): yorugʻda ADC past (LDR_ADC_BRIGHT = 200 -> 100% yorugʻlik, 0% qorongʻilik),
      qorongʻida ADC yuqori (LDR_ADC_DARK = 3600 -> 0% yorugʻlik, 100% qorongʻilik).
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <esp_http_server.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <DHT.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <math.h>
#include <string.h>

namespace LP {

// ---------------- Pinlar va apparat sozlamalari ----------------
constexpr int LDR_PIN    = 0;
constexpr int RED_PIN    = 1;   // Qizil LED — GPIO1
constexpr int BUZZER_PIN = 2;   // Aktiv buzzer — GPIO2 (faqat tugma uchun)
constexpr int YELLOW_PIN = 3;   // Sariq LED — GPIO3
constexpr int GREEN_PIN  = 4;   // Yashil LED — GPIO4
constexpr int SDA_PIN    = 5;
constexpr int SCL_PIN    = 6;
constexpr int KEY_PIN    = 7;
constexpr int DHT_PIN    = 10;

constexpr gpio_num_t SOUND_PIN = static_cast<gpio_num_t>(BUZZER_PIN);

// Buzzer darajalari: aktiv HIGH (LOW = mutlaqo oʻchiq, HIGH = ovoz chiqaradi).
constexpr int BUZZER_OFF_LEVEL = LOW;
constexpr int BUZZER_ON_LEVEL  = HIGH;

// LDR kalibrlash nuqtalari (sozlanadigan):
// Yorugʻ xonada ADC past -> 100% yorugʻlik, 0% qorongʻilik.
// Qorongʻi xonada ADC yuqori -> 0% yorugʻlik, 100% qorongʻilik.
constexpr int LDR_ADC_BRIGHT = 200;
constexpr int LDR_ADC_DARK   = 3600;

constexpr uint32_t AIR_MS   = 2500;
constexpr uint32_t PHOTO_MS = 200;

// Sensor oʻrtacha qiymatini barqaror baholash oynasi (12 soniya, bloklamaydi)
constexpr uint32_t EVAL_WINDOW_MS = 12000;
constexpr uint16_t MIN_SAMPLES[3] = {3, 3, 20};

constexpr char SSID[]     = "LP";
constexpr char PASSWORD[] = "12345678";
constexpr uint8_t MAX_USERS = 5;

// ---------------- Tugma va buzzer vaqt parametrlari (ms) ----------------
constexpr uint32_t BTN_DEBOUNCE_MS = 45;  // Tugma shovqinini filtrlash
constexpr uint32_t BTN_BEEP_MS     = 45;  // Tugma bosilganda 1 marta juda qisqa signal

constexpr int pins[] = {
  LDR_PIN, RED_PIN, BUZZER_PIN, YELLOW_PIN, GREEN_PIN,
  SDA_PIN, SCL_PIN, KEY_PIN, DHT_PIN
};
constexpr bool separatePins() {
  for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i)
    for (size_t j = 0; j < i; ++j)
      if (pins[i] == pins[j]) return false;
  return true;
}
static_assert(separatePins(), "Bir GPIO ikki vazifaga berilgan");
static_assert(LDR_ADC_DARK != LDR_ADC_BRIGHT &&
              LDR_ADC_DARK >= 0 && LDR_ADC_DARK <= 4095 &&
              LDR_ADC_BRIGHT >= 0 && LDR_ADC_BRIGHT <= 4095,
              "LDR ADC kalibrlash nuqtalarini tekshiring");

// ---------------- Sensor holatlari va chegaralar ----------------
// Harorat (0) va namlik (1) oʻndan bir birliklarda, qorongʻilik (2) butun foizda.
enum Status : uint8_t { WAITING = 0, OKAY = 1, DANGER = 2, FAULT = 3 };
constexpr int lowLimit[3]  = {230, 500, 60};
constexpr int highLimit[3] = {260, 700, 70};
// Gisterezis: Harorat 0.5 °C, Namlik 2.0 %, Qorongʻilik 3 %.
constexpr int rearmHyst[3] = {5, 20, 3};

int value[3] = {};
bool hasLiveValue[3] = {false, false, false};
int lightPct = 0;  // Yorugʻlik foizi = 100 - Qorongʻilik foizi
int page = 0;      // 0: Asosiy ekran, 1: Harorat, 2: Namlik, 3: Qorongʻilik

struct Reading {
  static constexpr uint8_t  WIN_BUCKETS = 12;
  static constexpr uint32_t BUCKET_MS   = 1000;

  uint8_t  status        = WAITING;
  bool     winActive     = false;
  uint32_t winStartMs    = 0;
  uint32_t bucketStartMs = 0;
  uint8_t  curBucket     = 0;
  int32_t  bSum[WIN_BUCKETS] = {};
  uint16_t bCnt[WIN_BUCKETS] = {};
  int      avgValue      = 0;
  bool     hasAvg        = false;

  void clearBuckets() {
    for (uint8_t k = 0; k < WIN_BUCKETS; ++k) {
      bSum[k] = 0;
      bCnt[k] = 0;
    }
  }

  void resetWindow() {
    winActive     = false;
    winStartMs    = 0;
    bucketStartMs = 0;
    curBucket     = 0;
    clearBuckets();
  }

  void accept(int i, int sample, uint32_t now) {
    value[i] = sample;
    hasLiveValue[i] = true;

    if (!winActive) {
      winActive     = true;
      winStartMs    = now;
      bucketStartMs = now;
      curBucket     = 0;
      clearBuckets();
    } else {
      const uint32_t steps = (now - bucketStartMs) / BUCKET_MS;
      if (steps > 0) {
        if (steps >= WIN_BUCKETS) {
          clearBuckets();
          curBucket     = 0;
          bucketStartMs = now;
        } else {
          for (uint32_t step = 0; step < steps; ++step) {
            curBucket = static_cast<uint8_t>((curBucket + 1) % WIN_BUCKETS);
            bSum[curBucket] = 0;
            bCnt[curBucket] = 0;
          }
          bucketStartMs += steps * BUCKET_MS;
        }
      }
    }

    bSum[curBucket] += sample;
    ++bCnt[curBucket];

    if (now - winStartMs < EVAL_WINDOW_MS) return;

    int32_t totalSum  = 0;
    uint32_t totalCnt = 0;
    for (uint8_t k = 0; k < WIN_BUCKETS; ++k) {
      totalSum += bSum[k];
      totalCnt += bCnt[k];
    }
    if (totalCnt < MIN_SAMPLES[i]) return;

    const int32_t half = static_cast<int32_t>(totalCnt / 2);
    avgValue = static_cast<int>((totalSum >= 0 ? (totalSum + half) : (totalSum - half)) /
                                static_cast<int32_t>(totalCnt));
    hasAvg = true;

    const bool outOfDangerRange = (avgValue < lowLimit[i] || avgValue > highLimit[i]);
    const bool safelyNormal     = (avgValue >= lowLimit[i] + rearmHyst[i] &&
                                   avgValue <= highLimit[i] - rearmHyst[i]);

    if (status == DANGER) {
      if (safelyNormal) status = OKAY;
    } else {
      status = outOfDangerRange ? DANGER : OKAY;
    }
  }

  void fault(int i) {
    status = FAULT;
    hasLiveValue[i] = false;
    resetWindow();
  }
} sensor[3];

inline uint8_t displayState(int i) {
  const uint8_t st = sensor[i].status;
  if (st == WAITING && hasLiveValue[i]) {
    const int s = value[i];
    return (s < lowLimit[i] || s > highLimit[i]) ? DANGER : OKAY;
  }
  return st;
}

// ---------------- Buzzer (FAQAT tugma uchun) ----------------
struct ButtonBuzzer {
  bool     active  = false;
  uint32_t startMs = 0;

  void off() {
    active = false;
    gpio_set_level(SOUND_PIN, BUZZER_OFF_LEVEL);
  }

  void click(uint32_t now) {
    active  = true;
    startMs = now;
    gpio_set_level(SOUND_PIN, BUZZER_ON_LEVEL);
  }

  void tick(uint32_t now) {
    if (active) {
      if (now - startMs >= BTN_BEEP_MS) {
        off();
      }
    } else {
      gpio_set_level(SOUND_PIN, BUZZER_OFF_LEVEL);
    }
  }
} buzzer;

// ---------------- LED boshqaruvi (har bir sensor boʻlimiga alohida) ----------------
struct SectionLeds {
  int currentLed = -1;  // -1: barchasi oʻchiq, yoki RED_PIN / YELLOW_PIN / GREEN_PIN

  void setExclusive(int activePin) {
    if (activePin == currentLed) return;
    digitalWrite(RED_PIN,    activePin == RED_PIN    ? HIGH : LOW);
    digitalWrite(YELLOW_PIN, activePin == YELLOW_PIN ? HIGH : LOW);
    digitalWrite(GREEN_PIN,  activePin == GREEN_PIN  ? HIGH : LOW);
    currentLed = activePin;
  }

  void update() {
    // Asosiy ekranda (page == 0) barcha LEDlar oʻchiq
    if (page == 0) {
      setExclusive(-1);
      return;
    }

    // Faqat ochilgan sensor boʻlimining (page 1..3) holati koʻrsatiladi
    const int idx = page - 1;
    const uint8_t st = displayState(idx);
    if (st == DANGER) {
      setExclusive(RED_PIN);
    } else if (st == OKAY) {
      setExclusive(GREEN_PIN);
    } else {
      // WAITING yoki FAULT oraliq holati -> Sariq LED
      setExclusive(YELLOW_PIN);
    }
  }
} leds;

// ---------------- Tugma (OLED sahifa almashinuvi + 1 marta qisqa signal) ----------------
void readButton(uint32_t now) {
  static bool raw = false;
  static bool stable = false;
  static uint32_t changedAt = 0;

  const bool pressed = (digitalRead(KEY_PIN) == LOW);
  if (raw != pressed) {
    raw = pressed;
    changedAt = now;
  }
  if (raw != stable && (now - changedAt >= BTN_DEBOUNCE_MS)) {
    stable = raw;
    if (stable) {
      page = (page + 1) % 4;
      buzzer.click(now);
    }
  }
}

// ---------------- DHT11 (alohida FreeRTOS vazifada) ----------------
struct AirData { float t, h; };
DHT dht(DHT_PIN, DHT11);
QueueHandle_t airMailbox = nullptr;

void airReader(void*) {
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(AIR_MS));
    AirData m;
    m.h = dht.readHumidity();
    m.t = dht.readTemperature();
    xQueueOverwrite(airMailbox, &m);
  }
}

void airTick(uint32_t now) {
  static uint32_t receivedAt = 0;
  static bool started = false;
  static uint8_t badReads = 0;

  if (!started) {
    receivedAt = now;
    started = true;
  }

  AirData m;
  if (airMailbox && xQueueReceive(airMailbox, &m, 0) == pdTRUE) {
    receivedAt = now;
    const bool validT = isfinite(m.t) && m.t >= 0.0f && m.t <= 50.0f;
    const bool validH = isfinite(m.h) && m.h >= 0.0f && m.h <= 100.0f;
    if (validT && validH) {
      badReads = 0;
      sensor[0].accept(0, static_cast<int>(lroundf(m.t * 10.0f)), now);
      sensor[1].accept(1, static_cast<int>(lroundf(m.h * 10.0f)), now);
      return;
    }
    if (++badReads >= 3) {
      sensor[0].fault(0);
      sensor[1].fault(1);
    }
    return;
  }

  if (!airMailbox || (now - receivedAt >= AIR_MS * 4 + 500)) {
    sensor[0].fault(0);
    sensor[1].fault(1);
  }
}

// ---------------- LDR (yorugʻlik va qorongʻilik — toʻgʻri ADC kalibrlash) ----------------
int calcLightPercent(int adc) {
  const float span = static_cast<float>(LDR_ADC_BRIGHT - LDR_ADC_DARK);
  const float ratio = (adc - LDR_ADC_DARK) / span;
  if (ratio <= 0.0f) return 0;
  if (ratio >= 1.0f) return 100;
  return static_cast<int>(lroundf(ratio * 100.0f));
}

int calcDarkPercent(int adc) {
  return 100 - calcLightPercent(adc);
}

void lightTick(uint32_t now) {
  static uint32_t previous = 0, edgeAt = 0, printed = 0;
  static bool first = true, atRail = false;

  if (!first && (now - previous < PHOTO_MS)) return;
  first = false;
  previous = now;

  int sum = 0, lo = 4095, hi = 0;
  for (int i = 0; i < 10; ++i) {
    const int x = analogRead(LDR_PIN);
    if (x < lo) lo = x;
    if (x > hi) hi = x;
    sum += x;
  }
  const int adc = (sum - lo - hi + 4) / 8;

  const bool rail = (hi <= 1 || lo >= 4094);
  if (rail && !atRail) edgeAt = now;
  atRail = rail;

  const int bright = calcLightPercent(adc);
  const int dark   = 100 - bright;
  lightPct = bright;

  if (rail && (now - edgeAt >= 10000)) {
    sensor[2].fault(2);
  } else {
    sensor[2].accept(2, dark, now);
  }

  if (now - printed >= 1000) {
    printed = now;
    if (Serial && Serial.availableForWrite() >= 64) {
      Serial.printf("LDR ADC=%d | Yorug'lik=%d%% | Qorong'ilik=%d%%\n", adc, bright, dark);
    }
  }
}

// ---------------- SSD1306 128x64 OLED interfeysi ----------------
bool oled = false;

class OledUI {
  Adafruit_SSD1306 glass{128, 64, &Wire, -1, 400000UL, 400000UL};
  uint8_t sent[1024] = {}, outgoing[1024] = {};
  uint8_t address = 0;
  int bank = 0, column = 0, mode = -1;
  int prior[3] = {};
  uint8_t levels[3] = {};
  bool wireOK = false, sending = false, rewrite = true, sliding = false;
  uint32_t probeAt = 0, paintedAt = 0, edgeAt = 0;
  static constexpr uint32_t SLIDE = 200;

  static bool responding(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
  }
  bool packet(const uint8_t *data, size_t size) {
    Wire.beginTransmission(address);
    const size_t used = Wire.write(data, size);
    return Wire.endTransmission() == 0 && used == size;
  }
  void disconnected(uint32_t now) {
    oled = false;
    sending = false;
    rewrite = true;
    sliding = false;
    address = 0;
    probeAt = now;
  }
  void attach(uint32_t now) {
    probeAt = now;
    if (!wireOK) {
      wireOK = Wire.begin(SDA_PIN, SCL_PIN, 400000UL);
      if (!wireOK) return;
      Wire.setTimeOut(25);
    }
    const uint8_t found = responding(0x3C) ? 0x3C : responding(0x3D) ? 0x3D : 0;
    if (!found) return;
    if (!glass.begin(SSD1306_SWITCHCAPVCC, found, false, false) ||
        !glass.getBuffer() || !responding(found)) {
      disconnected(now);
      return;
    }
    glass.setTextWrap(false);
    glass.clearDisplay();
    address = found;
    oled = true;
    mode = -1;
    paintedAt = now - 17;
  }

  void transfer(uint32_t now) {
    uint8_t *buf = glass.getBuffer();
    int quota = 90;
    const uint32_t start = micros();
    while (bank < 8) {
      const int base = bank * 128;
      if (!rewrite)
        while (column < 128 && sent[base + column] == buf[base + column]) ++column;
      if (column == 128) { ++bank; column = 0; continue; }
      int end = 127;
      if (!rewrite) {
        while (end > column && sent[base + end] == buf[base + end]) --end;
        int gap = 0;
        for (int x = column; x <= end; ++x) {
          gap = (sent[base + x] == buf[base + x]) ? (gap + 1) : 0;
          if (gap == 14) { end = x - gap; break; }
        }
      }
      if (end - column + 1 > quota) end = column + quota - 1;
      const uint8_t setupBytes[] = {
        0x00, 0x21, static_cast<uint8_t>(column), static_cast<uint8_t>(end),
        0x22, static_cast<uint8_t>(bank), static_cast<uint8_t>(bank)
      };
      if (!packet(setupBytes, sizeof(setupBytes))) { disconnected(now); return; }
      while (column <= end) {
        int n = end - column + 1;
        if (n > 30) n = 30;
        Wire.beginTransmission(address);
        size_t used = Wire.write(static_cast<uint8_t>(0x40));
        used += Wire.write(buf + base + column, static_cast<size_t>(n));
        if (Wire.endTransmission() || used != static_cast<size_t>(n + 1)) {
          disconnected(now);
          return;
        }
        memcpy(sent + base + column, buf + base + column, n);
        column += n;
        quota -= n;
      }
      if (!quota || static_cast<uint32_t>(micros() - start) >= 2300) return;
    }
    rewrite = false;
    sending = false;
  }

  static int width(const char *s, int size = 1) {
    int n = 0;
    while (*s) {
      if (static_cast<uint8_t>(*s) == 0xCA &&
          (static_cast<uint8_t>(s[1]) == 0xBB || static_cast<uint8_t>(s[1]) == 0xBC)) {
        n += 3; s += 2;
      } else {
        n += 6; ++s;
      }
    }
    return n * size;
  }
  void text(int x, int y, const char *s, int size = 1, int ink = 1) {
    while (*s) {
      if (static_cast<uint8_t>(*s) == 0xCA &&
          (static_cast<uint8_t>(s[1]) == 0xBB || static_cast<uint8_t>(s[1]) == 0xBC)) {
        const bool turn = (static_cast<uint8_t>(s[1]) == 0xBB);
        glass.drawLine(x + (turn ? size : 0), y, x + (turn ? 0 : size), y + size, ink);
        glass.drawPixel(x, y + (turn ? 2 * size : 0), ink);
        x += 3 * size;
        s += 2;
      } else {
        glass.drawChar(x, y, static_cast<uint8_t>(*s), ink, ink, size);
        x += 6 * size; ++s;
      }
    }
  }
  void center(int left, int span, int y, const char *s, int size = 1, int ink = 1) {
    text(left + (span - width(s, size)) / 2, y, s, size, ink);
  }
  const char *title(int i) {
    return i == 0 ? "Harorat" : i == 1 ? "Namlik" : "Qorongʻilik";
  }
  void badge(int x, int y, int w, uint8_t code) {
    const char *s = code == OKAY ? "Meʼyorida" :
                    code == DANGER ? "Xavfli" :
                    code == FAULT ? "Sensor xatosi" : "Kutilmoqda";
    const bool invert = (code == DANGER || code == FAULT);
    if (invert) glass.fillRoundRect(x, y, w, 12, 3, 1);
    center(x, w, y + 2, s, 1, !invert);
  }
  void mark(int y, uint8_t code) {
    if (code == OKAY) {
      glass.drawLine(119, y + 6, 122, y + 9, 1);
      glass.drawLine(122, y + 9, 127, y + 3, 1);
    } else if (code == WAITING) {
      glass.drawCircle(123, y + 6, 2, 1);
    } else {
      glass.fillRoundRect(119, y + 1, 9, 11, 2, 1);
      text(121, y + 3, code == DANGER ? "!" : "X", 1, 0);
    }
  }
  void reading(int i, int y, bool large) {
    char v[12];
    const bool known = (levels[i] == OKAY || levels[i] == DANGER);
    if (!known) {
      snprintf(v, sizeof(v), "--");
    } else if (i == 0 || (i == 1 && (prior[i] % 10) != 0)) {
      snprintf(v, sizeof(v), "%d.%d", prior[i] / 10, abs(prior[i] % 10));
    } else {
      snprintf(v, sizeof(v), "%d", i == 1 ? prior[i] / 10 : prior[i]);
    }
    const int size = large ? 3 : 2;
    int offset = 0;
    for (const char *p = v; *p; ++p) offset += (*p == '.' ? 3 : 6) * size;
    const int room = known ? (i == 0 ? (large ? 18 : 12) : (large ? 12 : 6)) : 0;
    int x = large ? 42 + (86 - offset - room) / 2 : 115 - offset - room;
    for (const char *p = v; *p; ++p) {
      if (*p == '.') {
        glass.fillRect(x, y + 6 * size, size, size, 1);
        x += 3 * size;
      } else {
        glass.drawChar(x, y, *p, 1, 1, size);
        x += 6 * size;
      }
    }
    if (!known) return;
    if (i == 0) {
      glass.drawCircle(x + 2, y + 3, 2, 1);
      x += 6;
    }
    text(x, y + 1, i ? "%" : "C", large ? 2 : 1);
  }

  // Maxsus 10x9 pikselli haqiqiy barg chizmasi (chap va oʻng simmetrik barglar)
  void drawLeaf(int x0, int y0, bool flipRight) {
    static constexpr uint16_t rows[9] = {
      0b0111000000,
      0b1111110000,
      0b1101111000,
      0b1110111100,
      0b0111011100,
      0b0011101110,
      0b0001111110,
      0b0000011101,
      0b0000000011
    };
    for (int r = 0; r < 9; ++r) {
      const uint16_t mask = rows[r];
      for (int c = 0; c < 10; ++c) {
        if (mask & (1U << (9 - c))) {
          const int px = flipRight ? (x0 + (9 - c)) : (x0 + c);
          glass.drawPixel(px, y0 + r, 1);
        }
      }
    }
  }

  // Toʻgʻri LP logotipi: [Chap barg] LP [Oʻng barg]
  void header() {
    drawLeaf(0, 2, false);   // Chap barg (x = 0..9)
    text(13, 3, "LP");       // Markazda aniq LP harflari (x = 13..23)
    drawLeaf(27, 2, true);   // Oʻng barg (x = 27..36)
    glass.drawFastHLine(0, 13, 128, 1);
  }

  void dashboard() {
    uint8_t worst = OKAY;
    for (int i = 0; i < 3; ++i) {
      const uint8_t s = levels[i];
      if (s == DANGER || (s == FAULT && worst != DANGER) || (s == WAITING && worst == OKAY))
        worst = s;
      const int y = 16 + 16 * i;
      text(0, y + 3, title(i));
      reading(i, y, false);
      mark(y, s);
    }
    badge(42, 0, 86, worst);
  }
  void temperature(int amount) {
    glass.drawRoundRect(11, 18, 11, 32, 5, 1);
    glass.fillCircle(16, 50, 9, 1);
    glass.fillCircle(16, 50, 7, 0);
    glass.fillRect(12, 23, 9, 27, 0);
    int h = (amount * 28 + 250) / 500;
    if (h > 28) h = 28;
    if (h > 0) glass.fillRect(13, 50 - h, 7, h, 1);
    glass.fillCircle(16, 50, 6, 1);
    for (int i = 0; i < 7; ++i) glass.drawFastHLine(25, 20 + i * 3, i % 2 ? 4 : 7, 1);
  }
  void water(int percent) {
    static const uint8_t radii[] = {
      0,1,1,2,3,3,4,5,5,6,7,8,8,9,10,11,11,12,13,13,
      14,14,15,15,16,16,16,16,16,16,16,15,15,14,13,12,
      11,10,8,6,3
    };
    const int h = sizeof(radii);
    const int wet = h - 1 - ((h - 2) * percent + 50) / 100;
    for (int i = 0; i < h; ++i) {
      const int r = radii[i];
      if (i >= wet || r < 2) {
        glass.drawFastHLine(20 - r, 18 + i, 2 * r + 1, 1);
      } else {
        int edge = r - radii[i + 1];
        if (edge < 2) edge = 2;
        glass.drawFastHLine(20 - r, 18 + i, edge, 1);
        glass.drawFastHLine(21 + r - edge, 18 + i, edge, 1);
      }
    }
  }
  void sky(int dark) {
    if (dark >= 50) {
      glass.fillCircle(18, 39, 14, 1);
      glass.fillCircle(25, 34, 13, 0);
      return;
    }
    glass.fillCircle(20, 39, 9, 1);
    static const int8_t dx[] = {10, 7, 0, -7, -10, -7, 0, 7};
    for (int i = 0; i < 8; ++i) {
      const int x = dx[i], y = dx[(i + 2) % 8];
      glass.drawLine(20 + x * 13 / 10, 39 + y * 13 / 10,
                     20 + x * 18 / 10, 39 + y * 18 / 10, 1);
    }
  }
  void detail(int i) {
    center(42, 86, 3, title(i));
    const uint8_t s = levels[i];
    if (s == WAITING || s == FAULT) center(0, 40, 28, s == FAULT ? "!" : "?", 3);
    else if (i == 0) temperature(prior[i]);
    else if (i == 1) water((prior[i] + 5) / 10);
    else sky(prior[i]);
    reading(i, 21, true);
    badge(42, 48, 86, s);
  }
  void paint(uint32_t now) {
    if (now - paintedAt < 17) return;
    paintedAt = now;
    bool changed = (mode != page);
    if (changed) {
      if (mode >= 0 && !rewrite) {
        memcpy(outgoing, sent, sizeof(sent));
        edgeAt = now;
        sliding = true;
      }
      mode = page;
    }
    for (int i = 0; i < 3; ++i) {
      const uint8_t s = displayState(i);
      if ((!mode || mode == i + 1) && (prior[i] != value[i] || levels[i] != s)) changed = true;
      prior[i] = value[i];
      levels[i] = s;
    }
    if (!changed && !sliding && !rewrite) return;
    glass.clearDisplay();
    header();
    if (!mode) dashboard();
    else detail(mode - 1);
    uint8_t *buf = glass.getBuffer();
    if (sliding) {
      const uint32_t dt = now - edgeAt;
      if (dt >= SLIDE) {
        sliding = false;
      } else {
        const int n = static_cast<int>(128UL * dt * dt * (3 * SLIDE - 2 * dt) / (SLIDE * SLIDE * SLIDE));
        for (int p = 0; p < 1024; p += 128) {
          memmove(buf + p + 128 - n, buf + p, n);
          memcpy(buf + p, outgoing + p + n, 128 - n);
        }
      }
    }
    if (rewrite || memcmp(buf, sent, sizeof(sent)) != 0) {
      sending = true;
      bank = 0;
      column = 0;
    }
  }

 public:
  void begin(uint32_t now) { attach(now); }
  void tick(uint32_t now) {
    if (!oled) {
      if (now - probeAt >= 3000) attach(now);
      return;
    }
    if (now - probeAt >= 3000) {
      probeAt = now;
      if (!responding(address)) { disconnected(now); return; }
    }
    if (!sending) paint(now);
    if (sending) transfer(now);
  }
} oledUI;

// ---------------- Mobil veb-ilova (minimalistik, oq fonli, bargli LP logotipi) ----------------
const char MOBILE[] PROGMEM = R"LPUI(<!doctype html>
<html lang="uz">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#ffffff">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="default">
<title>LP</title>
<style>
:root{
 --bg:#ffffff;--card:#ffffff;--soft:#f5f6f8;--line:#e5e7eb;
 --ink:#0f172a;--muted:#64748b;--leaf:#16a34a;
 --ok:#15803d;--ok-bg:#f0fdf4;--ok-line:#bbf7d0;
 --red:#dc2626;--red-bg:#fef2f2;--red-line:#fecaca;
 --yel:#b45309;--yel-bg:#fffbeb;--yel-line:#fde68a;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;padding:0;background:var(--bg);color:var(--ink);font:16px/1.4 -apple-system,BlinkMacSystemFont,"SF Pro Display","Segoe UI",Roboto,sans-serif;font-variant-numeric:tabular-nums;-webkit-text-size-adjust:100%}
body{min-height:100dvh}
.app{max-width:460px;margin:0 auto;padding:calc(env(safe-area-inset-top) + 14px) max(env(safe-area-inset-right),16px) calc(env(safe-area-inset-bottom) + 24px) max(env(safe-area-inset-left),16px)}
header{display:flex;align-items:center;justify-content:space-between;padding-bottom:12px;border-bottom:1px solid var(--line)}
.brand{display:inline-flex;align-items:center;gap:6px;font-size:21px;font-weight:800;letter-spacing:.03em;color:var(--ok)}
.leaf{width:22px;height:22px;color:var(--leaf);display:block;flex:0 0 auto}
.leaf-r{transform:scaleX(-1)}
.conn{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;background:var(--soft);font-size:12px;font-weight:600;color:var(--muted)}
.dot{width:7px;height:7px;border-radius:50%;background:currentColor}
.conn[data-c="1"]{background:var(--ok-bg);color:var(--ok)}
.conn[data-c="2"]{background:var(--red-bg);color:var(--red)}
.tabs{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:12px;padding:4px;background:var(--soft);border-radius:12px}
.tab{border:0;background:transparent;padding:8px 4px;border-radius:9px;font:inherit;font-size:12.5px;font-weight:600;color:var(--muted);cursor:pointer;touch-action:manipulation}
.tab[aria-selected="true"]{background:#fff;color:var(--ink);box-shadow:0 1px 2px rgba(15,23,42,.08)}
.view{margin-top:14px}
.view[hidden]{display:none}
.list{display:flex;flex-direction:column;gap:10px}
.row{width:100%;display:flex;align-items:center;justify-content:space-between;gap:12px;padding:16px;background:var(--card);border:1px solid var(--line);border-radius:16px;text-align:left;font:inherit;color:inherit;cursor:pointer;touch-action:manipulation}
.row:active{background:var(--soft)}
.row[data-tone="ok"]{border-color:var(--ok-line)}
.row[data-tone="red"]{border-color:var(--red-line);background:var(--red-bg)}
.row[data-tone="yel"]{border-color:var(--yel-line);background:var(--yel-bg)}
.left{display:flex;align-items:center;gap:12px;min-width:0}
.ico{width:40px;height:40px;border-radius:11px;background:var(--soft);color:var(--ink);display:grid;place-items:center;flex:0 0 auto}
.row[data-tone="ok"] .ico{background:var(--ok-bg);color:var(--ok)}
.row[data-tone="red"] .ico{background:#fff;color:var(--red)}
.row[data-tone="yel"] .ico{background:#fff;color:var(--yel)}
.meta{min-width:0}
.name{font-size:15px;font-weight:650;display:block}
.sub{font-size:12px;color:var(--muted);margin-top:1px;display:block}
.pill{display:inline-block;margin-top:4px;font-size:11.5px;font-weight:600;padding:2px 8px;border-radius:999px;background:var(--soft);color:var(--muted)}
.pill[data-t="ok"]{background:var(--ok-bg);color:var(--ok)}
.pill[data-t="red"]{background:#fff;color:var(--red)}
.pill[data-t="yel"]{background:#fff;color:var(--yel)}
.num{display:flex;align-items:baseline;gap:2px;flex:0 0 auto}
.val{font-size:clamp(34px,10vw,42px);font-weight:700;letter-spacing:-.04em;line-height:1}
.unit{font-size:15px;font-weight:500;color:var(--muted)}
.detail{padding:22px 18px;border:1px solid var(--line);border-radius:18px;background:var(--card)}
.detail[data-tone="ok"]{border-color:var(--ok-line)}
.detail[data-tone="red"]{border-color:var(--red-line);background:var(--red-bg)}
.detail[data-tone="yel"]{border-color:var(--yel-line);background:var(--yel-bg)}
.detail-top{display:flex;align-items:center;justify-content:space-between;gap:10px}
.detail-title{display:flex;align-items:center;gap:10px;font-size:18px;font-weight:700}
.detail-num{margin:24px 0 8px;display:flex;align-items:baseline;gap:5px}
.detail-val{font-size:clamp(58px,18vw,76px);font-weight:700;letter-spacing:-.05em;line-height:1}
.detail-unit{font-size:24px;font-weight:500;color:var(--muted)}
.detail-sub{min-height:20px;margin-bottom:18px;font-size:13.5px;font-weight:500;color:var(--muted)}
.track{position:relative;height:7px;border-radius:999px;background:var(--line);margin-bottom:10px}
.zone{position:absolute;top:0;bottom:0;border-radius:999px;background:#86efac}
.pin{position:absolute;top:-5px;width:5px;height:17px;margin-left:-2.5px;border-radius:3px;background:var(--ink)}
.detail[data-tone="red"] .pin{background:var(--red)}
.detail[data-tone="yel"] .pin{background:var(--yel)}
.scale{display:flex;justify-content:space-between;font-size:12px;color:var(--muted)}
.scale strong{font-weight:650;color:var(--ink)}
</style>
</head>
<body>
<div class="app">
 <header>
  <div class="brand" aria-label="LP">
   <svg class="leaf" viewBox="0 0 24 24" aria-hidden="true">
    <path fill="currentColor" d="M4 4c6.5 0 12 3.2 14.5 9.2.6 1.5.8 3.2.5 4.8-1.6.3-3.3.1-4.8-.5C8.2 15 4 10.5 4 4Z"/>
    <path fill="none" stroke="#ffffff" stroke-width="1.6" stroke-linecap="round" d="M7.5 7.5C11 10.5 14.5 14 19 18.5"/>
    <path fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" d="M18.2 17.8 21 20.5"/>
   </svg>
   <span>LP</span>
   <svg class="leaf leaf-r" viewBox="0 0 24 24" aria-hidden="true">
    <path fill="currentColor" d="M4 4c6.5 0 12 3.2 14.5 9.2.6 1.5.8 3.2.5 4.8-1.6.3-3.3.1-4.8-.5C8.2 15 4 10.5 4 4Z"/>
    <path fill="none" stroke="#ffffff" stroke-width="1.6" stroke-linecap="round" d="M7.5 7.5C11 10.5 14.5 14 19 18.5"/>
    <path fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" d="M18.2 17.8 21 20.5"/>
   </svg>
  </div>
  <div class="conn" id="conn" data-c="0" role="status"><span class="dot"></span><span id="connTxt">Ulanmoqda</span></div>
 </header>

 <nav class="tabs" aria-label="Boʻlimlar">
  <button class="tab" type="button" data-p="-1" aria-selected="true">Barchasi</button>
  <button class="tab" type="button" data-p="0" aria-selected="false">Harorat</button>
  <button class="tab" type="button" data-p="1" aria-selected="false">Namlik</button>
  <button class="tab" type="button" data-p="2" aria-selected="false">Yorugʻlik</button>
 </nav>

 <section class="view" id="homeView">
  <div class="list" id="list"></div>
 </section>

 <section class="view" id="detailView" hidden>
  <div class="detail" id="dBox" data-tone="wait">
   <div class="detail-top">
    <div class="detail-title"><span class="ico" id="dIco"></span><span id="dName"></span></div>
    <span class="pill" id="dPill" data-t="wait">Kutilmoqda</span>
   </div>
   <div class="detail-num">
    <span class="detail-val" id="dVal">—</span>
    <span class="detail-unit" id="dUnit"></span>
   </div>
   <div class="detail-sub" id="dSub"></div>
   <div class="track">
    <span class="zone" id="dZone"></span>
    <span class="pin" id="dPin" hidden></span>
   </div>
   <div class="scale">
    <span id="dMin"></span>
    <strong id="dNorm"></strong>
    <span id="dMax"></span>
   </div>
  </div>
 </section>
</div>
<script>
'use strict';
const $=id=>document.getElementById(id);
const ICO_TEMP='<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"><path d="M14 14.76V5a2 2 0 0 0-4 0v9.76a4 4 0 1 0 4 0Z"/><path d="M12 17a1 1 0 1 0 0 .01"/></svg>';
const ICO_HUM='<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"><path d="M12 2.7 6.5 9.6a7 7 0 1 0 11 0L12 2.7Z"/></svg>';
const ICO_SUN='<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.93 4.93l1.41 1.41M17.66 17.66l1.41 1.41M2 12h2M20 12h2M4.93 19.07l1.41-1.41M17.66 6.34l1.41-1.41"/></svg>';
const ICO_MOON='<svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.9" stroke-linecap="round" stroke-linejoin="round"><path d="M20 14.5A8 8 0 0 1 9.5 4a8.2 8.2 0 1 0 10.5 10.5Z"/></svg>';

const SENSORS=[
 {name:'Harorat',unit:'°C',max:50,minLbl:'0 °C',maxLbl:'50 °C',normLbl:'Meʼyor: 23–26 °C',zStart:46,zSpan:6,ico:ICO_TEMP},
 {name:'Namlik',unit:'%',max:100,minLbl:'0%',maxLbl:'100%',normLbl:'Meʼyor: 50–70%',zStart:50,zSpan:20,ico:ICO_HUM},
 {name:'Qorongʻilik',unit:'%',max:100,minLbl:'Yorugʻ (0%)',maxLbl:'Qorongʻi (100%)',normLbl:'Meʼyor: 60–70%',zStart:60,zSpan:10,ico:ICO_MOON}
];
const STATE_TXT=['Kutilmoqda','Meʼyorida','Xavfli','Sensor xatosi'];
let selected=-1,lastData=null,lost=false,ctrl=null,timer=0,fails=0,lastDarkMode=-1;

function setText(id,val){const e=$(id);if(e&&e.textContent!==val)e.textContent=val;}
function fmt(i,x){return x.toFixed(i===0||(i===1&&!Number.isInteger(x))?1:0);}
function toneFor(st){return st===2?'red':st===1?'ok':(st===3||st===0)?'yel':'wait';}

SENSORS.forEach((s,i)=>{
 const b=document.createElement('button');
 b.type='button';b.className='row';b.id='r'+i;b.dataset.tone='wait';
 b.innerHTML='<span class="left"><span class="ico" id="ico'+i+'">'+s.ico+'</span><span class="meta"><span class="name">'+s.name+'</span>'+
  (i===2?'<span class="sub" id="sub2">Yorugʻlik: —</span>':'')+
  '<span class="pill" id="p'+i+'" data-t="wait">Kutilmoqda</span></span></span>'+
  '<span class="num"><span class="val" id="v'+i+'">—</span><span class="unit" id="u'+i+'"></span></span>';
 b.onclick=()=>switchPage(i);
 $('list').appendChild(b);
});

document.querySelectorAll('.tab').forEach(btn=>{
 btn.onclick=()=>switchPage(Number(btn.dataset.p));
});

function switchPage(i){
 selected=i;
 document.querySelectorAll('.tab').forEach(btn=>{
  btn.setAttribute('aria-selected',String(Number(btn.dataset.p)===i));
 });
 if(i<0){
  $('detailView').hidden=true;
  $('homeView').hidden=false;
 }else{
  const s=SENSORS[i];
  $('dIco').innerHTML=i===2?((lastData&&lastData.v[2]!==null&&lastData.v[2]<50)?ICO_SUN:ICO_MOON):s.ico;
  setText('dName',s.name);
  setText('dMin',s.minLbl);
  setText('dNorm',s.normLbl);
  setText('dMax',s.maxLbl);
  $('dZone').style.left=s.zStart+'%';
  $('dZone').style.width=s.zSpan+'%';
  $('homeView').hidden=true;
  $('detailView').hidden=false;
 }
 render();
}

function render(){
 $('conn').dataset.c=lastData?'1':lost?'2':'0';
 setText('connTxt',lastData?'Ulangan':lost?'Aloqa uzildi':'Ulanmoqda');

 const darkVal=lastData?lastData.v[2]:null;
 const lightVal=(lastData&&Number.isFinite(lastData.l))?lastData.l:(darkVal!==null?100-darkVal:null);
 const darkMode=(darkVal!==null&&darkVal<50)?0:1;
 if(darkMode!==lastDarkMode){
  lastDarkMode=darkMode;
  $('ico2').innerHTML=darkMode===0?ICO_SUN:ICO_MOON;
  if(selected===2)$('dIco').innerHTML=darkMode===0?ICO_SUN:ICO_MOON;
 }
 setText('sub2',lightVal!==null?('Yorugʻlik: '+lightVal+'%'):'Yorugʻlik: —');

 SENSORS.forEach((s,i)=>{
  const st=lastData?lastData.s[i]:0;
  const x=lastData?lastData.v[i]:null;
  const ok=x!==null&&st!==3;
  const tone=lost?'wait':toneFor(st);
  $('r'+i).dataset.tone=tone;
  const pill=$('p'+i);
  pill.dataset.t=tone;
  setText('p'+i,lost?'Aloqa yoʻq':STATE_TXT[st]);
  setText('v'+i,ok?fmt(i,x):'—');
  setText('u'+i,ok?s.unit:'');
 });

 if(selected>=0){
  const i=selected,s=SENSORS[i];
  const st=lastData?lastData.s[i]:0;
  const x=lastData?lastData.v[i]:null;
  const ok=x!==null&&st!==3;
  const tone=lost?'wait':toneFor(st);
  $('dBox').dataset.tone=tone;
  $('dPill').dataset.t=tone;
  setText('dPill',lost?'Aloqa yoʻq':STATE_TXT[st]);
  setText('dVal',ok?fmt(i,x):'—');
  setText('dUnit',ok?s.unit:'');
  if(i===2&&ok&&lightVal!==null){
   setText('dSub','Yorugʻlik: '+lightVal+'%  ·  '+(darkVal<50?'Yorugʻ xona':'Qorongʻi xona'));
  }else{
   setText('dSub','');
  }
  $('dPin').hidden=!ok;
  if(ok){
   const pct=Math.max(0,Math.min(100,100*x/s.max));
   $('dPin').style.left=pct+'%';
  }
 }
}

function isValid(d){
 return d&&Array.isArray(d.v)&&Array.isArray(d.s)&&d.v.length===3&&d.s.length===3&&
  d.s.every(x=>Number.isInteger(x)&&x>=0&&x<=3)&&
  d.v.every((x,i)=>x===null?(d.s[i]===0||d.s[i]===3):Number.isFinite(x)&&x>=0&&x<=SENSORS[i].max);
}

async function poll(){
 if(document.hidden||ctrl)return;
 const ac=new AbortController();
 ctrl=ac;
 const to=setTimeout(()=>ac.abort(),2500);
 try{
  const r=await fetch('/api/data',{cache:'no-store',signal:ac.signal});
  if(!r.ok)throw 0;
  const d=await r.json();
  if(!isValid(d))throw 0;
  lastData=d;lost=false;fails=0;
  render();
 }catch(_){
  lastData=null;lost=true;fails=Math.min(3,fails+1);
  render();
 }finally{
  clearTimeout(to);ctrl=null;
  if(!document.hidden){
   const wait=[1000,1500,2500,4000][fails];
   timer=setTimeout(poll,wait);
  }
 }
}

function wake(){
 clearTimeout(timer);
 if(ctrl){ctrl.abort();ctrl=null;}
 if(!document.hidden)poll();
}

document.addEventListener('visibilitychange',()=>{
 if(document.hidden){clearTimeout(timer);if(ctrl){ctrl.abort();ctrl=null;}}
 else wake();
});
window.addEventListener('online',wake);
window.addEventListener('offline',()=>{lastData=null;lost=true;render();wake();});
window.addEventListener('pageshow',e=>{if(e.persisted)wake();});
poll();
</script>
</body>
</html>)LPUI";

// ---------------- Wi-Fi va veb-server (qulflangan maʼlumot almashinuvi) ----------------
struct Snapshot {
  int     v[3]  = {};
  int     light = 0;
  uint8_t s[3]  = {};
};

Snapshot shared;
portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;

void publish() {
  portENTER_CRITICAL(&guard);
  for (int i = 0; i < 3; ++i) {
    shared.v[i] = value[i];
    shared.s[i] = displayState(i);
  }
  shared.light = lightPct;
  portEXIT_CRITICAL(&guard);
}

struct LocalWeb {
  const IPAddress ip{192, 168, 4, 1};
  httpd_handle_t server = nullptr;
  DNSServer dns;
  bool ready = false, names = false, portal = false;

  static esp_err_t home(httpd_req_t *r) {
    httpd_resp_set_type(r, "text/html; charset=utf-8");
    httpd_resp_set_hdr(r, "Cache-Control", "no-cache");
    return httpd_resp_send(r, MOBILE, sizeof(MOBILE) - 1);
  }

  static esp_err_t redirect(httpd_req_t *r, httpd_err_code_t) {
    httpd_resp_set_status(r, "302 Found");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    httpd_resp_set_hdr(r, "Location", "http://192.168.4.1/");
    return httpd_resp_send(r, nullptr, 0);
  }

  static esp_err_t data(httpd_req_t *r) {
    Snapshot snap;
    portENTER_CRITICAL(&guard);
    snap = shared;
    portEXIT_CRITICAL(&guard);

    char v[3][12] = {"null", "null", "null"};
    for (int i = 0; i < 3; ++i) {
      if (snap.s[i] == WAITING || snap.s[i] == FAULT) continue;
      if (i == 2) snprintf(v[i], sizeof(v[i]), "%d", snap.v[i]);
      else snprintf(v[i], sizeof(v[i]), "%d.%d", snap.v[i] / 10, abs(snap.v[i] % 10));
    }

    char lightStr[8] = "null";
    if (snap.s[2] != WAITING && snap.s[2] != FAULT) {
      snprintf(lightStr, sizeof(lightStr), "%d", snap.light);
    }

    char json[120];
    const int n = snprintf(
      json, sizeof(json),
      "{\"v\":[%s,%s,%s],\"l\":%s,\"s\":[%u,%u,%u]}",
      v[0], v[1], v[2], lightStr, snap.s[0], snap.s[1], snap.s[2]
    );
    if (n <= 0 || static_cast<size_t>(n) >= sizeof(json)) return httpd_resp_send_500(r);
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_send(r, json, n);
  }

  bool startServer() {
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.max_open_sockets  = 7;
    c.lru_purge_enable  = true;
    c.stack_size        = 5120;
    c.recv_wait_timeout = 2;
    c.send_wait_timeout = 2;
    if (httpd_start(&server, &c) != ESP_OK) { server = nullptr; return false; }

    httpd_uri_t route{};
    route.uri     = "/";
    route.method  = HTTP_GET;
    route.handler = home;
    const bool ok = (httpd_register_uri_handler(server, &route) == ESP_OK);

    route.uri     = "/api/data";
    route.handler = data;
    if (!ok || httpd_register_uri_handler(server, &route) != ESP_OK) {
      httpd_stop(server);
      server = nullptr;
      return false;
    }
    httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, redirect);
    return true;
  }

  void stop() {
    if (server) { httpd_stop(server); server = nullptr; }
    if (names) MDNS.end();
    if (portal) dns.stop();
    names = portal = ready = false;
    WiFi.softAPdisconnect(true);
  }

  void check() {
    if (ready && (!(WiFi.getMode() & WIFI_AP) || WiFi.softAPIP() != ip)) stop();
    if (!ready) {
      WiFi.persistent(false);
      if (!WiFi.mode(WIFI_AP) ||
          !WiFi.softAPConfig(ip, ip, IPAddress(255, 255, 255, 0)) ||
          !WiFi.softAP(SSID, PASSWORD, 1, 0, MAX_USERS)) {
        stop();
        return;
      }
      ready = true;
    }
    if (!server && !startServer()) return;
    if (!portal) portal = dns.start(53, "*", ip);
    if (!names) {
      names = MDNS.begin("lp");
      if (names) MDNS.addService("http", "tcp", 80);
    }
  }

  void pollDns() {
    if (portal) dns.processNextRequest();
  }
} network;

void networkTask(void*) {
  uint32_t lastCheck = 0;
  bool first = true;
  for (;;) {
    const uint32_t now = millis();
    if (first || (now - lastCheck >= 5000)) {
      first = false;
      lastCheck = now;
      network.check();
    }
    network.pollDns();
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// ---------------- Asosiy ishga tushirish va sikl ----------------
void start() {
  // Buzzer yuklanishda qatʼiy OFF (LOW) holatida, startup animatsiyasi yoʻq
  gpio_reset_pin(SOUND_PIN);
  gpio_set_direction(SOUND_PIN, GPIO_MODE_OUTPUT);
  buzzer.off();

  pinMode(RED_PIN, OUTPUT);
  pinMode(YELLOW_PIN, OUTPUT);
  pinMode(GREEN_PIN, OUTPUT);
  digitalWrite(RED_PIN,    LOW);
  digitalWrite(YELLOW_PIN, LOW);
  digitalWrite(GREEN_PIN,  LOW);
  pinMode(KEY_PIN, INPUT_PULLUP);

  leds.update();

  const uint32_t now = millis();
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(LDR_PIN, ADC_11db);
  dht.begin();
  oledUI.begin(now);

  airMailbox = xQueueCreate(1, sizeof(AirData));
  if (airMailbox && xTaskCreate(airReader, "lp-dht", 4096, nullptr, 2, nullptr) != pdPASS) {
    vQueueDelete(airMailbox);
    airMailbox = nullptr;
  }
  if (xTaskCreate(networkTask, "lp-wifi", 6144, nullptr, 1, nullptr) != pdPASS) {
    Serial.println("Wi-Fi uchun xotira yetishmadi");
  }
}

void tick() {
  const uint32_t now = millis();
  readButton(now);
  airTick(now);
  lightTick(now);
  buzzer.tick(millis());
  leds.update();
  publish();
  oledUI.tick(millis());
  vTaskDelay(1);
}

}  // namespace LP

void setup() { LP::start(); }
void loop()  { LP::tick(); }
