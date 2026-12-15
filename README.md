# LP 2.3 — Ekologik Muhit Monitoringi (IoT Modul)

[https://img.shields.io/badge/MCU-ESP32--C3_Super_Mini-E7352C]
[https://img.shields.io/badge/OLED-SSD1306_128x64-000000]
[https://img.shields.io/badge/Arduino-FreeRTOS_%2B_ESP--IDF_HTTP-00979D]
[https://img.shields.io/badge/Wi--Fi-AP_%2B_Captive_Portal-08775b]

> **Qayta ishlash va biologik jarayonlar kechadigan muhitda harorat, namlik hamda yorug‘likni real vaqtda nazorat qiluvchi avtonom ESP32-C3 IoT qurilmasi.**

---

## 1. Loyiha haqida

**LP 2.3** — chiqindilarni qayta ishlash va biologik parchalanish jarayonlari uchun zarur bo‘lgan mikroiqlim ko‘rsatkichlarini (harorat, namlik, qorong‘ilik) uzluksiz o‘lchaydigan mustaqil apparat-dasturiy modul.

Qurilma internetga bog‘lanmagan holda ishlaydi: o‘zining **Wi-Fi tarmog‘ini** tarqatadi va telefonda qo‘shimcha ilova o‘rnatmasdan **brauzer orqali jonli boshqaruv panelini** ochadi.

---

## 2. Asosiy imkoniyatlar

- **3 ta asosiy ko‘rsatkich monitoringi:**
  - **Harorat** (DHT11) — me’yoriy oraliq: `23–26 °C`
  - **Namlik** (DHT11) — me’yoriy oraliq: `50–70 %`
  - **Qorong‘ilik / Yorug‘lik** (LDR) — me’yoriy oraliq: `60–70 %` qorong‘ilik
- **OLED 128×64 interfeys:** 4 ta sahifa (Asosiy ekran, Harorat, Namlik, Qorong‘ilik), silliq siljish animatsiyasi va LP barg logotipi.
- **LED va Tugma boshqaruvi:** Tugma bosilganda sahifa almashadi (45 ms qisqa buzzer signali bilan), LEDlar esa ochilgan bo‘lim holatini ko‘rsatadi (`Yashil` — me’yorida, `Qizil` — xavfli, `Sariq` — kutilmoqda/xato).
- **Barqaror tahlil (12 soniyalik oyna + gisterezis):** Tasodifiy tebranishlarni filtrlash uchun 12 soniyalik o‘rtacha qiymat va gisterezis (`±0.5 °C`, `±2.0 %`, `±3 %`) ishlatiladi.
- **O‘rnatilgan Wi-Fi AP va Mobil Web-Ilova:** Telefondan Wi-Fi orqali ulanilganda `http://192.168.4.1/` yoki `http://lp.local/` manzili avtomatik ochiladi (Captive Portal + `/api/data` JSON API).

---

## 3. Apparat ulanishlari (Pinout)

| Komponent | Pin (ESP32-C3) | Izoh |
| :--- | :--- | :--- |
| **LDR (Yorug‘lik sensori)** | `GPIO0` | 12-bit ADC (`200` yorug‘, `3600` qorong‘i) |
| **Qizil LED** | `GPIO1` | Xavfli holat indikatori |
| **Aktiv Buzzer** | `GPIO2` | Faqat tugma bosilganda 45 ms signal (`HIGH`) |
| **Sariq LED** | `GPIO3` | Kutilmoqda / Sensor xatosi indikatori |
| **Yashil LED** | `GPIO4` | Me’yoriy holat indikatori |
| **OLED SDA / SCL** | `GPIO5` / `GPIO6` | I2C (`0x3C` yoki `0x3D`) |
| **Tugma** | `GPIO7` → `GND` | `INPUT_PULLUP` (sahifa almashtirish) |
| **DHT11** | `GPIO10` | 3.3V tortuvchi (pull-up) rezistor bilan |

---

## 4. Arxitektura

```mermaid
flowchart LR
    S[DHT11 + LDR Sensorlar] -->|FreeRTOS + 12s Oyna| MCU[ESP32-C3 Super Mini]
    MCU -->|I2C| OLED[SSD1306 128x64 OLED]
    MCU -->|GPIO| LED[LEDlar + Buzzer]
    MCU -->|Wi-Fi AP + HTTP /api/data| WEB[Mobil Brauzer Dashboard]
```

---

## 5. O‘rnatish va Yuklash (Arduino IDE)

1. **Plata sozlamalari:**
   - Board: **ESP32C3 Dev Module**
   - USB CDC On Boot: **Enabled**
   - Partition Scheme: **Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)**
2. **Kerakli kutubxonalar (Library Manager):**
   - `Adafruit GFX Library`
   - `Adafruit SSD1306`
   - `Adafruit BusIO`
   - `DHT sensor library` (Adafruit)
   - `Adafruit Unified Sensor`
3. `LP2.3.0.ino` faylini ochib, plataga yuklang (Upload).

---

## 6. Foydalanish tartibi

1. Qurilmani quvvatga ulang.
2. Telefonda Wi-Fi orqali **`LP`** tarmog‘iga ulaning (parol: **`12345678`**).
3. Brauzerda **`http://192.168.4.1/`** yoki **`http://lp.local/`** manzilini oching va sensor ko‘rsatkichlarini jonli kuzating.
4. Qurilmadagi tugmani bosib OLED ekrandagi bo‘limlar (`Barchasi` → `Harorat` → `Namlik` → `Qorong‘ilik`) o‘rtasida almashing.
