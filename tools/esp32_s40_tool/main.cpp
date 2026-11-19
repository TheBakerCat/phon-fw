#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

// Пины под плату Wemos LOLIN32 OLED (1-в-1 с текущей распайкой):
constexpr int PIN_DP       = 25; // Пин "25" ──► к жиле DP (USB D+)
constexpr int PIN_DM       = 26; // Пин "26" ──► к жиле DM (USB D-)
constexpr int PIN_BTN      = 0;  // Штатная кнопка BOOT ("0") на плате LOLIN32
constexpr int PIN_OLED_SDA = 5;  // Встроенный OLED SDA
constexpr int PIN_OLED_SCL = 4;  // Встроенный OLED SCL

constexpr uint16_t JL_USB_KEY = 0x16EF;

enum class ToolMode : uint8_t {
  UART_SNIFF = 0, // Слушаем UART RX на DP=25 (115200 или 921600 по кнопке '9'/'u')
  MASKROM_SYNC,   // Умный перехват ребута: ждёт спада DP в LOW >=60 мкс и бьёт 0x16EF в окно MaskROM
  MASKROM_FORCE,  // Принудительный спам 0x16EF с ограничением тока 5 мА (до нажатия BOOT/'l')
  MASKROM_LOCKED, // Шины в High-Z, наушники в MaskROM — можно перетыкать в ПК/Mac
};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
ToolMode g_mode = ToolMode::UART_SNIFF;
uint32_t g_baud = 115200;
uint32_t rxByteCount = 0;
bool rxMarkedOnOled = false;
bool syncSawRunningHigh = false;

static void oledCmd(uint8_t c) {
  Wire.beginTransmission(0x3C);
  Wire.write(0x00);
  Wire.write(c);
  Wire.endTransmission();
}

static void oledDrawPattern(ToolMode mode, bool hasRx) {
  oledCmd(0xA4);
  for (uint8_t page = 0; page < 8; page++) {
    oledCmd(0xB0 + page);
    oledCmd(0x00);
    oledCmd(0x10);
    for (uint8_t chunk = 0; chunk < 8; chunk++) {
      Wire.beginTransmission(0x3C);
      Wire.write(0x40);
      for (uint8_t x = 0; x < 16; x++) {
        uint8_t px = 0x00;
        if (mode == ToolMode::MASKROM_SYNC || mode == ToolMode::MASKROM_FORCE) {
          px = (page == 3 && (x & 2)) ? 0x18 : 0x00;
        } else if (mode == ToolMode::UART_SNIFF) {
          if (page == 2 || page == 5) px = 0x18;
          if (hasRx && page == 3 && (x & 1)) px = 0xFF;
        }
        Wire.write(px);
      }
      Wire.endTransmission();
    }
  }
  if (mode == ToolMode::MASKROM_LOCKED) {
    oledCmd(0xA5); // Весь экран ярко-белый
  }
}

static void oledInit() {
  Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000);
  const uint8_t initSeq[] = {
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0xFF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
  };
  for (uint8_t c : initSeq) oledCmd(c);
}

static void releaseBusHighZ() {
  Serial1.end();
  gpio_reset_pin((gpio_num_t)PIN_DP);
  gpio_reset_pin((gpio_num_t)PIN_DM);
  pinMode(PIN_DP, INPUT);
  pinMode(PIN_DM, INPUT);
}

static void enterUartSniffMode(uint32_t baud) {
  g_baud = baud;
  releaseBusHighZ();
  pinMode(PIN_DM, INPUT);
  Serial1.setRxBufferSize(4096);
  Serial1.begin(g_baud, SERIAL_8N1, PIN_DP, -1);
  g_mode = ToolMode::UART_SNIFF;
  rxByteCount = 0;
  rxMarkedOnOled = false;
  oledDrawPattern(g_mode, false);
  Serial.printf("\n[S40-TOOL] MODE: UART SNIFFER (%lu 8N1 on DP=25)\n", (unsigned long)g_baud);
  Serial.println("  Commands: '9'=921600 baud (read old stuck fw), 'u'=115200 baud, 'm'=MaskROM sync, 'f'=Force spam");
}

static void enterMaskromSyncMode() {
  releaseBusHighZ();
  pinMode(PIN_DM, INPUT);
  pinMode(PIN_DP, INPUT_PULLDOWN);
  delayMicroseconds(50);
  syncSawRunningHigh = (digitalRead(PIN_DP) == HIGH);
  g_mode = ToolMode::MASKROM_SYNC;
  oledDrawPattern(g_mode, false);
  Serial.println("\n[S40-TOOL] MODE: MASKROM RESET-SYNC ARMED!");
  if (syncSawRunningHigh) {
    Serial.println("  Headphones are currently driving DP=HIGH (reboot loop).");
    Serial.println("  Waiting passively for next cpu_reset() (~3.4s) to inject 0x16EF...");
  } else {
    Serial.println("  DP is LOW — injecting 0x16EF for MaskROM entry...");
  }
}

static void enterMaskromForceMode() {
  releaseBusHighZ();
  g_mode = ToolMode::MASKROM_FORCE;
  oledDrawPattern(g_mode, false);
  Serial.println("\n[S40-TOOL] MODE: FORCE 0x16EF SPAM (5mA safe cap)!");
  Serial.println("  Keep connected for 5 seconds, then press BOOT or send 'l' to lock High-Z & swap cable!");
}

static void lockMaskromHighZ() {
  releaseBusHighZ();
  g_mode = ToolMode::MASKROM_LOCKED;
  oledDrawPattern(g_mode, false);
  Serial.println("\n[S40-TOOL] >>> MASKROM LOCKED (High-Z)! SWAP USB-C CABLE TO PC/MAC NOW! <<<");
}

void IRAM_ATTR sendKeyFrame() {
  pinMode(PIN_DP, OUTPUT);
  pinMode(PIN_DM, OUTPUT);
  gpio_set_drive_capability((gpio_num_t)PIN_DP, GPIO_DRIVE_CAP_0);
  gpio_set_drive_capability((gpio_num_t)PIN_DM, GPIO_DRIVE_CAP_0);

  portENTER_CRITICAL(&mux);
  for (int i = 15; i >= 0; i--) {
    REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_DP);
    if ((JL_USB_KEY >> i) & 1) {
      REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_DM);
    } else {
      REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << PIN_DM);
    }
    delayMicroseconds(10);
    REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << PIN_DP);
    delayMicroseconds(10);
  }
  REG_WRITE(GPIO_OUT_W1TC_REG, (1UL << PIN_DP) | (1UL << PIN_DM));
  delayMicroseconds(2);
  portEXIT_CRITICAL(&mux);
}

// Проверяет, что DP остаётся в LOW непрерывно >= 60 мкс (момент p33_soft_reset / выключенных наушников)
static bool waitDpResetLowWindow() {
  pinMode(PIN_DM, INPUT);
  pinMode(PIN_DP, INPUT_PULLDOWN);
  if (digitalRead(PIN_DP) != LOW) {
    syncSawRunningHigh = true;
    return false;
  }
  const uint32_t t0 = micros();
  while ((uint32_t)(micros() - t0) < 65) {
    if (digitalRead(PIN_DP) != LOW) {
      syncSawRunningHigh = true;
      return false;
    }
  }
  return true;
}

static bool pollButtonToggle() {
  if (digitalRead(PIN_BTN) == LOW) {
    delay(40);
    if (digitalRead(PIN_BTN) == LOW) {
      while (digitalRead(PIN_BTN) == LOW) delay(10);
      return true;
    }
  }
  return false;
}

static void pollUsbHostCommands() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch == 'u' || ch == 'U' || ch == '1') enterUartSniffMode(115200);
    else if (ch == '9') enterUartSniffMode(921600);
    else if (ch == 'm' || ch == 'M') enterMaskromSyncMode();
    else if (ch == 'f' || ch == 'F') enterMaskromForceMode();
    else if (ch == 'l' || ch == 'L') lockMaskromHighZ();
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_OFF);
  btStop();
  pinMode(PIN_BTN, INPUT_PULLUP);
  oledInit();
  enterUartSniffMode(115200);
}

void loop() {
  pollUsbHostCommands();

  if (pollButtonToggle()) {
    if (g_mode == ToolMode::UART_SNIFF) enterMaskromSyncMode();
    else if (g_mode == ToolMode::MASKROM_FORCE) lockMaskromHighZ();
    else enterUartSniffMode(115200);
    return;
  }

  if (g_mode == ToolMode::UART_SNIFF) {
    while (Serial1.available() > 0) {
      const uint8_t b = (uint8_t)Serial1.read();
      rxByteCount++;
      if (b == '\r' || b == '\n' || (b >= 0x20 && b <= 0x7E)) {
        Serial.write(b);
      } else if (b != 0x00) {
        Serial.printf("<%02X>", b);
      }
      if (!rxMarkedOnOled && rxByteCount >= 4) {
        rxMarkedOnOled = true;
        oledDrawPattern(g_mode, true);
      }
    }
  } else if (g_mode == ToolMode::MASKROM_SYNC) {
    if (waitDpResetLowWindow()) {
      // Поймали момент сброса (или холодный старт): бьём серией 0x16EF в окно старта MaskROM!
      const int burst = syncSawRunningHigh ? 70 : 1;
      for (int k = 0; k < burst; k++) {
        sendKeyFrame();
      }
      pinMode(PIN_DM, INPUT);
      pinMode(PIN_DP, INPUT_PULLDOWN);
      delayMicroseconds(200);
      if (digitalRead(PIN_DP) == HIGH) {
        // Проверяем, что DP держится стабильно HIGH 3 мс (подтяжка USB MaskROM, а не UART)
        bool steadyHigh = true;
        const uint32_t tCheck = micros();
        while ((uint32_t)(micros() - tCheck) < 3000) {
          if (digitalRead(PIN_DP) == LOW) { steadyHigh = false; break; }
        }
        if (steadyHigh) {
          lockMaskromHighZ();
        }
      }
    }
  } else if (g_mode == ToolMode::MASKROM_FORCE) {
    sendKeyFrame();
  } else {
    delay(10);
  }
}
