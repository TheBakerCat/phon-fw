#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include "driver/gpio.h"
#include "soc/gpio_reg.h"

// Пины под плату Wemos LOLIN32 OLED (совместимо 1-в-1 с текущей распайкой):
constexpr int PIN_DP       = 25; // Пин "25" ──► к жиле DP (USB D+)
constexpr int PIN_DM       = 26; // Пин "26" ──► к жиле DM (USB D-)
constexpr int PIN_BTN      = 0;  // Штатная кнопка BOOT ("0") на плате LOLIN32
constexpr int PIN_OLED_SDA = 5;  // Встроенный OLED SDA
constexpr int PIN_OLED_SCL = 4;  // Встроенный OLED SCL

constexpr uint16_t JL_USB_KEY   = 0x16EF;
constexpr uint32_t S40_BAUDRATE = 115200;

enum class ToolMode : uint8_t {
  UART_SNIFF = 0, // По умолчанию: слушаем 115200 8N1 на DP=25 (наушники стартуют сами!)
  MASKROM_ARMED,  // Генерация ключа 0x16EF на DP=25/DM=26 для входа в MaskROM
  MASKROM_LOCKED, // Наушники в MaskROM (шины в High-Z, можно перетыкать кабель в Mac)
};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
ToolMode g_mode = ToolMode::UART_SNIFF;
int highConfirmCount = 0;
uint32_t rxByteCount = 0;
bool rxMarkedOnOled = false;

static void oledCmd(uint8_t c) {
  Wire.beginTransmission(0x3C);
  Wire.write(0x00);
  Wire.write(c);
  Wire.endTransmission();
}

// Простая визуальная индикация режима без шрифтовых библиотек:
// - UART_SNIFF     : две ровные горизонтальные линии (ждём лог 115200 на D+)
// - UART RX ACTIVE : три линии (пришли данные от наушников!)
// - MASKROM_ARMED  : одна пунктирная линия по центру (активен ключ 0x16EF)
// - MASKROM_LOCKED : весь экран ярко-белый (0xA5) — перетыкайте в Mac!
static void oledDrawPattern(ToolMode mode, bool hasRx) {
  oledCmd(0xA4); // Нормальный режим отображения RAM
  for (uint8_t page = 0; page < 8; page++) {
    oledCmd(0xB0 + page);
    oledCmd(0x00);
    oledCmd(0x10);
    for (uint8_t chunk = 0; chunk < 8; chunk++) {
      Wire.beginTransmission(0x3C);
      Wire.write(0x40);
      for (uint8_t x = 0; x < 16; x++) {
        uint8_t px = 0x00;
        if (mode == ToolMode::MASKROM_ARMED) {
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
    oledCmd(0xA5); // Весь экран белый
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

static void enterUartSniffMode() {
  releaseBusHighZ();
  pinMode(PIN_DM, INPUT); // DM строго в High-Z
  Serial1.setRxBufferSize(4096);
  Serial1.begin(S40_BAUDRATE, SERIAL_8N1, PIN_DP, -1);
  g_mode = ToolMode::UART_SNIFF;
  highConfirmCount = 0;
  rxByteCount = 0;
  rxMarkedOnOled = false;
  oledDrawPattern(g_mode, false);
  Serial.println("\n=======================================================");
  Serial.println("[S40-TOOL] MODE: UART SNIFFER (115200 8N1 RX on DP=25)");
  Serial.println("  -> Plug headphones in (or press Power on headphones).");
  Serial.println("  -> Press BOOT button (or send 'm') for MASKROM 0x16EF.");
  Serial.println("=======================================================");
}

static void enterMaskromArmedMode() {
  releaseBusHighZ();
  g_mode = ToolMode::MASKROM_ARMED;
  highConfirmCount = 0;
  oledDrawPattern(g_mode, false);
  Serial.println("\n=======================================================");
  Serial.println("[S40-TOOL] MODE: MASKROM ARMED (0x16EF on DP=25/DM=26)");
  Serial.println("  -> Waiting for headphones to enter MaskROM...");
  Serial.println("  -> Press BOOT button (or send 'u') for UART SNIFFER.");
  Serial.println("=======================================================");
}

void IRAM_ATTR sendKeyFrame() {
  pinMode(PIN_DP, OUTPUT);
  pinMode(PIN_DM, OUTPUT);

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
    if (ch == 'm' || ch == 'M') {
      enterMaskromArmedMode();
    } else if (ch == 'u' || ch == 'U') {
      enterUartSniffMode();
    }
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_OFF);
  btStop();

  pinMode(PIN_BTN, INPUT_PULLUP);
  oledInit();
  enterUartSniffMode();
}

void loop() {
  pollUsbHostCommands();

  if (pollButtonToggle()) {
    if (g_mode == ToolMode::UART_SNIFF) {
      enterMaskromArmedMode();
    } else {
      enterUartSniffMode();
    }
    return;
  }

  if (g_mode == ToolMode::UART_SNIFF) {
    while (Serial1.available() > 0) {
      const uint8_t b = (uint8_t)Serial1.read();
      rxByteCount++;
      if (b == '\r' || b == '\n' || (b >= 0x20 && b <= 0x7E)) {
        Serial.write(b);
      } else if (b != 0x00) {
        // Непечатные байты (кроме 0x00 во время 25ms USB SE0 reset) выводим в hex
        Serial.printf("<%02X>", b);
      }
      if (!rxMarkedOnOled && rxByteCount >= 4) {
        rxMarkedOnOled = true;
        oledDrawPattern(g_mode, true);
      }
    }
  } else if (g_mode == ToolMode::MASKROM_ARMED) {
    sendKeyFrame();
    pinMode(PIN_DM, INPUT);
    pinMode(PIN_DP, INPUT_PULLDOWN);
    delayMicroseconds(120);

    if (digitalRead(PIN_DP) == HIGH) {
      highConfirmCount++;
      if (highConfirmCount >= 3) {
        releaseBusHighZ();
        g_mode = ToolMode::MASKROM_LOCKED;
        oledDrawPattern(g_mode, false);
        Serial.println("[S40-TOOL] >>> UBOOT/MASKROM DETECTED! SWAP USB-C CABLE TO MAC NOW! <<<");
        Serial.println("[S40-TOOL] (After flashing on Mac, press BOOT or send 'u' to sniff boot log)");
      }
    } else {
      highConfirmCount = 0;
    }
  } else {
    delay(10);
  }
}
