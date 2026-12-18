#include "lcd_display.h"
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

static LiquidCrystal_I2C g_lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);
static bool     g_lcdAwake = false;
static uint32_t g_lcdWakeMs = 0UL;
static char     g_lastLine1[LCD_COLS + 1] = {0};
static char     g_lastLine2[LCD_COLS + 1] = {0};
static bool     g_hasPublished = false;

static void formatPaddedRow(const char *src, char outBuf[LCD_COLS + 1]) {
  size_t i = 0U;
  if (src != nullptr) {
    while (i < LCD_COLS && src[i] != '\0') {
      outBuf[i] = src[i];
      i++;
    }
  }
  while (i < LCD_COLS) {
    outBuf[i++] = ' ';
  }
  outBuf[LCD_COLS] = '\0';
}

void lcdInit() {
  Wire.setPins(PIN_I2C_SDA, PIN_I2C_SCL);
  g_lcd.init();
  Wire.setClock(LCD_I2C_FREQ_HZ);
  g_lcd.display();
  g_lcd.backlight();
  g_lcdAwake     = true;
  g_lcdWakeMs    = millis();
  g_lastLine1[0] = '\0';
  g_lastLine2[0] = '\0';
  g_hasPublished = false;
}

void lcdShowMessage(const char *line1, const char *line2, uint32_t nowMs) {
  const char *s1 = (line1 != nullptr) ? line1 : "";
  const char *s2 = (line2 != nullptr) ? line2 : "";

  if (g_hasPublished &&
      strncmp(s1, g_lastLine1, LCD_COLS) == 0 &&
      strncmp(s2, g_lastLine2, LCD_COLS) == 0) {
    return;
  }

  g_hasPublished = true;
  strncpy(g_lastLine1, s1, LCD_COLS);
  g_lastLine1[LCD_COLS] = '\0';
  strncpy(g_lastLine2, s2, LCD_COLS);
  g_lastLine2[LCD_COLS] = '\0';

  if (!g_lcdAwake) {
    g_lcd.display();
    g_lcd.backlight();
    g_lcdAwake = true;
  }
  g_lcdWakeMs = nowMs;

  char row0[LCD_COLS + 1];
  char row1[LCD_COLS + 1];
  formatPaddedRow(g_lastLine1, row0);
  formatPaddedRow(g_lastLine2, row1);

  g_lcd.setCursor(0, 0);
  g_lcd.print(row0);
  g_lcd.setCursor(0, 1);
  g_lcd.print(row1);

  if (g_lastLine2[0] != '\0') {
    Serial.printf("%s | %s\r\n", g_lastLine1, g_lastLine2);
  } else {
    Serial.printf("%s\r\n", g_lastLine1);
  }
}

void lcdShowScene(uint8_t birdCount, bool hasLargeObject, uint32_t nowMs) {
  char countBuf[LCD_COLS + 1];

  if (birdCount > 0U && hasLargeObject) {
    snprintf(countBuf, sizeof(countBuf), "Birds: %u", (unsigned)birdCount);
    lcdShowMessage("Bird + LargeObj", countBuf, nowMs);
  } else if (hasLargeObject) {
    lcdShowMessage("Large object", "", nowMs);
  } else if (birdCount > 0U) {
    snprintf(countBuf, sizeof(countBuf), "Birds: %u", (unsigned)birdCount);
    lcdShowMessage("Bird on rail", countBuf, nowMs);
  } else {
    lcdShowMessage("Monitoring", "Birds: 0", nowMs);
  }
}

void lcdSleep() {
  if (g_lcdAwake) {
    g_lcd.noDisplay();
    g_lcd.noBacklight();
    g_lcdAwake = false;
  }
}

bool lcdIsAwake() {
  return g_lcdAwake;
}

uint32_t lcdRemainingHoldMs(uint32_t nowMs) {
  if (!g_lcdAwake) return 0UL;
  uint32_t elapsed = nowMs - g_lcdWakeMs;
  if (elapsed >= LCD_DISPLAY_HOLD_MS) return 0UL;
  return LCD_DISPLAY_HOLD_MS - elapsed;
}