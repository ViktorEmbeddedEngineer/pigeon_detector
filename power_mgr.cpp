#include "power_mgr.h"
#include <esp_sleep.h>
#include <driver/gpio.h>

void powerInit() {
  pinMode(PIN_TOF_INT, INPUT_PULLUP);
}

WakeReason powerEnterLightSleep(bool enableTimerWake, uint32_t timerMs) {
  if (digitalRead(PIN_TOF_INT) == LOW) {
    return WAKE_TOF_INT;
  }

  digitalWrite(PIN_TOF_CS, HIGH);
  digitalWrite(PIN_TOF_LPN, HIGH);
  gpio_hold_en((gpio_num_t)PIN_TOF_CS);
  gpio_hold_en((gpio_num_t)PIN_TOF_LPN);

  gpio_wakeup_enable((gpio_num_t)PIN_TOF_INT, GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();

  if (enableTimerWake && timerMs > 0UL) {
    esp_sleep_enable_timer_wakeup((uint64_t)timerMs * 1000ULL);
  } else {
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
  }

  Serial.flush();
  esp_light_sleep_start();

  gpio_hold_dis((gpio_num_t)PIN_TOF_CS);
  gpio_hold_dis((gpio_num_t)PIN_TOF_LPN);

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  if (cause == ESP_SLEEP_WAKEUP_GPIO || digitalRead(PIN_TOF_INT) == LOW) {
    return WAKE_TOF_INT;
  }
  if (cause == ESP_SLEEP_WAKEUP_TIMER) {
    return WAKE_TIMER;
  }
  return WAKE_OTHER;
}