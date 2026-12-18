#ifndef LCD_DISPLAY_H
#define LCD_DISPLAY_H

#include "config.h"

void lcdInit();
void lcdShowMessage(const char *line1, const char *line2, uint32_t nowMs);
void lcdShowScene(uint8_t birdCount, bool hasLargeObject, uint32_t nowMs);
void lcdSleep();
bool lcdIsAwake();
uint32_t lcdRemainingHoldMs(uint32_t nowMs);

#endif