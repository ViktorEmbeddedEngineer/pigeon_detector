#ifndef CONFIG_H
#define CONFIG_H

#ifdef ARDUINO
  #include <Arduino.h>
#else
  #include <stdint.h>
  #include <stdbool.h>
  #include <stddef.h>
  #include <stdio.h>
  #include <string.h>
  #include <math.h>
#endif

#define SERIAL_BAUD_RATE               115200UL

#define PIN_I2C_SDA                    1
#define PIN_I2C_SCL                    3
#define LCD_I2C_ADDR                   0x27
#define LCD_COLS                       16
#define LCD_ROWS                       2
#define LCD_I2C_FREQ_HZ                100000UL
#define LCD_DISPLAY_HOLD_MS            5000UL

#define PIN_SPI_SCK                    6
#define PIN_SPI_MOSI                   7
#define PIN_SPI_MISO                   2
#define PIN_TOF_CS                     10
#define PIN_TOF_LPN                    5
#define PIN_TOF_INT                    4

#define TOF_SPI_FREQ_HZ                3000000UL

#define TOF_AUTO_FREQ_HZ               2
#define TOF_AUTO_INTEG_MS              10
#define TOF_CONT_FREQ_HZ               10

#define TOF_ACCEPT_STATUS              5U
#define TOF_MAX_SIGMA_MM               35U

#define TOF_BG_LEARN_FRAMES_8X8        20
#define TOF_BG_LEARN_FRAMES_4X4        6
#define TOF_MIN_VALID_BG_MM            300
#define TOF_THRESH_FLOOR_MM            250
#define TOF_WAKE_DELTA_MM              100

#define DETECT_MIN_DIST_MM             500
#define DETECT_MAX_DIST_MM             1500
#define DETECT_FG_DELTA_MM             100
#define TOF_OPEN_SKY_BG_MM             (DETECT_MAX_DIST_MM + DETECT_FG_DELTA_MM)

#define DETECT_CLUSTER_DEPTH_TOL_MM    220
#define DETECT_FAR_SINGLE_ZONE_MM      1350
#define DETECT_MIN_ZONES               2
#define DETECT_MAX_ZONES_HALF          32
#define DETECT_MAX_EDGES               3

#define ROI_ROW_MIN                    2
#define ROI_ROW_MAX                    5
#define ROI_COL_MIN                    0
#define ROI_COL_MAX                    7

#define SIGNAL_REF_FULL_AT_1M          120.0f

#define DETECT_AREA_MIN_CM2            220.0f
#define DETECT_AREA_MAX_CM2            950.0f
#define DETECT_SIDE_MIN_CM             12.0f
#define DETECT_SIDE_MAX_CM             40.0f
#define DETECT_MAX_ASPECT_RATIO        2.5f
#define DETECT_LARGE_MIN_ZONES         4U
#define DETECT_LARGE_ROI_SPAN_ROWS     4U

#define DETECT_MAX_CLUSTERS            8U
#define DETECT_MAX_TRACKS              8U

#define DETECT_HOLD_MS                 1000UL
#define DETECT_MAX_GAP_MS              250UL
#define DETECT_MIN_VALID_FRAMES        8U
#define DETECT_CONFIRM_DROP_FRAMES     3U
#define DETECT_MAX_ANCHOR_SHIFT_Z      1.8f
#define DETECT_MAX_ANCHOR_SHIFT_CM     12.0f
#define DETECT_CONFIRMED_MATCH_Z       2.2f
#define DETECT_CONFIRMED_MATCH_CM      18.0f
#define DETECT_MAX_DEPTH_STD_CM        6.0f

#define VERIFY_TIMEOUT_MS              3500UL
#define VERIFY_EMPTY_EXIT_FRAMES       3U
#define VERIFY_SETTLE_FRAMES           3U
#define OCCUPANCY_CHECK_INTERVAL_MS    10000UL
#define CLUTTER_CHECK_INTERVAL_MS      30000UL
#define CHECK_TIMEOUT_MS               600UL
#define TEMP_BG_REJECT_LIMIT           3U
#define TEMP_BG_CLEAR_TOL_MM           80
#define FAULT_RETRY_INTERVAL_MS        2000UL

#endif