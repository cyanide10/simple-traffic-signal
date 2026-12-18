/* app_config.h - Layer 0 settings (+ DHT11) (Smart Traffic Signal, STM32F103C8T6) */

#ifndef APP_CONFIG_H
#define APP_CONFIG_H


/* ---------- Signal timing (milliseconds, scaled for a demo) ---------- */
#define T_MAIN_MIN_GREEN_MS 8000 /* main road green at least this long */
#define T_YELLOW_MS 3000 /* every yellow */
#define T_ALL_RED_MS 2000 /* all-red clearance between phases */
#define T_SIDE_MIN_GREEN_MS 6000 /* side road green at least this long */
#define T_SIDE_MAX_GREEN_MS 15000 /* side road green never longer */
#define T_SIDE_GAP_MS 2000 /* end side green after 2 s w/o a car */
#define T_PED_WALK_MS 6000 /* steady WALK */
#define T_PED_FLASH_MS 3000 /* flashing WALK = finish crossing */



/* ---------- Vehicle detection (HC-SR04) ------------------------------ */
#define VEHICLE_ON_CM 10 /* closer than this = car present */
#define VEHICLE_OFF_CM 13 /* farther than this = car gone */
#define VEHICLE_CONFIRM_READS 3 /* same answer 3 reads in a row */
#define SONAR_PERIOD_MS 100 /* one reading every 100 ms */



/* ---------- DHT11 temperature / humidity (PB9) ---------------------- */
#define DHT_PERIOD_MS 2000 /* DHT11 can't be read faster than 1 Hz */
#define WET_MODE_ENABLE 1 /* 1 = longer yellow/all-red when humid */
#define WET_RH_ON 85 /* % RH: wet-road timing switches on */
#define WET_RH_OFF 80 /* % RH: ...and off again (hysteresis) */
#define T_WET_EXTRA_MS 1000 /* added to every yellow and all-red */



/* ---------- OLED ----------------------------------------------------- */
#define OLED_PERIOD_MS 250
#endif /* APP_CONFIG_H */