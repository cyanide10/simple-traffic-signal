#ifndef TRAFFIC_H
#define TRAFFIC_H

#include <stdint.h>

#define TF_TICK_MS 10u
#define TF_MS(ms) ((uint32_t)(ms) / TF_TICK_MS) /* ms -> ticks */

typedef enum {
ST_MAIN_GREEN = 0,
ST_MAIN_YELLOW,
ST_ALL_RED,
ST_SIDE_GREEN,
ST_SIDE_YELLOW,
ST_PED_WALK,
ST_PED_FLASH,
ST_COUNT
} tf_state_t;

typedef enum { FROM_MAIN = 0, FROM_SIDE, FROM_PED, FROM_OTHER } tf_from_t;

typedef struct {
uint8_t vehicle; /* 1 = car waiting at side road (debounced) */
uint8_t ped_press; /* 1 for one tick: PED button pressed */
uint8_t wet; /* 1 = humid: use longer yellow + all-red */
} tf_in_t;

typedef struct {
uint8_t main_r, main_y, main_g;
uint8_t side_r, side_y, side_g;
uint8_t ped_red, ped_walk;
} tf_out_t;

typedef struct {
tf_state_t state;
tf_from_t from; /* which phase the current ALL_RED came from */
uint32_t t; /* ticks spent in current state */
uint32_t now; /* free-running tick counter */
uint32_t gap; /* ticks with no car during SIDE_GREEN */
uint8_t side_demand; /* a car has asked for the side road */
uint8_t ped_req; /* a pedestrian has asked to cross */
uint8_t wet; /* latest wet input */
uint8_t slow; /* this yellow/all-red uses wet timing */
tf_out_t out;
} tf_t;

void tf_init(tf_t *tf);
void tf_step(tf_t *tf, const tf_in_t *in);
uint32_t tf_seconds_left(const tf_t *tf); /* 0 = no countdown */
const char *tf_state_name(tf_state_t s);


/* HC-SR04 filter: raw cm readings -> clean yes/no */
typedef struct { uint8_t present; uint8_t count; } tf_vfilt_t;
uint8_t tf_vehicle_filter(tf_vfilt_t *f, uint32_t cm);


/* Button debouncer: returns 1 once per press (30 ms of steady LOW) */
typedef struct { uint8_t stable; uint8_t cnt; } tf_btn_t;
uint8_t tf_button_pressed(tf_btn_t *b, uint8_t raw_pressed);
#endif /* TRAFFIC_H */