#include "traffic.h"
#include "app_config.h"
#define K_MAIN_MIN TF_MS(T_MAIN_MIN_GREEN_MS)
#define K_YELLOW TF_MS(T_YELLOW_MS)
#define K_ALL_RED TF_MS(T_ALL_RED_MS)
#define K_SIDE_MIN TF_MS(T_SIDE_MIN_GREEN_MS)
#define K_SIDE_MAX TF_MS(T_SIDE_MAX_GREEN_MS)
#define K_SIDE_GAP TF_MS(T_SIDE_GAP_MS)
#define K_WALK TF_MS(T_PED_WALK_MS)
#define K_FLASH TF_MS(T_PED_FLASH_MS)
#define K_WET_EXTRA TF_MS(T_WET_EXTRA_MS)
/* yellow and all-red get longer when the road is wet (decided on entry) */
#define K_YEL(tf) (K_YELLOW + ((tf)->slow ? K_WET_EXTRA : 0u))
#define K_RED(tf) (K_ALL_RED + ((tf)->slow ? K_WET_EXTRA : 0u))
static void go(tf_t *tf, tf_state_t s, tf_from_t from)
{
tf->state = s;
tf->from = from;
tf->t = 0;
tf->slow = tf->wet; /* lock wet/dry timing for this phase */
if (s == ST_SIDE_GREEN) { tf->side_demand = 0; tf->gap = 0; }
if (s == ST_PED_WALK) { tf->ped_req = 0; }
}
void tf_init(tf_t *tf)
{
uint8_t *p = (uint8_t *)tf;
uint32_t i;
for (i = 0; i < sizeof(tf_t); i++) p[i] = 0;
go(tf, ST_ALL_RED, FROM_OTHER); /* safe start: all red first */
}
void tf_step(tf_t *tf, const tf_in_t *in)
{
tf->now++;
tf->t++;
tf->wet = in->wet;
/* ---------- 1. register requests ---------- */
if (in->vehicle && tf->state != ST_SIDE_GREEN) tf->side_demand = 1;
if (in->ped_press && tf->state != ST_PED_WALK) tf->ped_req = 1;
/* ---------- 2. state transitions ---------- */
switch (tf->state) {
case ST_MAIN_GREEN:
if (tf->t >= K_MAIN_MIN && (tf->side_demand || tf->ped_req))
go(tf, ST_MAIN_YELLOW, FROM_MAIN);
break;
case ST_MAIN_YELLOW:
if (tf->t >= K_YEL(tf)) go(tf, ST_ALL_RED, FROM_MAIN);
break;
case ST_ALL_RED:
if (tf->t < K_RED(tf)) break;
if (tf->from == FROM_MAIN) {
if (tf->ped_req) go(tf, ST_PED_WALK, FROM_OTHER);
else if (tf->side_demand) go(tf, ST_SIDE_GREEN, FROM_OTHER);
else go(tf, ST_MAIN_GREEN, FROM_OTHER);
} else if (tf->from == FROM_SIDE) {
go(tf, tf->ped_req ? ST_PED_WALK : ST_MAIN_GREEN, FROM_OTHER);
} else { /* after PED, or at start-up */
go(tf, tf->side_demand ? ST_SIDE_GREEN : ST_MAIN_GREEN, FROM_OTHER);
}
break;
case ST_SIDE_GREEN:
if (in->vehicle) tf->gap = 0; else tf->gap++;
if (tf->t >= K_SIDE_MAX) go(tf, ST_SIDE_YELLOW, FROM_SIDE);
else if (tf->t >= K_SIDE_MIN && tf->gap >= K_SIDE_GAP) go(tf, ST_SIDE_YELLOW, FROM_SIDE);
break;
case ST_SIDE_YELLOW:
if (tf->t >= K_YEL(tf)) go(tf, ST_ALL_RED, FROM_SIDE);
break;
case ST_PED_WALK:
if (tf->t >= K_WALK) go(tf, ST_PED_FLASH, FROM_PED);
break;
case ST_PED_FLASH:
default:
if (tf->t >= K_FLASH) go(tf, ST_ALL_RED, FROM_PED);
break;
}
/* ---------- 3. lamps ---------- */
{
tf_out_t *o = &tf->out;
uint8_t blink = (uint8_t)(((tf->now / 25u) & 1u) == 0u); /* 2 Hz */
o->main_r = 1; o->main_y = 0; o->main_g = 0;
o->side_r = 1; o->side_y = 0; o->side_g = 0;
o->ped_red = 1; o->ped_walk = 0;
switch (tf->state) {
case ST_MAIN_GREEN: o->main_r = 0; o->main_g = 1; break;
case ST_MAIN_YELLOW: o->main_r = 0; o->main_y = 1; break;
case ST_SIDE_GREEN: o->side_r = 0; o->side_g = 1; break;
case ST_SIDE_YELLOW: o->side_r = 0; o->side_y = 1; break;
case ST_PED_WALK: o->ped_red = 0; o->ped_walk = 1; break;
case ST_PED_FLASH: o->ped_red = 0; o->ped_walk = blink; break;
case ST_ALL_RED:
default: break; /* everything red */
}
}
}
static uint32_t secs(uint32_t total, uint32_t t)
{
return (t >= total) ? 0u : (total - t + 99u) / 100u; /* round up */
}
uint32_t tf_seconds_left(const tf_t *tf)
{
switch (tf->state) {
case ST_MAIN_GREEN: return secs(K_MAIN_MIN, tf->t);
case ST_MAIN_YELLOW:
case ST_SIDE_YELLOW: return secs(K_YEL(tf), tf->t);
case ST_ALL_RED: return secs(K_RED(tf), tf->t);
case ST_SIDE_GREEN: return secs(K_SIDE_MAX, tf->t);
case ST_PED_WALK: return secs(K_WALK, tf->t) + (K_FLASH / 100u);
case ST_PED_FLASH: return secs(K_FLASH, tf->t);
default: return 0u;
}
}
const char *tf_state_name(tf_state_t s)
{
static const char *const names[ST_COUNT] = {
"MAIN GREEN", "MAIN YELLOW", "ALL RED", "SIDE GREEN",
"SIDE YELLOW", "PED WALK", "PED FINISH"
};
return (s < ST_COUNT) ? names[s] : "?";
}
uint8_t tf_vehicle_filter(tf_vfilt_t *f, uint32_t cm)
{
uint8_t near = (uint8_t)(cm >= 2u && cm < VEHICLE_ON_CM);
uint8_t far = (uint8_t)(cm < 2u || cm > VEHICLE_OFF_CM); /* 999 = no echo */
if (!f->present) {
if (near) { if (++f->count >= VEHICLE_CONFIRM_READS) { f->present = 1; f->count = 0; } }
else f->count = 0;
} else {
if (far) { if (++f->count >= VEHICLE_CONFIRM_READS) { f->present = 0; f->count = 0; } }
else f->count = 0;
}
return f->present;
}
uint8_t tf_button_pressed(tf_btn_t *b, uint8_t raw_pressed)
{
if (raw_pressed == b->stable) { b->cnt = 0; return 0u; }
if (++b->cnt < 3u) return 0u; /* 3 equal samples = 30 ms */
b->cnt = 0;
b->stable = raw_pressed;
return b->stable; /* 1 only on the press edge */
}