#ifndef HW_CONFIG
#define HW_CONFIG

#define DBH12V_MAX_DUTY        0.98f     /* seller spec */
#define DBH12V_PWM_FREQ_HZ     16000.0f  /* seller recommendation, normal motor */
#define FLYWHEEL_RAMP_TIME_S   2.0f      /* from inertia calculation */
#define DMA_MAX_BLOCK_SIZE 4095

#define ECCENTRIC_TOTAL_STEPS 200u
#define ECCENTRIC_GEAR_RATIO 1.0f
#define TURRET_TOTAL_STEPS 200u
#define TURRET_GEAR_RATIO  3.714f 

#endif