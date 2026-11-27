/**
  ******************************************************************************
  * @file    foc_utils.h
  * @brief   Math helpers for the FOC implementation.
  *
  * The sine look-up table and the angle reduction are derived from the
  * SimpleFOC project (MIT licence) and were re-authored for this board.
  ******************************************************************************
  */
#ifndef __FOC_UTILS_H
#define __FOC_UTILS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* -------------------------------------------------------------------------
 * Constants (all float, no double math on the M3)
 * ---------------------------------------------------------------------- */
#define _PI             3.14159265359f
#define _PI_2           1.57079632679f
#define _PI_3           1.04719755120f
#define _PI_6           0.52359877560f
#define _2PI            6.28318530718f
#define _3PI_2          4.71238898038f
#define _SQRT2          1.41421356237f
#define _SQRT3          1.73205080757f
#define _SQRT3_2        0.86602540378f
#define _1_SQRT3        0.57735026919f
#define _2_SQRT3        1.15470053838f
#define _120_D2R        2.09439510239f

/* -------------------------------------------------------------------------
 * Small helpers
 * ---------------------------------------------------------------------- */
#define _sign(a)        (((a) < 0) ? -1 : 1)
#define _round(x)       (((x) >= 0.0f) ? (int32_t)((x) + 0.5f) : (int32_t)((x) - 0.5f))
#define _constrain(amt, low, high) \
    (((amt) < (low)) ? (low) : (((amt) > (high)) ? (high) : (amt)))
#define _isset(a)       ((a) != 0)

/* -------------------------------------------------------------------------
 * Data types
 * ---------------------------------------------------------------------- */
typedef struct
{
    float d;
    float q;
} DQVoltage_s;

typedef struct
{
    float d;
    float q;
} DQCurrent_s;

typedef struct
{
    float a;
    float b;
    float c;
} PhaseCurrent_s;

/* -------------------------------------------------------------------------
 * Functions
 * ---------------------------------------------------------------------- */
/**
  * @brief Enable the Cortex-M3 DWT cycle counter as a microsecond timebase.
  *
  * CYCCNT runs at the core clock (64 MHz), so one microsecond is 64 ticks.
  * The 32-bit counter wraps every ~67 s, which is handled by unsigned
  * subtraction at every call site.
  */
void FOC_TimeInit(void);

/** @brief Free running microsecond counter (wraps every ~71 min). */
uint32_t FOC_Micros(void);

float _sin(float a);
float _cos(float a);
float _normalizeAngle(float angle);
float _electricalAngle(float shaft_angle, int pole_pairs);
float _sqrt(float number);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_UTILS_H */