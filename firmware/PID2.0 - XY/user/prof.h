#ifndef PROF_H
#define PROF_H

#include "zf_common_headfile.h"

/* ============================================================
 * DWT cycle counter probe (CM7 internal, no pins needed)
 * 240MHz: microseconds = cycles / 240
 * Usage: PROF_BEGIN(tag); code; PROF_END(tag, field);
 * C-SPY: View -> Live Watch -> add g_prof
 * ============================================================ */

#define PROF_DEMCR      (*(volatile uint32 *)0xE000EDFC)
#define PROF_DWT_CTRL   (*(volatile uint32 *)0xE0001000)
#define PROF_CYCCNT     (*(volatile uint32 *)0xE0001004)

typedef struct {
    uint32 isr0_cycles, isr0_max;   /* pit0_ch0 whole tick (10ms) */
    uint32 imu_cycles,  imu_max;    /* imu_app_sample inside it */
    uint32 vofa_cycles, vofa_max;   /* vofa_send one frame */
    uint32 isp_cycles,  isp_max;    /* isp_task one slice */
} Prof_t;

extern Prof_t g_prof;

void prof_init(void);

/* single-line macros, nestable with distinct tags (a/b) */
#define PROF_BEGIN(tag)        uint32 _pt_##tag = PROF_CYCCNT
#define PROF_END(tag, field)   g_prof.field##_cycles = PROF_CYCCNT - _pt_##tag; \
                               if(g_prof.field##_cycles > g_prof.field##_max) g_prof.field##_max = g_prof.field##_cycles

#endif /* PROF_H */
