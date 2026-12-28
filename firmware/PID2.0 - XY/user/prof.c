#include "prof.h"

Prof_t g_prof;

void prof_init(void)
{
    PROF_DEMCR    |= 0x01000000u;   /* TRCENA：使能 DWT */
    PROF_CYCCNT    = 0;
    PROF_DWT_CTRL |= 1u;            /* CYCCNTENA：启动计数 */
}
