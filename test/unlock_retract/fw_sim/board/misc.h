// Host-build stand-in for board/misc.h: a simulated clock
#ifndef __BOARD_MISC_H
#define __BOARD_MISC_H
#include <stdint.h>
extern uint32_t sim_now;
static inline uint32_t timer_read_time(void) { return sim_now; }
static inline uint8_t timer_is_before(uint32_t time1, uint32_t time2)
{
    return (int32_t)(time1 - time2) < 0;
}
#define timer_from_us(us) ((us) * 12)
#endif
