/*
 * SOEM OS abstraction for STM32H7 bare metal (no RTOS).
 * Time base: DWT cycle counter at CPU_MHZ, accumulated into a 64-bit
 * microsecond clock (the 32-bit counter wraps every 10.7 s at 400 MHz).
 */
#include "osal.h"
#include "stm32h7xx.h"

#define CPU_MHZ 400u

static uint64_t us_total;
static uint32_t last_cyc;
static int      init_done;

static uint64_t now_us(void)
{
    uint32_t c, d;
    if (!init_done) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->LAR = 0xC5ACCE55;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        last_cyc = 0;
        init_done = 1;
    }
    c = DWT->CYCCNT;
    d = c - last_cyc;
    us_total += d / CPU_MHZ;
    last_cyc = c - (d % CPU_MHZ);   /* keep the remainder for next call */
    return us_total;
}

int osal_usleep(uint32 usec)
{
    uint64_t t = now_us() + usec;
    while (now_us() < t) { }
    return 0;
}

ec_timet osal_current_time(void)
{
    uint64_t t = now_us();
    ec_timet r;
    r.sec  = (uint32)(t / 1000000u);
    r.usec = (uint32)(t % 1000000u);
    return r;
}

void osal_time_diff(ec_timet *start, ec_timet *end, ec_timet *diff)
{
    int64_t d = ((int64_t)end->sec - (int64_t)start->sec) * 1000000
              + ((int64_t)end->usec - (int64_t)start->usec);
    if (d < 0) d = 0;
    diff->sec  = (uint32)(d / 1000000);
    diff->usec = (uint32)(d % 1000000);
}

void osal_timer_start(osal_timert *self, uint32 timeout_us)
{
    uint64_t t = now_us() + timeout_us;
    self->stop_time.sec  = (uint32)(t / 1000000u);
    self->stop_time.usec = (uint32)(t % 1000000u);
}

boolean osal_timer_is_expired(osal_timert *self)
{
    uint64_t stop = (uint64_t)self->stop_time.sec * 1000000u + self->stop_time.usec;
    return (boolean)(now_us() >= stop);
}

/* No threads on bare metal: SOEM only uses these in its examples. */
int osal_thread_create(void *thandle, int stacksize, void *func, void *param)
{
    (void)thandle; (void)stacksize; (void)func; (void)param;
    return 0;
}

int osal_thread_create_rt(void *thandle, int stacksize, void *func, void *param)
{
    (void)thandle; (void)stacksize; (void)func; (void)param;
    return 0;
}
