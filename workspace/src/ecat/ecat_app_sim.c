/*
 * Simulation stub of ecat_app.c for normal-mode simulation on the PC
 * (Simulation Target custom code). Fakes the CiA402 states so the state
 * machine can be tested without hardware.
 */
#include "ecat_app.h"

int ecat_init(int8_t mode)
{
    (void)mode;
    return 1;
}

void ecat_step(uint16_t controlword, int16_t target_torque, int8_t mode,
               int target_velocity, uint16_t max_torque,
               uint16_t *statusword, int16_t *torque_actual,
               int8_t *mode_display, int *velocity_actual, int *wkc)
{
    (void)max_torque;
    switch (controlword & 0x8F) {
        case 0x0F: *statusword = 0x0027; break;   /* operation enabled */
        case 0x07: *statusword = 0x0023; break;   /* switched on */
        case 0x06: *statusword = 0x0021; break;   /* ready to switch on */
        default:   *statusword = 0x0040; break;   /* switch on disabled */
    }
    *torque_actual = (*statusword == 0x0027) ? target_torque : 0;
    *mode_display  = mode;
    *velocity_actual = (*statusword == 0x0027 && mode == 3) ? target_velocity : 0;
    if (*statusword == 0x0027) *statusword |= 0x8000;   /* closed loop active */
    *wkc = 3;
}
