#ifndef ECAT_APP_H
#define ECAT_APP_H
#include <stdint.h>

/* Plain C types only: also used by the Simulation Target (ecat_app_sim.c).
   int (not int32_t) for 32-bit values: matches Simulink int32_T on ARM and PC. */
int ecat_init(int8_t mode);   /* >0: slaves in OP, <0: error code (see ecat_app.c) */
void ecat_step(uint16_t controlword, int16_t target_torque, int8_t mode,
               uint16_t *statusword, int16_t *torque_actual,
               int8_t *mode_display, int *wkc);

#endif
