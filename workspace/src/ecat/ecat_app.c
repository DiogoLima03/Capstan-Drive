/*
 * EtherCAT master application for the capstan drive (STM32 = master,
 * Nanotec C5-E-1-21 = slave 1). Called from Simulink through C Caller blocks:
 *   ecat_init(mode)  once, in an Initialize Function subsystem
 *   ecat_step(...)   every 1 ms base-rate step
 *
 * PDO mapping written by SDO in PRE-OP (PO2SOconfig hook):
 *   RxPDO 1600h: Controlword (6040h) u16, Target torque (6071h) i16, Modes of operation (6060h) i8,
 *                Target velocity (60FFh) i32, Max torque (6072h) u16
 *   TxPDO 1A00h: Statusword (6041h) u16, Torque actual value (6077h) i16, Modes of operation display (6061h) i8,
 *                Velocity actual value (606Ch) i32
 * Velocities in rpm (drive default user unit). Max torque 0 from Simulink is sent as 1000 (100 %).
 * Torque values in per mille of rated current 203Bh:01 (5600 mA).
 *
 * ecat_init return codes:
 *    n > 0  number of slaves, all in OP
 *   -11/-12/-13  Ethernet: HAL_ETH_Init failed / no link (cable, PHY) / HAL_ETH_Start failed
 *   -1   ec_init failed for another reason
 *   -21  no slaves: no frame could be sent
 *   -22  no slaves: MAC sent frames, nothing at all came back (cable port, drive, TX_EN pin)
 *   -24  no slaves: MAC sent no good frames (TXD0/TXD1/TX_EN pins)
 *   -25  no slaves: frames came back with CRC errors (RXD0/RXD1/CRS_DV pins)
 *   -26  no slaves: frames came back but the Rx DMA dropped them
 *   <= -1000000  OP reached but drive not ready: -(1000000 + error number*100000 + error code), from 1003h:01
 *   <= -1000  OP refused: -(state*1000 + AL status code), see ecat_app.c
 *   -27  no slaves: an Ethernet pin is not in Ethernet (AF11) mode
 *   -23  no slaves: frames came back, but no slave processed them
 *   -3   slave 1 is not a C5-E (vendor 0x26C, product 0x4E)
 *   -4   one or more PDO-mapping SDO writes refused
 *   -5   SAFE-OP not reached
 *   -6   process image smaller than expected (mapping not applied)
 *   -7   OP not reached
 */
#include "ecat_app.h"
#include "ethercat.h"
#include <string.h>

#define C5E_VENDOR   0x0000026Cu
#define C5E_PRODUCT  0x0000004Eu
#define SLAVE        1
#ifndef EC_TIMEOUTMON
#define EC_TIMEOUTMON 500   /* us, as in SOEM simple_test */
#endif
#define RX_TIMEOUT_US 200            /* wait for the frame to come back */
#define DC_CYCLE_NS  1000000u        /* SYNC0 1 ms */
#define DC_SHIFT_NS  250000          /* from ESI C5-E-1-21.xml */

typedef struct PACKED { uint16 cw; int16 tq; int8 mode; int32 vel; uint16 maxtq; } rxpdo_t;  /* master -> drive */
typedef struct PACKED { uint16 sw; int16 tq; int8 mode; int32 vel; } txpdo_t;  /* drive -> master */

extern int stm32_eth_last_error;
int stm32_eth_diag(void);
int stm32_eth_pins_ok(void);
extern unsigned stm32_eth_tx_ok, stm32_eth_tx_err, stm32_eth_rx_frames;

static uint8 IOmap[128];
static int8  g_mode;
static int   g_sdo_fail;
static int   g_ok;
static int   g_port_open;           /* ec_init succeeded: frames can be sent */
static int   g_probe_cnt, g_probe_wkc = -1;
static int   g_recover_cnt;
static int   g_cw_zero;
uint32       g_submode;             /* 3202h as read at start-up */
static int   g_need_op;             /* drive must still be put into OP */
uint16       g_al_state;            /* last AL state read from the drive */
int          g_late_init;           /* result of a late ecat_init (drive came up after the board) */
static int   g_late_tries;
unsigned     g_reconfigs;           /* full re-configurations after a drive power cycle */
unsigned     g_recoveries;          /* how often the drive had to be brought back to OP */

/* ---- SDO helpers: count every write that does not return wkc 1 ---- */
static void sdo_u8(uint16 s, uint16 idx, uint8 sub, uint8 v)
{ if (ec_SDOwrite(s, idx, sub, FALSE, sizeof v, &v, EC_TIMEOUTRXM) != 1) g_sdo_fail++; }
static void sdo_i8(uint16 s, uint16 idx, uint8 sub, int8 v)
{ if (ec_SDOwrite(s, idx, sub, FALSE, sizeof v, &v, EC_TIMEOUTRXM) != 1) g_sdo_fail++; }
static void sdo_u16(uint16 s, uint16 idx, uint8 sub, uint16 v)
{ if (ec_SDOwrite(s, idx, sub, FALSE, sizeof v, &v, EC_TIMEOUTRXM) != 1) g_sdo_fail++; }
static void sdo_u32(uint16 s, uint16 idx, uint8 sub, uint32 v)
{ if (ec_SDOwrite(s, idx, sub, FALSE, sizeof v, &v, EC_TIMEOUTRXM) != 1) g_sdo_fail++; }

/* Called by SOEM in PRE-OP, before it reads the PDO mapping. */
static int c5e_setup(uint16 s)
{
    /* RxPDO 1 */
    sdo_u8 (s, 0x1C12, 0, 0);
    sdo_u8 (s, 0x1600, 0, 0);
    sdo_u32(s, 0x1600, 1, 0x60400010);   /* Controlword (6040h) */
    sdo_u32(s, 0x1600, 2, 0x60710010);   /* Target torque (6071h) */
    sdo_u32(s, 0x1600, 3, 0x60600008);   /* Modes of operation (6060h) */
    sdo_u32(s, 0x1600, 4, 0x60FF0020);   /* Target velocity (60FFh) */
    sdo_u32(s, 0x1600, 5, 0x60720010);   /* Max torque (6072h) */
    sdo_u8 (s, 0x1600, 0, 5);
    sdo_u16(s, 0x1C12, 1, 0x1600);
    sdo_u8 (s, 0x1C12, 0, 1);
    /* TxPDO 1 */
    sdo_u8 (s, 0x1C13, 0, 0);
    sdo_u8 (s, 0x1A00, 0, 0);
    sdo_u32(s, 0x1A00, 1, 0x60410010);   /* Statusword (6041h) */
    sdo_u32(s, 0x1A00, 2, 0x60770010);   /* Torque actual value (6077h) */
    sdo_u32(s, 0x1A00, 3, 0x60610008);   /* Modes of operation display (6061h) */
    sdo_u32(s, 0x1A00, 4, 0x606C0020);   /* Velocity actual value (606Ch) */
    sdo_u8 (s, 0x1A00, 0, 4);
    sdo_u16(s, 0x1C13, 1, 0x1A00);
    sdo_u8 (s, 0x1C13, 0, 1);
    /* Bits forced in 3202h at every start:
         bit 5 (0x20) Real torque: Profile Torque drives the current directly.
         bit 4 (0x10) Auto alignment is NOT used: tested 2026-12-11, the drive
                      stayed in Switched on. The start-up sweep passes the
                      encoder index instead (statusword bit 15 = closed loop). */
#ifndef C5E_SUBMODE_SET
#define C5E_SUBMODE_SET 0x20u
#endif
    /* Motor drive submode select (3202h): set bit 5 "Real torque" so that
       Profile Torque controls the motor current directly instead of running
       a torque-limited velocity loop. Read-modify-write keeps the other bits
       (bit 0 closed loop, bit 6 BLDC). Not saved, so it is set every start. */
    {
        uint32 sub = 0; int sz = sizeof sub;
        if (ec_SDOread(s, 0x3202, 0, FALSE, &sz, &sub, EC_TIMEOUTRXM) == 1) {
            g_submode = sub;
            if ((sub & C5E_SUBMODE_SET) != C5E_SUBMODE_SET)
                sdo_u32(s, 0x3202, 0, sub | C5E_SUBMODE_SET);
        } else g_sdo_fail++;
    }
    /* mode */
    sdo_i8 (s, 0x6060, 0, g_mode);
    if (g_mode == 10) {                  /* CST: interpolation period 1 x 10^-3 s */
        sdo_u8(s, 0x60C2, 1, 1);
        sdo_i8(s, 0x60C2, 2, -3);
    }
    return 1;
}

int ecat_init(int8_t mode)
{
    int i;

    g_ok = 0;
    g_mode = mode;
    g_sdo_fail = 0;
    memset(IOmap, 0, sizeof IOmap);

    if (!g_port_open) {                  /* a late retry from ecat_step keeps the open port */
        if (ec_init("eth0") <= 0)
            return (stm32_eth_last_error < 0) ? (int32_t)(-10 + stm32_eth_last_error) : -1;
        g_port_open = 1;
    }

    /* The drive's EtherCAT port may need a moment after the link comes up:
       retry the slave search every 250 ms for up to 5 s (still before the
       1 ms loop starts, so no overruns). */
    for (i = 0; i < 20; i++) {
        if (ec_config_init(FALSE) > 0) break;
        osal_usleep(250000);
    }
    if (ec_slavecount <= 0) {
        if (stm32_eth_tx_ok == 0)     return -21;   /* no frame could be sent (HAL_ETH_Transmit fails) */
        if (stm32_eth_rx_frames == 0) return stm32_eth_diag();   /* -22/-24/-25/-26, see stm32_eth.c */
        return -23;                                 /* frames came back, but no slave counted */
    }

    if (ec_slave[SLAVE].eep_man != C5E_VENDOR || ec_slave[SLAVE].eep_id != C5E_PRODUCT)
        return -3;

    ec_slave[SLAVE].PO2SOconfig = c5e_setup;
    ec_config_map(&IOmap);
    if (g_sdo_fail) return -4;

    ec_configdc();
    if (g_mode == 10)
        ec_dcsync0(SLAVE, TRUE, DC_CYCLE_NS, DC_SHIFT_NS);

    if (ec_statecheck(0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_SAFE_OP)
        return -5;

    if (ec_slave[SLAVE].Obytes < sizeof(rxpdo_t) || ec_slave[SLAVE].Ibytes < sizeof(txpdo_t))
        return -6;

    /* request OP while cycling process data (the drive needs valid frames) */
    ec_slave[0].state = EC_STATE_OPERATIONAL;
    ec_send_processdata();
    ec_receive_processdata(EC_TIMEOUTRET);
    ec_writestate(0);
    /* keep frames flowing every ~1 ms for up to 3 s (short state checks so the
       drive's process-data watchdog never runs out) */
    for (i = 0; i < 3000; i++) {
        ec_send_processdata();
        ec_receive_processdata(EC_TIMEOUTRET);
        if ((i % 10) == 0 &&
            ec_statecheck(0, EC_STATE_OPERATIONAL, 500) == EC_STATE_OPERATIONAL) break;
        osal_usleep(1000);
    }
    ec_readstate();                      /* refresh ec_slave[1].state (statecheck(0) only updates slave 0) */
    if (ec_slave[SLAVE].state != EC_STATE_OPERATIONAL) {
        /* -(state*1000 + AL status code), e.g. -20027 = SAFE-OP+error (0x14),
           AL code 27 (0x1B, sync manager watchdog) */
        return -(int)(ec_slave[SLAVE].state * 1000u + ec_slave[SLAVE].ALstatuscode);
    }

    /* Self-test: clear a stored fault (Fault reset 0x80), then send Shutdown (6)
       for 300 ms and check that the drive reaches "ready to switch on".
       If not: ecat_status = -(1000000 + error number*100000 + error code),
       from the drive's last error 1003h:01 (error number = bits 31..24,
       error code = bits 15..0). The 1 ms loop still starts, so the CiA402
       block can keep trying. */
    {
        rxpdo_t *rx = (rxpdo_t *)ec_slave[SLAVE].outputs;
        txpdo_t *tx = (txpdo_t *)ec_slave[SLAVE].inputs;
        int ret = ec_slavecount;
        rx->tq = 0; rx->mode = g_mode; rx->vel = 0; rx->maxtq = 1000;
        for (i = 0; i < 600; i++) {
            rx->cw = (i < 100) ? 0x00 : (i < 200) ? 0x80 : 0x06;   /* reset edge, then Shutdown */
            ec_send_processdata();
            ec_receive_processdata(EC_TIMEOUTRET);
            if (i >= 200 && (tx->sw & 0x6F) == 0x21) break;
            osal_usleep(1000);
        }
        rx->cw = 0x06;
        if ((tx->sw & 0x6F) != 0x21) {
            uint32 err = 0; int sz = sizeof err;
            ec_SDOread(SLAVE, 0x1003, 1, FALSE, &sz, &err, EC_TIMEOUTRXM);
            ret = -(int)(1000000u + ((err >> 24) & 0xFFu) * 100000u + (err & 0xFFFFu));
        }
        /* Go back to SAFE-OP: the drive is put into OP by the first ecat_step
           calls, so its process-data watchdog cannot run out while the board
           waits for the host to start the run. */
        rx->cw = 0;
        ec_slave[SLAVE].state = EC_STATE_SAFE_OP;
        ec_writestate(SLAVE);
        ec_statecheck(SLAVE, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE);
        g_need_op = 1;
        g_ok = 1;
        return ret;
    }
}

void ecat_step(uint16_t controlword, int16_t target_torque, int8_t mode,
               int target_velocity, uint16_t max_torque,
               uint16_t *statusword, int16_t *torque_actual,
               int8_t *mode_display, int *velocity_actual, int *wkc)
{
    rxpdo_t *rx;
    txpdo_t *tx;

    if (!g_ok) {
        /* Init failed: once per second send one broadcast read so the bus can
           be watched (Wireshark, port LEDs). wkc then shows the reply:
           -1 = nothing came back, 0 = frame came back unprocessed, >=1 = slaves answered */
        if (g_port_open && ++g_probe_cnt >= 1000) {
            uint16 w = 0;
            g_probe_cnt = 0;
            g_probe_wkc = ec_BRD(0x0000, ECT_REG_TYPE, sizeof w, &w, 100);
            /* The drive answers now (it was off or still booting when the board
               started): run the full start-up once more. Blocks for a few
               hundred ms (overruns once); g_late_init shows the result. */
            if (g_probe_wkc >= 1 && g_late_tries < 20) {
                g_late_tries++;
                g_late_init = ecat_init(g_mode);
                if (g_ok) return;            /* next step runs normally */
            }
        }
        *statusword = 0; *torque_actual = 0; *mode_display = 0; *velocity_actual = 0;
        /* -27 here: an ETH pin was reconfigured after init by another block */
        *wkc = !g_port_open ? -1 : (!stm32_eth_pins_ok() ? -27 : g_probe_wkc);
        return;
    }
    rx = (rxpdo_t *)ec_slave[SLAVE].outputs;
    tx = (txpdo_t *)ec_slave[SLAVE].inputs;

    /* While the drive is not in OP: controlword 0. After it reaches OP:
       100 ms of 0, then 100 ms Fault reset (0x80), then the CiA402 block. */
    if (g_need_op) {
        rx->cw = 0x00;
    } else if (g_cw_zero > 0) {
        rx->cw = (g_cw_zero > 100) ? 0x00 : 0x80;
        g_cw_zero--;
    } else {
        rx->cw = controlword;
    }
    rx->tq    = target_torque;
    rx->mode  = mode;
    rx->vel   = target_velocity;
    rx->maxtq = max_torque ? max_torque : 1000;   /* 0 = not set -> 100 % */

    ec_send_processdata();
    *wkc = ec_receive_processdata(RX_TIMEOUT_US);   /* expected 3 */

    /* State supervision, every 10 ms while not in OP (or when wkc drops):
       acknowledge errors, request OP, and start the controlword sequence
       once OP is reached. */
    if ((g_need_op || *wkc < 3) && ++g_recover_cnt >= 10) {
        g_recover_cnt = 0;
        ec_readstate();
        g_al_state = ec_slave[SLAVE].state;
        if (g_al_state == EC_STATE_OPERATIONAL) {
            if (g_need_op) { g_need_op = 0; g_cw_zero = 200; }
        } else {
            g_need_op = 1;
            if (g_al_state == EC_STATE_NONE) {
                /* no answer: drive powered off / cable out, or it lost its station
                   address after a power cycle -> find it again */
                if (ec_recover_slave(SLAVE, EC_TIMEOUTMON)) g_reconfigs++;
            } else if ((g_al_state & 0x0F) < EC_STATE_SAFE_OP) {
                /* back in INIT/PRE-OP (drive power cycle): redo the whole set-up
                   (PDO mapping and 3202h via c5e_setup, sync managers) -> SAFE-OP.
                   Blocks for some ms once (one overrun), then OP is requested. */
                g_sdo_fail = 0;
                ec_reconfig_slave(SLAVE, EC_TIMEOUTMON);
                g_reconfigs++;
            } else if (g_al_state & EC_STATE_ERROR) {
                ec_slave[SLAVE].state = (g_al_state & 0x0F) + EC_STATE_ACK;   /* acknowledge error */
                ec_writestate(SLAVE);
            } else if (g_al_state == EC_STATE_SAFE_OP) {
                ec_slave[SLAVE].state = EC_STATE_OPERATIONAL;
                ec_writestate(SLAVE);
                g_recoveries++;
            }
        }
    }

    *statusword    = tx->sw;
    *torque_actual = tx->tq;
    *mode_display  = tx->mode;
    *velocity_actual = tx->vel;
}
