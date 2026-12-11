/*
 * Raw Ethernet frames for SOEM through the STM32H7 HAL ETH driver (polling,
 * no LwIP, no ETH interrupt).
 * Descriptors and buffers sit at fixed addresses in D2 SRAM3 (0x30040000..),
 * which the ETH DMA can reach (it cannot reach DTCM). D-cache is off, so no
 * MPU region is needed. Check in the build .map file that nothing else
 * is placed at 0x3004xxxx.
 */
#include "stm32h7xx_hal.h"
#include "osal.h"
#include <string.h>

extern ETH_HandleTypeDef heth;          /* made by CubeMX (Static unticked) */

#define RX_DESC_CNT 4                   /* = CubeMX Rx Descriptor Length (ETH_RX_DESC_CNT) */
#define BUF_LEN     1536u
#define RXDESC      ((ETH_DMADescTypeDef *)0x30040000u)
#define TXDESC      ((ETH_DMADescTypeDef *)0x30040060u)
#define RXBUF(i)    ((uint8_t *)(0x30040200u + (uint32_t)(i) * BUF_LEN))
#define TXBUF       ((uint8_t *)(0x30040200u + RX_DESC_CNT * BUF_LEN))

#define PHY_ADDR    0u                  /* LAN8742 on the Nucleo */
#define PHY_BSR     1u                  /* basic status register */
#define PHY_LINK_UP 0x0004u

static uint8_t   mac_addr[6] = {0x00, 0x80, 0xE1, 0x00, 0x00, 0x00};
static int       rx_next;
static uint8_t  *rx_frame;
static uint16_t  rx_len;

int stm32_eth_last_error;               /* read by ecat_app.c for diagnostics */
unsigned stm32_eth_tx_ok, stm32_eth_tx_err, stm32_eth_rx_frames;   /* frame counters */
int stm32_eth_phy_mode;                 /* PHY reg 31 bits 4:2 after link-up */

/* HAL asks for a buffer for each Rx descriptor it (re)arms. */
void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
    *buff = RXBUF(rx_next);
    rx_next = (rx_next + 1) % RX_DESC_CNT;
}

/* HAL hands over a received frame (one buffer per frame: BUF_LEN > 1518). */
void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd, uint8_t *buff, uint16_t Length)
{
    rx_frame = buff;
    rx_len   = Length;
    *pStart  = buff;
    *pEnd    = buff;
}

void HAL_ETH_TxFreeCallback(uint32_t *buff)
{
    (void)buff;                         /* Tx buffer is static */
}

/* returns 0 on success, <0 on error (also stored in stm32_eth_last_error) */
int stm32_eth_init(void)
{
    uint32_t bsr = 0;
    int      ms;
    ETH_MACConfigTypeDef       mac;
    ETH_MACFilterConfigTypeDef filt;

    __HAL_RCC_D2SRAM3_CLK_ENABLE();

    /* (Re)initialise the CubeMX handle with our memory layout. Works whether
       or not MX_ETH_Init() already ran. */
    HAL_ETH_DeInit(&heth);
    heth.Instance            = ETH;
    heth.Init.MACAddr        = mac_addr;
    heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
    heth.Init.RxDesc         = RXDESC;
    heth.Init.TxDesc         = TXDESC;
    heth.Init.RxBuffLen      = BUF_LEN;
    rx_next = 0;
    if (HAL_ETH_Init(&heth) != HAL_OK) { stm32_eth_last_error = -1; return -1; }

    /* Configure all 9 RMII pins ourselves (AF11, very high speed), so a
       CubeMX setting or another block cannot leave a pin in the wrong mode. */
    {
        GPIO_InitTypeDef g = {0};
        __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOG_CLK_ENABLE();
        g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_VERY_HIGH; g.Alternate = GPIO_AF11_ETH;
        g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7;  HAL_GPIO_Init(GPIOA, &g); /* REF_CLK MDIO CRS_DV */
        g.Pin = GPIO_PIN_13;                           HAL_GPIO_Init(GPIOB, &g); /* TXD1 */
        g.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;  HAL_GPIO_Init(GPIOC, &g); /* MDC RXD0 RXD1 */
        g.Pin = GPIO_PIN_11 | GPIO_PIN_13;             HAL_GPIO_Init(GPIOG, &g); /* TX_EN TXD0 */
    }

    /* wait for link (auto-negotiation), max 5 s; timed with the DWT clock so
       it also works if the HAL tick is not running yet */
    for (ms = 0; ms < 5000; ms++) {
        HAL_ETH_ReadPHYRegister(&heth, PHY_ADDR, PHY_BSR, &bsr);
        if (bsr & PHY_LINK_UP) break;
        osal_usleep(1000);
    }
    if (!(bsr & PHY_LINK_UP)) { stm32_eth_last_error = -2; return -2; }

    /* use the speed/duplex the PHY negotiated (LAN8742 reg 31, bits 4:2) */
    {
        uint32_t scsr = 0;
        HAL_ETH_ReadPHYRegister(&heth, PHY_ADDR, 31u, &scsr);
        stm32_eth_phy_mode = (int)((scsr >> 2) & 7u);   /* 1=10H 5=10F 2=100H 6=100F */
        HAL_ETH_GetMACConfig(&heth, &mac);
        mac.Speed      = (scsr & 0x08u) ? ETH_SPEED_100M : ETH_SPEED_10M;
        mac.DuplexMode = (scsr & 0x10u) ? ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;
        HAL_ETH_SetMACConfig(&heth, &mac);
    }

    HAL_ETH_GetMACFilterConfig(&heth, &filt);
    filt.PromiscuousMode = ENABLE;      /* EtherCAT frames come back with our MAC as source */
    HAL_ETH_SetMACFilterConfig(&heth, &filt);

    if (HAL_ETH_Start(&heth) != HAL_OK) { stm32_eth_last_error = -3; return -3; }
    stm32_eth_last_error = 0;
    return 0;
}

int stm32_eth_send(const void *buf, int len)
{
    ETH_BufferTypeDef         b;
    ETH_TxPacketConfigTypeDef cfg;

    if (len <= 0 || len > (int)BUF_LEN) return -1;
    memset(&b, 0, sizeof b);
    memset(&cfg, 0, sizeof cfg);
    memcpy(TXBUF, buf, (size_t)len);
    b.buffer       = TXBUF;
    b.len          = (uint32_t)len;
    cfg.Length     = (uint32_t)len;
    cfg.TxBuffer   = &b;
    cfg.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
    cfg.CRCPadCtrl = ETH_CRC_PAD_INSERT;
    if (HAL_ETH_Transmit(&heth, &cfg, 1) != HAL_OK) { stm32_eth_tx_err++; return -1; }
    HAL_ETH_ReleaseTxPacket(&heth);
    stm32_eth_tx_ok++;
    return len;
}

/* returns number of bytes copied into buf, 0 if no frame waiting */
int stm32_eth_recv(void *buf, int maxlen)
{
    void *p = NULL;
    int   n;

    if (HAL_ETH_ReadData(&heth, &p) != HAL_OK || p == NULL) return 0;
    stm32_eth_rx_frames++;
    n = (rx_len < maxlen) ? rx_len : maxlen;
    memcpy(buf, rx_frame, (size_t)n);
    return n;
}

/* Hardware counters of the MAC, to tell where frames get lost.
   returns  -24  MAC sent no good frames (TX side: TXD0/TXD1/TX_EN pins)
            -25  frames came in with CRC/alignment errors (RX side: RXD0/RXD1/CRS_DV pins)
            -26  frames came in but were dropped (Rx DMA / descriptors)
            -22  MAC sent frames, nothing at all came in (cable port, drive, TX_EN pin) */
static int pin_ok(GPIO_TypeDef *p, unsigned n)
{
    unsigned mode = (p->MODER >> (2u * n)) & 3u;
    unsigned af   = (n < 8u) ? (p->AFR[0] >> (4u * n)) & 15u : (p->AFR[1] >> (4u * (n - 8u))) & 15u;
    return mode == 2u && af == 11u;
}

/* 0 if one of the RMII data pins is no longer in Ethernet mode (something reconfigured it) */
int stm32_eth_pins_ok(void)
{
    return pin_ok(GPIOB, 13) && pin_ok(GPIOG, 11) && pin_ok(GPIOG, 13) &&
           pin_ok(GPIOA, 1) && pin_ok(GPIOA, 7) && pin_ok(GPIOC, 4) && pin_ok(GPIOC, 5);
}

int stm32_eth_diag(void)
{
    if (!stm32_eth_pins_ok())                              return -27;
    if (ETH->MMCTPCGR == 0u)                               return -24;
    if (ETH->MMCRCRCEPR != 0u || ETH->MMCRAEPR != 0u)      return -25;
    if (ETH->MTLRQMPOCR != 0u || (ETH->DMACSR & ETH_DMACSR_RBU)) return -26;
    return -22;
}
