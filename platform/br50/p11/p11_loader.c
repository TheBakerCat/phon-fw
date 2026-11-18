/*
 * JL7083F6 P11 (q32s) NVRAM WOM Loader, P33 Edge / LPTMR1 2 Hz Handoff,
 * lpctmu_is_sf_keep(), and Strong gpio_config_soft_poweroff() (PORT_PROTECT).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "s40/hal/types.h"

#define S40_P11_RAM_MSYS_BASE      0x00F20000u
#define S40_P11_Q32S_ICFG01_ADDR   0x00F2A104u
#define S40_P11_CLK_WKUP_EN_ADDR   0x00F2A408u
#define S40_P11_LPTMR1_MSYS_BASE   0x00F2AA00u
#define S40_P11_PORT_MSYS_BASE     0x00F2B200u
#define S40_P11_WOM_NVRAM_OFF      0x3300u
#define S40_P11_WOM_CODE_OFF       0x3340u
#define S40_P11_WOM_NVRAM_MAX      3328u
#define S40_P11_WOM_MAGIC          0x50313157u
#define S40_P11_IRQ_LPTMR1_IDX     10u
#define S40_P11_PB_I2C_MASK        0x0Cu /* PB02 SDA | PB03 SCL */

typedef struct {
    uint32_t magic;
    uint8_t  submode;
    uint8_t  i2c_addr_7bit;
    uint8_t  wom_status_reg;
    uint8_t  armed;
    uint16_t poll_period_ms;
    uint16_t code_size_bytes;
    uint32_t lrc_hz;
    uint32_t poll_count;
    uint8_t  last_int_status2;
    uint8_t  wakeup_triggered;
    uint8_t  int_pin;
    uint8_t  reserved;
    uint32_t entry_vector_addr;
    uint32_t soff_stack_top;
} s40_p11_wom_mailbox_t;

_Static_assert(sizeof(s40_p11_wom_mailbox_t) <= (S40_P11_WOM_CODE_OFF - S40_P11_WOM_NVRAM_OFF),
               "P11 WOM mailbox must fit in 0x3300..0x333F");

typedef struct {
    volatile uint32_t CON0, CON1, CON2, PRD, RSC;
    volatile const uint32_t CNT;
} s40_p11_lptmr_t;

typedef struct {
    volatile uint32_t OCH_CON0, ICH_CON0, P33_PORT, PB_SEL;
    volatile const uint32_t PB_IN;
    volatile uint32_t PB_OUT, PB_DIR, PB_DIE, PB_DIEH, PB_PU0, PB_PU1, PB_PD0, PB_PD1;
} s40_p11_port_t;

struct s40_p33_wkup_cfg {
    unsigned int gpio;
    unsigned int pullup_down_mode;
    unsigned int filter;
    unsigned int edge;
    void (*callback)(unsigned int edge);
};

extern const uint8_t k_s40_p11_q32s_wom_isr[572];
extern void p33_io_wakeup_port_init(const struct s40_p33_wkup_cfg *cfg) __attribute__((weak));
extern void p33_io_wakeup_enable(unsigned int gpio, unsigned int enable) __attribute__((weak));
extern void port_protect(unsigned int *gpio_config, unsigned int gpio) __attribute__((weak));
extern void *__port_init(unsigned int arg) __attribute__((weak));

static bool g_s40_sf_keep_en   = true;
static int  g_s40_wom_int_gpio = -1;

void s40_br50_p11_set_sf_keep(bool keep_p11_alive)
{
    g_s40_sf_keep_en = keep_p11_alive;
}

static void s40_p33_wom_edge_isr(unsigned int edge)
{
    (void)edge;
    volatile s40_p11_wom_mailbox_t *mb =
        (volatile s40_p11_wom_mailbox_t *)(uintptr_t)(S40_P11_RAM_MSYS_BASE + S40_P11_WOM_NVRAM_OFF);
    mb->wakeup_triggered = 1u;
    mb->last_int_status2 = 0x01u;
}

int s40_br50_p11_stage_wom(uint8_t wom_thr_mg, int detected_int_pin)
{
    if (wom_thr_mg == 0u) {
        return S40_ERR_ARG;
    }
    g_s40_wom_int_gpio = detected_int_pin;
    g_s40_sf_keep_en   = true;

    volatile uint8_t *p11_ram = (volatile uint8_t *)(uintptr_t)S40_P11_RAM_MSYS_BASE;
    for (size_t i = 0u; i < S40_P11_WOM_NVRAM_MAX; i++) {
        p11_ram[S40_P11_WOM_NVRAM_OFF + i] = 0u;
    }
    for (size_t i = 0u; i < 572u; i++) {
        p11_ram[S40_P11_WOM_CODE_OFF + i] = k_s40_p11_q32s_wom_isr[i];
    }

    volatile s40_p11_wom_mailbox_t *mb =
        (volatile s40_p11_wom_mailbox_t *)(uintptr_t)(p11_ram + S40_P11_WOM_NVRAM_OFF);
    mb->magic             = S40_P11_WOM_MAGIC;
    mb->submode           = (detected_int_pin >= 0) ? 1u : 2u;
    mb->i2c_addr_7bit     = 0x69u;
    mb->wom_status_reg    = 0x3Bu;
    mb->armed             = 1u;
    mb->poll_period_ms    = 500u;
    mb->code_size_bytes   = 572u;
    mb->lrc_hz            = 200000u;
    mb->int_pin           = (detected_int_pin >= 0) ? (uint8_t)detected_int_pin : 0xFFu;
    mb->entry_vector_addr = S40_P11_WOM_CODE_OFF;
    mb->soff_stack_top    = 0x3FF0u;

    s40_p11_lptmr_t *tmr1 = (s40_p11_lptmr_t *)(uintptr_t)S40_P11_LPTMR1_MSYS_BASE;
    s40_p11_port_t  *prt  = (s40_p11_port_t *)(uintptr_t)S40_P11_PORT_MSYS_BASE;

    if (detected_int_pin >= 0) {
        tmr1->CON0 = (1u << 6);
        if (p33_io_wakeup_port_init != NULL) {
            struct s40_p33_wkup_cfg cfg = {
                (unsigned int)detected_int_pin, 0u, 0u, 1u /* RISING_EDGE */, s40_p33_wom_edge_isr
            };
            p33_io_wakeup_port_init(&cfg);
        }
        if (p33_io_wakeup_enable != NULL) {
            p33_io_wakeup_enable((unsigned int)detected_int_pin, 1u);
        }
    } else {
        volatile uint32_t *isr_vec = (volatile uint32_t *)(uintptr_t)(p11_ram + S40_P11_IRQ_LPTMR1_IDX * 4u);
        volatile uint32_t *wkup_en = (volatile uint32_t *)(uintptr_t)S40_P11_CLK_WKUP_EN_ADDR;
        volatile uint32_t *icfg01  = (volatile uint32_t *)(uintptr_t)S40_P11_Q32S_ICFG01_ADDR;
        *isr_vec = S40_P11_WOM_CODE_OFF;
        *wkup_en |= (1u << 10);
        *icfg01  = (*icfg01 & ~(0xFu << 8)) | (0x1u << 8);

        tmr1->CON0 = (1u << 6);
        tmr1->CON2 = (1u << 4) | 0x03u;
        tmr1->PRD  = 25000u; /* 500 ms @ 200 kHz LRC / 4 */
        tmr1->CON1 = (tmr1->CON1 | 0x01u) & ~0x02u;
        tmr1->CON0 = (1u << 6) | (1u << 3) | (1u << 1) | (1u << 0);
        tmr1->CON2 |= (1u << 8);

        prt->PB_PD0 &= ~S40_P11_PB_I2C_MASK;
        prt->PB_PU0 |= S40_P11_PB_I2C_MASK;
        prt->PB_DIE |= S40_P11_PB_I2C_MASK;
        prt->PB_OUT &= ~S40_P11_PB_I2C_MASK;
        prt->PB_DIR |= S40_P11_PB_I2C_MASK;
        prt->PB_SEL |= S40_P11_PB_I2C_MASK;
    }
    return S40_OK;
}

uint32_t lpctmu_is_sf_keep(void)
{
    return g_s40_sf_keep_en ? 1u : 0u;
}

static void s40_protect_pad(uint32_t gpio_config[7], uint32_t gpio)
{
    if (port_protect != NULL) {
        port_protect((unsigned int *)gpio_config, (unsigned int)gpio);
    } else {
        uint32_t grp = gpio / 16u;
        uint32_t bit = gpio % 16u;
        if (grp < 4u) {
            gpio_config[grp] &= ~(1u << bit);
        }
    }
}

void gpio_config_soft_poweroff(void)
{
    uint32_t gpio_config[7] = {0x007Fu, 0x001Fu, 0x00FFu, 0x03FFu, 0x003Fu, 0x0001u, 0x0003u};
    s40_protect_pad(gpio_config, 17u); /* PB01 ADKEY wakeup */
    if (g_s40_sf_keep_en) {
        s40_protect_pad(gpio_config, 35u); /* PC03 board power hold while P11 watches IMU */
        s40_protect_pad(gpio_config, 33u); /* PC01 IMU VDD */
        s40_protect_pad(gpio_config, 18u); /* PB02 I2C SDA */
        s40_protect_pad(gpio_config, 19u); /* PB03 I2C SCL */
        if (g_s40_wom_int_gpio >= 0) {
            s40_protect_pad(gpio_config, (uint32_t)g_s40_wom_int_gpio);
        }
    }
    if (__port_init != NULL) {
        (void)__port_init((unsigned int)(uintptr_t)gpio_config);
    }
}
