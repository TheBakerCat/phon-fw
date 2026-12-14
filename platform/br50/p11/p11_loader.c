/*
 * JL7083F6 P11 (q32s) NVRAM WOM Loader, P33 Edge / LPTMR1 2 Hz Handoff,
 * lpctmu_is_sf_keep(), and Strong gpio_config_soft_poweroff() (PORT_PROTECT).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "phon/hal/types.h"

#define PHON_P11_RAM_MSYS_BASE      0x00F20000u
#define PHON_P11_Q32S_ICFG01_ADDR   0x00F2A104u
#define PHON_P11_CLK_WKUP_EN_ADDR   0x00F2A408u
#define PHON_P11_CLK_WKUP_SRC_ADDR  0x00F2A40Cu
#define PHON_P11_LPTMR1_MSYS_BASE   0x00F2AA00u
#define PHON_P11_LPTMR2_MSYS_BASE   0x00F2AB00u
#define PHON_P11_PORT_MSYS_BASE     0x00F2B200u
#define PHON_P11_WOM_NVRAM_OFF      0x3300u
#define PHON_P11_WOM_CODE_OFF       0x3340u
#define PHON_P11_WOM_NVRAM_MAX      768u /* 0x3300..0x35FF; leaves 0x3600+ free for Find-My */
#define PHON_P11_WOM_MAGIC          0x50313157u
#define PHON_P11_IRQ_LPTMR1_IDX     10u
#define PHON_P11_IRQ_LPTMR2_IDX     11u
#define PHON_P11_FINDMY_MB_OFF      0x3600u
#define PHON_P11_FINDMY_CODE_OFF    0x3640u
#define PHON_P11_FINDMY_MAGIC       0x464D444Eu /* "FMDN" */
#define PHON_P11_LRC_DIV4_HZ        50000u      /* 200 kHz LRC / 4 */
#define PHON_P11_PB_I2C_MASK        0x0Cu /* PB02 SDA | PB03 SCL */

/* PCONTROL_SF_* enum values from SDK asm/power/power_api.h */
#define PHON_PCTRL_SF_KEEP_LRC      0x108u
#define PHON_PCTRL_SF_VDDIO_KEEP    0x109u
#define PHON_PCTRL_SF_KEEP_NVDD     0x10Au
#define PHON_PCTRL_SF_KEEP_PVDD     0x10Bu
#define PHON_VDDIO_KEEP_PG          3u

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
} phon_p11_wom_mailbox_t;

_Static_assert(sizeof(phon_p11_wom_mailbox_t) <= (PHON_P11_WOM_CODE_OFF - PHON_P11_WOM_NVRAM_OFF),
               "P11 WOM mailbox must fit in 0x3300..0x333F");

typedef struct {
    uint32_t magic;
    uint8_t  armed;
    uint8_t  woke_by_findmy;
    uint8_t  burst_s;
    uint8_t  reserved;
    uint16_t wake_interval_s;
    uint16_t reserved2;
    uint32_t wake_count;
    uint32_t lrc_hz;
    uint32_t prd_ticks;
    uint32_t woke_word; /* offset 0x18 (P11 0x00003618), written by q32s LPTMR2 ISR */
} phon_p11_findmy_mailbox_t;

_Static_assert(sizeof(phon_p11_findmy_mailbox_t) <= 64u,
               "P11 Find-My mailbox must fit in 0x3600..0x363F");
_Static_assert(offsetof(phon_p11_findmy_mailbox_t, woke_word) == 0x18u,
               "P11 Find-My ISR writes woke_word at mailbox offset 0x18 (0x3618)");

typedef struct {
    volatile uint32_t CON0, CON1, CON2, PRD, RSC;
    volatile const uint32_t CNT;
} phon_p11_lptmr_t;

typedef struct {
    volatile uint32_t OCH_CON0, ICH_CON0, P33_PORT, PB_SEL;
    volatile const uint32_t PB_IN;
    volatile uint32_t PB_OUT, PB_DIR, PB_DIE, PB_DIEH, PB_PU0, PB_PU1, PB_PD0, PB_PD1;
} phon_p11_port_t;

struct phon_p33_wkup_cfg {
    unsigned int gpio;
    unsigned int pullup_down_mode;
    unsigned int filter;
    unsigned int edge;
    void (*callback)(unsigned int edge);
};

extern const uint8_t k_phon_p11_q32s_wom_isr[572];
extern void p33_io_wakeup_port_init(const struct phon_p33_wkup_cfg *cfg) __attribute__((weak));
extern void p33_io_wakeup_enable(unsigned int gpio, unsigned int enable) __attribute__((weak));
extern void port_protect(unsigned int *gpio_config, unsigned int gpio) __attribute__((weak));
extern void *__port_init(unsigned int arg) __attribute__((weak));
extern unsigned int power_control(unsigned int cmd, unsigned int arg) __attribute__((weak));
extern void phon_br50_arm_soff_wakeups(void) __attribute__((weak));

static bool     g_phon_sf_keep_en           = true;
static int      g_phon_wom_int_gpio         = -1;
static bool     g_phon_findmy_wake_en       = false;
static uint16_t g_phon_findmy_wake_interval = 300u;
static uint8_t  g_phon_findmy_burst_s       = 5u;

void phon_br50_p11_set_sf_keep(bool keep_p11_alive)
{
    g_phon_sf_keep_en = keep_p11_alive;
}

static void phon_p33_wom_edge_isr(unsigned int edge)
{
    (void)edge;
    volatile phon_p11_wom_mailbox_t *mb =
        (volatile phon_p11_wom_mailbox_t *)(uintptr_t)(PHON_P11_RAM_MSYS_BASE + PHON_P11_WOM_NVRAM_OFF);
    mb->wakeup_triggered = 1u;
    mb->last_int_status2 = 0x01u;
}

int phon_br50_p11_stage_wom(uint8_t wom_thr_mg, int detected_int_pin)
{
    if (wom_thr_mg == 0u) {
        return PHON_ERR_ARG;
    }
    g_phon_wom_int_gpio = detected_int_pin;
    g_phon_sf_keep_en   = true;

    volatile uint8_t *p11_ram = (volatile uint8_t *)(uintptr_t)PHON_P11_RAM_MSYS_BASE;
    for (size_t i = 0u; i < PHON_P11_WOM_NVRAM_MAX; i++) {
        p11_ram[PHON_P11_WOM_NVRAM_OFF + i] = 0u;
    }
    for (size_t i = 0u; i < 572u; i++) {
        p11_ram[PHON_P11_WOM_CODE_OFF + i] = k_phon_p11_q32s_wom_isr[i];
    }

    volatile phon_p11_wom_mailbox_t *mb =
        (volatile phon_p11_wom_mailbox_t *)(uintptr_t)(p11_ram + PHON_P11_WOM_NVRAM_OFF);
    mb->magic             = PHON_P11_WOM_MAGIC;
    mb->submode           = (detected_int_pin >= 0) ? 1u : 2u;
    mb->i2c_addr_7bit     = 0x69u;
    mb->wom_status_reg    = 0x3Bu;
    mb->armed             = 1u;
    mb->poll_period_ms    = 500u;
    mb->code_size_bytes   = 572u;
    mb->lrc_hz            = 200000u;
    mb->int_pin           = (detected_int_pin >= 0) ? (uint8_t)detected_int_pin : 0xFFu;
    mb->entry_vector_addr = PHON_P11_WOM_CODE_OFF;
    mb->soff_stack_top    = 0x3FF0u;

    phon_p11_lptmr_t *tmr1 = (phon_p11_lptmr_t *)(uintptr_t)PHON_P11_LPTMR1_MSYS_BASE;
    phon_p11_port_t  *prt  = (phon_p11_port_t *)(uintptr_t)PHON_P11_PORT_MSYS_BASE;

    if (detected_int_pin >= 0) {
        tmr1->CON0 = (1u << 6);
        if (p33_io_wakeup_port_init != NULL) {
            struct phon_p33_wkup_cfg cfg = {
                (unsigned int)detected_int_pin, 0u, 0u, 1u /* RISING_EDGE */, phon_p33_wom_edge_isr
            };
            p33_io_wakeup_port_init(&cfg);
        }
        if (p33_io_wakeup_enable != NULL) {
            p33_io_wakeup_enable((unsigned int)detected_int_pin, 1u);
        }
    } else {
        volatile uint32_t *isr_vec = (volatile uint32_t *)(uintptr_t)(p11_ram + PHON_P11_IRQ_LPTMR1_IDX * 4u);
        volatile uint32_t *wkup_en = (volatile uint32_t *)(uintptr_t)PHON_P11_CLK_WKUP_EN_ADDR;
        volatile uint32_t *icfg01  = (volatile uint32_t *)(uintptr_t)PHON_P11_Q32S_ICFG01_ADDR;
        *isr_vec = PHON_P11_WOM_CODE_OFF;
        *wkup_en |= (1u << 10);
        *icfg01  = (*icfg01 & ~(0xFu << 8)) | (0x1u << 8);

        tmr1->CON0 = (1u << 6);
        tmr1->CON2 = (1u << 4) | 0x03u;
        tmr1->PRD  = 25000u; /* 500 ms @ 200 kHz LRC / 4 */
        tmr1->CON1 = (tmr1->CON1 | 0x01u) & ~0x02u;
        tmr1->CON0 = (1u << 6) | (1u << 3) | (1u << 1) | (1u << 0);
        tmr1->CON2 |= (1u << 8);

        prt->PB_PD0 &= ~PHON_P11_PB_I2C_MASK;
        prt->PB_PU0 |= PHON_P11_PB_I2C_MASK;
        prt->PB_DIE |= PHON_P11_PB_I2C_MASK;
        prt->PB_OUT &= ~PHON_P11_PB_I2C_MASK;
        prt->PB_DIR |= PHON_P11_PB_I2C_MASK;
        prt->PB_SEL |= PHON_P11_PB_I2C_MASK;
    }
    return PHON_OK;
}

/*
 * Verified 48-byte ELF32-q32s Resident P11 LPTMR2 Find-My Wake ISR
 * Loaded at P11_RAM0 0x00003640..0x0000366F (MSYS 0x00F23640..0x00F2366F):
 *   3640: e1 01           [--sp] = {psr, reti}
 *   3642: 78 f3 ff 01     [--sp] = {r8-r0}
 *   3646: 20 fb ab 8a     r8 = 0x00AB00         (P11_LPTMR2 base)
 *   364a: 00 f4 40 89     [r8 + 0] |= 0x40      (clear LPTMR2->CON0 pending bit 6)
 *   364e: 00 fb 18 36     r0 = 0x003618         (&mb->woke_word)
 *   3652: 01 fb 01 00     r1 = 0x0001
 *   3656: 09 40           [r0] = r1             (mb->woke_word = 1)
 *   3658: 20 fb a6 0a     r0 = 0x00A600         (P11_SYSTEM base)
 *   365c: 00 fc 04 00     r0 = r0 + 4           (&P11_SYSTEM->P2M_INT_SET = 0x00A604)
 *   3660: 01 fb 08 04     r1 = 0x0408           (P2M_WK_INDEX BIT(3) | P2M_USER_INDEX BIT(10))
 *   3664: 09 40           [r0] = r1             (wake MSYS)
 *   3666: 70 f3 ff 01     {r8-r0} = [sp++]
 *   366a: a1 01           {psr, reti} = [sp++]
 *   366c: 22 00           rti
 */
static const uint8_t k_phon_p11_q32s_findmy_isr[48] = {
    0xE1u, 0x01u, 0x78u, 0xF3u, 0xFFu, 0x01u, 0x20u, 0xFBu, 0xABu, 0x8Au, 0x00u, 0xF4u,
    0x40u, 0x89u, 0x00u, 0xFBu, 0x18u, 0x36u, 0x01u, 0xFBu, 0x01u, 0x00u, 0x09u, 0x40u,
    0x20u, 0xFBu, 0xA6u, 0x0Au, 0x00u, 0xFCu, 0x04u, 0x00u, 0x01u, 0xFBu, 0x08u, 0x04u,
    0x09u, 0x40u, 0x70u, 0xF3u, 0xFFu, 0x01u, 0xA1u, 0x01u, 0x22u, 0x00u, 0x00u, 0x00u
};

static bool g_phon_findmy_boot_checked;
static bool g_phon_findmy_boot_woke;

bool phon_br50_p11_is_findmy_wake_armed(void)
{
    return g_phon_findmy_wake_en;
}

static void phon_p11_arm_findmy_lptmr2(void)
{
    volatile uint8_t *p11_ram = (volatile uint8_t *)(uintptr_t)PHON_P11_RAM_MSYS_BASE;
    phon_p11_lptmr_t *tmr2 = (phon_p11_lptmr_t *)(uintptr_t)PHON_P11_LPTMR2_MSYS_BASE;
    volatile uint32_t *isr_vec = (volatile uint32_t *)(uintptr_t)(p11_ram + PHON_P11_IRQ_LPTMR2_IDX * 4u);
    volatile uint32_t *wkup_en = (volatile uint32_t *)(uintptr_t)PHON_P11_CLK_WKUP_EN_ADDR;
    volatile uint32_t *icfg01  = (volatile uint32_t *)(uintptr_t)PHON_P11_Q32S_ICFG01_ADDR;
    volatile phon_p11_findmy_mailbox_t *mb =
        (volatile phon_p11_findmy_mailbox_t *)(uintptr_t)(PHON_P11_RAM_MSYS_BASE + PHON_P11_FINDMY_MB_OFF);

    for (size_t i = 0u; i < sizeof(k_phon_p11_q32s_findmy_isr); ++i) {
        p11_ram[PHON_P11_FINDMY_CODE_OFF + i] = k_phon_p11_q32s_findmy_isr[i];
    }

    const uint32_t prd_ticks = (uint32_t)g_phon_findmy_wake_interval * PHON_P11_LRC_DIV4_HZ;
    mb->magic           = PHON_P11_FINDMY_MAGIC;
    mb->armed           = 1u;
    mb->woke_by_findmy  = 0u;
    mb->woke_word       = 0u;
    mb->burst_s         = g_phon_findmy_burst_s;
    mb->wake_interval_s = g_phon_findmy_wake_interval;
    mb->lrc_hz          = 200000u;
    mb->prd_ticks       = prd_ticks;

    *isr_vec  = PHON_P11_FINDMY_CODE_OFF;
    *wkup_en |= (1u << PHON_P11_IRQ_LPTMR2_IDX);
    *icfg01   = (*icfg01 & ~(0xFu << 12)) | (0x1u << 12);

    tmr2->CON0 = (1u << 6);
    tmr2->CON2 = (1u << 4) | 0x03u; /* 200 kHz LRC / 4 = 50 kHz */
    tmr2->PRD  = prd_ticks;
    tmr2->CON1 = (tmr2->CON1 | 0x01u) & ~0x02u;
    tmr2->CON0 = (1u << 6) | (1u << 3) | (1u << 1) | (1u << 0);
    tmr2->CON2 |= (1u << 8);
}

int phon_br50_p11_schedule_findmy_wake(bool enabled, uint16_t wake_interval_s, uint8_t burst_s)
{
    volatile phon_p11_findmy_mailbox_t *mb =
        (volatile phon_p11_findmy_mailbox_t *)(uintptr_t)(PHON_P11_RAM_MSYS_BASE + PHON_P11_FINDMY_MB_OFF);

    if (!enabled) {
        g_phon_findmy_wake_en = false;
        phon_p11_lptmr_t *tmr2 = (phon_p11_lptmr_t *)(uintptr_t)PHON_P11_LPTMR2_MSYS_BASE;
        volatile uint32_t *wkup_en = (volatile uint32_t *)(uintptr_t)PHON_P11_CLK_WKUP_EN_ADDR;
        tmr2->CON0 = (1u << 6);
        *wkup_en &= ~(1u << PHON_P11_IRQ_LPTMR2_IDX);
        if (mb->magic == PHON_P11_FINDMY_MAGIC) {
            mb->armed = 0u;
        }
        return PHON_OK;
    }

    if (wake_interval_s < 30u || wake_interval_s > 3600u || burst_s < 1u || burst_s > 15u) {
        return PHON_ERR_ARG;
    }
    g_phon_findmy_wake_en       = true;
    g_phon_findmy_wake_interval = wake_interval_s;
    g_phon_findmy_burst_s       = burst_s;

    mb->magic           = PHON_P11_FINDMY_MAGIC;
    mb->armed           = 1u;
    mb->burst_s         = burst_s;
    mb->wake_interval_s = wake_interval_s;
    mb->lrc_hz          = 200000u;
    mb->prd_ticks       = (uint32_t)wake_interval_s * PHON_P11_LRC_DIV4_HZ;
    return PHON_OK;
}

bool phon_br50_p11_was_findmy_wake(void)
{
    if (g_phon_findmy_boot_checked) {
        return g_phon_findmy_boot_woke;
    }
    g_phon_findmy_boot_checked = true;
    volatile phon_p11_findmy_mailbox_t *mb =
        (volatile phon_p11_findmy_mailbox_t *)(uintptr_t)(PHON_P11_RAM_MSYS_BASE + PHON_P11_FINDMY_MB_OFF);
    volatile uint32_t *wkup_src = (volatile uint32_t *)(uintptr_t)PHON_P11_CLK_WKUP_SRC_ADDR;
    if (mb->magic != PHON_P11_FINDMY_MAGIC || mb->armed == 0u) {
        g_phon_findmy_boot_woke = false;
        return false;
    }
    const bool lptmr2_hit = ((*wkup_src & (1u << PHON_P11_IRQ_LPTMR2_IDX)) != 0u) ||
                            (mb->woke_by_findmy != 0u) ||
                            (mb->woke_word != 0u);
    if (!lptmr2_hit) {
        g_phon_findmy_boot_woke = false;
        return false;
    }
    mb->woke_by_findmy = 0u;
    mb->woke_word = 0u;
    mb->wake_count = mb->wake_count + 1u;
    phon_p11_lptmr_t *tmr2 = (phon_p11_lptmr_t *)(uintptr_t)PHON_P11_LPTMR2_MSYS_BASE;
    tmr2->CON0 = (1u << 6);
    g_phon_findmy_boot_woke = true;
    return true;
}

uint32_t lpctmu_is_sf_keep(void)
{
    return (g_phon_sf_keep_en || g_phon_findmy_wake_en) ? 1u : 0u;
}

static void phon_protect_pad(uint32_t gpio_config[7], uint32_t gpio)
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
    phon_protect_pad(gpio_config, 17u); /* PB01 ADKEY wakeup */
    phon_protect_pad(gpio_config, 36u); /* PC04 VBUS/charger wakeup */
    if (g_phon_sf_keep_en) {
        phon_protect_pad(gpio_config, 33u); /* PC01 IMU VDD */
        phon_protect_pad(gpio_config, 18u); /* PB02 I2C SDA */
        phon_protect_pad(gpio_config, 19u); /* PB03 I2C SCL */
        if (g_phon_wom_int_gpio >= 0) {
            phon_protect_pad(gpio_config, (uint32_t)g_phon_wom_int_gpio);
        }
    }
    if (g_phon_findmy_wake_en) {
        if (power_control != NULL) {
            (void)power_control(PHON_PCTRL_SF_VDDIO_KEEP, PHON_VDDIO_KEEP_PG);
            (void)power_control(PHON_PCTRL_SF_KEEP_LRC, 1u);
            (void)power_control(PHON_PCTRL_SF_KEEP_NVDD, 1u);
            (void)power_control(PHON_PCTRL_SF_KEEP_PVDD, 1u);
        }
        phon_p11_arm_findmy_lptmr2();
    }
    if (__port_init != NULL) {
        (void)__port_init((unsigned int)(uintptr_t)gpio_config);
    }
    if (phon_br50_arm_soff_wakeups != NULL) {
        phon_br50_arm_soff_wakeups();
    }
}
