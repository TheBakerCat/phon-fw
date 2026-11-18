/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * File: src/p11_and_imu/p11_wom_overlay.c
 *
 * Custom P11 (q32s) Resident Wake-on-Motion (WOM) Poller & Sub-Mode 3A/3B
 * Controller in Retained P11_NVRAM (0x00F2165C..0x00F21EBF, 2,148 B free):
 *
 *   - Sub-mode 3A (INT1/INT2 physically wired on PCB):
 *     Arms P33 hardware rising-edge wakeup on the auto-discovered GPIO pin
 *     (~13-18 uA total standby, ~45 ms cold-boot wakeup).
 *   - Sub-mode 3B (INT1/INT2 NC — stock S40 fallback):
 *     Stages resident q32s WOM poller + mailbox at P11_NVRAM 0x00F2165C,
 *     installs IRQ_LP_TMR1_IDX (10) vector at 0x00F20028 -> 0x00001680,
 *     configures P11_LPTMR1 (0x00F2AA00) at 2 Hz (500 ms on ~200 kHz LRC),
 *     takes PB02/PB03 ownership via P11_PORT->PB_SEL |= BIT(2)|BIT(3),
 *     bit-bangs a 1-byte read of ICM-42607-P INT_STATUS2 (0x3B) in <150 us,
 *     and asserts P2M wakeup on pickup!
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_imu_p11.h"

#include <string.h>

/* ==========================================================================
 * 1. Exact JL7083F6 (br50) P11 Register Layouts (p11_sfr.h / lp_ipc.h)
 * ========================================================================== */

typedef struct {
    volatile uint32_t P2M_INT_IE;
    volatile uint32_t P2M_INT_SET;
    volatile uint32_t P2M_INT_CLR;
    volatile const uint32_t P2M_INT_PND;
    volatile uint32_t P2M_CLK_CON0;
    volatile uint32_t M2P_INT_IE;
    volatile uint32_t M2P_INT_SET;
    volatile uint32_t M2P_INT_CLR;
    volatile const uint32_t M2P_INT_PND;
    volatile uint32_t P11_SYS_CON0;
    volatile uint32_t P11_SYS_CON1;
    volatile uint32_t MEM_PWR_CON0;
    volatile uint32_t MEM_PWR_CON1;
    volatile uint32_t PMU_KEY;
} s40_p11_system_regs_t;

typedef struct {
    volatile uint32_t CON0;
    volatile uint32_t CON1;
    volatile uint32_t CON2;
    volatile uint32_t PRD;
    volatile uint32_t RSC;
    volatile const uint32_t CNT;
} s40_p11_lptmr_regs_t;

typedef struct {
    volatile uint32_t OCH_CON0;
    volatile uint32_t ICH_CON0;
    volatile uint32_t P33_PORT;
    volatile uint32_t PB_SEL;
    volatile const uint32_t PB_IN;
    volatile uint32_t PB_OUT;
    volatile uint32_t PB_DIR;
    volatile uint32_t PB_DIE;
    volatile uint32_t PB_DIEH;
    volatile uint32_t PB_PU0;
    volatile uint32_t PB_PU1;
    volatile uint32_t PB_PD0;
    volatile uint32_t PB_PD1;
    volatile uint32_t PB_HD0;
    volatile uint32_t PB_HD1;
    volatile uint32_t PB_SPL;
} s40_p11_port_regs_t;

/* P2M interrupt bit indices from br50/asm/power/p11/lp_ipc.h */
#define S40_P2M_WK_INDEX_BIT    (1u << 3)
#define S40_P2M_USER_INDEX_BIT  (1u << 10)
#define S40_P2M_WOM_EVENT_OFF   40u /* P2M_CTMU_KEY_EVENT slot (unused on S40) */

#define S40_P11_PB_SDA_BIT      (1u << 2) /* PB02 */
#define S40_P11_PB_SCL_BIT      (1u << 3) /* PB03 */
#define S40_P11_DEFAULT_LRC_HZ  200000u

_Static_assert(sizeof(s40_p11_wom_mailbox_t) <= (S40_P11_WOM_CODE_OFFSET - S40_P11_WOM_NVRAM_OFFSET),
               "s40_p11_wom_mailbox_t must fit inside 0x165C..0x167F (36 bytes)");

/* Internal callback into s40_smart_sleep.c when P11/P33 triggers pickup wake */
extern void s40_sleep_on_hardware_wom_wake(uint32_t now_ms, uint8_t status2);

/* ==========================================================================
 * 2. Target Hardware vs S40_HOST_TEST Memory & MMIO Backing
 * ========================================================================== */

/*
 * Pre-compiled native ELF32-q32s resident ISR machine code (572 bytes)
 * linked at P11_NVRAM 0x00001680 (MSYS 0x00F21680) via JieLi q32s toolchain:
 *   q32s/bin/clang -target q32s -integrated-as -fno-builtin -Oz
 *                  -D__GCC_Q32S__ -DPMU_SYSTEM
 *
 * Verified q32s/bin/objdump -d layout (0x1680..0x18BB):
 *   1680: e1 01               [--sp] = {psr, reti}
 *   1682: 78 f3 ff 01         [--sp] = {r8-r0}
 *   1686: 20 fb aa 8a         r8 = 0x00AA00 (P11_LPTMR1)
 *   168a: 00 f4 40 89         [r8 + 0] |= 64 (clear LPTMR1 IRQ pending)
 *   168e: 01 fb 5c 16         r1 = 0x00165C (s40_p11_wom_mailbox_t)
 *   ...   Open-drain bit-bang I2C read of ICM-42607-P INT_STATUS2 (0x3B)
 *         over P11_PORT (0x00B200, PB_SEL |= 0x0C), updating poll_count,
 *         releasing PB_SEL, writing P2M_MESSAGE (0x001EE8), and raising
 *         P11_SYSTEM->P2M_INT_SET (0x00A604 = 0x0408) on WOM hit.
 *   18b2: 70 f3 ff 01         {r8-r0} = [sp++]
 *   18b6: a1 01               {psr, reti} = [sp++]
 *   18b8: 22 00               rti
 */
static const uint8_t k_p11_q32s_resident_stub[] = {
    0xE1u, 0x01u, 0x78u, 0xF3u, 0xFFu, 0x01u, 0x20u, 0xFBu, 0xAAu, 0x8Au, 0x00u, 0xF4u,
    0x40u, 0x89u, 0x01u, 0xFBu, 0x5Cu, 0x16u, 0x00u, 0x42u, 0xC2u, 0xFFu, 0x57u, 0x31u,
    0x31u, 0x50u, 0x20u, 0xF2u, 0x0Au, 0x11u, 0x70u, 0x62u, 0x00u, 0xE0u, 0x07u, 0x01u,
    0x82u, 0xFCu, 0x0Cu, 0x08u, 0x80u, 0x44u, 0x30u, 0xFDu, 0x0Cu, 0x09u, 0x88u, 0x44u,
    0x06u, 0xF4u, 0x0Cu, 0x29u, 0x04u, 0xF4u, 0x0Cu, 0x29u, 0x20u, 0x44u, 0x30u, 0xFDu,
    0x0Cu, 0x09u, 0x28u, 0x44u, 0x03u, 0xF4u, 0x0Cu, 0x29u, 0x00u, 0xF4u, 0x0Cu, 0x29u,
    0x50u, 0x62u, 0x03u, 0xF4u, 0x04u, 0x29u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u,
    0x23u, 0x44u, 0x73u, 0xB1u, 0x2Bu, 0x44u, 0x33u, 0x44u, 0x73u, 0xB1u, 0x3Bu, 0x44u,
    0x00u, 0x00u, 0x23u, 0x44u, 0xF3u, 0xB1u, 0x2Bu, 0x44u, 0x33u, 0x44u, 0xF3u, 0xB1u,
    0x3Bu, 0x44u, 0x00u, 0x00u, 0x45u, 0xC0u, 0x83u, 0x70u, 0x54u, 0x08u, 0x10u, 0x05u,
    0xF0u, 0xEFu, 0x07u, 0xD0u, 0x20u, 0x44u, 0x70u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u,
    0x36u, 0xFDu, 0x04u, 0x09u, 0x03u, 0x18u, 0x30u, 0x44u, 0x06u, 0xFDu, 0x04u, 0x09u,
    0x3Eu, 0x44u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u, 0x20u, 0x44u, 0xF0u, 0xB1u,
    0x28u, 0x44u, 0x30u, 0x44u, 0xF0u, 0xB1u, 0x38u, 0x44u, 0x00u, 0x00u, 0x64u, 0xC0u,
    0x53u, 0xF3u, 0xE5u, 0xFFu, 0x03u, 0xF4u, 0x04u, 0x29u, 0x03u, 0xF4u, 0x08u, 0x29u,
    0x00u, 0x00u, 0x10u, 0x44u, 0x23u, 0x44u, 0xF3u, 0xB1u, 0x2Bu, 0x44u, 0x33u, 0x44u,
    0xF3u, 0xB1u, 0x3Bu, 0x44u, 0x00u, 0x00u, 0x14u, 0x70u, 0x03u, 0x70u, 0x22u, 0xF3u,
    0x8Bu, 0x00u, 0x66u, 0x62u, 0x87u, 0x70u, 0x90u, 0x05u, 0xF0u, 0xEFu, 0x06u, 0xD0u,
    0x20u, 0x44u, 0x70u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0x70u, 0xB1u, 0x02u, 0x18u,
    0x30u, 0x44u, 0x10u, 0xB1u, 0x38u, 0x44u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u,
    0x20u, 0x44u, 0xF0u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0xF0u, 0xB1u, 0x38u, 0x44u,
    0x00u, 0x00u, 0x76u, 0xC0u, 0x57u, 0xF3u, 0xE7u, 0xFFu, 0x03u, 0xF4u, 0x04u, 0x29u,
    0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u, 0x10u, 0x44u, 0x26u, 0x44u, 0xF6u, 0xB1u,
    0x2Eu, 0x44u, 0x36u, 0x44u, 0xF6u, 0xB1u, 0x3Eu, 0x44u, 0x00u, 0x00u, 0x22u, 0xF3u,
    0x61u, 0x00u, 0x03u, 0xF4u, 0x04u, 0x29u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u,
    0x20u, 0x44u, 0x70u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0x70u, 0xB1u, 0x38u, 0x44u,
    0x00u, 0x00u, 0x20u, 0x44u, 0xF0u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0xF0u, 0xB1u,
    0x38u, 0x44u, 0x00u, 0x00u, 0x15u, 0xB0u, 0x86u, 0x70u, 0x50u, 0x05u, 0xF0u, 0xEFu,
    0x06u, 0xD0u, 0x20u, 0x44u, 0x70u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0x70u, 0xB1u,
    0x02u, 0x18u, 0x30u, 0x44u, 0x10u, 0xB1u, 0x38u, 0x44u, 0x03u, 0xF4u, 0x08u, 0x29u,
    0x00u, 0x00u, 0x20u, 0x44u, 0xF0u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0xF0u, 0xB1u,
    0x38u, 0x44u, 0x00u, 0x00u, 0x6Du, 0xC0u, 0x56u, 0xF3u, 0xE7u, 0xFFu, 0x03u, 0xF4u,
    0x04u, 0x29u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u, 0x10u, 0x44u, 0x25u, 0x44u,
    0xF5u, 0xB1u, 0x2Du, 0x44u, 0x35u, 0x44u, 0xF5u, 0xB1u, 0x3Du, 0x44u, 0x00u, 0x00u,
    0x22u, 0xF3u, 0x24u, 0x00u, 0x03u, 0xF4u, 0x04u, 0x29u, 0x84u, 0x70u, 0x11u, 0x18u,
    0x90u, 0xB1u, 0x38u, 0x44u, 0x00u, 0x00u, 0x10u, 0x44u, 0x25u, 0x44u, 0xF5u, 0xB1u,
    0x2Du, 0x44u, 0x35u, 0x44u, 0xF5u, 0xB1u, 0x3Du, 0x44u, 0x81u, 0xFDu, 0x10u, 0x00u,
    0xDFu, 0xFDu, 0x08u, 0x03u, 0x00u, 0x00u, 0xF4u, 0x8Fu, 0x03u, 0x08u, 0x30u, 0x44u,
    0xEDu, 0x39u, 0x10u, 0xB1u, 0x38u, 0x44u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u,
    0x20u, 0x44u, 0xF0u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u, 0xF0u, 0xB1u, 0x38u, 0x44u,
    0x00u, 0x00u, 0x04u, 0x70u, 0x20u, 0x44u, 0x70u, 0xB1u, 0x28u, 0x44u, 0x30u, 0x44u,
    0x70u, 0xB1u, 0x38u, 0x44u, 0x03u, 0xF4u, 0x08u, 0x29u, 0x00u, 0x00u, 0x03u, 0xF4u,
    0x04u, 0x29u, 0x40u, 0x42u, 0x10u, 0x80u, 0x48u, 0x42u, 0x4Bu, 0x63u, 0x17u, 0x38u,
    0x60u, 0xFFu, 0x07u, 0x39u, 0x14u, 0x00u, 0x10u, 0x70u, 0x58u, 0x63u, 0x00u, 0x70u,
    0x78u, 0x62u, 0x03u, 0xF4u, 0x0Cu, 0x29u, 0x00u, 0x44u, 0x30u, 0xFDu, 0x0Cu, 0x09u,
    0x08u, 0x44u, 0xC0u, 0xF4u, 0x40u, 0x89u, 0x00u, 0xFBu, 0xE8u, 0x1Eu, 0x0Bu, 0x60u,
    0x20u, 0xFCu, 0xF8u, 0xF3u, 0x01u, 0xFBu, 0x08u, 0x04u, 0x09u, 0x40u, 0x70u, 0xF3u,
    0xFFu, 0x01u, 0xA1u, 0x01u, 0x22u, 0x00u, 0x00u, 0x00u
};

_Static_assert(sizeof(k_p11_q32s_resident_stub) == 572u,
               "k_p11_q32s_resident_stub must contain the exact 572-byte q32s ISR binary");
_Static_assert((S40_P11_WOM_CODE_OFFSET - S40_P11_WOM_NVRAM_OFFSET) +
                   sizeof(k_p11_q32s_resident_stub) <= S40_P11_WOM_NVRAM_MAX_BYTES,
               "Resident q32s WOM ISR must fit inside free P11_NVRAM (0x165C..0x1EBF)");

#if !defined(S40_HOST_TEST)

#define S40_P11_RAM_PTR         ((volatile uint8_t *)(uintptr_t)S40_P11_RAM_MSYS_BASE)
#define S40_P11_ICFG01_REG      (*(volatile uint32_t *)(uintptr_t)(S40_P11_Q32S_MSYS_BASE + 0x0104u))
#define S40_P11_CLK_WKUP_EN_REG (*(volatile uint32_t *)(uintptr_t)0x00F2A408u)
#define S40_P11_SYS             ((s40_p11_system_regs_t *)(uintptr_t)S40_P11_SYSTEM_MSYS_BASE)
#define S40_P11_TMR1            ((s40_p11_lptmr_regs_t *)(uintptr_t)S40_P11_LPTMR1_MSYS_BASE)
#define S40_P11_PRT             ((s40_p11_port_regs_t *)(uintptr_t)S40_P11_PORT_MSYS_BASE)

/* br50 P33 edge wakeup SDK primitives (cpu.a) */
typedef enum {
    S40_P33_RISING_EDGE  = 1,
    S40_P33_FALLING_EDGE = 2,
    S40_P33_BOTH_EDGE    = 3
} s40_p33_wkup_edge_t;

struct s40_p33_io_wkup_cfg {
    unsigned int gpio;
    unsigned int pullup_down_mode;
    unsigned int filter;
    s40_p33_wkup_edge_t edge;
    void (*callback)(s40_p33_wkup_edge_t edge);
};

extern void __attribute__((weak)) p33_io_wakeup_port_init(const struct s40_p33_io_wkup_cfg *cfg);
extern void __attribute__((weak)) p33_io_wakeup_enable(unsigned int gpio, unsigned int enable);

static void s40_p33_int_edge_isr(s40_p33_wkup_edge_t edge)
{
    (void)edge;
    volatile s40_p11_wom_mailbox_t *mb =
        (volatile s40_p11_wom_mailbox_t *)(uintptr_t)S40_P11_WOM_MSYS_ADDR;
    mb->wakeup_triggered = 1u;
    mb->last_int_status2 = 0x01u;
}

static void s40_arm_p33_int_wakeup_hw(int gpio_pin, bool enable)
{
    if (gpio_pin < 0) {
        return;
    }
    if (enable && p33_io_wakeup_port_init != NULL) {
        struct s40_p33_io_wkup_cfg cfg = {
            .gpio             = (unsigned int)gpio_pin,
            .pullup_down_mode = 0u,
            .filter           = 0u,
            .edge             = S40_P33_RISING_EDGE,
            .callback         = s40_p33_int_edge_isr
        };
        p33_io_wakeup_port_init(&cfg);
    }
    if (p33_io_wakeup_enable != NULL) {
        p33_io_wakeup_enable((unsigned int)gpio_pin, enable ? 1u : 0u);
    }
}

static inline void p11_sim_sync_pads(void)
{
}

static inline bool p11_read_pb_sda(void)
{
    return (S40_P11_PRT->PB_IN & S40_P11_PB_SDA_BIT) != 0u;
}

static inline void p11_i2c_short_delay(void)
{
    /* On ~200 kHz LRC / 16 MHz RC, 1-2 NOPs yields <150 us total 1-byte I2C read */
    __asm__ volatile("nop");
}

#else /* S40_HOST_TEST */

/* Shared wire evaluator implemented in s40_icm42607p.c */
extern bool s40_sim_i2c_eval_wires(bool master_scl_low, bool master_sda_low);

static uint8_t               g_sim_p11_ram[S40_P11_RAM_SIZE_BYTES];
static uint32_t              g_sim_p11_icfg01      = 0u;
static uint32_t              g_sim_p11_clk_wkup_en = 0u;
static s40_p11_system_regs_t g_sim_p11_sys;
static s40_p11_lptmr_regs_t  g_sim_p11_tmr1;
static uint32_t              g_sim_p11_pb_in_shadow = S40_P11_PB_I2C_MASK;
static s40_p11_port_regs_t   g_sim_p11_prt;
static int                   g_sim_p33_armed_gpio   = -1;

#define S40_P11_RAM_PTR         ((volatile uint8_t *)g_sim_p11_ram)
#define S40_P11_ICFG01_REG      (g_sim_p11_icfg01)
#define S40_P11_CLK_WKUP_EN_REG (g_sim_p11_clk_wkup_en)
#define S40_P11_SYS             (&g_sim_p11_sys)
#define S40_P11_TMR1            (&g_sim_p11_tmr1)
#define S40_P11_PRT             (&g_sim_p11_prt)

static void s40_arm_p33_int_wakeup_hw(int gpio_pin, bool enable)
{
    g_sim_p33_armed_gpio = (enable && gpio_pin >= 0) ? gpio_pin : -1;
}

static void p11_sim_sync_pads(void)
{
    /* P11 only drives physical PB02/PB03 pads when PB_SEL bits [3:2] are set! */
    if ((g_sim_p11_prt.PB_SEL & S40_P11_PB_I2C_MASK) != S40_P11_PB_I2C_MASK) {
        g_sim_p11_pb_in_shadow = S40_P11_PB_I2C_MASK;
        return;
    }
    bool scl_low = ((g_sim_p11_prt.PB_DIR & S40_P11_PB_SCL_BIT) == 0u) &&
                   ((g_sim_p11_prt.PB_OUT & S40_P11_PB_SCL_BIT) == 0u);
    bool sda_low = ((g_sim_p11_prt.PB_DIR & S40_P11_PB_SDA_BIT) == 0u) &&
                   ((g_sim_p11_prt.PB_OUT & S40_P11_PB_SDA_BIT) == 0u);
    bool wire_sda = s40_sim_i2c_eval_wires(scl_low, sda_low);

    uint32_t in_bits = 0u;
    if (!scl_low) {
        in_bits |= S40_P11_PB_SCL_BIT;
    }
    if (wire_sda) {
        in_bits |= S40_P11_PB_SDA_BIT;
    }
    g_sim_p11_pb_in_shadow = in_bits;
}

static inline bool p11_read_pb_sda(void)
{
    p11_sim_sync_pads();
    return (g_sim_p11_pb_in_shadow & S40_P11_PB_SDA_BIT) != 0u;
}

static inline void p11_i2c_short_delay(void)
{
}

#endif /* S40_HOST_TEST */

static inline volatile s40_p11_wom_mailbox_t *p11_mailbox_ptr(void)
{
    return (volatile s40_p11_wom_mailbox_t *)(uintptr_t)(S40_P11_RAM_PTR + S40_P11_WOM_NVRAM_OFFSET);
}

/* ==========================================================================
 * 3. P11 Open-Drain Bit-Bang Master I2C (<150 us Single-Register WOM Poll)
 * ========================================================================== */

static inline void p11_scl_hi(void)
{
    S40_P11_PRT->PB_DIR |= S40_P11_PB_SCL_BIT;
    p11_sim_sync_pads();
}

static inline void p11_scl_lo(void)
{
    S40_P11_PRT->PB_OUT &= ~S40_P11_PB_SCL_BIT;
    S40_P11_PRT->PB_DIR &= ~S40_P11_PB_SCL_BIT;
    p11_sim_sync_pads();
}

static inline void p11_sda_hi(void)
{
    S40_P11_PRT->PB_DIR |= S40_P11_PB_SDA_BIT;
    p11_sim_sync_pads();
}

static inline void p11_sda_lo(void)
{
    S40_P11_PRT->PB_OUT &= ~S40_P11_PB_SDA_BIT;
    S40_P11_PRT->PB_DIR &= ~S40_P11_PB_SDA_BIT;
    p11_sim_sync_pads();
}

static void p11_bb_i2c_start(void)
{
    p11_sda_hi();
    p11_i2c_short_delay();
    p11_scl_hi();
    p11_i2c_short_delay();
    p11_sda_lo();
    p11_i2c_short_delay();
    p11_scl_lo();
}

static void p11_bb_i2c_stop(void)
{
    p11_sda_lo();
    p11_i2c_short_delay();
    p11_scl_hi();
    p11_i2c_short_delay();
    p11_sda_hi();
}

static bool p11_bb_i2c_tx(uint8_t byte)
{
    for (uint8_t i = 0u; i < 8u; i++) {
        if ((byte & 0x80u) != 0u) {
            p11_sda_hi();
        } else {
            p11_sda_lo();
        }
        byte = (uint8_t)(byte << 1);
        p11_i2c_short_delay();
        p11_scl_hi();
        p11_i2c_short_delay();
        p11_scl_lo();
    }
    p11_sda_hi();
    p11_i2c_short_delay();
    p11_scl_hi();
    bool ack = !p11_read_pb_sda();
    p11_i2c_short_delay();
    p11_scl_lo();
    return ack;
}

static uint8_t p11_bb_i2c_rx_nack(void)
{
    uint8_t val = 0u;
    p11_sda_hi();
    for (uint8_t i = 0u; i < 8u; i++) {
        p11_i2c_short_delay();
        p11_scl_hi();
        val = (uint8_t)((val << 1) | (p11_read_pb_sda() ? 1u : 0u));
        p11_i2c_short_delay();
        p11_scl_lo();
    }
    /* Send NACK (SDA=1) on final byte */
    p11_sda_hi();
    p11_i2c_short_delay();
    p11_scl_hi();
    p11_i2c_short_delay();
    p11_scl_lo();
    return val;
}

/*
 * Resident P11 LPTMR1 2 Hz WOM Poller Routine:
 * Claims PB02/PB03 via P11_PORT->PB_SEL, reads 1 byte from ICM-42607-P
 * INT_STATUS2 (0x3B) in ~38 SCL edges (<150 us), and triggers P2M wakeup
 * on WOM_X/Y/Z hit.
 */
static int p11_q32s_lptmr1_wom_poll_once(uint8_t *out_status2)
{
    volatile s40_p11_wom_mailbox_t *mb = p11_mailbox_ptr();
    if (mb->magic != S40_P11_WOM_MAGIC || mb->armed == 0u) {
        return 0;
    }

    /* Clear LPTMR1 pending flag (BIT(6)) */
    S40_P11_TMR1->CON0 |= (1u << 6);

    /* Ensure P11 owns PB02 (SDA) and PB03 (SCL) with 10 kOhm pull-up */
    S40_P11_PRT->PB_PD0 &= ~S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_PU0 |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_DIE |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_OUT &= ~S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_DIR |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_SEL |= S40_P11_PB_I2C_MASK;
    p11_sim_sync_pads();

    uint8_t wr_addr = (uint8_t)((mb->i2c_addr_7bit << 1) | 0u);
    uint8_t rd_addr = (uint8_t)((mb->i2c_addr_7bit << 1) | 1u);
    uint8_t status2 = 0u;
    bool ok = false;

    p11_bb_i2c_start();
    if (p11_bb_i2c_tx(wr_addr) && p11_bb_i2c_tx(mb->wom_status_reg)) {
        p11_bb_i2c_start();
        if (p11_bb_i2c_tx(rd_addr)) {
            status2 = p11_bb_i2c_rx_nack();
            ok = true;
        }
    }
    p11_bb_i2c_stop();

    mb->poll_count++;
    mb->last_int_status2 = status2;
    if (out_status2 != NULL) {
        *out_status2 = status2;
    }

    if (ok && (status2 & 0x07u) != 0u) {
        /* WOM pickup detected! Release PB02/PB03 back to MSYS and fire P2M wake */
        mb->wakeup_triggered = 1u;
        mb->armed            = 0u;
        S40_P11_PRT->PB_DIR |= S40_P11_PB_I2C_MASK;
        S40_P11_PRT->PB_SEL &= ~S40_P11_PB_I2C_MASK;
        S40_P11_TMR1->CON0   = (1u << 6); /* Stop LPTMR1 */

        /* Record wakeup event in P2M_MESSAGE + raise P2M hardware interrupt */
        S40_P11_RAM_PTR[S40_P11_P2M_MSG_OFFSET + S40_P2M_WOM_EVENT_OFF] = status2;
        S40_P11_SYS->P2M_INT_SET = S40_P2M_WK_INDEX_BIT | S40_P2M_USER_INDEX_BIT;
        return 1;
    }
    return 0;
}

/* Exported q32s LPTMR1 ISR entry symbol for P11 resident builds */
void s40_p11_q32s_lptmr1_isr_entry(void);
void s40_p11_q32s_lptmr1_isr_entry(void)
{
    (void)p11_q32s_lptmr1_wom_poll_once(NULL);
}

/* ==========================================================================
 * 4. MSYS Staging, Bus Handoff & Wakeup Recovery API
 * ========================================================================== */

int s40_p11_wom_stage_nvram(s40_deep_sleep_submode_t submode, int detected_int_pin,
                            uint16_t poll_period_ms)
{
    if (poll_period_ms == 0u) {
        poll_period_ms = 500u; /* 2 Hz default */
    }
    const size_t code_off_in_nvram = S40_P11_WOM_CODE_OFFSET - S40_P11_WOM_NVRAM_OFFSET;
    if (code_off_in_nvram + sizeof(k_p11_q32s_resident_stub) > S40_P11_WOM_NVRAM_MAX_BYTES) {
        return -1;
    }

    /* 1. Clear unused P11_NVRAM staging region (0x165C..0x1EBF) */
    for (size_t i = 0u; i < S40_P11_WOM_NVRAM_MAX_BYTES; i++) {
        S40_P11_RAM_PTR[S40_P11_WOM_NVRAM_OFFSET + i] = 0u;
    }

    /* 2. Copy resident q32s stub to 0x00F21680 */
    for (size_t i = 0u; i < sizeof(k_p11_q32s_resident_stub); i++) {
        S40_P11_RAM_PTR[S40_P11_WOM_CODE_OFFSET + i] = k_p11_q32s_resident_stub[i];
    }

    /* 3. Populate shared mailbox at 0x00F2165C */
    volatile s40_p11_wom_mailbox_t *mb = p11_mailbox_ptr();
    mb->magic              = S40_P11_WOM_MAGIC;
    mb->submode            = (uint8_t)submode;
    mb->i2c_addr_7bit      = S40_IMU_I2C_ADDR_7BIT;
    mb->wom_status_reg     = S40_ICM_REG_INT_STATUS2;
    mb->armed              = 1u;
    mb->poll_period_ms     = poll_period_ms;
    mb->code_size_bytes    = (uint16_t)sizeof(k_p11_q32s_resident_stub);
    mb->lrc_hz             = S40_P11_DEFAULT_LRC_HZ;
    mb->poll_count         = 0u;
    mb->last_int_status2   = 0u;
    mb->wakeup_triggered   = 0u;
    mb->int_pin            = (detected_int_pin >= 0) ? (uint8_t)detected_int_pin : 0xFFu;
    mb->entry_vector_addr  = S40_P11_WOM_CODE_OFFSET;
    mb->soff_stack_top     = S40_P11_WOM_SOFF_SP_TOP;

    /* 4. Configure Sub-mode 3A (P33 edge) vs Sub-mode 3B (P11_LPTMR1 2 Hz poller) */
    if (submode == S40_DEEP_SUBMODE_3A_P33_INT && detected_int_pin >= 0) {
        S40_P11_TMR1->CON0 = (1u << 6); /* LPTMR1 disabled in 3A */
        s40_arm_p33_int_wakeup_hw(detected_int_pin, true);
    } else {
        s40_arm_p33_int_wakeup_hw(detected_int_pin, false);

        /* Install q32s IRQ_LP_TMR1_IDX (10) vector at P11 ISR_BASE + 10*4 (0x00F20028),
         * enable LPTMR1 wakeup in P11_CLOCK->WKUP_EN (BIT(10)), and set IE=1/prio=0 in
         * P11_Q32S->ICFG01[11:8] (exact HWI_Install + lp_timer_init hardware sequence). */
        volatile uint32_t *isr_vec =
            (volatile uint32_t *)(uintptr_t)(S40_P11_RAM_PTR + (S40_P11_IRQ_LPTMR1_IDX * 4u));
        *isr_vec = S40_P11_WOM_CODE_OFFSET;
        S40_P11_CLK_WKUP_EN_REG |= (1u << 10);
        S40_P11_ICFG01_REG = (S40_P11_ICFG01_REG & ~(0xFu << 8)) | (0x1u << 8);

        /* Program P11_LPTMR1 for 2 Hz (500 ms) on ~200 kHz LRC with /4 prescaler:
         *   raw_ticks = 200,000 * 500 / 1000 = 100,000 -> /4 prescaler (div_idx=1)
         *   PRD = 25,000 (fits 16-bit LPTMR counter range 257..49148)
         *   CON2 = BIT(8) clk_en | (1 << 4) div4 | 0x03 LRC_src = 0x0113 */
        uint32_t raw_ticks = ((uint32_t)S40_P11_DEFAULT_LRC_HZ * (uint32_t)poll_period_ms) / 1000u;
        uint32_t prd_ticks = raw_ticks / 4u;
        S40_P11_TMR1->CON0 = (1u << 6); /* Stop & clear pending */
        S40_P11_TMR1->CON2 = (1u << 4) | 0x03u;
        S40_P11_TMR1->PRD  = prd_ticks;
        S40_P11_TMR1->CON1 = (S40_P11_TMR1->CON1 | 0x01u) & ~0x02u;
        S40_P11_TMR1->CON0 = (1u << 6) | (1u << 3) | (1u << 1) | (1u << 0);
        S40_P11_TMR1->CON2 |= (1u << 8);
    }
    return 0;
}

int s40_p11_wom_enter_bus_handoff(void)
{
    /* Configure P11_PORT PB02/PB03 open-drain idle HIGH with 10 kOhm pull-ups,
     * then assert PB_SEL |= BIT(2)|BIT(3) so P11 owns the IMU I2C bus! */
    S40_P11_PRT->PB_PD0 &= ~S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_PU0 |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_DIE |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_OUT &= ~S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_DIR |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_SEL |= S40_P11_PB_I2C_MASK;
    p11_sim_sync_pads();
    return 0;
}

int s40_p11_wom_reclaim_bus_to_msys(void)
{
    S40_P11_PRT->PB_DIR |= S40_P11_PB_I2C_MASK;
    S40_P11_PRT->PB_SEL &= ~S40_P11_PB_I2C_MASK;
    p11_sim_sync_pads();
    return 0;
}

bool s40_p11_wom_check_and_clear_wakeup(uint8_t *out_status2)
{
    volatile s40_p11_wom_mailbox_t *mb = p11_mailbox_ptr();
    if (mb->magic == S40_P11_WOM_MAGIC && mb->wakeup_triggered != 0u) {
        if (out_status2 != NULL) {
            *out_status2 = mb->last_int_status2;
        }
        mb->wakeup_triggered = 0u;
        mb->armed            = 0u;
        S40_P11_RAM_PTR[S40_P11_P2M_MSG_OFFSET + S40_P2M_WOM_EVENT_OFF] = 0u;
        S40_P11_SYS->P2M_INT_CLR = S40_P2M_WK_INDEX_BIT | S40_P2M_USER_INDEX_BIT;
        (void)s40_p11_wom_reclaim_bus_to_msys();
        return true;
    }
    return false;
}

int s40_p11_wom_disarm(void)
{
    volatile s40_p11_wom_mailbox_t *mb = p11_mailbox_ptr();
    if (mb->magic == S40_P11_WOM_MAGIC) {
        if (mb->int_pin != 0xFFu) {
            s40_arm_p33_int_wakeup_hw((int)mb->int_pin, false);
        }
        mb->armed            = 0u;
        mb->wakeup_triggered = 0u;
    }
    S40_P11_TMR1->CON0 = (1u << 6);
    (void)s40_p11_wom_reclaim_bus_to_msys();
    return 0;
}

const volatile s40_p11_wom_mailbox_t *s40_p11_wom_get_mailbox(void)
{
    return p11_mailbox_ptr();
}

#ifdef S40_HOST_TEST
uint32_t s40_imu_sim_get_p11_pb_sel(void)
{
    return S40_P11_PRT->PB_SEL;
}

uint32_t s40_imu_sim_get_p11_lptmr1_prd(void)
{
    return S40_P11_TMR1->PRD;
}

uint32_t s40_imu_sim_get_p2m_int_set(void)
{
    return S40_P11_SYS->P2M_INT_SET;
}

const volatile uint8_t *s40_imu_sim_get_p11_nvram_code(size_t *out_len)
{
    if (out_len != NULL) {
        *out_len = sizeof(k_p11_q32s_resident_stub);
    }
    return S40_P11_RAM_PTR + S40_P11_WOM_CODE_OFFSET;
}

bool s40_imu_sim_is_p33_edge_armed(int gpio_pin)
{
    return (gpio_pin >= 0) && (g_sim_p33_armed_gpio == gpio_pin);
}

int s40_p11_wom_sim_step_lptmr1(uint32_t now_ms)
{
    uint8_t st2 = 0u;
    int woke = p11_q32s_lptmr1_wom_poll_once(&st2);
    if (woke > 0) {
        s40_sleep_on_hardware_wom_wake(now_ms, st2);
    }
    return woke;
}

int s40_imu_sim_fire_p33_int_edge(uint32_t now_ms)
{
    volatile s40_p11_wom_mailbox_t *mb = p11_mailbox_ptr();
    if (g_sim_p33_armed_gpio < 0 || mb->magic != S40_P11_WOM_MAGIC || mb->armed == 0u) {
        return 0;
    }
    mb->wakeup_triggered = 1u;
    mb->armed            = 0u;
    mb->last_int_status2 = 0x01u;
    S40_P11_SYS->P2M_INT_SET = S40_P2M_WK_INDEX_BIT;
    s40_sleep_on_hardware_wom_wake(now_ms, 0x01u);
    return 1;
}
#endif /* S40_HOST_TEST */
