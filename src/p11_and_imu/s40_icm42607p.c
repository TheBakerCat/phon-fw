/*
 * Haylou S40 (JL7083F6 / br50) Clean-Slate Open Firmware
 * File: src/p11_and_imu/s40_icm42607p.c
 *
 * Zero-Blob TDK InvenSense ICM-42607-P (0x60) / ICM-42670-P (0x67) Driver:
 *   - PC01 (IO_PORTC_01) LOW -> HIGH power-rail reset + 10 ms POR delay
 *     matching stock v1.0.3.0 board_init (0x04018B1C..0x04018B56).
 *   - Open-drain Master Software I2C on PB03 (SCL) & PB02 (SDA) @ 0x69.
 *   - <2 ms Non-Destructive Boot INT1/INT2 Push-Pull GPIO Auto-Discovery
 *     (6-step 0b101010 signature across unallocated PORTA/B/C/D inputs).
 *   - MREG1 indirect register engine (BLK_SEL_W=0x79, MADDR_W=0x7A, M_W=0x7B)
 *     with mandatory MCLK_RDY handshake and 10 us datasheet settle delays.
 *   - Hardware Wake-on-Motion (WOM) @ 12.5 Hz LP Accel (differential, OR-ed)
 *     and Low-Noise 6-axis 16-byte FIFO streaming (100 Hz / 400 Hz tap mode)
 *     with stock S40 earcup mounting matrix (-X=Up, -Y=Forward, -Z=Right).
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "s40/s40_imu_p11.h"

#include <string.h>
#ifdef S40_HOST_TEST
#include <math.h>
#endif

/* ==========================================================================
 * 1. JL7083F6 (br50) GPIO MMIO & Host Simulation Backend
 * ========================================================================== */

typedef struct {
    volatile uint32_t IN;
    volatile uint32_t OUT;
    volatile uint32_t DIR;
    volatile uint32_t DIE;
    volatile uint32_t DIEH;
    volatile uint32_t PU0;
    volatile uint32_t PU1;
    volatile uint32_t PD0;
    volatile uint32_t PD1;
    volatile uint32_t HD0;
    volatile uint32_t HD1;
    volatile uint32_t SPL;
    volatile uint32_t CON;
} s40_jl_port_regs_t;

/* Unallocated S40 GPIOs safe to probe as inputs during <2 ms INT1/INT2 scan:
 *   PORTA (0x007F): PA01..PA06 are ANC FF/FB mics -> only PA00 (0x0001) free.
 *   PORTB (0x001F): PB01=ADKEY, PB02=SDA, PB03=SCL -> PB00, PB04 (0x0011) free.
 *   PORTC (0x00FF): PC01=IMU_VDD, PC03=HOLD, PC04=WKUP, PC07=RF -> PC00,02,05,06 (0x0065).
 *   PORTD (0x03FF): PD02,03,04,07,08,09=Mics/Bias -> PD00,01,05,06 (0x0063).
 */
static const uint16_t k_unallocated_port_masks[4] = {
    0x0001u, /* PORTA */
    0x0011u, /* PORTB */
    0x0065u, /* PORTC */
    0x0063u  /* PORTD */
};

#define S40_PB_SDA_BIT  (1u << 2) /* PB02 */
#define S40_PB_SCL_BIT  (1u << 3) /* PB03 */
#define S40_PC_PWR_BIT  (1u << 1) /* PC01 */

#if !defined(S40_HOST_TEST)

/* Exact JL7083F6 (br50) ls_base (0x00FD0000) GPIO register banks */
#define S40_JL_PORTA    ((s40_jl_port_regs_t *)(uintptr_t)0x00FD3000u)
#define S40_JL_PORTB    ((s40_jl_port_regs_t *)(uintptr_t)0x00FD3100u)
#define S40_JL_PORTC    ((s40_jl_port_regs_t *)(uintptr_t)0x00FD3200u)
#define S40_JL_PORTD    ((s40_jl_port_regs_t *)(uintptr_t)0x00FD3300u)

/* Optional factory VM read (linked from vm.a on br50 target) */
extern int __attribute__((weak)) syscfg_read(uint16_t item_id, void *buf, uint16_t len);

static inline s40_jl_port_regs_t *s40_port_bank(uint8_t port_idx)
{
    switch (port_idx) {
    case 0: return S40_JL_PORTA;
    case 1: return S40_JL_PORTB;
    case 2: return S40_JL_PORTC;
    case 3: return S40_JL_PORTD;
    default: return NULL;
    }
}

static void s40_delay_us(uint32_t us)
{
    /* Conservative ~128-160 MHz pi32v2 busy-wait (~32 cycles/iteration -> ~5 iters/us) */
    volatile uint32_t loops = us * 28u;
    while (loops-- > 0u) {
        __asm__ volatile("nop");
    }
}

static inline void s40_i2c_half_bit_delay(void)
{
    volatile uint32_t n = 24u; /* ~250 kHz SCL matching soft_iic delay=50 */
    while (n-- > 0u) {
        __asm__ volatile("nop");
    }
}

static inline void s40_portb_bus_sync(void)
{
    /* Direct hardware pad update on JL7083F6 */
}

#else /* S40_HOST_TEST */

/* ==========================================================================
 * S40_HOST_TEST: Bit-Accurate Virtual GPIO Matrix + Open-Drain I2C ICM-42607-P
 * ========================================================================== */

static s40_jl_port_regs_t g_sim_ports[4];

typedef enum {
    SIM_I2C_IDLE = 0,
    SIM_I2C_RX_ADDR,
    SIM_I2C_RX_REG,
    SIM_I2C_RX_DATA,
    SIM_I2C_TX_DATA
} sim_i2c_state_t;

#define SIM_FIFO_MAX_PACKETS 128u
#define SIM_FIFO_PACKET_SIZE 16u

typedef struct {
    uint8_t         configured_whoami;
    int             wired_int1_gpio;
    int             wired_int2_gpio;
    bool            vdd_powered;
    uint8_t         bank0[256];
    uint8_t         mreg1[256];
    uint8_t         fifo_buf[SIM_FIFO_MAX_PACKETS * SIM_FIFO_PACKET_SIZE];
    uint16_t        fifo_head_pkt;
    uint16_t        fifo_pkt_count;
    uint8_t         fifo_byte_off;

    /* Bit-level open-drain I2C slave state machine */
    sim_i2c_state_t i2c_state;
    sim_i2c_state_t i2c_next_state;
    uint8_t         bits_sampled;
    uint8_t         shift_reg;
    uint8_t         cur_reg;
    uint8_t         tx_byte;
    bool            slave_drives_sda_low;
    bool            master_acked_read;
    bool            prev_wire_scl;
    bool            prev_wire_sda;
    uint32_t        total_us_elapsed;
} s40_sim_icm_chip_t;

static s40_sim_icm_chip_t g_sim_icm = {
    .configured_whoami = S40_IMU_WHOAMI_ICM42607P,
    .wired_int1_gpio   = -1,
    .wired_int2_gpio   = -1,
    .prev_wire_scl     = true,
    .prev_wire_sda     = true
};

static bool g_sim_initialized_once = false;

static inline s40_jl_port_regs_t *s40_port_bank(uint8_t port_idx)
{
    return (port_idx < 4u) ? &g_sim_ports[port_idx] : NULL;
}

static void sim_icm_reset_registers(void)
{
    memset(g_sim_icm.bank0, 0, sizeof(g_sim_icm.bank0));
    memset(g_sim_icm.mreg1, 0, sizeof(g_sim_icm.mreg1));
    g_sim_icm.bank0[S40_ICM_REG_WHO_AM_I]   = g_sim_icm.configured_whoami;
    g_sim_icm.bank0[S40_ICM_REG_MCLK_RDY]   = 0x08u; /* Internal RC ready when IDLE=1 */
    g_sim_icm.bank0[S40_ICM_REG_FIFO_CONFIG1] = 0x01u; /* Bypass default at POR */
    g_sim_icm.fifo_head_pkt  = 0u;
    g_sim_icm.fifo_pkt_count = 0u;
    g_sim_icm.fifo_byte_off  = 0u;
    g_sim_icm.i2c_state      = SIM_I2C_IDLE;
    g_sim_icm.slave_drives_sda_low = false;
}

static void sim_update_int_gpio_pins(void)
{
    /* Refresh default pull-up/pull-down levels on unallocated pins */
    for (uint8_t p = 0u; p < 4u; p++) {
        uint32_t in_val = g_sim_ports[p].IN;
        for (uint8_t b = 0u; b < 16u; b++) {
            /* Do not overwrite open-drain I2C wire state on PB02 (SDA) / PB03 (SCL) */
            if (p == 1u && (b == 2u || b == 3u)) {
                continue;
            }
            uint32_t mask = (1u << b);
            if ((g_sim_ports[p].DIR & mask) == 0u) {
                /* Output mode reflects OUT */
                if (g_sim_ports[p].OUT & mask) {
                    in_val |= mask;
                } else {
                    in_val &= ~mask;
                }
            } else {
                /* Input mode: pull-up -> 1, pull-down -> 0 */
                if (g_sim_ports[p].PU0 & mask) {
                    in_val |= mask;
                } else if (g_sim_ports[p].PD0 & mask) {
                    in_val &= ~mask;
                }
            }
        }
        g_sim_ports[p].IN = in_val;
    }

    if (!g_sim_icm.vdd_powered) {
        return;
    }

    uint8_t int_cfg = g_sim_icm.bank0[S40_ICM_REG_INT_CONFIG];
    bool wom_irq_active = (g_sim_icm.bank0[S40_ICM_REG_INT_STATUS2] & 0x07u) != 0u;

    /* INT1 line evaluation: INT_CONFIG bits [2:0] -> bit1=PP, bit0=Polarity(1=ActiveHigh) */
    if (g_sim_icm.wired_int1_gpio >= 0 && g_sim_icm.wired_int1_gpio < 64) {
        uint8_t p = (uint8_t)(g_sim_icm.wired_int1_gpio / 16);
        uint32_t bit = 1u << (uint32_t)(g_sim_icm.wired_int1_gpio % 16);
        bool push_pull   = (int_cfg & 0x02u) != 0u;
        bool active_high = (int_cfg & 0x01u) != 0u;
        bool asserted    = wom_irq_active && ((g_sim_icm.bank0[S40_ICM_REG_INT_SOURCE1] & 0x07u) != 0u);
        bool line_level  = asserted ? active_high : !active_high;

        if (push_pull) {
            if (line_level) {
                g_sim_ports[p].IN |= bit;
            } else {
                g_sim_ports[p].IN &= ~bit;
            }
        } else if (!line_level) {
            /* Open-drain pulls low only when driving 0 */
            g_sim_ports[p].IN &= ~bit;
        }
    }

    /* INT2 line evaluation: INT_CONFIG bits [5:3] -> bit4=PP, bit3=Polarity(1=ActiveHigh) */
    if (g_sim_icm.wired_int2_gpio >= 0 && g_sim_icm.wired_int2_gpio < 64) {
        uint8_t p = (uint8_t)(g_sim_icm.wired_int2_gpio / 16);
        uint32_t bit = 1u << (uint32_t)(g_sim_icm.wired_int2_gpio % 16);
        bool push_pull   = (int_cfg & 0x10u) != 0u;
        bool active_high = (int_cfg & 0x08u) != 0u;
        bool asserted    = wom_irq_active && ((g_sim_icm.bank0[S40_ICM_REG_INT_SOURCE4] & 0x07u) != 0u);
        bool line_level  = asserted ? active_high : !active_high;

        if (push_pull) {
            if (line_level) {
                g_sim_ports[p].IN |= bit;
            } else {
                g_sim_ports[p].IN &= ~bit;
            }
        } else if (!line_level) {
            g_sim_ports[p].IN &= ~bit;
        }
    }
}

static uint8_t sim_icm_read_register(uint8_t reg)
{
    if (reg == S40_ICM_REG_MCLK_RDY) {
        bool mclk_on = (g_sim_icm.bank0[S40_ICM_REG_PWR_MGMT0] & 0x1Fu) != 0u;
        return mclk_on ? 0x08u : 0x00u;
    }
    if (reg == S40_ICM_REG_INT_STATUS) {
        uint8_t st = g_sim_icm.bank0[S40_ICM_REG_INT_STATUS];
        if (g_sim_icm.fifo_pkt_count > 0u) {
            st |= 0x04u; /* FIFO_THS_INT */
        }
        return st;
    }
    if (reg == S40_ICM_REG_INT_STATUS2) {
        /* Read-to-clear WOM status register */
        uint8_t st2 = g_sim_icm.bank0[S40_ICM_REG_INT_STATUS2];
        g_sim_icm.bank0[S40_ICM_REG_INT_STATUS2] = 0u;
        sim_update_int_gpio_pins();
        return st2;
    }
    if (reg == S40_ICM_REG_FIFO_COUNTH) {
        /* INTF_CONFIG0 bit 6 = record count, bit 5 = endian (0 = little-endian) */
        uint16_t cnt = g_sim_icm.fifo_pkt_count;
        if ((g_sim_icm.bank0[S40_ICM_REG_INTF_CONFIG0] & 0x40u) == 0u) {
            cnt = (uint16_t)(cnt * SIM_FIFO_PACKET_SIZE);
        }
        if (g_sim_icm.bank0[S40_ICM_REG_INTF_CONFIG0] & 0x20u) {
            return (uint8_t)(cnt >> 8);
        }
        return (uint8_t)(cnt & 0xFFu);
    }
    if (reg == S40_ICM_REG_FIFO_COUNTL) {
        uint16_t cnt = g_sim_icm.fifo_pkt_count;
        if ((g_sim_icm.bank0[S40_ICM_REG_INTF_CONFIG0] & 0x40u) == 0u) {
            cnt = (uint16_t)(cnt * SIM_FIFO_PACKET_SIZE);
        }
        if (g_sim_icm.bank0[S40_ICM_REG_INTF_CONFIG0] & 0x20u) {
            return (uint8_t)(cnt & 0xFFu);
        }
        return (uint8_t)(cnt >> 8);
    }
    if (reg == S40_ICM_REG_FIFO_DATA) {
        if (g_sim_icm.fifo_pkt_count == 0u) {
            return 0x80u;
        }
        uint32_t base = (uint32_t)g_sim_icm.fifo_head_pkt * SIM_FIFO_PACKET_SIZE;
        uint8_t val = g_sim_icm.fifo_buf[base + g_sim_icm.fifo_byte_off];
        g_sim_icm.fifo_byte_off++;
        if (g_sim_icm.fifo_byte_off >= SIM_FIFO_PACKET_SIZE) {
            g_sim_icm.fifo_byte_off = 0u;
            g_sim_icm.fifo_head_pkt = (uint16_t)((g_sim_icm.fifo_head_pkt + 1u) % SIM_FIFO_MAX_PACKETS);
            g_sim_icm.fifo_pkt_count--;
        }
        return val;
    }
    if (reg == S40_ICM_REG_M_R) {
        uint8_t mclk_on = (g_sim_icm.bank0[S40_ICM_REG_PWR_MGMT0] & 0x10u);
        if (!mclk_on) {
            return 0xFFu;
        }
        if (g_sim_icm.bank0[S40_ICM_REG_BLK_SEL_R] == S40_ICM_MREG1_BLK_SEL) {
            uint8_t maddr = g_sim_icm.bank0[S40_ICM_REG_MADDR_R];
            uint8_t val = g_sim_icm.mreg1[maddr];
            g_sim_icm.bank0[S40_ICM_REG_MADDR_R] = (uint8_t)(maddr + 1u);
            return val;
        }
        return 0x00u;
    }
    return g_sim_icm.bank0[reg];
}

static void sim_icm_write_register(uint8_t reg, uint8_t val)
{
    if (reg == S40_ICM_REG_SIGNAL_PATH_RESET) {
        if (val & 0x10u) { /* SOFT_RESET_DEVICE_CONFIG */
            sim_icm_reset_registers();
            return;
        }
        if (val & 0x04u) { /* FIFO_FLUSH */
            g_sim_icm.fifo_head_pkt  = 0u;
            g_sim_icm.fifo_pkt_count = 0u;
            g_sim_icm.fifo_byte_off  = 0u;
        }
        g_sim_icm.bank0[reg] = val;
        return;
    }
    if (reg == S40_ICM_REG_M_W) {
        /* Datasheet rule: MREG1 writes require IDLE=1 (MCLK running) */
        if ((g_sim_icm.bank0[S40_ICM_REG_PWR_MGMT0] & 0x10u) != 0u &&
            g_sim_icm.bank0[S40_ICM_REG_BLK_SEL_W] == S40_ICM_MREG1_BLK_SEL) {
            uint8_t maddr = g_sim_icm.bank0[S40_ICM_REG_MADDR_W];
            g_sim_icm.mreg1[maddr] = val;
            g_sim_icm.bank0[S40_ICM_REG_MADDR_W] = (uint8_t)(maddr + 1u);
        }
        g_sim_icm.bank0[reg] = val;
        return;
    }
    if (reg == S40_ICM_REG_WHO_AM_I) {
        return; /* Read-only */
    }
    g_sim_icm.bank0[reg] = val;
    if (reg == S40_ICM_REG_INT_CONFIG ||
        reg == S40_ICM_REG_INT_SOURCE1 ||
        reg == S40_ICM_REG_INT_SOURCE4) {
        sim_update_int_gpio_pins();
    }
}

/* Shared bit-level open-drain I2C bus evaluator (called by both MSYS & P11 bit-bang) */
bool s40_sim_i2c_eval_wires(bool master_scl_low, bool master_sda_low)
{
    /* Check PC01 VDD rail state */
    bool pc01_high = ((g_sim_ports[2].DIR & S40_PC_PWR_BIT) == 0u) &&
                     ((g_sim_ports[2].OUT & S40_PC_PWR_BIT) != 0u);
    if (!pc01_high) {
        if (g_sim_icm.vdd_powered) {
            g_sim_icm.vdd_powered = false;
            sim_icm_reset_registers();
            sim_update_int_gpio_pins();
        }
    } else if (!g_sim_icm.vdd_powered) {
        g_sim_icm.vdd_powered = true;
        sim_icm_reset_registers();
        sim_update_int_gpio_pins();
    }

    bool wire_scl = !master_scl_low;
    bool wire_sda = !master_sda_low && !(g_sim_icm.vdd_powered && g_sim_icm.slave_drives_sda_low);

    if (g_sim_icm.vdd_powered) {
        /* START / Repeated START: SDA 1 -> 0 while SCL == 1 */
        if (g_sim_icm.prev_wire_scl && wire_scl && g_sim_icm.prev_wire_sda && !wire_sda) {
            g_sim_icm.i2c_state            = SIM_I2C_RX_ADDR;
            g_sim_icm.bits_sampled         = 0u;
            g_sim_icm.shift_reg            = 0u;
            g_sim_icm.slave_drives_sda_low = false;
        }
        /* STOP: SDA 0 -> 1 while SCL == 1 */
        else if (g_sim_icm.prev_wire_scl && wire_scl && !g_sim_icm.prev_wire_sda && wire_sda) {
            g_sim_icm.i2c_state            = SIM_I2C_IDLE;
            g_sim_icm.slave_drives_sda_low = false;
            g_sim_icm.fifo_byte_off        = 0u;
        }
        /* SCL Rising Edge (0 -> 1) */
        else if (!g_sim_icm.prev_wire_scl && wire_scl) {
            if (g_sim_icm.i2c_state == SIM_I2C_RX_ADDR ||
                g_sim_icm.i2c_state == SIM_I2C_RX_REG ||
                g_sim_icm.i2c_state == SIM_I2C_RX_DATA) {
                if (g_sim_icm.bits_sampled < 8u) {
                    g_sim_icm.shift_reg = (uint8_t)((g_sim_icm.shift_reg << 1) | (wire_sda ? 1u : 0u));
                    g_sim_icm.bits_sampled++;
                } else if (g_sim_icm.bits_sampled == 8u) {
                    g_sim_icm.bits_sampled = 9u;
                }
            } else if (g_sim_icm.i2c_state == SIM_I2C_TX_DATA) {
                if (g_sim_icm.bits_sampled < 8u) {
                    g_sim_icm.bits_sampled++;
                } else if (g_sim_icm.bits_sampled == 8u) {
                    g_sim_icm.master_acked_read = !wire_sda;
                    g_sim_icm.bits_sampled = 9u;
                }
            }
        }
        /* SCL Falling Edge (1 -> 0) */
        else if (g_sim_icm.prev_wire_scl && !wire_scl) {
            if (g_sim_icm.i2c_state == SIM_I2C_RX_ADDR ||
                g_sim_icm.i2c_state == SIM_I2C_RX_REG ||
                g_sim_icm.i2c_state == SIM_I2C_RX_DATA) {
                if (g_sim_icm.bits_sampled == 8u) {
                    uint8_t rx = g_sim_icm.shift_reg;
                    if (g_sim_icm.i2c_state == SIM_I2C_RX_ADDR) {
                        if ((rx >> 1) == S40_IMU_I2C_ADDR_7BIT) {
                            g_sim_icm.slave_drives_sda_low = true; /* ACK */
                            g_sim_icm.i2c_next_state = (rx & 0x01u) ? SIM_I2C_TX_DATA : SIM_I2C_RX_REG;
                        } else {
                            g_sim_icm.slave_drives_sda_low = false; /* NACK */
                            g_sim_icm.i2c_state = SIM_I2C_IDLE;
                        }
                    } else if (g_sim_icm.i2c_state == SIM_I2C_RX_REG) {
                        g_sim_icm.cur_reg = rx;
                        g_sim_icm.slave_drives_sda_low = true; /* ACK */
                        g_sim_icm.i2c_next_state = SIM_I2C_RX_DATA;
                    } else {
                        sim_icm_write_register(g_sim_icm.cur_reg, rx);
                        if (g_sim_icm.cur_reg != S40_ICM_REG_M_W &&
                            g_sim_icm.cur_reg != S40_ICM_REG_FIFO_DATA) {
                            g_sim_icm.cur_reg++;
                        }
                        g_sim_icm.slave_drives_sda_low = true; /* ACK */
                        g_sim_icm.i2c_next_state = SIM_I2C_RX_DATA;
                    }
                } else if (g_sim_icm.bits_sampled == 9u) {
                    g_sim_icm.bits_sampled = 0u;
                    g_sim_icm.shift_reg    = 0u;
                    g_sim_icm.i2c_state    = g_sim_icm.i2c_next_state;
                    if (g_sim_icm.i2c_state == SIM_I2C_TX_DATA) {
                        g_sim_icm.tx_byte = sim_icm_read_register(g_sim_icm.cur_reg);
                        if (g_sim_icm.cur_reg != S40_ICM_REG_FIFO_DATA &&
                            g_sim_icm.cur_reg != S40_ICM_REG_M_R) {
                            g_sim_icm.cur_reg++;
                        }
                        g_sim_icm.slave_drives_sda_low = ((g_sim_icm.tx_byte & 0x80u) == 0u);
                    } else {
                        g_sim_icm.slave_drives_sda_low = false;
                    }
                }
            } else if (g_sim_icm.i2c_state == SIM_I2C_TX_DATA) {
                if (g_sim_icm.bits_sampled < 8u) {
                    uint8_t next_bit = (uint8_t)((g_sim_icm.tx_byte << g_sim_icm.bits_sampled) & 0x80u);
                    g_sim_icm.slave_drives_sda_low = (next_bit == 0u);
                } else if (g_sim_icm.bits_sampled == 8u) {
                    /* Release SDA so master can drive ACK/NACK */
                    g_sim_icm.slave_drives_sda_low = false;
                } else if (g_sim_icm.bits_sampled == 9u) {
                    if (g_sim_icm.master_acked_read) {
                        g_sim_icm.bits_sampled = 0u;
                        g_sim_icm.tx_byte = sim_icm_read_register(g_sim_icm.cur_reg);
                        if (g_sim_icm.cur_reg != S40_ICM_REG_FIFO_DATA &&
                            g_sim_icm.cur_reg != S40_ICM_REG_M_R) {
                            g_sim_icm.cur_reg++;
                        }
                        g_sim_icm.slave_drives_sda_low = ((g_sim_icm.tx_byte & 0x80u) == 0u);
                    } else {
                        g_sim_icm.i2c_state = SIM_I2C_IDLE;
                        g_sim_icm.slave_drives_sda_low = false;
                    }
                }
            }
        }
    }

    wire_sda = !master_sda_low && !(g_sim_icm.vdd_powered && g_sim_icm.slave_drives_sda_low);
    g_sim_icm.prev_wire_scl = wire_scl;
    g_sim_icm.prev_wire_sda = wire_sda;
    return wire_sda;
}

static void s40_portb_bus_sync(void)
{
    if (!g_sim_initialized_once) {
        s40_imu_sim_reset_all(S40_IMU_WHOAMI_ICM42607P, -1, -1);
    }

    /* If P11 owns PB02/PB03 via PB_SEL, MSYS JL_PORTB is isolated from the pads */
    uint32_t pb_sel = s40_imu_sim_get_p11_pb_sel();
    if ((pb_sel & S40_P11_PB_I2C_MASK) != 0u) {
        g_sim_ports[1].IN |= (S40_PB_SDA_BIT | S40_PB_SCL_BIT);
        return;
    }

    bool scl_low = ((g_sim_ports[1].DIR & S40_PB_SCL_BIT) == 0u) &&
                   ((g_sim_ports[1].OUT & S40_PB_SCL_BIT) == 0u);
    bool sda_low = ((g_sim_ports[1].DIR & S40_PB_SDA_BIT) == 0u) &&
                   ((g_sim_ports[1].OUT & S40_PB_SDA_BIT) == 0u);
    bool wire_sda = s40_sim_i2c_eval_wires(scl_low, sda_low);

    if (!scl_low) {
        g_sim_ports[1].IN |= S40_PB_SCL_BIT;
    } else {
        g_sim_ports[1].IN &= ~S40_PB_SCL_BIT;
    }
    if (wire_sda) {
        g_sim_ports[1].IN |= S40_PB_SDA_BIT;
    } else {
        g_sim_ports[1].IN &= ~S40_PB_SDA_BIT;
    }
    sim_update_int_gpio_pins();
}

static void s40_delay_us(uint32_t us)
{
    g_sim_icm.total_us_elapsed += us;
    sim_update_int_gpio_pins();
}

static inline void s40_i2c_half_bit_delay(void)
{
    g_sim_icm.total_us_elapsed += 2u;
}

void s40_imu_sim_reset_all(uint8_t chip_whoami, int wired_int1_gpio, int wired_int2_gpio)
{
    g_sim_initialized_once = true;
    memset(g_sim_ports, 0, sizeof(g_sim_ports));
    for (uint8_t p = 0u; p < 4u; p++) {
        g_sim_ports[p].DIR = 0xFFFFu; /* Default Hi-Z input at reset */
        g_sim_ports[p].IN  = 0x0000u;
    }
    memset(&g_sim_icm, 0, sizeof(g_sim_icm));
    g_sim_icm.configured_whoami = chip_whoami;
    g_sim_icm.wired_int1_gpio   = wired_int1_gpio;
    g_sim_icm.wired_int2_gpio   = wired_int2_gpio;
    g_sim_icm.prev_wire_scl     = true;
    g_sim_icm.prev_wire_sda     = true;
    sim_icm_reset_registers();
    sim_update_int_gpio_pins();
}

void s40_imu_sim_push_raw_sample(int16_t ax, int16_t ay, int16_t az,
                                 int16_t gx, int16_t gy, int16_t gz, bool include_gyro)
{
    if (!g_sim_icm.vdd_powered || g_sim_icm.fifo_pkt_count >= SIM_FIFO_MAX_PACKETS) {
        return;
    }
    /* Build authentic ICM-42607-P 16-byte FIFO packet (little-endian sensor words) */
    uint16_t slot = (uint16_t)((g_sim_icm.fifo_head_pkt + g_sim_icm.fifo_pkt_count) % SIM_FIFO_MAX_PACKETS);
    uint8_t *pkt = &g_sim_icm.fifo_buf[(uint32_t)slot * SIM_FIFO_PACKET_SIZE];
    memset(pkt, 0, SIM_FIFO_PACKET_SIZE);

    uint8_t hdr = 0x40u | 0x08u; /* FIFO_HEADER_ACC | FIFO_HEADER_TMST */
    if (include_gyro) {
        hdr |= 0x20u; /* FIFO_HEADER_GYRO */
    }
    pkt[0]  = hdr;
    pkt[1]  = (uint8_t)((uint16_t)ax & 0xFFu);
    pkt[2]  = (uint8_t)(((uint16_t)ax >> 8) & 0xFFu);
    pkt[3]  = (uint8_t)((uint16_t)ay & 0xFFu);
    pkt[4]  = (uint8_t)(((uint16_t)ay >> 8) & 0xFFu);
    pkt[5]  = (uint8_t)((uint16_t)az & 0xFFu);
    pkt[6]  = (uint8_t)(((uint16_t)az >> 8) & 0xFFu);
    pkt[7]  = (uint8_t)((uint16_t)gx & 0xFFu);
    pkt[8]  = (uint8_t)(((uint16_t)gx >> 8) & 0xFFu);
    pkt[9]  = (uint8_t)((uint16_t)gy & 0xFFu);
    pkt[10] = (uint8_t)(((uint16_t)gy >> 8) & 0xFFu);
    pkt[11] = (uint8_t)((uint16_t)gz & 0xFFu);
    pkt[12] = (uint8_t)(((uint16_t)gz >> 8) & 0xFFu);
    pkt[13] = 25u; /* Coarse temp */
    g_sim_icm.fifo_pkt_count++;
}

void s40_imu_sim_push_head_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                  float gyro_pitch_dps, float gyro_roll_dps,
                                  float gyro_yaw_dps, bool include_gyro)
{
    /* Inverse of S40 tranval_t: ax = -acc_up, ay = -acc_fwd, az = -acc_right;
     * gx = -gyro_yaw, gy = -gyro_roll, gz = -gyro_pitch */
    int16_t ax = (int16_t)lrintf(-acc_up_g * 2048.0f);
    int16_t ay = (int16_t)lrintf(-acc_fwd_g * 2048.0f);
    int16_t az = (int16_t)lrintf(-acc_right_g * 2048.0f);
    int16_t gx = (int16_t)lrintf(-gyro_yaw_dps * (32768.0f / 2000.0f));
    int16_t gy = (int16_t)lrintf(-gyro_roll_dps * (32768.0f / 2000.0f));
    int16_t gz = (int16_t)lrintf(-gyro_pitch_dps * (32768.0f / 2000.0f));
    s40_imu_sim_push_raw_sample(ax, ay, az, gx, gy, gz, include_gyro);
}

void s40_imu_sim_trigger_physical_motion(float delta_x_mg, float delta_y_mg, float delta_z_mg)
{
    if (!g_sim_icm.vdd_powered) {
        return;
    }
    uint8_t pwr = g_sim_icm.bank0[S40_ICM_REG_PWR_MGMT0];
    uint8_t wom_cfg = g_sim_icm.bank0[S40_ICM_REG_WOM_CONFIG];
    if ((pwr & 0x03u) == 0u || (wom_cfg & 0x01u) == 0u) {
        return; /* Accel or WOM disabled */
    }
    float thr_x = (float)g_sim_icm.mreg1[S40_ICM_MREG1_ACCEL_WOM_X_THR] * (1000.0f / 256.0f);
    float thr_y = (float)g_sim_icm.mreg1[S40_ICM_MREG1_ACCEL_WOM_Y_THR] * (1000.0f / 256.0f);
    float thr_z = (float)g_sim_icm.mreg1[S40_ICM_MREG1_ACCEL_WOM_Z_THR] * (1000.0f / 256.0f);

    uint8_t hit_mask = 0u;
    if (thr_x > 0.0f && fabsf(delta_x_mg) >= thr_x) {
        hit_mask |= 0x04u; /* WOM_X_INT */
    }
    if (thr_y > 0.0f && fabsf(delta_y_mg) >= thr_y) {
        hit_mask |= 0x02u; /* WOM_Y_INT */
    }
    if (thr_z > 0.0f && fabsf(delta_z_mg) >= thr_z) {
        hit_mask |= 0x01u; /* WOM_Z_INT */
    }

    bool and_mode = (wom_cfg & 0x04u) != 0u;
    if ((!and_mode && hit_mask != 0u) || (and_mode && hit_mask == 0x07u)) {
        g_sim_icm.bank0[S40_ICM_REG_INT_STATUS2] |= hit_mask;
        sim_update_int_gpio_pins();
    }
}

uint8_t s40_imu_sim_peek_bank0_reg(uint8_t reg)
{
    return g_sim_icm.bank0[reg];
}

uint8_t s40_imu_sim_peek_mreg1_reg(uint8_t mreg_addr)
{
    return g_sim_icm.mreg1[mreg_addr];
}

bool s40_imu_sim_is_pc01_high(void)
{
    return ((g_sim_ports[2].DIR & S40_PC_PWR_BIT) == 0u) &&
           ((g_sim_ports[2].OUT & S40_PC_PWR_BIT) != 0u);
}

#endif /* S40_HOST_TEST */

/* ==========================================================================
 * 2. Driver State & Open-Drain Master Software I2C0 (PB03 SCL / PB02 SDA)
 * ========================================================================== */

typedef struct {
    bool              online;
    uint8_t           whoami;
    int               detected_int_pin;  /* -1 if NC, else port*16 + bit */
    int               detected_int_line; /* 0=none, 1=INT1, 2=INT2 */
    s40_imu_hw_mode_t hw_mode;
    float             gyro_bias_dps[3];  /* Sensor body frame X, Y, Z */
    float             acc_bias_g[3];     /* Sensor body frame X, Y, Z */
} s40_icm_driver_state_t;

static s40_icm_driver_state_t g_icm = {
    .online            = false,
    .whoami            = 0u,
    .detected_int_pin  = -1,
    .detected_int_line = 0,
    .hw_mode           = S40_IMU_MODE_OFF
};

static inline void i2c_scl_high(s40_jl_port_regs_t *pb)
{
    pb->DIR |= S40_PB_SCL_BIT;
    s40_portb_bus_sync();
}

static inline void i2c_scl_low(s40_jl_port_regs_t *pb)
{
    pb->OUT &= ~S40_PB_SCL_BIT;
    pb->DIR &= ~S40_PB_SCL_BIT;
    s40_portb_bus_sync();
}

static inline void i2c_sda_high(s40_jl_port_regs_t *pb)
{
    pb->DIR |= S40_PB_SDA_BIT;
    s40_portb_bus_sync();
}

static inline void i2c_sda_low(s40_jl_port_regs_t *pb)
{
    pb->OUT &= ~S40_PB_SDA_BIT;
    pb->DIR &= ~S40_PB_SDA_BIT;
    s40_portb_bus_sync();
}

static inline bool i2c_sda_read(s40_jl_port_regs_t *pb)
{
    s40_portb_bus_sync();
    return (pb->IN & S40_PB_SDA_BIT) != 0u;
}

static void s40_sw_i2c0_bus_init(void)
{
    s40_jl_port_regs_t *pb = s40_port_bank(1u);
    uint32_t pins = S40_PB_SCL_BIT | S40_PB_SDA_BIT;
    /* Internal 10 kOhm pull-up (PU0=1, PU1=0), 2.4 mA drive (HD=0), digital input ON */
    pb->PD0 &= ~pins;
    pb->PD1 &= ~pins;
    pb->PU1 &= ~pins;
    pb->PU0 |= pins;
    pb->HD0 &= ~pins;
    pb->HD1 &= ~pins;
    pb->DIE |= pins;
    pb->OUT &= ~pins;
    pb->DIR |= pins; /* Open-drain released HIGH */
    s40_portb_bus_sync();
}

static void s40_sw_i2c0_start(s40_jl_port_regs_t *pb)
{
    i2c_sda_high(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_high(pb);
    s40_i2c_half_bit_delay();
    i2c_sda_low(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_low(pb);
    s40_i2c_half_bit_delay();
}

static void s40_sw_i2c0_stop(s40_jl_port_regs_t *pb)
{
    i2c_sda_low(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_high(pb);
    s40_i2c_half_bit_delay();
    i2c_sda_high(pb);
    s40_i2c_half_bit_delay();
}

static bool s40_sw_i2c0_tx_byte(s40_jl_port_regs_t *pb, uint8_t byte)
{
    for (uint8_t i = 0u; i < 8u; i++) {
        if ((byte & 0x80u) != 0u) {
            i2c_sda_high(pb);
        } else {
            i2c_sda_low(pb);
        }
        byte = (uint8_t)(byte << 1);
        s40_i2c_half_bit_delay();
        i2c_scl_high(pb);
        s40_i2c_half_bit_delay();
        i2c_scl_low(pb);
    }
    /* 9th clock: release SDA and sample ACK (0 = ACK) */
    i2c_sda_high(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_high(pb);
    bool acked = !i2c_sda_read(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_low(pb);
    return acked;
}

static uint8_t s40_sw_i2c0_rx_byte(s40_jl_port_regs_t *pb, bool send_ack)
{
    uint8_t val = 0u;
    i2c_sda_high(pb);
    for (uint8_t i = 0u; i < 8u; i++) {
        s40_i2c_half_bit_delay();
        i2c_scl_high(pb);
        val = (uint8_t)((val << 1) | (i2c_sda_read(pb) ? 1u : 0u));
        s40_i2c_half_bit_delay();
        i2c_scl_low(pb);
    }
    if (send_ack) {
        i2c_sda_low(pb);
    } else {
        i2c_sda_high(pb);
    }
    s40_i2c_half_bit_delay();
    i2c_scl_high(pb);
    s40_i2c_half_bit_delay();
    i2c_scl_low(pb);
    i2c_sda_high(pb);
    return val;
}

int s40_icm_read_reg(uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u) {
        return -1;
    }
    s40_jl_port_regs_t *pb = s40_port_bank(1u);
    s40_sw_i2c0_start(pb);
    if (!s40_sw_i2c0_tx_byte(pb, S40_IMU_I2C_ADDR_WRITE)) {
        s40_sw_i2c0_stop(pb);
        return -1;
    }
    if (!s40_sw_i2c0_tx_byte(pb, reg)) {
        s40_sw_i2c0_stop(pb);
        return -1;
    }
    s40_sw_i2c0_start(pb);
    if (!s40_sw_i2c0_tx_byte(pb, S40_IMU_I2C_ADDR_READ)) {
        s40_sw_i2c0_stop(pb);
        return -1;
    }
    for (uint16_t i = 0u; i < len; i++) {
        buf[i] = s40_sw_i2c0_rx_byte(pb, (i + 1u) < len);
    }
    s40_sw_i2c0_stop(pb);
    return 0;
}

int s40_icm_write_reg(uint8_t reg, const uint8_t *buf, uint16_t len)
{
    if (buf == NULL || len == 0u) {
        return -1;
    }
    s40_jl_port_regs_t *pb = s40_port_bank(1u);
    s40_sw_i2c0_start(pb);
    if (!s40_sw_i2c0_tx_byte(pb, S40_IMU_I2C_ADDR_WRITE)) {
        s40_sw_i2c0_stop(pb);
        return -1;
    }
    if (!s40_sw_i2c0_tx_byte(pb, reg)) {
        s40_sw_i2c0_stop(pb);
        return -1;
    }
    for (uint16_t i = 0u; i < len; i++) {
        if (!s40_sw_i2c0_tx_byte(pb, buf[i])) {
            s40_sw_i2c0_stop(pb);
            return -1;
        }
    }
    s40_sw_i2c0_stop(pb);
    return 0;
}

static inline int s40_icm_write_u8(uint8_t reg, uint8_t val)
{
    return s40_icm_write_reg(reg, &val, 1u);
}

static inline int s40_icm_read_u8(uint8_t reg, uint8_t *val)
{
    return s40_icm_read_reg(reg, val, 1u);
}

/* ==========================================================================
 * 3. MREG1 Indirect Register Access (Datasheet MCLK_RDY + 10 us Settle)
 * ========================================================================== */

static int s40_icm_mclk_acquire(uint8_t *out_prev_pwr)
{
    uint8_t pwr = 0u;
    if (s40_icm_read_u8(S40_ICM_REG_PWR_MGMT0, &pwr) != 0) {
        return -1;
    }
    *out_prev_pwr = pwr;
    if ((pwr & 0x10u) == 0u) {
        uint8_t wake_pwr = (uint8_t)(pwr | 0x10u); /* Set IDLE=1 to start internal RC */
        if (s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, wake_pwr) != 0) {
            return -1;
        }
    }
    for (uint32_t tries = 0u; tries < 50u; tries++) {
        uint8_t rdy = 0u;
        if (s40_icm_read_u8(S40_ICM_REG_MCLK_RDY, &rdy) == 0 && (rdy & 0x08u) != 0u) {
            return 0;
        }
        s40_delay_us(10u);
    }
    return -1;
}

static int s40_icm_mclk_release(uint8_t prev_pwr)
{
    if ((prev_pwr & 0x10u) == 0u) {
        uint8_t cur = 0u;
        if (s40_icm_read_u8(S40_ICM_REG_PWR_MGMT0, &cur) != 0) {
            return -1;
        }
        cur &= (uint8_t)~0x10u;
        return s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, cur);
    }
    return 0;
}

int s40_icm_write_mreg1(uint8_t mreg_addr, uint8_t val)
{
    uint8_t prev_pwr = 0u;
    if (s40_icm_mclk_acquire(&prev_pwr) != 0) {
        return -1;
    }
    int rc = 0;
    rc |= s40_icm_write_u8(S40_ICM_REG_BLK_SEL_W, S40_ICM_MREG1_BLK_SEL);
    rc |= s40_icm_write_u8(S40_ICM_REG_MADDR_W, mreg_addr);
    rc |= s40_icm_write_u8(S40_ICM_REG_M_W, val);
    s40_delay_us(10u); /* Mandatory 10 us MREG write completion delay */
    rc |= s40_icm_mclk_release(prev_pwr);
    return (rc == 0) ? 0 : -1;
}

int s40_icm_read_mreg1(uint8_t mreg_addr, uint8_t *out_val)
{
    if (out_val == NULL) {
        return -1;
    }
    uint8_t prev_pwr = 0u;
    if (s40_icm_mclk_acquire(&prev_pwr) != 0) {
        return -1;
    }
    int rc = 0;
    rc |= s40_icm_write_u8(S40_ICM_REG_BLK_SEL_R, S40_ICM_MREG1_BLK_SEL);
    rc |= s40_icm_write_u8(S40_ICM_REG_MADDR_R, mreg_addr);
    s40_delay_us(10u);
    rc |= s40_icm_read_u8(S40_ICM_REG_M_R, out_val);
    s40_delay_us(10u);
    rc |= s40_icm_mclk_release(prev_pwr);
    return (rc == 0) ? 0 : -1;
}

/* ==========================================================================
 * 4. <2 ms Non-Destructive Boot INT1 / INT2 Push-Pull GPIO Auto-Probe
 * ========================================================================== */

static int s40_icm_autoprobe_int_gpio(int *out_int_line)
{
    uint32_t saved_dir[4];
    uint32_t saved_die[4];
    uint32_t saved_pu0[4];
    uint32_t saved_pd0[4];

    /* 1. Temporarily set unallocated PORTA/B/C/D pins to digital input + 10k pull-up */
    for (uint8_t p = 0u; p < 4u; p++) {
        s40_jl_port_regs_t *port = s40_port_bank(p);
        uint32_t m = k_unallocated_port_masks[p];
        saved_dir[p] = port->DIR;
        saved_die[p] = port->DIE;
        saved_pu0[p] = port->PU0;
        saved_pd0[p] = port->PD0;
        port->DIR |= m;
        port->DIE |= m;
        port->PU0 |= m;
        port->PD0 &= ~m;
    }

    /* Mask all IMU interrupt sources so INT1/INT2 outputs sit deterministically at idle */
    uint8_t zero = 0u;
    (void)s40_icm_write_u8(S40_ICM_REG_INT_SOURCE0, zero);
    (void)s40_icm_write_u8(S40_ICM_REG_INT_SOURCE1, zero);
    (void)s40_icm_write_u8(S40_ICM_REG_INT_SOURCE3, zero);
    (void)s40_icm_write_u8(S40_ICM_REG_INT_SOURCE4, zero);

    int found_gpio = -1;
    int found_line = 0;

    /* Probe INT1 (line=1) then INT2 (line=2) with 6-step 0b101010 (0x2A) toggle */
    for (int line = 1; line <= 2 && found_gpio < 0; line++) {
        uint8_t sig[4][16];
        memset(sig, 0, sizeof(sig));

        /* Even steps: Push-Pull Active-Low -> idle HIGH (1)
         * Odd steps:  Push-Pull Active-High -> idle LOW (0)
         * 6-step shift register produces exact 0b101010 (0x2A) iff physically wired! */
        uint8_t cfg_idle_hi = (line == 1) ? 0x02u : 0x10u;
        uint8_t cfg_idle_lo = (line == 1) ? 0x03u : 0x18u;

        for (uint8_t step = 0u; step < 6u; step++) {
            uint8_t cfg = ((step & 1u) == 0u) ? cfg_idle_hi : cfg_idle_lo;
            if (s40_icm_write_u8(S40_ICM_REG_INT_CONFIG, cfg) != 0) {
                break;
            }
            s40_delay_us(40u); /* 6 * 40 us = 240 us settle + I2C < 1.2 ms total */

            for (uint8_t p = 0u; p < 4u; p++) {
                uint32_t in_reg = s40_port_bank(p)->IN;
                uint16_t m = k_unallocated_port_masks[p];
                for (uint8_t b = 0u; b < 16u; b++) {
                    if ((m & (1u << b)) != 0u) {
                        uint8_t level = ((in_reg >> b) & 1u) ? 1u : 0u;
                        sig[p][b] = (uint8_t)((sig[p][b] << 1) | level);
                    }
                }
            }
        }

        for (uint8_t p = 0u; p < 4u && found_gpio < 0; p++) {
            uint16_t m = k_unallocated_port_masks[p];
            for (uint8_t b = 0u; b < 16u; b++) {
                if ((m & (1u << b)) != 0u && sig[p][b] == 0x2Au) {
                    found_gpio = (int)(p * 16u + b);
                    found_line = line;
                    break;
                }
            }
        }
    }

    /* Restore INT_CONFIG to safe open-drain idle and restore unallocated GPIOs */
    (void)s40_icm_write_u8(S40_ICM_REG_INT_CONFIG, 0x00u);

    for (uint8_t p = 0u; p < 4u; p++) {
        s40_jl_port_regs_t *port = s40_port_bank(p);
        port->DIR = saved_dir[p];
        port->DIE = saved_die[p];
        port->PU0 = saved_pu0[p];
        port->PD0 = saved_pd0[p];
    }

    if (found_gpio >= 0) {
        /* Keep discovered INT pin configured as digital input */
        uint8_t p = (uint8_t)(found_gpio / 16);
        uint32_t bit = 1u << (uint32_t)(found_gpio % 16);
        s40_jl_port_regs_t *port = s40_port_bank(p);
        port->DIR |= bit;
        port->DIE |= bit;
        port->PU0 &= ~bit;
        port->PD0 |= bit;
    }

    if (out_int_line != NULL) {
        *out_int_line = found_line;
    }
    return found_gpio;
}

/* ==========================================================================
 * 5. Power Sequence, Mode Configuration, FIFO Streaming & Axis Transform
 * ========================================================================== */

int s40_icm_hw_power_on_and_probe(bool preserve_latched_wom)
{
    s40_jl_port_regs_t *pc = s40_port_bank(2u);

    /* Ensure P11 releases PB02/PB03 before MSYS initializes software I2C0 */
    (void)s40_p11_wom_reclaim_bus_to_msys();

    pc->PU0 &= ~S40_PC_PWR_BIT;
    pc->PD0 &= ~S40_PC_PWR_BIT;
    pc->HD0 &= ~S40_PC_PWR_BIT;
    pc->HD1 &= ~S40_PC_PWR_BIT;

    if (!preserve_latched_wom) {
        /* Exact v1.0.3.0 board_init (0x04018B1C..0x04018B56): PC01 LOW -> HIGH -> 10 ms */
        pc->OUT &= ~S40_PC_PWR_BIT;
        pc->DIR &= ~S40_PC_PWR_BIT;
        s40_portb_bus_sync();
        s40_delay_us(1000u);
    }

    pc->OUT |= S40_PC_PWR_BIT;
    pc->DIR &= ~S40_PC_PWR_BIT;
    s40_portb_bus_sync();

    if (!preserve_latched_wom) {
        s40_delay_us(10000u); /* 10 ms POR stabilization */
    }

    s40_sw_i2c0_bus_init();

    uint8_t whoami = 0u;
    if (s40_icm_read_u8(S40_ICM_REG_WHO_AM_I, &whoami) != 0) {
        g_icm.online = false;
        return -1;
    }
    if (whoami != S40_IMU_WHOAMI_ICM42607P && whoami != S40_IMU_WHOAMI_ICM42670P) {
        g_icm.online = false;
        return -1;
    }

    g_icm.online = true;
    g_icm.whoami = whoami;

    /* Load factory bias trim from VM 0x1C / 0x1D when running on JL7083F6 */
    memset(g_icm.gyro_bias_dps, 0, sizeof(g_icm.gyro_bias_dps));
    memset(g_icm.acc_bias_g, 0, sizeof(g_icm.acc_bias_g));
#if !defined(S40_HOST_TEST)
    if (syscfg_read != NULL) {
        float g_trim[3] = {0.0f, 0.0f, 0.0f};
        float a_trim[3] = {0.0f, 0.0f, 0.0f};
        if (syscfg_read(S40_VM_CFG_IMU_GYRO_OFFSET_ID, g_trim, sizeof(g_trim)) == (int)sizeof(g_trim)) {
            memcpy(g_icm.gyro_bias_dps, g_trim, sizeof(g_trim));
        }
        if (syscfg_read(S40_VM_CFG_IMU_ACC_OFFSET_ID, a_trim, sizeof(a_trim)) == (int)sizeof(a_trim)) {
            memcpy(g_icm.acc_bias_g, a_trim, sizeof(a_trim));
        }
    }
#endif

    /* Run <2 ms non-destructive INT1/INT2 GPIO discovery */
    g_icm.detected_int_pin = s40_icm_autoprobe_int_gpio(&g_icm.detected_int_line);
    g_icm.hw_mode = S40_IMU_MODE_SLEEP_REG;
    return 0;
}

int s40_icm_hw_power_off_rail(void)
{
    if (g_icm.online) {
        (void)s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x00u);
    }

    /* Tri-state I2C pins without pull-ups so zero back-power flows into VDDIO of IMU */
    s40_jl_port_regs_t *pb = s40_port_bank(1u);
    uint32_t i2c_pins = S40_PB_SCL_BIT | S40_PB_SDA_BIT;
    pb->PU0 &= ~i2c_pins;
    pb->PD0 &= ~i2c_pins;
    pb->DIE &= ~i2c_pins;
    pb->DIR |= i2c_pins;

    /* Hard-gate PC01 LOW -> 0.0 uA IMU rail draw */
    s40_jl_port_regs_t *pc = s40_port_bank(2u);
    pc->OUT &= ~S40_PC_PWR_BIT;
    pc->DIR &= ~S40_PC_PWR_BIT;
    s40_portb_bus_sync();

    g_icm.online  = false;
    g_icm.hw_mode = S40_IMU_MODE_OFF;
    return 0;
}

int s40_icm_enter_register_sleep(void)
{
    if (!g_icm.online) {
        return -1;
    }
    int rc = 0;
    rc |= s40_icm_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u);
    rc |= s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x00u);
    g_icm.hw_mode = S40_IMU_MODE_SLEEP_REG;
    return (rc == 0) ? 0 : -1;
}

int s40_icm_configure_fifo_stream(bool high_rate_400hz)
{
    if (!g_icm.online) {
        return -1;
    }
    uint8_t odr_code = high_rate_400hz ? 0x07u : 0x09u; /* 0x07=400Hz, 0x09=100Hz */
    int rc = 0;

    /* Disable WOM while streaming 6-axis FIFO */
    rc |= s40_icm_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u);

    /* INTF_CONFIG0: record-count mode (0x40), little-endian count & sensor words */
    rc |= s40_icm_write_u8(S40_ICM_REG_INTF_CONFIG0, 0x40u);

    /* FS = +-2000 dps (0<<5) | ODR, FS = +-16g (0<<5) | ODR */
    rc |= s40_icm_write_u8(S40_ICM_REG_GYRO_CONFIG0, odr_code);
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG0, odr_code);
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u); /* BW 180 Hz */

    /* Configure MREG1 FIFO packet format: Accel + Gyro + Timestamp (16B packets) */
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_TMST_CONFIG1, 0x01u);
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_FIFO_CONFIG5, 0x07u);

    /* Stream-to-FIFO mode (bypass=0) + flush stale samples */
    rc |= s40_icm_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x00u);
    rc |= s40_icm_write_u8(S40_ICM_REG_SIGNAL_PATH_RESET, 0x04u);

    /* Enable Gyro LN (0x0C) + Accel LN (0x03) = 0x0F */
    rc |= s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x0Fu);
    s40_delay_us(200u);

    g_icm.hw_mode = high_rate_400hz ? S40_IMU_MODE_LN_400HZ : S40_IMU_MODE_LN_100HZ;
    return (rc == 0) ? 0 : -1;
}

int s40_icm_configure_lp_accel_12p5hz(void)
{
    if (!g_icm.online) {
        return -1;
    }
    int rc = 0;
    rc |= s40_icm_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u);
    rc |= s40_icm_write_u8(S40_ICM_REG_INTF_CONFIG0, 0x40u);
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG0, 0x0Cu); /* +-16g, 12.5 Hz LP */
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u); /* 2x LP avg (~9.5 uA) */
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_FIFO_CONFIG5, 0x05u); /* Accel + TMST only */
    rc |= s40_icm_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x00u);
    rc |= s40_icm_write_u8(S40_ICM_REG_SIGNAL_PATH_RESET, 0x04u);
    rc |= s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x02u); /* Gyro OFF, Accel LP */
    s40_delay_us(200u);

    g_icm.hw_mode = S40_IMU_MODE_LP_ACCEL;
    return (rc == 0) ? 0 : -1;
}

int s40_icm_configure_wom(uint8_t wom_threshold_mg)
{
    if (!g_icm.online) {
        return -1;
    }
    /* Convert mg -> MREG1 threshold LSB (1 LSB = 1000/256 mg = 3.90625 mg) */
    uint32_t thr_calc = ((uint32_t)wom_threshold_mg * 256u + 500u) / 1000u;
    if (thr_calc < 1u) {
        thr_calc = 1u;
    } else if (thr_calc > 255u) {
        thr_calc = 255u;
    }
    uint8_t thr_lsb = (uint8_t)thr_calc;

    int rc = 0;
    /* Must disable WOM_EN before modifying WOM_MODE / WOM_INT_MODE / WOM_INT_DUR */
    rc |= s40_icm_write_u8(S40_ICM_REG_WOM_CONFIG, 0x00u);

    /* Wake internal RC (IDLE=1) + Accel LP (0x02) -> 0x12, wait 200 us */
    rc |= s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x12u);
    s40_delay_us(200u);

    /* +-16g, 12.5 Hz LP ODR (0x0C), 2x LP averaging */
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG0, 0x0Cu);
    rc |= s40_icm_write_u8(S40_ICM_REG_ACCEL_CONFIG1, 0x01u);
    rc |= s40_icm_write_u8(S40_ICM_REG_FIFO_CONFIG1, 0x01u); /* Bypass FIFO in WOM sleep */

    /* Program X/Y/Z WOM thresholds in MREG1 (0x4B..0x4D) with 10 us delays */
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_X_THR, thr_lsb);
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_Y_THR, thr_lsb);
    rc |= s40_icm_write_mreg1(S40_ICM_MREG1_ACCEL_WOM_Z_THR, thr_lsb);

    /* Clear any stale latched WOM status before arming */
    uint8_t dummy_st2 = 0u;
    (void)s40_icm_read_u8(S40_ICM_REG_INT_STATUS2, &dummy_st2);

    /* Route WOM X/Y/Z (0x07) to discovered INT2 or default INT1 (push-pull active-high latched) */
    if (g_icm.detected_int_line == 2) {
        rc |= s40_icm_write_u8(S40_ICM_REG_INT_CONFIG, 0x38u);
        rc |= s40_icm_write_u8(S40_ICM_REG_INT_SOURCE4, 0x07u);
    } else {
        rc |= s40_icm_write_u8(S40_ICM_REG_INT_CONFIG, 0x07u);
        rc |= s40_icm_write_u8(S40_ICM_REG_INT_SOURCE1, 0x07u);
    }

    /* WOM_CONFIG (0x27):
     *   WOM_INT_DUR  = 2 samples (1 << 3 = 0x08)
     *   WOM_INT_MODE = 0 (OR-ed across X/Y/Z = 0x00)
     *   WOM_MODE     = 1 (Compare current sample to previous = 0x02)
     *   WOM_EN       = 1 (0x01) -> 0x0B */
    rc |= s40_icm_write_u8(S40_ICM_REG_WOM_CONFIG, 0x0Bu);

    /* Clear IDLE bit -> duty-cycled 12.5 Hz LP Accel (~9.5 uA) */
    rc |= s40_icm_write_u8(S40_ICM_REG_PWR_MGMT0, 0x02u);

    g_icm.hw_mode = S40_IMU_MODE_WOM_WATCH;
    return (rc == 0) ? 0 : -1;
}

void s40_icm_transform_raw_to_head(const int16_t acc_raw[3], const int16_t gyro_raw[3],
                                   bool has_gyro, uint32_t timestamp_ms,
                                   s40_head_frame_t *out_frame)
{
    if (out_frame == NULL || acc_raw == NULL) {
        return;
    }
    const float k_acc_lsb_to_g    = 1.0f / 2048.0f;       /* +-16g full scale */
    const float k_gyro_lsb_to_dps = 2000.0f / 32768.0f;   /* +-2000 dps full scale */

    float ax_g = (float)acc_raw[0] * k_acc_lsb_to_g - g_icm.acc_bias_g[0];
    float ay_g = (float)acc_raw[1] * k_acc_lsb_to_g - g_icm.acc_bias_g[1];
    float az_g = (float)acc_raw[2] * k_acc_lsb_to_g - g_icm.acc_bias_g[2];

    /* Stock S40 tranval_t @ 0x04007F6A:
     *   User Up      = -X_s
     *   User Forward = -Y_s
     *   User Right   = -Z_s (outward/inward normal of earcup shell) */
    out_frame->acc_up_g    = -ax_g;
    out_frame->acc_fwd_g   = -ay_g;
    out_frame->acc_right_g = -az_g;

    if (has_gyro && gyro_raw != NULL) {
        float gx_dps = (float)gyro_raw[0] * k_gyro_lsb_to_dps - g_icm.gyro_bias_dps[0];
        float gy_dps = (float)gyro_raw[1] * k_gyro_lsb_to_dps - g_icm.gyro_bias_dps[1];
        float gz_dps = (float)gyro_raw[2] * k_gyro_lsb_to_dps - g_icm.gyro_bias_dps[2];

        out_frame->gyro_pitch_dps = -gz_dps; /* Pitch around Right (-Z_s) */
        out_frame->gyro_roll_dps  = -gy_dps; /* Roll around Forward (-Y_s) */
        out_frame->gyro_yaw_dps   = -gx_dps; /* Yaw around Up (-X_s) */
        out_frame->has_gyro       = true;
    } else {
        out_frame->gyro_pitch_dps = 0.0f;
        out_frame->gyro_roll_dps  = 0.0f;
        out_frame->gyro_yaw_dps   = 0.0f;
        out_frame->has_gyro       = false;
    }
    out_frame->timestamp_ms = timestamp_ms;
}

int s40_icm_drain_fifo_frames(s40_head_frame_t *out_frames, size_t max_frames,
                              uint32_t now_ms, size_t *out_count)
{
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (!g_icm.online || out_frames == NULL || max_frames == 0u) {
        return -1;
    }

    uint8_t prev_pwr = 0u;
    if (s40_icm_mclk_acquire(&prev_pwr) != 0) {
        return -1;
    }

    uint8_t cnt_bytes[2] = {0u, 0u};
    if (s40_icm_read_reg(S40_ICM_REG_FIFO_COUNTH, cnt_bytes, 2u) != 0) {
        (void)s40_icm_mclk_release(prev_pwr);
        return -1;
    }

    uint16_t pkt_count = (uint16_t)((uint16_t)cnt_bytes[0] | ((uint16_t)cnt_bytes[1] << 8));
    if (pkt_count == 0u) {
        (void)s40_icm_mclk_release(prev_pwr);
        return 0;
    }
    if (pkt_count > max_frames) {
        pkt_count = (uint16_t)max_frames;
    }

    /* Sample spacing for back-calculated frame timestamps inside burst */
    uint32_t sample_step_us = 10000u; /* 100 Hz = 10,000 us */
    if (g_icm.hw_mode == S40_IMU_MODE_LN_400HZ) {
        sample_step_us = 2500u;       /* 400 Hz = 2,500 us */
    } else if (g_icm.hw_mode == S40_IMU_MODE_LP_ACCEL) {
        sample_step_us = 80000u;      /* 12.5 Hz = 80,000 us */
    }

    size_t valid_out = 0u;
    for (uint16_t i = 0u; i < pkt_count; i++) {
        uint8_t pkt[16];
        if (s40_icm_read_reg(S40_ICM_REG_FIFO_DATA, pkt, 16u) != 0) {
            (void)s40_icm_write_u8(S40_ICM_REG_SIGNAL_PATH_RESET, 0x04u);
            (void)s40_icm_mclk_release(prev_pwr);
            return -1;
        }
        uint8_t hdr = pkt[0];
        if ((hdr & 0x80u) != 0u || (hdr & 0x40u) == 0u) {
            continue; /* Skip empty/invalid FIFO marker */
        }

        int16_t acc_raw[3];
        acc_raw[0] = (int16_t)((uint16_t)pkt[1] | ((uint16_t)pkt[2] << 8));
        acc_raw[1] = (int16_t)((uint16_t)pkt[3] | ((uint16_t)pkt[4] << 8));
        acc_raw[2] = (int16_t)((uint16_t)pkt[5] | ((uint16_t)pkt[6] << 8));

        bool has_gyro = (hdr & 0x20u) != 0u;
        int16_t gyro_raw[3] = {0, 0, 0};
        if (has_gyro) {
            gyro_raw[0] = (int16_t)((uint16_t)pkt[7]  | ((uint16_t)pkt[8]  << 8));
            gyro_raw[1] = (int16_t)((uint16_t)pkt[9]  | ((uint16_t)pkt[10] << 8));
            gyro_raw[2] = (int16_t)((uint16_t)pkt[11] | ((uint16_t)pkt[12] << 8));
        }

        uint32_t rem_samples = (uint32_t)(pkt_count - 1u - i);
        uint32_t offset_ms   = (rem_samples * sample_step_us) / 1000u;
        uint32_t frame_ts_ms = (now_ms >= offset_ms) ? (now_ms - offset_ms) : 0u;

        s40_icm_transform_raw_to_head(acc_raw, gyro_raw, has_gyro, frame_ts_ms,
                                      &out_frames[valid_out]);
        valid_out++;
    }

    (void)s40_icm_mclk_release(prev_pwr);
    if (out_count != NULL) {
        *out_count = valid_out;
    }
    return 0;
}

bool s40_imu_is_online(void)
{
    return g_icm.online;
}

uint8_t s40_imu_get_whoami(void)
{
    return g_icm.whoami;
}

int s40_imu_get_detected_int_pin(void)
{
    return g_icm.detected_int_pin;
}

int s40_imu_get_detected_int_line(void)
{
    return g_icm.detected_int_line;
}
