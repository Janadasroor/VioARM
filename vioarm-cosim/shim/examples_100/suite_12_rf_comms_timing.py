#!/usr/bin/env python3
"""Suite 12 (Examples 226-250): Comms Protocols, RF Front-End, Timing & Digital Interfaces.

25 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_12_rf_comms_timing"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


def _falling_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] >= thresh) & (ym[1:] < thresh)))


def _pulse_widths(t: np.ndarray, y: np.ndarray, thresh: float = 1.65) -> list[float]:
    widths: list[float] = []
    in_hi = False
    t_rise = 0.0
    for i in range(1, len(t)):
        if not in_hi and y[i - 1] < thresh and y[i] >= thresh:
            in_hi = True
            t_rise = float(t[i])
        elif in_hi and y[i - 1] >= thresh and y[i] < thresh:
            in_hi = False
            widths.append(float(t[i]) - t_rise)
    return widths


# Shared bare-metal STM32F103 hardware register definitions & 72 MHz clock setup
# (Matches suite_04_signal_audio_dac.py / suite_06_comms_protection_safety.py)
_STM32_RF_HDR = r"""
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_AHBENR   REG32(0x40021014UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA & GPIOB */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_CRH    REG32(0x40010804UL)
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_IDR    REG32(0x40010C08UL)
#define GPIOB_ODR    REG32(0x40010C0CUL)
#define GPIOB_BSRR   REG32(0x40010C10UL)

/* EXTI (0x40010400) */
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_FTSR    REG32(0x4001040CUL)
#define EXTI_PR      REG32(0x40010414UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)
#define ADC1_DR_ADDR 0x4001244CUL

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)
#define DAC_DHR12R2  REG32(0x40007414UL)

/* DMA1 Channel 1 (0x40020000) */
#define DMA1_ISR     REG32(0x40020000UL)
#define DMA1_IFCR    REG32(0x40020004UL)
#define DMA1_CCR1    REG32(0x40020008UL)
#define DMA1_CNDTR1  REG32(0x4002000CUL)
#define DMA1_CPAR1   REG32(0x40020010UL)
#define DMA1_CMAR1   REG32(0x40020014UL)

/* NVIC */
#define NVIC_ISER0   REG32(0xE000E100UL)

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void);
void Default_Handler(void);

static inline void SystemClock_Config_72MHz(void) {
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {}
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6, PPRE1=/2 */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {}
}

static inline void copy_data_bss(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}

static inline void tim2_init_irq(uint32_t psc, uint32_t arr) {
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC  = psc;
    TIM2_ARR  = arr;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 |= (1UL << 28);
    TIM2_CR1  = 1U;
}

static inline uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}
"""


def _vec_table(exti0: bool = False, tim2: bool = True) -> str:
    e0 = "EXTI0_IRQHandler" if exti0 else "Default_Handler"
    t2 = "TIM2_IRQHandler" if tim2 else "Default_Handler"
    decls = ""
    if exti0:
        decls += "void EXTI0_IRQHandler(void);\n"
    if tim2:
        decls += "void TIM2_IRQHandler(void);\n"
    return decls + f"""
__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {{
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t){e0}, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t){t2}, /* IRQ 28 */
}};

void Default_Handler(void) {{
    for (;;) {{ __asm__ volatile("wfi"); }}
}}
"""


_MOD_2N2222 = ".model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100 CJC=8p CJE=25p TF=0.4n)"
_MOD_SCHOTTKY = ".model D_SCHOTTKY D(IS=1e-6 N=1.05 RS=0.5 CJO=10p)"
_MOD_VSWITCH = ".model VSW SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)"


# ---------------------------------------------------------------------------
# 226: UART 8N1 async serial TX (72 MHz TIM2 IRQ 28 + WFI + 2N2222 line driver)
# ---------------------------------------------------------------------------
def ex226() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
/* UART frame for 0xA5 (LSB-first): START(0), 1,0,1,0,0,1,0,1, STOP(1) */
static const uint8_t kFrame[10] = {0U, 1U, 0U, 1U, 0U, 0U, 1U, 0U, 1U, 1U};
static volatile uint32_t g_bit_idx = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_bit_idx < 10U) {
        uint32_t bit = kFrame[g_bit_idx++];
        /* Invert for 2N2222 common-emitter open-collector line driver */
        GPIOA_BSRR = bit ? (1UL << 16) : (1UL << 0);
    } else {
        /* Idle high -> base low (Q1 OFF, pull-up holds TX at 3.3V) */
        GPIOA_BSRR = (1UL << 16);
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000003UL;   /* PA0 = 50 MHz push-pull */
    GPIOA_BSRR = (1UL << 16);   /* Idle high on inverted line driver */

    /* TIM2 bit-period timer: 60 us/bit (72 MHz / 72 / 60) */
    tim2_init_irq(71U, 59U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex226: 72MHz TIM2-IRQ UART 8N1 TX (0xA5) + 2N2222 Open-Collector Line Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_tx] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_tx] [v_drv] d2a
Rdrv v_drv 0 100k

* 2N2222 open-collector inverting line driver with 3.3V pull-up & capacitive line load
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_drv v_b 4.7k
Q1 v_tx v_b 0 Q2N2222
Rpu v_dd v_tx 1k
Cline v_tx 0 220p

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tx)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_tx = ys[0]
        r_edges = _rising_edges(t, v_tx, 1.65, 10e-6, 850e-6)
        f_edges = _falling_edges(t, v_tx, 1.65, 10e-6, 850e-6)
        v_end = val_at(t, v_tx, 880e-6)
        ok = (r_edges == 4) and (f_edges == 4) and (v_end > 3.0)
        return ok, f"rise={r_edges}, fall={f_edges}, idle_end={v_end:.2f}V"

    return build_and_run(226, SUITE, "uart_tx_8n1", "UART 8N1 TIM2-IRQ + 2N2222 TX", c_code, netlist, 1, verify)


# ---------------------------------------------------------------------------
# 227: SPI Mode-0 master SCK/MOSI/CS (72 MHz TIM2 IRQ 28 + WFI + 2N2222 SCK drv)
# ---------------------------------------------------------------------------
def ex227() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_phase = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t p = g_phase++;
    const uint8_t byte = 0xB2U; /* 10110010 MSB-first */
    if (p == 0U) {
        /* CS low, SCK idle low (PA0=1 inverted by 2N2222), MOSI=0 */
        GPIOA_ODR = 1U;
    } else if (p <= 16U) {
        uint32_t idx = (p - 1U) >> 1;
        uint32_t mosi = ((uint32_t)byte >> (7U - idx)) & 1U;
        uint32_t sck_hi = (p - 1U) & 1U; /* odd phases -> SCK rising edge */
        /* PA0 inverted for 2N2222 SCK driver */
        GPIOA_ODR = (sck_hi ? 0U : 1U) | (mosi << 1);
    } else {
        /* CS high, SCK idle low (PA0=1 inverted) */
        GPIOA_ODR = (1UL << 2) | 1U;
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL;    /* PA0=SCK_N, PA1=MOSI, PA2=CS */
    GPIOA_ODR = (1UL << 2) | 1U; /* CS idle high, SCK idle low */

    /* TIM2 half-bit clock: 35 us per edge -> ~14.3 kHz SCK */
    tim2_init_irq(71U, 34U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex227: 72MHz TIM2-IRQ SPI Mode-0 Master (0xB2) + 2N2222 SCK Line Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_sck d_mosi d_cs] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_sck d_mosi d_cs] [v_sck_n v_mosi v_cs] d2a
R0 v_sck_n 0 100k
R1 v_mosi 0 100k
R2 v_cs 0 100k

* 2N2222 inverting line driver for SCK + capacitive bus load
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb_sck v_sck_n v_b 4.7k
Q_sck v_sck v_b 0 Q2N2222
Rpu_sck v_dd v_sck 1k
Cbus v_sck 0 100p

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sck) v(v_mosi) v(v_cs)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sck, v_mosi, v_cs = ys
        sck_edges = _rising_edges(t, v_sck, 1.65, 0.0, 900e-6)
        mosi_ptp = ptp_in(t, v_mosi, 0.0, 900e-6)
        cs_min = float(np.min(v_cs))
        cs_end = val_at(t, v_cs, 880e-6)
        ok = (sck_edges == 8) and (mosi_ptp > 3.0) and (cs_min < 0.3) and (cs_end > 3.0)
        return ok, f"SCK_edges={sck_edges}, MOSI_ptp={mosi_ptp:.2f}V, CS_min={cs_min:.2f}V, CS_end={cs_end:.2f}V"

    return build_and_run(227, SUITE, "spi_mode0", "SPI Mode-0 TIM2-IRQ + 2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 228: I2C open-drain START/byte/STOP (72 MHz TIM2 IRQ 28 + WFI + 2N2222 OC)
# ---------------------------------------------------------------------------
def ex228() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
/* Encoded (SCL, SDA) bus levels: bit0=SCL, bit1=SDA */
static const uint8_t kI2cSeq[] = {
    3U, 3U,                         /* Idle high/high */
    1U, 0U,                         /* START: SDA drops while SCL high, then SCL low */
    /* Byte 0x55 (0101_0101 MSB-first): 3 phases per bit (setup, SCL high, SCL low) */
    0U, 1U, 0U,                     /* bit7 = 0 */
    2U, 3U, 2U,                     /* bit6 = 1 */
    0U, 1U, 0U,                     /* bit5 = 0 */
    2U, 3U, 2U,                     /* bit4 = 1 */
    0U, 1U, 0U,                     /* bit3 = 0 */
    2U, 3U, 2U,                     /* bit2 = 1 */
    0U, 1U, 0U,                     /* bit1 = 0 */
    2U, 3U, 2U,                     /* bit0 = 1 */
    0U, 1U, 3U                      /* STOP: SDA rises while SCL high */
};
static volatile uint32_t g_idx = 0U;

static inline void i2c_drive_oc(uint32_t scl_hi, uint32_t sda_hi) {
    /* Invert for 2N2222 open-collector bus drivers (base low -> pull-up high) */
    uint32_t odr = (scl_hi ? 0U : 1U) | (sda_hi ? 0U : 2U);
    GPIOA_ODR = odr;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t n = (uint32_t)(sizeof(kI2cSeq) / sizeof(kI2cSeq[0]));
    if (g_idx < n) {
        uint32_t st = kI2cSeq[g_idx++];
        i2c_drive_oc(st & 1U, (st >> 1) & 1U);
    } else {
        i2c_drive_oc(1U, 1U);
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);      /* GPIOA */
    GPIOA_CRL = 0x00000033UL;       /* PA0=SCL_N, PA1=SDA_N (50 MHz push-pull) */
    i2c_drive_oc(1U, 1U);           /* Idle high/high on open-collector bus */

    /* TIM2 @ 30 us/phase (72 MHz / 72 / 30) -> ~930 us full I2C frame */
    tim2_init_irq(71U, 29U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex228: 72MHz TIM2-IRQ I2C Open-Collector START/Byte/STOP + 2N2222 Bus Drivers
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_scl d_sda] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_scl d_sda] [v_scl_n v_sda_n] d2a
R0 v_scl_n 0 100k
R1 v_sda_n 0 100k

* Dual 2N2222 open-collector I2C pull-up bus with bus capacitance
Vdd v_vdd 0 DC 3.3
{_MOD_2N2222}
Rb_scl v_scl_n v_bscl 4.7k
Q_scl v_scl v_bscl 0 Q2N2222
Rpu_scl v_vdd v_scl 4.7k
C_scl v_scl 0 100p

Rb_sda v_sda_n v_bsda 4.7k
Q_sda v_sda v_bsda 0 Q2N2222
Rpu_sda v_vdd v_sda 4.7k
C_sda v_sda 0 100p

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_scl) v(v_sda)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_scl, v_sda = ys
        scl_edges = _rising_edges(t, v_scl, 1.8, 0.0, 1.2e-3)
        sda_ptp = ptp_in(t, v_sda, 0.0, 1.2e-3)
        scl_end = val_at(t, v_scl, 1.15e-3)
        sda_end = val_at(t, v_sda, 1.15e-3)
        start_seen = bool(np.any((v_scl > 2.8) & (v_sda < 0.9) & (t < 200e-6)))
        ok = (scl_edges >= 8) and (sda_ptp > 2.0) and (scl_end > 3.0) and (sda_end > 3.0) and start_seen
        return ok, f"SCL_edges={scl_edges}, SDA_ptp={sda_ptp:.2f}V, START={start_seen}, end=({scl_end:.1f},{sda_end:.1f})V"

    return build_and_run(228, SUITE, "i2c_open_drain", "I2C TIM2-IRQ + 2N2222 OC", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 229: 1-Wire reset/presence (72 MHz TIM2 IRQ 28 + WFI + 2N2222 OC + Schottky)
# ---------------------------------------------------------------------------
def ex229() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_saw_pres = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick++;
    if (t < 5U) {
        /* Master reset pulse low (PA0=1 drives 2N2222 ON -> v_tx pulled low) */
        GPIOA_BSRR = (1UL << 0);
    } else if (t == 5U) {
        /* Release line high (PA0=0 -> pull-up brings v_tx to 3.3V) */
        GPIOA_BSRR = (1UL << 16);
    } else {
        /* Wait for slave presence pulse (PA1 low during 260u..360u) */
        if ((GPIOA_IDR & (1UL << 1)) == 0U) {
            g_saw_pres = 1U;
            GPIOA_BSRR = (1UL << 2); /* Assert OK_FLAG (PA2=1) */
            TIM2_CR1 = 0U;
        } else if (t > 24U) {
            TIM2_CR1 = 0U;
        }
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000343UL;   /* PA0=DQ_TX_N, PA1=PRES_IN, PA2=OK_FLAG */
    GPIOA_ODR = 0U;             /* Idle: DQ_TX released high, OK_FLAG=0 */

    /* TIM2 @ 20 us tick -> ~100 us reset pulse + presence sampling */
    tim2_init_irq(71U, 19U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex229: 72MHz TIM2-IRQ 1-Wire Reset/Presence Handshake + 2N2222 OC & Schottky Clamp
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Slave pulls presence line low between 260u..360u after master reset release
Vpres v_pres 0 PWL(0 3.3  255u 3.3  260u 0.0  360u 0.0  365u 3.3  800u 3.3)
a_in [v_pres] [d_pres] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA1" "PA0;PA2"] delay=1n)
a_mcu [d_pres] [d_tx d_ok] null mcu
a_out [d_tx d_ok] [v_tx_n v_ok_in] d2a
R0 v_tx_n 0 100k
R1 v_ok_in 0 100k

* 2N2222 open-collector 1-Wire DQ TX driver with 4.7k pull-up & Schottky clamp
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
{_MOD_SCHOTTKY}
Rb_tx v_tx_n v_btx 4.7k
Q_tx v_tx v_btx 0 Q2N2222
Rpu_tx v_dd v_tx 4.7k
C_tx v_tx 0 100p
D_clamp v_tx v_dd D_SCHOTTKY

* Fail-safe dual-2N2222 non-inverting buffer for OK_FLAG
Rb1 v_ok_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_ok v_b2 0 Q2N2222
Rpu2 v_dd v_ok 1k
C_ok v_ok 0 100p

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tx) v(v_pres) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_tx, v_pres, v_ok = ys
        tx_min = float(np.min(v_tx))
        tx_end = val_at(t, v_tx, 750e-6)
        pres_min = float(np.min(v_pres))
        ok_end = val_at(t, v_ok, 750e-6)
        ok = (tx_min < 0.2) and (tx_end > 3.0) and (pres_min < 0.2) and (ok_end > 3.0)
        return ok, f"TX_min={tx_min:.2f}V, TX_end={tx_end:.2f}V, PRES_min={pres_min:.2f}V, OK={ok_end:.2f}V"

    return build_and_run(229, SUITE, "onewire_handshake", "1-Wire TIM2-IRQ+2N2222+Schottky", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 230: Manchester encoder (72 MHz EXTI0 IRQ 6 + TIM2 IRQ 28 + 2N2222 driver)
# ---------------------------------------------------------------------------
def ex230() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=True) + r"""
static volatile uint32_t g_data_bit = 0U;
static volatile uint32_t g_half = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_data_bit = GPIOA_IDR & 1U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* IEEE 802.3 Manchester: 0 -> H then L, 1 -> L then H */
    uint32_t out = g_half ? (g_data_bit ? 1U : 0U) : (g_data_bit ? 0U : 1U);
    g_half ^= 1U;
    /* Invert PA1 for 2N2222 line driver */
    GPIOA_BSRR = out ? (1UL << 17) : (1UL << 1);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000034UL;   /* PA0=DATA_IN, PA1=MANCH_N */
    g_data_bit = GPIOA_IDR & 1U;

    /* EXTI0 on both edges for data transitions */
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 |= (1UL << 6);

    /* TIM2 half-bit symbol clock: 25 us per half-bit (20 kbps Manchester) */
    tim2_init_irq(71U, 24U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex230: 72MHz EXTI0+TIM2 Manchester Encoder + 2N2222 Line Driver & RC Filter
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vdata v_data 0 PWL(0 0  180u 0  185u 3.3  420u 3.3  425u 0  700u 0  705u 3.3  900u 3.3)
a_in [v_data] [d_data] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_data] [d_man] null mcu
a_out [d_man] [v_man_n] d2a
Rm v_man_n 0 100k

* 2N2222 inverting line driver + RC baseband shaping filter
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_man_n v_b 4.7k
Q1 v_man_raw v_b 0 Q2N2222
Rpu v_dd v_man_raw 1k
Rflt v_man_raw v_man 220
Cflt v_man 0 1n

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_data) v(v_man)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_data, v_man = ys
        de = _rising_edges(t, v_data, 1.65, 0.0, 900e-6)
        me = _rising_edges(t, v_man, 1.65, 0.0, 900e-6)
        ok = (de == 2) and (me >= 6) and (ptp_in(t, v_man, 0.0, 900e-6) > 3.0)
        return ok, f"data_rise={de}, manch_rise={me}"

    return build_and_run(230, SUITE, "manchester_enc", "Manchester EXTI0+TIM2 + 2N2222", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 231: NRZ-to-RZ pulse shaper (72 MHz TIM2 IRQ 28 + WFI + dual-2N2222 + RC)
# ---------------------------------------------------------------------------
def ex231() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static const uint8_t kBits[8] = {1U, 1U, 0U, 1U, 1U, 1U, 0U, 1U};
static volatile uint32_t g_phase = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t p = g_phase++;
    if (p < 16U) {
        uint32_t b = kBits[p >> 1];
        uint32_t rz = ((p & 1U) == 0U) ? b : 0U; /* Return to zero on second half */
        GPIOA_ODR = b | (rz << 1);
    } else {
        GPIOA_ODR = 0U;
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000033UL;   /* PA0=NRZ, PA1=RZ (50 MHz push-pull) */
    GPIOA_ODR = 0U;

    /* TIM2 @ 40 us half-bit -> 80 us/bit (8 bits = 640 us) */
    tim2_init_irq(71U, 39U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex231: 72MHz TIM2-IRQ NRZ-to-RZ Pulse Shaper + Dual-2N2222 Driver & RC Eye Channel
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_nrz d_rz] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_nrz d_rz] [v_nrz v_rz_in] d2a
R0 v_nrz 0 100k
R1 v_rz_in 0 100k

* Fail-safe dual-2N2222 non-inverting line driver for RZ signal
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb1 v_rz_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_rz v_b2 0 Q2N2222
Rpu2 v_dd v_rz 1k

* RC band-limited channel
Rch v_rz v_eye 1k
Cch v_eye 0 10n

.tran 2u 950u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_nrz) v(v_rz) v(v_eye)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_nrz, v_rz, v_eye = ys
        nrz_e = _rising_edges(t, v_nrz, 1.65, 0.0, 950e-6)
        rz_e = _rising_edges(t, v_rz, 1.65, 0.0, 950e-6)
        nrz_avg = avg_in(t, v_nrz, 0.0, 800e-6)
        rz_avg = avg_in(t, v_rz, 0.0, 800e-6)
        eye_ptp = ptp_in(t, v_eye, 0.0, 900e-6)
        ok = (rz_e >= 5) and (rz_e > nrz_e) and (rz_avg < nrz_avg) and (eye_ptp > 1.2)
        return ok, f"NRZ_e={nrz_e}/avg={nrz_avg:.2f}V, RZ_e={rz_e}/avg={rz_avg:.2f}V, EYE_ptp={eye_ptp:.2f}V"

    return build_and_run(231, SUITE, "nrz_to_rz_eye", "NRZ-to-RZ TIM2-IRQ + 2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 232: RS-485 DE/RE differential driver (72 MHz TIM2 IRQ + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex232() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_step = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step++;
    if (s == 0U) {
        /* DE=0 listen/Hi-Z */
        GPIOA_ODR = 0U;
    } else if (s <= 6U) {
        /* Enable driver DE=1 and transmit alternating bits */
        uint32_t tx = (s - 1U) & 1U;
        GPIOA_ODR = (1UL << 1) | tx;
    } else {
        /* Return to DE=0 Hi-Z */
        GPIOA_ODR = 0U;
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=TX, PA1=DE */
    GPIOA_ODR = 0U;

    /* TIM2 symbol timer: 90 us/symbol */
    tim2_init_irq(71U, 89U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex232: 72MHz TIM2-IRQ RS-485 Differential Driver + 2N2222 & VSWITCH
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_tx d_de] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_tx d_de] [v_tx v_de] d2a
R0 v_tx 0 100k
R1 v_de 0 100k

* 2N2222 differential driver pair (5V RS-485 swing) + VSWITCH tri-state T/R enable
Vdd v_dd 0 DC 5.0
Vmid v_mid 0 DC 1.65
{_MOD_2N2222}
{_MOD_VSWITCH}
Rb_b v_tx v_bb 470
Q_b v_b_drv v_bb 0 Q2N2222
Rpu_b v_dd v_b_drv 33
Rb_a v_b_drv v_ba 470
Q_a v_a_drv v_ba 0 Q2N2222
Rpu_a v_dd v_a_drv 33

S_a v_a_drv v_a v_de 0 VSW
S_b v_b_drv v_b v_de 0 VSW
R_bias_a v_a v_mid 10k
R_bias_b v_b v_mid 10k
R_term v_a v_b 120

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_de) v(v_a) v(v_b)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_de, v_a, v_b = ys
        v_diff = v_a - v_b
        mask_en = v_de > 2.5
        mask_dis = (v_de < 0.5) & (t > 700e-6)
        d_max = float(np.max(v_diff[mask_en])) if np.any(mask_en) else 0.0
        d_min = float(np.min(v_diff[mask_en])) if np.any(mask_en) else 0.0
        d_off = float(np.max(np.abs(v_diff[mask_dis]))) if np.any(mask_dis) else 99.0
        ok = (d_max > 2.5) and (d_min < -2.5) and (d_off < 0.2)
        return ok, f"Vdiff_en=[{d_min:.2f}, {d_max:.2f}]V, |Vdiff|_off={d_off:.2f}V"

    return build_and_run(232, SUITE, "rs485_de_ctrl", "RS-485 TIM2-IRQ + 2N2222/VSW", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 233: CAN monitor (72 MHz TIM2+DMA1_CH1 + VSW + Schottky + dual-2N2222)
# ---------------------------------------------------------------------------
def ex233() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
#define CAN_BUF_LEN 2U
static volatile uint16_t g_can_buf[CAN_BUF_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular differential voltage buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0=DOM_DETECT */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_can_buf[0];
    DMA1_CNDTR1 = CAN_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 20 us/sample -> 40 us DMA block update */
    tim2_init_irq(71U, 19U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = ((uint32_t)(g_can_buf[0] & 0x0FFFU) + (uint32_t)(g_can_buf[1] & 0x0FFFU)) >> 1;
        /* v_diff is 0V recessive, 2.0V dominant; trip > 1.0V (1241) */
        GPIOA_BSRR = (v > 1241U) ? (1UL << 0) : (1UL << 16);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex233: 72MHz TIM2+DMA1_CH1 CAN Differential Monitor + VSWITCH + Schottky + Dual-2N2222
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_det] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_det] [v_det_in] d2a
Rdet_in v_det_in 0 100k

* Fail-safe dual-2N2222 non-inverting buffer (DOM_DETECT=0.05V during reset/boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
{_MOD_SCHOTTKY}
{_MOD_VSWITCH}
Rb1 v_det_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_det v_b2 0 Q2N2222
Rpu2 v_dd v_det 1k
Cdet v_det 0 100p

* CAN TXD command: 1=recessive (0V diff), 0=dominant (2.0V diff)
Vdom v_dom 0 PWL(0 0  150u 0  155u 3.3  350u 3.3  355u 0  550u 0  555u 3.3  700u 3.3  705u 0  850u 0)
Vch_hi v_ch_hi 0 DC 3.5
Vcl_lo v_cl_lo 0 DC 1.5
Vrec v_rec 0 DC 2.5
S_ch v_ch_hi v_canh v_dom 0 VSW
S_cl v_cl_lo v_canl v_dom 0 VSW
R_ch_rec v_canh v_rec 10k
R_cl_rec v_canl v_rec 10k
R_term v_canh v_canl 120
C_bus v_canh v_canl 100p

B_diff v_diff 0 V=(V(v_canh) - V(v_canl))
D_clamp v_diff v_dd D_SCHOTTKY

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_diff] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_canh) v(v_canl) v(v_diff) v(v_det)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_canh, v_canl, v_diff, v_det = ys
        diff_rec = val_at(t, v_diff, 80e-6)
        det_rec = val_at(t, v_det, 80e-6)
        diff_dom = val_at(t, v_diff, 260e-6)
        det_dom = val_at(t, v_det, 260e-6)
        det_rec2 = val_at(t, v_det, 450e-6)
        ok = (diff_rec < 0.2) and (det_rec < 0.2) and (diff_dom > 1.7) and (det_dom > 3.0) and (det_rec2 < 0.2)
        return ok, f"Rec={diff_rec:.2f}V/det={det_rec:.1f}V, Dom={diff_dom:.2f}V/det={det_dom:.1f}V, Rec2={det_rec2:.1f}V"

    return build_and_run(233, SUITE, "can_diff_mon", "CAN DMA1+VSW+Schottky+2N2222", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 234: IR NEC 38kHz carrier burst (72 MHz TIM2 IRQ + 2N2222 + LC + Schottky)
# ---------------------------------------------------------------------------
def ex234() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick++;
    /* Mark 1: 24 half-cycles (~312us), Space 1: 16 ticks (~208us), Mark 2: 24 half-cycles (~312us) */
    if (t < 24U) {
        GPIOA_BSRR = (t & 1U) ? (1UL << 16) : (1UL << 0);
    } else if (t < 40U) {
        GPIOA_BSRR = (1UL << 0);  /* Base HIGH -> 2N2222 pulls v_ir LOW (space) */
    } else if (t < 64U) {
        GPIOA_BSRR = (t & 1U) ? (1UL << 16) : (1UL << 0);
    } else {
        GPIOA_BSRR = (1UL << 0);  /* Base HIGH -> 2N2222 pulls v_ir LOW (idle) */
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=IR_DRV */
    GPIOA_BSRR = (1UL << 0);  /* Idle v_ir LOW */

    /* TIM2 38.5 kHz carrier half-period: 13 us (72 MHz / 72 / 13) */
    tim2_init_irq(71U, 12U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex234: 72MHz TIM2-IRQ IR NEC 38kHz Carrier + 2N2222 + LC Tank + Schottky Demod
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ir] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_ir] [v_ir_drv] d2a
Rir v_ir_drv 0 100k

* 2N2222 IR LED/carrier driver
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
{_MOD_SCHOTTKY}
Rb v_ir_drv v_b 4.7k
Q_ir v_ir v_b 0 Q2N2222
Rpu v_dd v_ir 470

* 38kHz LC resonant coupling (isolated from collector) + Schottky diode-RC envelope detector
R_iso v_ir v_ac_i 2.2k
Ccp v_ac_i v_ac 100n
Ltank v_ac v_tank 100u
Ctank v_tank 0 175n
Rtank v_tank 0 1k

D1 v_ir v_env D_SCHOTTKY
Cenv v_env 0 10n
Renv v_env 0 3.3k

.tran 2u 1150u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ir) v(v_env)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ir, v_env = ys
        edges = _rising_edges(t, v_ir, 1.65, 0.0, 1150e-6)
        env_peak = float(np.max(v_env))
        env_end = val_at(t, v_env, 1120e-6)
        ok = (edges >= 20) and (env_peak > 1.8) and (env_end < 0.8)
        return ok, f"carrier_edges={edges}, env_peak={env_peak:.2f}V, env_end={env_end:.2f}V"

    return build_and_run(234, SUITE, "ir_nec_carrier", "IR NEC 38kHz TIM2+2N2222+LC", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 235: RF RSSI log detector bargraph (72 MHz TIM2 + DMA1_CH1 ADC + RC filter)
# ---------------------------------------------------------------------------
def ex235() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
#define RSSI_BUF_LEN 2U
static volatile uint16_t g_rssi_buf[RSSI_BUF_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular RSSI buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00003333UL;               /* PA0..PA3 bargraph */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_rssi_buf[0];
    DMA1_CNDTR1 = RSSI_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;           /* DMA | ADON */

    /* TIM2 @ 100 kSa/s (10 us) -> 20 us DMA block update */
    tim2_init_irq(71U, 9U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = ((uint32_t)(g_rssi_buf[0] & 0x0FFFU) + (uint32_t)(g_rssi_buf[1] & 0x0FFFU)) >> 1;
        uint32_t bar = 0U;
        if (v > 868U)  bar |= 0x1U; /* > 0.7V */
        if (v > 1737U) bar |= 0x2U; /* > 1.4V */
        if (v > 2606U) bar |= 0x4U; /* > 2.1V */
        if (v > 3227U) bar |= 0x8U; /* > 2.6V */
        GPIOA_ODR = bar;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex235: 72MHz TIM2+DMA1 RF RSSI Log Detector Bargraph + RC Anti-Alias Filter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

* Stepped RSSI detector voltage -> RC baseband anti-alias filter
Vrssi v_rssi_raw 0 PWL(0 0.4  190u 0.4  200u 1.2  390u 1.2  400u 2.0  590u 2.0  600u 2.8  800u 2.8)
Raa v_rssi_raw v_rssi 1k
Caa v_rssi 0 4.7n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rssi] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rssi) v(v0) v(v1) v(v2) v(v3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v0, v1, v2, v3 = ys

        def bars_at(ts: float) -> int:
            return sum(1 for v in (v0, v1, v2, v3) if val_at(t, v, ts) > 1.65)

        b = [bars_at(100e-6), bars_at(300e-6), bars_at(500e-6), bars_at(700e-6)]
        ok = (b == [0, 1, 2, 4])
        return ok, f"bars={b} (expected [0, 1, 2, 4])"

    return build_and_run(235, SUITE, "rf_rssi_bar", "RF RSSI DMA1+TIM2 Bargraph", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 236: RF PA VSWR foldback (72 MHz TIM2 IRQ + VSWITCH T/R + 2N2222 + Schottky)
# ---------------------------------------------------------------------------
def ex236() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_last_dac = 0xFFFFU;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t fwd = adc1_read_ch(0U);
    uint32_t ref = adc1_read_ch(1U);
    uint32_t fault = (ref * 5U > fwd * 2U) ? 1U : 0U; /* ref/fwd > 0.4 */
    GPIOA_BSRR = fault ? (1UL << 0) : (1UL << 16);
    uint32_t target = fault ? 1241U : 3103U; /* 1.0V foldback vs 2.5V nominal */
    if (target != g_last_dac) {
        DAC_DHR12R1 = target;
        g_last_dac = target;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 29);             /* DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0=VSWR_FAULT / T/R protect */
    GPIOA_ODR = 0U;
    DAC_CR = (1UL << 0);                    /* EN1 */
    ADC1_CR2 = 1UL;                         /* ADON */

    /* TIM2 VSWR protection loop @ 50 kSa/s (20 us) */
    tim2_init_irq(71U, 19U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex236: 72MHz TIM2-IRQ RF PA VSWR Foldback + 2N2222 PA + VSWITCH T/R + Schottky
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_flt] [v_flt] d2a
Rflt v_flt 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_drv jit_dac0
Rdrv v_drv 0 100k

* 2N2222 RF PA bias stage + VSWITCH T/R antenna protection switch
Vdd v_dd 0 DC 5.0
{_MOD_2N2222}
{_MOD_SCHOTTKY}
{_MOD_VSWITCH}
Rb_pa v_drv v_bpa 4.7k
Q_pa v_pa_c v_bpa 0 Q2N2222
Rc_pa v_dd v_pa_c 100
S_tr v_pa_c v_ant v_flt 0 VSW
R_ant v_ant 0 50

* Directional coupler forward/reflected envelope detectors into ADC0/ADC1
Vfwd v_fwd 0 DC 2.0
Vref v_ref 0 PWL(0 0.2  240u 0.2  250u 1.4  540u 1.4  550u 0.2  800u 0.2)
D_fwd v_fwd v_fwd_d D_SCHOTTKY
D_ref v_ref v_ref_d D_SCHOTTKY
Rfwd_pd v_fwd_d 0 100k
Rref_pd v_ref_d 0 100k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_fwd] v_m0 jit_adc0
a_adc1 [v_ref] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ref) v(v_flt) v(v_drv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_flt, v_drv = ys
        f0, d0 = val_at(t, v_flt, 150e-6), val_at(t, v_drv, 150e-6)
        f1, d1 = val_at(t, v_flt, 400e-6), val_at(t, v_drv, 400e-6)
        f2, d2 = val_at(t, v_flt, 700e-6), val_at(t, v_drv, 700e-6)
        ok = (f0 < 0.2) and (d0 > 2.2) and (f1 > 3.0) and (d1 < 1.3) and (f2 < 0.2) and (d2 > 2.2)
        return ok, f"Pre=({f0:.1f},{d0:.2f}V), Mis=({f1:.1f},{d1:.2f}V), Rec=({f2:.1f},{d2:.2f}V)"

    return build_and_run(236, SUITE, "rf_vswr_foldback", "RF PA VSWR TIM2+2N2222+VSW", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 237: PLL PFD monitor (72 MHz TIM2 IRQ 28 + WFI + VSWITCH charge-pump)
# ---------------------------------------------------------------------------
def ex237() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t ref = idr & 1U;
    uint32_t fb  = (idr >> 1) & 1U;
    uint32_t up = (ref && !fb) ? 1U : 0U;
    uint32_t dn = (!ref && fb) ? 1U : 0U;
    GPIOA_BSRR = (up ? (1UL << 2) : (1UL << 18)) | (dn ? (1UL << 3) : (1UL << 19));
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00003344UL;   /* PA0=REF, PA1=FB, PA2=UP, PA3=DN */
    GPIOA_ODR = 0U;

    /* TIM2 @ 10 us sampling across 5 kHz (200 us period) REF/FB */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex237: 72MHz TIM2-IRQ PLL PFD + VSWITCH Charge-Pump & RC Loop Filter
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Reference 5kHz; Feedback lags by 60us (phase error)
Vref v_ref 0 PULSE(0 3.3 0 1u 1u 99u 200u)
Vfb  v_fb  0 PULSE(0 3.3 60u 1u 1u 99u 200u)
a_in [v_ref v_fb] [d_ref d_fb] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2;PA3"] delay=1n)
a_mcu [d_ref d_fb] [d_up d_dn] null mcu
a_out [d_up d_dn] [v_up v_dn] d2a
R0 v_up 0 100k
R1 v_dn 0 100k

* VSWITCH charge-pump pull-up (3.3V) / pull-down (0V) into RC loop filter
{_MOD_VSWITCH}
Vdd v_dd 0 DC 3.3
Vmid v_mid 0 DC 1.65
S_up v_dd v_cp_up v_up 0 VSW
S_dn v_cp_dn 0 v_dn 0 VSW
R_up v_cp_up v_vc 10k
R_dn v_cp_dn v_vc 10k
R_bias v_mid v_vc 47k
Clf v_vc 0 10n
.ic v(v_vc)=1.65

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_up) v(v_dn) v(v_vc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_up, v_dn, v_vc = ys
        up_e = _rising_edges(t, v_up, 1.65, 0.0, 900e-6)
        dn_e = _rising_edges(t, v_dn, 1.65, 0.0, 900e-6)
        vc_avg = avg_in(t, v_vc, 300e-6, 900e-6)
        ok = (up_e >= 3) and (dn_e >= 3) and (1.2 < vc_avg < 2.1)
        return ok, f"UP_e={up_e}, DN_e={dn_e}, Vctrl_avg={vc_avg:.2f}V"

    return build_and_run(237, SUITE, "pll_pfd_cp", "PLL PFD TIM2-IRQ + VSW CP", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 238: FSK 2-tone modulator (72 MHz EXTI0 + TIM2 dyn ARR + 2N2222 + LC tank)
# ---------------------------------------------------------------------------
def ex238() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=True) + r"""
static volatile uint32_t g_fsk_out = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    uint32_t bit = GPIOA_IDR & 1U;
    /* Switch FSK carrier half-period: bit0=45us, bit1=14us (no EGR re-trigger) */
    TIM2_ARR = bit ? 13U : 44U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_fsk_out ^= 1U;
    /* Drive PA1 (inverted by 2N2222 RF output amplifier) */
    GPIOA_BSRR = g_fsk_out ? (1UL << 1) : (1UL << 17);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000034UL; /* PA0=DATA_BIT, PA1=FSK_DRV */

    /* EXTI0 on both edges to shift tone immediately on bit transition */
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 |= (1UL << 6);

    /* Initial tone = bit0 (45 us half-period) */
    tim2_init_irq(71U, (GPIOA_IDR & 1U) ? 13U : 44U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex238: 72MHz EXTI0+TIM2 FSK 2-Tone Modulator + 2N2222 RF Amp & LC Tank
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vbit v_bit 0 PWL(0 0  490u 0  500u 3.3  1.0m 3.3)
a_in [v_bit] [d_bit] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_bit] [d_fsk] null mcu
a_out [d_fsk] [v_fsk_drv] d2a
Rf v_fsk_drv 0 100k

* 2N2222 RF output amplifier + isolated LC resonant bandpass tank
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_fsk_drv v_b 4.7k
Q_rf v_fsk v_b 0 Q2N2222
Rpu v_dd v_fsk 470

R_iso v_fsk v_ac_i 2.2k
Ccp v_ac_i v_ac 100n
Ltank v_ac v_tank 100u
Ctank v_tank 0 100n
Rtank v_tank 0 1k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bit) v(v_fsk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fsk = ys
        e_low = _rising_edges(t, v_fsk, 1.65, 20e-6, 480e-6)
        e_hi = _rising_edges(t, v_fsk, 1.65, 520e-6, 980e-6)
        ok = (e_low >= 2) and (e_hi >= 2 * e_low)
        return ok, f"edges_bit0={e_low}, edges_bit1={e_hi}"

    return build_and_run(238, SUITE, "fsk_2tone_mod", "FSK 2-Tone EXTI0+TIM2+2N2222", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 239: ASK/OOK slicer (72 MHz TIM2+DMA1 + LC tank + Schottky + Sallen-Key LPF)
# ---------------------------------------------------------------------------
def ex239() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
#define ENV_BUF_LEN 2U
static volatile uint16_t g_env_buf[ENV_BUF_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular envelope buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0=DATA_OUT */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_env_buf[0];
    DMA1_CNDTR1 = ENV_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us) -> 20 us DMA block update */
    tim2_init_irq(71U, 9U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t env = ((uint32_t)(g_env_buf[0] & 0x0FFFU) + (uint32_t)(g_env_buf[1] & 0x0FFFU)) >> 1;
        GPIOA_BSRR = (env > 1117U) ? (1UL << 0) : (1UL << 16); /* Slice at 0.9V */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex239: 72MHz TIM2+DMA1 ASK/OOK Slicer + 50kHz LC Tank + Schottky + Sallen-Key LPF
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_out] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

* 50kHz carrier gated by baseband OOK envelope -> 50kHz LC resonant tank
Vcar v_car 0 SIN(0 2.5 50k)
Vmod v_mod 0 PWL(0 0  190u 0  195u 1  480u 1  485u 0  800u 0)
B_ook v_ook 0 V=(V(v_car) * V(v_mod))
Rsrc v_ook v_tank 10
Ltank v_tank 0 100u
Ctank v_tank 0 100n

* Real Schottky diode envelope detector
{_MOD_SCHOTTKY}
D1 v_tank v_raw D_SCHOTTKY
Cenv v_raw 0 10n
Renv v_raw 0 6.8k

* 2nd-order Sallen-Key baseband low-pass filter (~10.7kHz Butterworth)
Rsk1 v_raw v_ska 1k
Rsk2 v_ska v_skb 1k
Csk1 v_ska v_env 22n
Csk2 v_skb 0 10n
E_sk v_env 0 v_skb 0 1.0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mod) v(v_env) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_env, v_out = ys
        o_pre = val_at(t, v_out, 100e-6)
        e_on = val_at(t, v_env, 350e-6)
        o_on = val_at(t, v_out, 350e-6)
        o_post = val_at(t, v_out, 760e-6)
        ok = (o_pre < 0.2) and (e_on > 1.2) and (o_on > 3.0) and (o_post < 0.2)
        return ok, f"Pre={o_pre:.1f}V, On_env={e_on:.2f}V/out={o_on:.1f}V, Post={o_post:.1f}V"

    return build_and_run(239, SUITE, "ask_ook_slicer", "ASK/OOK DMA1+LC+Schottky+SK", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 240: PPM 2-channel encoder (72 MHz TIM2 dyn ARR + WFI + 2N2222 + RC filter)
# ---------------------------------------------------------------------------
def ex240() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t t = g_tick++;
    if (t < 4U) {
        GPIOA_ODR = 1U; /* Idle guard ticks before frame 1 */
        return;
    }
    if (t < 32U) {
        /* 14 ticks/frame x 20us = 280us/frame: SYNC(0), CH0(3), CH1(9) */
        uint32_t s = (t - 4U) % 14U;
        uint32_t ppm = (s == 0U || s == 3U || s == 9U) ? 1U : 0U;
        uint32_t syn = (s == 0U) ? 1U : 0U;
        /* PA0 inverted for 2N2222 pulse driver */
        GPIOA_ODR = (ppm ? 0U : 1U) | (syn << 1);
    } else {
        GPIOA_ODR = 1U; /* Idle PPM low (inverted), SYNC low */
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=PPM_N, PA1=SYNC */
    GPIOA_ODR = 1U;           /* Idle PPM low before PLL lock */
    SystemClock_Config_72MHz();

    /* Fixed 20 us PPM slot clock (72 MHz / 72 / 20) */
    tim2_init_irq(71U, 19U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex240: 72MHz TIM2-IRQ PPM 2-Channel Encoder + 2N2222 Pulse Driver & RC Filter
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ppm d_sync] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ppm d_sync] [v_ppm_n v_sync] d2a
R0 v_ppm_n 0 100k
R1 v_sync 0 100k

* 2N2222 inverting pulse line driver + RC edge-shaping filter
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_ppm_n v_b 4.7k
Q1 v_ppm_raw v_b 0 Q2N2222
Rpu v_dd v_ppm_raw 470
Rsh v_ppm_raw v_ppm 220
Csh v_ppm 0 1n

.tran 2u 950u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ppm) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ppm, v_sync = ys
        ppm_e = _rising_edges(t, v_ppm, 1.65, 0.0, 950e-6)
        sync_e = _rising_edges(t, v_sync, 1.65, 0.0, 950e-6)
        # Verify distinct pulse positions (CH0 gap < CH1 gap)
        idx = np.where((v_ppm[:-1] < 1.65) & (v_ppm[1:] >= 1.65))[0]
        gaps = [float(t[idx[i + 1]] - t[idx[i]]) for i in range(len(idx) - 1)]
        ok = (ppm_e == 6) and (sync_e == 2) and (len(gaps) >= 2) and (gaps[1] > gaps[0] * 1.6)
        g0 = gaps[0] * 1e6 if len(gaps) > 0 else 0.0
        g1 = gaps[1] * 1e6 if len(gaps) > 1 else 0.0
        return ok, f"ppm_e={ppm_e}, sync_e={sync_e}, ch0_gap={g0:.1f}us, ch1_gap={g1:.1f}us"

    return build_and_run(240, SUITE, "ppm_2ch_enc", "PPM 2-Ch TIM2-IRQ + 2N2222", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 241: Window watchdog (72 MHz EXTI0 + TIM2 IRQ 28 + WFI + dual-2N2222)
# ---------------------------------------------------------------------------
def ex241() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=True) + r"""
static volatile uint32_t g_cnt = 0U;
static volatile uint32_t g_ok = 1U;
static volatile uint32_t g_fault = 0U;

static inline void wwdg_update_outputs(void) {
    GPIOA_BSRR = (g_ok ? (1UL << 1) : (1UL << 17)) | (g_fault ? (1UL << 2) : (1UL << 18));
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    if (g_cnt < 6U) {
        /* Too-early kick (< 60 us) -> fault */
        g_fault = 1U;
        g_ok = 0U;
    } else {
        /* In-window kick -> clear/ok */
        g_fault = 0U;
        g_ok = 1U;
    }
    g_cnt = 0U;
    wwdg_update_outputs();
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_cnt++;
    if (g_cnt > 30U) {
        /* Too-late (timeout > 300 us) -> fault */
        g_fault = 1U;
        g_ok = 0U;
        wwdg_update_outputs();
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000334UL;   /* PA0=KICK, PA1=WDG_OK, PA2=WDG_FAULT */
    wwdg_update_outputs();

    EXTI_RTSR = 1UL;            /* Rising edge kick on PA0 */
    EXTI_IMR  = 1UL;
    NVIC_ISER0 |= (1UL << 6);   /* Enable EXTI0 IRQ 6 */

    /* TIM2 @ 10 us window counter tick */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex241: 72MHz EXTI0+TIM2 Window Watchdog Timer + Dual-2N2222 Fault Driver
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Valid kick at 140u, then TOO-EARLY kick at 170u, then valid kick at 360u, then timeout
Vkick v_kick 0 PWL(0 0  135u 0  140u 3.3  150u 3.3  155u 0  165u 0  170u 3.3  180u 3.3  185u 0  355u 0  360u 3.3  370u 3.3  375u 0  900u 0)
a_in [v_kick] [d_kick] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_kick] [d_ok d_flt] null mcu
a_out [d_ok d_flt] [v_ok v_flt_in] d2a
R0 v_ok 0 100k
Cok v_ok 0 100p
R1 v_flt_in 0 100k

* Fail-safe dual-2N2222 non-inverting fault driver (holds WDG_FAULT=0.05V during boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb1 v_flt_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_flt v_b2 0 Q2N2222
Rpu2 v_dd v_flt 1k
Cflt v_flt 0 100p

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_kick) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ok, v_flt = ys
        flt_init = val_at(t, v_flt, 80e-6)
        flt_early = val_at(t, v_flt, 220e-6)
        ok_good = val_at(t, v_ok, 420e-6)
        flt_late = val_at(t, v_flt, 880e-6)
        ok = (flt_init < 0.2) and (flt_early > 3.0) and (ok_good > 3.0) and (flt_late > 3.0)
        return ok, f"init_flt={flt_init:.1f}V, early_flt={flt_early:.1f}V, good_ok={ok_good:.1f}V, late_flt={flt_late:.1f}V"

    return build_and_run(241, SUITE, "wwdg_timer", "WWDG EXTI0+TIM2+2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 242: One-shot monostable (72 MHz EXTI0 + TIM2 + WFI + 2N2222 pulse driver)
# ---------------------------------------------------------------------------
def ex242() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=True) + r"""
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    /* Assert output pulse (PA1 inverted by 2N2222 -> base low = output high) */
    GPIOA_BSRR = (1UL << 17);
    /* Arm TIM2 for exact 150 us monostable pulse width */
    TIM2_CR1 = 0U;
    TIM2_PSC = 71U;
    TIM2_ARR = 149U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_CR1 = 1U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR  = 0U;
    TIM2_CR1 = 0U;
    /* Deassert output pulse (base high -> 2N2222 pulls output low) */
    GPIOA_BSRR = (1UL << 1);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000034UL; /* PA0=TRIG, PA1=ONE_SHOT_N */
    GPIOA_BSRR = (1UL << 1);  /* Idle low at 2N2222 collector */

    TIM2_DIER = 1U;
    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex242: 72MHz EXTI0+TIM2 One-Shot Monostable Stretcher + 2N2222 Driver & RC Load
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Two narrow 15us trigger pulses
Vtrig v_trig 0 PWL(0 0  195u 0  200u 3.3  215u 3.3  220u 0  645u 0  650u 3.3  665u 3.3  670u 0  1000u 0)
a_in [v_trig] [d_trig] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_trig] [d_out] null mcu
a_out [d_out] [v_out_n] d2a
Ro v_out_n 0 100k

* 2N2222 inverting pulse driver + RC load
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_out_n v_b 4.7k
Q1 v_out v_b 0 Q2N2222
Rpu v_dd v_out 1k
Cload v_out 0 470p

.tran 2u 1000u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_trig) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_out = ys
        ws = _pulse_widths(t, v_out, 1.65)
        ok = (len(ws) == 2) and all(80e-6 < w < 260e-6 for w in ws)
        ws_us = [round(w * 1e6, 1) for w in ws]
        return ok, f"pulses={len(ws)}, widths_us={ws_us}"

    return build_and_run(242, SUITE, "oneshot_stretcher", "One-Shot EXTI0+TIM2+2N2222", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 243: Phase-shift detector (72 MHz TIM2 IRQ 28 + WFI + 2N2222 + RC LPF)
# ---------------------------------------------------------------------------
def ex243() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t a = idr & 1U;
    uint32_t b = (idr >> 1) & 1U;
    /* Invert for 2N2222 open-collector output buffer */
    GPIOA_BSRR = (a ^ b) ? (1UL << 18) : (1UL << 2);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000344UL;   /* PA0=CLK_A, PA1=CLK_B, PA2=XOR_N (50 MHz push-pull) */
    GPIOA_BSRR = (1UL << 2);    /* Idle low at 2N2222 collector */

    /* TIM2 @ 10 us sampling (100 kHz, 20x oversampling on 5 kHz square waves) */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex243: 72MHz TIM2-IRQ Phase-Shift Detector (XOR + 2N2222 Driver + RC LPF)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Two 5kHz square waves shifted by 90 deg (50us)
Va v_a 0 PULSE(0 3.3 0 1u 1u 99u 200u)
Vb v_b 0 PULSE(0 3.3 50u 1u 1u 99u 200u)
a_in [v_a v_b] [d_a d_b] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_a d_b] [d_xor] null mcu
a_out [d_xor] [v_xor_n] d2a
Rxor_in v_xor_n 0 100k

* 2N2222 open-collector XOR driver feeding RC phase-averaging LPF
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_xor_n v_b_drv 4.7k
Q1 v_xor v_b_drv 0 Q2N2222
Rpu v_dd v_xor 1k

Rfilt v_xor v_ph 10k
Cfilt v_ph 0 15n

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_xor) v(v_ph)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_xor, v_ph = ys
        xe = _rising_edges(t, v_xor, 1.65, 0.0, 1.0e-3)
        ph_avg = avg_in(t, v_ph, 400e-6, 1.0e-3)
        ok = (xe >= 6) and (1.2 < ph_avg < 2.1)
        return ok, f"xor_edges={xe}, Vphase_avg={ph_avg:.2f}V (90deg~1.65V)"

    return build_and_run(243, SUITE, "phase_shift_det", "Phase-Shift TIM2-IRQ + 2N2222", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 244: Programmable clock divider (72 MHz EXTI0 IRQ 6 + WFI + 2N2222 driver)
# ---------------------------------------------------------------------------
def ex244() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=False) + r"""
static volatile uint32_t g_cnt = 0U;
static volatile uint32_t g_out = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    uint32_t sel = (GPIOA_IDR >> 1) & 3U;
    uint32_t div_half = (sel == 0U) ? 1U : ((sel == 1U) ? 2U : 4U); /* /2, /4, /8 */
    g_cnt++;
    if (g_cnt >= div_half) {
        g_cnt = 0U;
        g_out ^= 1U;
        /* Invert for 2N2222 open-collector clock buffer */
        GPIOA_BSRR = g_out ? (1UL << 19) : (1UL << 3);
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00003444UL;   /* PA0=CLK_IN, PA1=SEL0, PA2=SEL1, PA3=CLK_OUT_N */
    GPIOA_BSRR = (1UL << 3);    /* Idle low at 2N2222 collector */

    EXTI_RTSR = 1UL;            /* Rising edge on PA0 */
    EXTI_IMR  = 1UL;
    NVIC_ISER0 |= (1UL << 6);   /* Enable EXTI0 IRQ 6 */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex244: 72MHz EXTI0-IRQ Programmable Clock Divider (/2, /4, /8) + 2N2222 Driver
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* 50kHz input clock (period 20us)
Vclk v_clk 0 PULSE(0 3.3 0 1u 1u 9u 20u)
* SEL=00 (0..400u: /2), SEL=01 (400u..800u: /4), SEL=10 (800u..1.2m: /8)
Vs0 v_s0 0 PWL(0 0  395u 0  400u 3.3  795u 3.3  800u 0  1.2m 0)
Vs1 v_s1 0 PWL(0 0  795u 0  800u 3.3  1.2m 3.3)
a_in [v_clk v_s0 v_s1] [d_clk d_s0 d_s1] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PA3"] delay=1n)
a_mcu [d_clk d_s0 d_s1] [d_out] null mcu
a_out [d_out] [v_out_n] d2a
Ro_in v_out_n 0 100k

* 2N2222 open-collector clock output driver + capacitive bus load
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb v_out_n v_b 4.7k
Q1 v_out v_b 0 Q2N2222
Rpu v_dd v_out 1k
Cbus v_out 0 100p

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_clk) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_out = ys
        e2 = _rising_edges(t, v_out, 1.65, 20e-6, 380e-6)
        e4 = _rising_edges(t, v_out, 1.65, 420e-6, 780e-6)
        e8 = _rising_edges(t, v_out, 1.65, 820e-6, 1180e-6)
        ok = (e2 > e4) and (e4 > e8) and (e8 >= 1)
        return ok, f"div2={e2}, div4={e4}, div8={e8}"

    return build_and_run(244, SUITE, "prog_clk_div", "Clk Div EXTI0+2N2222 /2/4/8", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 245: Edge-triggered SR FF w/ clear (72 MHz TIM2 IRQ 28 + WFI + 2N2222 drv)
# ---------------------------------------------------------------------------
def ex245() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
static volatile uint32_t g_q = 0U;
static volatile uint32_t g_ps = 0U;
static volatile uint32_t g_pr = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t s = idr & 1U;
    uint32_t r = (idr >> 1) & 1U;
    uint32_t clr = (idr >> 2) & 1U;
    if (clr) {
        g_q = 0U;
    } else {
        if (s && !g_ps) g_q = 1U;
        if (r && !g_pr) g_q = 0U;
    }
    g_ps = s;
    g_pr = r;
    /* Direct drive into fail-safe dual-2N2222 non-inverting buffer (Q=0 during reset) */
    GPIOA_BSRR = g_q ? (1UL << 3) : (1UL << 19);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00003444UL;   /* PA0=SET, PA1=RST, PA2=CLR, PA3=Q */
    GPIOA_BSRR = (1UL << 19);   /* Idle Q=0 */

    /* TIM2 @ 10 us sampling to capture 40 us SET/RST/CLR pulses */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex245: 72MHz TIM2-IRQ Edge-Triggered SR Flip-Flop w/ Async Clear + Dual-2N2222 Buffer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* SET at 100u & 450u, RST at 280u, CLR at 620u
Vset v_set 0 PWL(0 0  95u 0  100u 3.3  140u 3.3  145u 0  445u 0  450u 3.3  490u 3.3  495u 0  800u 0)
Vrst v_rst 0 PWL(0 0  275u 0  280u 3.3  320u 3.3  325u 0  800u 0)
Vclr v_clr 0 PWL(0 0  615u 0  620u 3.3  660u 3.3  665u 0  800u 0)
a_in [v_set v_rst v_clr] [d_s d_r d_c] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PA3"] delay=1n)
a_mcu [d_s d_r d_c] [d_q] null mcu
a_out [d_q] [v_q_in] d2a
Rq_in v_q_in 0 100k

* Fail-safe dual-2N2222 non-inverting buffer (holds Q=0.05V during reset/boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb1 v_q_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_q v_b2 0 Q2N2222
Rpu2 v_dd v_q 1k
Cload v_q 0 220p

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_set) v(v_rst) v(v_clr) v(v_q)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_q = ys[3]
        q0 = val_at(t, v_q, 50e-6)
        q1 = val_at(t, v_q, 220e-6)
        q2 = val_at(t, v_q, 380e-6)
        q3 = val_at(t, v_q, 560e-6)
        q4 = val_at(t, v_q, 720e-6)
        ok = (q0 < 0.2) and (q1 > 3.0) and (q2 < 0.2) and (q3 > 3.0) and (q4 < 0.2)
        return ok, f"Q=[{q0:.1f},{q1:.1f},{q2:.1f},{q3:.1f},{q4:.1f}]V"

    return build_and_run(245, SUITE, "sr_ff_clr", "SR FF TIM2-IRQ + 2N2222", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 246: Digital majority voter (72 MHz TIM2 IRQ 28 + WFI + 2N2222 driver)
# ---------------------------------------------------------------------------
def ex246() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t a = idr & 1U;
    uint32_t b = (idr >> 1) & 1U;
    uint32_t c = (idr >> 2) & 1U;
    uint32_t maj = ((a + b + c) >= 2U) ? 1U : 0U;
    /* Direct drive into fail-safe dual-2N2222 non-inverting buffer (VOTE=0 during reset) */
    GPIOA_BSRR = maj ? (1UL << 3) : (1UL << 19);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00003444UL;   /* PA0..PA2 inputs, PA3=VOTE */
    GPIOA_BSRR = (1UL << 19);   /* Idle VOTE=0 */

    /* TIM2 @ 10 us sampling across 150 us TMR windows */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex246: 72MHz TIM2-IRQ Digital Majority Voter (2-of-3 TMR) + Dual-2N2222 Buffer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Windows (150u each): 000, 100, 110, 011, 001, 111
Va v_a 0 PWL(0 0  145u 0  150u 3.3  445u 3.3  450u 0  745u 0  750u 3.3  900u 3.3)
Vb v_b 0 PWL(0 0  295u 0  300u 3.3  595u 3.3  600u 0  745u 0  750u 3.3  900u 3.3)
Vc v_c 0 PWL(0 0  445u 0  450u 3.3  900u 3.3)
a_in [v_a v_b v_c] [d_a d_b d_c] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PA3"] delay=1n)
a_mcu [d_a d_b d_c] [d_v] null mcu
a_out [d_v] [v_v_in] d2a
Rv_in v_v_in 0 100k

* Fail-safe dual-2N2222 non-inverting buffer (holds VOTE=0.05V during reset/boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb1 v_v_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_v v_b2 0 Q2N2222
Rpu2 v_dd v_v 1k
Cload v_v 0 100p

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_a) v(v_b) v(v_c) v(v_v)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_v = ys[3]
        times = [75e-6, 225e-6, 375e-6, 525e-6, 675e-6, 825e-6]
        expected = [0, 0, 1, 1, 0, 1]
        got = [1 if val_at(t, v_v, ts) > 1.65 else 0 for ts in times]
        ok = (got == expected)
        return ok, f"vote={got} (expected {expected})"

    return build_and_run(246, SUITE, "tmr_majority_voter", "TMR Voter TIM2-IRQ + 2N2222", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 247: 4-to-1 analog mux scanner (72 MHz TIM2+DMA1_CH1 + VSWITCH + Schottky)
# ---------------------------------------------------------------------------
def ex247() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
#define MUX_BUF_LEN 2U
static volatile uint16_t g_mux_buf[MUX_BUF_LEN];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_AHBENR  |= (1UL << 0);                          /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9); /* GPIOA + GPIOB + ADC1 */
    GPIOA_CRL = 0x00000033UL;                           /* PA0..PA1 decoded channel */
    GPIOB_CRL = 0x00000033UL;                           /* PB0..PB1 mux select */
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_mux_buf[0];
    DMA1_CNDTR1 = MUX_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 60 us/sample -> 120 us per 2-sample DMA block per mux channel */
    tim2_init_irq(71U, 59U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = ((uint32_t)(g_mux_buf[0] & 0x0FFFU) + (uint32_t)(g_mux_buf[1] & 0x0FFFU)) >> 1;
        uint32_t dec = 0U;
        if (v > 1055U) dec = 1U; /* > 0.85V */
        if (v > 1986U) dec = 2U; /* > 1.60V */
        if (v > 2979U) dec = 3U; /* > 2.40V */
        GPIOA_ODR = dec;

        if (g_ch < 3U) {
            g_ch++;
            GPIOB_ODR = g_ch;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex247: 72MHz TIM2+DMA1_CH1 4-to-1 Analog Mux Scanner + VSWITCH + Schottky Clamp
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PB0;PB1"] delay=1n)
a_mcu null [d_a0 d_a1 d_s0 d_s1] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_a0 d_a1 d_s0 d_s1] [v_a0 v_a1 v_s0 v_s1] d2a
R0 v_a0 0 100k
R1 v_a1 0 100k
R2 v_s0 0 100k
R3 v_s1 0 100k

* 4 DC channel voltages selected by decoded PB0/PB1
Vch0 v_c0 0 DC 0.5
Vch1 v_c1 0 DC 1.2
Vch2 v_c2 0 DC 2.0
Vch3 v_c3 0 DC 2.8

B_e0 v_e0 0 V=(V(v_s0) < 1.65 ? (V(v_s1) < 1.65 ? 3.3 : 0.0) : 0.0)
B_e1 v_e1 0 V=(V(v_s0) > 1.65 ? (V(v_s1) < 1.65 ? 3.3 : 0.0) : 0.0)
B_e2 v_e2 0 V=(V(v_s0) < 1.65 ? (V(v_s1) > 1.65 ? 3.3 : 0.0) : 0.0)
B_e3 v_e3 0 V=(V(v_s0) > 1.65 ? (V(v_s1) > 1.65 ? 3.3 : 0.0) : 0.0)

{_MOD_VSWITCH}
{_MOD_SCHOTTKY}
S0 v_c0 v_mux v_e0 0 VSW
S1 v_c1 v_mux v_e1 0 VSW
S2 v_c2 v_mux v_e2 0 VSW
S3 v_c3 v_mux v_e3 0 VSW
Rmux v_mux 0 100k
Cmux v_mux 0 220p

* Schottky overvoltage clamp to 3.3V rail on ADC input
Vrail v_rail 0 DC 3.3
Dclamp v_mux v_rail D_SCHOTTKY

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 950u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mux) v(v_a0) v(v_a1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mux, v_a0, v_a1 = ys
        m_min, m_max = float(np.min(v_mux)), float(np.max(v_mux))
        e0 = _rising_edges(t, v_a0, 1.65, 0.0, 950e-6)
        e1 = _rising_edges(t, v_a1, 1.65, 0.0, 950e-6)
        saw_all = all(bool(np.any(np.abs(v_mux - target) < 0.15)) for target in (0.5, 1.2, 2.0, 2.8))
        ok = saw_all and (e0 >= 1) and (e1 >= 1) and (m_max - m_min > 2.0)
        return ok, f"mux=[{m_min:.2f},{m_max:.2f}]V, all4={saw_all}, dec_edges=({e0},{e1})"

    return build_and_run(247, SUITE, "amux_4to1_scan", "Mux DMA1+VSW+Schottky", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 248: Parity error-flag generator (72 MHz TIM2 IRQ 28 + WFI + 2N2222 driver)
# ---------------------------------------------------------------------------
def ex248() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t d = GPIOA_IDR & 0x0FU;
    uint32_t p = (d ^ (d >> 1) ^ (d >> 2) ^ (d >> 3)) & 1U;
    /* Direct drive into fail-safe dual-2N2222 non-inverting buffer (PARITY=0 during reset) */
    GPIOA_BSRR = p ? (1UL << 4) : (1UL << 20);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00034444UL;   /* PA0..PA3 inputs, PA4=EVEN_PARITY */
    GPIOA_BSRR = (1UL << 20);   /* Idle PARITY=0 */

    /* TIM2 @ 10 us sampling across 160 us parallel bus windows */
    tim2_init_irq(71U, 9U);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex248: 72MHz TIM2-IRQ 4-Bit Bus Parity Error-Flag Generator + Dual-2N2222 Buffer
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Windows (160u each): 0000(0), 0001(1), 0011(0), 0111(1), 1111(0)
Vd0 v_d0 0 PWL(0 0  155u 0  160u 3.3  800u 3.3)
Vd1 v_d1 0 PWL(0 0  315u 0  320u 3.3  800u 3.3)
Vd2 v_d2 0 PWL(0 0  475u 0  480u 3.3  800u 3.3)
Vd3 v_d3 0 PWL(0 0  635u 0  640u 3.3  800u 3.3)
a_in [v_d0 v_d1 v_d2 v_d3] [d0 d1 d2 d3] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2;PA3" "PA4"] delay=1n)
a_mcu [d0 d1 d2 d3] [d_par] null mcu
a_out [d_par] [v_par_in] d2a
Rp_in v_par_in 0 100k

* Fail-safe dual-2N2222 non-inverting buffer (holds PARITY=0.05V during reset/boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
Rb1 v_par_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_par v_b2 0 Q2N2222
Rpu2 v_dd v_par 1k
Cload v_par 0 100p

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d0) v(v_d1) v(v_d2) v(v_d3) v(v_par)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_par = ys[4]
        times = [80e-6, 240e-6, 400e-6, 560e-6, 720e-6]
        expected = [0, 1, 0, 1, 0]
        got = [1 if val_at(t, v_par, ts) > 1.65 else 0 for ts in times]
        ok = (got == expected)
        return ok, f"parity={got} (expected {expected})"

    return build_and_run(248, SUITE, "parity_4bit", "Parity 4-Bit TIM2-IRQ + 2N2222", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 249: Bistable toggle relay (72 MHz EXTI0 + WFI + 2N2222 + Schottky + VSW)
# ---------------------------------------------------------------------------
def ex249() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=True, tim2=False) + r"""
static volatile uint32_t g_state = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_state ^= 1U;
    GPIOA_BSRR = g_state ? (1UL << 1) : (1UL << 17);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000034UL;   /* PA0=BTN, PA1=RELAY */
    GPIOA_BSRR = (1UL << 17);   /* Idle RELAY=0 */

    EXTI_RTSR = 1UL;            /* Rising button edge on PA0 */
    EXTI_IMR  = 1UL;
    NVIC_ISER0 |= (1UL << 6);   /* Enable EXTI0 IRQ 6 */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex249: 72MHz EXTI0-IRQ Bistable Toggle Relay + Dual-2N2222 Driver, Schottky Flyback & VSWITCH
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Three clean button presses
Vbtn v_btn 0 PWL(0 0  145u 0  150u 3.3  200u 3.3  205u 0  395u 0  400u 3.3  450u 3.3  455u 0  645u 0  650u 3.3  700u 3.3  705u 0  850u 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_btn] [d_rly] null mcu
a_out [d_rly] [v_rly_in] d2a
Rr_in v_rly_in 0 100k

* Fail-safe dual-2N2222 non-inverting relay driver (RELAY=0.05V during boot)
Vdd v_dd 0 DC 3.3
{_MOD_2N2222}
{_MOD_SCHOTTKY}
{_MOD_VSWITCH}
Rb1 v_rly_in v_b1 4.7k
Q1 v_mid v_b1 0 Q2N2222
Rpu1 v_dd v_mid 1k
Rb2 v_mid v_b2 4.7k
Q2 v_rly v_b2 0 Q2N2222
Rpu2 v_dd v_rly 1k
Crly v_rly 0 100p

* Relay contacts switch 5V to load resistor with Schottky flyback clamp
Vsup v_sup 0 DC 5.0
S_rly v_sup v_load v_rly 0 VSW
Rload v_load 0 1k
Dfly v_load v_sup D_SCHOTTKY

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_btn) v(v_rly) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_rly, v_load = ys
        l0 = val_at(t, v_load, 80e-6)
        l1 = val_at(t, v_load, 300e-6)
        l2 = val_at(t, v_load, 550e-6)
        l3 = val_at(t, v_load, 780e-6)
        ok = (l0 < 0.2) and (l1 > 4.5) and (l2 < 0.2) and (l3 > 4.5)
        return ok, f"Vload=[{l0:.1f},{l1:.1f},{l2:.1f},{l3:.1f}]V"

    return build_and_run(249, SUITE, "bistable_relay", "Relay EXTI0+2N2222+Schottky+VSW", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 250: PLC burst detector (72 MHz TIM2+DMA1 + 40kHz LC BP + Schottky + VSWITCH)
# ---------------------------------------------------------------------------
def ex250() -> ExampleResult:
    c_code = _STM32_RF_HDR + _vec_table(exti0=False, tim2=True) + r"""
#define PLC_BUF_LEN 2U
static volatile uint16_t g_plc_buf[PLC_BUF_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular PLC envelope buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000003UL;               /* PA0=ACK_OUT */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_plc_buf[0];
    DMA1_CNDTR1 = PLC_BUF_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us) -> 20 us DMA block update */
    tim2_init_irq(71U, 9U);

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t env = ((uint32_t)(g_plc_buf[0] & 0x0FFFU) + (uint32_t)(g_plc_buf[1] & 0x0FFFU)) >> 1;
        GPIOA_BSRR = (env > 620U) ? (1UL << 0) : (1UL << 16); /* Trip > 0.5V */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex250: 72MHz TIM2+DMA1 PLC Carrier Detector + 40kHz LC Bandpass + Schottky + VSWITCH
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ack] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ack] [v_ack] d2a
Rack v_ack 0 100k

* Scaled power-line AC (2kHz) + 40kHz carrier burst during 200u..480u
Vac v_ac 0 SIN(0 1.5 2k)
Vcar v_car 0 SIN(0 1.8 40k)
Vgate v_gate 0 PWL(0 0  195u 0  200u 1  480u 1  485u 0  850u 0)
B_plc v_plc 0 V=(V(v_ac) + V(v_car) * V(v_gate))

* 40kHz parallel LC resonant bandpass strips 2kHz AC, passes 40kHz carrier
Rs_bp v_plc v_hp 100
Lbp v_hp 0 1m
Cbp v_hp 0 15.8n
Rbp v_hp 0 10k

* Real Schottky diode envelope detector + RC baseband filter into vioarm_adc0
{_MOD_SCHOTTKY}
{_MOD_VSWITCH}
Denv v_hp v_env D_SCHOTTKY
Cenv v_env 0 2.2n
Renv v_env 0 22k

* VSWITCH TX/RX line-coupler for ACK transmit pulse
Vack_drv v_ack_drv 0 DC 3.3
S_ack v_ack_drv v_tx_line v_ack 0 VSW
R_tx_line v_tx_line 0 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_env) v(v_ack)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_env, v_ack = ys
        a_pre = val_at(t, v_ack, 100e-6)
        e_mid = val_at(t, v_env, 360e-6)
        a_mid = val_at(t, v_ack, 360e-6)
        a_post = val_at(t, v_ack, 820e-6)
        ok = (a_pre < 0.2) and (e_mid > 0.7) and (a_mid > 3.0) and (a_post < 0.2)
        return ok, f"Pre={a_pre:.1f}V, Burst_env={e_mid:.2f}V/ACK={a_mid:.1f}V, Post={a_post:.1f}V"

    return build_and_run(250, SUITE, "plc_burst_ack", "PLC DMA1+LC BP+Schottky+VSW", c_code, netlist, 2, verify)


RUNNERS = [
    ex226, ex227, ex228, ex229, ex230, ex231, ex232, ex233, ex234, ex235,
    ex236, ex237, ex238, ex239, ex240, ex241, ex242, ex243, ex244, ex245,
    ex246, ex247, ex248, ex249, ex250,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
