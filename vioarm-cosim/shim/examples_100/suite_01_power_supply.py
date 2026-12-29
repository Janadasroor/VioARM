#!/usr/bin/env python3
"""Suite 1 (Examples 001-017): Power Electronics & DC-DC Converters.

Compiles 17 bare-metal STM32F103 CubeIDE-style (0x0800_0000) .HEX firmwares
and co-simulates them with real VioMATRIXC SPICE power stages via
`libvioarm_xspice_shim.so`.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import (
    ExampleResult,
    avg_in,
    build_and_run,
    ptp_in,
    run_suite,
    val_at,
)

SUITE_NAME = "suite_01_power_supply"

# Shared STM32F103 72 MHz bare-metal register header (no conflict with stm32f103_common.h)
STM32_72_DEFS = """\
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
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_IDR    REG32(0x40010C08UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_CCMR1   REG32(0x40000018UL)
#define TIM2_CCER    REG32(0x40000020UL)
#define TIM2_CNT     REG32(0x40000024UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)
#define TIM2_CCR1    REG32(0x40000034UL)
#define TIM2_CCR2    REG32(0x40000038UL)

/* ADC1 (0x40012400) */
#define ADC1_SR      REG32(0x40012400UL)
#define ADC1_CR2     REG32(0x40012408UL)
#define ADC1_SQR3    REG32(0x40012434UL)
#define ADC1_DR      REG32(0x4001244CUL)
#define ADC1_DR_ADDR 0x4001244CUL

/* DAC (0x40007400) */
#define DAC_CR       REG32(0x40007400UL)
#define DAC_DHR12R1  REG32(0x40007408UL)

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
void TIM2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    0, 0, 0, 0,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    0,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28: TIM2 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

static inline void sysclk_72mhz(void) {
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

static inline void init_data_bss(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}

static inline uint32_t adc1_poll(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}

static inline void dma1_ch1_init(volatile uint16_t *buf, uint32_t len) {
    RCC_AHBENR |= (1UL << 0);
    DMA1_CCR1 = 0U;
    DMA1_CPAR1 = ADC1_DR_ADDR;
    DMA1_CMAR1 = (uint32_t)buf;
    DMA1_CNDTR1 = len;
    DMA1_CCR1 = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);
}
"""

IRFZ44N_SPICE = """\
.model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22
+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)
.model dschottky D(Is=1e-6 N=1.05 Rs=0.05)
.options method=gear reltol=3e-3"""


# ---------------------------------------------------------------------------
# 001: Buck 12V -> 5V closed-loop PI regulator (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex001_buck_12v_5v() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_duty = 67U; /* ARR=159 -> 42% duty */

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) {
            GPIOA_BSRR = (1UL << 0);
        } else {
            GPIOA_BSRR = (1UL << 16);
        }
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=PWM (50MHz PP), PA1=REG_OK */
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 67U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U; /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 3102; /* 5.0V / 2 = 2.50V */
    int32_t integ = 67 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 2;
        if (integ < (10 << 8))  integ = (10 << 8);
        if (integ > (145 << 8)) integ = (145 << 8);
        int32_t duty = (integ >> 8) + (err / 32);
        if (duty < 5)   duty = 5;
        if (duty > 150) duty = 150;
        g_duty = (uint32_t)duty;
        TIM2_CCR1 = g_duty;

        if (fb >= 2790 && fb <= 3410) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex001: Buck 12V->5V closed-loop PI regulator (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 12
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky

Rl_esr v_sw v_la 0.08
L1 v_la v_out 47u
Rc_esr v_out v_ca 0.05
Cout v_ca 0 22u IC=0
Rload v_out 0 10

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.2m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        ok_hi = val_at(t, v_ok, 1.1e-3)
        pwm_p = ptp_in(t, v_pwm, 0.8e-3, 1.2e-3)
        ok = (4.5 <= vo <= 5.5) and (rip < 0.45) and (pwm_p > 2.5) and (ok_hi > 3.0)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        1, SUITE_NAME, "buck_12v_5v", "Buck 12V->5V PI Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 002: Buck 24V -> 3.3V step-down regulator (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex002_buck_24v_3v3() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) || (TIM2_CNT >= TIM2_CCR1)) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL;
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 24U; /* ~15% duty for 24V->3.3V */
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 2048; /* 3.3V / 2 = 1.65V */
    int32_t integ = 24 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 16;
        if (integ < (10 << 8)) integ = (10 << 8);
        if (integ > (42 << 8)) integ = (42 << 8);
        int32_t duty = (integ >> 8) + (err / 128);
        if (duty < 10) duty = 10;
        if (duty > 42) duty = 42;
        TIM2_CCR1 = (uint32_t)duty;

        if (fb >= 1750 && fb <= 2350) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex002: Buck 24V->3.3V step-down regulator (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 24
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky

Rl_esr v_sw v_la 0.08
L1 v_la v_out 68u
Rc_esr v_out v_ca 0.04
Cout v_ca 0 47u IC=0
Rload v_out 0 6.8

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.4m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        pwm_p = ptp_in(t, v_pwm, 0.9e-3, 1.4e-3)
        ok = (2.8 <= vo <= 3.8) and (rip < 0.50) and (pwm_p > 2.5) and (ok_hi > 3.0)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        2, SUITE_NAME, "buck_24v_3v3", "Buck 24V->3.3V Step-Down Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 003: Boost 5V -> 12V step-up converter (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex003_boost_5v_12v() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL;
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 96U; /* ~60% duty for 5V->12V */
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 2482; /* 12.0V / 6 = 2.00V */
    int32_t integ = 96 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 8;
        if (integ < (20 << 8))  integ = (20 << 8);
        if (integ > (115 << 8)) integ = (115 << 8);
        int32_t duty = (integ >> 8) + (err / 64);
        if (duty < 15)  duty = 15;
        if (duty > 115) duty = 115;
        TIM2_CCR1 = (uint32_t)duty;

        if (fb >= 2100 && fb <= 2850) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex003: Boost 5V->12V step-up converter (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 5
Rl_esr v_in v_la 0.08
L1 v_la v_sw 47u
B_glo g_lo_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_lo g_lo_drv g_lo 10
M_lo v_sw g_lo 0 0 IRFZ44N
Dboost v_sw v_out dschottky

Rc_esr v_out v_ca 0.05
Cout v_ca 0 47u IC=11.0
Rload v_out 0 40

Rfb1 v_out v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.4m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (10.5 <= vo <= 13.5) and (rip < 0.70) and (ok_hi > 3.0)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        3, SUITE_NAME, "boost_5v_12v", "Boost 5V->12V Step-Up Converter",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 004: Boost 3.3V -> 9V portable boost supply (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex004_boost_3v3_9v() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL;
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 105U; /* ~66% duty for 3.3V->9V */
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 2792; /* 9.0V / 4 = 2.25V */
    int32_t integ = 105 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 8;
        if (integ < (20 << 8))  integ = (20 << 8);
        if (integ > (125 << 8)) integ = (125 << 8);
        int32_t duty = (integ >> 8) + (err / 64);
        if (duty < 15)  duty = 15;
        if (duty > 125) duty = 125;
        TIM2_CCR1 = (uint32_t)duty;

        if (fb >= 2350 && fb <= 3250) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex004: Boost 3.3V->9V portable boost supply (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 3.3
Rl_esr v_in v_la 0.08
L1 v_la v_sw 33u
B_glo g_lo_drv 0 V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_lo g_lo_drv g_lo 10
M_lo v_sw g_lo 0 0 IRFZ44N
Dboost v_sw v_out dschottky

Rc_esr v_out v_ca 0.05
Cout v_ca 0 47u IC=8.0
Rload v_out 0 33

Rfb1 v_out v_fb 30k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.4m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.9e-3, 1.4e-3)
        rip = ptp_in(t, v_out, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (7.8 <= vo <= 10.2) and (rip < 0.70) and (ok_hi > 3.0)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        4, SUITE_NAME, "boost_3v3_9v", "Boost 3.3V->9V Portable Supply",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 005: Inverting buck-boost -5.0V rail (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex005_inv_buck_boost_mon() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL;
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 80U; /* ~50% duty for 5V -> -5V */
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    /* Level shifter: V_fb = 1.65 + V_neg / 6.0 => -5.0V maps to 0.817V (code 1013) */
    const int32_t target = 1013;
    int32_t integ = 80 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        /* Inverted sign: more negative V_neg => lower fb => reduce duty */
        int32_t err = fb - target;
        integ += err / 2;
        if (integ < (15 << 8))  integ = (15 << 8);
        if (integ > (115 << 8)) integ = (115 << 8);
        int32_t duty = (integ >> 8) + (err / 32);
        if (duty < 10)  duty = 10;
        if (duty > 115) duty = 115;
        TIM2_CCR1 = (uint32_t)duty;

        if (fb >= 750 && fb <= 1280) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex005: Inverting buck-boost -5.0V (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 5
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Rl_esr v_sw v_la 0.08
L1 v_la 0 47u
Dinv v_neg v_sw dschottky
Rc_esr v_neg v_ca 0.05
Cout v_ca 0 22u IC=0
Rload v_neg 0 30

B_lvl v_fb 0 V=max(0, min(3.3, 1.65 + V(v_neg)/6.0))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.4m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_neg) v(v_fb) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_neg, v_fb, v_ok = ys
        vn = avg_in(t, v_neg, 0.9e-3, 1.4e-3)
        fb = avg_in(t, v_fb, 0.9e-3, 1.4e-3)
        ok_hi = val_at(t, v_ok, 1.3e-3)
        ok = (-6.2 <= vn <= -3.8) and (ok_hi > 3.0)
        return ok, f"Vneg={vn:.2f}V, Vfb={fb:.2f}V, NEG_OK={ok_hi:.1f}V"

    return build_and_run(
        5, SUITE_NAME, "inv_buck_boost_mon", "Inverting Buck-Boost Neg Rail Mon",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 006: Solar 18V PV panel P&O MPPT buck charger (72 MHz, TIM2, IRFZ44N)
# ---------------------------------------------------------------------------
def ex006_solar_pv_mppt() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) {
            GPIOA_BSRR = (1UL << 0);
        } else {
            GPIOA_BSRR = (1UL << 16);
        }
        g_tick++;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = PWM, PA1 = MPPT_ACT */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 80U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U; /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    int32_t duty = 80;
    int32_t dir = 10;
    uint32_t prev_p = 0U;
    uint32_t act = 0U;
    uint32_t last_tick = 0U;

    for (;;) {
        while (g_tick == last_tick) {
            __asm__ volatile("wfi");
        }
        last_tick = g_tick;

        uint32_t vpv = adc1_poll(0U);
        uint32_t ipv = adc1_poll(1U);
        uint32_t p = vpv * ipv;
        if (p < prev_p) {
            dir = -dir;
        }
        prev_p = p;
        duty += dir;
        if (duty < 20)  { duty = 20;  dir = 10; }
        if (duty > 140) { duty = 140; dir = -10; }
        TIM2_CCR1 = (uint32_t)duty;
        act ^= (1UL << 1);
        if (act) GPIOA_BSRR = (1UL << 1);
        else     GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex006: Solar 18V PV panel P&O MPPT buck charger (72MHz TIM2 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_act] [v_pwm v_act] d2a
Rp0 v_pwm 0 100k
Rp1 v_act 0 100k

{IRFZ44N_SPICE}
Vpv_oc v_oc 0 DC 18
Rpv_s v_oc v_pv 6
Cin v_pv 0 10u

B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_pv g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky
Rl_esr v_sw v_la 0.08
L1 v_la v_out 100u
Rc_esr v_out v_ca 0.05
Cout v_ca 0 22u IC=0
Rload v_out 0 4

Rvp1 v_pv v_vp_s 50k
Rvp2 v_vp_s 0 10k
B_ipv v_ip_s 0 V=max(0, (18.0 - V(v_pv))/6.0)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vp_s] v_m0 jit_adc0
a_adc1 [v_ip_s] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 1u 1.5m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_pv) v(v_out) v(v_ip_s)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pv, v_out, v_ip = ys
        vpv = avg_in(t, v_pv, 1.0e-3, 1.5e-3)
        vo = avg_in(t, v_out, 1.0e-3, 1.5e-3)
        ipv = avg_in(t, v_ip, 1.0e-3, 1.5e-3)
        p_pv = vpv * ipv
        ok = (6.0 <= vpv <= 14.0) and (vo >= 4.0) and (p_pv >= 8.0)
        return ok, f"Vpv={vpv:.2f}V, Ipv={ipv:.2f}A, P={p_pv:.1f}W, Vout={vo:.2f}V"

    return build_and_run(
        6, SUITE_NAME, "solar_pv_mppt", "Solar 18V PV P&O MPPT Buck Charger",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 007: Li-Ion 4.2V CC/CV battery charger (72 MHz, TIM2, IRFZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex007_liion_cc_cv() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        g_tick++;
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=PWM, PA1=CV_MODE */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 110U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t v_target = 2606; /* 4.2V / 2 = 2.10V */
    const int32_t i_target = 1241; /* 1.0A * 1.0V/A = 1.0V */
    uint32_t cv_mode = 0U;
    int32_t duty = 110;
    uint32_t last_tick = 0U;

    for (;;) {
        while (g_tick == last_tick) {
            __asm__ volatile("wfi");
        }
        last_tick = g_tick;

        int32_t vbat = (int32_t)adc1_poll(0U);
        int32_t ichg = (int32_t)adc1_poll(1U);
        if (vbat >= 2540) { /* >= 4.09V -> enter CV mode */
            cv_mode = 1U;
        }
        if (cv_mode) {
            if (vbat > v_target + 25) duty = 0;
            else if (vbat > v_target - 25) duty -= 4;
            else duty += 2;
            if (duty > 130) duty = 130;
        } else {
            int32_t err = i_target - ichg;
            if (err > 50) duty += 3;
            else if (err < -50) duty -= 3;
            if (duty > 152) duty = 152;
        }
        if (duty < 0) duty = 0;
        TIM2_CCR1 = (uint32_t)duty;

        if (cv_mode) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex007: Li-Ion 4.2V CC/CV battery charger (72MHz TIM2 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_cv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_cv] [v_pwm v_cv] d2a
Rp0 v_pwm 0 100k
Rp1 v_cv 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 5.5
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky

Rl_esr v_sw v_la 0.08
L1 v_la v_f 47u
Cf v_f 0 4.7u IC=3.2
Rsense v_f v_bat 0.2
Cbat v_bat 0 150u IC=3.2
Rleak v_bat 0 1k

Rvb1 v_bat v_vb_s 10k
Rvb2 v_vb_s 0 10k
B_ichg v_is 0 V=max(0, min(3.3, (V(v_f) - V(v_bat)) / 0.2))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vb_s] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 1u 1.2m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_is) v(v_cv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bat, v_is, v_cv = ys
        vb_start = val_at(t, v_bat, 50e-6)
        vb_end = avg_in(t, v_bat, 0.9e-3, 1.2e-3)
        cv_start = val_at(t, v_cv, 50e-6)
        cv_end = val_at(t, v_cv, 1.1e-3)
        ok = (vb_start < 3.5) and (cv_start < 0.5) and (4.0 <= vb_end <= 4.45) and (cv_end > 3.0)
        return ok, f"Vbat={vb_start:.2f}V->{vb_end:.2f}V, CV={cv_start:.1f}V->{cv_end:.1f}V"

    return build_and_run(
        7, SUITE_NAME, "liion_cc_cv", "Li-Ion 4.2V CC/CV Battery Charger",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 008: Supercapacitor CC precharge & ready flag (72 MHz, TIM2, IRFZ44N)
# ---------------------------------------------------------------------------
def ex008_supercap_precharge() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        g_tick++;
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=PWM, PA1=SC_READY */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 80U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t v_ready = 2482; /* 4.0V / 2 = 2.0V */
    const int32_t i_target = 993; /* 0.8A */
    uint32_t ready = 0U;
    int32_t duty = 80;
    uint32_t last_tick = 0U;

    for (;;) {
        while (g_tick == last_tick) {
            __asm__ volatile("wfi");
        }
        last_tick = g_tick;

        int32_t vsc = (int32_t)adc1_poll(0U);
        int32_t ichg = (int32_t)adc1_poll(1U);
        if (vsc >= v_ready) {
            ready = 1U;
        }
        if (ready) {
            /* Tight CV clamp at 4.0V target */
            if (vsc > v_ready + 25) duty = 0;
            else if (vsc > v_ready - 25) duty -= 5;
            else duty += 2;
            if (duty > 130) duty = 130;
        } else {
            int32_t err = i_target - ichg;
            if (err > 50) duty += 3;
            else if (err < -50) duty -= 3;
            if (duty > 152) duty = 152;
        }
        if (duty < 0) duty = 0;
        TIM2_CCR1 = (uint32_t)duty;

        if (ready) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex008: Supercapacitor CC precharge & ready flag (72MHz TIM2 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_rdy] [v_pwm v_rdy] d2a
Rp0 v_pwm 0 100k
Rp1 v_rdy 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 5.5
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky

Rl_esr v_sw v_la 0.08
L1 v_la v_f 33u
Rsense v_f v_sc 0.5
Csc v_sc 0 47u IC=0
Rleak v_sc 0 1k

Rvs1 v_sc v_vs_s 10k
Rvs2 v_vs_s 0 10k
B_ichg v_is 0 V=max(0, min(3.3, (V(v_f) - V(v_sc)) / 0.5))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vs_s] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 1u 1.2m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_sc) v(v_is) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sc, v_is, v_rdy = ys
        vs_start = val_at(t, v_sc, 20e-6)
        vs_end = avg_in(t, v_sc, 0.9e-3, 1.2e-3)
        rdy_start = val_at(t, v_rdy, 20e-6)
        rdy_end = val_at(t, v_rdy, 1.1e-3)
        ok = (vs_start < 0.5) and (rdy_start < 0.5) and (3.7 <= vs_end <= 4.4) and (rdy_end > 3.0)
        return ok, f"Vsc={vs_start:.2f}V->{vs_end:.2f}V, RDY={rdy_start:.1f}V->{rdy_end:.1f}V"

    return build_and_run(
        8, SUITE_NAME, "supercap_precharge", "Supercapacitor CC Precharge & Ready",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 009: LDO soft-start ramp & Power-Good (PGOOD) sequencer (72 MHz, TIM2, DMA1)
# ---------------------------------------------------------------------------
def ex009_ldo_soft_start_pg() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        g_tick++;
        if (g_tick >= 2U) {
            GPIOA_BSRR = (1UL << 0); /* Assert LDO_EN after 40 us */
        }
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = LDO_EN, PA1 = PGOOD */
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160 -> 20 us tick) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        uint32_t vfb = g_adc_buf[0] & 0x0FFFU; /* Vout / 2 => 2.97V is code 1843 */
        if (vfb >= 1843U) {
            GPIOA_BSRR = (1UL << 1);
        } else {
            GPIOA_BSRR = (1UL << 17);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex009: LDO soft-start ramp & PGOOD sequencer (72MHz TIM2 + DMA1 + Schottky/ESR)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_pg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_en d_pg] [v_en v_pg] d2a
R0 v_en 0 100k
R1 v_pg 0 100k

{IRFZ44N_SPICE}
* Soft-start RC ramp fed by EN, driving clamped 3.3V LDO output through Schottky + ESR cap
Rss v_en v_ss 10k
Css v_ss 0 15n IC=0
B_ldo v_reg 0 V=min(3.65, V(v_ss) * 1.15)
D_ldo v_reg v_out dschottky
Rc_esr v_out v_ca 0.05
Cout v_ca 0 10u IC=0
Rload v_out 0 33

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_en) v(v_pg)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_en, v_pg = ys
        vo_mid = val_at(t, v_out, 120e-6)
        pg_mid = val_at(t, v_pg, 120e-6)
        vo_end = val_at(t, v_out, 650e-6)
        pg_end = val_at(t, v_pg, 650e-6)
        ok = (vo_mid < 2.8) and (pg_mid < 0.5) and (vo_end >= 3.1) and (pg_end > 3.0)
        return ok, f"Ramp@120u={vo_mid:.2f}V(PG={pg_mid:.1f}V), End={vo_end:.2f}V(PG={pg_end:.1f}V)"

    return build_and_run(
        9, SUITE_NAME, "ldo_soft_start_pg", "LDO Soft-Start Ramp & PGOOD",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 010: Dual-rail (3.3V + 5V) power-on sequencer with fault abort (72 MHz, TIM2)
# ---------------------------------------------------------------------------
def ex010_dual_rail_seq() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        g_tick++;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000333UL; /* PA0=EN_3V3, PA1=EN_5V, PA2=FAULT */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    uint32_t last_tick = 0U;
    uint32_t state = 0U; /* 0: ramp 3V3, 1: ramp 5V, 2: run, 3: fault */
    GPIOA_ODR = (1UL << 0);
    for (;;) {
        while (g_tick == last_tick) {
            __asm__ volatile("wfi");
        }
        last_tick = g_tick;

        uint32_t v3 = adc1_poll(0U); /* 3.3V / 2 = 1.65V -> 2048 */
        uint32_t v5 = adc1_poll(1U); /* 5.0V / 2 = 2.50V -> 3102 */

        if (state == 0U) {
            GPIOA_ODR = (1UL << 0);
            if (v3 >= 1750U) state = 1U;
        } else if (state == 1U) {
            GPIOA_ODR = (1UL << 0) | (1UL << 1);
            if (v5 >= 2600U) state = 2U;
        } else if (state == 2U) {
            if (v5 < 2000U || v3 < 1500U) {
                state = 3U;
                GPIOA_ODR = (1UL << 2);
            } else {
                GPIOA_ODR = (1UL << 0) | (1UL << 1);
            }
        } else {
            GPIOA_ODR = (1UL << 2);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex010: Dual-rail (3.3V + 5V) power-on sequencer + abort (72MHz TIM2 + Schottky/ESR)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_e3 d_e5 d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_e3 d_e5 d_flt] [v_e3 v_e5 v_flt] d2a
R0 v_e3 0 100k
R1 v_e5 0 100k
R2 v_flt 0 100k

{IRFZ44N_SPICE}
Rrc1 v_e3 v_rc1 4.7k
Crc1 v_rc1 0 15n IC=0
B_3v3 v_r3 0 V=min(3.65, V(v_rc1) * 1.25)
D_3v3 v_r3 v_3v3 dschottky
Rc3 v_3v3 v_c3 0.05
Cout3 v_c3 0 4.7u IC=0
Rl3 v_3v3 0 33

Rrc2 v_e5 v_rc2 4.7k
Crc2 v_rc2 0 15n IC=0
Vinj v_inj 0 PWL(0 1.0  580u 1.0  590u 0.3  900u 0.3)
B_5v v_r5 0 V=min(5.35, V(v_rc2) * 1.88) * V(v_inj)
D_5v v_r5 v_5v dschottky
Rc5 v_5v v_c5 0.05
Cout5 v_c5 0 4.7u IC=0
Rl5 v_5v 0 50

R31 v_3v3 v_fb3 10k
R32 v_fb3 0 10k
R51 v_5v v_fb5 10k
R52 v_fb5 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_fb3] v_m0 jit_adc0
a_adc1 [v_fb5] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 0.9m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_3v3) v(v_5v) v(v_e3) v(v_e5) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_3v3, v_5v, v_e3, v_e5, v_flt = ys
        e3_seq = val_at(t, v_e3, 120e-6)
        e5_seq = val_at(t, v_e5, 120e-6)
        v3_run = val_at(t, v_3v3, 480e-6)
        v5_run = val_at(t, v_5v, 480e-6)
        flt_run = val_at(t, v_flt, 480e-6)
        flt_end = val_at(t, v_flt, 800e-6)
        e3_end = val_at(t, v_e3, 800e-6)
        e5_end = val_at(t, v_e5, 800e-6)
        ok = (
            (e3_seq > 3.0) and (e5_seq < 0.5)
            and (v3_run > 2.9) and (v5_run > 4.4) and (flt_run < 0.5)
            and (flt_end > 3.0) and (e3_end < 0.5) and (e5_end < 0.5)
        )
        return ok, f"Seq(E3={e3_seq:.1f},E5={e5_seq:.1f}), Run=({v3_run:.1f}V,{v5_run:.1f}V), Abort(FLT={flt_end:.1f}V)"

    return build_and_run(
        10, SUITE_NAME, "dual_rail_seq", "Dual-Rail 3.3V+5V Sequencer + Abort",
        c_code, netlist, 5, verify,
    )


# ---------------------------------------------------------------------------
# 011: Active crowbar over-voltage protection (72 MHz, IRFZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex011_ovp_crowbar() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
void TIM2_IRQHandler(void) { TIM2_SR = 0U; }

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    GPIOA_CRL = 0x00000033UL; /* PA0 = CROWBAR, PA1 = OVP_FAULT */
    ADC1_CR2  = 1UL;

    uint32_t latched = 0U;
    for (;;) {
        uint32_t vbus = adc1_poll(0U); /* Vbus/6 => 14.0V is code 2896 */
        if (vbus > 2896U) {
            latched = 1U;
        }
        GPIOA_ODR = latched ? ((1UL << 0) | (1UL << 1)) : 0U;
        for (volatile uint32_t i = 0U; i < 16U; i++) __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex011: Active crowbar OVP (>14V trip, 72MHz + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_crow d_ovp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_crow d_ovp] [v_crow v_ovp] d2a
R0 v_crow 0 100k
R1 v_ovp 0 100k

{IRFZ44N_SPICE}
Vsrc v_src 0 PWL(0 12  240u 12  320u 15.5  600u 15.5)
Rfuse v_src v_bus 2
B_gcr g_cr_drv 0 V = 6 * (1 + tanh(4 * (V(v_crow) - 1.65)))
Rg_cr g_cr_drv g_cr 10
M_crow v_bus g_cr 0 0 IRFZ44N
Rload v_bus 0 100

Rfb1 v_bus v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_crow) v(v_ovp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_crow, v_ovp = ys
        vb_pre = val_at(t, v_bus, 150e-6)
        cr_pre = val_at(t, v_crow, 150e-6)
        vb_post = val_at(t, v_bus, 500e-6)
        cr_post = val_at(t, v_crow, 500e-6)
        ovp_post = val_at(t, v_ovp, 500e-6)
        ok = (vb_pre > 11.0) and (cr_pre < 0.2) and (vb_post < 1.0) and (cr_post > 3.0) and (ovp_post > 3.0)
        return ok, f"Pre={vb_pre:.1f}V(Crow={cr_pre:.1f}V), Post={vb_post:.2f}V(OVP={ovp_post:.1f}V)"

    return build_and_run(
        11, SUITE_NAME, "ovp_crowbar", "Active Crowbar OVP (>14V Trip)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 012: Under-voltage lockout (UVLO) with hysteresis (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex012_uvlo_hysteresis() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = LOAD_EN, PA1 = UVLO_FLT */
    GPIOA_BSRR = (1UL << 0);

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kHz (72MHz / 9 / 80) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 79U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    /* V_in / 6 => 9.0V trip OFF (1861), 10.5V recover ON (2172) */
    uint32_t enabled = 1U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        uint32_t vin = g_adc_buf[0] & 0x0FFFU;
        if (enabled && vin < 1861U) {
            enabled = 0U;
        } else if (!enabled && vin > 2172U) {
            enabled = 1U;
        }
        if (enabled) {
            GPIOA_BSRR = (1UL << 0) | (1UL << 17);
        } else {
            GPIOA_BSRR = (1UL << 16) | (1UL << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex012: UVLO with hysteresis (trip < 9V, recover > 10.5V, 72MHz + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_uv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_en d_uv] [v_en v_uv] d2a
R0 v_en 0 100k
R1 v_uv 0 100k

{IRFZ44N_SPICE}
* 12V -> 8.0V (trip) -> 9.5V (stay off in hyst band) -> 11.5V (recover)
Vin v_in 0 PWL(0 12  140u 12  160u 8.0  340u 8.0  360u 9.5  540u 9.5  560u 11.5  800u 11.5)
B_gld g_ld_drv v_out V = 6 * (1 + tanh(4 * (V(v_en) - 1.65)))
Rg_ld g_ld_drv g_ld 10
M_ld v_in g_ld v_out v_out IRFZ44N
Rc_esr v_out v_ca 0.05
Cout v_ca 0 1u IC=12
Rload v_out 0 20

Rfb1 v_in v_fb 50k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_en) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_in, v_en, v_out = ys
        en_12 = val_at(t, v_en, 100e-6)
        en_8 = val_at(t, v_en, 260e-6)
        en_95 = val_at(t, v_en, 460e-6)
        en_115 = val_at(t, v_en, 700e-6)
        ok = (en_12 > 3.0) and (en_8 < 0.2) and (en_95 < 0.2) and (en_115 > 3.0)
        return ok, f"12V={en_12:.1f}V, 8V={en_8:.1f}V, 9.5V(Hyst)={en_95:.1f}V, 11.5V={en_115:.1f}V"

    return build_and_run(
        12, SUITE_NAME, "uvlo_hysteresis", "UVLO with Hysteresis (9V/10.5V)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 013: Hot-swap inrush current limiter (eFuse, 72 MHz, IRFZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex013_hotswap_efuse() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
void TIM2_IRQHandler(void) { TIM2_SR = 0U; }

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    GPIOA_CRL = 0x00000033UL; /* PA0 = EFUSE_EN, PA1 = OC_LATCH */
    ADC1_CR2  = 1UL;

    uint32_t tripped = 0U;
    for (;;) {
        uint32_t isense = adc1_poll(0U); /* 0.5V/A => 3.0A is 1.5V (code 1861) */
        if (isense >= 1861U) {
            tripped = 1U;
        }
        GPIOA_ODR = tripped ? (1UL << 1) : (1UL << 0);
        for (volatile uint32_t i = 0U; i < 16U; i++) __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex013: Hot-swap eFuse with overcurrent latch (72MHz + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_oc] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_en d_oc] [v_en v_oc] d2a
R0 v_en 0 100k
R1 v_oc 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 12
Rsense v_in v_mid 0.1
B_gef g_ef_drv v_out V = 6 * (1 + tanh(4 * (V(v_en) - 1.65)))
Rg_ef g_ef_drv g_ef 10
M_ef v_mid g_ef v_out v_out IRFZ44N
Rload v_out 0 12

* Inject short-circuit fault at t=420us
Vinj v_inj 0 PWL(0 0  419u 0  420u 3.3  800u 3.3)
.model sw_flt SW(Ron=1.0 Roff=1Meg Vt=1.5 Vh=0.2)
Sflt v_out 0 v_inj 0 sw_flt

B_is v_is 0 V=max(0, min(3.3, abs(V(v_in, v_mid)) / 0.1 * 0.5))
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_en) v(v_oc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_en, v_oc = ys
        vo_pre = val_at(t, v_out, 250e-6)
        en_pre = val_at(t, v_en, 250e-6)
        vo_post = val_at(t, v_out, 650e-6)
        en_post = val_at(t, v_en, 650e-6)
        oc_post = val_at(t, v_oc, 650e-6)
        ok = (vo_pre > 10.5) and (en_pre > 3.0) and (vo_post < 0.2) and (en_post < 0.2) and (oc_post > 3.0)
        return ok, f"Pre={vo_pre:.1f}V(EN={en_pre:.1f}V), Post={vo_post:.2f}V(OC={oc_post:.1f}V)"

    return build_and_run(
        13, SUITE_NAME, "hotswap_efuse", "Hot-Swap eFuse Overcurrent Latch",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 014: UPS mains-failover + hardware BOR reset & clean reboot (72 MHz, TIM2, DMA1)
# ---------------------------------------------------------------------------
def ex014_ups_bor_recovery() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = SYS_ALIVE, PA1 = MAINS_LOSS */
    GPIOA_BSRR = (1UL << 0);

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kHz on HSI 8 MHz (8MHz / 8 / 10); avoids PLL re-lock stall across BOR */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 9U;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        uint32_t mains = g_adc_buf[0] & 0x0FFFU;
        if (mains < 2234U) { /* < 1.80V */
            GPIOA_BSRR = (1UL << 0) | (1UL << 1);
        } else {
            GPIOA_BSRR = (1UL << 0) | (1UL << 17);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex014: UPS mains-failover & hardware BOR recovery (72MHz TIM2 + DMA1 + vioarm_vdd)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alive d_loss] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_alive d_loss] [v_alive v_loss] d2a
R0 v_alive 0 100k
R1 v_loss 0 100k

{IRFZ44N_SPICE}
Vmains v_mains 0 PWL(0 2.5  115u 2.5  125u 1.0  420u 1.0  430u 2.5  600u 2.5)
Vvdd   v_vdd   0 PWL(0 3.3  210u 3.3  230u 1.2  340u 1.2  360u 3.3  600u 3.3)
Rc_vdd v_vdd v_cv 0.05
C_vdd  v_cv 0 10u
D_clamp 0 v_vdd dschottky

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_mains] v_m0 jit_adc0
a_vdd  [v_vdd]   v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_alive) v(v_loss)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_vdd, v_alive, v_loss = ys
        a_pre = val_at(t, v_alive, 80e-6)
        l_warn = val_at(t, v_loss, 170e-6)
        a_bor = val_at(t, v_alive, 290e-6)
        a_rec = val_at(t, v_alive, 520e-6)
        l_rec = val_at(t, v_loss, 520e-6)
        ok = (a_pre > 3.0) and (l_warn > 3.0) and (a_bor < 0.2) and (a_rec > 3.0) and (l_rec < 0.2)
        return ok, f"Norm={a_pre:.1f}V, Warn={l_warn:.1f}V, BOR={a_bor:.1f}V, Reboot={a_rec:.1f}V"

    return build_and_run(
        14, SUITE_NAME, "ups_bor_recovery", "UPS Failover + Hardware BOR Reboot",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 015: Flyback auxiliary bias voltage regulator (72 MHz, TIM2, DMA1, IRFZ44N)
# ---------------------------------------------------------------------------
def ex015_flyback_aux_bias() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_duty = 67U; /* ARR=159 */

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) {
            GPIOA_BSRR = (1UL << 0);
        } else {
            GPIOA_BSRR = (1UL << 16);
        }
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) && TIM2_CCR1 < TIM2_ARR) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = PRI_PWM, PA1 = BIAS_OK */
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 50 kHz (72MHz / 9 / 160) */
    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U;
    TIM2_CCR1  = 67U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U; /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 3102; /* 5.0V / 2 = 2.5V -> 3102 */
    int32_t integ = 67 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 2;
        if (integ < (15 << 8))  integ = (15 << 8);
        if (integ > (140 << 8)) integ = (140 << 8);
        int32_t duty = (integ >> 8) + (err / 32);
        if (duty < 10)  duty = 10;
        if (duty > 135) duty = 135;
        g_duty = (uint32_t)duty;
        TIM2_CCR1 = g_duty;

        if (fb >= 2650 && fb <= 3550) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex015: Flyback auxiliary bias regulator (72MHz TIM2 + DMA1 + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_ok] [v_pwm v_ok] d2a
Rp0 v_pwm 0 100k
Rp1 v_ok 0 100k

{IRFZ44N_SPICE}
* Isolated flyback secondary (Vin=24V, N=0.5 => 12Vpk switched by IRFZ44N)
Vsec_bus v_sec_bus 0 DC 12
B_gsec g_sec_drv v_sec V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_sec g_sec_drv g_sec 10
M_sec v_sec_bus g_sec v_sec v_sec IRFZ44N
Dsec v_sec v_d dschottky
Dfree 0 v_d dschottky
Rl_esr v_d v_la 0.08
Lsec v_la v_out 47u
Rc_esr v_out v_ca 0.05
Cout v_ca 0 22u IC=0
Rload v_out 0 20

* Isolated feedback divider (opto-coupler modeled ratio 1:2)
Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.2m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pwm) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pwm, v_ok = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        ok_hi = val_at(t, v_ok, 1.1e-3)
        ok = (4.2 <= vo <= 5.8) and (ok_hi > 3.0)
        return ok, f"Vaux={vo:.2f}V, ripple={rip:.2f}V, OK={ok_hi:.1f}V"

    return build_and_run(
        15, SUITE_NAME, "flyback_aux_bias", "Flyback Aux Bias Voltage Regulator",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 016: Dual-phase interleaved buck PWM controller (72 MHz, TIM2, 2x IRFZ44N)
# ---------------------------------------------------------------------------
def ex016_dual_phase_buck() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];
static volatile uint32_t g_duty = 67U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    uint32_t d = g_duty;
    uint32_t half = (TIM2_ARR + 1U) >> 1; /* 80 ticks = 180 deg */

    if (sr & 1U) {
        /* Start Phase A, trigger ADC1+DMA */
        if (d > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        /* Update Phase B turn-off if duty wrapped past half period */
        uint32_t phb_off = d - half;
        if (d <= half) GPIOA_BSRR = (1UL << 17);
        else if (phb_off > 0U) GPIOA_BSRR = (1UL << 1);
        return;
    }

    uint32_t cnt = TIM2_CNT;
    if (d < TIM2_ARR && cnt >= d && cnt < half) {
        GPIOA_BSRR = (1UL << 16);
    }
    if (cnt >= half) {
        uint32_t tb = cnt - half;
        if (tb < d) GPIOA_BSRR = (1UL << 1);
        else GPIOA_BSRR = (1UL << 17);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0=PH_A, PA1=PH_B (180 deg) */
    GPIOA_ODR = 0U;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U; /* 50 kHz per phase (100 kHz effective ripple!) */
    TIM2_CCR1  = 67U;
    TIM2_CCR2  = 80U;
    TIM2_CCMR1 = 0x00006060UL;
    TIM2_CCER  = 0x00000011UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 7U; /* UIE | CC1IE | CC2IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    const int32_t target = 3102; /* 5.0V / 2 = 2.50V */
    int32_t integ = 67 << 8;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = target - fb;
        integ += err / 2;
        if (integ < (10 << 8))  integ = (10 << 8);
        if (integ > (145 << 8)) integ = (145 << 8);
        int32_t duty = (integ >> 8) + (err / 32);
        if (duty < 5)   duty = 5;
        if (duty > 150) duty = 150;
        g_duty = (uint32_t)duty;
        TIM2_CCR1 = g_duty;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex016: Dual-phase interleaved buck 180deg (72MHz TIM2 + DMA1 + 2x IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pha d_phb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pha d_phb] [v_pha v_phb] d2a
Rp0 v_pha 0 100k
Rp1 v_phb 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 12

B_gA g_a_drv v_swA V = 6 * (1 + tanh(4 * (V(v_pha) - 1.65)))
Rg_A g_a_drv g_a 10
M_A v_in g_a v_swA v_swA IRFZ44N
DfreeA 0 v_swA dschottky
RlA v_swA v_la 0.08
LA v_la v_out 68u

B_gB g_b_drv v_swB V = 6 * (1 + tanh(4 * (V(v_phb) - 1.65)))
Rg_B g_b_drv g_b 10
M_B v_in g_b v_swB v_swB IRFZ44N
DfreeB 0 v_swB dschottky
RlB v_swB v_lb 0.08
LB v_lb v_out 68u

Rc_esr v_out v_ca 0.04
Cout v_ca 0 33u IC=0
Rload v_out 0 5

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.2m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_out) v(v_pha) v(v_phb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_out, v_pha, v_phb = ys
        vo = avg_in(t, v_out, 0.8e-3, 1.2e-3)
        rip = ptp_in(t, v_out, 0.8e-3, 1.2e-3)
        pa = ptp_in(t, v_pha, 0.8e-3, 1.2e-3)
        pb = ptp_in(t, v_phb, 0.8e-3, 1.2e-3)
        ok = (4.5 <= vo <= 5.5) and (rip < 0.35) and (pa > 2.5) and (pb > 2.5)
        return ok, f"Vout={vo:.2f}V, ripple={rip:.2f}V, PhA/B={pa:.1f}/{pb:.1f}V"

    return build_and_run(
        16, SUITE_NAME, "dual_phase_buck", "Dual-Phase Interleaved Buck (180deg)",
        c_code, netlist, 3, verify,
    )


# ---------------------------------------------------------------------------
# 017: Programmable bench PSU (DAC Vref -> 72MHz TIM2/DMA1 Buck IRFZ44N)
# ---------------------------------------------------------------------------
def ex017_prog_bench_psu() -> ExampleResult:
    c_code = STM32_72_DEFS + """\
static volatile uint16_t g_adc_buf[1];

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        if (TIM2_CCR1 > 0U) GPIOA_BSRR = (1UL << 0);
        else GPIOA_BSRR = (1UL << 16);
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
        return;
    }
    if ((sr & 2U) || (TIM2_CNT >= TIM2_CCR1)) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    sysclk_72mhz();

    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);
    GPIOA_CRL = 0x00000033UL; /* PA0=PWM, PA1=STEP2_FLAG */
    GPIOA_ODR = 0U;

    DAC_CR = (1UL << 0);
    uint32_t vref_code = 2048U; /* 1.65V -> Vout target = 3.30V */
    DAC_DHR12R1 = vref_code;

    dma1_ch1_init(g_adc_buf, 1U);
    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC   = 8U;
    TIM2_ARR   = 159U; /* 50 kHz */
    TIM2_CCR1  = 46U;  /* ~29% duty for 12V->3.3V */
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1U;
    TIM2_SR    = 0U;
    TIM2_DIER  = 3U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1U;

    int32_t integ = 46 << 8;
    uint32_t step2 = 0U;
    uint32_t iter = 0U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);

        iter++;
        if (!step2 && iter == 50U) { /* t = 1.0 ms */
            step2 = 1U;
            vref_code = 3102U; /* 2.50V -> Vout target = 5.00V */
            DAC_DHR12R1 = vref_code;
            GPIOA_BSRR = (1UL << 1);
            integ = 68 << 8;
        }
        int32_t fb  = (int32_t)(g_adc_buf[0] & 0x0FFFU);
        int32_t err = (int32_t)vref_code - fb;
        integ += err / 6;
        if (integ < (15 << 8))  integ = (15 << 8);
        if (integ > (110 << 8)) integ = (110 << 8);
        int32_t duty = (integ >> 8) + (err / 64);
        if (duty < 15)  duty = 15;
        if (duty > 110) duty = 110;
        TIM2_CCR1 = (uint32_t)duty;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""\
* Ex017: Programmable bench PSU (DAC Vref -> 72MHz TIM2/DMA1 Buck IRFZ44N)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_s2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_pwm d_s2] [v_pwm v_s2] d2a
Rp0 v_pwm 0 100k
Rp1 v_s2 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0
Rdac v_dac0 0 100k

{IRFZ44N_SPICE}
Vin v_in 0 DC 12
B_ghs g_hs_drv v_sw V = 6 * (1 + tanh(4 * (V(v_pwm) - 1.65)))
Rg_hs g_hs_drv g_hs 10
M_hs v_in g_hs v_sw v_sw IRFZ44N
Dfree 0 v_sw dschottky

Rl_esr v_sw v_la 0.08
L1 v_la v_out 47u
Rc_esr v_out v_ca 0.04
Cout v_ca 0 22u IC=0
Rload v_out 0 10

Rfb1 v_out v_fb 10k
Rfb2 v_fb 0 10k
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 1u 1.8m 0 1u uic
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_out) v(v_s2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dac0, v_out, v_s2 = ys
        d1 = val_at(t, v_dac0, 700e-6)
        d2 = val_at(t, v_dac0, 1600e-6)
        v1 = avg_in(t, v_out, 650e-6, 950e-6)
        v2 = avg_in(t, v_out, 1450e-6, 1750e-6)
        ok = (1.50 <= d1 <= 1.80) and (2.35 <= d2 <= 2.65) and (2.9 <= v1 <= 3.7) and (4.5 <= v2 <= 5.5) and (v2 > v1 + 1.2)
        return ok, f"DAC={d1:.2f}->{d2:.2f}V, Vout={v1:.2f}->{v2:.2f}V"

    return build_and_run(
        17, SUITE_NAME, "prog_bench_psu", "Programmable Bench PSU (DAC->Buck)",
        c_code, netlist, 3, verify,
    )


RUNNERS = [
    ex001_buck_12v_5v,
    ex002_buck_24v_3v3,
    ex003_boost_5v_12v,
    ex004_boost_3v3_9v,
    ex005_inv_buck_boost_mon,
    ex006_solar_pv_mppt,
    ex007_liion_cc_cv,
    ex008_supercap_precharge,
    ex009_ldo_soft_start_pg,
    ex010_dual_rail_seq,
    ex011_ovp_crowbar,
    ex012_uvlo_hysteresis,
    ex013_hotswap_efuse,
    ex014_ups_bor_recovery,
    ex015_flyback_aux_bias,
    ex016_dual_phase_buck,
    ex017_prog_bench_psu,
]

if __name__ == "__main__":
    res = run_suite(SUITE_NAME, RUNNERS)
    sys.exit(0 if all(r.passed for r in res) else 1)
