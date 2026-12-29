#!/usr/bin/env python3
"""Suite 3 (Examples 035-051): Sensors, Thermal Control & Industrial Instrumentation.

17 CubeIDE 0x0800_0000 .HEX + VioMATRIXC SPICE co-simulation examples.
"""
from __future__ import annotations

import sys
from pathlib import Path

from common_harness import ExampleResult, avg_in, build_and_run, run_suite, val_at

SUITE = "suite_03_sensors_thermal"

# Shared minimal CMSIS-like definitions for standalone IRQ/DMA vector-table firmware
_STM32_IRQ_DEFS = r"""#include <stdint.h>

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
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)
#define GPIOB_CRL    REG32(0x40010C00UL)
#define GPIOB_IDR    REG32(0x40010C08UL)

/* EXTI (0x40010400) */
#define EXTI_IMR     REG32(0x40010400UL)
#define EXTI_RTSR    REG32(0x40010408UL)
#define EXTI_PR      REG32(0x40010414UL)

/* TIM2 (0x40000000) */
#define TIM2_CR1     REG32(0x40000000UL)
#define TIM2_DIER    REG32(0x4000000CUL)
#define TIM2_SR      REG32(0x40000010UL)
#define TIM2_EGR     REG32(0x40000014UL)
#define TIM2_CCMR1   REG32(0x40000018UL)
#define TIM2_CCER    REG32(0x40000020UL)
#define TIM2_PSC     REG32(0x40000028UL)
#define TIM2_ARR     REG32(0x4000002CUL)
#define TIM2_CCR1    REG32(0x40000034UL)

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
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

static inline void init_data_bss(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}
"""

_VEC_TABLE_TIM2 = r"""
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
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }
"""

_VEC_TABLE_EXTI0_TIM2 = r"""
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
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)EXTI0_IRQHandler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }
"""


# ---------------------------------------------------------------------------
# 035: NTC thermistor Wheatstone bridge + TIM2/WFI + 2N2222 fan driver
# ---------------------------------------------------------------------------
def ex035_ntc_fan_hyst() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_sample_ready = 0U;
static volatile uint32_t g_last_adc = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | 1UL; /* SWSTART | ADON */
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_last_adc = ADC1_DR & 0x0FFFU;
    g_sample_ready = 1U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = FAN (BJT base), PA1 = OVERTEMP */
    GPIOA_ODR = 0U;

    ADC1_SQR3 = 0U;
    ADC1_CR2 = 1UL; /* ADON */

    /* TIM2 @ 100 kSa/s (10 us): 8 MHz / 8 = 1 MHz, ARR = 9 */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t buf[4] = { 0U, 0U, 0U, 0U };
    uint32_t idx = 0U;
    uint32_t fan_on = 0U;

    for (;;) {
        while (!g_sample_ready) {
            __asm__ volatile("wfi");
        }
        g_sample_ready = 0U;
        buf[idx & 3U] = g_last_adc;
        idx++;
        uint32_t code = (buf[0] + buf[1] + buf[2] + buf[3]) >> 2;

        if (!fan_on && code > 2234U) {        /* > 1.80 V */
            fan_on = 1U;
        } else if (fan_on && code < 1613U) {  /* < 1.30 V */
            fan_on = 0U;
        }
        uint32_t ot = (code > 3040U) ? 1U : 0U; /* > 2.45 V */
        GPIOA_ODR = (fan_on << 0) | (ot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex035: NTC Wheatstone Bridge + TIM2/WFI + 2N2222 Low-Side Fan Driver
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_fan d_ot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fan d_ot] [v_fan_g v_ot] d2a
Rgf v_fan_g 0 100k
Rot v_ot 0 100k

* Temperature sweep: 25C -> 85C -> 25C driving NTC thermistor (Beta=3950, R25=10k)
Vtemp v_tc 0 PWL(0 25  100u 25  450u 85  550u 85  900u 25  1m 25)
Vexc v_exc 0 DC 3.3
R_ref1 v_exc v_a 10k
R_ref2 v_a 0 10k
R_top  v_exc v_b 10k
B_ntc  v_b 0 I=V(v_b)/(10000.0 * exp(3950.0*(1.0/(V(v_tc)+273.15) - 1.0/298.15)))

* Differential instrumentation amp (G=2.15, offset +0.8V) + RC anti-aliasing filter
B_ina v_ntc 0 V=max(0, min(3.28, 0.8 + 2.15 * (V(v_a) - V(v_b))))
Rfilt v_ntc v_ntc_f 1k
Cfilt v_ntc_f 0 4.7n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc_f] v_ntc_m jit_adc0
Rm0 v_ntc_m 0 1Meg

* Real 2N2222 NPN low-side fan driver (12 V inductive fan coil + flyback diode)
.model Q2N2222 NPN(Is=14.34f Xti=3 Eg=1.11 Vaf=74.03 Bf=255.9 Ne=1.307 Ise=14.34f Ikf=.2847 Xtb=1.5 Br=6.092 Nc=2 Isc=0 Ikr=0 Rc=1 Cjc=7.306p Mjc=.3416 Vjc=.75 Fc=.5 Cje=22.01p Mje=.377 Vje=.75 Tr=46.91n Tf=411.1p Itf=.6 Vtf=1.7 Xtf=3 Rb=10)
V12 v_12 0 DC 12
Lfan v_12 v_fn 200u
Rfan v_fn v_fd 120
Dfly v_fd v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
Rb_fan v_fan_g v_base 1k
Qfan v_fd v_base 0 Q2N2222

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ntc_f) v(v_fan_g) v(v_ot) v(v_fd)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_ntc, v_fan, v_ot, v_fd = ys
        c_fan = val_at(t, v_fan, 80e-6)
        c_fd = val_at(t, v_fd, 80e-6)
        h_fan = val_at(t, v_fan, 500e-6)
        h_ot = val_at(t, v_ot, 500e-6)
        h_fd = val_at(t, v_fd, 500e-6)
        hys_fan = val_at(t, v_fan, 650e-6)
        end_fan = val_at(t, v_fan, 960e-6)
        ok = (
            (c_fan < 0.2 and c_fd > 11.0)
            and (h_fan > 3.0 and h_ot > 3.0 and h_fd < 1.0)
            and (hys_fan > 3.0)
            and (end_fan < 0.2)
        )
        return ok, f"Cool={c_fan:.1f}V/Vc={c_fd:.1f}V Hot={h_fan:.1f}V/OT={h_ot:.1f}V/Vc={h_fd:.2f}V Hyst={hys_fan:.1f}V End={end_fan:.1f}V"

    return build_and_run(35, SUITE, "ntc_fan_hyst", "NTC Bridge + TIM2 + 2N2222 Fan", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 036: Closed-loop PI thermal heater (TIM2 PWM IRQ + 2N2222 + 3-stage RC)
# ---------------------------------------------------------------------------
def ex036_pi_thermal_heater() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_frame_tick = 0U;

void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0U;
    if (sr & 1U) {
        /* UIF: start of PWM period -> PA0=1 and trigger ADC1 CH0 */
        GPIOA_BSRR = (1UL << 0);
        ADC1_CR2 = (1UL << 22) | 1UL;
        g_frame_tick = 1U;
    } else if (sr & 2U) {
        /* CC1IF: duty compare match -> PA0=0 */
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);  /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29); /* TIM2 + DAC */
    GPIOA_CRL = 0x00000033UL;                /* PA0 = TIM2 PWM heater, PA1 = SP_HIGH */
    GPIOA_ODR = 0U;

    DAC_CR = (1UL << 0);
    DAC_DHR12R1 = 1365U; /* 1.10 V initial setpoint */

    ADC1_SQR3 = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 PWM @ ~15.6 kHz (64 us period): 8 MHz / 8 = 1 MHz, ARR = 63 */
    TIM2_PSC = 7U;
    TIM2_ARR = 63U;
    TIM2_CCR1 = 16U;
    TIM2_CCMR1 = 0x60U; /* OC1M = PWM1 */
    TIM2_CCER = 1U;     /* CC1E */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 3U;     /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    int32_t integ = 16 << 8;
    int32_t last_sp = 1365;
    uint32_t frame = 0U;

    for (;;) {
        while (!g_frame_tick) {
            __asm__ volatile("wfi");
        }
        g_frame_tick = 0U;

        uint32_t hi = (frame >= 24U) ? 1U : 0U;
        int32_t sp = hi ? 2606 : 1365; /* 2.10 V vs 1.10 V */
        if (sp != last_sp) {
            DAC_DHR12R1 = (uint32_t)sp;
            last_sp = sp;
        }
        GPIOA_BSRR = hi ? (1UL << 1) : (1UL << 17);

        while ((ADC1_SR & (1UL << 1)) == 0U) {}
        int32_t meas = (int32_t)(ADC1_DR & 0x0FFFU);
        int32_t err = sp - meas;

        integ += err;
        if (integ < 0) integ = 0;
        if (integ > (62 << 8)) integ = (62 << 8);

        int32_t duty = (err >> 5) + (integ >> 8);
        if (duty < 1) duty = 1;
        if (duty > 62) duty = 62;
        TIM2_CCR1 = (uint32_t)duty;
        frame++;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex036: Closed-Loop PI Thermal Heater (TIM2 PWM IRQ + 2N2222 + 3-Stage RC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_pwm d_hi] [v_pwm v_hi] d2a
Rhi v_hi 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_sp jit_dac0
Rsp v_sp 0 100k

* Real 2N2222 NPN emitter-follower heater driver powered from 3.9 V rail (offsets Vbe drop)
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
Vhtr v_htr 0 DC 3.95
Rb_h v_pwm v_hb 470
Qhtr v_htr v_hb v_heat Q2N2222
Re_h v_heat 0 1k

* 3-stage RC thermal network (heater die -> heatsink -> sensor mass)
Rth1 v_heat v_t1 1.5k
Cth1 v_t1 0 8n
Rth2 v_t1 v_t2 2.0k
Cth2 v_t2 0 8n
Rth3 v_t2 v_temp 2.5k
Cth3 v_temp 0 8n
Ramb v_temp 0 47k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_tm jit_adc0
Rm0 v_tm 0 1Meg

.tran 2u 3.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_temp) v(v_hi)
quit
.endc
.end
"""

    def verify(t, ys):
        v_sp, v_temp, _v_hi = ys
        sp1 = avg_in(t, v_sp, 1.0e-3, 1.4e-3)
        y1 = avg_in(t, v_temp, 1.0e-3, 1.4e-3)
        sp2 = avg_in(t, v_sp, 2.8e-3, 3.4e-3)
        y2 = avg_in(t, v_temp, 2.8e-3, 3.4e-3)
        ok = (abs(y1 - sp1) < 0.14) and (abs(y2 - sp2) < 0.14) and (sp2 > sp1 + 0.8)
        return ok, f"SP1={sp1:.2f}V->Y1={y1:.2f}V SP2={sp2:.2f}V->Y2={y2:.2f}V"

    return build_and_run(36, SUITE, "pi_thermal_heater", "PI Heater (TIM2 PWM + 2N2222 + 3RC)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 037: RTD PT100 Wheatstone bridge + DMA1_CH1 8-sample boxcar noise filter
# ---------------------------------------------------------------------------
def ex037_rtd_pt100_bridge() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 8U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> hardware DMA1_CH1 circularly writes g_dma_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = WARM, PA1 = HOT */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL; /* DMA | ADON */

    /* TIM2 @ 100 kSa/s (10 us): 8-sample DMA window = 80 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 3; /* 8-sample boxcar average */
        uint32_t warm = (code > 1117U) ? 1U : 0U; /* > 0.90 V */
        uint32_t hot  = (code > 2110U) ? 1U : 0U; /* > 1.70 V */
        GPIOA_ODR = (warm << 0) | (hot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex037: RTD PT100 Wheatstone Bridge + EMI + 2-Pole AA + DMA1 8x Oversample
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_warm d_hot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_warm d_hot] [v_warm v_hot] d2a
R1o v_warm 0 100k
R2o v_hot 0 100k

* Wheatstone bridge excited at 3.3V: PT100 = 100 + 0.385 * T(degC)
Vexc v_exc 0 DC 3.3
R1 v_exc v_a 1k
R2 v_a 0 100
R3 v_exc v_b 1k
Vtemp v_tc 0 PWL(0 0  150u 0  400u 100  560u 100  800u 200  1m 200)
B_rtd v_b 0 I=V(v_b)/(100.0 + 0.385 * V(v_tc))

* Injected 50 kHz differential EMI tone + instrumentation diff-amp (G=12)
Vemi v_emi 0 SIN(0 0.14 50k)
B_amp v_amp_raw 0 V=max(0, min(3.25, 12.0 * (V(v_b) - V(v_a)) + V(v_emi)))

* 2-pole RC anti-aliasing filter (fc ~ 24 kHz)
Raa1 v_amp_raw v_aa1 1k
Caa1 v_aa1 0 4.7n
Raa2 v_aa1 v_amp 1k
Caa2 v_amp 0 4.7n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_amp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_amp) v(v_warm) v(v_hot)
quit
.endc
.end
"""

    def verify(t, ys):
        v_amp, v_warm, v_hot = ys
        a0 = val_at(t, v_amp, 100e-6)
        w0, h0 = val_at(t, v_warm, 100e-6), val_at(t, v_hot, 100e-6)
        w1, h1 = val_at(t, v_warm, 540e-6), val_at(t, v_hot, 540e-6)
        w2, h2 = val_at(t, v_warm, 960e-6), val_at(t, v_hot, 960e-6)
        ok = (w0 < 0.2 and h0 < 0.2) and (w1 > 3.0 and h1 < 0.2) and (w2 > 3.0 and h2 > 3.0)
        return ok, f"0C({a0:.2f}V):W={w0:.1f}/H={h0:.1f} 100C:W={w1:.1f}/H={h1:.1f} 200C:W={w2:.1f}/H={h2:.1f}"

    return build_and_run(37, SUITE, "rtd_pt100_bridge", "RTD PT100 + EMI + DMA1 8x Avg", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 038: Type-K thermocouple + CJC (TIM2 IRQ, ADC0+ADC1, RC AA + Schottky)
# ---------------------------------------------------------------------------
def ex038_thermocouple_cjc() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_tc = 0U;
static volatile uint32_t g_cj = 0U;
static volatile uint32_t g_mux = 0U;
static volatile uint32_t g_ready = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t ch = g_mux;
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    uint32_t val = ADC1_DR & 0x0FFFU;
    if (ch == 0U) {
        g_tc = val;
        g_mux = 1U;
    } else {
        g_cj = val;
        g_mux = 0U;
        g_ready = 1U;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000033UL; /* PA0 = ALARM, PA1 = CJC_HIGH */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t tc_b[4] = { 0U, 0U, 0U, 0U };
    uint32_t cj_b[4] = { 0U, 0U, 0U, 0U };
    uint32_t idx = 0U;

    for (;;) {
        while (!g_ready) {
            __asm__ volatile("wfi");
        }
        g_ready = 0U;
        tc_b[idx & 3U] = g_tc;
        cj_b[idx & 3U] = g_cj;
        idx++;
        uint32_t tc = (tc_b[0] + tc_b[1] + tc_b[2] + tc_b[3]) >> 2;
        uint32_t cj = (cj_b[0] + cj_b[1] + cj_b[2] + cj_b[3]) >> 2;
        uint32_t total = tc + cj;
        uint32_t alarm = (total > 2110U) ? 1U : 0U; /* > 1.70 V equiv (170 C) */
        uint32_t cj_hi = (cj > 558U) ? 1U : 0U;     /* > 0.45 V (45 C) */
        GPIOA_ODR = (alarm << 0) | (cj_hi << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex038: Type-K Thermocouple (41uV/C * G244) + CJC + TIM2/WFI + Schottky Clamp
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alm d_cjh] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm d_cjh] [v_alm v_cjh] d2a
R1o v_alm 0 100k
R2o v_cjh 0 100k

* Type-K thermocouple: 41uV/C Seebeck * dT=125C -> 5.125mV -> G=244 INA -> 1.25V
Vdt v_dt 0 DC 125
B_tc_ina v_tc_raw 0 V=max(0, min(3.28, 244.0 * 41e-6 * V(v_dt)))
Raa0 v_tc_raw v_tc 1k
Caa0 v_tc 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_tc v_3v3 d_sch
D_lo 0 v_tc d_sch

* Cold-junction sensor: 10mV/C (25C=0.25V -> 60C=0.60V) + RC anti-aliasing filter
Vcj v_cj_raw 0 PWL(0 0.25  250u 0.25  350u 0.60  800u 0.60)
Raa1 v_cj_raw v_cj 1k
Caa1 v_cj 0 4.7n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_tc] v_m0 jit_adc0
a_adc1 [v_cj] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cj) v(v_alm) v(v_cjh)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_cj, v_alm, v_cjh = ys
        a_pre, c_pre = val_at(t, v_alm, 180e-6), val_at(t, v_cjh, 180e-6)
        a_post, c_post = val_at(t, v_alm, 650e-6), val_at(t, v_cjh, 650e-6)
        ok = (a_pre < 0.2 and c_pre < 0.2) and (a_post > 3.0 and c_post > 3.0)
        return ok, f"CJ=0.25V:Alm={a_pre:.1f}V CJ=0.60V:Alm={a_post:.1f}V/CJH={c_post:.1f}V"

    return build_and_run(38, SUITE, "thermocouple_cjc", "Type-K TC + CJC + TIM2/WFI", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 039: 3-ch industrial sensor window comparator (TIM2/WFI + AA + Clamp + BJT)
# ---------------------------------------------------------------------------
def ex039_3ch_window_comp() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_ch[3];
static volatile uint32_t g_mux = 0U;
static volatile uint32_t g_scan_ready = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t ch = g_mux;
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_ch[ch] = ADC1_DR & 0x0FFFU;
    ch++;
    if (ch >= 3U) {
        ch = 0U;
        g_scan_ready = 1U;
    }
    g_mux = ch;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000333UL;               /* PA0=OK, PA1=FAULT, PA2=BUZZ */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us per channel -> 30 us full 3-ch scan) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while (!g_scan_ready) {
            __asm__ volatile("wfi");
        }
        g_scan_ready = 0U;
        uint32_t bus  = g_ch[0];
        uint32_t loop = g_ch[1];
        uint32_t temp = g_ch[2];

        uint32_t ok0 = (bus >= 2110U && bus <= 2854U) ? 1U : 0U;
        uint32_t ok1 = (loop >= 745U && loop <= 3723U) ? 1U : 0U;
        uint32_t ok2 = (temp < 2730U) ? 1U : 0U;

        uint32_t all_ok = ok0 & ok1 & ok2;
        uint32_t flt = all_ok ^ 1U;
        GPIOA_ODR = (all_ok << 0) | (flt << 1) | (flt << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex039: 3-Ch Window Comparator (TIM2/WFI + RC AA + Schottky Clamps + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_ok d_flt d_buz] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_flt d_buz] [v_ok v_flt v_buz] d2a
R1o v_ok 0 100k
R2o v_flt 0 100k
R3o v_buz 0 100k

* 24V bus divider (11k/1k -> 2.0V nominal) + RC AA filter
V24 v_24 0 DC 24
Rtop v_24 v_ch0_r 11k
Rbot v_ch0_r 0 1k
Raa0 v_ch0_r v_ch0 470
Caa0 v_ch0 0 4.7n

* 4-20mA loop across 150 Ohm (12mA = 1.8V) + RC AA filter
Iloop 0 v_ch1_r DC 12m
Rloop v_ch1_r 0 150
Raa1 v_ch1_r v_ch1 470
Caa1 v_ch1 0 4.7n

* Temp channel ramps from 1.2V (OK) to 2.7V (FAULT) + RC AA + Schottky clamp
Vtemp v_ch2_r 0 PWL(0 1.2  200u 1.2  300u 2.7  600u 2.7)
Raa2 v_ch2_r v_ch2 470
Caa2 v_ch2 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D0_hi v_ch0 v_3v3 d_sch
D0_lo 0 v_ch0 d_sch
D2_hi v_ch2 v_3v3 d_sch
D2_lo 0 v_ch2 d_sch

* 2N2222 NPN buzzer driver on PA2
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
V5 v_5 0 DC 5.0
Rbuz v_5 v_bc 100
Rb_b v_buz v_bb 1k
Qbuz v_bc v_bb 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_ch0] v_m0 jit_adc0
a_adc1 [v_ch1] v_m1 jit_adc1
a_adc2 [v_ch2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ch2) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_t, v_ok, v_flt = ys
        ok0, flt0 = val_at(t, v_ok, 120e-6), val_at(t, v_flt, 120e-6)
        ok1, flt1 = val_at(t, v_ok, 500e-6), val_at(t, v_flt, 500e-6)
        ok = (ok0 > 3.0 and flt0 < 0.2) and (ok1 < 0.2 and flt1 > 3.0)
        return ok, f"Pre:OK={ok0:.1f}/FLT={flt0:.1f} Post:OK={ok1:.1f}/FLT={flt1:.1f}"

    return build_and_run(39, SUITE, "3ch_window_comp", "3-Ch Window Comp (TIM2/WFI + AA)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 040: 4-20mA current loop (TIM2 + DMA1_CH1 4x avg + RC AA + Schottky clamp)
# ---------------------------------------------------------------------------
def ex040_4_20ma_loop() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000333UL;               /* PA0=OPEN, PA1=SHORT, PA2=OK */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us): 4-sample DMA window = 40 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        /* 120 Ohm sense: 3.5mA=0.42V (521), 21mA=2.52V (3127) */
        uint32_t code = sum >> 2;
        uint32_t open_f  = (code < 521U)  ? 1U : 0U;
        uint32_t short_f = (code > 3127U) ? 1U : 0U;
        uint32_t ok_f    = (!open_f && !short_f) ? 1U : 0U;
        GPIOA_ODR = (open_f << 0) | (short_f << 1) | (ok_f << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex040: 4-20mA Loop Receiver (TIM2 + DMA1 4x Avg + RC AA + Schottky Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_opn d_sht d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_opn d_sht d_ok] [v_opn v_sht v_ok] d2a
R1o v_opn 0 100k
R2o v_sht 0 100k
R3o v_ok 0 100k

* Current loop: 2mA (open) -> 12mA (normal) -> 24mA (short surge) across 120 Ohm shunt
Iloop 0 v_shunt PWL(0 2m  200u 2m  220u 12m  500u 12m  520u 24m  800u 24m)
Rsense v_shunt 0 120
Raa v_shunt v_loop 47
Caa v_loop 0 22n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_loop v_3v3 d_sch
D_lo 0 v_loop d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_loop] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_loop) v(v_opn) v(v_sht) v(v_ok)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_l, v_opn, v_sht, v_ok = ys
        o1, s1, k1 = val_at(t, v_opn, 140e-6), val_at(t, v_sht, 140e-6), val_at(t, v_ok, 140e-6)
        o2, s2, k2 = val_at(t, v_opn, 420e-6), val_at(t, v_sht, 420e-6), val_at(t, v_ok, 420e-6)
        o3, s3, k3 = val_at(t, v_opn, 720e-6), val_at(t, v_sht, 720e-6), val_at(t, v_ok, 720e-6)
        ok = (
            (o1 > 3.0 and s1 < 0.2 and k1 < 0.2)
            and (o2 < 0.2 and s2 < 0.2 and k2 > 3.0)
            and (o3 < 0.2 and s3 > 3.0 and k3 < 0.2)
        )
        return ok, f"2mA:OPN={o1:.1f} 12mA:OK={k2:.1f} 24mA:SHT={s3:.1f}"

    return build_and_run(40, SUITE, "4_20ma_loop", "4-20mA Loop (DMA1 + Clamp)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 041: Strain-gauge Wheatstone bridge + EXTI0 hardware tare + TIM2/DMA1
# ---------------------------------------------------------------------------
def ex041_load_cell_tare() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];
static volatile uint32_t g_tare_req = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    g_tare_req = 1U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);                              /* DMA1 */
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 9);    /* AFIO + GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);                              /* TIM2 */
    /* PA0 = TARE input (EXTI0, 0x4), PA1 = LOAD, PA2 = OVERLOAD */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = 0U;

    EXTI_RTSR = 1U;
    EXTI_IMR  = 1U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t tare = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 2;
        if (g_tare_req) {
            g_tare_req = 0U;
            tare = code;
        }
        uint32_t net = (code > tare) ? (code - tare) : 0U;
        uint32_t load = (net > 400U)  ? 1U : 0U;  /* > 0.32 V net */
        uint32_t ovld = (net > 1800U) ? 1U : 0U;  /* > 1.45 V net */
        GPIOA_ODR = (load << 1) | (ovld << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex041: Strain-Gauge Wheatstone Bridge + EXTI0 Hardware Tare + TIM2/DMA1
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vtare v_tare 0 PWL(0 0  70u 0  80u 3.3  120u 3.3  130u 0  900u 0)
a_in [v_tare] [d_tare] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_tare] [d_load d_ovld] null mcu
a_out [d_load d_ovld] [v_load v_ovld] d2a
R1o v_load 0 100k
R2o v_ovld 0 100k

* Full 350 Ohm Wheatstone strain-gauge bridge driven by force (0 -> load -> overload)
Vexc v_exc 0 DC 5.0
R_b1 v_exc v_a 350
R_b2 v_a 0 350
R_b3 v_exc v_b 350
Vdr v_dr 0 PWL(0 0  250u 0  300u 1.26  550u 1.26  600u 2.66  900u 2.66)
B_sg v_b 0 I=V(v_b)/(350.0 + V(v_dr))

* Instrumentation diff-amp (G=200, offset +0.60V dead-load tare) + RC AA filter
B_ina v_lc_raw 0 V=max(0, min(3.28, 0.60 + 200.0 * (V(v_b) - V(v_a))))
Raa v_lc_raw v_lc 1k
Caa v_lc 0 4.7n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lc) v(v_load) v(v_ovld)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_lc, v_load, v_ovld = ys
        l0, o0 = val_at(t, v_load, 200e-6), val_at(t, v_ovld, 200e-6)
        l1, o1 = val_at(t, v_load, 450e-6), val_at(t, v_ovld, 450e-6)
        l2, o2 = val_at(t, v_load, 780e-6), val_at(t, v_ovld, 780e-6)
        ok = (l0 < 0.2 and o0 < 0.2) and (l1 > 3.0 and o1 < 0.2) and (l2 > 3.0 and o2 > 3.0)
        return ok, f"Tare:L={l0:.1f}/O={o0:.1f} Load:L={l1:.1f}/O={o1:.1f} Ovld:L={l2:.1f}/O={o2:.1f}"

    return build_and_run(41, SUITE, "load_cell_tare", "Load Cell Bridge + EXTI0 + DMA1", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 042: LDR ambient light controller (TIM2 + DMA1_CH1 4x avg + AA + 2N2222)
# ---------------------------------------------------------------------------
def ex042_ldr_streetlamp() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = LAMP_ON, PA1 = LAMP_FULL */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us): 4-sample DMA window = 40 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 2;
        uint32_t on   = (code < 2482U) ? 1U : 0U; /* < 2.00 V (twilight/dark) */
        uint32_t full = (code < 1241U) ? 1U : 0U; /* < 1.00 V (dark) */
        GPIOA_ODR = (on << 0) | (full << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex042: LDR Streetlamp (TIM2 + DMA1 4x Avg + RC AA + 2N2222 LED Driver)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_on d_full] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_on d_full] [v_on v_full] d2a
R1o v_on 0 100k
R2o v_full 0 100k

* LDR resistive divider (bright 2.7k -> twilight 12k -> dark 56k vs R_load=10k)
V3v3 v_3v3 0 DC 3.3
Vrldr v_rldr 0 PWL(0 2.7k  200u 2.7k  250u 12k  500u 12k  550u 56k  800u 56k)
B_ldr v_3v3 v_lux_r I=(V(v_3v3) - V(v_lux_r)) / V(v_rldr)
R_ld v_lux_r 0 10k
Raa v_lux_r v_lux 470
Caa v_lux 0 4.7n
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_lux v_3v3 d_sch
D_lo 0 v_lux d_sch

* 2N2222 NPN low-side streetlamp driver on PA0
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
V12 v_12 0 DC 12
Rlamp v_12 v_lc 120
Rb_l v_on v_lb 1k
Qlamp v_lc v_lb 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_on) v(v_full)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_lux, v_on, v_full = ys
        on0, f0 = val_at(t, v_on, 120e-6), val_at(t, v_full, 120e-6)
        on1, f1 = val_at(t, v_on, 400e-6), val_at(t, v_full, 400e-6)
        on2, f2 = val_at(t, v_on, 700e-6), val_at(t, v_full, 700e-6)
        ok = (on0 < 0.2 and f0 < 0.2) and (on1 > 3.0 and f1 < 0.2) and (on2 > 3.0 and f2 > 3.0)
        return ok, f"Day:ON={on0:.1f}/F={f0:.1f} Dim:ON={on1:.1f}/F={f1:.1f} Night:ON={on2:.1f}/F={f2:.1f}"

    return build_and_run(42, SUITE, "ldr_streetlamp", "LDR Streetlamp (DMA1 + 2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 043: PIR motion sensor (TIM2/WFI retriggerable timer + AA + Clamp + 2N2222)
# ---------------------------------------------------------------------------
def ex043_pir_occupancy() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_sample_ready = 0U;
static volatile uint32_t g_last_adc = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_last_adc = ADC1_DR & 0x0FFFU;
    g_sample_ready = 1U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = OCCUPIED, PA1 = MOTION_RAW */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us per tick) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t timer = 0U;
    for (;;) {
        while (!g_sample_ready) {
            __asm__ volatile("wfi");
        }
        g_sample_ready = 0U;
        uint32_t code = g_last_adc;
        uint32_t mot = (code > 2606U) ? 1U : 0U; /* > 2.10 V */
        if (mot) {
            timer = 40U; /* 400 us hardware-timed hold */
        } else if (timer > 0U) {
            timer--;
        }
        uint32_t occ = (timer > 0U) ? 1U : 0U;
        GPIOA_ODR = (occ << 0) | (mot << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex043: PIR Motion Sensor (TIM2/WFI + RC AA + Schottky Clamp + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_occ d_mot] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_occ d_mot] [v_occ v_mot] d2a
R1o v_occ 0 100k
R2o v_mot 0 100k

* PIR signal: baseline 1.65V, motion pulse 100..160u + RC AA + Schottky clamp
Vpir v_pir_r 0 PWL(0 1.65  95u 1.65  100u 2.7  160u 2.7  165u 1.65  1.2m 1.65)
Raa v_pir_r v_pir 470
Caa v_pir 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_pir v_3v3 d_sch
D_lo 0 v_pir d_sch

* 2N2222 NPN occupancy relay driver on PA0
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
V5 v_5 0 DC 5.0
Rrly v_5 v_rc 100
Rb_r v_occ v_rb 1k
Qrly v_rc v_rb 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pir] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pir) v(v_occ) v(v_mot)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_pir, v_occ, v_mot = ys
        o_pre = val_at(t, v_occ, 50e-6)
        m_hi = val_at(t, v_mot, 130e-6)
        o_hold = val_at(t, v_occ, 220e-6)
        o_end = val_at(t, v_occ, 1.15e-3)
        ok = (o_pre < 0.2) and (m_hi > 3.0) and (o_hold > 3.0) and (o_end < 0.2)
        return ok, f"Pre={o_pre:.1f}V Mot={m_hi:.1f}V Hold={o_hold:.1f}V Expired={o_end:.1f}V"

    return build_and_run(43, SUITE, "pir_occupancy", "PIR Occupancy (TIM2/WFI + BJT)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 044: Hall-effect magnetic pulse detector (TIM2/WFI + RC AA + Schottky)
# ---------------------------------------------------------------------------
def ex044_hall_speed_ok() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_sample_ready = 0U;
static volatile uint32_t g_last_adc = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_last_adc = ADC1_DR & 0x0FFFU;
    g_sample_ready = 1U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = PULSE_OUT, PA1 = SPEED_OK */
    GPIOA_ODR = 0U;
    ADC1_SQR3 = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t hi = 0U;
    uint32_t count = 0U;
    for (;;) {
        while (!g_sample_ready) {
            __asm__ volatile("wfi");
        }
        g_sample_ready = 0U;
        uint32_t code = g_last_adc;
        if (!hi && code > 2482U) {        /* > 2.0 V */
            hi = 1U;
            count++;
        } else if (hi && code < 1241U) {  /* < 1.0 V */
            hi = 0U;
        }
        uint32_t spd_ok = (count >= 3U) ? 1U : 0U;
        GPIOA_ODR = (hi << 0) | (spd_ok << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex044: Hall-Effect Pulse Detector (TIM2/WFI + RC AA + Schottky Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pls d_spd] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pls d_spd] [v_pls v_spd] d2a
R1o v_pls 0 100k
R2o v_spd 0 100k

* Hall sensor pulses: 0.3V low, 2.9V high, 4 pulses over 800u + RC AA + clamp
Vhall v_hall_r 0 PULSE(0.3 2.9 100u 5u 5u 60u 160u)
Raa v_hall_r v_hall 470
Caa v_hall 0 2.2n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_hall v_3v3 d_sch
D_lo 0 v_hall d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_hall] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_hall) v(v_pls) v(v_spd)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_hall, v_pls, v_spd = ys
        spd_early = val_at(t, v_spd, 140e-6)
        pls_hi = val_at(t, v_pls, 130e-6)
        spd_late = val_at(t, v_spd, 650e-6)
        ok = (spd_early < 0.2) and (pls_hi > 3.0) and (spd_late > 3.0)
        return ok, f"Pulse1:SPD={spd_early:.1f}V/PLS={pls_hi:.1f}V After3+:SPD={spd_late:.1f}V"

    return build_and_run(44, SUITE, "hall_speed_ok", "Hall Pulse (TIM2/WFI + Clamp)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 045: Capacitive soil moisture valve (TIM2 + DMA1_CH1 + Clamp + 2N2222)
# ---------------------------------------------------------------------------
def ex045_soil_moisture() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0 = VALVE_EN, PA1 = DRY_WARN */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us): 4-sample DMA window = 40 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t valve = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 2;
        if (!valve && code > 2730U) {       /* dry > 2.20 V */
            valve = 1U;
        } else if (valve && code < 1489U) { /* wet < 1.20 V */
            valve = 0U;
        }
        uint32_t warn = (code > 2234U) ? 1U : 0U; /* > 1.80 V */
        GPIOA_ODR = (valve << 0) | (warn << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex045: Soil Moisture Valve (TIM2 + DMA1 + RC AA + Clamp + 2N2222 Solenoid)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_vlv d_wrn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv d_wrn] [v_vlv v_wrn] d2a
R1o v_vlv 0 100k
R2o v_wrn 0 100k

* Soil probe: wet 0.8V -> dry 2.7V -> hyst 1.7V -> wet 0.8V + RC AA + clamp
Vsoil v_soil 0 PWL(0 0.8  150u 0.8  300u 2.7  450u 2.7  600u 1.7  700u 1.7  850u 0.8  1m 0.8)
Rfilt v_soil v_sf 470
Cfilt v_sf 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_sf v_3v3 d_sch
D_lo 0 v_sf d_sch

* 2N2222 NPN solenoid valve driver (12 V coil + flyback diode)
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
V12 v_12 0 DC 12
Lsol v_12 v_sn 200u
Rsol v_sn v_sc 100
Dfly v_sc v_12 dmod
.model dmod D(Is=1e-9 N=1.5)
Rb_s v_vlv v_sb 1k
Qsol v_sc v_sb 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sf) v(v_vlv) v(v_wrn)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_sf, v_vlv, v_wrn = ys
        w0 = val_at(t, v_vlv, 100e-6)
        d_v, d_w = val_at(t, v_vlv, 380e-6), val_at(t, v_wrn, 380e-6)
        h_v, h_w = val_at(t, v_vlv, 650e-6), val_at(t, v_wrn, 650e-6)
        end_v = val_at(t, v_vlv, 950e-6)
        ok = (w0 < 0.2) and (d_v > 3.0 and d_w > 3.0) and (h_v > 3.0 and h_w < 0.2) and (end_v < 0.2)
        return ok, f"Wet={w0:.1f}V Dry={d_v:.1f}V/W={d_w:.1f}V Hyst={h_v:.1f}V/W={h_w:.1f}V End={end_v:.1f}V"

    return build_and_run(45, SUITE, "soil_moisture", "Soil Valve (DMA1 + 2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 046: Gas/MQ-2 smoke sensor (TIM2/WFI + EXTI0 clear + 2N2222 horn driver)
# ---------------------------------------------------------------------------
def ex046_mq2_smoke_latch() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_sample_ready = 0U;
static volatile uint32_t g_last_adc = 0U;
static volatile uint32_t g_clear_req = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    g_clear_req = 1U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_last_adc = ADC1_DR & 0x0FFFU;
    g_sample_ready = 1U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 9); /* AFIO + GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);                           /* TIM2 */
    /* PA0 = CLEAR input (EXTI0, 0x4), PA1 = ALARM_LATCH (2N2222), PA2 = SMOKE_LIVE */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = 0U;

    EXTI_RTSR = 1U;
    EXTI_IMR  = 1U;

    ADC1_SQR3 = 0U;
    ADC1_CR2 = 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t buf[4] = { 0U, 0U, 0U, 0U };
    uint32_t idx = 0U;
    uint32_t latch = 0U;
    for (;;) {
        while (!g_sample_ready) {
            __asm__ volatile("wfi");
        }
        g_sample_ready = 0U;
        buf[idx & 3U] = g_last_adc;
        idx++;
        uint32_t code = (buf[0] + buf[1] + buf[2] + buf[3]) >> 2;
        uint32_t smoke = (code > 2234U) ? 1U : 0U; /* > 1.80 V */
        if (smoke) {
            latch = 1U;
            g_clear_req = 0U;
        } else if (g_clear_req) {
            g_clear_req = 0U;
            latch = 0U;
        }
        GPIOA_ODR = (latch << 1) | (smoke << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex046: MQ-2 Smoke Sensor + TIM2/WFI + EXTI0 Clear + 2N2222 Horn Driver
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

Vclr v_clr 0 PWL(0 0  580u 0  600u 3.3  700u 3.3  720u 0  900u 0)
a_in [v_clr] [d_clr] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_clr] [d_lat d_smk] null mcu
a_out [d_lat d_smk] [v_lat v_smk] d2a
R1o v_lat 0 100k
R2o v_smk 0 100k

* MQ-2 resistive sensor divider (R_s drops from 45k clean to 3k smoke against R_L=10k at 3.3V)
V3v3 v_3v3 0 DC 3.3
Vrs v_rs 0 PWL(0 45k  140u 45k  160u 3k  340u 3k  360u 45k  900u 45k)
B_mq2 v_3v3 v_mq2_raw I=(V(v_3v3) - V(v_mq2_raw)) / V(v_rs)
R_load v_mq2_raw 0 10k
Raa v_mq2_raw v_mq2 1k
Caa v_mq2 0 4.7n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mq2] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* Real 2N2222 NPN buzzer/horn driver (5V coil + flyback diode)
.model Q2N2222 NPN(Is=14.34f Bf=255.9 Rc=1 Rb=10)
V5 v_5 0 DC 5.0
Lhorn v_5 v_hn 100u
Rhorn v_hn v_hc 50
Dfly v_hc v_5 dmod
.model dmod D(Is=1e-9 N=1.5)
Rb_h v_lat v_hb 1k
Qhorn v_hc v_hb 0 Q2N2222

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mq2) v(v_lat) v(v_smk) v(v_hc)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_mq2, v_lat, v_smk, v_hc = ys
        l0, hc0 = val_at(t, v_lat, 80e-6), val_at(t, v_hc, 80e-6)
        l1, s1, hc1 = val_at(t, v_lat, 260e-6), val_at(t, v_smk, 260e-6), val_at(t, v_hc, 260e-6)
        l2, s2 = val_at(t, v_lat, 480e-6), val_at(t, v_smk, 480e-6)
        l3, hc3 = val_at(t, v_lat, 820e-6), val_at(t, v_hc, 820e-6)
        ok = (
            (l0 < 0.2 and hc0 > 4.5)
            and (l1 > 3.0 and s1 > 3.0 and hc1 < 0.8)
            and (l2 > 3.0 and s2 < 0.2)
            and (l3 < 0.2 and hc3 > 4.5)
        )
        return ok, f"Pre={l0:.1f}V/Vc={hc0:.1f}V Smoke:L={l1:.1f}/S={s1:.1f}/Vc={hc1:.2f}V Hold:L={l2:.1f}/S={s2:.1f} Clr={l3:.1f}V"

    return build_and_run(46, SUITE, "mq2_smoke_latch", "MQ-2 Latch (EXTI0 + 2N2222 Horn)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 047: Ultrasonic echo pulse-width (EXTI0 IRQ 6 + TIM2 1us capture + AA/Clamp)
# ---------------------------------------------------------------------------
def ex047_ultrasonic_echo() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
#define EXTI_FTSR REG32(0x4001040CUL)
#define TIM2_CNT  REG32(0x40000024UL)

static volatile uint32_t g_t_rise = 0U;
static volatile uint32_t g_width_us = 0U;
static volatile uint32_t g_echo_ready = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    uint32_t now = TIM2_CNT & 0xFFFFU;
    if (GPIOA_IDR & (1UL << 0)) {
        g_t_rise = now;
    } else {
        g_width_us = (now - g_t_rise) & 0xFFFFU;
        g_echo_ready = 1U;
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2); /* AFIO + GPIOA */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    /* PA0 = ECHO input (EXTI0, 0x4), PA1 = NEAR_ALARM output (0x3) */
    GPIOA_CRL = 0x00000034UL;
    GPIOA_ODR = 0U;

    /* Free-running 1 MHz TIM2 timer (1 us/tick, 8 MHz / 8) */
    TIM2_PSC = 7U;
    TIM2_ARR = 0xFFFFU;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_CR1 = 1U;

    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        while (!g_echo_ready) {
            __asm__ volatile("wfi");
        }
        g_echo_ready = 0U;
        /* Near pulse (30 us) < 100 us threshold vs far (200 us) -> PA1 = 1 */
        uint32_t near = (g_width_us < 100U) ? 1U : 0U;
        GPIOA_ODR = (near << 1);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex047: Ultrasonic Echo (EXTI0 IRQ 6 + TIM2 1us Capture + RC Filter + Clamp)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

* Pulse 1 (far): 200us wide (50..250u). Pulse 2 (near): 30us wide (400..430u).
Vecho v_echo_r 0 PWL(0 0  49u 0  50u 3.3  250u 3.3  251u 0  399u 0  400u 3.3  430u 3.3  431u 0  700u 0)
Raa v_echo_r v_echo 100
Caa v_echo 0 2.2n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_echo v_3v3 d_sch
D_lo 0 v_echo d_sch
a_in [v_echo] [d_echo] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_echo] [d_near] null mcu
a_out [d_near] [v_near] d2a
R1o v_near 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_echo) v(v_near)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_echo, v_near = ys
        n_far = val_at(t, v_near, 340e-6)
        n_near = val_at(t, v_near, 580e-6)
        ok = (n_far < 0.2) and (n_near > 3.0)
        return ok, f"Far(200us):Near={n_far:.1f}V Near(30us):Near={n_near:.1f}V"

    return build_and_run(47, SUITE, "ultrasonic_echo", "Ultrasonic (EXTI0 + TIM2 Capture)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 048: Pressure transducer 2-pt alarm (TIM2 + DMA1_CH1 4x avg + AA + Clamp)
# ---------------------------------------------------------------------------
def ex048_pressure_2pt_alarm() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000333UL;               /* PA0=LOW_P, PA1=HIGH_P, PA2=OK */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us): 4-sample DMA window = 40 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 2;
        uint32_t lo = (code < 1117U) ? 1U : 0U; /* < 0.90 V */
        uint32_t hi = (code > 2978U) ? 1U : 0U; /* > 2.40 V */
        uint32_t ok = (!lo && !hi) ? 1U : 0U;
        GPIOA_ODR = (lo << 0) | (hi << 1) | (ok << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex048: Pressure 2-Point Alarm (TIM2 + DMA1 4x Avg + RC AA + Schottky Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lo d_hi d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lo d_hi d_ok] [v_lo v_hi v_ok] d2a
R1o v_lo 0 100k
R2o v_hi 0 100k
R3o v_ok 0 100k

* Pressure sweep: low 0.4V -> nominal 1.65V -> high 2.9V + RC AA + clamp
Vpres v_p_r 0 PWL(0 0.4  200u 0.4  240u 1.65  500u 1.65  540u 2.9  800u 2.9)
Raa v_p_r v_p 470
Caa v_p 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_p v_3v3 d_sch
D_lo 0 v_p d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_lo) v(v_hi) v(v_ok)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_p, v_lo, v_hi, v_ok = ys
        l1, h1, k1 = val_at(t, v_lo, 120e-6), val_at(t, v_hi, 120e-6), val_at(t, v_ok, 120e-6)
        l2, h2, k2 = val_at(t, v_lo, 380e-6), val_at(t, v_hi, 380e-6), val_at(t, v_ok, 380e-6)
        l3, h3, k3 = val_at(t, v_lo, 680e-6), val_at(t, v_hi, 680e-6), val_at(t, v_ok, 680e-6)
        ok = (
            (l1 > 3.0 and h1 < 0.2 and k1 < 0.2)
            and (l2 < 0.2 and h2 < 0.2 and k2 > 3.0)
            and (l3 < 0.2 and h3 > 3.0 and k3 < 0.2)
        )
        return ok, f"Low:LO={l1:.1f} Nom:OK={k2:.1f} High:HI={h3:.1f}"

    return build_and_run(48, SUITE, "pressure_2pt_alarm", "Pressure Alarm (DMA1 + Clamp)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 049: Dual-axis accelerometer tilt (TIM2/WFI scan + RC AA + Schottky clamp)
# ---------------------------------------------------------------------------
def ex049_accel_tilt() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_x = 2048U;
static volatile uint32_t g_y = 2048U;
static volatile uint32_t g_mux = 0U;
static volatile uint32_t g_ready = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t ch = g_mux;
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    uint32_t val = ADC1_DR & 0x0FFFU;
    if (ch == 0U) {
        g_x = val;
        g_mux = 1U;
    } else {
        g_y = val;
        g_mux = 0U;
        g_ready = 1U;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000333UL;               /* PA0=LEVEL_OK, PA1=TILT_X, PA2=TILT_Y */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us per axis -> 20 us XY pair) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while (!g_ready) {
            __asm__ volatile("wfi");
        }
        g_ready = 0U;
        int32_t x = (int32_t)g_x;
        int32_t y = (int32_t)g_y;
        int32_t dx = x - 2048; if (dx < 0) dx = -dx;
        int32_t dy = y - 2048; if (dy < 0) dy = -dy;
        uint32_t tx = (dx > 372) ? 1U : 0U; /* > 0.30 V from 1.65 V */
        uint32_t ty = (dy > 372) ? 1U : 0U;
        uint32_t lvl = (!tx && !ty) ? 1U : 0U;
        GPIOA_ODR = (lvl << 0) | (tx << 1) | (ty << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex049: Dual-Axis Accel Tilt (TIM2/WFI Scan + RC AA + Schottky Clamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lvl d_tx d_ty] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lvl d_tx d_ty] [v_lvl v_tx v_ty] d2a
R1o v_lvl 0 100k
R2o v_tx 0 100k
R3o v_ty 0 100k

* Level (1.65, 1.65) -> Tilt X (2.30, 1.65) -> Tilt Y (1.65, 1.00) + RC AA + clamp
Vx v_x_r 0 PWL(0 1.65  200u 1.65  220u 2.30  450u 2.30  470u 1.65  800u 1.65)
Vy v_y_r 0 PWL(0 1.65  450u 1.65  470u 1.00  800u 1.00)
Raa0 v_x_r v_x 470
Caa0 v_x 0 4.7n
Raa1 v_y_r v_y 470
Caa1 v_y 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
Dx_hi v_x v_3v3 d_sch
Dx_lo 0 v_x d_sch
Dy_hi v_y v_3v3 d_sch
Dy_lo 0 v_y d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_x] v_m0 jit_adc0
a_adc1 [v_y] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_tx) v(v_ty)
quit
.endc
.end
"""

    def verify(t, ys):
        v_lvl, v_tx, v_ty = ys
        l0, x0, y0 = val_at(t, v_lvl, 120e-6), val_at(t, v_tx, 120e-6), val_at(t, v_ty, 120e-6)
        l1, x1, y1 = val_at(t, v_lvl, 340e-6), val_at(t, v_tx, 340e-6), val_at(t, v_ty, 340e-6)
        l2, x2, y2 = val_at(t, v_lvl, 660e-6), val_at(t, v_tx, 660e-6), val_at(t, v_ty, 660e-6)
        ok = (
            (l0 > 3.0 and x0 < 0.2 and y0 < 0.2)
            and (l1 < 0.2 and x1 > 3.0 and y1 < 0.2)
            and (l2 < 0.2 and x2 < 0.2 and y2 > 3.0)
        )
        return ok, f"Lvl={l0:.1f}V TiltX={x1:.1f}V TiltY={y2:.1f}V"

    return build_and_run(49, SUITE, "accel_tilt", "Accel Tilt (TIM2/WFI + AA)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 050: pH probe high-Z buffer (TIM2 + DMA1_CH1 4x avg + RC AA + Clamp)
# ---------------------------------------------------------------------------
def ex050_ph_probe_alarm() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000333UL;               /* PA0=ACID, PA1=ALK, PA2=NEUTRAL */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 100 kSa/s (10 us): 4-sample DMA window = 40 us */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t code = sum >> 2;
        uint32_t acid = (code > 2482U) ? 1U : 0U; /* > 2.00 V (pH < 5.5) */
        uint32_t alk  = (code < 1613U) ? 1U : 0U; /* < 1.30 V (pH > 8.5) */
        uint32_t neut = (!acid && !alk) ? 1U : 0U;
        GPIOA_ODR = (acid << 0) | (alk << 1) | (neut << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex050: pH Probe High-Z Buffer (TIM2 + DMA1 4x Avg + RC AA + Schottky Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_acd d_alk d_neu] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_acd d_alk d_neu] [v_acd v_alk v_neu] d2a
R1o v_acd 0 100k
R2o v_alk 0 100k
R3o v_neu 0 100k

* Electrochemical pH probe: high-Z source (1Meg) -> unity-gain buffer (100Meg Zin) + RC AA + clamp
Vph v_ph_src 0 PWL(0 1.65  200u 1.65  240u 2.40  480u 2.40  520u 0.90  800u 0.90)
Rprobe v_ph_src v_ph_in 1Meg
Rin_buf v_ph_in 0 100Meg
E_buf v_ph_raw 0 v_ph_in 0 1.0
Raa v_ph_raw v_ph_buf 1k
Caa v_ph_buf 0 4.7n
V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D_hi v_ph_buf v_3v3 d_sch
D_lo 0 v_ph_buf d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ph_buf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ph_buf) v(v_acd) v(v_alk) v(v_neu)
quit
.endc
.end
"""

    def verify(t, ys):
        _v_buf, v_acd, v_alk, v_neu = ys
        a0, k0, n0 = val_at(t, v_acd, 120e-6), val_at(t, v_alk, 120e-6), val_at(t, v_neu, 120e-6)
        a1, k1, n1 = val_at(t, v_acd, 360e-6), val_at(t, v_alk, 360e-6), val_at(t, v_neu, 360e-6)
        a2, k2, n2 = val_at(t, v_acd, 660e-6), val_at(t, v_alk, 660e-6), val_at(t, v_neu, 660e-6)
        ok = (
            (a0 < 0.2 and k0 < 0.2 and n0 > 3.0)
            and (a1 > 3.0 and k1 < 0.2 and n1 < 0.2)
            and (a2 < 0.2 and k2 > 3.0 and n2 < 0.2)
        )
        return ok, f"pH7:N={n0:.1f} Acid:A={a1:.1f} Alk:K={k2:.1f}"

    return build_and_run(50, SUITE, "ph_probe_alarm", "pH Probe (DMA1 + AA + Clamp)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 051: 4-channel env logger (TIM2/WFI scan + RC AA + Schottky clamps)
# ---------------------------------------------------------------------------
def ex051_4ch_env_logger() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_ch_raw[4];
static volatile uint32_t g_mux = 0U;
static volatile uint32_t g_scan_ready = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t ch = g_mux;
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    g_ch_raw[ch] = ADC1_DR & 0x0FFFU;
    ch = (ch + 1U) & 3U;
    g_mux = ch;
    if (ch == 0U) {
        g_scan_ready = 1U;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00033333UL;               /* PA0..PA3 = CH0..CH3_OK, PA4 = ALL_OK */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    /* TIM2 @ 100 kHz (10 us scan interval) */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t prev[4] = { 2048U, 2048U, 2048U, 2048U };
    for (;;) {
        while (!g_scan_ready) {
            __asm__ volatile("wfi");
        }
        g_scan_ready = 0U;
        uint32_t ok_mask = 0U;
        uint32_t all = 1U;
        for (uint32_t ch = 0U; ch < 4U; ch++) {
            uint32_t avg = (prev[ch] + g_ch_raw[ch]) >> 1;
            prev[ch] = g_ch_raw[ch];
            uint32_t ch_ok = (avg >= 600U && avg <= 3500U) ? 1U : 0U;
            ok_mask |= (ch_ok << ch);
            all &= ch_ok;
        }
        GPIOA_ODR = ok_mask | (all << 4);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex051: 4-Channel Env Logger (TIM2/WFI Scan + RC AA + Schottky Clamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3;PA4"] delay=1n)
a_mcu null [d_c0 d_c1 d_c2 d_c3 d_all] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_c0 d_c1 d_c2 d_c3 d_all] [v_c0 v_c1 v_c2 v_c3 v_all] d2a
R0o v_c0 0 100k
R1o v_c1 0 100k
R2o v_c2 0 100k
R3o v_c3 0 100k
R4o v_all 0 100k

Vc0 v_s0 0 DC 1.2
Vc1 v_s1 0 DC 1.6
Vc2 v_s2 0 DC 2.1
Vc3 v_s3 0 PWL(0 1.8  250u 1.8  280u 3.1  600u 3.1)

Raa0 v_s0 v_in0 470
Caa0 v_in0 0 4.7n
Raa1 v_s1 v_in1 470
Caa1 v_in1 0 4.7n
Raa2 v_s2 v_in2 470
Caa2 v_in2 0 4.7n
Raa3 v_s3 v_in3 470
Caa3 v_in3 0 4.7n

V3v3 v_3v3 0 DC 3.3
.model d_sch D(Is=1e-6 N=1.05 Rs=1.0)
D3_hi v_in3 v_3v3 d_sch
D3_lo 0 v_in3 d_sch

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_in0] v_m0 jit_adc0
a_adc1 [v_in1] v_m1 jit_adc1
a_adc2 [v_in2] v_m2 jit_adc2
a_adc3 [v_in3] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c0) v(v_c3) v(v_all)
quit
.endc
.end
"""

    def verify(t, ys):
        v_c0, v_c3, v_all = ys
        a_pre, c3_pre = val_at(t, v_all, 150e-6), val_at(t, v_c3, 150e-6)
        c0_post, c3_post, a_post = val_at(t, v_c0, 480e-6), val_at(t, v_c3, 480e-6), val_at(t, v_all, 480e-6)
        ok = (a_pre > 3.0 and c3_pre > 3.0) and (c0_post > 3.0 and c3_post < 0.2 and a_post < 0.2)
        return ok, f"Pre:ALL={a_pre:.1f}/CH3={c3_pre:.1f} Post:CH0={c0_post:.1f}/CH3={c3_post:.1f}/ALL={a_post:.1f}"

    return build_and_run(51, SUITE, "4ch_env_logger", "4-Ch Env Logger (TIM2/WFI + AA)", c_code, netlist, 3, verify)


RUNNERS = [
    ex035_ntc_fan_hyst,
    ex036_pi_thermal_heater,
    ex037_rtd_pt100_bridge,
    ex038_thermocouple_cjc,
    ex039_3ch_window_comp,
    ex040_4_20ma_loop,
    ex041_load_cell_tare,
    ex042_ldr_streetlamp,
    ex043_pir_occupancy,
    ex044_hall_speed_ok,
    ex045_soil_moisture,
    ex046_mq2_smoke_latch,
    ex047_ultrasonic_echo,
    ex048_pressure_2pt_alarm,
    ex049_accel_tilt,
    ex050_ph_probe_alarm,
    ex051_4ch_env_logger,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    if not all(r.passed for r in results):
        sys.exit(1)
