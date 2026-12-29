#!/usr/bin/env python3
"""Suite 9 (Examples 151-175): Industrial PLC, Process Control & Factory Automation."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_09_industrial_plc"

# Shared minimal CMSIS-like definitions for standalone IRQ/DMA/EXTI vector-table firmware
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

_Q2N2222_MODEL = (
    ".model Q2N2222 NPN(Is=14.34f Xti=3 Eg=1.11 Vaf=74.03 Bf=255.9 Ne=1.307 "
    "Ise=14.34f Ikf=.2847 Xtb=1.5 Br=6.092 Nc=2 Isc=0 Ikr=0 Rc=1 "
    "Cjc=7.306p Mjc=.3416 Vjc=.75 Fc=.5 Cje=22.01p Mje=.377 Vje=.75 "
    "Tr=46.91n Tf=411.1p Itf=.6 Vtf=1.7 Xtf=3 Rb=10)"
)
_VDMOS_IRLZ44N_MODEL = (
    ".model IRLZ44N VDMOS(Rg=2.0 Vto=1.6 Rd=18m Rs=10m Rb=10m Kp=35\n"
    "+ Cgdmax=1.5n Cgdmin=80p Cgs=1.8n Cjo=1.2n Is=1e-11 mtriode=1.2)"
)
_VDMOS_IRFZ44N_MODEL = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22\n"
    "+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)
_DFLY_MODEL = ".model d_fly D(Is=1e-9 N=1.5 Rs=0.3)"
_SW_RLY_MODEL = ".model sw_rly VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)"



# ---------------------------------------------------------------------------
# 151: PLC 24V opto-isolated digital input bank (TIM2 IRQ + 4x 2N2222 opto)
# ---------------------------------------------------------------------------
def ex151_plc_24v_opto_in() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* NPN open-collector opto-couplers pull PA0..PA3 LOW when 24V field input is active */
    uint32_t in = (~GPIOA_IDR) & 0x0FU;
    GPIOB_ODR = in;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00004444UL;               /* PA0..PA3 floating input */
    GPIOB_CRL = 0x00003333UL;               /* PB0..PB3 50MHz push-pull */
    GPIOB_ODR = 0U;

    /* TIM2 @ 100 kHz scan (10 us): 8 MHz / 8 = 1 MHz, ARR = 9 */
    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex151: PLC 24V Opto-Isolated Digital Input Bank (TIM2/WFI + 4x 2N2222 Opto)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2;PA3" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu [d_in0 d_in1 d_in2 d_in3] [d_out0 d_out1 d_out2 d_out3] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_ch0 v_ch1 v_ch2 v_ch3] [d_in0 d_in1 d_in2 d_in3] a2d
a_out [d_out0 d_out1 d_out2 d_out3] [v_out0 v_out1 v_out2 v_out3] d2a
Ro0 v_out0 0 100k
Ro1 v_out1 0 100k
Ro2 v_out2 0 100k
Ro3 v_out3 0 100k

* 24V PLC field inputs stepped across 4 time slots
V24_0 v_f0 0 PWL(0 0 90u 0 100u 24 450u 24 460u 0 800u 0)
V24_1 v_f1 0 PWL(0 0 240u 0 250u 24 600u 24 610u 0 800u 0)
V24_2 v_f2 0 PWL(0 0 390u 0 400u 24 720u 24 730u 0 800u 0)
V24_3 v_f3 0 PWL(0 0 540u 0 550u 24 780u 24 790u 0 800u 0)

* Opto-coupler NPN transistor stages: 24V field -> LED current limit -> 2N2222 open-collector to 3.3V pull-up
V3v3 v_3v3 0 DC 3.3
{_Q2N2222_MODEL}
Rb0 v_f0 v_b0 10k
Q0 v_ch0 v_b0 0 Q2N2222
Rpu0 v_3v3 v_ch0 4.7k
Rb1 v_f1 v_b1 10k
Q1 v_ch1 v_b1 0 Q2N2222
Rpu1 v_3v3 v_ch1 4.7k
Rb2 v_f2 v_b2 10k
Q2 v_ch2 v_b2 0 Q2N2222
Rpu2 v_3v3 v_ch2 4.7k
Rb3 v_f3 v_b3 10k
Q3 v_ch3 v_b3 0 Q2N2222
Rpu3 v_3v3 v_ch3 4.7k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_out0) v(v_out1) v(v_out2) v(v_out3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        o0, o1, o2, o3 = ys
        t_init = [val_at(t, o, 50e-6) for o in ys]
        t_1 = val_at(t, o0, 180e-6)
        t_2 = val_at(t, o1, 320e-6)
        t_3 = val_at(t, o2, 480e-6)
        t_4 = val_at(t, o3, 660e-6)
        t_end = val_at(t, o0, 760e-6)
        ok = (
            all(v < 0.3 for v in t_init)
            and t_1 > 3.0
            and t_2 > 3.0
            and t_3 > 3.0
            and t_4 > 3.0
            and t_end < 0.3
        )
        return ok, f"init_max={max(t_init):.2f}V, CH0={t_1:.2f}V, CH1={t_2:.2f}V, CH2={t_3:.2f}V, CH3={t_4:.2f}V, CH0_end={t_end:.2f}V"

    return build_and_run(151, SUITE, "plc_24v_opto_in", "PLC 24V Opto Bank (TIM2+2N2222)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 152: Emergency-Stop dual-channel safety relay (EXTI0 + TIM2 + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex152_estop_dual_relay() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_fault = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C */
    g_fault = 1U;
    GPIOB_ODR = 0x02U; /* Immediate trip: COIL=0, FAULT=1 */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t ch1 = (idr >> 0) & 1U;
    uint32_t ch2 = (idr >> 1) & 1U;
    uint32_t rst = (idr >> 2) & 1U;

    if (!ch1 || !ch2) {
        g_fault = 1U;
    } else if (rst) {
        g_fault = 0U;
    }
    GPIOB_ODR = (!g_fault && ch1 && ch2) ? 0x01U : 0x02U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0); /* GPIOA, GPIOB, AFIO */
    RCC_APB1ENR |= (1UL << 0);                           /* TIM2 */
    GPIOA_CRL = 0x00000444UL;                            /* PA0..PA2 inputs */
    GPIOB_CRL = 0x00000033UL;                            /* PB0=COIL, PB1=FAULT */
    GPIOB_ODR = 0x01U;                                   /* Energized at boot */

    /* EXTI0 falling-edge E-Stop trip on PA0 */
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex152: E-Stop Dual-Channel Safety Relay (EXTI0 + TIM2 + 2N2222 Coil + VSWITCH 24V)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_ch1 d_ch2 d_rst] [d_coil d_flt] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_ch1 v_ch2 v_rst] [d_ch1 d_ch2 d_rst] a2d
a_out [d_coil d_flt] [v_coil v_flt] d2a
Rc v_coil 0 100k
Rf v_flt 0 100k

* CH1 drops at 200u..420u (E-Stop pressed), returns HIGH at 420u (latched!), RESET pulse at 620u..700u
Vch1 v_ch1 0 PWL(0 3.3 190u 3.3 200u 0 410u 0 420u 3.3 900u 3.3)
Vch2 v_ch2 0 DC 3.3
Vrst v_rst 0 PWL(0 0 610u 0 620u 3.3 700u 3.3 710u 0 900u 0)

* 2N2222 safety relay coil driver w/ 24V inductive coil & flyback diode + VSWITCH 24V contactor
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
{_SW_RLY_MODEL}
Rb_rly v_coil v_rb 1k
Qrly v_cd v_rb 0 Q2N2222
Lcoil v_24 v_cn 500u
Rcoil v_cn v_cd 240
Dfly v_cd v_24 d_fly
Srly v_24 v_load v_coil 0 sw_rly
Rload v_load 0 100

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ch1) v(v_coil) v(v_flt) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_coil, v_flt, v_load = ys
        c_ok = val_at(t, v_coil, 120e-6)
        l_ok = val_at(t, v_load, 120e-6)
        c_trip = val_at(t, v_coil, 300e-6)
        f_trip = val_at(t, v_flt, 300e-6)
        l_trip = val_at(t, v_load, 300e-6)
        c_latch = val_at(t, v_coil, 520e-6)
        c_rst = val_at(t, v_coil, 800e-6)
        f_rst = val_at(t, v_flt, 800e-6)
        l_rst = val_at(t, v_load, 800e-6)
        ok = (
            (c_ok > 3.0) and (l_ok > 22.0)
            and (c_trip < 0.3) and (f_trip > 3.0) and (l_trip < 1.0)
            and (c_latch < 0.3)
            and (c_rst > 3.0) and (f_rst < 0.3) and (l_rst > 22.0)
        )
        return ok, f"ok={l_ok:.1f}V, trip={l_trip:.1f}V/flt={f_trip:.1f}V, latch={c_latch:.2f}V, rst={l_rst:.1f}V"

    return build_and_run(152, SUITE, "estop_dual_relay", "E-Stop Safety (EXTI0+2N2222+VSW)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 153: Light-curtain safety mute & trip latch (EXTI0 + TIM2 + VSWITCH 24V)
# ---------------------------------------------------------------------------
def ex153_light_curtain_mute() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_trip = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: falling edge when light-curtain beam breaks */
    if ((GPIOA_IDR & 0x02U) == 0U) {
        g_trip = 1U; /* unmuted beam break -> latch safety trip */
        GPIOB_ODR = 0x02U;
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    if (((idr & 0x01U) == 0U) && ((idr & 0x02U) == 0U)) {
        g_trip = 1U;
    }
    GPIOB_ODR = g_trip ? 0x02U : 0x01U; /* PB0=RUN, PB1=TRIP */
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000044UL; /* PA0=BEAM_CLEAR, PA1=MUTE */
    GPIOB_CRL = 0x00000033UL; /* PB0=RUN, PB1=TRIP */
    GPIOB_ODR = 0x01U;

    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U; /* 100 kHz supervisor scan */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex153: Light-Curtain Safety Mute & Trip Latch (EXTI0 + TIM2 + VSWITCH 24V)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_beam d_mute] [d_run d_trip] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_beam v_mute] [d_beam d_mute] a2d
a_out [d_run d_trip] [v_run v_trip] d2a
Rr v_run 0 100k
Rt v_trip 0 100k

* 150..350u: beam blocked WHILE MUTED (safe, no trip)
* 500..650u: beam blocked UNMUTED (trip latch!)
* 650..900u: beam cleared (stays latched!)
Vbeam v_beam 0 PWL(0 3.3 140u 3.3 150u 0 340u 0 350u 3.3 490u 3.3 500u 0 640u 0 650u 3.3 900u 3.3)
Vmute v_mute 0 PWL(0 0 100u 0 110u 3.3 390u 3.3 400u 0 900u 0)

* Fixed VSWITCH 24V machine-power safety relay controlled by PB0 (RUN)
V24 v_24 0 DC 24
{_SW_RLY_MODEL}
Ssafe v_24 v_load v_run 0 sw_rly
Rload v_load 0 100

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_run) v(v_trip) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_run, v_trip, v_load = ys
        r_muted = val_at(t, v_run, 250e-6)
        t_muted = val_at(t, v_trip, 250e-6)
        l_muted = val_at(t, v_load, 250e-6)
        r_trip = val_at(t, v_run, 580e-6)
        t_trip = val_at(t, v_trip, 580e-6)
        l_trip = val_at(t, v_load, 580e-6)
        r_latch = val_at(t, v_run, 820e-6)
        t_latch = val_at(t, v_trip, 820e-6)
        ok = (
            (r_muted > 3.0) and (t_muted < 0.3) and (l_muted > 22.0)
            and (r_trip < 0.3) and (t_trip > 3.0) and (l_trip < 1.0)
            and (r_latch < 0.3) and (t_latch > 3.0)
        )
        return ok, f"muted:R={r_muted:.2f}/L={l_muted:.1f}V, trip:R={r_trip:.2f}/L={l_trip:.1f}V, latch:T={t_latch:.2f}"

    return build_and_run(153, SUITE, "light_curtain_mute", "Light-Curtain (EXTI0+TIM2+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 154: Conveyor belt VFD soft-ramp speed controller (TIM2 + DMA1_CH1 + 4-20mA)
# ---------------------------------------------------------------------------
def ex154_vfd_soft_ramp() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
#define CAP_LEN 4U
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
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2 + DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0=RUN_ACTIVE */
    DAC_CR = 1UL;                           /* Enable DAC CH1 */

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
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t speed = 0U;
    uint32_t last = 99999U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t avg = sum >> 2;
        uint32_t run_cmd = (avg > 1861U) ? 1U : 0U;
        if (run_cmd) {
            if (speed < 3400U) {
                speed += 150U;
            }
        } else {
            speed = 0U;
        }
        if (speed != last) {
            DAC_DHR12R1 = speed;
            last = speed;
        }
        GPIOA_ODR = run_cmd;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex154: Conveyor VFD Soft-Ramp (TIM2 + DMA1_CH1 + 4-20mA Shunt + RC AA + DAC0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_act] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_act] [v_act] d2a
Ract v_act 0 100k

* 4-20 mA speed command current loop -> 165 ohm shunt (0.66V..3.3V) + RC anti-alias filter
Icmd 0 v_shunt PWL(0 4m 110u 4m 120u 19.5m 1200u 19.5m)
Rshunt v_shunt 0 165
Raa v_shunt v_run 1k
Caa v_run 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_run] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0
Rlp v_dac0 v_vfd 1k
Clp v_vfd 0 22n

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_run) v(v_dac0) v(v_vfd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_vfd = ys
        v0 = val_at(t, v_vfd, 80e-6)
        vmid = val_at(t, v_vfd, 450e-6)
        vend = val_at(t, v_vfd, 1.15e-3)
        ok = (v0 < 0.2) and (0.3 < vmid < vend) and (vend > 2.2)
        return ok, f"V0={v0:.2f}V, Vmid={vmid:.2f}V, Vend={vend:.2f}V"

    return build_and_run(154, SUITE, "vfd_soft_ramp", "VFD Soft-Ramp (DMA1+4-20mA+DAC)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 155: Pneumatic cylinder sequencer (EXTI0 + TIM2 + dual 2N2222 solenoids)
# ---------------------------------------------------------------------------
def ex155_pneumatic_cyl_seq() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_st = 0U; /* 0=IDLE, 1=EXTENDING, 2=RETRACTING, 3=DONE */

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: rising-edge START pulse on PA0 */
    uint32_t ls_ret = (GPIOA_IDR >> 1) & 1U;
    if (g_st == 0U && ls_ret) {
        g_st = 1U;
        GPIOB_ODR = 0x01U; /* SOL_EXT */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t ls_ret = (idr >> 1) & 1U;
    uint32_t ls_ext = (idr >> 2) & 1U;

    if (g_st == 1U && ls_ext) {
        g_st = 2U;
    } else if (g_st == 2U && ls_ret) {
        g_st = 3U;
    }
    if (g_st == 1U)      GPIOB_ODR = 0x01U;
    else if (g_st == 2U) GPIOB_ODR = 0x02U;
    else                 GPIOB_ODR = 0x00U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0); /* GPIOA, GPIOB, AFIO */
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000444UL; /* PA0=START, PA1=LS_RET, PA2=LS_EXT */
    GPIOB_CRL = 0x00000033UL; /* PB0=SOL_EXT, PB1=SOL_RET */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex155: Pneumatic Cylinder Sequencer (EXTI0 + TIM2 + Dual 2N2222 24V Solenoids)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_start d_lsret d_lsext] [d_ext d_ret] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_start v_lsret v_lsext] [d_start d_lsret d_lsext] a2d
a_out [d_ext d_ret] [v_ext v_ret] d2a
Re v_ext 0 100k
Rr v_ret 0 100k

* Start pulse at 100u; LS_RET clears at 160u; LS_EXT hits at 380u; LS_RET hits again at 680u
Vstart v_start 0 PWL(0 0 90u 0 100u 3.3 180u 3.3 190u 0 900u 0)
Vlsret v_lsret 0 PWL(0 3.3 150u 3.3 160u 0 670u 0 680u 3.3 900u 3.3)
Vlsext v_lsext 0 PWL(0 0 370u 0 380u 3.3 460u 3.3 470u 0 900u 0)

* Dual 2N2222 low-side 24V solenoid drivers w/ flyback diodes
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rbe v_ext v_be 1k
Qe v_ed v_be 0 Q2N2222
Le v_24 v_en 500u
Rse v_en v_ed 240
De v_ed v_24 d_fly
Rbr v_ret v_br 1k
Qr v_rd v_br 0 Q2N2222
Lr v_24 v_rn 500u
Rsr v_rn v_rd 240
Dr v_rd v_24 d_fly

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ext) v(v_ret) v(v_ed) v(v_rd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ext, v_ret, v_ed, v_rd = ys
        e0 = val_at(t, v_ext, 50e-6)
        e1 = val_at(t, v_ext, 260e-6)
        r1 = val_at(t, v_ret, 260e-6)
        ed1 = val_at(t, v_ed, 260e-6)
        e2 = val_at(t, v_ext, 540e-6)
        r2 = val_at(t, v_ret, 540e-6)
        rd2 = val_at(t, v_rd, 540e-6)
        r3 = val_at(t, v_ret, 820e-6)
        ok = (
            (e0 < 0.3) and (e1 > 3.0) and (r1 < 0.3) and (ed1 < 1.5)
            and (e2 < 0.3) and (r2 > 3.0) and (rd2 < 1.5) and (r3 < 0.3)
        )
        return ok, f"idle={e0:.1f}, ext={e1:.1f}(d={ed1:.2f}V), ret={r2:.1f}(d={rd2:.2f}V), done={r3:.1f}"

    return build_and_run(155, SUITE, "pneumatic_cyl_seq", "Pneumatic Seq (EXTI0+2N2222 Sol)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 156: Tank level 2-float pump hysteresis (TIM2 + IRLZ44N 24V pump driver)
# ---------------------------------------------------------------------------
def ex156_tank_level_hysteresis() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint32_t g_pump = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    uint32_t fl_low = (idr >> 0) & 1U;
    uint32_t fl_high = (idr >> 1) & 1U;

    if (!fl_low) {
        g_pump = 1U;
    } else if (fl_high) {
        g_pump = 0U;
    }
    GPIOB_ODR = g_pump;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000044UL;
    GPIOB_CRL = 0x00000003UL; /* PB0=PUMP gate drive */
    GPIOB_ODR = 1U;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex156: Tank Level 2-Float Hysteresis (TIM2/WFI + IRLZ44N 24V Pump Driver)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_low d_high] [d_pump] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_low v_high] [d_low d_high] a2d
a_out [d_pump] [v_pump] d2a
Rp v_pump 0 100k

* 0..150u: empty (LOW=0, HIGH=0) -> PUMP=1
* 150..350u: filling mid (LOW=1, HIGH=0) -> PUMP stays 1
* 350..500u: full (LOW=1, HIGH=1) -> PUMP=0
* 500..700u: draining mid (LOW=1, HIGH=0) -> PUMP stays 0
* 700..900u: empty (LOW=0, HIGH=0) -> PUMP=1 again
Vlow v_low 0 PWL(0 0 140u 0 150u 3.3 690u 3.3 700u 0 900u 0)
Vhigh v_high 0 PWL(0 0 340u 0 350u 3.3 490u 3.3 500u 0 900u 0)

* IRLZ44N logic-level VDMOS low-side 24V pump coil driver + flyback diode
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
{_DFLY_MODEL}
Rg_p v_pump v_pg 22
Mpump v_pd v_pg 0 0 IRLZ44N
Lp v_24 v_pn 300u
Rpump v_pn v_pd 12
Dfly v_pd v_24 d_fly

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_low) v(v_high) v(v_pump) v(v_pd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_pump, v_pd = ys
        p1 = val_at(t, v_pump, 80e-6)
        p2 = val_at(t, v_pump, 250e-6)
        p3 = val_at(t, v_pump, 430e-6)
        p4 = val_at(t, v_pump, 600e-6)
        p5 = val_at(t, v_pump, 820e-6)
        d_on = val_at(t, v_pd, 250e-6)
        d_off = val_at(t, v_pd, 600e-6)
        ok = (
            (p1 > 3.0) and (p2 > 3.0) and (p3 < 0.3) and (p4 < 0.3) and (p5 > 3.0)
            and (d_on < 2.0) and (d_off > 20.0)
        )
        return ok, f"on={p2:.1f}V(Vd={d_on:.2f}V), off={p3:.1f}V(Vd={d_off:.1f}V), re_on={p5:.1f}V"

    return build_and_run(156, SUITE, "tank_level_hysteresis", "Tank Level (TIM2+IRLZ44N 24V)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 157: Boiler pressure PI proportional valve (TIM2 + DMA1_CH1 + 4-20mA)
# ---------------------------------------------------------------------------
def ex157_boiler_pressure_pi() -> ExampleResult:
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
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2 + DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0=VALVE_HI */
    DAC_CR = 1UL;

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
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    int32_t integ = 0;
    uint32_t last = 99999U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        int32_t pv = (int32_t)(sum >> 2);
        int32_t err = 2048 - pv; /* setpoint 1.65V */
        integ += err / 16;
        if (integ > 1000) integ = 1000;
        if (integ < -1000) integ = -1000;

        int32_t out = 2048 + err + integ;
        if (out < 100) out = 100;
        if (out > 4000) out = 4000;
        uint32_t uout = (uint32_t)out;
        if (uout != last) {
            DAC_DHR12R1 = uout;
            last = uout;
        }
        GPIOA_ODR = (uout > 2048U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex157: Boiler Pressure PI Valve (TIM2 + DMA1_CH1 + 4-20mA Shunt + RC AA)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

* 4-20 mA pressure transmitter -> 150 ohm shunt (0.6V..3.0V) + RC anti-alias filter
Ipress 0 v_shunt PWL(0 5.33m 350u 5.33m 450u 17.33m 900u 17.33m)
Rshunt v_shunt 0 150
Raa v_shunt v_press 1k
Caa v_press 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_press] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_valve jit_dac0
Rv v_valve 0 100k

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_press) v(v_valve)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_valve = ys
        v_low_p = avg_in(t, v_valve, 150e-6, 320e-6)
        v_high_p = avg_in(t, v_valve, 600e-6, 850e-6)
        ok = (v_low_p > 2.4) and (v_high_p < 1.1)
        return ok, f"valve@lowP={v_low_p:.2f}V, valve@highP={v_high_p:.2f}V"

    return build_and_run(157, SUITE, "boiler_pressure_pi", "Boiler PI Valve (DMA1+4-20mA)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 158: Batch weight hopper filler (TIM2 + DMA1_CH1 + 4-20mA + IRLZ44N)
# ---------------------------------------------------------------------------
def ex158_batch_weight_hopper() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000333UL;               /* PB0=FAST, PB1=DRIBBLE, PB2=DONE */
    GPIOB_ODR = 0x03U;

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
        uint32_t w = sum >> 2;
        if (w < 1861U) {
            GPIOB_ODR = 0x03U; /* FAST + DRIBBLE */
        } else if (w < 3103U) {
            GPIOB_ODR = 0x02U; /* DRIBBLE only */
        } else {
            GPIOB_ODR = 0x04U; /* DONE */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex158: Batch Weight Hopper (TIM2 + DMA1_CH1 + 4-20mA + IRLZ44N 24V Gate)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2"] delay=1n)
a_mcu null [d_fast d_drib d_done] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_fast d_drib d_done] [v_fast v_drib v_done] d2a
Rf v_fast 0 100k
Rd v_drib 0 100k
Rn v_done 0 100k

* 4-20 mA load-cell transmitter ramp (0.6V..3.0V across 150 ohm shunt) + RC AA filter
Iwt 0 v_shunt PWL(0 4m 900u 20m)
Rshunt v_shunt 0 150
Raa v_shunt v_wt 1k
Caa v_wt 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_wt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* IRLZ44N VDMOS 24V fast-fill gate solenoid driver + flyback diode
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
{_DFLY_MODEL}
Rg_f v_fast v_fg 22
Mfast v_fd v_fg 0 0 IRLZ44N
Lfast v_24 v_fn 300u
Rfast v_fn v_fd 24
Dfly v_fd v_24 d_fly

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_wt) v(v_fast) v(v_drib) v(v_done) v(v_fd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vf, vd, vn, vfd = ys
        ok1 = val_at(t, vf, 200e-6) > 3.0 and val_at(t, vd, 200e-6) > 3.0 and val_at(t, vn, 200e-6) < 0.3 and val_at(t, vfd, 200e-6) < 2.0
        ok2 = val_at(t, vf, 580e-6) < 0.3 and val_at(t, vd, 580e-6) > 3.0 and val_at(t, vn, 580e-6) < 0.3 and val_at(t, vfd, 580e-6) > 20.0
        ok3 = val_at(t, vf, 850e-6) < 0.3 and val_at(t, vd, 850e-6) < 0.3 and val_at(t, vn, 850e-6) > 3.0
        return (ok1 and ok2 and ok3), f"fast={ok1}, dribble={ok2}, cutoff={ok3}"

    return build_and_run(158, SUITE, "batch_weight_hopper", "Batch Hopper (DMA1+4-20mA+IRLZ44N)", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 159: Turbidity optical sensor alarm (TIM2 + DMA1_CH1 + 2N2222 beacon)
# ---------------------------------------------------------------------------
def ex159_turbidity_alarm() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000033UL;               /* PB0=WARN, PB1=ALARM */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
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
        uint32_t t = sum >> 2;
        uint32_t o = 0U;
        if (t > 1489U) o |= 0x01U; /* > 1.2V */
        if (t > 2730U) o |= 0x02U; /* > 2.2V */
        GPIOB_ODR = o;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex159: Turbidity Water-Quality Alarm (TIM2 + DMA1 + RC AA + 2N2222 Beacon)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_warn d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_warn d_alm] [v_warn v_alm] d2a
Rw v_warn 0 100k
Ra v_alm 0 100k

Vturb v_turb_s 0 PWL(0 0.5 250u 0.5 300u 1.7 550u 1.7 600u 2.8 850u 2.8)
Raa v_turb_s v_turb 1k
Caa v_turb 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_turb] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 2N2222 low-side 24V turbidity alarm beacon w/ flyback diode
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rb_a v_alm v_ab 1k
Qa v_ad v_ab 0 Q2N2222
La v_24 v_an 400u
Rsa v_an v_ad 240
Da v_ad v_24 d_fly

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_warn) v(v_alm) v(v_ad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vw, va, vad = ys
        ok1 = val_at(t, vw, 150e-6) < 0.3 and val_at(t, va, 150e-6) < 0.3 and val_at(t, vad, 150e-6) > 22.0
        ok2 = val_at(t, vw, 450e-6) > 3.0 and val_at(t, va, 450e-6) < 0.3 and val_at(t, vad, 450e-6) > 22.0
        ok3 = val_at(t, vw, 750e-6) > 3.0 and val_at(t, va, 750e-6) > 3.0 and val_at(t, vad, 750e-6) < 1.5
        return (ok1 and ok2 and ok3), f"clean={ok1}, warn={ok2}, alarm={ok3}"

    return build_and_run(159, SUITE, "turbidity_alarm", "Turbidity (DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 160: Flow-meter paddlewheel pulse rate threshold alarm (EXTI0 + TIM2 + 2N2222)
# ---------------------------------------------------------------------------
def ex160_flow_pulse_alarm() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_miss = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: rising-edge paddlewheel pulse on PA0 */
    g_miss = 0U;
    GPIOB_ODR = 0U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_miss < 1000U) g_miss++;
    GPIOB_ODR = (g_miss > 12U) ? 1U : 0U; /* > 120 us without pulse -> alarm */
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0=flow pulse input */
    GPIOB_CRL = 0x00000003UL; /* PB0=LOW_FLOW_ALARM */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex160: Flow-Meter Pulse Rate Alarm (EXTI0 + TIM2 + 2N2222 24V Alarm Relay)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_flw] [d_alm] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_flw] [d_flw] a2d
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

* Paddlewheel pulses 0..420u (40u period), then flow stops
Vflw v_flw 0 PWL(0 0 20u 3.3 40u 0 60u 3.3 80u 0 100u 3.3 120u 0 140u 3.3 160u 0 180u 3.3 200u 0 220u 3.3 240u 0 260u 3.3 280u 0 300u 3.3 320u 0 340u 3.3 360u 0 380u 3.3 400u 0 1.2m 0)

* 2N2222 low-side 24V alarm buzzer/relay coil driver w/ flyback diode
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rb_a v_alm v_ab 1k
Qa v_ad v_ab 0 Q2N2222
La v_24 v_an 400u
Rsa v_an v_ad 240
Da v_ad v_24 d_fly

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_flw) v(v_alm) v(v_ad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_alm, v_ad = ys
        a_flow = val_at(t, v_alm, 250e-6)
        a_stop = val_at(t, v_alm, 1.15e-3)
        d_flow = val_at(t, v_ad, 250e-6)
        d_stop = val_at(t, v_ad, 1.15e-3)
        ok = (a_flow < 0.3) and (a_stop > 3.0) and (d_flow > 22.0) and (d_stop < 1.5)
        return ok, f"flow={a_flow:.2f}V(Vd={d_flow:.1f}V), stop={a_stop:.2f}V(Vd={d_stop:.2f}V)"

    return build_and_run(160, SUITE, "flow_pulse_alarm", "Flow Alarm (EXTI0+TIM2+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 161: Industrial 0-10V analog output (TIM2 + DMA1_CH1 + DAC0 x 3.03 + 2N2222)
# ---------------------------------------------------------------------------
def ex161_analog_0_10v_cal() -> ExampleResult:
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
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2 + DAC */
    GPIOA_CRL = 0x00000003UL;               /* PA0=HIGH_RANGE */
    DAC_CR = 1UL;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t last = 99999U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t cmd = sum >> 2;
        uint32_t code = 0U;
        if (cmd > 2700U)      code = 4095U; /* 3.30V -> 10.0V */
        else if (cmd > 1200U) code = 2048U; /* 1.65V -> 5.0V */
        if (code != last) {
            DAC_DHR12R1 = code;
            last = code;
        }
        GPIOA_ODR = (code >= 2048U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex161: Industrial 0-10V Analog Output Calibrator (TIM2 + DMA1 + DAC0 x 3.03 + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

* 0..250u: 0.4V (0%), 250..550u: 1.65V (50%), 550..850u: 2.8V (100%) + RC AA filter
Vcmd v_src 0 PWL(0 0.4 240u 0.4 250u 1.65 540u 1.65 550u 2.8 850u 2.8)
Raa v_src v_cmd 1k
Caa v_cmd 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cmd] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* Non-inverting precision gain stage x 3.03 -> 0..10V output
Eamp v_10v 0 v_dac0 0 3.03
Rload v_10v 0 10k

* 2N2222 open-collector 24V high-range indicator lamp driven by PA0
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
Rb_ind v_hi v_ib 1k
Qind v_ind v_ib 0 Q2N2222
Rl_ind v_24 v_ind 1k

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_10v) v(v_ind)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v10, vind = ys
        c0 = val_at(t, v10, 150e-6)
        c5 = val_at(t, v10, 420e-6)
        c10 = val_at(t, v10, 720e-6)
        i0 = val_at(t, vind, 150e-6)
        i10 = val_at(t, vind, 720e-6)
        ok = (c0 < 0.3) and (4.7 < c5 < 5.3) and (9.6 < c10 < 10.3) and (i0 > 22.0) and (i10 < 1.0)
        return ok, f"0%={c0:.2f}V, 50%={c5:.2f}V, 100%={c10:.2f}V, ind={i0:.1f}V->{i10:.2f}V"

    return build_and_run(161, SUITE, "analog_0_10v_cal", "0-10V Cal (DMA1+DAC+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 162: 3-phase mains under-voltage monitor (TIM2 + DMA1 CH0..2 + 2N2222)
# ---------------------------------------------------------------------------
def ex162_three_phase_uv() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_dma_buf[3];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = g_ch;
    g_ch = (g_ch + 1U) % 3U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000033UL;               /* PB0=UV_FAULT, PB1=PHB_FAULT */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = 3U;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U; /* 100 kSa/s cycling CH0->CH1->CH2 */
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
        uint32_t va = g_dma_buf[0] & 0x0FFFU;
        uint32_t vb = g_dma_buf[1] & 0x0FFFU;
        uint32_t vc = g_dma_buf[2] & 0x0FFFU;
        uint32_t o = 0U;
        if (va < 1861U || vb < 1861U || vc < 1861U) o |= 0x01U;
        if (vb < 1861U) o |= 0x02U;
        GPIOB_ODR = o;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex162: 3-Phase Mains Under-Voltage Monitor (TIM2 + DMA1 CH0..2 + 2N2222 Relay)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_uv d_phb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_uv d_phb] [v_uv v_phb] d2a
Ru v_uv 0 100k
Rb v_phb 0 100k

Vpha v_pha_s 0 DC 2.2
Vphb v_phb_s 0 PWL(0 2.2 280u 2.2 300u 0.9 580u 0.9 600u 2.2 850u 2.2)
Vphc v_phc_s 0 DC 2.2
Raa0 v_pha_s v_pha 1k
Caa0 v_pha 0 2.2n
Raa1 v_phb_s v_phb_in 1k
Caa1 v_phb_in 0 2.2n
Raa2 v_phc_s v_phc 1k
Caa2 v_phc 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_pha] v_m0 jit_adc0
a_adc1 [v_phb_in] v_m1 jit_adc1
a_adc2 [v_phc] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

* 2N2222 low-side 24V UV-fault relay coil w/ flyback diode
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rb_u v_uv v_ub 1k
Qu v_ud v_ub 0 Q2N2222
Lu v_24 v_un 400u
Rsu v_un v_ud 240
Du v_ud v_24 d_fly

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_uv) v(v_phb) v(v_ud)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_uv, v_phb, v_ud = ys
        ok1 = val_at(t, v_uv, 150e-6) < 0.3 and val_at(t, v_phb, 150e-6) < 0.3 and val_at(t, v_ud, 150e-6) > 22.0
        ok2 = val_at(t, v_uv, 450e-6) > 3.0 and val_at(t, v_phb, 450e-6) > 3.0 and val_at(t, v_ud, 450e-6) < 1.5
        ok3 = val_at(t, v_uv, 750e-6) < 0.3 and val_at(t, v_phb, 750e-6) < 0.3 and val_at(t, v_ud, 750e-6) > 22.0
        return (ok1 and ok2 and ok3), f"norm={ok1}, sag={ok2}, recover={ok3}"

    return build_and_run(162, SUITE, "three_phase_uv", "3-Phase UV (DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 163: Motor soft-starter SCR ramp (TIM2 + DMA1_CH1 + IRFZ44N 24V enable)
# ---------------------------------------------------------------------------
def ex163_soft_starter_scr() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2 + DAC */
    GPIOB_CRL = 0x00000003UL;               /* PB0=RUN_LED / contactor gate */
    DAC_CR = 1UL;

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
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t firing = 0U;
    uint32_t last = 99999U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t start = ((sum >> 2) > 1861U) ? 1U : 0U;
        if (start) {
            GPIOB_ODR = 1U;
            if (firing < 3600U) {
                firing += 160U;
            }
        } else {
            GPIOB_ODR = 0U;
            firing = 0U;
        }
        if (firing != last) {
            DAC_DHR12R1 = firing;
            last = firing;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex163: Motor Soft-Starter SCR Ramp (TIM2 + DMA1_CH1 + IRFZ44N 24V Switch)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_run] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_run] [v_run] d2a
Rr v_run 0 100k

* RC anti-alias filter on start command into vioarm_adc0
Vstart v_st_raw 0 PWL(0 0 100u 0 110u 3.3 1.2m 3.3)
Raa v_st_raw v_start 1k
Caa v_start 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_start] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_scr jit_dac0
Rlp v_scr v_mtr 1k
Clp v_mtr 0 22n

* IRFZ44N VDMOS 24V soft-starter bypass switch (12V gate driver controlled by PB0)
V24 v_24 0 DC 24
{_VDMOS_IRFZ44N_MODEL}
B_gd v_gd 0 V = 12.0 * (0.5 + 0.5 * tanh(10 * (V(v_run) - 1.65)))
Rg v_gd v_g 10
Msw v_ld_ret v_g 0 0 IRFZ44N
Rload v_24 v_ld_ret 24

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_run) v(v_mtr) v(v_ld_ret)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_run, v_mtr, v_ld = ys
        m0 = val_at(t, v_mtr, 60e-6)
        mmid = val_at(t, v_mtr, 450e-6)
        mend = val_at(t, v_mtr, 1.15e-3)
        r_end = val_at(t, v_run, 1.15e-3)
        ld_off = val_at(t, v_ld, 60e-6)
        ld_on = val_at(t, v_ld, 1.15e-3)
        ok = (m0 < 0.2) and (0.3 < mmid < mend) and (mend > 2.3) and (r_end > 3.0) and (ld_off > 20.0) and (ld_on < 2.0)
        return ok, f"M0={m0:.2f}, Mmid={mmid:.2f}, Mend={mend:.2f}, Vd={ld_on:.2f}V"

    return build_and_run(163, SUITE, "soft_starter_scr", "Soft-Starter (DMA1+IRFZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 164: Compressor pressure hysteresis (TIM2 + DMA1 + 4-20mA + VSWITCH 24V)
# ---------------------------------------------------------------------------
def ex164_compressor_hysteresis() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000003UL;               /* PB0=COMP_ON */
    GPIOB_ODR = 1U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t on = 1U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t p = sum >> 2;
        if (p < 1489U) {        /* < 1.2V cut-in */
            on = 1U;
        } else if (p > 2979U) { /* > 2.4V cut-out */
            on = 0U;
        }
        GPIOB_ODR = on;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex164: Compressor Pressure Hysteresis (TIM2 + DMA1 + 4-20mA + VSWITCH 24V)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_comp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_comp] [v_comp] d2a
Rc v_comp 0 100k

* 4-20 mA pressure transducer (6mA -> 18mA -> 6mA across 150 ohm shunt = 0.9V -> 2.7V -> 0.9V) + RC AA
Ip 0 v_shunt PWL(0 6m 450u 18m 900u 6m)
Rshunt v_shunt 0 150
Raa v_shunt v_p 1k
Caa v_p 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* Fixed VSWITCH 24V compressor contactor controlled by PB0
V24 v_24 0 DC 24
{_SW_RLY_MODEL}
Scomp v_24 v_load v_comp 0 sw_rly
Rload v_load 0 100

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_comp) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vl = ys
        c_low = val_at(t, vc, 50e-6)
        c_mid_up = val_at(t, vc, 230e-6)
        c_high = val_at(t, vc, 480e-6)
        c_mid_dn = val_at(t, vc, 670e-6)
        c_low2 = val_at(t, vc, 885e-6)
        l_on = val_at(t, vl, 50e-6)
        l_off = val_at(t, vl, 480e-6)
        ok = (
            (c_low > 3.0) and (c_mid_up > 3.0) and (c_high < 0.3) and (c_mid_dn < 0.3) and (c_low2 > 3.0)
            and (l_on > 22.0) and (l_off < 1.0)
        )
        return ok, f"on={l_on:.1f}V, midUp={c_mid_up:.1f}V, off={l_off:.1f}V, midDn={c_mid_dn:.1f}V, on2={c_low2:.1f}V"

    return build_and_run(164, SUITE, "compressor_hysteresis", "Compressor (DMA1+4-20mA+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 165: Vibration accelerometer bearing-wear RMS alarm (TIM2 + DMA1 + 2N2222)
# ---------------------------------------------------------------------------
def ex165_vibration_rms_alarm() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000003UL;               /* PB0=VIB_ALARM */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t env = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            int32_t s = (int32_t)(g_dma_buf[i] & 0x0FFFU) - 2048;
            uint32_t mag = (uint32_t)((s < 0) ? -s : s);
            env = (env * 7U + mag) >> 3;
        }
        GPIOB_ODR = (env > 450U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex165: Vibration Bearing-Wear RMS Alarm (TIM2 + DMA1 + RC AA + 2N2222 Beacon)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_alm] [v_alm] d2a
Ra v_alm 0 100k

* Quiet baseline 0..350u (1.65V DC), then strong bearing vibration (1.65V +/- 1.0V at 15kHz) + RC AA
Vbase v_b 0 DC 1.65
Vvib v_src v_b SIN(0 1.0 15k 350u)
Raa v_src v_acc 1k
Caa v_acc 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_acc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 2N2222 low-side 24V alarm beacon coil driver w/ flyback diode
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rb_a v_alm v_ab 1k
Qa v_ad v_ab 0 Q2N2222
La v_24 v_an 400u
Rsa v_an v_ad 240
Da v_ad v_24 d_fly

.tran 3u 1.0m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_acc) v(v_alm) v(v_ad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_alm, v_ad = ys
        a_quiet = val_at(t, v_alm, 250e-6)
        a_vib = avg_in(t, v_alm, 650e-6, 980e-6)
        d_quiet = val_at(t, v_ad, 250e-6)
        d_vib = avg_in(t, v_ad, 650e-6, 980e-6)
        ok = (a_quiet < 0.3) and (a_vib > 2.2) and (d_quiet > 22.0) and (d_vib < 8.0)
        return ok, f"quiet={a_quiet:.2f}V(Vd={d_quiet:.1f}V), vib_avg={a_vib:.2f}V(Vd={d_vib:.1f}V)"

    return build_and_run(165, SUITE, "vibration_rms_alarm", "Vibration RMS (DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 166: Ultrasonic tank-level 4-zone bargraph (TIM2 + DMA1_CH1 + 2N2222)
# ---------------------------------------------------------------------------
def ex166_ultrasonic_bargraph() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00003333UL;               /* PB0..PB3 bargraph */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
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
        uint32_t v = sum >> 2;
        uint32_t bar = 0U;
        if (v > 744U)  bar |= 0x01U; /* > 0.6V */
        if (v > 1613U) bar |= 0x02U; /* > 1.3V */
        if (v > 2482U) bar |= 0x04U; /* > 2.0V */
        if (v > 3226U) bar |= 0x08U; /* > 2.6V */
        GPIOB_ODR = bar;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex166: Ultrasonic Tank-Level Bargraph (TIM2 + DMA1 + RC AA + 2N2222 High-Alarm)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
Rb0 v_b0 0 100k
Rb1 v_b1 0 100k
Rb2 v_b2 0 100k
Rb3 v_b3 0 100k

Vlvl v_lvl_s 0 PWL(0 0.2 900u 3.0)
Raa v_lvl_s v_lvl 1k
Caa v_lvl 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 2N2222 open-collector 24V full-tank indicator driven by PB3
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
Rb_hi v_b3 v_hb 1k
Qhi v_hd v_hb 0 Q2N2222
Rl_hi v_24 v_hd 1k

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_b0) v(v_b1) v(v_b2) v(v_b3) v(v_hd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        bars = ys[:4]
        v_hd = ys[4]
        def count_at(ts: float) -> int:
            return sum(1 for y in bars if val_at(t, y, ts) > 2.0)

        c0 = count_at(60e-6)
        c1 = count_at(260e-6)
        c2 = count_at(480e-6)
        c3 = count_at(700e-6)
        c4 = count_at(860e-6)
        hd_hi = val_at(t, v_hd, 860e-6)
        ok = (c0 == 0) and (c1 == 1) and (c2 == 2) and (c3 == 3) and (c4 == 4) and (hd_hi < 1.0)
        return ok, f"bars=[{c0},{c1},{c2},{c3},{c4}], hi_d={hd_hi:.2f}V"

    return build_and_run(166, SUITE, "ultrasonic_bargraph", "Ultrasonic Bar (DMA1+2N2222)", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 167: Inductive proximity batch-of-4 counter (EXTI0 + 2N2222 opto + IRLZ44N)
# ---------------------------------------------------------------------------
def ex167_inductive_batch_cnt() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_cnt = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: 2N2222 opto-coupler pulls PA0 LOW on each 24V proximity pulse */
    g_cnt++;
    if (g_cnt >= 4U) {
        GPIOB_ODR = 0x03U; /* BATCH_FULL=1, DIVERT=1 */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    GPIOB_ODR = (g_cnt >= 4U) ? 0x03U : 0x00U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0=opto-isolated proximity input */
    GPIOB_CRL = 0x00000033UL; /* PB0=BATCH_FULL, PB1=DIVERT */
    GPIOB_ODR = 0U;

    /* Falling edge on PA0 (active-low NPN opto-coupler output) */
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex167: Inductive Batch-of-4 Counter (EXTI0 + 2N2222 Opto + IRLZ44N 24V Diverter)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_prox] [d_full d_div] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_prox] [d_prox] a2d
a_out [d_full d_div] [v_full v_div] d2a
Rf v_full 0 100k
Rd v_div 0 100k

* 5x 24V proximity sensor pulses: 100u, 220u, 340u, 460u (batch!), 580u
Vprox24 v_p24 0 PWL(0 0 90u 0 100u 24 140u 24 150u 0 210u 0 220u 24 260u 24 270u 0 330u 0 340u 24 380u 24 390u 0 450u 0 460u 24 500u 24 510u 0 570u 0 580u 24 620u 24 630u 0 800u 0)

* 2N2222 opto-coupler NPN front-end (24V -> 3.3V active-low into PA0)
V3v3 v_3v3 0 DC 3.3
{_Q2N2222_MODEL}
Rbp v_p24 v_bp 10k
Qp v_prox v_bp 0 Q2N2222
Rpup v_3v3 v_prox 4.7k

* IRLZ44N VDMOS 24V diverter solenoid driver w/ flyback diode
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
{_DFLY_MODEL}
Rg_d v_div v_dg 22
Mdiv v_dd v_dg 0 0 IRLZ44N
Ldiv v_24 v_dn 300u
Rdiv v_dn v_dd 24
Dfly v_dd v_24 d_fly

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_prox) v(v_full) v(v_div) v(v_dd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_full, v_div, v_dd = ys
        b3 = val_at(t, v_full, 410e-6)
        b4 = val_at(t, v_full, 540e-6)
        d4 = val_at(t, v_div, 540e-6)
        dd_off = val_at(t, v_dd, 410e-6)
        dd_on = val_at(t, v_dd, 540e-6)
        ok = (b3 < 0.3) and (b4 > 3.0) and (d4 > 3.0) and (dd_off > 20.0) and (dd_on < 2.0)
        return ok, f"after3={b3:.2f}V, after4={b4:.2f}V, div_d={dd_on:.2f}V"

    return build_and_run(167, SUITE, "inductive_batch_cnt", "Batch-of-4 (EXTI0+Opto+IRLZ44N)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 168: Optical encoder conveyor jam detector (EXTI0 + TIM2 + VSWITCH 24V)
# ---------------------------------------------------------------------------
def ex168_encoder_jam_detect() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_miss = 0U;
static volatile uint32_t g_jam = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: rising-edge optical encoder pulse on PA0 */
    g_miss = 0U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_miss < 1000U) g_miss++;
    if (g_miss > 12U) {
        g_jam = 1U; /* > 120 us without encoder edge -> latch jam */
    }
    GPIOB_ODR = g_jam ? 0x01U : 0x02U; /* PB0=JAM_ALARM, PB1=CONV_EN */
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0=encoder input */
    GPIOB_CRL = 0x00000033UL; /* PB0=JAM_ALARM, PB1=CONV_EN */
    GPIOB_ODR = 0x02U;        /* Conveyor enabled at boot */

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex168: Optical Encoder Jam Detector (EXTI0 + TIM2 + VSWITCH 24V Contactor)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_enc] [d_jam d_en] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_enc] [d_enc] a2d
a_out [d_jam d_en] [v_jam v_en] d2a
Rj v_jam 0 100k
Re v_en 0 100k

* Encoder spins 0..400u, then jams (stays low)
Venc v_enc 0 PWL(0 0 20u 3.3 40u 0 60u 3.3 80u 0 100u 3.3 120u 0 140u 3.3 160u 0 180u 3.3 200u 0 220u 3.3 240u 0 260u 3.3 280u 0 300u 3.3 320u 0 340u 3.3 360u 0 380u 3.3 400u 0 1.2m 0)

* Fixed VSWITCH 24V conveyor safety contactor controlled by PB1 (CONV_EN)
V24 v_24 0 DC 24
{_SW_RLY_MODEL}
Sconv v_24 v_load v_en 0 sw_rly
Rload v_load 0 100

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_enc) v(v_jam) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_jam, v_load = ys
        j_run = val_at(t, v_jam, 250e-6)
        l_run = val_at(t, v_load, 250e-6)
        j_end = val_at(t, v_jam, 1.15e-3)
        l_end = val_at(t, v_load, 1.15e-3)
        ok = (j_run < 0.3) and (l_run > 22.0) and (j_end > 3.0) and (l_end < 1.0)
        return ok, f"run:jam={j_run:.1f}V/load={l_run:.1f}V, jam:alm={j_end:.1f}V/load={l_end:.1f}V"

    return build_and_run(168, SUITE, "encoder_jam_detect", "Encoder Jam (EXTI0+TIM2+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 169: Heat-exchanger differential temp (TIM2 + DMA1_CH1 + IRLZ44N valve)
# ---------------------------------------------------------------------------
def ex169_hx_diff_temp() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_dma_buf[2];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = g_ch;
    g_ch ^= 1U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000003UL;               /* PB0=COOL_VALVE */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = 2U;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U; /* 100 kSa/s alternating CH0/CH1 -> 20 us pair */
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
        int32_t tin = (int32_t)(g_dma_buf[0] & 0x0FFFU);
        int32_t tout = (int32_t)(g_dma_buf[1] & 0x0FFFU);
        int32_t dt = tin - tout;
        GPIOB_ODR = (dt > 620) ? 1U : 0U; /* > 0.5V delta */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex169: Heat-Exchanger dT Controller (TIM2 + DMA1 CH0/1 + RC AA + IRLZ44N)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0"] delay=1n)
a_mcu null [d_cool] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_cool] [v_cool] d2a
Rc v_cool 0 100k

Vtin v_tin_s 0 PWL(0 1.5 240u 1.5 260u 2.5 540u 2.5 560u 1.6 850u 1.6)
Vtout v_tout_s 0 DC 1.3
Raa0 v_tin_s v_tin 1k
Caa0 v_tin 0 2.2n
Raa1 v_tout_s v_tout 1k
Caa1 v_tout 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_tin] v_m0 jit_adc0
a_adc1 [v_tout] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

* IRLZ44N VDMOS low-side 24V cooling solenoid valve w/ flyback diode
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
{_DFLY_MODEL}
Rg_v v_cool v_vg 100
Rpd_v v_vg 0 100k
Mv v_vd v_vg 0 0 IRLZ44N
Lv v_24 v_vn 400u
Rsv v_vn v_vd 24
Dv v_vd v_24 d_fly

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_tin) v(v_cool) v(v_vd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vd = ys
        c1 = val_at(t, vc, 120e-6)
        c2 = val_at(t, vc, 400e-6)
        c3 = val_at(t, vc, 720e-6)
        d2 = val_at(t, vd, 400e-6)
        ok = (c1 < 0.3) and (c2 > 3.0) and (c3 < 0.3) and (d2 < 2.0)
        return ok, f"low_dT={c1:.2f}V, high_dT={c2:.2f}V(Vd={d2:.2f}V), recover={c3:.2f}V"

    return build_and_run(169, SUITE, "hx_diff_temp", "HX dT (TIM2+DMA1+IRLZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 170: Chemical dosing peristaltic pump timed pulse (EXTI0 + TIM2 + IRLZ44N)
# ---------------------------------------------------------------------------
def ex170_dosing_pump_pulse() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
static volatile uint32_t g_rem = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: rising-edge dose trigger on PA0 */
    if (g_rem == 0U) {
        g_rem = 30U; /* 30 x 10 us = 300 us dosed pulse */
        GPIOB_ODR = 1U;
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_rem > 0U) {
        g_rem--;
        GPIOB_ODR = (g_rem > 0U) ? 1U : 0U;
    } else {
        GPIOB_ODR = 0U;
    }
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0=TRIG input */
    GPIOB_CRL = 0x00000003UL; /* PB0=PUMP_PULSE */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 9U; /* 10 us tick */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex170: Chemical Dosing Pump Timed Pulse (EXTI0 + TIM2 + IRLZ44N Solenoid)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_trig] [d_pump] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_trig] [d_trig] a2d
a_out [d_pump] [v_pump] d2a
Rp v_pump 0 100k

Vtrig v_trig 0 PWL(0 0 110u 0 120u 3.3 170u 3.3 180u 0 1.2m 0)

* IRLZ44N VDMOS low-side 24V peristaltic pump coil driver w/ flyback diode
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
{_DFLY_MODEL}
Rg_p v_pump v_pg 100
Rpd_p v_pg 0 100k
Mp v_pd v_pg 0 0 IRLZ44N
Lp v_24 v_pn 400u
Rsp v_pn v_pd 24
Dp v_pd v_24 d_fly

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_trig) v(v_pump) v(v_pd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vp, vd = ys
        p_pre = val_at(t, vp, 60e-6)
        p_peak = float(np.max(vp[(t >= 110e-6) & (t <= 600e-6)]))
        p_post = val_at(t, vp, 1.15e-3)
        d_on = val_at(t, vd, 250e-6)
        d_post = val_at(t, vd, 1.15e-3)
        ok = (p_pre < 0.3) and (p_peak > 3.0) and (p_post < 0.3) and (d_on < 2.0) and (d_post > 22.0)
        return ok, f"pre={p_pre:.2f}V, peak={p_peak:.2f}V(Vd={d_on:.2f}V), post={p_post:.2f}V(Vd={d_post:.1f}V)"

    return build_and_run(170, SUITE, "dosing_pump_pulse", "Dosing Pump (EXTI0+TIM2+IRLZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 171: Welding arc-current over-duty thermal protection (TIM2 + DMA1 + VSWITCH)
# ---------------------------------------------------------------------------
def ex171_welding_overduty() -> ExampleResult:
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
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000033UL;               /* PB0=THERMAL_TRIP, PB1=ARC_EN */
    GPIOB_ODR = 0x02U;                      /* ARC_EN=1 at boot */

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us 4-sample DMA1 window */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t heat = 0U;
    uint32_t trip = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_LEN; i++) {
            sum += g_dma_buf[i] & 0x0FFFU;
        }
        uint32_t i_w = sum >> 2;
        if (!trip) {
            if (i_w > 1861U) { /* > 1.5V welding arc */
                heat += 4U;
            } else if (heat > 0U) {
                heat--;
            }
            if (heat >= 48U) { /* ~240 us sustained arc -> thermal trip */
                trip = 1U;
            }
        }
        GPIOB_ODR = trip ? 0x01U : 0x02U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex171: Welding Arc Over-Duty Thermal Protect (TIM2 + DMA1 + RC AA + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_trip d_en] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_trip d_en] [v_trip v_en] d2a
Rt v_trip 0 100k
Re v_en 0 100k

* Arc idle 0..150u, high current weld 150u..1.1m + RC AA filter
Viw v_iw_s 0 PWL(0 0.2 140u 0.2 150u 2.8 1.1m 2.8)
Raa v_iw_s v_iw 1k
Caa v_iw 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_iw] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* Fixed VSWITCH 24V welding arc contactor controlled by PB1 (ARC_EN)
V24 v_24 0 DC 24
{_SW_RLY_MODEL}
Sarc v_24 v_load v_en 0 sw_rly
Rload v_load 0 100

.tran 3u 1.1m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_trip) v(v_en) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vt, ve, vl = ys
        ok1 = val_at(t, vt, 100e-6) < 0.3 and val_at(t, ve, 100e-6) > 3.0 and val_at(t, vl, 100e-6) > 22.0
        ok2 = val_at(t, vt, 1.05e-3) > 3.0 and val_at(t, ve, 1.05e-3) < 0.3 and val_at(t, vl, 1.05e-3) < 1.0
        return (ok1 and ok2), f"idle_ok={ok1}, thermal_trip={ok2}"

    return build_and_run(171, SUITE, "welding_overduty", "Welding Over-Duty (DMA1+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 172: Kiln 2-zone independent temp controllers (TIM2 + DMA1 + 2x IRLZ44N)
# ---------------------------------------------------------------------------
def ex172_kiln_2zone_ctrl() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_dma_buf[2];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = g_ch;
    g_ch ^= 1U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000033UL;               /* PB0=HTR1, PB1=HTR2 */
    GPIOB_ODR = 0U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = 2U;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U;
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    uint32_t h1 = 0U, h2 = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0U) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t t1 = g_dma_buf[0] & 0x0FFFU;
        uint32_t t2 = g_dma_buf[1] & 0x0FFFU;
        if (t1 < 1737U) h1 = 1U;
        else if (t1 > 2110U) h1 = 0U;
        if (t2 < 1737U) h2 = 1U;
        else if (t2 > 2110U) h2 = 0U;
        GPIOB_ODR = (h2 << 1) | h1;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex172: Kiln 2-Zone Temp Controllers (TIM2 + DMA1 CH0/1 + 2x IRLZ44N Heaters)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_h1 d_h2] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_h1 d_h2] [v_h1 v_h2] d2a
R1 v_h1 0 100k
R2 v_h2 0 100k

* Zone 1: cold->hot; Zone 2: hot->cold (independent!) + RC AA filters
Vt1 v_t1_s 0 PWL(0 1.0 380u 1.0 420u 2.4 850u 2.4)
Vt2 v_t2_s 0 PWL(0 2.4 380u 2.4 420u 1.0 850u 1.0)
Raa0 v_t1_s v_t1 1k
Caa0 v_t1 0 2.2n
Raa1 v_t2_s v_t2 1k
Caa1 v_t2 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_t1] v_m0 jit_adc0
a_adc1 [v_t2] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

* Dual IRLZ44N VDMOS low-side 24V resistive kiln heater drivers
V24 v_24 0 DC 24
{_VDMOS_IRLZ44N_MODEL}
Rg1 v_h1 v_g1 100
Rpd1 v_g1 0 100k
M1 v_d1 v_g1 0 0 IRLZ44N
Rh1 v_24 v_d1 24
Rg2 v_h2 v_g2 100
Rpd2 v_g2 0 100k
M2 v_d2 v_g2 0 0 IRLZ44N
Rh2 v_24 v_d2 24

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_h1) v(v_h2) v(v_d1) v(v_d2)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vh1, vh2, vd1, vd2 = ys
        ok1 = (
            val_at(t, vh1, 200e-6) > 3.0 and val_at(t, vh2, 200e-6) < 0.3
            and val_at(t, vd1, 200e-6) < 1.0 and val_at(t, vd2, 200e-6) > 22.0
        )
        ok2 = (
            val_at(t, vh1, 650e-6) < 0.3 and val_at(t, vh2, 650e-6) > 3.0
            and val_at(t, vd1, 650e-6) > 22.0 and val_at(t, vd2, 650e-6) < 1.0
        )
        return (ok1 and ok2), f"phase1(H1=1,H2=0)={ok1}, phase2(H1=0,H2=1)={ok2}"

    return build_and_run(172, SUITE, "kiln_2zone_ctrl", "Kiln 2-Zone (DMA1+2xIRLZ44N)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 173: Vacuum chamber pump-down & vent sequencer (EXTI0 + TIM2 + DMA1 + 2N2222)
# ---------------------------------------------------------------------------
def ex173_vacuum_chamber_seq() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_EXTI0_TIM2 + r"""
#define CAP_LEN 4U
static volatile uint16_t g_dma_buf[CAP_LEN];
static volatile uint32_t g_req = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C: rising or falling edge of pump request PA0 */
    g_req = GPIOA_IDR & 1UL;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);                          /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9);/* GPIOA + GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);                          /* TIM2 */
    GPIOA_CRL = 0x00000004UL;                           /* PA0=REQ input */
    GPIOB_CRL = 0x00000333UL;                           /* PB0=PUMP, PB1=VENT, PB2=VAC_OK */
    GPIOB_ODR = 0x02U;                                  /* VENT=1 at boot */

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC = 7U;
    TIM2_ARR = 4U; /* 200 kSa/s -> 20 us DMA1 window */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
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
        uint32_t p = sum >> 2;
        if (g_req) {
            if (p > 1241U) { /* > 1.0V still high pressure */
                GPIOB_ODR = 0x01U; /* PUMP=1, VENT=0, VAC_OK=0 */
            } else {
                GPIOB_ODR = 0x04U; /* PUMP=0, VENT=0, VAC_OK=1 */
            }
        } else {
            GPIOB_ODR = 0x02U; /* VENT=1 */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex173: Vacuum Chamber Sequencer (EXTI0 + TIM2 + DMA1 + 2N2222 Valves)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_req] [d_pump d_vent d_ok] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_req] [d_req] a2d
a_out [d_pump d_vent d_ok] [v_pump v_vent v_ok] d2a
Rp v_pump 0 100k
Rv v_vent 0 100k
Ro v_ok 0 100k

Vreq v_req 0 PWL(0 0 90u 0 100u 3.3 640u 3.3 650u 0 900u 0)
Vp v_ps 0 PWL(0 2.8 100u 2.8 360u 0.5 640u 0.5 850u 2.8)
Raa v_ps v_p 1k
Caa v_p 0 2.2n
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 2N2222 24V solenoid valve drivers w/ flyback diodes (PUMP & VENT)
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rbp v_pump v_pb 1k
Qp v_pd v_pb 0 Q2N2222
Lp v_24 v_pn 400u
Rsp v_pn v_pd 240
Dp v_pd v_24 d_fly
Rbv v_vent v_vb 1k
Qv v_vd v_vb 0 Q2N2222
Lv v_24 v_vn 400u
Rsv v_vn v_vd 240
Dv v_vd v_24 d_fly

.tran 3u 900u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_pump) v(v_vent) v(v_ok) v(v_pd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vp, vv, vo, vpd = ys
        ok1 = val_at(t, vv, 50e-6) > 3.0 and val_at(t, vp, 50e-6) < 0.3
        ok2 = val_at(t, vp, 180e-6) > 3.0 and val_at(t, vv, 180e-6) < 0.3 and val_at(t, vpd, 180e-6) < 1.5
        ok3 = val_at(t, vo, 500e-6) > 3.0 and val_at(t, vp, 500e-6) < 0.3 and val_at(t, vpd, 500e-6) > 22.0
        ok4 = val_at(t, vv, 800e-6) > 3.0 and val_at(t, vo, 800e-6) < 0.3
        return (ok1 and ok2 and ok3 and ok4), f"vent0={ok1}, pump={ok2}, vacOK={ok3}, vent1={ok4}"

    return build_and_run(173, SUITE, "vacuum_chamber_seq", "Vacuum Seq (EXTI0+DMA1+2N2222)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 174: Cleanroom dP positive-seal alarm (TIM2 + DMA1_CH1 + 2N2222 beacon)
# ---------------------------------------------------------------------------
def ex174_cleanroom_dp_alarm() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
static volatile uint16_t g_dma_buf[2];
static volatile uint32_t g_ch = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_SQR3 = g_ch;
    g_ch ^= 1U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 3) | (1UL << 9); /* GPIOB + ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOB_CRL = 0x00000033UL;               /* PB0=SEAL_OK, PB1=SEAL_ALARM */
    GPIOB_ODR = 0x01U;

    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_dma_buf[0];
    DMA1_CNDTR1 = 2U;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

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
        int32_t room = (int32_t)(g_dma_buf[0] & 0x0FFFU);
        int32_t corr = (int32_t)(g_dma_buf[1] & 0x0FFFU);
        if ((room - corr) > 372) { /* > 0.3V positive pressure */
            GPIOB_ODR = 0x01U;
        } else {
            GPIOB_ODR = 0x02U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex174: Cleanroom dP Positive-Seal Alarm (TIM2 + DMA1 CH0/1 + 2N2222 Beacon)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_ok d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_out [d_ok d_alm] [v_ok v_alm] d2a
Ro v_ok 0 100k
Ra v_alm 0 100k

Vroom v_room_s 0 PWL(0 1.8 340u 1.8 360u 1.3 640u 1.3 660u 1.9 850u 1.9)
Vcorr v_corr_s 0 DC 1.2
Raa0 v_room_s v_room 1k
Caa0 v_room 0 2.2n
Raa1 v_corr_s v_corr 1k
Caa1 v_corr 0 2.2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_room] v_m0 jit_adc0
a_adc1 [v_corr] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

* 2N2222 low-side 24V seal-breach alarm beacon w/ flyback diode
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
{_DFLY_MODEL}
Rb_a v_alm v_ab 1k
Qa v_ad v_ab 0 Q2N2222
La v_24 v_an 400u
Rsa v_an v_ad 240
Da v_ad v_24 d_fly

.tran 3u 850u 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_ok) v(v_alm) v(v_ad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vo, va, vad = ys
        ok1 = val_at(t, vo, 200e-6) > 3.0 and val_at(t, va, 200e-6) < 0.3 and val_at(t, vad, 200e-6) > 22.0
        ok2 = val_at(t, vo, 500e-6) < 0.3 and val_at(t, va, 500e-6) > 3.0 and val_at(t, vad, 500e-6) < 1.5
        ok3 = val_at(t, vo, 760e-6) > 3.0 and val_at(t, va, 760e-6) < 0.3 and val_at(t, vad, 760e-6) > 22.0
        return (ok1 and ok2 and ok3), f"sealed={ok1}, breach={ok2}, restored={ok3}"

    return build_and_run(174, SUITE, "cleanroom_dp_alarm", "Cleanroom dP (DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 175: Industrial stack-light priority controller (TIM2 IRQ + 3x 2N2222 lamps)
# ---------------------------------------------------------------------------
def ex175_stack_light_priority() -> ExampleResult:
    c_code = _STM32_IRQ_DEFS + _VEC_TABLE_TIM2 + r"""
void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t idr = GPIOA_IDR;
    if (idr & 0x01U)      GPIOB_ODR = 0x01U; /* FAULT -> RED */
    else if (idr & 0x02U) GPIOB_ODR = 0x02U; /* WARN  -> AMBER */
    else if (idr & 0x04U) GPIOB_ODR = 0x04U; /* RUN   -> GREEN */
    else                  GPIOB_ODR = 0x00U;
}

void Reset_Handler(void) {
    init_data_bss();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000444UL;               /* PA0..PA2 inputs */
    GPIOB_CRL = 0x00000333UL;               /* PB0=RED, PB1=AMBER, PB2=GREEN */
    GPIOB_ODR = 0U;

    TIM2_PSC = 7U;
    TIM2_ARR = 9U; /* 100 kHz scan (10 us) */
    TIM2_EGR = 1U;
    TIM2_SR = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex175: Industrial Stack-Light Priority Controller (TIM2/WFI + 3x 2N2222 Lamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_flt d_wrn d_run] [d_red d_amb d_grn] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0 rise_delay=5n fall_delay=5n)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
a_in [v_flt v_wrn v_run] [d_flt d_wrn d_run] a2d
a_out [d_red d_amb d_grn] [v_red v_amb v_grn] d2a
Rr v_red 0 100k
Ra v_amb 0 100k
Rg v_grn 0 100k

* 0..150u: idle, 150..350u: RUN, 350..550u: WARN+RUN, 550..750u: FAULT+WARN+RUN, 750..900u: RUN
Vflt v_flt 0 PWL(0 0 540u 0 550u 3.3 740u 3.3 750u 0 900u 0)
Vwrn v_wrn 0 PWL(0 0 340u 0 350u 3.3 740u 3.3 750u 0 900u 0)
Vrun v_run 0 PWL(0 0 140u 0 150u 3.3 900u 3.3)

* 3x 2N2222 open-collector 24V stack-light lamp drivers
V24 v_24 0 DC 24
{_Q2N2222_MODEL}
Rbr v_red v_rb 1k
Qr v_rl v_rb 0 Q2N2222
Rlr v_24 v_rl 1k
Rba v_amb v_ab 1k
Qa v_al v_ab 0 Q2N2222
Rla v_24 v_al 1k
Rbg v_grn v_gb 1k
Qg v_gl v_gb 0 Q2N2222
Rlg v_24 v_gl 1k

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_red) v(v_amb) v(v_grn) v(v_rl) v(v_gl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vr, va, vg, vrl, vgl = ys
        ok0 = val_at(t, vr, 80e-6) < 0.3 and val_at(t, va, 80e-6) < 0.3 and val_at(t, vg, 80e-6) < 0.3
        ok1 = val_at(t, vr, 250e-6) < 0.3 and val_at(t, va, 250e-6) < 0.3 and val_at(t, vg, 250e-6) > 3.0 and val_at(t, vgl, 250e-6) < 1.0
        ok2 = val_at(t, vr, 450e-6) < 0.3 and val_at(t, va, 450e-6) > 3.0 and val_at(t, vg, 450e-6) < 0.3
        ok3 = val_at(t, vr, 650e-6) > 3.0 and val_at(t, va, 650e-6) < 0.3 and val_at(t, vg, 650e-6) < 0.3 and val_at(t, vrl, 650e-6) < 1.0
        ok4 = val_at(t, vr, 830e-6) < 0.3 and val_at(t, va, 830e-6) < 0.3 and val_at(t, vg, 830e-6) > 3.0 and val_at(t, vgl, 830e-6) < 1.0
        return (ok0 and ok1 and ok2 and ok3 and ok4), f"idle={ok0}, G={ok1}, A={ok2}, R={ok3}, G2={ok4}"

    return build_and_run(175, SUITE, "stack_light_priority", "Stack-Light (TIM2+3x2N2222)", c_code, netlist, 5, verify)


ALL_RUNNERS = [
    ex151_plc_24v_opto_in,
    ex152_estop_dual_relay,
    ex153_light_curtain_mute,
    ex154_vfd_soft_ramp,
    ex155_pneumatic_cyl_seq,
    ex156_tank_level_hysteresis,
    ex157_boiler_pressure_pi,
    ex158_batch_weight_hopper,
    ex159_turbidity_alarm,
    ex160_flow_pulse_alarm,
    ex161_analog_0_10v_cal,
    ex162_three_phase_uv,
    ex163_soft_starter_scr,
    ex164_compressor_hysteresis,
    ex165_vibration_rms_alarm,
    ex166_ultrasonic_bargraph,
    ex167_inductive_batch_cnt,
    ex168_encoder_jam_detect,
    ex169_hx_diff_temp,
    ex170_dosing_pump_pulse,
    ex171_welding_overduty,
    ex172_kiln_2zone_ctrl,
    ex173_vacuum_chamber_seq,
    ex174_cleanroom_dp_alarm,
    ex175_stack_light_priority,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
