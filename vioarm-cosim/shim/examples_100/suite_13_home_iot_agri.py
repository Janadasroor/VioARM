#!/usr/bin/env python3
"""Suite 13 (Examples 251-275): Smart Home, IoT, Appliances & Precision Agriculture.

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

SUITE = "suite_13_home_iot_agri"

# Shared verified SPICE device models (VioMATRIXC)
_SPICE_IRFZ44N = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 "
    "Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)
_SPICE_IRLZ44N = (
    ".model IRLZ44N VDMOS(Rg=2.5 Vto=1.8 Rd=22m Rs=10m Rb=10m Kp=20 "
    "Cgdmax=1.1n Cgdmin=60p Cgs=1.6n Cjo=1.0n Is=1e-11 mtriode=1.2)"
)
_SPICE_2N2222 = (
    ".model Q2N2222 NPN(Is=14.34f Xti=3 Eg=1.11 Vaf=74.03 Bf=255.9 "
    "Ne=1.307 Ise=14.34f Ikf=.2847 Rc=1 Cjc=7.3p Cje=22p Rb=10)"
)
_SPICE_DFLY = ".model D_fly D(Is=1e-9 N=1.5 Rs=0.05 Cjo=50p BV=60)"
_SPICE_VSWITCH = ".model sw_rly VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)"


def _stm32_head(exti0: bool = False, tim2: bool = False) -> str:
    exti0_decl = "void EXTI0_IRQHandler(void);" if exti0 else ""
    tim2_decl = "void TIM2_IRQHandler(void);" if tim2 else ""
    exti0_vec = "EXTI0_IRQHandler" if exti0 else "Default_Handler"
    tim2_vec = "TIM2_IRQHandler" if tim2 else "Default_Handler"
    return f"""\
#include <stdint.h>

#define REG32(addr)  (*(volatile uint32_t *)(addr))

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
#define GPIOB_CRH    REG32(0x40010C04UL)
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
void app_main(void);
static void Default_Handler(void) {{ for (;;) {{ __asm__ volatile("wfi"); }} }}
{exti0_decl}
{tim2_decl}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {{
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
    /* IRQ 0..5 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    /* IRQ 6: EXTI0 */
    (uint32_t){exti0_vec},
    /* IRQ 7..27 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    /* IRQ 28: TIM2 */
    (uint32_t){tim2_vec},
}};

static inline void sysclk_72mhz_init(void) {{
    FLASH_ACR = (1UL << 4) | 2UL;
    RCC_CR |= (1UL << 16);
    while ((RCC_CR & (1UL << 17)) == 0UL) {{}}
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);
    while ((RCC_CR & (1UL << 25)) == 0UL) {{}}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL;
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {{}}
}}

static inline void tim2_init_irq(uint32_t psc, uint32_t arr) {{
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC  = psc;
    TIM2_ARR  = arr;
    TIM2_EGR  = 1U;
    TIM2_SR   = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1U;
}}

static inline void dma1_ch1_adc_init(volatile uint16_t *buf, uint32_t len) {{
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 9);
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)buf;
    DMA1_CNDTR1 = len;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);
    ADC1_SQR3   = 0U;
    ADC1_CR2    = (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
    sysclk_72mhz_init();
    app_main();
    for (;;) {{ __asm__ volatile("wfi"); }}
}}
"""



def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


def _first_high(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0) -> float:
    mask = (t >= t0) & (y >= thresh)
    if not np.any(mask):
        return float("inf")
    return float(t[mask][0])


# ---------------------------------------------------------------------------
# 251: Smart thermostat (TIM2 IRQ 28 + DMA1_CH1 + WFI, Wheatstone NTC + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex251() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[4];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000033UL;  /* PA0=HEAT, PA1=COOL (50 MHz PP) */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 4U);
    /* TIM2 @ 100 kSa/s (10 us): 72 MHz / 8 = 9 MHz, ARR = 89 */
    tim2_init_irq(7U, 89U);

    uint32_t heat = 0U, cool = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t v = ((uint32_t)g_adc_buf[0] + g_adc_buf[1] + g_adc_buf[2] + g_adc_buf[3]) >> 2;
        /* Heat: ON < 1.35V (1675), OFF > 1.55V (1923) */
        if (v < 1675U) heat = 1U;
        else if (v > 1923U) heat = 0U;
        /* Cool: ON > 2.00V (2482), OFF < 1.80V (2234) */
        if (v > 2482U) cool = 1U;
        else if (v < 2234U) cool = 0U;
        if (heat) cool = 0U;
        GPIOA_ODR = (heat ? 1UL : 0UL) | (cool ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex251: Smart Thermostat (TIM2/DMA1/WFI + Wheatstone Bridge + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_heat d_cool] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_heat d_cool] [v_heat v_cool] d2a
Rh_pd v_heat 0 100k
Rc_pd v_cool 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* Ambient temperature Wheatstone bridge: cold(0.8V) -> deadband(1.65V) -> hot(2.5V) -> deadband(1.65V)
Vtemp v_temp_src 0 PWL(0 0.8  200u 0.8  240u 1.65  400u 1.65  440u 2.5  650u 2.5  690u 1.65  850u 1.65)
Rbr1 v_temp_src v_temp 470
Cbr1 v_temp 0 2.2n

* 2N2222 NPN relay drivers + 12V inductive coils + flyback diodes + VSWITCH load relays
Vsup v_sup 0 DC 12
Rbh v_heat v_bh 1k
Qh v_hc v_bh 0 Q2N2222
Lhr v_sup v_hn 100u
Rhr v_hn v_hc 120
Dfh v_hc v_sup D_fly

Rbc v_cool v_bc 1k
Qc v_cc v_bc 0 Q2N2222
Lcr v_sup v_cn 100u
Rcr v_cn v_cc 120
Dfc v_cc v_sup D_fly

* Relay contacts switched when coil energizes (v_sup - v_hc > 2V)
B_ch v_ch_ctl 0 V = V(v_sup) - V(v_hc)
B_cc v_cc_ctl 0 V = V(v_sup) - V(v_cc)
Sh v_sup v_hl v_ch_ctl 0 sw_rly
Rh_load v_hl 0 24
Sc v_sup v_cl v_cc_ctl 0 sw_rly
Rc_load v_cl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_heat) v(v_cool) v(v_hl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vc, vhl = ys
        h_cold, c_cold = val_at(t, vh, 190e-6), val_at(t, vc, 190e-6)
        h_mid, c_mid = val_at(t, vh, 350e-6), val_at(t, vc, 350e-6)
        h_hot, c_hot = val_at(t, vh, 580e-6), val_at(t, vc, 580e-6)
        hl_cold = val_at(t, vhl, 190e-6)
        ok = (h_cold > 3.0 and c_cold < 0.2 and hl_cold > 11.0
              and h_mid < 0.2 and c_mid < 0.2
              and h_hot < 0.2 and c_hot > 3.0)
        return ok, f"Cold=H:{h_cold:.1f}V/Ld:{hl_cold:.1f}V, Mid={h_mid:.1f}/{c_mid:.1f}V, Hot={h_hot:.1f}/{c_hot:.1f}V"

    return build_and_run(251, SUITE, "smart_thermostat", "Thermostat TIM2/DMA + 2N2222 + VSWITCH", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 252: Greenhouse humidity & misting relay (TIM2 + DMA1_CH1 + WFI + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex252() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[4];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=MIST, PA1=VENT */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 4U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t mist = 0U, vent = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t rh = ((uint32_t)g_adc_buf[0] + g_adc_buf[1] + g_adc_buf[2] + g_adc_buf[3]) >> 2;
        if (rh < 1490U) mist = 1U;       /* < 1.2V dry -> mist ON */
        else if (rh > 2110U) mist = 0U;  /* > 1.7V -> mist OFF */

        if (rh > 2730U) vent = 1U;       /* > 2.2V humid -> vent ON */
        else if (rh < 2358U) vent = 0U;  /* < 1.9V -> vent OFF */

        GPIOA_ODR = (mist ? 1UL : 0UL) | (vent ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex252: Greenhouse Humidity & Misting (TIM2/DMA1/WFI + RC Bridge + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_mist d_vent] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_mist d_vent] [v_mist v_vent] d2a
Rm_pd v_mist 0 100k
Rv_pd v_vent 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vrh v_rh_src 0 PWL(0 0.8  200u 0.8  240u 1.85  420u 1.85  460u 2.6  680u 2.6  720u 0.8  900u 0.8)
Rrh v_rh_src v_rh 470
Crh v_rh 0 2.2n

* 2N2222 relay drivers + flyback diodes + VSWITCH load contacts
Vsup v_sup 0 DC 12
Rbm v_mist v_bm 1k
Qm v_mc v_bm 0 Q2N2222
Lm_c v_sup v_mn 100u
Rm_c v_mn v_mc 120
Dfm v_mc v_sup D_fly

Rbv v_vent v_bv 1k
Qv v_vc v_bv 0 Q2N2222
Lv_c v_sup v_vn 100u
Rv_c v_vn v_vc 120
Dfv v_vc v_sup D_fly

B_mctl v_mctl 0 V = V(v_sup) - V(v_mc)
B_vctl v_vctl 0 V = V(v_sup) - V(v_vc)
Sm v_sup v_ml v_mctl 0 sw_rly
Rm_load v_ml 0 20
Sv v_sup v_vl v_vctl 0 sw_rly
Rv_load v_vl 0 20

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rh] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rh) v(v_mist) v(v_vent)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vm, vv = ys
        ok = (val_at(t, vm, 190e-6) > 3.0 and val_at(t, vv, 190e-6) < 0.2
              and val_at(t, vm, 360e-6) < 0.2 and val_at(t, vv, 360e-6) < 0.2
              and val_at(t, vm, 600e-6) < 0.2 and val_at(t, vv, 600e-6) > 3.0
              and val_at(t, vm, 860e-6) > 3.0)
        return ok, f"Dry=M:{val_at(t,vm,190e-6):.1f}V, Mid={val_at(t,vm,360e-6):.1f}/{val_at(t,vv,360e-6):.1f}V, Humid=V:{val_at(t,vv,600e-6):.1f}V"

    return build_and_run(252, SUITE, "greenhouse_mist", "Greenhouse Mist TIM2/DMA + 2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 253: Hydroponic EC dosing pump sequencer (TIM2 + DMA1_CH1 + WFI + IRLZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex253() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=PUMP_A, PA1=PUMP_B */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t state = 0U, ticks = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t ec = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (state == 0U) {
            if (ec < 1490U) { /* < 1.2V low EC -> start dosing A */
                state = 1U;
                ticks = 0U;
            }
        } else if (state == 1U) {
            ticks++;
            if (ticks >= 4U) {
                state = 2U;
                ticks = 0U;
            }
        } else if (state == 2U) {
            ticks++;
            if (ticks >= 4U) {
                state = 3U;
            }
        } else {
            if (ec > 1985U) state = 0U; /* > 1.6V recovered */
        }

        if (state == 1U) GPIOA_ODR = 1UL;
        else if (state == 2U) GPIOA_ODR = 2UL;
        else GPIOA_ODR = 0UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex253: Hydroponic EC Dosing (TIM2/DMA1/WFI + IRLZ44N VDMOS Pumps + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pa d_pb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pa d_pb] [v_pa v_pb] d2a
Ra_pd v_pa 0 100k
Rb_pd v_pb 0 100k

{_SPICE_IRLZ44N}
{_SPICE_DFLY}

* RC-filtered EC conductivity bridge voltage
Vec v_ec_src 0 PWL(0 1.9  80u 1.9  100u 0.7  550u 0.7  600u 2.0  800u 2.0)
Rec v_ec_src v_ec 470
Cec v_ec 0 2.2n

* Dual IRLZ44N logic-level VDMOS pump drivers + inductive coils + flyback diodes
Vsup v_sup 0 DC 12
Rga v_pa v_ga 47
Ma v_la v_ga 0 0 IRLZ44N
La_p v_sup v_lan 150u
Ra_l v_lan v_la 12
Dfa v_la v_sup D_fly

Rgb v_pb v_gb 47
Mb v_lb v_gb 0 0 IRLZ44N
Lb_p v_sup v_lbn 150u
Rb_l v_lbn v_lb 12
Dfb v_lb v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ec] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ec) v(v_pa) v(v_pb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vpa, vpb = ys
        ta = _first_high(t, vpa, 1.65, 50e-6)
        tb = _first_high(t, vpb, 1.65, 50e-6)
        end_a = val_at(t, vpa, 760e-6)
        end_b = val_at(t, vpb, 760e-6)
        ok = (ta < tb < 700e-6) and (end_a < 0.2) and (end_b < 0.2)
        return ok, f"tA={ta*1e6:.0f}us, tB={tb*1e6:.0f}us, end={end_a:.1f}/{end_b:.1f}V"

    return build_and_run(253, SUITE, "hydroponic_dosing", "Hydroponic EC TIM2/DMA + IRLZ44N Pumps", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 254: Solar garden light dusk-to-dawn + battery-low cutoff (TIM2 + WFI + IRLZ44N)
# ---------------------------------------------------------------------------
def ex254() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_tick = 0U;

static uint32_t adc1_sample(uint32_t ch) {
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0UL) {}
    return ADC1_DR & 0x0FFFU;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick = 1U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=LED_EN, PA1=LOW_BATT */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    tim2_init_irq(7U, 89U); /* 10 us periodic scan */

    uint32_t low_batt = 0U;
    for (;;) {
        while (!g_tick) {
            __asm__ volatile("wfi");
        }
        g_tick = 0U;
        uint32_t lux = adc1_sample(0U);
        uint32_t bat = adc1_sample(1U);

        if (bat < 1613U) low_batt = 1U;      /* < 1.3V cutoff */
        else if (bat > 1985U) low_batt = 0U; /* > 1.6V recovered */

        uint32_t dark = (lux < 993U) ? 1U : 0U; /* < 0.8V dusk */
        uint32_t led = (dark && !low_batt) ? 1U : 0U;
        GPIOA_ODR = led | (low_batt ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex254: Solar Garden Light (TIM2/WFI + RC LDR Bridge + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_led d_lowb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_led d_lowb] [v_led v_lowb] d2a
R0 v_led 0 100k
R1 v_lowb 0 100k

{_SPICE_IRLZ44N}

* RC-filtered LDR/light bridge: Day(2.5V) -> Dusk(0.3V) -> Dawn(2.5V)
Vlux v_lux_src 0 PWL(0 2.5  180u 2.5  200u 0.3  700u 0.3  720u 2.5  900u 2.5)
Rlux v_lux_src v_lux 470
Clux v_lux 0 2.2n

* Battery sense divider: healthy(2.4V) -> low(1.0V) -> recovered(2.2V)
Vbat v_bat 0 PWL(0 2.4  420u 2.4  450u 1.0  600u 1.0  630u 2.2  900u 2.2)

* IRLZ44N low-side LED array switch
Vsup v_sup 0 DC 12
Rg v_led v_g 47
Mled v_d v_g 0 0 IRLZ44N
Rled v_sup v_d 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_lux] v_m0 jit_adc0
a_adc1 [v_bat] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_bat) v(v_led) v(v_lowb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vled, vlb = ys
        led_day = val_at(t, vled, 100e-6)
        led_dusk = val_at(t, vled, 320e-6)
        led_low = val_at(t, vled, 530e-6)
        lb_low = val_at(t, vlb, 530e-6)
        led_dawn = val_at(t, vled, 820e-6)
        ok = (led_day < 0.2 and led_dusk > 3.0 and led_low < 0.2 and lb_low > 3.0 and led_dawn < 0.2)
        return ok, f"Day={led_day:.1f}V, Dusk={led_dusk:.1f}V, LowBat={led_low:.1f}V/Warn={lb_low:.1f}V, Dawn={led_dawn:.1f}V"

    return build_and_run(254, SUITE, "solar_garden_light", "Solar Light TIM2/WFI + IRLZ44N VDMOS", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 255: Smart kettle boil-detect & keep-warm PWM (TIM2 + DMA1_CH1 + WFI + IRFZ44N)
# ---------------------------------------------------------------------------
def ex255() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_boiled = 0U;
static volatile uint32_t g_pwm_cnt = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t htr;
    if (!g_boiled) {
        htr = 1U;
    } else {
        uint32_t p = (g_pwm_cnt + 1U) & 3U;
        g_pwm_cnt = p;
        htr = (p == 0U) ? 1U : 0U; /* 25% keep-warm duty */
    }
    GPIOA_ODR = htr | (g_boiled ? 2UL : 0UL);
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=HEATER_PWM, PA1=BOIL_LED */
    GPIOA_ODR = 1UL;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t temp = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (temp > 3040U) { /* > 2.45V boil detect */
            g_boiled = 1U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex255: Smart Kettle Boil-Detect & Keep-Warm (TIM2/DMA1/WFI + IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_htr d_boil] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_htr d_boil] [v_htr v_boil] d2a
R0 v_htr 0 100k
R1 v_boil 0 100k

{_SPICE_IRFZ44N}
{_SPICE_DFLY}

* RC-filtered boiler temp sensor rising past boil threshold (2.45V) at ~300us
Vt v_temp_src 0 PWL(0 1.0  260u 2.2  340u 2.7  500u 2.6  800u 2.0)
Rt v_temp_src v_temp 470
Ct v_temp 0 2.2n

* 10V gate driver + IRFZ44N VDMOS heater switch + flyback diode
Vsup v_sup 0 DC 24
B_drv v_drv 0 V = 5 * (1 + tanh(4 * (V(v_htr) - 1.65)))
Rg v_drv v_g 22
Mhtr v_d v_g 0 0 IRFZ44N
Rhtr v_sup v_d 12
Dfhtr v_d v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_htr) v(v_boil)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vb = ys
        htr_early = avg_in(t, vh, 120e-6, 260e-6)
        boil_early = val_at(t, vb, 150e-6)
        htr_warm = avg_in(t, vh, 450e-6, 780e-6)
        boil_late = val_at(t, vb, 600e-6)
        ok = (htr_early > 3.0 and boil_early < 0.2 and boil_late > 3.0 and 0.2 < htr_warm < 2.0)
        return ok, f"HeatAvg={htr_early:.2f}V, Boil={boil_late:.1f}V, KeepWarmAvg={htr_warm:.2f}V"

    return build_and_run(255, SUITE, "smart_kettle", "Smart Kettle TIM2/DMA + IRFZ44N PWM", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 256: Coffee-maker PI brew-temperature controller (TIM2 + DMA1_CH1 + DAC + WFI)
# ---------------------------------------------------------------------------
def ex256() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000033UL;   /* PA0=READY_LED */
    DAC_CR = (1UL << 0);

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    const int32_t sp = 2482; /* ~2.0V brew target */
    int32_t integ = 0;
    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        int32_t fb = (int32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        int32_t err = sp - fb;
        integ += err / 4;
        if (integ > 4095) integ = 4095;
        if (integ < 0) integ = 0;
        int32_t u = (err * 2) + integ;
        if (u > 4095) u = 4095;
        if (u < 0) u = 0;
        uint32_t dac_val = (uint32_t)u;
        if (dac_val != last_dac) {
            DAC_DHR12R1 = dac_val;
            last_dac = dac_val;
        }
        int32_t aerr = (err < 0) ? -err : err;
        GPIOA_ODR = (aerr < 250) ? 1UL : 0UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex256: Coffee-Maker PI Brew-Temp (TIM2/DMA1/WFI + DAC/ADC Closed-Loop)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rdy] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rdy] [v_rdy] d2a
Rrdy v_rdy 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_htr jit_dac0

* First-order thermal RC plant (tau ~ 100us) + RC feedback filter
Rth v_htr v_brew 1k
Cth v_brew 0 100n
Rloss v_brew 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_brew] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.2m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_htr) v(v_brew) v(v_rdy)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vbrew, vrdy = ys
        b_start = val_at(t, vbrew, 20e-6)
        b_end = avg_in(t, vbrew, 0.9e-3, 1.18e-3)
        rdy_end = val_at(t, vrdy, 1.1e-3)
        ok = (b_start < 0.8 and 1.6 < b_end < 2.4 and rdy_end > 3.0)
        return ok, f"Start={b_start:.2f}V, BrewSS={b_end:.2f}V (target 2.0V), Ready={rdy_end:.1f}V"

    return build_and_run(256, SUITE, "coffee_pi_temp", "Coffee PI TIM2/DMA/WFI + DAC Closed-Loop", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 257: Induction-cooktop pan-presence & power-level monitor (TIM2 + DMA1_CH1 + WFI + IRFZ44N)
# ---------------------------------------------------------------------------
def ex257() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=COIL_EN, PA1=HIGH_PWR */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t i = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        uint32_t out = 0U;
        if (i > 1117U) { /* > 0.9V pan detected */
            out |= 1UL;
            if (i > 2730U) out |= 2UL; /* > 2.2V high power */
        }
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex257: Induction Pan-Presence (TIM2/DMA1/WFI + RC Filter + IRFZ44N + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_en d_hi] [v_en v_hi] d2a
R0 v_en 0 100k
R1 v_hi 0 100k

{_SPICE_IRFZ44N}
{_SPICE_2N2222}
{_SPICE_DFLY}

* RC-filtered coil current-sense: no pan -> medium pan -> high power -> removed
Visense v_is_src 0 PWL(0 0.3  150u 0.3  170u 1.6  380u 1.6  400u 2.7  600u 2.7  620u 0.2  800u 0.2)
Ris v_is_src v_is 470
Cis v_is 0 2.2n

* 10V gate driver + IRFZ44N VDMOS coil switch + flyback + 2N2222 high-power LED
Vsup v_sup 0 DC 24
B_drv v_drv 0 V = 5 * (1 + tanh(4 * (V(v_en) - 1.65)))
Rg v_drv v_g 22
Mcoil v_d v_g 0 0 IRFZ44N
Rcoil v_sup v_d 12
Dfcoil v_d v_sup D_fly

Rbhi v_hi v_bhi 1k
Qhi v_hc v_bhi 0 Q2N2222
Rhi_l v_sup v_hc 330

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_en) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, ven, vhi = ys
        ok = (val_at(t, ven, 80e-6) < 0.2
              and val_at(t, ven, 280e-6) > 3.0 and val_at(t, vhi, 280e-6) < 0.2
              and val_at(t, ven, 500e-6) > 3.0 and val_at(t, vhi, 500e-6) > 3.0
              and val_at(t, ven, 720e-6) < 0.2)
        return ok, f"NoPan={val_at(t,ven,80e-6):.1f}V, Med={val_at(t,ven,280e-6):.1f}/{val_at(t,vhi,280e-6):.1f}V, Hi={val_at(t,vhi,500e-6):.1f}V, Rem={val_at(t,ven,720e-6):.1f}V"

    return build_and_run(257, SUITE, "induction_pan", "Induction TIM2/DMA + IRFZ44N/2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 258: Washing-machine cycle sequencer (EXTI0 + TIM2 + WFI + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex258() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_ticks = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    if (g_phase == 0U) {
        g_phase = 1U;
        g_ticks = 0U;
        GPIOB_ODR = (1UL << 0); /* Fill */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_phase == 0U || g_phase == 4U) return;
    g_ticks++;
    if (g_phase == 1U && g_ticks >= 5U) {
        g_phase = 2U;
        g_ticks = 0U;
        GPIOB_ODR = (1UL << 1); /* Agitate */
    } else if (g_phase == 2U && g_ticks >= 5U) {
        g_phase = 3U;
        g_ticks = 0U;
        GPIOB_ODR = (1UL << 2); /* Drain */
    } else if (g_phase == 3U && g_ticks >= 5U) {
        g_phase = 4U;
        GPIOB_ODR = 0U;         /* Done */
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0=START (EXTI0) */
    GPIOB_CRL = 0x00000333UL; /* PB0=FILL, PB1=AGITATE, PB2=DRAIN */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 179U); /* 20 us cycle tick */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex258: Washing-Machine Cycle (EXTI0/TIM2/WFI + 2N2222 + VSWITCH)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vstart v_start 0 PWL(0 0  109u 0  110u 3.3  180u 3.3  181u 0  900u 0)
a_in [v_start] [d_start] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_start] [d_fill d_agit d_drain] null mcu
a_out [d_fill d_agit d_drain] [v_fill v_agit v_drain] d2a
R0 v_fill 0 100k
R1 v_agit 0 100k
R2 v_drain 0 100k

* 2N2222 relay driver + flyback diode + VSWITCH fill/agitate/drain load contacts
Vsup v_sup 0 DC 12
Rbf v_fill v_bf 1k
Qf v_fc v_bf 0 Q2N2222
Lf v_sup v_fn 100u
Rf v_fn v_fc 120
Dff v_fc v_sup D_fly
S_fill v_sup v_fl v_fill 0 sw_rly
R_fl v_fl 0 24

S_agit v_sup v_al v_agit 0 sw_rly
R_al v_al 0 24

S_drain v_sup v_dl v_drain 0 sw_rly
R_dl v_dl 0 24

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fill) v(v_agit) v(v_drain)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vf, va, vd = ys
        tf = _first_high(t, vf, 1.65)
        ta = _first_high(t, va, 1.65)
        td = _first_high(t, vd, 1.65)
        ok = (tf < ta < td < 850e-6)
        return ok, f"tFill={tf*1e6:.0f}us, tAgit={ta*1e6:.0f}us, tDrain={td*1e6:.0f}us"

    return build_and_run(258, SUITE, "washing_machine", "Washer EXTI0/TIM2 + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 259: Fridge compressor anti-short-cycle lockout (TIM2 + DMA1_CH1 + WFI + 2N2222/VSWITCH)
# ---------------------------------------------------------------------------
def ex259() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=COMP, PA1=LOCKOUT */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t comp = 0U, lockout = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t temp = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (lockout > 0U) {
            lockout--;
            comp = 0U;
        } else if (comp) {
            if (temp < 1490U) { /* < 1.2V satisfied -> turn off + lockout */
                comp = 0U;
                lockout = 15U;
            }
        } else {
            if (temp > 2234U) { /* > 1.8V warm -> turn on */
                comp = 1U;
            }
        }
        GPIOA_ODR = (comp ? 1UL : 0UL) | ((lockout > 0U) ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex259: Fridge Lockout (TIM2/DMA1/WFI + RC Temp + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_comp d_lock] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_comp d_lock] [v_comp v_lock] d2a
R0 v_comp 0 100k
R1 v_lock 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* RC-filtered thermistor: Warm(2.3V) -> Cold(0.9V) -> Immediate warm spike(2.4V) while locked out
Vtemp v_temp_src 0 PWL(0 2.3  200u 2.3  220u 0.9  300u 0.9  320u 2.4  1.0m 2.4)
Rt v_temp_src v_temp 470
Ct v_temp 0 2.2n

* 2N2222 compressor relay driver + inductive coil + flyback + VSWITCH load contact
Vsup v_sup 0 DC 12
Rbc v_comp v_bc 1k
Qc v_cc v_bc 0 Q2N2222
Lc v_sup v_cn 100u
Rc v_cn v_cc 120
Dfc v_cc v_sup D_fly
B_ctl v_ctl 0 V = V(v_sup) - V(v_cc)
S_comp v_sup v_cl v_ctl 0 sw_rly
R_cl v_cl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_comp) v(v_lock)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vl = ys
        c_init = val_at(t, vc, 180e-6)
        # During lockout (right after 220u), lock should be high and comp low
        l_peak = float(np.max(vl[(t >= 220e-6) & (t <= 600e-6)]))
        c_locked = val_at(t, vc, 350e-6)
        c_after = val_at(t, vc, 950e-6)
        ok = (c_init > 3.0 and l_peak > 3.0 and c_locked < 0.2 and c_after > 3.0)
        return ok, f"Init={c_init:.1f}V, LockPeak={l_peak:.1f}V, At350u={c_locked:.1f}V, Restart={c_after:.1f}V"

    return build_and_run(259, SUITE, "fridge_lockout", "Fridge TIM2/DMA + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 260: Microwave door-interlock safety cutoff (EXTI0 + TIM2 + WFI + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex260() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static inline void update_interlock(void) {
    uint32_t s = GPIOA_IDR & 3UL;
    if (s == 3UL) {
        GPIOB_ODR = 1UL; /* Both closed -> run */
    } else if (s == 0UL) {
        GPIOB_ODR = 0UL; /* Both open -> safe off */
    } else {
        GPIOB_ODR = 2UL; /* Mismatch -> fault & cutoff */
    }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    update_interlock();
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    update_interlock();
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000044UL; /* PA0=SW1 (EXTI0), PA1=SW2 */
    GPIOB_CRL = 0x00000033UL; /* PB0=MAGNETRON, PB1=FAULT */
    update_interlock();

    /* Dual-edge EXTI0 on primary door reed switch */
    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 89U); /* 10 us secondary safety scan */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex260: Microwave Door-Interlock (EXTI0/TIM2/WFI + 2N2222 + VSWITCH)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vsw1 v_sw1 0 PWL(0 3.3  240u 3.3  250u 0  500u 0  510u 3.3  700u 3.3)
Vsw2 v_sw2 0 PWL(0 3.3  380u 3.3  390u 0  500u 0  510u 3.3  700u 3.3)
a_in [v_sw1 v_sw2] [d_sw1 d_sw2] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_sw1 d_sw2] [d_mag d_flt] null mcu
a_out [d_mag d_flt] [v_mag v_flt] d2a
R0 v_mag 0 100k
R1 v_flt 0 100k

* 2N2222 magnetron relay driver + flyback diode + VSWITCH AC interlock contact
Vsup v_sup 0 DC 12
Rb v_mag v_b 1k
Qm v_c v_b 0 Q2N2222
Lm v_sup v_n 100u
Rm v_n v_c 120
Dfm v_c v_sup D_fly
B_ctl v_ctl 0 V = V(v_sup) - V(v_c)
Sm v_sup v_ml v_ctl 0 sw_rly
R_ml v_ml 0 24

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sw1) v(v_sw2) v(v_mag) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vm, vf = ys
        ok = (val_at(t, vm, 120e-6) > 3.0 and val_at(t, vf, 120e-6) < 0.2
              and val_at(t, vm, 320e-6) < 0.2 and val_at(t, vf, 320e-6) > 3.0
              and val_at(t, vm, 450e-6) < 0.2 and val_at(t, vf, 450e-6) < 0.2
              and val_at(t, vm, 620e-6) > 3.0)
        return ok, f"Closed={val_at(t,vm,120e-6):.1f}V, Mismatch=M:{val_at(t,vm,320e-6):.1f}/F:{val_at(t,vf,320e-6):.1f}V, Open={val_at(t,vm,450e-6):.1f}V"

    return build_and_run(260, SUITE, "microwave_interlock", "Microwave EXTI0/TIM2 + 2N2222/VSWITCH", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 261: Garage-door opener obstacle-sensor auto-reverse (EXTI0 + TIM2 + WFI + 2N2222/VSWITCH)
# ---------------------------------------------------------------------------
def ex261() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_rev_latch = 0U;

static inline void update_door(void) {
    uint32_t in = GPIOA_IDR & 3UL;
    uint32_t cmd = in & 1UL;
    uint32_t obs = (in >> 1) & 1UL;
    if (obs) g_rev_latch = 1U;
    if (!cmd && !obs) g_rev_latch = 0U;

    if (g_rev_latch) GPIOB_ODR = 2UL;      /* Auto-reverse open */
    else if (cmd)    GPIOB_ODR = 1UL;      /* Close */
    else             GPIOB_ODR = 0UL;
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    update_door();
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    update_door();
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000044UL; /* PA0=CLOSE_CMD (EXTI0), PA1=OBSTACLE */
    GPIOB_CRL = 0x00000033UL; /* PB0=MTR_CLOSE, PB1=MTR_OPEN */
    update_door();

    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 89U); /* 10 us safety scan */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex261: Garage-Door Auto-Reverse (EXTI0/TIM2/WFI + 2N2222 + IRLZ44N + VSWITCH)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_2N2222}
{_SPICE_IRLZ44N}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vcmd v_cmd 0 PWL(0 0  49u 0  50u 3.3  700u 3.3)
Vobs v_obs 0 PWL(0 0  299u 0  300u 3.3  400u 3.3  401u 0  700u 0)
a_in [v_cmd v_obs] [d_cmd d_obs] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_cmd d_obs] [d_cls d_opn] null mcu
a_out [d_cls d_opn] [v_cls v_opn] d2a
R0 v_cls 0 100k
R1 v_opn 0 100k

* 2N2222 close-relay driver + flyback + VSWITCH, IRLZ44N reverse-open driver
Vsup v_sup 0 DC 12
Rbc v_cls v_bc 1k
Qc v_cc v_bc 0 Q2N2222
Lc v_sup v_cn 100u
Rc v_cn v_cc 120
Dfc v_cc v_sup D_fly
B_cctl v_cctl 0 V = V(v_sup) - V(v_cc)
S_cls v_sup v_clsl v_cctl 0 sw_rly
R_clsl v_clsl 0 24

Rgo v_opn v_go 47
Mopn v_ol v_go 0 0 IRLZ44N
Lo v_sup v_on 150u
Ro v_on v_ol 12
Dfo v_ol v_sup D_fly

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cmd) v(v_obs) v(v_cls) v(v_opn)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vc, vo = ys
        ok = (val_at(t, vc, 180e-6) > 3.0 and val_at(t, vo, 180e-6) < 0.2
              and val_at(t, vc, 350e-6) < 0.2 and val_at(t, vo, 350e-6) > 3.0
              and val_at(t, vc, 600e-6) < 0.2 and val_at(t, vo, 600e-6) > 3.0)
        return ok, f"Pre={val_at(t,vc,180e-6):.1f}/{val_at(t,vo,180e-6):.1f}V, Hit={val_at(t,vc,350e-6):.1f}/{val_at(t,vo,350e-6):.1f}V, Latch={val_at(t,vo,600e-6):.1f}V"

    return build_and_run(261, SUITE, "garage_autorev", "Garage EXTI0/TIM2 + 2N2222/IRLZ44N", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 262: Smart curtain motor end-stop limit controller (EXTI0 + TIM2 + WFI + IRLZ44N)
# ---------------------------------------------------------------------------
def ex262() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static inline void update_curtain(void) {
    uint32_t in = GPIOA_IDR & 7UL;
    uint32_t req_open = in & 1UL;
    uint32_t lim_open = (in >> 1) & 1UL;
    uint32_t lim_close = (in >> 2) & 1UL;
    if (req_open) {
        GPIOB_ODR = lim_open ? 0UL : 1UL;
    } else {
        GPIOB_ODR = lim_close ? 0UL : 2UL;
    }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    update_curtain();
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    update_curtain();
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000444UL; /* PA0=DIR_OPEN (EXTI0), PA1=LIM_OPEN, PA2=LIM_CLOSE */
    GPIOB_CRL = 0x00000033UL; /* PB0=MTR_OPEN, PB1=MTR_CLOSE */
    update_curtain();

    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 89U); /* 10 us limit-switch scan */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex262: Smart Curtain Limit (EXTI0/TIM2/WFI + Dual IRLZ44N VDMOS + Flyback)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_IRLZ44N}
{_SPICE_DFLY}

Vdir v_dir 0 PWL(0 3.3  350u 3.3  360u 0  750u 0)
Vlo v_lo 0 PWL(0 0  199u 0  200u 3.3  350u 3.3  360u 0  750u 0)
Vlc v_lc 0 PWL(0 0  549u 0  550u 3.3  750u 3.3)
a_in [v_dir v_lo v_lc] [d_dir d_lo d_lc] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PB0;PB1"] delay=1n)
a_mcu [d_dir d_lo d_lc] [d_mo d_mc] null mcu
a_out [d_mo d_mc] [v_mo v_mc] d2a
R0 v_mo 0 100k
R1 v_mc 0 100k

* Dual IRLZ44N VDMOS curtain motor drivers + inductive coils + flyback diodes
Vsup v_sup 0 DC 12
Rgo v_mo v_go 47
Mopn v_lo_m v_go 0 0 IRLZ44N
Lo v_sup v_lon 150u
Ro v_lon v_lo_m 12
Dfo v_lo_m v_sup D_fly

Rgc v_mc v_gc 47
Mcls v_lc_m v_gc 0 0 IRLZ44N
Lc v_sup v_lcn 150u
Rc v_lcn v_lc_m 12
Dfc v_lc_m v_sup D_fly

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mo) v(v_mc)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vmo, vmc = ys
        ok = (val_at(t, vmo, 100e-6) > 3.0 and val_at(t, vmo, 280e-6) < 0.2
              and val_at(t, vmc, 450e-6) > 3.0 and val_at(t, vmc, 650e-6) < 0.2)
        return ok, f"OpenRun={val_at(t,vmo,100e-6):.1f}V/Stop={val_at(t,vmo,280e-6):.1f}V, CloseRun={val_at(t,vmc,450e-6):.1f}V/Stop={val_at(t,vmc,650e-6):.1f}V"

    return build_and_run(262, SUITE, "curtain_limit", "Curtain EXTI0/TIM2 + Dual IRLZ44N", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 263: Aquarium heater + chiller band (TIM2 + DMA1_CH1 + WFI + IRLZ44N VDMOS)
# ---------------------------------------------------------------------------
def ex263() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=HEATER, PA1=CHILLER */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t t = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (t < 1675U) GPIOA_ODR = 1UL;      /* < 1.35V heat */
        else if (t > 2420U) GPIOA_ODR = 2UL; /* > 1.95V chill */
        else GPIOA_ODR = 0UL;                /* optimal band */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex263: Aquarium Heater + Chiller (TIM2/DMA1/WFI + RC Bridge + IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ht d_ch] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ht d_ch] [v_ht v_ch] d2a
R0 v_ht 0 100k
R1 v_ch 0 100k

{_SPICE_IRLZ44N}
{_SPICE_DFLY}

* RC-filtered aquarium thermistor bridge
Vt v_temp_src 0 PWL(0 0.9  200u 0.9  240u 1.65  440u 1.65  480u 2.4  700u 2.4)
Rt v_temp_src v_temp 470
Ct v_temp 0 2.2n

* Dual IRLZ44N logic-level VDMOS switches + flyback diodes
Vsup v_sup 0 DC 12
Rgh v_ht v_gh 47
Mht v_hl v_gh 0 0 IRLZ44N
Rh v_sup v_hl 24
Dfh v_hl v_sup D_fly

Rgc v_ch v_gc 47
Mch v_cl v_gc 0 0 IRLZ44N
Rc v_sup v_cl 24
Dfc v_cl v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_temp) v(v_ht) v(v_ch)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vh, vc = ys
        ok = (val_at(t, vh, 140e-6) > 3.0 and val_at(t, vc, 140e-6) < 0.2
              and val_at(t, vh, 360e-6) < 0.2 and val_at(t, vc, 360e-6) < 0.2
              and val_at(t, vh, 620e-6) < 0.2 and val_at(t, vc, 620e-6) > 3.0)
        return ok, f"Cold={val_at(t,vh,140e-6):.1f}V, Band={val_at(t,vh,360e-6):.1f}/{val_at(t,vc,360e-6):.1f}V, Warm={val_at(t,vc,620e-6):.1f}V"

    return build_and_run(263, SUITE, "aquarium_thermal", "Aquarium TIM2/DMA + IRLZ44N Band", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 264: Pet-feeder timed auger motor + jam-current reverse (TIM2 + DMA1_CH1 + WFI + IRLZ44N)
# ---------------------------------------------------------------------------
def ex264() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL; /* PA0=FWD, PA1=REV, PA2=JAM_LED */
    GPIOA_ODR = (1UL << 0);

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t jammed = 0U, rev_cnt = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t cur = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (!jammed && cur > 2482U) { /* > 2.0V jam */
            jammed = 1U;
            rev_cnt = 10U;
        }
        if (jammed) {
            if (rev_cnt > 0U) {
                rev_cnt--;
                GPIOA_ODR = (1UL << 1) | (1UL << 2); /* REV + JAM */
            } else {
                GPIOA_ODR = (1UL << 2); /* Hold stopped with JAM LED */
            }
        } else {
            GPIOA_ODR = (1UL << 0); /* FWD */
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex264: Pet-Feeder Auger + Jam Reverse (TIM2/DMA1/WFI + IRLZ44N VDMOS + 2N2222)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_fwd d_rev d_jam] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fwd d_rev d_jam] [v_fwd v_rev v_jam] d2a
R0 v_fwd 0 100k
R1 v_rev 0 100k
R2 v_jam 0 100k

{_SPICE_IRLZ44N}
{_SPICE_2N2222}
{_SPICE_DFLY}

* RC-filtered motor current-sense shunt voltage
Vi v_is_src 0 PWL(0 0.6  200u 0.6  220u 2.6  320u 2.6  340u 0.5  750u 0.5)
Ris v_is_src v_is 470
Cis v_is 0 2.2n

* Dual IRLZ44N VDMOS auger drivers + inductive coils + flyback diodes + 2N2222 jam LED
Vsup v_sup 0 DC 12
Rgf v_fwd v_gf 47
Mfwd v_lf v_gf 0 0 IRLZ44N
Lf_m v_sup v_lfn 150u
Rf_m v_lfn v_lf 12
Dff v_lf v_sup D_fly

Rgr v_rev v_gr 47
Mrev v_lr v_gr 0 0 IRLZ44N
Lr_m v_sup v_lrn 150u
Rr_m v_lrn v_lr 12
Dfr v_lr v_sup D_fly

Rbj v_jam v_bj 1k
Qj v_jc v_bj 0 Q2N2222
Rj_l v_sup v_jc 330

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_fwd) v(v_rev) v(v_jam)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vf, vr, vj = ys
        rev_peak = float(np.max(vr[(t >= 200e-6) & (t <= 600e-6)]))
        ok = (val_at(t, vf, 120e-6) > 3.0 and val_at(t, vj, 120e-6) < 0.2
              and rev_peak > 3.0 and val_at(t, vj, 650e-6) > 3.0 and val_at(t, vf, 650e-6) < 0.2)
        return ok, f"FwdInit={val_at(t,vf,120e-6):.1f}V, RevPeak={rev_peak:.1f}V, JamEnd={val_at(t,vj,650e-6):.1f}V"

    return build_and_run(264, SUITE, "pet_feeder_auger", "Pet-Feeder TIM2/DMA + IRLZ44N/2N2222", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 265: Water-leak floor-probe conductivity alarm & shutoff valve (TIM2 + DMA1_CH1 + WFI + 2N2222/VSWITCH)
# ---------------------------------------------------------------------------
def ex265() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[4];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=VALVE_OPEN, PA1=ALARM */
    GPIOA_ODR = (1UL << 0);

    dma1_ch1_adc_init(g_adc_buf, 4U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t tripped = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t w = ((uint32_t)g_adc_buf[0] + g_adc_buf[1] + g_adc_buf[2] + g_adc_buf[3]) >> 2;
        if (w > 1861U) tripped = 1U; /* > 1.5V wet leak latches shutoff */
        GPIOA_ODR = tripped ? (1UL << 1) : (1UL << 0);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex265: Water-Leak Shutoff (TIM2/DMA1/WFI + RC Probe + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_vlv d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_vlv d_alm] [v_vlv v_alm] d2a
R0 v_vlv 0 100k
R1 v_alm 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* RC-filtered floor-probe conductivity voltage
Vleak v_pr_src 0 PWL(0 0.2  220u 0.2  240u 2.4  420u 2.4  440u 0.2  700u 0.2)
Rpr v_pr_src v_probe 470
Cpr v_probe 0 2.2n

* 2N2222 solenoid valve driver + inductive coil + flyback + VSWITCH load contact
Vsup v_sup 0 DC 12
Rbv v_vlv v_bv 1k
Qv v_vc v_bv 0 Q2N2222
Lv v_sup v_vn 100u
Rv v_vn v_vc 120
Dfv v_vc v_sup D_fly
B_vctl v_vctl 0 V = V(v_sup) - V(v_vc)
S_vlv v_sup v_vl v_vctl 0 sw_rly
R_vl v_vl 0 24

* 2N2222 alarm buzzer driver
Rba v_alm v_ba 1k
Qa v_ac v_ba 0 Q2N2222
Ra_l v_sup v_ac 330

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_probe] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_probe) v(v_vlv) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vv, va = ys
        ok = (val_at(t, vv, 120e-6) > 3.0 and val_at(t, va, 120e-6) < 0.2
              and val_at(t, vv, 340e-6) < 0.2 and val_at(t, va, 340e-6) > 3.0
              and val_at(t, vv, 600e-6) < 0.2 and val_at(t, va, 600e-6) > 3.0)
        return ok, f"Dry=Vlv:{val_at(t,vv,120e-6):.1f}V, Leak=Alm:{val_at(t,va,340e-6):.1f}V, Latched={val_at(t,va,600e-6):.1f}V"

    return build_and_run(265, SUITE, "water_leak_shutoff", "Water-Leak TIM2/DMA + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 266: Sump-pump high-water primary + backup alarm (TIM2 + DMA1_CH1 + WFI + IRLZ44N/2N2222)
# ---------------------------------------------------------------------------
def ex266() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=PRIMARY, PA1=BACKUP_ALM */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t pump = 0U, alm = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t lvl = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (lvl > 1861U) pump = 1U;       /* > 1.5V */
        else if (lvl < 1241U) pump = 0U;  /* < 1.0V */

        if (lvl > 2854U) alm = 1U;        /* > 2.3V critical */
        else if (lvl < 2358U) alm = 0U;   /* < 1.9V */

        GPIOA_ODR = (pump ? 1UL : 0UL) | (alm ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex266: Sump-Pump Backup (TIM2/DMA1/WFI + RC Level + IRLZ44N + 2N2222/VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pump d_alm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pump d_alm] [v_pump v_alm] d2a
R0 v_pump 0 100k
R1 v_alm 0 100k

{_SPICE_IRLZ44N}
{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* RC-filtered sump float/level transducer
Vlvl v_lvl_src 0 PWL(0 0.5  160u 0.5  180u 1.85  380u 1.85  400u 2.7  580u 2.7  600u 0.5  800u 0.5)
Rlvl v_lvl_src v_lvl 470
Clvl v_lvl 0 2.2n

* IRLZ44N primary pump driver + inductive coil + flyback
Vsup v_sup 0 DC 12
Rgp v_pump v_gp 47
Mpump v_pl v_gp 0 0 IRLZ44N
Lp v_sup v_pn 150u
Rp v_pn v_pl 12
Dfp v_pl v_sup D_fly

* 2N2222 backup alarm relay driver + flyback + VSWITCH siren contact
Rba v_alm v_ba 1k
Qa v_ac v_ba 0 Q2N2222
La v_sup v_an 100u
Ra v_an v_ac 120
Dfa v_ac v_sup D_fly
B_actl v_actl 0 V = V(v_sup) - V(v_ac)
S_alm v_sup v_al v_actl 0 sw_rly
R_al v_al 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_pump) v(v_alm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vp, va = ys
        ok = (val_at(t, vp, 80e-6) < 0.2 and val_at(t, vp, 280e-6) > 3.0 and val_at(t, va, 280e-6) < 0.2
              and val_at(t, vp, 480e-6) > 3.0 and val_at(t, va, 480e-6) > 3.0
              and val_at(t, vp, 720e-6) < 0.2 and val_at(t, va, 720e-6) < 0.2)
        return ok, f"Low={val_at(t,vp,80e-6):.1f}V, High={val_at(t,vp,280e-6):.1f}V, Crit={val_at(t,va,480e-6):.1f}V, Drain={val_at(t,vp,720e-6):.1f}V"

    return build_and_run(266, SUITE, "sump_pump_backup", "Sump-Pump TIM2/DMA + IRLZ44N/2N2222", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 267: Air-purifier PM2.5 dust sensor 3-speed fan (TIM2 + DMA1_CH1 + WFI + 3x IRLZ44N)
# ---------------------------------------------------------------------------
def ex267() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL; /* PA0=LOW, PA1=MED, PA2=HIGH */
    GPIOA_ODR = 1UL;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t pm = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (pm < 1241U) GPIOA_ODR = 1UL;      /* < 1.0V clean -> LOW */
        else if (pm < 2482U) GPIOA_ODR = 2UL; /* 1.0..2.0V mod -> MED */
        else GPIOA_ODR = 4UL;                 /* > 2.0V poor -> HIGH */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex267: Air-Purifier PM2.5 Fan (TIM2/DMA1/WFI + RC Filter + 3x IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_l d_m d_h] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_l d_m d_h] [v_l v_m v_h] d2a
R0 v_l 0 100k
R1 v_m 0 100k
R2 v_h 0 100k

{_SPICE_IRLZ44N}
{_SPICE_DFLY}

* RC-filtered PM2.5 optical dust sensor
Vpm v_pm_src 0 PWL(0 0.5  200u 0.5  220u 1.5  440u 1.5  460u 2.5  700u 2.5)
Rpm v_pm_src v_pm 470
Cpm v_pm 0 2.2n

* 3-channel IRLZ44N VDMOS fan-speed tap drivers + flyback diodes
Vsup v_sup 0 DC 12
Rgl v_l v_gl 47
Ml v_dl v_gl 0 0 IRLZ44N
Rl_f v_sup v_dl 36
Dfl v_dl v_sup D_fly

Rgm v_m v_gm 47
Mm v_dm v_gm 0 0 IRLZ44N
Rm_f v_sup v_dm 24
Dfm v_dm v_sup D_fly

Rgh v_h v_gh 47
Mh v_dh v_gh 0 0 IRLZ44N
Rh_f v_sup v_dh 12
Dfh v_dh v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pm] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_l) v(v_m) v(v_h)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vl, vm, vh = ys
        ok = (val_at(t, vl, 100e-6) > 3.0 and val_at(t, vm, 100e-6) < 0.2 and val_at(t, vh, 100e-6) < 0.2
              and val_at(t, vm, 340e-6) > 3.0 and val_at(t, vl, 340e-6) < 0.2
              and val_at(t, vh, 580e-6) > 3.0 and val_at(t, vm, 580e-6) < 0.2)
        return ok, f"Low={val_at(t,vl,100e-6):.1f}V, Med={val_at(t,vm,340e-6):.1f}V, High={val_at(t,vh,580e-6):.1f}V"

    return build_and_run(267, SUITE, "air_purifier_pm25", "Air-Purifier TIM2/DMA + 3x IRLZ44N", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 268: Smart doorbell (EXTI0 IRQ 6 + TIM2 IRQ 28 + WFI + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex268() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_active = 0U;
static volatile uint32_t g_ticks = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    if (!g_active) {
        g_active = 1U;
        g_ticks = 0U;
        GPIOB_ODR = 3UL; /* Chime + Porch ON */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_active) {
        g_ticks++;
        if (g_ticks == 8U) {
            GPIOB_ODR = 2UL; /* Chime OFF, Porch stays ON */
        } else if (g_ticks >= 28U) {
            GPIOB_ODR = 0UL; /* Porch OFF */
            g_active = 0U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0=BELL_BTN */
    GPIOB_CRL = 0x00000033UL; /* PB0=CHIME, PB1=PORCH_LIGHT */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 179U); /* 20 us tick */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex268: Smart Doorbell (EXTI0/TIM2/WFI + 2N2222 Chime + VSWITCH Porch)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vbtn v_btn 0 PWL(0 0  109u 0  110u 3.3  160u 3.3  161u 0  900u 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_btn] [d_chime d_porch] null mcu
a_out [d_chime d_porch] [v_chime v_porch] d2a
R0 v_chime 0 100k
R1 v_porch 0 100k

* 2N2222 chime solenoid driver + flyback diode
Vsup v_sup 0 DC 12
Rbc v_chime v_bc 1k
Qc v_cc v_bc 0 Q2N2222
Lc v_sup v_cn 150u
Rc v_cn v_cc 120
Dfc v_cc v_sup D_fly

* VSWITCH porch light relay contact
S_porch v_sup v_pl v_porch 0 sw_rly
R_pl v_pl 0 24

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_btn) v(v_chime) v(v_porch)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vp = ys
        chime_on = float(np.sum(vc > 1.65))
        porch_on = float(np.sum(vp > 1.65))
        ok = (chime_on > 3 and porch_on > chime_on * 1.5 and val_at(t, vc, 850e-6) < 0.2)
        return ok, f"chime_samples={int(chime_on)}, porch_samples={int(porch_on)}"

    return build_and_run(268, SUITE, "smart_doorbell", "Doorbell EXTI0/TIM2 + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 269: Motion-activated stair-light chase (EXTI0 IRQ 6 + TIM2 + WFI + IRLZ44N)
# ---------------------------------------------------------------------------
def ex269() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint32_t g_triggered = 0U;
static volatile uint32_t g_ticks = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    if (!g_triggered) {
        g_triggered = 1U;
        g_ticks = 0U;
        GPIOB_ODR = 0x01UL; /* Step 1 ON */
    }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_triggered) {
        g_ticks++;
        if (g_ticks == 5U) {
            GPIOB_ODR = 0x03UL; /* Step 1+2 ON */
        } else if (g_ticks >= 10U) {
            GPIOB_ODR = 0x07UL; /* Step 1+2+3 ON */
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0=PIR */
    GPIOB_CRL = 0x00000333UL; /* PB0=S1, PB1=S2, PB2=S3 */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    tim2_init_irq(7U, 179U); /* 20 us tick */

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex269: Motion Stair-Light Chase (EXTI0/TIM2/WFI + 3x IRLZ44N VDMOS)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_IRLZ44N}

Vpir v_pir 0 PWL(0 0  109u 0  110u 3.3  220u 3.3  221u 0  800u 0)
a_in [v_pir] [d_pir] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2"] delay=1n)
a_mcu [d_pir] [d_s1 d_s2 d_s3] null mcu
a_out [d_s1 d_s2 d_s3] [v_s1 v_s2 v_s3] d2a
R0 v_s1 0 100k
R1 v_s2 0 100k
R2 v_s3 0 100k

* 3-channel IRLZ44N low-side stair LED drivers
Vsup v_sup 0 DC 12
Rg1 v_s1 v_g1 47
M1 v_d1 v_g1 0 0 IRLZ44N
R1_l v_sup v_d1 33

Rg2 v_s2 v_g2 47
M2 v_d2 v_g2 0 0 IRLZ44N
R2_l v_sup v_d2 33

Rg3 v_s3 v_g3 47
M3 v_d3 v_g3 0 0 IRLZ44N
R3_l v_sup v_d3 33

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_s1) v(v_s2) v(v_s3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        s1, s2, s3 = ys
        t1 = _first_high(t, s1, 1.65)
        t2 = _first_high(t, s2, 1.65)
        t3 = _first_high(t, s3, 1.65)
        ok = (t1 < t2 < t3 < 750e-6) and (val_at(t, s3, 750e-6) > 3.0)
        return ok, f"t1={t1*1e6:.0f}us, t2={t2*1e6:.0f}us, t3={t3*1e6:.0f}us"

    return build_and_run(269, SUITE, "stair_light_chase", "Stair Chase EXTI0/TIM2 + IRLZ44N", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 270: Energy-meter active-power (VxI) high-load shed relay (TIM2 + WFI + 2N2222/VSWITCH)
# ---------------------------------------------------------------------------
def ex270() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_tick = 0U;

static uint32_t adc1_sample(uint32_t ch) {
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0UL) {}
    return ADC1_DR & 0x0FFFU;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick = 1U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=SHED, PA1=NORMAL */
    GPIOA_ODR = 2UL;
    ADC1_CR2 = 1UL;

    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t shed = 0U;
    for (;;) {
        while (!g_tick) {
            __asm__ volatile("wfi");
        }
        g_tick = 0U;
        uint32_t v = adc1_sample(0U);
        uint32_t i = adc1_sample(1U);
        uint32_t p = (v * i) >> 10; /* scaled active power */
        if (p > 4200U) shed = 1U;
        else if (p < 3200U) shed = 0U;
        GPIOA_ODR = shed ? 1UL : 2UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex270: Energy-Meter Load Shed (TIM2/WFI + RC V/I + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_shed d_norm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_shed d_norm] [v_shed v_norm] d2a
R0 v_shed 0 100k
R1 v_norm 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* RC-filtered voltage sense (~2.2V) and current sense (0.8V -> 2.0V -> 0.8V)
Vvs v_vs_src 0 DC 2.2
Rvs v_vs_src v_vs 470
Cvs v_vs 0 2.2n

Vis v_is_src 0 PWL(0 0.8  220u 0.8  260u 2.0  520u 2.0  560u 0.8  800u 0.8)
Ris v_is_src v_is 470
Cis v_is 0 2.2n

* 2N2222 load-shed contactor driver + flyback + VSWITCH AC shed contact
Vsup v_sup 0 DC 12
Rbs v_shed v_bs 1k
Qs v_sc v_bs 0 Q2N2222
Ls v_sup v_sn 100u
Rs v_sn v_sc 120
Dfs v_sc v_sup D_fly
B_sctl v_sctl 0 V = V(v_sup) - V(v_sc)
S_shed v_sup v_sl v_sctl 0 sw_rly
R_sl v_sl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vs] v_m0 jit_adc0
a_adc1 [v_is] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_shed) v(v_norm)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vs, vn = ys
        ok = (val_at(t, vs, 120e-6) < 0.2 and val_at(t, vn, 120e-6) > 3.0
              and val_at(t, vs, 400e-6) > 3.0 and val_at(t, vn, 400e-6) < 0.2
              and val_at(t, vs, 700e-6) < 0.2 and val_at(t, vn, 700e-6) > 3.0)
        return ok, f"Low={val_at(t,vs,120e-6):.1f}V, High={val_at(t,vs,400e-6):.1f}V, Recov={val_at(t,vn,700e-6):.1f}V"

    return build_and_run(270, SUITE, "energy_load_shed", "Energy-Meter TIM2/WFI + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 271: Drip-irrigation rain-sensor override & zone valve (EXTI0 + TIM2 + DMA1_CH1 + WFI + 2N2222/VSWITCH)
# ---------------------------------------------------------------------------
def ex271() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint16_t g_adc_buf[2];
static volatile uint32_t g_sched = 1U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1U;
    g_sched = GPIOA_IDR & 1UL;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 0) | (1UL << 2) | (1UL << 3); /* AFIO + GPIOA + GPIOB */
    GPIOA_CRL = 0x00000004UL; /* PA0=SCHED_EN (EXTI0) */
    GPIOB_CRL = 0x00000033UL; /* PB0=VALVE, PB1=RAIN_HOLD */
    GPIOB_ODR = 1UL;

    g_sched = GPIOA_IDR & 1UL;
    EXTI_RTSR = 1U;
    EXTI_FTSR = 1U;
    EXTI_IMR  = 1U;
    NVIC_ISER0 = (1UL << 6);

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t rain = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        uint32_t sched = GPIOA_IDR & 1UL;
        if (rain > 1861U) { /* > 1.5V raining -> override */
            GPIOB_ODR = 2UL;
        } else if (sched) {
            GPIOB_ODR = 1UL;
        } else {
            GPIOB_ODR = 0UL;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex271: Drip-Irrigation Rain Override (EXTI0/TIM2/DMA1/WFI + 2N2222 + VSWITCH)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

Vsch v_sch 0 DC 3.3
a_in [v_sch] [d_sch] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_sch] [d_vlv d_hold] null mcu
a_out [d_vlv d_hold] [v_vlv v_hold] d2a
R0 v_vlv 0 100k
R1 v_hold 0 100k

* RC-filtered rain conductivity sensor
Vrain v_rn_src 0 PWL(0 0.3  200u 0.3  220u 2.4  500u 2.4  520u 0.3  750u 0.3)
Rrn v_rn_src v_rain 470
Crn v_rain 0 2.2n

* 2N2222 irrigation solenoid valve driver + inductive coil + flyback + VSWITCH
Vsup v_sup 0 DC 12
Rbv v_vlv v_bv 1k
Qv v_vc v_bv 0 Q2N2222
Lv v_sup v_vn 100u
Rv v_vn v_vc 120
Dfv v_vc v_sup D_fly
B_vctl v_vctl 0 V = V(v_sup) - V(v_vc)
S_vlv v_sup v_vl v_vctl 0 sw_rly
R_vl v_vl 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rain] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rain) v(v_vlv) v(v_hold)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vv, vh = ys
        ok = (val_at(t, vv, 100e-6) > 3.0 and val_at(t, vh, 100e-6) < 0.2
              and val_at(t, vv, 360e-6) < 0.2 and val_at(t, vh, 360e-6) > 3.0
              and val_at(t, vv, 660e-6) > 3.0 and val_at(t, vh, 660e-6) < 0.2)
        return ok, f"Dry={val_at(t,vv,100e-6):.1f}V, RainHold={val_at(t,vh,360e-6):.1f}V, Dry2={val_at(t,vv,660e-6):.1f}V"

    return build_and_run(271, SUITE, "drip_rain_override", "Drip EXTI0/TIM2/DMA + 2N2222/VSWITCH", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 272: Chicken-coop dawn/dusk motorized door controller (TIM2 + DMA1_CH1 + WFI + IRLZ44N)
# ---------------------------------------------------------------------------
def ex272() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=OPEN_MTR, PA1=CLOSE_MTR */
    GPIOA_ODR = 0U;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t is_open = 0U, pulse = 0U, dir = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t lux = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (!is_open && lux > 2110U) { /* dawn */
            is_open = 1U;
            dir = 1U;
            pulse = 6U;
        } else if (is_open && lux < 993U) { /* dusk */
            is_open = 0U;
            dir = 2U;
            pulse = 6U;
        }
        if (pulse > 0U) {
            pulse--;
            GPIOA_ODR = dir;
        } else {
            GPIOA_ODR = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex272: Chicken-Coop Door (TIM2/DMA1/WFI + RC LDR + Dual IRLZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_opn d_cls] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_opn d_cls] [v_opn v_cls] d2a
R0 v_opn 0 100k
R1 v_cls 0 100k

{_SPICE_IRLZ44N}
{_SPICE_DFLY}

* RC-filtered LDR dawn/dusk light bridge
Vlux v_lux_src 0 PWL(0 0.4  160u 0.4  180u 2.5  480u 2.5  500u 0.4  850u 0.4)
Rlux v_lux_src v_lux 470
Clux v_lux 0 2.2n

* Dual IRLZ44N VDMOS coop-door motor drivers + inductive coils + flyback diodes
Vsup v_sup 0 DC 12
Rgo v_opn v_go 47
Mopn v_lo v_go 0 0 IRLZ44N
Lo v_sup v_lon 150u
Ro v_lon v_lo 12
Dfo v_lo v_sup D_fly

Rgc v_cls v_gc 47
Mcls v_lc v_gc 0 0 IRLZ44N
Lc v_sup v_lcn 150u
Rc v_lcn v_lc 12
Dfc v_lc v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 850u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_opn) v(v_cls)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vo, vc = ys
        to = _first_high(t, vo, 1.65)
        tc = _first_high(t, vc, 1.65)
        ok = (150e-6 < to < 450e-6) and (480e-6 < tc < 800e-6)
        return ok, f"tOpen={to*1e6:.0f}us, tClose={tc*1e6:.0f}us"

    return build_and_run(272, SUITE, "coop_door", "Coop Door TIM2/DMA + IRLZ44N", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 273: Wine-cooler Peltier low-ripple temperature stabilizer (TIM2 + DMA1_CH1 + DAC + WFI + IRFZ44N)
# ---------------------------------------------------------------------------
def ex273() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0=LOCK_OK */
    DAC_CR = (1UL << 0);

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    const int32_t sp = 2048; /* 1.65V wine cellar target */
    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        int32_t fb = (int32_t)(g_adc_buf[0] + g_adc_buf[1]) >> 1;
        int32_t err = sp - fb;
        int32_t u = 2048 + err * 2;
        if (u > 4095) u = 4095;
        if (u < 0) u = 0;
        uint32_t dac_val = (uint32_t)u;
        if (dac_val != last_dac) {
            DAC_DHR12R1 = dac_val;
            last_dac = dac_val;
        }
        int32_t aerr = (err < 0) ? -err : err;
        GPIOA_ODR = (aerr < 250) ? 1UL : 0UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex273: Wine-Cooler Peltier Stabilizer (TIM2/DMA1/WFI + DAC Closed-Loop + IRFZ44N)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_lok] [v_lok] d2a
R0 v_lok 0 100k

{_SPICE_IRFZ44N}
{_SPICE_DFLY}

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_pelt jit_dac0

* First-order thermal RC plant (tau ~ 100us)
Rp v_pelt v_cellar 1k
Cp v_cellar 0 100n

* IRFZ44N VDMOS Peltier current stage (indicator/drive stage)
Vsup v_sup 0 DC 12
B_drv v_drv 0 V = 4 * V(v_pelt)
Rg v_drv v_g 22
Mp v_pd v_g 0 0 IRFZ44N
Rp_ld v_sup v_pd 12
Dfp v_pd v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cellar] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 3u 1.0m 0 3u
.control
set wr_vecnames
run
wrdata {wave} v(v_pelt) v(v_cellar) v(v_lok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vl = ys
        ss = avg_in(t, vc, 0.7e-3, 0.98e-3)
        rip = ptp_in(t, vc, 0.7e-3, 0.98e-3)
        lok = val_at(t, vl, 0.9e-3)
        ok = (1.35 < ss < 1.95) and (rip < 0.35) and (lok > 3.0)
        return ok, f"CellarSS={ss:.2f}V, Ripple={rip:.2f}Vpp, Lock={lok:.1f}V"

    return build_and_run(273, SUITE, "wine_cooler_peltier", "Peltier TIM2/DMA/WFI + DAC/IRFZ44N", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 274: Dehumidifier frost-defrost cycle (TIM2 + DMA1_CH1 + WFI + 2N2222/IRLZ44N)
# ---------------------------------------------------------------------------
def ex274() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=COMP, PA1=DEFROST */
    GPIOA_ODR = 1UL;

    dma1_ch1_adc_init(g_adc_buf, 2U);
    tim2_init_irq(7U, 89U); /* 10 us */

    uint32_t defrost = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t coil = ((uint32_t)g_adc_buf[0] + g_adc_buf[1]) >> 1;
        if (coil < 1117U) defrost = 1U;       /* < 0.9V frost */
        else if (coil > 2234U) defrost = 0U;  /* > 1.8V thawed */

        GPIOA_ODR = defrost ? 2UL : 1UL;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex274: Dehumidifier Defrost (TIM2/DMA1/WFI + RC Coil + 2N2222/VSWITCH + IRLZ44N)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_comp d_def] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_comp d_def] [v_comp v_def] d2a
R0 v_comp 0 100k
R1 v_def 0 100k

{_SPICE_2N2222}
{_SPICE_IRLZ44N}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* RC-filtered evaporator-coil thermistor
Vcoil v_cl_src 0 PWL(0 2.0  200u 2.0  220u 0.6  480u 0.6  520u 2.1  750u 2.1)
Rcl v_cl_src v_coil 470
Ccl v_coil 0 2.2n

* 2N2222 compressor relay driver + inductive coil + flyback + VSWITCH
Vsup v_sup 0 DC 12
Rbc v_comp v_bc 1k
Qc v_cc v_bc 0 Q2N2222
Lc v_sup v_cn 100u
Rc v_cn v_cc 120
Dfc v_cc v_sup D_fly
B_ctl v_ctl 0 V = V(v_sup) - V(v_cc)
S_comp v_sup v_cl_ld v_ctl 0 sw_rly
R_cl_ld v_cl_ld 0 24

* IRLZ44N VDMOS defrost heater driver + flyback
Rgd v_def v_gd 47
Mdef v_dd v_gd 0 0 IRLZ44N
Rdef v_sup v_dd 24
Dfd v_dd v_sup D_fly

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_coil] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 750u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_coil) v(v_comp) v(v_def)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, vc, vd = ys
        ok = (val_at(t, vc, 100e-6) > 3.0 and val_at(t, vd, 100e-6) < 0.2
              and val_at(t, vc, 350e-6) < 0.2 and val_at(t, vd, 350e-6) > 3.0
              and val_at(t, vc, 680e-6) > 3.0 and val_at(t, vd, 680e-6) < 0.2)
        return ok, f"Norm={val_at(t,vc,100e-6):.1f}V, Frost={val_at(t,vd,350e-6):.1f}V, Thaw={val_at(t,vc,680e-6):.1f}V"

    return build_and_run(274, SUITE, "dehumidifier_defrost", "Dehumidifier TIM2/DMA + 2N2222/IRLZ44N", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 275: Smart plug zero-cross relay + overload breaker (TIM2 + WFI + 2N2222 + VSWITCH)
# ---------------------------------------------------------------------------
def ex275() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_tick = 0U;

static uint32_t adc1_sample(uint32_t ch) {
    ADC1_SQR3 = ch;
    ADC1_CR2 = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0UL) {}
    return ADC1_DR & 0x0FFFU;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick = 1U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA + ADC1 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=RELAY, PA1=TRIP_LED */
    GPIOA_ODR = 0U;
    ADC1_CR2 = 1UL;

    tim2_init_irq(7U, 89U); /* 10 us periodic zero-cross & overload monitor */

    uint32_t on = 0U, tripped = 0U;
    for (;;) {
        while (!g_tick) {
            __asm__ volatile("wfi");
        }
        g_tick = 0U;
        uint32_t vac = adc1_sample(0U);
        uint32_t iload = adc1_sample(1U);

        if (iload > 2730U) { /* > 2.2V overload breaker trip */
            tripped = 1U;
            on = 0U;
        }
        if (!tripped && !on && vac < 400U) { /* close near zero-cross */
            on = 1U;
        }
        GPIOA_ODR = (on ? 1UL : 0UL) | (tripped ? 2UL : 0UL);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex275: Smart Plug Zero-Cross Relay + Breaker (TIM2/WFI + 2N2222 + VSWITCH)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rly d_trip] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rly d_trip] [v_rly v_trip] d2a
R0 v_rly 0 100k
R1 v_trip 0 100k

{_SPICE_2N2222}
{_SPICE_DFLY}
{_SPICE_VSWITCH}

* AC envelope starting high, dipping to zero-cross at 150us
Vvac v_vac 0 PWL(0 2.0  130u 2.0  150u 0.1  170u 0.1  200u 2.0  800u 2.0)
* Load current normal(0.8V) -> overload spike(2.8V) at 450us -> returns to 0.5V
Viload v_il 0 PWL(0 0.8  440u 0.8  460u 2.8  560u 2.8  580u 0.5  800u 0.5)

* 2N2222 relay driver + inductive coil + flyback diode + VSWITCH AC load contact
Vsup v_sup 0 DC 12
Rb v_rly v_b 1k
Qr v_c v_b 0 Q2N2222
Lr v_sup v_n 100u
Rr v_n v_c 120
Dfr v_c v_sup D_fly
B_ctl v_ctl 0 V = V(v_sup) - V(v_c)
S_ac v_sup v_acload v_ctl 0 sw_rly
R_ac v_acload 0 24

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_vac] v_m0 jit_adc0
a_adc1 [v_il] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vac) v(v_il) v(v_rly) v(v_trip)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, vr, vt = ys
        r_pre = val_at(t, vr, 60e-6)
        r_on = val_at(t, vr, 300e-6)
        r_trip = val_at(t, vr, 650e-6)
        t_trip = val_at(t, vt, 650e-6)
        ok = (r_pre < 0.2 and r_on > 3.0 and r_trip < 0.2 and t_trip > 3.0)
        return ok, f"PreZC={r_pre:.1f}V, On={r_on:.1f}V, Trip={r_trip:.1f}V/LED={t_trip:.1f}V"

    return build_and_run(275, SUITE, "smart_plug_breaker", "Smart Plug TIM2/WFI + 2N2222 + VSWITCH", c_code, netlist, 4, verify)


ALL_RUNNERS = [
    ex251, ex252, ex253, ex254, ex255,
    ex256, ex257, ex258, ex259, ex260,
    ex261, ex262, ex263, ex264, ex265,
    ex266, ex267, ex268, ex269, ex270,
    ex271, ex272, ex273, ex274, ex275,
]


if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    failed = sum(1 for r in results if not r.passed)
    sys.exit(1 if failed else 0)
