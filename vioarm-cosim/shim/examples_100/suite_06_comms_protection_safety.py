#!/usr/bin/env python3
"""Suite 6 (Examples 085-100): Safety, Automotive, Protection & Mixed-Signal Logic."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_06_comms_protection_safety"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


def _first_crossing(t: np.ndarray, y: np.ndarray, thresh: float, rising: bool = True, t0: float = 0.0) -> float | None:
    mask = t >= t0
    tm = t[mask]
    ym = y[mask]
    if len(ym) < 2:
        return None
    if rising:
        idx = np.where((ym[:-1] < thresh) & (ym[1:] >= thresh))[0]
    else:
        idx = np.where((ym[:-1] > thresh) & (ym[1:] <= thresh))[0]
    return float(tm[idx[0] + 1]) if len(idx) else None


# Shared verified STM32F103 bare-metal hardware register definitions & 72 MHz clock setup
# (Matches fw/stm32f103_oscilloscope.c and run_cosim_tests.py)
_STM32_HW_HDR = r"""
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

static void SystemClock_Config_72MHz(void) {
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

static void copy_data_bss(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}

static inline uint32_t adc1_read_ch(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2 = (1UL << 22) | (1UL << 0); /* SWSTART | ADON */
    while ((ADC1_SR & (1UL << 1)) == 0U) {}
    return ADC1_DR & 0x0FFFU;
}
"""

_VDMOS_IRFZ44N_MODEL = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22\n"
    "+ Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)



# ---------------------------------------------------------------------------
# 085: Watchdog heartbeat monitor (TIM2 IRQ 28 + WFI + RC charge pump + VDMOS RST)
# ---------------------------------------------------------------------------
def ex085() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_hb_state = 0U;
static volatile uint32_t g_hb_toggles = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_hb_toggles < 12U) {
        g_hb_toggles++;
        g_hb_state ^= 1U;
        GPIOA_BSRR = g_hb_state ? (1UL << 0) : (1UL << 16);
    } else {
        /* Simulate firmware hang: disable watchdog kick & stop TIM2 */
        GPIOA_BSRR = (1UL << 16);
        TIM2_CR1 = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 0); /* TIM2 */
    GPIOA_CRL = 0x00000003UL;  /* PA0 = 50 MHz push-pull heartbeat */
    GPIOA_ODR = 0U;

    /* TIM2 periodic heartbeat: ~50us per toggle (12 toggles -> ~600us) */
    TIM2_PSC = 71U;
    TIM2_ARR = 49U;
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
        return f"""* Ex085: Watchdog Heartbeat Monitor (TIM2 IRQ + Diode-RC Charge Pump + VDMOS RST Supervisor)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hb] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)
a_out [d_hb] [v_hb] d2a
R_pd v_hb 0 100k

* AC-coupled Schottky diode-RC charge pump: only toggling holds v_wdg high
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
Cpump v_hb v_cp 10n
D1 0 v_cp dsch
D2 v_cp v_wdg dsch
Chold v_wdg 0 10n
Rbleed v_wdg 0 22k

* Watchdog supervisor: VDMOS pulls active-low RESET_N low when charge pump decays below ~1.2V
.model m_rst VDMOS(Rg=2.0 Vto=1.5 Rd=0.5 Rs=0.2 Kp=2 Cgdmax=20p Cgdmin=5p Cgs=30p Is=1e-12)
V3v3 v_3v3 0 DC 3.3
B_rst_drv v_rdrv 0 V = 3.3 * (0.5 + 0.5 * tanh(12 * (1.2 - V(v_wdg))))
Rpu v_3v3 v_rst_n 1k
Mrst v_rst_n v_rdrv 0 0 m_rst

.tran 2u 1.2m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_hb) v(v_wdg) v(v_rst_n)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_hb, v_wdg, v_rst_n = ys
        edges_early = _rising_edges(t, v_hb, 1.65, 0.0, 0.65e-3)
        wdg_active = float(np.max(v_wdg[(t >= 0.05e-3) & (t <= 0.65e-3)]))
        wdg_hang = val_at(t, v_wdg, 1.15e-3)
        rst_alive = val_at(t, v_rst_n, 0.30e-3)
        rst_hang = val_at(t, v_rst_n, 1.15e-3)
        ok = (edges_early >= 3) and (wdg_active > 1.8) and (wdg_hang < 1.2) and (rst_alive > 2.5) and (rst_hang < 0.5)
        return ok, f"edges={edges_early}, WDG={wdg_active:.2f}->{wdg_hang:.2f}V, RST_N={rst_alive:.2f}->{rst_hang:.2f}V"

    return build_and_run(85, SUITE, "wdg_heartbeat", "WDG Heartbeat TIM2+ChargePump", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 086: Automotive 12V load-dump surge clamp + EXTI0 fast trip + VDMOS eFuse
# ---------------------------------------------------------------------------
def ex086() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: EXTI0 hardware OV comparator trip */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C */
    /* Fast hardware trip: latch OV_FAULT (PA1=1) and shut off eFuse VDMOS (PA2=0) */
    GPIOA_BSRR = (1UL << 1) | (1UL << 18);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA | AFIO */
    /* PA0=floating input (OV_COMP), PA1=out PP (OV_FAULT), PA2=out PP (EFUSE_EN) */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = (1UL << 2); /* eFuse initially closed, OV_FAULT=0 */

    /* Arm EXTI0 rising-edge interrupt (IRQ 6) */
    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex086: Automotive 12V Load-Dump Clamp + EXTI0 Fast Trip + VDMOS eFuse
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)

* 12V nominal surging to 42V load-dump (200..420us), returning to 12V
Vraw v_raw 0 PWL(0 12  190u 12  220u 42  420u 42  460u 12  600u 12)
Rsrc v_raw v_bus 10

* Primary TVS / Zener clamp at 18V + Schottky reverse guard
.model d_tvs D(Is=1e-9 N=1.1 Rs=0.2 BV=18 IBV=1m)
Dtvs 0 v_bus d_tvs

* Hardware analog OV comparator (trips when v_bus > 15.5V) -> EXTI0 (PA0)
B_ovcomp v_ovcomp 0 V = 3.3 * (0.5 + 0.5 * tanh(15 * (V(v_bus) - 15.5)))
a_in [v_ovcomp] [d_ov] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ov] [d_flt d_en] null mcu
a_out [d_flt d_en] [v_flt v_en] d2a
Rflt v_flt 0 100k
Ren  v_en  0 100k

* Real IRFZ44N VDMOS series eFuse (low-side return disconnect driven via 12V gate driver)
{_VDMOS_IRFZ44N_MODEL}
B_gdrv v_gate_drv 0 V = (V(v_en) > 1.65 ? 12.0 : 0.0)
Rg v_gate_drv v_g 10
Rload v_bus v_ld_ret 200
Mefuse v_ld_ret v_g 0 0 IRFZ44N
B_vload v_load 0 V = V(v_bus) - V(v_ld_ret)

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_bus) v(v_ovcomp) v(v_flt) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bus, v_ovcomp, v_flt, v_load = ys
        bus_pre = val_at(t, v_bus, 100e-6)
        flt_pre = val_at(t, v_flt, 100e-6)
        load_pre = val_at(t, v_load, 100e-6)
        bus_surge_max = float(np.max(v_bus))
        flt_surge = val_at(t, v_flt, 320e-6)
        load_surge = val_at(t, v_load, 320e-6)
        flt_post = val_at(t, v_flt, 560e-6)
        t_comp = _first_crossing(t, v_ovcomp, 1.65, rising=True, t0=150e-6)
        t_trip = _first_crossing(t, v_flt, 1.65, rising=True, t0=150e-6)
        lat_us = ((t_trip - t_comp) * 1e6) if (t_comp is not None and t_trip is not None) else 999.0
        ok = (
            (11.0 < bus_pre < 13.0)
            and (load_pre > 11.0)
            and (flt_pre < 0.2)
            and (bus_surge_max < 20.0)
            and (flt_surge > 3.0)
            and (load_surge < 1.0)
            and (flt_post > 3.0)
            and (lat_us < 15.0)
        )
        return ok, f"Pre={load_pre:.1f}V, ClampMax={bus_surge_max:.1f}V, TripLat={lat_us:.1f}us, LoadTrip={load_surge:.2f}V, Latch={flt_post:.1f}V"

    return build_and_run(86, SUITE, "auto_load_dump", "12V Load-Dump EXTI0+VDMOS eFuse", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 087: 3-cell Li-Ion battery balancer monitor (vioarm_adc0..2)
# ---------------------------------------------------------------------------
def ex087() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t c0 = adc1_read_ch(0U);
    uint32_t c1 = adc1_read_ch(1U);
    uint32_t c2 = adc1_read_ch(2U);
    uint32_t mx = c0, mn = c0;
    if (c1 > mx) mx = c1;
    if (c2 > mx) mx = c2;
    if (c1 < mn) mn = c1;
    if (c2 < mn) mn = c2;
    uint32_t diff = mx - mn;
    if (diff > 200U) { /* > ~0.16V scaled (> ~0.32V cell diff) */
        uint32_t set_mask = (1UL << 0);
        uint32_t clr_mask = 0U;
        if (c2 == mx) set_mask |= (1UL << 1);
        else clr_mask |= (1UL << 17);
        GPIOA_BSRR = set_mask | clr_mask;
    } else {
        GPIOA_BSRR = (1UL << 16) | (1UL << 17);
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=BAL_ALARM, PA1=BAL_EN_C2 */
    GPIOA_ODR = 0U;

    ADC1_CR2 = (1UL << 0); /* ADON */

    /* Periodic cell-balance scan every 20us */
    TIM2_PSC = 71U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex087: 3-Cell Li-Ion Battery Balancer Monitor (TIM2 IRQ + RC/Schottky + VDMOS Bleed)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_alm d_bal] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_alm d_bal] [v_alm v_bal] d2a
R0 v_alm 0 100k
R1 v_bal 0 100k

* Scaled 1:2 cell voltages (3.7V -> 1.85V, 4.2V -> 2.10V)
V3v3 v_3v3 0 DC 3.3
Vc0 v_c0 0 DC 1.85
Vc1 v_c1 0 DC 1.85
Vc2 v_c2 0 PWL(0 1.85  150u 1.85  170u 2.12  420u 2.12  440u 1.85  600u 1.85)

* RC anti-aliasing + Schottky clamp protection on ADC sense inputs
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
Rf0 v_c0 v_s0 1k
Cf0 v_s0 0 1n
Dc0p v_s0 v_3v3 dsch
Dc0n 0 v_s0 dsch

Rf1 v_c1 v_s1 1k
Cf1 v_s1 0 1n
Dc1p v_s1 v_3v3 dsch
Dc1n 0 v_s1 dsch

Rf2 v_c2 v_s2 1k
Cf2 v_s2 0 1n
Dc2p v_s2 v_3v3 dsch
Dc2n 0 v_s2 dsch

* Low-side VDMOS bleed resistor switch driven by PA1 (BAL_EN_C2)
.model m_bal VDMOS(Rg=2.0 Vto=1.5 Rd=0.5 Rs=0.2 Kp=2 Cgdmax=20p Cgdmin=5p Cgs=30p Is=1e-12)
Rbleed v_c2 v_bl 10
Mbal v_bl v_bal 0 0 m_bal

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_s0] v_m0 jit_adc0
a_adc1 [v_s1] v_m1 jit_adc1
a_adc2 [v_s2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c2) v(v_alm) v(v_bal)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_c2, v_alm, v_bal = ys
        alm_pre = val_at(t, v_alm, 80e-6)
        alm_mid = val_at(t, v_alm, 300e-6)
        bal_mid = val_at(t, v_bal, 300e-6)
        alm_end = val_at(t, v_alm, 540e-6)
        ok = (alm_pre < 0.2) and (alm_mid > 3.0) and (bal_mid > 3.0) and (alm_end < 0.2)
        return ok, f"BalPre={alm_pre:.1f}V, Imbal={alm_mid:.1f}V/En={bal_mid:.1f}V, End={alm_end:.1f}V"

    return build_and_run(87, SUITE, "liion_balancer", "3-Cell Li-Ion Balancer TIM2+VDMOS", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 088: GFCI leakage current trip detector (EXTI0 IRQ 6 + WFI + VSWITCH contactor)
# ---------------------------------------------------------------------------
def ex088() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: GFCI differential leakage trip */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C */
    /* Latch GFCI_TRIP (PA1=1) and drop safety contactor RELAY_EN (PA2=0) */
    GPIOA_BSRR = (1UL << 1) | (1UL << 18);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA | AFIO */
    /* PA0=in float (LEAK_COMP), PA1=out PP (GFCI_TRIP), PA2=out PP (RELAY_EN) */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = (1UL << 2); /* Relay closed, no fault */

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex088: GFCI Leakage Current Trip & Hardware Latch (EXTI0 + VSWITCH Contactor)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)

* Differential current sensor: balanced until 200us, leakage pulse 200..350us
Vlive v_live 0 DC 1.5
Vneut v_neut 0 PWL(0 1.5  195u 1.5  205u 0.3  350u 0.3  360u 1.5  600u 1.5)
B_diff v_diff 0 V = abs(V(v_live) - V(v_neut))

* Hardware differential comparator (> 0.5V leakage) -> EXTI0 (PA0)
B_gcmp v_gcmp 0 V = 3.3 * (0.5 + 0.5 * tanh(20 * (V(v_diff) - 0.5)))
a_in [v_gcmp] [d_leak] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_leak] [d_trip d_rly] null mcu
a_out [d_trip d_rly] [v_trip v_rly] d2a
R0 v_trip 0 100k
R1 v_rly  0 100k

* Fixed VSWITCH safety contactor controlled by PA2 (RELAY_EN)
Vbus v_bus 0 DC 12
.model sw_rly VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)
Srly v_bus v_load v_rly 0 sw_rly
Rload v_load 0 100

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_diff) v(v_gcmp) v(v_trip) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_diff, v_gcmp, v_trip, v_load = ys
        pre_load = val_at(t, v_load, 100e-6)
        pre_trip = val_at(t, v_trip, 100e-6)
        flt_load = val_at(t, v_load, 300e-6)
        flt_trip = val_at(t, v_trip, 300e-6)
        latch_trip = val_at(t, v_trip, 500e-6)
        latch_load = val_at(t, v_load, 500e-6)
        t_cmp = _first_crossing(t, v_gcmp, 1.65, rising=True, t0=150e-6)
        t_trp = _first_crossing(t, v_trip, 1.65, rising=True, t0=150e-6)
        lat_us = ((t_trp - t_cmp) * 1e6) if (t_cmp is not None and t_trp is not None) else 999.0
        ok = (
            (pre_load > 10.0) and (pre_trip < 0.2)
            and (flt_trip > 3.0) and (flt_load < 0.5)
            and (latch_trip > 3.0) and (latch_load < 0.5)
            and (lat_us < 15.0)
        )
        return ok, f"Pre={pre_load:.1f}V, TripLat={lat_us:.1f}us, Load={flt_load:.2f}V, Latch={latch_trip:.1f}V/{latch_load:.2f}V"

    return build_and_run(88, SUITE, "gfci_trip", "GFCI EXTI0 Trip+VSWITCH Latch", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 089: Reverse-polarity / under-voltage safety interlock (TIM2+WFI + VDMOS)
# ---------------------------------------------------------------------------
def ex089() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_sys_en = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    /* Divider 1/6: 9V -> 1.50V (1861), 12V -> 2.00V (2482); hysteresis 1750..1950 */
    if (!g_sys_en && v >= 1950U) {
        g_sys_en = 1U;
    } else if (g_sys_en && v < 1750U) {
        g_sys_en = 0U;
    }
    GPIOA_ODR = g_sys_en ? (1UL << 0) : (1UL << 1); /* PA0=SYS_EN, PA1=FAULT */
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=SYS_EN, PA1=FAULT */
    GPIOA_ODR = (1UL << 1);                 /* Start in FAULT until rail valid */
    ADC1_CR2  = 1UL;

    TIM2_PSC = 8U;
    TIM2_ARR = 59U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex089: Reverse-Polarity & UV Interlock (TIM2+WFI + Schottky + Real VDMOS Load Switch)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_en d_flt] [v_en v_flt] d2a
R0 v_en  0 100k
R1 v_flt 0 100k

* Supply sweeps: -12V (revpol) -> +5V (UV) -> +12V (normal)
Vin v_in 0 PWL(0 -12  150u -12  160u 5  320u 5  330u 12  600u 12)
.model d_rev D(Is=1e-6 N=1.05 Rs=0.2)
Drev v_in v_prot d_rev
Rprot v_prot 0 10k

* Real IRFZ44N VDMOS load switch enabled by PA0 (SYS_EN) through 12V gate driver
{_VDMOS_IRFZ44N_MODEL}
B_gdrv v_gdrv 0 V = (V(v_en) > 1.65 ? 12.0 : 0.0)
Rg v_gdrv v_g 10
Rload v_prot v_ld_ret 50
Msw v_ld_ret v_g 0 0 IRFZ44N
B_vload v_load 0 V = V(v_prot) - V(v_ld_ret)

* 1/6 voltage divider to vioarm_adc0
Rd1 v_prot v_sense 50k
Rd2 v_sense 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_prot) v(v_en) v(v_flt) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_prot, v_en, v_flt, v_load = ys
        rp_prot = val_at(t, v_prot, 80e-6)
        rp_en = val_at(t, v_en, 80e-6)
        uv_en = val_at(t, v_en, 240e-6)
        uv_ld = val_at(t, v_load, 240e-6)
        ok_en = val_at(t, v_en, 500e-6)
        ok_flt = val_at(t, v_flt, 500e-6)
        ok_ld = val_at(t, v_load, 500e-6)
        ok = (
            (rp_prot > -0.2) and (rp_en < 0.2)
            and (uv_en < 0.2) and (uv_ld < 0.5)
            and (ok_en > 3.0) and (ok_flt < 0.2) and (ok_ld > 10.0)
        )
        return ok, f"RevProt={rp_prot:.2f}V/EN={rp_en:.1f}V, UV_Ld={uv_ld:.2f}V, Norm_Ld={ok_ld:.1f}V/FLT={ok_flt:.1f}V"

    return build_and_run(89, SUITE, "revpol_uv_interlock", "RevPol+UV TIM2+VDMOS Switch", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 090: AC zero-crossing detector & delayed triac trigger (EXTI0 + TIM2 + WFI)
# ---------------------------------------------------------------------------
def ex090() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_phase = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: zero-crossing edge */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,  /* IRQ 28: phase-delay timer */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    /* Arm TIM2 for firing-angle delay */
    g_phase = 1U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_CR1 = 1U;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_phase == 1U) {
        GPIOA_BSRR = (1UL << 1);  /* Fire triac gate pulse on PA1 */
        g_phase = 2U;
    } else {
        GPIOA_BSRR = (1UL << 17); /* End gate pulse */
        g_phase = 0U;
        TIM2_CR1 = 0U;            /* Wait for next zero-crossing */
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA | AFIO */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000034UL;               /* PA0=in(ZC), PA1=out(GATE) */
    GPIOA_ODR = 0U;

    TIM2_PSC = 8U;
    TIM2_ARR = 79U;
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
        return f"""* Ex090: AC Zero-Crossing Detector & Delayed Triac Trigger (EXTI0 + TIM2 + WFI)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)

* Scaled AC sine (2.5 kHz -> 200us half-cycle) + zero-cross pulse generator
Vac v_ac 0 SIN(0 3.3 2.5k)
B_zc v_zc 0 V = (abs(V(v_ac)) < 0.7 ? 3.3 : 0.0)
a_in [v_zc] [d_zc] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_zc] [d_gate] null mcu
a_out [d_gate] [v_gate] d2a
Rg v_gate 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_zc) v(v_gate)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_zc, v_gate = ys
        zc_edges = _rising_edges(t, v_zc, 1.65, 0.0, 800e-6)
        gate_edges = _rising_edges(t, v_gate, 1.65, 0.0, 800e-6)
        gate_ptp = ptp_in(t, v_gate, 0.0, 800e-6)
        t_zc = _first_crossing(t, v_zc, 1.65, rising=True, t0=100e-6)
        t_gt = _first_crossing(t, v_gate, 1.65, rising=True, t0=(t_zc if t_zc is not None else 100e-6))
        dly_us = ((t_gt - t_zc) * 1e6) if (t_zc is not None and t_gt is not None) else 0.0
        ok = (zc_edges >= 2) and (gate_edges >= 2) and (gate_ptp > 3.0) and (dly_us > 5.0)
        return ok, f"ZC={zc_edges}, Gate={gate_edges}, PhaseDelay={dly_us:.1f}us, ptp={gate_ptp:.2f}V"

    return build_and_run(90, SUITE, "zc_triac_trigger", "Zero-Cross EXTI0+TIM2 Triac", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 091: Digital Schmitt-trigger glitch filter
# ---------------------------------------------------------------------------
def ex091() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_cnt = 0U;
static volatile uint32_t g_state = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t cnt = g_cnt;
    uint32_t state = g_state;
    if ((GPIOA_IDR & 1U) != 0U) {
        if (cnt < 4U) cnt++;
    } else {
        if (cnt > 0U) cnt--;
    }
    if (cnt >= 3U) state = 1U;
    else if (cnt <= 1U) state = 0U;
    g_cnt = cnt;
    g_state = state;
    GPIOA_BSRR = state ? (1UL << 1) : (1UL << 17);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 0); /* TIM2 */
    GPIOA_CRL = 0x00000034UL;  /* PA0=input(noisy), PA1=output(clean) */
    GPIOA_ODR = 0U;

    /* 5us periodic sample: 2us glitches increment cnt by at most 1 (< 3 threshold) */
    TIM2_PSC = 71U;
    TIM2_ARR = 4U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex091: Digital Schmitt-Trigger Glitch Filter (TIM2 IRQ + WFI + RC/Schottky Conditioning)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)

V3v3 v_3v3 0 DC 3.3
* Low with 2us glitch at 80us, clean high 220..440us, then low with 2us glitch at 520us
Vin v_in 0 PWL(0 0  79u 0  80u 3.3  82u 3.3  83u 0  219u 0  220u 3.3  440u 3.3  441u 0  519u 0  520u 3.3  522u 3.3  523u 0  600u 0)

* RC ESD conditioning + Schottky input clamps
R_in v_in v_cond 100
C_in v_cond 0 1n
Dp v_cond v_3v3 dsch
Dn 0 v_cond dsch
a_in [v_cond] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_in] [d_out] null mcu
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_out)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_in, v_out = ys
        glitch1_max = float(np.max(v_out[(t >= 0.0) & (t <= 180e-6)]))
        pulse_mid = val_at(t, v_out, 360e-6)
        glitch2_max = float(np.max(v_out[(t >= 500e-6) & (t <= 600e-6)]))
        ok = (glitch1_max < 0.5) and (pulse_mid > 3.0) and (glitch2_max < 0.5)
        return ok, f"Glitch1_max={glitch1_max:.2f}V, Pulse={pulse_mid:.2f}V, Glitch2_max={glitch2_max:.2f}V"

    return build_and_run(91, SUITE, "schmitt_glitch_filter", "Schmitt Glitch Filter TIM2+RC", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 092: Frequency-to-voltage converter & overspeed alarm (EXTI0 + TIM2 + WFI)
# ---------------------------------------------------------------------------
def ex092() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_edges = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: tach rising edge */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler,  /* IRQ 28: gate window timer */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_edges++;
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t cnt = g_edges;
    g_edges = 0U;
    /* Low speed 5 kHz -> 0-1 edge per window; High speed 33 kHz -> >= 3 edges */
    GPIOA_BSRR = (cnt >= 2U) ? (1UL << 1) : (1UL << 17);
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA | AFIO */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000034UL;               /* PA0=tach in, PA1=OVERSPEED */
    GPIOA_ODR = 0U;

    /* ~160us measurement window: 5 kHz -> 0-1 edge, 33 kHz -> ~5 edges */
    TIM2_PSC = 71U;
    TIM2_ARR = 159U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex092: F2V Converter & Overspeed Alarm (EXTI0 Tach + TIM2 Window + WFI)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)

* Low-speed tach (5 kHz) 0..350us, high-speed tach (33 kHz) 350..800us
Vlow v_lo 0 PULSE(0 3.3 0 1u 1u 100u 200u)
Vhi  v_hi 0 PULSE(0 3.3 0 1u 1u 15u 30u)
B_tach v_tach 0 V = (time < 350u ? V(v_lo) : V(v_hi))
a_in [v_tach] [d_tach] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_tach] [d_ovr] null mcu
a_out [d_ovr] [v_ovr] d2a
Ro v_ovr 0 100k

* Analog Schottky F2V charge pump
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
Cf v_tach v_cp 1n
Df1 0 v_cp dsch
Df2 v_cp v_f2v dsch
Chold v_f2v 0 4.7n
Rbl v_f2v 0 100k

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_f2v) v(v_ovr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_f2v, v_ovr = ys
        ovr_lo = val_at(t, v_ovr, 250e-6)
        ovr_hi = float(np.max(v_ovr[(t >= 450e-6) & (t <= 800e-6)]))
        f2v_lo = avg_in(t, v_f2v, 100e-6, 300e-6)
        f2v_hi = avg_in(t, v_f2v, 550e-6, 800e-6)
        ok = (ovr_lo < 0.2) and (ovr_hi > 3.0) and (f2v_hi > f2v_lo)
        return ok, f"F2V_lo={f2v_lo:.2f}V, F2V_hi={f2v_hi:.2f}V, OVR_lo={ovr_lo:.1f}V, OVR_hi={ovr_hi:.1f}V"

    return build_and_run(92, SUITE, "f2v_overspeed", "F2V EXTI0+TIM2 Overspeed", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 093: PWM duty-cycle meter
# ---------------------------------------------------------------------------
def ex093() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_hi = 0U;
static volatile uint32_t g_tot = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if ((GPIOA_IDR & 1U) != 0U) g_hi++;
    g_tot++;
    if (g_tot >= 30U) {
        GPIOA_BSRR = (g_hi > 15U) ? (1UL << 1) : (1UL << 17);
        g_hi = 0U;
        g_tot = 0U;
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 0); /* TIM2 */
    GPIOA_CRL = 0x00000034UL;  /* PA0=PWM in, PA1=HIGH_DUTY flag */
    GPIOA_ODR = 0U;

    /* 4us oversampling tick, 30-sample (120us) window over 50us PWM */
    TIM2_PSC = 71U;
    TIM2_ARR = 3U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex093: PWM Duty-Cycle Meter (25% -> 75%, TIM2 IRQ + WFI + RC/Schottky)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)

V3v3 v_3v3 0 DC 3.3
V25 v_25 0 PULSE(0 3.3 0 0.5u 0.5u 12u 50u)
V75 v_75 0 PULSE(0 3.3 0 0.5u 0.5u 37u 50u)
B_pwm v_pwm 0 V=(time < 300u ? V(v_25) : V(v_75))

* RC input conditioning + Schottky ESD clamps
R_in v_pwm v_cond 220
C_in v_cond 0 1n
Dp v_cond v_3v3 dsch
Dn 0 v_cond dsch
a_in [v_cond] [d_pwm] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_pwm] [d_hd] null mcu
a_out [d_hd] [v_hd] d2a
Ro v_hd 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_hd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pwm, v_hd = ys
        hd_25 = avg_in(t, v_hd, 120e-6, 280e-6)
        hd_75 = avg_in(t, v_hd, 500e-6, 700e-6)
        ok = (hd_25 < 0.5) and (hd_75 > 2.5)
        return ok, f"Duty25_flag={hd_25:.2f}V, Duty75_flag={hd_75:.2f}V"

    return build_and_run(93, SUITE, "pwm_duty_meter", "PWM Duty Meter TIM2+RC", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 094: Dead-time complementary half-bridge gate driver (TIM2+WFI + Dual VDMOS)
# ---------------------------------------------------------------------------
def ex094() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_step = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t s = g_step & 3U;
    g_step++;
    if (s == 0U || s == 2U) {
        GPIOA_ODR = 0U;          /* Hardware dead-time interval */
    } else if (s == 1U) {
        GPIOA_ODR = (1UL << 0);  /* HI on */
    } else {
        GPIOA_ODR = (1UL << 1);  /* LO on */
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    RCC_APB1ENR |= (1UL << 0); /* TIM2 */
    GPIOA_CRL = 0x00000033UL;  /* PA0=HI, PA1=LO */
    GPIOA_ODR = 0U;

    TIM2_PSC = 8U;
    TIM2_ARR = 119U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex094: Dead-Time Half-Bridge Driver (TIM2+WFI + Dual IRFZ44N VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_hi d_lo] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=25n t_fall=25n)
a_out [d_hi d_lo] [v_hi v_lo] d2a
R0 v_hi 0 100k
R1 v_lo 0 100k

* Real dual IRFZ44N VDMOS half-bridge with 12V bus & isolated high-side Vgs driver
{_VDMOS_IRFZ44N_MODEL}
.options method=gear reltol=3e-3
Vbus v_bus 0 DC 12
B_drv_hi v_gh_drv v_sw V = (V(v_hi) > 1.65 ? 12.0 : 0.0)
B_drv_lo v_gl_drv 0    V = (V(v_lo) > 1.65 ? 12.0 : 0.0)
Rgh v_gh_drv v_gh 10
Rgl v_gl_drv v_gl 10
Mhi v_bus v_gh v_sw v_sw IRFZ44N
Mlo v_sw  v_gl 0    0    IRFZ44N
Rload v_sw 0 100

.tran 1u 600u 0 1u
.control
set wr_vecnames
run
wrdata {wave} v(v_hi) v(v_lo) v(v_sw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_hi, v_lo, v_sw = ys
        hi_ptp = ptp_in(t, v_hi, 0.0, 600e-6)
        lo_ptp = ptp_in(t, v_lo, 0.0, 600e-6)
        sw_ptp = ptp_in(t, v_sw, 0.0, 600e-6)
        overlap = float(np.max(np.minimum(v_hi, v_lo)))
        ok = (hi_ptp > 3.0) and (lo_ptp > 3.0) and (sw_ptp > 10.0) and (overlap < 0.5)
        return ok, f"HI={hi_ptp:.2f}V, LO={lo_ptp:.2f}V, SW_ptp={sw_ptp:.1f}V, overlap={overlap:.2f}V"

    return build_and_run(94, SUITE, "deadtime_halfbridge", "Dead-Time TIM2+Dual VDMOS HB", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 095: 4-bit binary ripple counter / clock divider (PA0 clk -> PB0..PB3)
# ---------------------------------------------------------------------------
def ex095() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void EXTI0_IRQHandler(void);

static volatile uint32_t g_cnt = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)EXTI0_IRQHandler, /* IRQ 6: clock rising edge */
    (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C */
    g_cnt = (g_cnt + 1U) & 0x0FU;
    GPIOB_ODR = g_cnt;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0); /* GPIOA | GPIOB | AFIO */
    GPIOA_CRL = 0x00000004UL;  /* PA0 input */
    GPIOB_CRL = 0x00003333UL;  /* PB0..PB3 50 MHz push-pull output */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex095: 4-Bit Binary Ripple Counter (EXTI0 IRQ + WFI + RC/Schottky)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)

V3v3 v_3v3 0 DC 3.3
Vclk v_clk 0 PULSE(0 3.3 10u 1u 1u 20u 40u)

* RC input conditioning + Schottky ESD clamps
R_in v_clk v_cond 220
C_in v_cond 0 1n
Dp v_cond v_3v3 dsch
Dn 0 v_cond dsch
a_in [v_cond] [d_clk] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1;PB2;PB3"] delay=1n)
a_mcu [d_clk] [d_q0 d_q1 d_q2 d_q3] null mcu
a_out [d_q0 d_q1 d_q2 d_q3] [v_q0 v_q1 v_q2 v_q3] d2a
R0 v_q0 0 100k
R1 v_q1 0 100k
R2 v_q2 0 100k
R3 v_q3 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_q0) v(v_q1) v(v_q2) v(v_q3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        q0, q1, q2, q3 = ys
        e0 = _rising_edges(t, q0, 1.65, 0.0, 700e-6)
        e1 = _rising_edges(t, q1, 1.65, 0.0, 700e-6)
        e2 = _rising_edges(t, q2, 1.65, 0.0, 700e-6)
        e3 = _rising_edges(t, q3, 1.65, 0.0, 700e-6)
        ok = (e0 >= 6) and (e1 >= 3) and (e2 >= 1) and (e3 >= 1)
        return ok, f"edges q0={e0}, q1={e1}, q2={e2}, q3={e3}"

    return build_and_run(95, SUITE, "ripple_counter_4bit", "4-Bit Counter EXTI0+RC", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 096: 4-line priority fault encoder (PA0..PA3 -> PB0..PB1)
# ---------------------------------------------------------------------------
def ex096() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t in = GPIOA_IDR & 0x0FU;
    uint32_t code = 0U;
    if (in & 8U) code = 3U;
    else if (in & 4U) code = 2U;
    else if (in & 2U) code = 1U;
    else if (in & 1U) code = 0U;
    GPIOB_ODR = code;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00004444UL;               /* PA0..PA3 input */
    GPIOB_CRL = 0x00000033UL;               /* PB0..PB1 50 MHz push-pull output */
    GPIOB_ODR = 0U;

    /* Periodic priority-fault scan every 5us */
    TIM2_PSC = 71U;
    TIM2_ARR = 4U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex096: 4-Line Priority Fault Encoder (TIM2 IRQ + WFI + RC/Schottky)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)

V3v3 v_3v3 0 DC 3.3
* Overlapping assertions: PA0 always on; PA1 @ 120u; PA2 @ 240u; PA3 @ 360u
Vf0 v_f0 0 DC 3.3
Vf1 v_f1 0 PWL(0 0  119u 0  120u 3.3  500u 3.3)
Vf2 v_f2 0 PWL(0 0  239u 0  240u 3.3  500u 3.3)
Vf3 v_f3 0 PWL(0 0  359u 0  360u 3.3  500u 3.3)

* RC ESD conditioning + Schottky clamps on all 4 fault inputs
Rf0 v_f0 v_fi0 220
Cf0 v_fi0 0 1n
Df0p v_fi0 v_3v3 dsch
Df0n 0 v_fi0 dsch

Rf1 v_f1 v_fi1 220
Cf1 v_fi1 0 1n
Df1p v_fi1 v_3v3 dsch
Df1n 0 v_fi1 dsch

Rf2 v_f2 v_fi2 220
Cf2 v_fi2 0 1n
Df2p v_fi2 v_3v3 dsch
Df2n 0 v_fi2 dsch

Rf3 v_f3 v_fi3 220
Cf3 v_fi3 0 1n
Df3p v_fi3 v_3v3 dsch
Df3n 0 v_fi3 dsch

a_in [v_fi0 v_fi1 v_fi2 v_fi3] [d_f0 d_f1 d_f2 d_f3] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2;PA3" "PB0;PB1"] delay=1n)
a_mcu [d_f0 d_f1 d_f2 d_f3] [d_c0 d_c1] null mcu
a_out [d_c0 d_c1] [v_c0 v_c1] d2a
R0 v_c0 0 100k
R1 v_c1 0 100k

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_c0) v(v_c1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        c0, c1 = ys
        def code_at(ts: float) -> int:
            b0 = 1 if val_at(t, c0, ts) > 1.65 else 0
            b1 = 1 if val_at(t, c1, ts) > 1.65 else 0
            return b0 + 2 * b1
        p0, p1, p2, p3 = code_at(60e-6), code_at(180e-6), code_at(300e-6), code_at(440e-6)
        ok = (p0 == 0) and (p1 == 1) and (p2 == 2) and (p3 == 3)
        return ok, f"codes=[{p0},{p1},{p2},{p3}]"

    return build_and_run(96, SUITE, "priority_encoder_4line", "Priority Encoder TIM2+RC", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 097: Voltage-controlled oscillator / VCO (vioarm_adc0 -> PA0 freq)
# ---------------------------------------------------------------------------
def ex097() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

static volatile uint32_t g_vco_state = 0U;

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    g_vco_state ^= 1U;
    GPIOA_BSRR = g_vco_state ? (1UL << 0) : (1UL << 16);
    /* Modulate TIM2 auto-reload: 10 kHz (50us half) vs ~41.7 kHz (12us half) */
    TIM2_ARR = (v > 2000U) ? 11U : 49U;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 50 MHz push-pull VCO output */
    GPIOA_ODR = 0U;

    ADC1_CR2 = (1UL << 0); /* ADON */

    /* Start at low frequency: 50us half-period (10 kHz) */
    TIM2_PSC = 71U;
    TIM2_ARR = 49U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex097: Voltage-Controlled Oscillator / VCO (TIM2 dynamic ARR + RC/Schottky + VDMOS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_vco] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_vco] [v_vco] d2a
Ro v_vco 0 100k

V3v3 v_3v3 0 DC 3.3
Vctrl v_ctrl 0 PWL(0 0.5  300u 0.5  310u 2.8  600u 2.8)

* RC anti-aliasing + Schottky clamp protection on VCO control input
.model dsch D(Is=1e-6 N=1.05 Rs=0.5)
R_ctrl v_ctrl v_cf 1k
C_ctrl v_cf 0 1n
Dp v_cf v_3v3 dsch
Dn 0 v_cf dsch

* VDMOS output driver stage
.model m_vco VDMOS(Rg=2.0 Vto=1.5 Rd=0.5 Rs=0.2 Kp=2 Cgdmax=20p Cgdmin=5p Cgs=30p Is=1e-12)
Rpu v_3v3 v_drv 1k
Mvco v_drv v_vco 0 0 m_vco

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ctrl) v(v_vco)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ctrl, v_vco = ys
        e_lo = _rising_edges(t, v_vco, 1.65, 0.0, 300e-6)
        e_hi = _rising_edges(t, v_vco, 1.65, 310e-6, 600e-6)
        ok = (e_lo >= 1) and (e_hi >= 2 * e_lo)
        return ok, f"edges_lo={e_lo}, edges_hi={e_hi}"

    return build_and_run(97, SUITE, "vco_adc_to_freq", "VCO TIM2+RC+VDMOS Driver", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 098: Windowed brownout + OV rail supervisor (TIM2 + DMA1_CH1 + WFI + VDMOS crowbar)
# ---------------------------------------------------------------------------
def ex098() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

#define CAP_LEN 2U
static volatile uint16_t g_mon_buf[CAP_LEN];

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> hardware DMA1_CH1 transfers to g_mon_buf[] */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void Reset_Handler(void) {
    copy_data_bss();
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL;               /* PA0=RAIL_OK, PA1=OV_FLAG */
    GPIOA_ODR = 0U;

    /* DMA1 Channel 1 circular 16-bit ADC1_DR -> g_mon_buf[] */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_mon_buf[0];
    DMA1_CNDTR1 = CAP_LEN;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC = 0U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        if ((DMA1_ISR & (1UL << 1)) != 0UL) {
            DMA1_IFCR = (1UL << 1);
            uint32_t sum = 0U;
            for (uint32_t i = 0U; i < CAP_LEN; i++) {
                sum += (g_mon_buf[i] & 0x0FFFU);
            }
            uint32_t v = sum / CAP_LEN;
            uint32_t ov = (v > 2850U) ? 1U : 0U;
            uint32_t ok = ((v >= 1365U) && !ov) ? 1U : 0U;
            GPIOA_ODR = ok | (ov << 1);
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex098: Windowed BOR + OV Supervisor (TIM2 + DMA1_CH1 + VDMOS Crowbar)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_ov] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ok d_ov] [v_ok v_ov] d2a
R0 v_ok 0 100k
R1 v_ov 0 100k

Vvdd v_vdd 0 PWL(0 3.3  150u 3.3  170u 1.2  260u 1.2  280u 3.3  600u 3.3)
Vmon v_mon 0 PWL(0 1.65 370u 1.65 385u 2.8  500u 2.8  515u 1.65 600u 1.65)

* Real VDMOS crowbar shunt clamps protected rail when OV_FLAG asserts
.model m_cb VDMOS(Rg=2.0 Vto=1.5 Rd=0.5 Rs=0.2 Kp=2 Cgdmax=20p Cgdmin=5p Cgs=30p Is=1e-12)
Rcb_src v_mon v_prot 100
Mcb v_prot v_ov 0 0 m_cb

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_mon] v_m0 jit_adc0
a_vdd  [v_vdd] v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_ok) v(v_ov) v(v_prot)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_vdd, v_ok, v_ov, v_prot = ys
        ok_pre = val_at(t, v_ok, 120e-6)
        ok_bor = val_at(t, v_ok, 215e-6)
        ok_rec = val_at(t, v_ok, 340e-6)
        ok_ov = val_at(t, v_ok, 450e-6)
        fl_ov = val_at(t, v_ov, 450e-6)
        prot_ov = val_at(t, v_prot, 450e-6)
        ok_end = val_at(t, v_ok, 560e-6)
        fl_end = val_at(t, v_ov, 560e-6)
        passed = (
            (ok_pre > 3.0) and (ok_bor < 0.2) and (ok_rec > 3.0)
            and (ok_ov < 0.2) and (fl_ov > 3.0) and (prot_ov < 0.5)
            and (ok_end > 3.0) and (fl_end < 0.2)
        )
        return passed, f"Pre={ok_pre:.1f}V, BOR={ok_bor:.1f}V, Rec={ok_rec:.1f}V, OV_Cb={prot_ov:.2f}V, End={ok_end:.1f}/{fl_end:.1f}V"

    return build_and_run(98, SUITE, "windowed_supervisor", "BOR+OV TIM2+DMA1+VDMOS CB", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 099: Analog peak-hold & reset controller (TIM2 IRQ 28 + WFI + VDMOS discharge)
# ---------------------------------------------------------------------------
def ex099() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_read_ch(0U);
    if (v > 2234U) { /* > 1.8V: fire VDMOS discharge switch */
        GPIOA_BSRR = (1UL << 0);
    } else {
        GPIOA_BSRR = (1UL << 16);
    }
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL;               /* PA0 = 50 MHz push-pull RST_SW */
    GPIOA_ODR = 0U;
    ADC1_CR2  = (1UL << 0);                 /* ADON */

    /* Periodic peak-hold scan every 20us */
    TIM2_PSC = 71U;
    TIM2_ARR = 19U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex099: Analog Peak-Hold & Reset Controller (VDMOS Discharge)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_rst] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_rst] [v_rst] d2a
R0 v_rst 0 100k

* Input pulse charges hold cap through Schottky diode to ~2.7V
Vin v_in 0 PWL(0 0.2  50u 0.2  100u 2.9  160u 2.9  180u 0.2  600u 0.2)
.model d_pk D(Is=1e-6 N=1.05 Rs=1)
Dpk v_in v_pk d_pk
Chold v_pk 0 10n
Rleak v_pk 0 1Meg

* Real logic-level VDMOS discharge transistor controlled by PA0
.model m_rst VDMOS(Rg=2.0 Vto=1.5 Rd=0.5 Rs=0.2 Kp=2 Cgdmax=20p Cgdmin=5p Cgs=30p Is=1e-12)
Mrst v_pk v_rst 0 0 m_rst

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pk] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pk) v(v_rst)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pk, v_rst = ys
        pk_max = float(np.max(v_pk))
        rst_max = float(np.max(v_rst))
        pk_end = val_at(t, v_pk, 560e-6)
        ok = (pk_max > 1.8) and (rst_max > 3.0) and (pk_end < 1.0)
        return ok, f"PK_max={pk_max:.2f}V, RST_max={rst_max:.1f}V, PK_end={pk_end:.2f}V"

    return build_and_run(99, SUITE, "peak_hold_reset", "Peak-Hold & VDMOS Reset Ctrl", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 100: Full CubeIDE SoB demo (72MHz + TIM2+WFI + 2 DAC + 4 ADC + VDD + VDMOS)
# ---------------------------------------------------------------------------
def ex100() -> ExampleResult:
    c_code = _STM32_HW_HDR + r"""
void Reset_Handler(void);
void Default_Handler(void);
void TIM2_IRQHandler(void);

__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {
    (uint32_t)&_estack, (uint32_t)Reset_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, 0, 0, 0, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, 0,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)TIM2_IRQHandler, /* IRQ 28 */
};

void Default_Handler(void) {
    for (;;) { __asm__ volatile("wfi"); }
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t d0 = adc1_read_ch(0U);
    uint32_t d1 = adc1_read_ch(1U);
    uint32_t s2 = adc1_read_ch(2U);
    uint32_t f3 = adc1_read_ch(3U);

    uint32_t out = (1UL << 0);            /* PA0 = SYS_ALIVE */
    if (d0 > d1) out |= (1UL << 1);      /* PA1 = DAC_OK */
    if (s2 > 2234U) out |= (1UL << 2);   /* PA2 = SENSOR_HI (>1.8V) */
    if (f3 > 2482U) out |= (1UL << 3);   /* PA3 = FAULT (>2.0V) -> VDMOS eFuse cut */
    GPIOA_ODR = out;
}

void Reset_Handler(void) {
    copy_data_bss();
    SystemClock_Config_72MHz();
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);  /* GPIOA | ADC1 */
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29); /* TIM2 | DAC */
    GPIOA_CRL = 0x00003333UL;                /* PA0..PA3 outputs */
    GPIOA_ODR = (1UL << 0);

    DAC_CR = (1UL << 0) | (1UL << 16);
    DAC_DHR12R1 = 2730U; /* ~2.20 V */
    DAC_DHR12R2 = 1365U; /* ~1.10 V */
    ADC1_CR2 = 1UL;

    TIM2_PSC = 8U;
    TIM2_ARR = 59U;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex100: Full CubeIDE System-on-Board Demo (72MHz TIM2 + 2 DAC + 4 ADC + VDD + VDMOS eFuse)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_alive d_dacok d_shi d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_alive d_dacok d_shi d_flt] [v_alive v_dacok v_shi v_flt] d2a
R0 v_alive 0 100k
R1 v_dacok 0 100k
R2 v_shi   0 100k
R3 v_flt   0 100k

* Real IRFZ44N VDMOS eFuse disconnects 12V load when PA3 (FAULT) asserts
{_VDMOS_IRFZ44N_MODEL}
Vbus v_bus 0 DC 12
B_gdrv v_gdrv 0 V = (V(v_flt) > 1.65 ? 0.0 : 12.0)
Rg v_gdrv v_g 10
Rload v_bus v_ld_ret 20
Mefuse v_ld_ret v_g 0 0 IRFZ44N
B_vload v_load 0 V = V(v_bus) - V(v_ld_ret)

Vref0 v_zero 0 DC 0
Vsens v_sens 0 PWL(0 0.5  250u 0.5  270u 2.6  600u 2.6)
Vflt_in v_fin 0 PWL(0 0.2  380u 0.2  395u 2.8  600u 2.8)
Vvdd v_vdd 0 DC 3.3

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")

a_dac0 [v_zero] v_d0 jit_dac0
a_dac1 [v_zero] v_d1 jit_dac1
a_adc0 [v_d0]    v_m0 jit_adc0
a_adc1 [v_d1]    v_m1 jit_adc1
a_adc2 [v_sens]  v_m2 jit_adc2
a_adc3 [v_fin]   v_m3 jit_adc3
a_vdd  [v_vdd]   v_mv jit_vdd
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg
Rmv v_mv 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d0) v(v_d1) v(v_alive) v(v_dacok) v(v_shi) v(v_flt) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d0, v_d1, v_alive, v_dacok, v_shi, v_flt, v_load = ys
        d0_mid = val_at(t, v_d0, 300e-6)
        d1_mid = val_at(t, v_d1, 300e-6)
        alive = val_at(t, v_alive, 300e-6)
        dacok = val_at(t, v_dacok, 300e-6)
        shi_pre = val_at(t, v_shi, 150e-6)
        shi_hi = val_at(t, v_shi, 340e-6)
        flt_pre = val_at(t, v_flt, 300e-6)
        flt_hi = val_at(t, v_flt, 500e-6)
        ld_pre = val_at(t, v_load, 300e-6)
        ld_hi = val_at(t, v_load, 500e-6)
        ok = (
            (1.9 < d0_mid < 2.5)
            and (0.8 < d1_mid < 1.4)
            and (alive > 3.0)
            and (dacok > 3.0)
            and (shi_pre < 0.2)
            and (shi_hi > 3.0)
            and (flt_pre < 0.2)
            and (flt_hi > 3.0)
            and (ld_pre > 10.0)
            and (ld_hi < 0.5)
        )
        return ok, f"D0={d0_mid:.2f}V, D1={d1_mid:.2f}V, Sens={shi_pre:.1f}->{shi_hi:.1f}V, Flt={flt_pre:.1f}->{flt_hi:.1f}V, Ld={ld_pre:.1f}->{ld_hi:.2f}V"

    return build_and_run(100, SUITE, "full_sys_demo", "Full SoB 72MHz TIM2+VDMOS Demo", c_code, netlist, 7, verify)


RUNNERS = [
    ex085, ex086, ex087, ex088, ex089, ex090, ex091, ex092,
    ex093, ex094, ex095, ex096, ex097, ex098, ex099, ex100,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
