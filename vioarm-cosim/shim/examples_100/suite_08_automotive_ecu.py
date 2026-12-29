#!/usr/bin/env python3
"""Suite 8 (Examples 126-150): Automotive ECU, Powertrain & Body Electronics."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_08_automotive_ecu"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


# Shared bare-metal STM32F103 header for IRQ-driven examples (EXTI0=IRQ6, TIM2=IRQ28, DMA1_CH1).
# Does NOT include stm32f103_common.h so we can provide a full 45-entry vector table.
_MCU_IRQ_HDR = r"""
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* RCC */
#define RCC_AHBENR   REG32(0x40021014UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA (0x40010800) & GPIOB (0x40010C00) */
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
#define ADC1_DR_ADDR 0x4001244CUL
#define ADC1_DR      REG32(ADC1_DR_ADDR)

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

void app_main(void);
void Reset_Handler(void);
void EXTI0_IRQHandler(void);
void TIM2_IRQHandler(void);
static void Default_Handler(void) { for (;;) { __asm__ volatile("wfi"); } }

static inline uint32_t adc1_read_sync(uint32_t ch) {
    ADC1_SQR3 = ch & 0x1FUL;
    ADC1_CR2  = (1UL << 22) | 1UL;
    while ((ADC1_SR & (1UL << 1)) == 0UL) {}
    return ADC1_DR & 0x0FFFUL;
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_pfnVectors[16 + 29] = {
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
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    /* IRQ 6: EXTI0 */
    (uint32_t)EXTI0_IRQHandler,
    /* IRQ 7..27 */
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler, (uint32_t)Default_Handler,
    (uint32_t)Default_Handler,
    /* IRQ 28: TIM2 */
    (uint32_t)TIM2_IRQHandler,
};

void Reset_Handler(void) {
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    for (dst = &_sbss; dst < &_ebss; dst++) { *dst = 0U; }
    app_main();
    for (;;) { __asm__ volatile("wfi"); }
}
"""


# ---------------------------------------------------------------------------
# 126: Crankshaft missing-tooth (CKP) EXTI0 ISR + TIM2 gap sync & RPM-ok
# ---------------------------------------------------------------------------
def ex126() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_teeth = 0U;
static volatile uint32_t g_ticks_since_tooth = 0U;
static volatile uint32_t g_sync_ok = 0U;
static volatile uint32_t g_rpm_ok = 0U;

/* IRQ 6: EXTI0 rising edge on each conditioned CKP tooth */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL; /* W1C */
    uint32_t dt = g_ticks_since_tooth;
    g_ticks_since_tooth = 0U;
    g_teeth++;
    if (g_teeth >= 3U) {
        g_rpm_ok = 1U;
    }
    /* Missing-tooth gap: >= 2x nominal tooth period (10us tick) */
    if (g_teeth >= 5U && dt >= 8U) {
        g_sync_ok = 1U;
    }
    GPIOA_ODR = (g_sync_ok << 2) | (g_rpm_ok << 1);
}

/* IRQ 28: TIM2 10us tick base for inter-tooth period measurement */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    g_ticks_since_tooth++;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA | AFIO */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    /* PA0 = floating input (CKP), PA1 = RPM_OK, PA2 = SYNC_OK */
    GPIOA_CRL = 0x00000334UL;
    GPIOA_ODR = 0U;

    /* EXTI0 rising-edge interrupt on PA0 */
    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;

    /* TIM2 @ 10us tick: 8 MHz / (7+1) = 1 MHz, ARR = 9 -> 10us */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;

    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex126: CKP Missing-Tooth Sync (EXTI0 IRQ6 + TIM2 + BJT Input Conditioning)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model q_in NPN(Is=1e-14 Bf=150 Vaf=80 Rb=50 Cje=8p Cjc=4p)
.model dclp D(Is=1e-9 N=1.1 Rs=1)

* 12V VR/Hall CKP wheel: 4 normal teeth (50us period), missing-tooth gap (110us), 3 more teeth
Vckp v_ckp_raw 0 PWL(
+ 0 0 39u 0 40u 12 60u 12 61u 0
+ 89u 0 90u 12 110u 12 111u 0
+ 139u 0 140u 12 160u 12 161u 0
+ 189u 0 190u 12 210u 12 211u 0
+ 299u 0 300u 12 320u 12 321u 0
+ 349u 0 350u 12 370u 12 371u 0
+ 399u 0 400u 12 420u 12 421u 0 550u 0)

* Automotive NPN BJT inverting/clamping input stage -> 3.3V logic for PA0
V33 v_3v3 0 DC 3.3
Rb v_ckp_raw v_base 10k
Rbe v_base 0 10k
D_neg 0 v_base dclp
Q_ckp v_pa0 v_base 0 q_in
Rpu v_3v3 v_pa0 2.2k

a_in [v_pa0] [d_ckp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ckp] [d_rpm_ok d_sync_ok] null mcu

a_out [d_rpm_ok d_sync_ok] [v_rpm_ok v_sync_ok] d2a
R_pd1 v_rpm_ok 0 100k
R_pd2 v_sync_ok 0 100k

.tran 2u 550u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ckp_raw) v(v_rpm_ok) v(v_sync_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ckp, v_ok, v_sync = ys
        edges = _rising_edges(t, v_ckp, 5.0, 0.0, 500e-6)
        ok_early = val_at(t, v_ok, 50e-6)
        ok_late = val_at(t, v_ok, 450e-6)
        sync_pre = val_at(t, v_sync, 250e-6)
        sync_post = val_at(t, v_sync, 450e-6)
        ok = (edges >= 6) and (ok_early < 0.2) and (ok_late > 3.0) and (sync_pre < 0.2) and (sync_post > 3.0)
        return ok, f"edges={edges}, rpm_ok={ok_early:.1f}->{ok_late:.1f}V, sync={sync_pre:.1f}->{sync_post:.1f}V"

    return build_and_run(126, SUITE, "ckp_rpm_ok", "CKP Missing-Tooth Sync (EXTI0+TIM2)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 127: Camshaft/Crankshaft phase sync detector (EXTI0 IRQ6 + diode clamp)
# ---------------------------------------------------------------------------
def ex127() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
void TIM2_IRQHandler(void) {}
/* IRQ 6: EXTI0 rising edge on PA0 (CMP) latches PA1 (CKP) phase */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    uint32_t ckp = (GPIOA_IDR >> 1) & 1UL;
    GPIOB_BSRR = ckp ? (1UL << 0) : (1UL << 16);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0); /* GPIOA, GPIOB, AFIO */
    GPIOA_CRL = 0x00000044UL; /* PA0=CMP (EXTI0), PA1=CKP inputs */
    GPIOB_CRL = 0x00000003UL; /* PB0=SYNC_OK output */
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
        return f"""* Ex127: Camshaft/Crankshaft Phase Sync (EXTI0 IRQ6 + Diode Input Conditioning)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dclp D(Is=1e-9 N=1.05 Rs=1)

V33 v_3v3 0 DC 3.3
* 12V automotive CMP & CKP signals clamped to 3.3V via series R + Schottky diodes
Vcmp_raw v_cmp_r 0 PWL(0 0 149u 0 150u 12 190u 12 191u 0 319u 0 320u 12 360u 12 361u 0 449u 0 450u 12 490u 12 491u 0 700u 0)
Vckp_raw v_ckp_r 0 PWL(0 0 99u 0 100u 12 250u 12 251u 0 399u 0 400u 12 550u 12 551u 0 700u 0)

Rcmp v_cmp_r v_cmp 4.7k
Dcmp_hi v_cmp v_3v3 dclp
Dcmp_lo 0 v_cmp dclp

Rckp v_ckp_r v_ckp 4.7k
Dckp_hi v_ckp v_3v3 dclp
Dckp_lo 0 v_ckp dclp

a_in [v_cmp v_ckp] [d_cmp d_ckp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_cmp d_ckp] [d_sync] null mcu

a_out [d_sync] [v_sync] d2a
R_pd v_sync 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ckp) v(v_cmp) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_sync = ys
        s_in1 = val_at(t, v_sync, 200e-6)
        s_out = val_at(t, v_sync, 370e-6)
        s_in2 = val_at(t, v_sync, 520e-6)
        ok = (s_in1 > 3.0) and (s_out < 0.2) and (s_in2 > 3.0)
        return ok, f"in1={s_in1:.2f}V, out={s_out:.2f}V, in2={s_in2:.2f}V"

    return build_and_run(127, SUITE, "cam_crank_sync", "Cam/Crank Phase Sync (EXTI0)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 128: Fuel injector peak-and-hold solenoid driver (EXTI0 + TIM2 + VDMOS)
# ---------------------------------------------------------------------------
def ex128() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_active = 0U;
static volatile uint32_t g_phase_ticks = 0U;

/* IRQ 6: EXTI0 on PA0 (INJ_CMD) starts/stops injection event */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    if (GPIOA_IDR & 1UL) {
        g_active = 1U;
        g_phase_ticks = 0U;
        GPIOB_ODR = 0x3U; /* Peak + Hold ON immediately */
    } else {
        g_active = 0U;
        GPIOB_ODR = 0x0U; /* Cut both -> inductive flyback */
    }
}

/* IRQ 28: TIM2 20us PWM frame (UIF + CC1IF @ 50% hold duty) */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (!g_active) {
        GPIOB_ODR = 0x0U;
        return;
    }
    if (sr & 1UL) { /* UIF: start of 20us frame */
        g_phase_ticks++;
        if (g_phase_ticks <= 8U) {
            GPIOB_ODR = 0x3U; /* Peak phase (~160us): both ON */
        } else {
            GPIOB_ODR = 0x2U; /* Hold phase: PB0=0, PB1=1 */
        }
    } else if (sr & 2UL) { /* CC1IF: 50% hold duty off */
        if (g_phase_ticks > 8U) {
            GPIOB_ODR = 0x0U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0 = INJ_CMD */
    GPIOB_CRL = 0x00000033UL; /* PB0 = PEAK, PB1 = HOLD */
    GPIOB_ODR = 0U;

    /* EXTI0 both rising and falling edge on INJ_CMD */
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    EXTI_IMR  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us), CCR1 = 10 (50% hold duty) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 10U;
    TIM2_CCMR1 = 0x00000060UL; /* PWM1 */
    TIM2_CCER  = 0x00000001UL; /* CC1E */
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL; /* UIE | CC1IE */

    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex128: Fuel Injector Peak-and-Hold (EXTI0 + TIM2 PWM + VDMOS + Flyback/Zener)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_auto VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model dz_inj D(Is=1e-9 N=1.1 Rs=0.5 BV=36 IBV=1m)

Vcmd v_cmd 0 PWL(0 0 49u 0 50u 3.3 550u 3.3 551u 0 700u 0)
a_in [v_cmd] [d_cmd] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_cmd] [d_pk d_hd] null mcu

a_out [d_pk d_hd] [v_pk v_hd] d2a
Rpk v_pk 0 100k
Rhd v_hd 0 100k

* Solenoid coil driven from 12V via VDMOS low-side peak/hold stages + Zener clamp
V12 v_bat 0 DC 12
Rinj v_bat v_coil 2.0
Linj v_coil v_sw 0.5m
D_clamp v_sw v_z dfly
Dz_inj 0 v_z dz_inj

M_pk v_sw v_pk v_shunt v_shunt nmos_auto
M_hd v_sw v_hd v_hd_r v_hd_r nmos_auto
R_hd v_hd_r v_shunt 4.0
R_shunt v_shunt 0 0.5

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pk) v(v_hd) v(v_sw) v(v_shunt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pk, v_hd, v_sw, v_shunt = ys
        pk_early = float(np.max(v_pk[(t >= 50e-6) & (t <= 180e-6)]))
        pk_late = avg_in(t, v_pk, 320e-6, 520e-6)
        hd_mid = avg_in(t, v_hd, 260e-6, 520e-6)
        i_peak = float(np.max(v_shunt[(t >= 50e-6) & (t <= 220e-6)])) / 0.5
        i_hold = avg_in(t, v_shunt, 320e-6, 520e-6) / 0.5
        sw_peak = float(np.max(v_sw))
        ok = (
            (pk_early > 3.0)
            and (pk_late < 0.2)
            and (0.8 < hd_mid < 2.6)
            and (i_peak > i_hold * 1.5)
            and (20.0 < sw_peak < 45.0)
        )
        return ok, f"Ipk={i_peak:.2f}A, Ihd={i_hold:.2f}A, sw_pk={sw_peak:.1f}V, hd_avg={hd_mid:.2f}V"

    return build_and_run(128, SUITE, "fuel_injector_pnh", "Fuel Injector Peak-Hold (TIM2+VDMOS)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 129: Ignition coil dwell timer & spark flyback clamp (EXTI0 + TIM2 + VDMOS)
# ---------------------------------------------------------------------------
def ex129() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
/* IRQ 6: EXTI0 rising edge on PA0 (spark trigger) starts TIM2 dwell timer */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    GPIOA_BSRR = (1UL << 1); /* PA1 = 1: start dwell */
    TIM2_CNT = 0U;
    TIM2_SR  = 0UL;
    TIM2_CR1 = 1UL;          /* Start one-shot dwell */
}

/* IRQ 28: TIM2 expires after 120us dwell -> cut current to fire spark */
void TIM2_IRQHandler(void) {
    TIM2_SR  = 0UL;
    TIM2_CR1 = 0UL;
    GPIOA_BSRR = (1UL << 17); /* PA1 = 0: inductive flyback spark */
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000034UL; /* PA0=TRIG in, PA1=DWELL out */
    GPIOA_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 119 -> 120us dwell */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 119U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;

    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex129: Ignition Coil Dwell & Flyback Clamp (EXTI0 + TIM2 + VDMOS + Zener)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_ign VDMOS(Rg=2 Vto=1.5 Rd=0.1 Rs=0.02 Kp=15 Cgdmax=200p Cgs=500p)
.model dz_ign D(Is=1e-9 N=1.1 Rs=0.8 BV=40 IBV=1m)

Vtrig v_trig 0 PULSE(0 3.3 50u 1u 1u 20u 300u)
a_in [v_trig] [d_trig] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_trig] [d_dwell] null mcu

a_out [d_dwell] [v_dwell] d2a
Rdw v_dwell 0 100k

* Primary ignition coil with VDMOS low-side switch + 40V Zener clamp
V12 v_bat 0 DC 12
Rpri v_bat v_c1 1.0
Lpri v_c1 v_spark 2m
M_ign v_spark v_dwell 0 0 nmos_ign
Dz_ign 0 v_spark dz_ign

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_trig) v(v_dwell) v(v_spark)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_dw, v_sp = ys
        edges = _rising_edges(t, v_dw, 1.65, 0.0, 600e-6)
        v_max = float(np.max(v_sp))
        ok = (edges >= 2) and (30.0 < v_max < 48.0)
        return ok, f"dwell_edges={edges}, clamped_spark={v_max:.1f}V"

    return build_and_run(129, SUITE, "ign_coil_dwell", "Ignition Dwell & Clamp (EXTI0+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 130: MAP boost-cut controller (TIM2 + DMA1_CH1 circular ADC + TVS clamp)
# ---------------------------------------------------------------------------
def ex130() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_map_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0 = BOOST_CUT */

    /* Circular DMA1_CH1: ADC1_DR -> g_map_buf[CAP_N] */
    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_map_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 10us sample clock */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    uint32_t cut = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_map_buf[i] & 0x0FFFU);
        }
        uint32_t avg = sum / CAP_N;
        if (avg > 2855U) cut = 1U;       /* >2.3V cut ON */
        else if (avg < 2482U) cut = 0U;  /* <2.0V cut OFF */
        GPIOA_ODR = cut;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex130: MAP Boost-Cut (TIM2 + DMA1_CH1 Circular ADC + TVS Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_cut] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
a_out [d_cut] [v_cut] d2a
Rcut v_cut 0 100k

* Sensor line with load-dump transient spike clamped by TVS + RC anti-alias filter
Vmap v_map_raw 0 PWL(0 0.8 150u 1.8 240u 2.8 300u 5.5 320u 2.8 400u 2.8 450u 2.15 550u 1.6 700u 1.6)
Rprot v_map_raw v_map 220
D_tvs 0 v_map dtvs
Caa v_map 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_map] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_map) v(v_cut)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_map, v_cut = ys
        c_norm = val_at(t, v_cut, 100e-6)
        c_boost = val_at(t, v_cut, 360e-6)
        c_hyst = val_at(t, v_cut, 480e-6)
        c_rec = val_at(t, v_cut, 650e-6)
        tvs_peak = float(np.max(v_map))
        ok = (c_norm < 0.2) and (c_boost > 3.0) and (c_hyst > 3.0) and (c_rec < 0.2) and (tvs_peak < 3.6)
        return ok, f"tvs_pk={tvs_peak:.2f}V, norm={c_norm:.1f}V, boost={c_boost:.1f}V, hyst={c_hyst:.1f}V, rec={c_rec:.1f}V"

    return build_and_run(130, SUITE, "map_boost_cut", "MAP Boost-Cut (TIM2+DMA1+TVS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 131: MAF (Mass Air Flow) hot-wire sensor linearization (TIM2+DMA1+TVS)
# ---------------------------------------------------------------------------
def ex131() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define DAC_CR      REG32(0x40007400UL)
#define DAC_DHR12R1 REG32(0x40007408UL)
#define CAP_N 4U
static volatile uint16_t g_maf_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2, DAC */
    GPIOA_CRL = 0x00000003UL; /* PA0 = HIGH_LOAD */
    DAC_CR = (1UL << 0) | (1UL << 16);

    /* Circular DMA1_CH1: ADC1_DR -> g_maf_buf[CAP_N] */
    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_maf_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 10us sample clock */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    uint32_t last_dac = 0xFFFFFFFFUL;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_maf_buf[i] & 0x0FFFU);
        }
        uint32_t raw = sum / CAP_N;
        /* Approximate King's Law linearization: quadratic boost on low end */
        uint32_t lin = (raw * raw) >> 12;
        if (lin > 4095U) lin = 4095U;
        if (lin != last_dac) {
            DAC_DHR12R1 = lin;
            last_dac = lin;
        }
        GPIOA_ODR = (raw > 2600U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex131: MAF Hot-Wire Linearization (TIM2 + DMA1_CH1 + TVS/RC Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
a_out [d_hi] [v_hi] d2a
Rhi v_hi 0 100k

* MAF sensor with load-dump transient spike clamped by TVS + RC anti-alias filter
Vmaf v_maf_raw 0 PWL(0 0.8 250u 1.65 360u 1.9 370u 5.0 385u 2.0 500u 2.7 700u 2.7)
Rprot v_maf_raw v_maf 220
D_tvs 0 v_maf dtvs
Caa v_maf 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_maf] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_lin jit_dac0
Rlin v_lin 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_maf) v(v_lin) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_maf, v_lin, v_hi = ys
        l_low = val_at(t, v_lin, 100e-6)
        l_mid = val_at(t, v_lin, 280e-6)
        l_high = val_at(t, v_lin, 620e-6)
        hi_low = val_at(t, v_hi, 100e-6)
        hi_high = val_at(t, v_hi, 620e-6)
        tvs_pk = float(np.max(v_maf))
        ok = (l_low < l_mid < l_high) and (hi_low < 0.2) and (hi_high > 3.0) and (tvs_pk < 3.6)
        return ok, f"tvs_pk={tvs_pk:.2f}V, lin={l_low:.2f}->{l_mid:.2f}->{l_high:.2f}V, hi={hi_low:.1f}/{hi_high:.1f}V"

    return build_and_run(131, SUITE, "maf_linearize", "MAF Linearization (TIM2+DMA1+TVS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 132: Narrowband O2 lambda sensor rich/lean closed-loop toggle (TIM2+DMA1+RC)
# ---------------------------------------------------------------------------
def ex132() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_o2_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0 = FUEL_TRIM_ADD */

    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_o2_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_o2_buf[i] & 0x0FFFU);
        }
        uint32_t o2 = sum / CAP_N;
        /* Stoich threshold 0.45V -> 559 counts */
        GPIOA_ODR = (o2 < 559U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex132: Narrowband O2 Lambda Closed-Loop (TIM2 + DMA1_CH1 + TVS/RC)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_trim] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
a_out [d_trim] [v_trim] d2a

* O2 swings lean (0.15V) -> rich (0.85V) -> lean (0.20V) with RC conditioning & TVS clamp
Vo2 v_o2_raw 0 PWL(0 0.15 200u 0.15 210u 0.85 450u 0.85 460u 0.20 700u 0.20)
Rprot v_o2_raw v_o2 1k
D_tvs 0 v_o2 dtvs
Caa v_o2 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_o2] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Rint v_trim v_int 10k
Cint v_int 0 10n

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_o2) v(v_trim) v(v_int)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_trim, v_int = ys
        t_lean1 = val_at(t, v_trim, 120e-6)
        t_rich = val_at(t, v_trim, 350e-6)
        t_lean2 = val_at(t, v_trim, 600e-6)
        i_lean = val_at(t, v_int, 190e-6)
        ok = (t_lean1 > 3.0) and (t_rich < 0.2) and (t_lean2 > 3.0) and (i_lean > 1.5)
        return ok, f"lean1={t_lean1:.2f}V, rich={t_rich:.2f}V, lean2={t_lean2:.2f}V, int={i_lean:.2f}V"

    return build_and_run(132, SUITE, "o2_lambda_toggle", "O2 Lambda (TIM2+DMA1+TVS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 133: Coolant temperature gauge & radiator fan 2-speed controller
# ---------------------------------------------------------------------------
def ex133() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_fan_hi = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 20us hardware PWM drives PA0 (FAN_PWM); PA1 indicates high-speed */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (sr & 1UL) {
        if (TIM2_CCR1 > 0U) {
            GPIOA_ODR = (g_fan_hi << 1) | 1U;
        } else {
            GPIOA_ODR = (g_fan_hi << 1);
        }
    } else if (sr & 2UL) {
        GPIOA_ODR = (g_fan_hi << 1);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL; /* PA0=FAN_PWM, PA1=FAN_HI */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us = 50 kHz PWM) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 0U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL; /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        uint32_t v = adc1_read_sync(0U);
        if (v < 1365U) {        /* <1.1V hot -> 85% duty */
            g_fan_hi = 1U;
            TIM2_CCR1 = 17U;
        } else if (v < 2234U) { /* <1.8V warm -> 45% duty */
            g_fan_hi = 0U;
            TIM2_CCR1 = 9U;
        } else {                /* cold -> 0% off */
            g_fan_hi = 0U;
            TIM2_CCR1 = 0U;
        }
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex133: Coolant Temp & TIM2 PWM Radiator Fan (VDMOS + R-L + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pwm d_hi] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_fan VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
a_out [d_pwm d_hi] [v_pwm v_hi] d2a
Rpwm_pd v_pwm 0 100k
Rhi_pd  v_hi  0 100k

* NTC voltage drops as coolant heats: cold (2.4V) -> warm (1.5V) -> hot (0.8V)
Vntc v_ntc 0 PWL(0 2.4 200u 2.4 220u 1.5 450u 1.5 470u 0.8 700u 0.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ntc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 12V inductive radiator fan motor with freewheeling flyback diode + VDMOS low-side driver
V12 v_bat 0 DC 12
Rfan v_bat v_fan1 4.0
Lfan v_fan1 v_fan_sw 0.5m
Dfly v_fan_sw v_bat dfly
M_fan v_fan_sw v_pwm 0 0 nmos_fan

* Filtered PWM average for verification
Rflt v_pwm v_avg 2k
Cflt v_avg 0 10n

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_avg) v(v_hi) v(v_fan_sw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_avg, v_hi, _ = ys
        c_avg, c_hi = avg_in(t, v_avg, 100e-6, 190e-6), val_at(t, v_hi, 120e-6)
        w_avg, w_hi = avg_in(t, v_avg, 340e-6, 440e-6), val_at(t, v_hi, 350e-6)
        h_avg, h_hi = avg_in(t, v_avg, 580e-6, 680e-6), val_at(t, v_hi, 600e-6)
        ok = (c_avg < 0.2 and c_hi < 0.2) and (0.8 < w_avg < 2.2 and w_hi < 0.2) and (h_avg > 2.3 and h_hi > 3.0)
        return ok, f"cold={c_avg:.2f}V/{c_hi:.1f} warm={w_avg:.2f}V/{w_hi:.1f} hot={h_avg:.2f}V/{h_hi:.1f}"

    return build_and_run(133, SUITE, "coolant_fan_2spd", "Coolant Temp & TIM2 PWM Fan (VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 134: Oil pressure low-warning & engine-protect interlock (TIM2+DMA1+BJT)
# ---------------------------------------------------------------------------
def ex134() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_oil_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL; /* PA0=WARN, PA1=PROTECT_CUT */

    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_oil_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_oil_buf[i] & 0x0FFFU);
        }
        uint32_t v = sum / CAP_N;
        /* <1.0V (1241) low warning; <0.7V (869) protect cut */
        uint32_t out = 0U;
        if (v < 1241U) out |= 1U;
        if (v < 869U) out |= 2U;
        GPIOA_ODR = out;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex134: Oil Pressure Warning & Interlock (TIM2 + DMA1_CH1 + 2N2222 + TVS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_warn d_cut] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model q_2n2222 NPN(Is=1e-14 Bf=150 Vaf=80 Rb=50 Cje=8p Cjc=4p)

a_out [d_warn d_cut] [v_warn v_cut] d2a
Rcut v_cut 0 100k

* 2N2222 low-side driver for 12V dashboard oil-pressure warning lamp
V12 v_bat 0 DC 12
Rlamp v_bat v_lamp 100
Q_warn v_lamp v_bw 0 q_2n2222
Rb_w v_warn v_bw 2.2k

* Oil pressure sensor with RC filter and TVS clamp
Voil v_oil_raw 0 PWL(0 1.8 200u 1.8 210u 0.85 400u 0.85 410u 0.45 650u 0.45)
Rprot v_oil_raw v_oil 220
D_tvs 0 v_oil dtvs
Caa v_oil 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_oil] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_oil) v(v_lamp) v(v_cut)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_lamp, v_c = ys
        ok1 = (val_at(t, v_lamp, 100e-6) > 10.0) and (val_at(t, v_c, 100e-6) < 0.2)
        ok2 = (val_at(t, v_lamp, 320e-6) < 1.0) and (val_at(t, v_c, 320e-6) < 0.2)
        ok3 = (val_at(t, v_lamp, 560e-6) < 1.0) and (val_at(t, v_c, 560e-6) > 3.0)
        ok = ok1 and ok2 and ok3
        return ok, f"ok1={ok1}, ok2={ok2}, ok3={ok3}"

    return build_and_run(134, SUITE, "oil_pressure_interlock", "Oil Pressure (TIM2+DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 135: ABS wheel-speed pulse comparator (front vs rear slip detect)
# ---------------------------------------------------------------------------
def ex135() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_fl_since_rl = 0U;
static volatile uint32_t g_prev_rl = 0U;
static volatile uint32_t g_slip = 0U;

/* IRQ 6: EXTI0 rising edge on PA0 (Front-Left wheel speed tooth) */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    uint32_t rl = (GPIOA_IDR >> 1) & 1UL;
    if (rl && !g_prev_rl) {
        g_fl_since_rl = 0U;
    } else {
        g_fl_since_rl++;
    }
    g_prev_rl = rl;
    g_slip = (g_fl_since_rl >= 3U) ? 1U : 0U;
}

/* IRQ 28: TIM2 modulates ABS hydraulic solenoid on PB0 during wheel slip */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    /* Also catch rear-wheel pulses between front-wheel edges */
    uint32_t rl = (GPIOA_IDR >> 1) & 1UL;
    if (rl && !g_prev_rl) {
        g_fl_since_rl = 0U;
        g_slip = 0U;
    }
    g_prev_rl = rl;

    if (!g_slip) {
        GPIOB_ODR = 0U;
    } else if (sr & 1UL) {
        GPIOB_ODR = 1U; /* Energize ABS release solenoid */
    } else if (sr & 2UL) {
        GPIOB_ODR = 0U; /* Release -> inductive Zener clamp */
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000044UL; /* PA0=FL (EXTI0), PA1=RL */
    GPIOB_CRL = 0x00000003UL; /* PB0=ABS_SOL_PWM */
    GPIOB_ODR = 0U;

    EXTI_RTSR = 1UL;
    EXTI_IMR  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 39 (40us), CCR1 = 20 (50% ABS modulation) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 39U;
    TIM2_CCR1  = 20U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL;

    NVIC_ISER0 = (1UL << 6) | (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex135: ABS Wheel-Speed Slip & Solenoid Modulation (EXTI0 + TIM2 + VDMOS + R-L)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_abs VDMOS(Rg=3 Vto=1.5 Rd=0.1 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model dz_abs D(Is=1e-9 N=1.1 Rs=0.5 BV=30 IBV=1m)

* Front wheel spins continuously (50us period)
Vfl v_fl 0 PULSE(0 3.3 10u 1u 1u 20u 50u)
* Rear wheel matches until 220us then locks up
Vrl_src v_rl_s 0 PULSE(0 3.3 10u 1u 1u 20u 50u)
Brl v_rl 0 V=(time < 220u ? V(v_rl_s) : 0)

a_in [v_fl v_rl] [d_fl d_rl] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0"] delay=1n)
a_mcu [d_fl d_rl] [d_slip] null mcu

a_out [d_slip] [v_sol] d2a
Rsl v_sol 0 100k

* Inductive ABS hydraulic solenoid coil + VDMOS + fast Zener de-energization clamp
V12 v_bat 0 DC 12
R_abs v_bat v_a1 3.0
L_abs v_a1 v_abs_sw 0.5m
D_abs v_abs_sw v_za dfly
Dz_abs 0 v_za dz_abs
M_abs v_abs_sw v_sol 0 0 nmos_abs

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rl) v(v_sol) v(v_abs_sw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_sol, v_sw = ys
        early_edges = _rising_edges(t, v_sol, 1.65, 0.0, 200e-6)
        mod_edges = _rising_edges(t, v_sol, 1.65, 340e-6, 640e-6)
        sw_peak = float(np.max(v_sw[(t >= 340e-6) & (t <= 650e-6)]))
        ok = (early_edges == 0) and (mod_edges >= 4) and (15.0 < sw_peak < 38.0)
        return ok, f"early_edges={early_edges}, mod_edges={mod_edges}, sol_pk={sw_peak:.1f}V"

    return build_and_run(135, SUITE, "abs_slip_detect", "ABS Slip & Solenoid PWM (EXTI0+VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 136: Brake-light switch + pressure plausibility (EXTI0+TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex136() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 2U
static volatile uint16_t g_pres_buf[CAP_N];
static volatile uint32_t g_sw = 0U;

/* IRQ 6: EXTI0 rising+falling edge on PA0 brake pedal switch */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_sw = GPIOA_IDR & 1UL;
}

/* IRQ 28: TIM2 sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);                              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9);    /* GPIOA, GPIOB, ADC1 */
    RCC_APB1ENR |= (1UL << 0);                              /* TIM2 */
    GPIOA_CRL = 0x00000004UL; /* PA0=BRAKE_SW */
    GPIOB_CRL = 0x00000033UL; /* PB0=LAMP, PB1=PLAUS_FAULT */

    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_pres_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* EXTI0 on both rising and falling edges */
    EXTI_IMR  = 1UL;
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    TIM2_CR1  = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
        if (DMA1_ISR & (1UL << 1)) {
            DMA1_IFCR = (1UL << 1);
        }
        uint32_t sw = g_sw;
        uint32_t p = ((uint32_t)(g_pres_buf[0] & 0x0FFFU) + (uint32_t)(g_pres_buf[1] & 0x0FFFU)) >> 1;
        uint32_t p_hi = (p > 1500U) ? 1U : 0U; /* ~1.2V */
        uint32_t fault = (sw != p_hi) ? 1U : 0U;
        uint32_t lamp = (sw | p_hi) ? 1U : 0U;
        GPIOB_ODR = (fault << 1) | lamp;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex136: Brake-Light Switch + Pressure Plausibility (EXTI0 + TIM2 + DMA1 + VDMOS)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model nmos_brk VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)

* 0..200u: off/low; 200..450u: on/high (valid); 450..700u: sw=off, p=high (fault!)
Vsw v_sw_raw 0 PWL(0 0 199u 0 200u 12 450u 12 451u 0 700u 0)
Rsw_in v_sw_raw v_sw 1k
D_sw_tvs 0 v_sw dtvs
Csw v_sw 0 1n
a_in [v_sw] [d_sw] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0;PB1"] delay=1n)
a_mcu [d_sw] [d_lamp d_flt] null mcu

a_out [d_lamp d_flt] [v_lamp_g v_flt] d2a
Rlp_pd v_lamp_g 0 100k
Rfl v_flt 0 100k

* VDMOS low-side brake lamp driver on 12V bus
V12 v_bat 0 DC 12
Rlmp v_bat v_lamp_d 10
M_brk v_lamp_d v_lamp_g 0 0 nmos_brk

Vpres v_pres_raw 0 PWL(0 0.3 199u 0.3 200u 2.2 700u 2.2)
Rprot v_pres_raw v_pres 220
D_p_tvs 0 v_pres dtvs
Caa v_pres 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pres] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sw) v(v_pres) v(v_lamp_d) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_lamp_d, v_flt = ys
        ok1 = val_at(t, v_lamp_d, 100e-6) > 10.0 and val_at(t, v_flt, 100e-6) < 0.2
        ok2 = val_at(t, v_lamp_d, 320e-6) < 1.0 and val_at(t, v_flt, 320e-6) < 0.2
        ok3 = val_at(t, v_lamp_d, 580e-6) < 1.0 and val_at(t, v_flt, 580e-6) > 3.0
        ok = ok1 and ok2 and ok3
        return ok, f"idle={ok1}, valid_brk={ok2}, fault={ok3}"

    return build_and_run(136, SUITE, "brake_plausibility", "Brake Plaus. (EXTI0+DMA1+VDMOS)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 137: Turn-signal flasher with bulb-out hyperflash (TIM2+VDMOS+R-L)
# ---------------------------------------------------------------------------
def ex137() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_cnt = 0U;
static volatile uint32_t g_out = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic flasher tick (10us) samples bulb current sense */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    uint32_t isense = adc1_read_sync(0U);
    uint32_t period = (isense < 745U) ? 2U : 5U; /* bulb-out (<0.6V) => hyperflash */
    g_cnt++;
    if (g_cnt >= period) {
        g_cnt = 0U;
        g_out ^= 1U;
        GPIOA_ODR = g_out;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=FLASH_OUT */
    ADC1_CR2  = 1UL;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex137: Turn-Signal Flasher Hyperflash (TIM2 + VDMOS + Harness R-L + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_fl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_fl VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)

a_out [d_fl] [v_fl] d2a
Rfl_pd v_fl 0 100k

* 12V turn-signal bulb + harness inductance switched by VDMOS low-side driver
V12 v_bat 0 DC 12
Lhar v_bat v_b1 20u
Rbulb v_b1 v_fl_d 12
D_fly v_fl_d v_bat dfly
M_fl v_fl_d v_fl 0 0 nmos_fl

Vis v_is_raw 0 PWL(0 1.6 400u 1.6 410u 0.2 800u 0.2)
Rprot v_is_raw v_is 220
D_tvs 0 v_is dtvs
Caa v_is 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_is] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_is) v(v_fl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fl = ys
        e_norm = _rising_edges(t, v_fl, 1.65, 0.0, 380e-6)
        e_hyp = _rising_edges(t, v_fl, 1.65, 420e-6, 800e-6)
        ok = (e_norm >= 1) and (e_hyp > e_norm * 1.5)
        return ok, f"normal_edges={e_norm}, hyper_edges={e_hyp}"

    return build_and_run(137, SUITE, "turn_hyperflash", "Turn Hyperflash (TIM2+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 138: Automatic headlamp twilight sensor hysteresis (TIM2+DMA1+VDMOS)
# ---------------------------------------------------------------------------
def ex138() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_lux_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=HEADLAMP */

    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_lux_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    uint32_t on = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_lux_buf[i] & 0x0FFFU);
        }
        uint32_t lux = sum / CAP_N;
        if (lux < 1241U) on = 1U;       /* <1.0V dark -> ON */
        else if (lux > 2234U) on = 0U;  /* >1.8V bright -> OFF */
        GPIOA_ODR = on;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex138: Auto Headlamp Twilight Hysteresis (TIM2 + DMA1 + VDMOS Relay Coil)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_hl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_hl VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)

a_out [d_hl] [v_hl] d2a
Rhl_pd v_hl 0 100k

* 12V inductive headlamp relay coil driven by VDMOS low-side + flyback diode
V12 v_bat 0 DC 12
Lcoil v_bat v_c1 100u
Rcoil v_c1 v_hl_d 20
D_fly v_hl_d v_bat dfly
M_hl v_hl_d v_hl 0 0 nmos_hl

Vlux v_lux_raw 0 PWL(0 2.5 150u 2.5 170u 0.7 350u 0.7 370u 1.4 550u 1.4 570u 2.5 700u 2.5)
Rprot v_lux_raw v_lux 220
D_tvs 0 v_lux dtvs
Caa v_lux 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lux] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lux) v(v_hl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_hl = ys
        h_day1 = val_at(t, v_hl, 100e-6)
        h_tun = val_at(t, v_hl, 280e-6)
        h_dusk = val_at(t, v_hl, 480e-6)
        h_day2 = val_at(t, v_hl, 660e-6)
        ok = (h_day1 < 0.2) and (h_tun > 3.0) and (h_dusk > 3.0) and (h_day2 < 0.2)
        return ok, f"day1={h_day1:.1f}V, tun={h_tun:.1f}V, dusk={h_dusk:.1f}V, day2={h_day2:.1f}V"

    return build_and_run(138, SUITE, "auto_headlamp_hyst", "Auto Headlamp (TIM2+DMA1+VDMOS)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 139: Rain-sensor wiper intermittent speed controller (TIM2+VDMOS+R-L)
# ---------------------------------------------------------------------------
def ex139() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_cnt = 0U;
static volatile uint32_t g_out = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic tick (10us) samples rain sensor & drives wiper cadence */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    uint32_t r = adc1_read_sync(0U);
    if (r < 993U) { /* <0.8V dry */
        g_cnt = 0U;
        g_out = 0U;
        GPIOA_ODR = 0U;
    } else {
        uint32_t period = (r < 2482U) ? 5U : 2U; /* light vs heavy rain */
        g_cnt++;
        if (g_cnt >= period) {
            g_cnt = 0U;
            g_out ^= 1U;
            GPIOA_ODR = g_out;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=WIPER_DRV */
    ADC1_CR2  = 1UL;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex139: Rain-Sensor Wiper Controller (TIM2 + VDMOS + Motor R-L + Flyback)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_wp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_wp VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)

a_out [d_wp] [v_wp] d2a
Rwp_pd v_wp 0 100k

* 12V wiper motor inductive load + flyback diode + VDMOS low-side switch
V12 v_bat 0 DC 12
Lwip v_bat v_w1 80u
Rwip v_w1 v_wp_d 10
D_fly v_wp_d v_bat dfly
M_wp v_wp_d v_wp 0 0 nmos_wp

Vrain v_rain_raw 0 PWL(0 0.3 180u 0.3 190u 1.4 550u 1.4 560u 2.6 900u 2.6)
Rprot v_rain_raw v_rain 220
D_tvs 0 v_rain dtvs
Caa v_rain 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rain] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rain) v(v_wp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_wp = ys
        e_dry = _rising_edges(t, v_wp, 1.65, 0.0, 170e-6)
        e_lt = _rising_edges(t, v_wp, 1.65, 200e-6, 540e-6)
        e_hv = _rising_edges(t, v_wp, 1.65, 570e-6, 900e-6)
        ok = (e_dry == 0) and (e_lt >= 1) and (e_hv > e_lt)
        return ok, f"dry={e_dry}, light={e_lt}, heavy={e_hv}"

    return build_and_run(139, SUITE, "rain_wiper_ctrl", "Rain Wiper (TIM2+VDMOS+R-L)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 140: Heated-seat 3-level PWM controller (Low/Med/High)
# ---------------------------------------------------------------------------
def ex140() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 20us hardware PWM on PA0 (SEAT_PWM) */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (sr & 1UL) {
        GPIOA_BSRR = (TIM2_CCR1 > 0U) ? (1UL << 0) : (1UL << 16);
    } else if (sr & 2UL) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000003UL; /* PA0=SEAT_PWM */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us PWM) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 4U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        uint32_t sel = adc1_read_sync(0U);
        TIM2_CCR1 = (sel < 1241U) ? 4U : ((sel < 2482U) ? 10U : 17U); /* 20%/50%/85% */
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex140: Heated-Seat 3-Level TIM2 PWM Controller (VDMOS + 12V Heater)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_ht VDMOS(Rg=3 Vto=1.5 Rd=0.06 Rs=0.02 Kp=15 Cgdmax=200p Cgs=500p)
a_out [d_pwm] [v_pwm] d2a
Rpwm_pd v_pwm 0 100k

Vsel v_sel 0 PWL(0 0.5 300u 0.5 310u 1.65 600u 1.65 610u 2.8 900u 2.8)
.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sel] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 12V resistive seat heater switched by VDMOS low-side driver
V12 v_bat 0 DC 12
Rseat v_bat v_ht 6.0
M_ht v_ht v_pwm 0 0 nmos_ht

Rth v_pwm v_temp 2k
Cth v_temp 0 20n

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sel) v(v_temp) v(v_ht)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_temp, _ = ys
        t_lo = avg_in(t, v_temp, 180e-6, 290e-6)
        t_md = avg_in(t, v_temp, 480e-6, 590e-6)
        t_hi = avg_in(t, v_temp, 780e-6, 890e-6)
        ok = (t_lo < t_md < t_hi) and (t_lo < 1.2) and (t_hi > 2.2)
        return ok, f"low={t_lo:.2f}V, med={t_md:.2f}V, high={t_hi:.2f}V"

    return build_and_run(140, SUITE, "heated_seat_pwm", "Heated-Seat TIM2 PWM (VDMOS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 141: Power-mirror H-bridge controller (EXTI0+TIM2+2N2222+VDMOS)
# ---------------------------------------------------------------------------
def ex141() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_update = 1U;

/* IRQ 6: EXTI0 edge on PA0 (LEFT request) */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_update = 1U;
}

/* IRQ 28: TIM2 periodic poll/watchdog on PA1 (RIGHT request) */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    g_update = 1U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000044UL; /* PA0=LEFT, PA1=RIGHT */
    GPIOB_CRL = 0x00000033UL; /* PB0=FWD, PB1=REV */
    GPIOB_ODR = 0U;

    EXTI_IMR  = 1UL;
    EXTI_RTSR = 1UL;
    EXTI_FTSR = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    TIM2_CR1  = 1UL;

    for (;;) {
        if (g_update) {
            g_update = 0U;
            uint32_t l = GPIOA_IDR & 1U;
            uint32_t r = (GPIOA_IDR >> 1) & 1U;
            /* Mutual exclusion / shoot-through interlock */
            if (l && !r) GPIOB_ODR = 1U;
            else if (r && !l) GPIOB_ODR = 2U;
            else GPIOB_ODR = 0U;
        }
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex141: Power-Mirror H-Bridge (EXTI0 + TIM2 + 2N2222 + VDMOS + R-L Motor)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model q_pre NPN(Is=1e-14 Bf=150 Vaf=80 Rb=50 Cje=8p Cjc=4p)
.model nmos_ls VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)
.model pmos_hs VDMOS(pchan Rg=3 Vto=-2.0 Rd=0.12 Rs=0.02 Kp=10 Cgdmax=200p Cgs=500p)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)

Vleft  v_l_raw 0 PWL(0 3.3 200u 3.3 201u 0 400u 0 401u 3.3 600u 3.3)
Vright v_r_raw 0 PWL(0 0 200u 0 201u 3.3 600u 3.3)
Rl_in v_l_raw v_l 100
Dl_cl 0 v_l dtvs
Cl_in v_l 0 1n
Rr_in v_r_raw v_r 100
Dr_cl 0 v_r dtvs
Cr_in v_r 0 1n
a_in [v_l v_r] [d_l d_r] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_l d_r] [d_fwd d_rev] null mcu

a_out [d_fwd d_rev] [v_fwd v_rev] d2a
Rfwd v_fwd 0 100k
Rrev v_rev 0 100k

* 12V complementary H-bridge: 2N2222 high-side pre-drivers + PMOS/NMOS VDMOS
V12 v_bus 0 DC 12

Rpu_l v_bus v_gl 4.7k
Q_hl v_gl v_bl 0 q_pre
Rbl v_fwd v_bl 2.2k
M_hl v_mp v_gl v_bus v_bus pmos_hs
M_lr v_mn v_fwd 0 0 nmos_ls

Rpu_r v_bus v_gr 4.7k
Q_hr v_gr v_br 0 q_pre
Rbr v_rev v_br 2.2k
M_hr v_mn v_gr v_bus v_bus pmos_hs
M_ll v_mp v_rev 0 0 nmos_ls

Lmot v_mp v_m1 50u
Rmot v_m1 v_mn 20

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mp) v(v_mn) v(v_fwd) v(v_rev)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mp, v_mn, v_fwd, v_rev = ys
        dm_fwd = val_at(t, v_mp, 120e-6) - val_at(t, v_mn, 120e-6)
        dm_rev = val_at(t, v_mp, 320e-6) - val_at(t, v_mn, 320e-6)
        both_off = (val_at(t, v_fwd, 520e-6) < 0.2) and (val_at(t, v_rev, 520e-6) < 0.2)
        ok = (dm_fwd > 8.0) and (dm_rev < -8.0) and both_off
        return ok, f"fwd={dm_fwd:.1f}V, rev={dm_rev:.1f}V, interlock_off={both_off}"

    return build_and_run(141, SUITE, "power_mirror_hbridge", "Power-Mirror H-Bridge (VDMOS+BJT)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 142: Keyless-entry door-lock pulse driver (EXTI0+TIM2+VDMOS+R-L)
# ---------------------------------------------------------------------------
def ex142() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_lk_ticks = 0U;
static volatile uint32_t g_ul_ticks = 0U;
static volatile uint32_t g_pu = 0U;

/* IRQ 6: EXTI0 rising edge triggers door-lock one-shot pulse on PB0 */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_lk_ticks = 6U;
    GPIOB_ODR = 1UL;
}

/* IRQ 28: TIM2 10us tick times lock/unlock pulses & samples PA1 unlock req */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    uint32_t ur = (GPIOA_IDR >> 1) & 1U;
    if (ur && !g_pu) {
        g_ul_ticks = 6U;
        GPIOB_ODR = 2UL;
    }
    g_pu = ur;

    if (g_lk_ticks > 0U) {
        g_lk_ticks--;
        if (g_lk_ticks == 0U && g_ul_ticks == 0U) GPIOB_ODR = 0UL;
    }
    if (g_ul_ticks > 0U) {
        g_ul_ticks--;
        if (g_ul_ticks == 0U && g_lk_ticks == 0U) GPIOB_ODR = 0UL;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA, GPIOB */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000044UL; /* PA0=LOCK_REQ, PA1=UNLOCK_REQ */
    GPIOB_CRL = 0x00000033UL; /* PB0=LOCK_PULSE, PB1=UNLOCK_PULSE */
    GPIOB_ODR = 0U;

    EXTI_IMR  = 1UL;
    EXTI_RTSR = 1UL;
    NVIC_ISER0 = (1UL << 6) | (1UL << 28);

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    TIM2_CR1  = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex142: Keyless Door-Lock Pulse Driver (EXTI0 + TIM2 + VDMOS Solenoids)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_dl VDMOS(Rg=3 Vto=1.5 Rd=0.08 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)

* Debounced RC conditioning on lock/unlock request lines
Vlr v_lr_raw 0 PWL(0 0 50u 0 51u 3.3 250u 3.3 251u 0 600u 0)
Rlr v_lr_raw v_lr 100
Clr v_lr 0 1n
Vur v_ur_raw 0 PWL(0 0 320u 0 321u 3.3 520u 3.3 521u 0 600u 0)
Rur v_ur_raw v_ur 100
Cur v_ur 0 1n
a_in [v_lr v_ur] [d_lr d_ur] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PB0;PB1"] delay=1n)
a_mcu [d_lr d_ur] [d_lk d_ul] null mcu

a_out [d_lk d_ul] [v_lk v_ul] d2a
Rlk v_lk 0 100k
Rul v_ul 0 100k

* Dual 12V lock/unlock actuator solenoid coils + flyback diodes + VDMOS drivers
V12 v_bat 0 DC 12
Llk v_bat v_lk1 60u
Rlk_c v_lk1 v_lk_d 12
D_flk v_lk_d v_bat dfly
M_lk v_lk_d v_lk 0 0 nmos_dl

Lul v_bat v_ul1 60u
Rul_c v_ul1 v_ul_d 12
D_ful v_ul_d v_bat dfly
M_ul v_ul_d v_ul 0 0 nmos_dl

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lr) v(v_ur) v(v_lk) v(v_ul)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_lk, v_ul = ys
        lk_e = _rising_edges(t, v_lk, 1.65, 0.0, 300e-6)
        ul_e = _rising_edges(t, v_ul, 1.65, 300e-6, 600e-6)
        lk_end = val_at(t, v_lk, 280e-6)
        ul_end = val_at(t, v_ul, 580e-6)
        ok = (lk_e == 1) and (ul_e == 1) and (lk_end < 0.2) and (ul_end < 0.2)
        return ok, f"lk_edges={lk_e}/end={lk_end:.1f}V, ul_edges={ul_e}/end={ul_end:.1f}V"

    return build_and_run(142, SUITE, "door_lock_pulse", "Door-Lock Pulse (EXTI0+VDMOS)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 143: Alternator field excitation voltage regulator (14.2V target)
# ---------------------------------------------------------------------------
def ex143() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_bat_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 20us PWM frame triggers ADC1 -> DMA1_CH1 & drives PA0 (FIELD_DRV) */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (sr & 1UL) {
        if (TIM2_CCR1 > 0U) {
            GPIOA_BSRR = (1UL << 0);
        } else {
            GPIOA_BSRR = (1UL << 16);
        }
        ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
    } else if (sr & 2UL) {
        GPIOA_BSRR = (1UL << 16);
    }
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOA_CRL = 0x00000003UL; /* PA0=FIELD_DRV */
    GPIOA_ODR = 0U;

    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_bat_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us PWM) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 18U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_bat_buf[i] & 0x0FFFU);
        }
        uint32_t v = sum / CAP_N;
        /* Divider 1/6: 14.2V -> 2.367V -> 2937 counts */
        if (v < 2750U) {        /* <13.3V -> full excitation (90%) */
            TIM2_CCR1 = 18U;
        } else if (v < 2937U) { /* 13.3..14.2V -> tapered (55%) */
            TIM2_CCR1 = 11U;
        } else {                /* >14.2V -> cut field (0%) */
            TIM2_CCR1 = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex143: Alternator Field Regulator (TIM2 + DMA1 + TVS + Inductive Field Coil)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_fld] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model nmos_fld VDMOS(Rg=3 Vto=1.5 Rd=0.1 Rs=0.02 Kp=12 Cgdmax=200p Cgs=500p)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model dtvs_18 D(Is=1e-9 N=1.1 Rs=0.05 BV=18 IBV=1m)
a_out [d_fld] [v_fld] d2a
Rfld_pd v_fld 0 100k

* Bus ramps 12.6V -> 14.0V -> 15.0V with a 35V load-dump surge clamped by 18V TVS
Vbat v_bat_raw 0 PWL(0 12.6 250u 12.6 270u 14.0 420u 14.0 440u 15.0 520u 35.0 550u 15.0 700u 15.0)
Rld v_bat_raw v_bat 0.5
D_tvs 0 v_bat dtvs_18

R1 v_bat v_div 50k
R2 v_div 0 10k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_div] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* Inductive alternator rotor field coil + freewheeling diode + VDMOS low-side switch
Rfld v_bat v_f1 4.0
Lfld v_f1 v_fsw 2m
Dfly v_fsw v_bat dfly
M_fld v_fsw v_fld 0 0 nmos_fld

Ravg v_fld v_favg 2k
Cavg v_favg 0 10n

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_favg) v(v_fsw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_bat, v_favg, _ = ys
        f_lo = avg_in(t, v_favg, 120e-6, 240e-6)
        f_mid = avg_in(t, v_favg, 330e-6, 410e-6)
        f_hi = avg_in(t, v_favg, 620e-6, 690e-6)
        tvs_pk = float(np.max(v_bat))
        ok = (f_lo > 2.3) and (0.9 < f_mid < 2.5) and (f_hi < 0.2) and (tvs_pk < 21.0)
        return ok, f"tvs_pk={tvs_pk:.1f}V, 12.6V={f_lo:.2f}V, 14.0V={f_mid:.2f}V, 15.0V={f_hi:.2f}V"

    return build_and_run(143, SUITE, "alt_field_reg", "Alternator Reg (TIM2+DMA1+TVS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 144: Glow-plug preheat timed relay (TIM2+VDMOS+R-L+TVS)
# ---------------------------------------------------------------------------
def ex144() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_rem = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 10us tick counts down glow-plug preheat duration */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    if (g_rem > 0U) {
        g_rem--;
        if (g_rem == 0U) {
            GPIOA_ODR = 0U;
            TIM2_CR1  = 0UL;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=GLOW_RLY */
    ADC1_CR2  = 1UL;

    uint32_t temp = adc1_read_sync(0U);
    /* Cold (<1.2V / 1489): 150us preheat (15 ticks); Warm: 50us (5 ticks) */
    g_rem = (temp < 1489U) ? 15U : 5U;
    GPIOA_ODR = 1U;

    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex144: Glow-Plug Preheat Timed Relay (TIM2 + VDMOS + Coil R-L + TVS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_gp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_gp VDMOS(Rg=3 Vto=1.5 Rd=0.06 Rs=0.02 Kp=15 Cgdmax=200p Cgs=500p)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=4.0 Vh=0.5)

a_out [d_gp] [v_gp] d2a
Rgp_pd v_gp 0 100k

* Cold engine coolant sensor (0.6V) with RC filter + TVS clamp
Vtemp v_temp_raw 0 DC 0.6
Rprot v_temp_raw v_temp 220
D_tvs 0 v_temp dtvs
Caa v_temp 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_temp] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 12V inductive relay coil switched by VDMOS + flyback diode drives glow-plug contact
V12 v_bat 0 DC 12
Lcoil v_bat v_c1 80u
Rcoil v_c1 v_coil_d 12
D_fly v_coil_d v_bat dfly
M_gp v_coil_d v_gp 0 0 nmos_gp

* Relay contact energized when coil pulls low (V(v_bat) - V(v_coil_d) > 4V)
S_rly v_bat v_plug v_bat v_coil_d sw1
Rplug v_plug 0 1.2

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_gp) v(v_plug)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_plug = ys
        hi_t = t[v_plug > 8.0]
        on_time = float(hi_t[-1] - hi_t[0]) if len(hi_t) > 1 else 0.0
        v_end = val_at(t, v_plug, 580e-6)
        ok = (on_time > 80e-6) and (v_end < 0.5)
        return ok, f"on_time={on_time*1e6:.0f}us, v_end={v_end:.2f}V"

    return build_and_run(144, SUITE, "glow_plug_relay", "Glow-Plug Relay (TIM2+VDMOS+R-L)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 145: Exhaust EGT high-temp derating controller
# ---------------------------------------------------------------------------
def ex145() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define DAC_CR      REG32(0x40007400UL)
#define DAC_DHR12R1 REG32(0x40007408UL)
#define CAP_N 4U
static volatile uint16_t g_egt_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic 10us sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0) | (1UL << 29);/* TIM2, DAC */
    GPIOA_CRL = 0x00000003UL; /* PA0=DERATE_EN */
    DAC_CR = (1UL << 0) | (1UL << 16);

    /* Circular DMA1_CH1: ADC1_DR -> g_egt_buf[CAP_N] */
    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_egt_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 10us sample clock: 8 MHz / 8 = 1 MHz, ARR = 9 */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    uint32_t derate = 0U;
    uint32_t last_dac = 0xFFFFFFFFUL;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_egt_buf[i] & 0x0FFFU);
        }
        uint32_t egt = sum / CAP_N;
        if (egt > 2482U) derate = 1U;       /* >2.0V derate ON */
        else if (egt < 2110U) derate = 0U;  /* <1.7V derate OFF */
        GPIOA_ODR = derate;
        uint32_t trq = derate ? 1861U : 3723U; /* 1.5V derated vs 3.0V full */
        if (trq != last_dac) {
            DAC_DHR12R1 = trq;
            last_dac = trq;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex145: Exhaust EGT High-Temp Derating (TIM2 + DMA1_CH1 + TVS/RC Clamp)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_der] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
a_out [d_der] [v_der] d2a
Rder v_der 0 100k

* EGT thermocouple amplifier with transient spike clamped by TVS + RC anti-alias filter
Vegt v_egt_raw 0 PWL(0 0.8 250u 0.8 270u 2.5 340u 2.5 350u 5.0 365u 2.5 550u 2.5 570u 1.2 700u 1.2)
Rprot v_egt_raw v_egt 220
D_tvs 0 v_egt dtvs
Caa v_egt 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_egt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_trq jit_dac0
Rtrq v_trq 0 100k

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_egt) v(v_der) v(v_trq)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_egt, v_der, v_trq = ys
        d_norm, t_norm = val_at(t, v_der, 150e-6), val_at(t, v_trq, 150e-6)
        d_hot, t_hot = val_at(t, v_der, 450e-6), val_at(t, v_trq, 450e-6)
        d_rec, t_rec = val_at(t, v_der, 680e-6), val_at(t, v_trq, 680e-6)
        tvs_pk = float(np.max(v_egt))
        ok = (
            (d_norm < 0.2) and (t_norm > 2.7)
            and (d_hot > 3.0) and (1.2 < t_hot < 1.8)
            and (d_rec < 0.2) and (t_rec > 2.7)
            and (tvs_pk < 3.6)
        )
        return ok, f"tvs_pk={tvs_pk:.2f}V, norm={d_norm:.1f}/{t_norm:.2f}V, hot={d_hot:.1f}/{t_hot:.2f}V, rec={d_rec:.1f}/{t_rec:.2f}V"

    return build_and_run(145, SUITE, "egt_derate", "Exhaust EGT Derating (TIM2+DMA1+TVS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 146: Steering-angle dual-sine/cosine sensor monitor (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex146() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_sample_tick = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic 10us sample clock wakes CPU from WFI */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    g_sample_tick = 1U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000033UL; /* PA0=VALID, PA1=QUAD */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2 @ 10us sample clock: 8 MHz / 8 = 1 MHz, ARR = 9 */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    for (;;) {
        while (!g_sample_tick) {
            __asm__ volatile("wfi");
        }
        g_sample_tick = 0U;
        int32_t s = (int32_t)adc1_read_sync(0U) - 2048;
        int32_t c = (int32_t)adc1_read_sync(1U) - 2048;
        int32_t r2 = s * s + c * c;
        /* Nominal amplitude ~1.0V -> 1241 counts -> r2 ~ 1.54e6; accept 0.7e6..2.8e6 */
        uint32_t valid = (r2 > 700000 && r2 < 2800000) ? 1U : 0U;
        uint32_t quad = (s >= 0) ? 1U : 0U;
        GPIOA_ODR = (quad << 1) | valid;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex146: Steering-Angle Dual Sin/Cos Monitor (TIM2 + TVS/RC Clamps)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_val d_quad] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
a_out [d_val d_quad] [v_val v_quad] d2a
Rval v_val 0 100k
Rq v_quad 0 100k

* Valid quadrature for 0..450us, then sin/cos drop to 1.65 (fault); TVS + RC anti-alias clamps
Vsin_s v_sin_s 0 SIN(1.65 1.0 2.5k 0 0 0)
Vcos_s v_cos_s 0 SIN(1.65 1.0 2.5k 0 0 90)
Bsin v_sin_raw 0 V=(time < 450u ? V(v_sin_s) : 1.65)
Bcos v_cos_raw 0 V=(time < 450u ? V(v_cos_s) : 1.65)

Rps v_sin_raw v_sin 220
Dts 0 v_sin dtvs
Cas v_sin 0 1n

Rpc v_cos_raw v_cos 220
Dtc 0 v_cos dtvs
Cac v_cos 0 1n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_sin] v_m0 jit_adc0
a_adc1 [v_cos] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 650u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sin) v(v_cos) v(v_val) v(v_quad)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_sin, v_cos, v_val, v_quad = ys
        ok_run = avg_in(t, v_val, 80e-6, 400e-6)
        ok_flt = val_at(t, v_val, 580e-6)
        q_ptp = ptp_in(t, v_quad, 20e-6, 440e-6)
        tvs_pk = float(max(np.max(v_sin), np.max(v_cos)))
        ok = (ok_run > 2.8) and (ok_flt < 0.2) and (q_ptp > 2.5) and (tvs_pk < 3.6)
        return ok, f"tvs_pk={tvs_pk:.2f}V, val_run={ok_run:.2f}V, val_flt={ok_flt:.2f}V, quad_ptp={q_ptp:.1f}V"

    return build_and_run(146, SUITE, "steering_sin_cos", "Steering-Angle Sin/Cos (TIM2+TVS)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 147: Tire-pressure (TPMS) low-pressure threshold alarm
# ---------------------------------------------------------------------------
def ex147() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
#define CAP_N 4U
static volatile uint16_t g_tpms_buf[CAP_N];

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 periodic 10us sample clock triggers ADC1 -> DMA1_CH1 */
void TIM2_IRQHandler(void) {
    TIM2_SR = 0UL;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}

void app_main(void) {
    RCC_AHBENR  |= (1UL << 0);              /* DMA1 */
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=TPMS_WARN */

    /* Circular DMA1_CH1: ADC1_DR -> g_tpms_buf[CAP_N] */
    DMA1_CCR1   = 0UL;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)&g_tpms_buf[0];
    DMA1_CNDTR1 = CAP_N;
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | 1UL;

    ADC1_SQR3 = 0U;
    ADC1_CR2  = (1UL << 8) | 1UL;

    /* TIM2 @ 10us sample clock: 8 MHz / 8 = 1 MHz, ARR = 9 */
    TIM2_PSC  = 7U;
    TIM2_ARR  = 9U;
    TIM2_EGR  = 1UL;
    TIM2_SR   = 0UL;
    TIM2_DIER = 1UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1  = 1UL;

    uint32_t warn = 0U;
    for (;;) {
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {
            __asm__ volatile("wfi");
        }
        DMA1_IFCR = (1UL << 1);
        uint32_t sum = 0U;
        for (uint32_t i = 0U; i < CAP_N; i++) {
            sum += (g_tpms_buf[i] & 0x0FFFU);
        }
        uint32_t p = sum / CAP_N;
        if (p < 2110U) warn = 1U;       /* <1.7V low */
        else if (p > 2358U) warn = 0U;  /* >1.9V restored */
        GPIOA_ODR = warn;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex147: TPMS Low-Pressure Alarm (TIM2 + DMA1_CH1 + TVS + NPN BJT Lamp Driver)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_warn] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model q_ind NPN(Is=1e-14 Bf=150 Vaf=80 Rb=50 Cje=8p Cjc=4p)
a_out [d_warn] [v_warn] d2a
Rw v_warn 0 100k

* TPMS receiver line with transient spike clamped by TVS + RC anti-alias filter
Vp v_p_raw 0 PWL(0 2.4 55u 2.4 60u 5.0 72u 2.4 180u 2.4 200u 1.3 400u 1.3 420u 1.8 520u 1.8 540u 2.3 700u 2.3)
Rprot v_p_raw v_p 220
D_tvs 0 v_p dtvs
Caa v_p 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_p] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* 12V dashboard warning lamp switched by NPN BJT low-side driver
V12 v_bat 0 DC 12
Rb_ind v_warn v_base 1k
Q_ind v_lamp v_base 0 q_ind
R_lamp v_bat v_lamp 120

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_p) v(v_warn) v(v_lamp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_p, v_w, v_lamp = ys
        w_ok = val_at(t, v_w, 120e-6)
        w_low = val_at(t, v_w, 320e-6)
        w_hyst = val_at(t, v_w, 480e-6)
        w_rest = val_at(t, v_w, 650e-6)
        l_off = val_at(t, v_lamp, 120e-6)
        l_on = val_at(t, v_lamp, 320e-6)
        tvs_pk = float(np.max(v_p))
        ok = (
            (w_ok < 0.2) and (w_low > 3.0) and (w_hyst > 3.0) and (w_rest < 0.2)
            and (l_off > 10.0) and (l_on < 0.5) and (tvs_pk < 3.6)
        )
        return ok, f"tvs_pk={tvs_pk:.2f}V, ok={w_ok:.1f}V, low={w_low:.1f}V, hyst={w_hyst:.1f}V, rest={w_rest:.1f}V, lamp={l_off:.1f}->{l_on:.1f}V"

    return build_and_run(147, SUITE, "tpms_low_alarm", "TPMS Alarm (TIM2+DMA1+TVS+BJT)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 148: Cabin HVAC blend-door potentiometer position servo
# ---------------------------------------------------------------------------
def ex148() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_pid_tick = 0U;
static volatile uint32_t g_dir = 0U; /* 0=off, 1=open (PB0), 2=close (PB1) */

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 20us control & PWM frame */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (sr & 1UL) {
        g_pid_tick = 1U;
        if (TIM2_CCR1 > 0U) {
            GPIOB_ODR = g_dir;
        } else {
            GPIOB_ODR = 0U;
        }
    } else if (sr & 2UL) {
        GPIOB_ODR = 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 9);
    RCC_APB1ENR |= (1UL << 0);
    GPIOB_CRL = 0x00000033UL; /* PB0=OPEN_PWM, PB1=CLOSE_PWM */
    GPIOB_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us control/PWM tick) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 0U;
    TIM2_CCMR1 = 0x00000060UL;
    TIM2_CCER  = 0x00000001UL;
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL;
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    int32_t integ = 0;
    int32_t prev_err = 0;
    for (;;) {
        while (!g_pid_tick) {
            __asm__ volatile("wfi");
        }
        g_pid_tick = 0U;

        int32_t sp = (int32_t)adc1_read_sync(0U);
        int32_t fb = (int32_t)adc1_read_sync(1U);
        int32_t err = sp - fb;
        integ += err;
        if (integ > 4000) integ = 4000;
        if (integ < -4000) integ = -4000;
        int32_t deriv = err - prev_err;
        prev_err = err;

        /* Discrete PID output scaled to 0..20 timer counts */
        int32_t u = (err / 32) + (integ / 512) + (deriv / 16);
        if (err > 40) {
            g_dir = 1U;
            if (u < 6) u = 6;
            if (u > 20) u = 20;
            TIM2_CCR1 = (uint32_t)u;
        } else if (err < -40) {
            g_dir = 2U;
            int32_t um = -u;
            if (um < 6) um = 6;
            if (um > 20) um = 20;
            TIM2_CCR1 = (uint32_t)um;
        } else {
            g_dir = 0U;
            TIM2_CCR1 = 0U;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex148: Electronic Throttle / Blend-Door PID Servo (TIM2 + Discrete PID)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PB0;PB1"] delay=1n)
a_mcu null [d_op d_cl] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_op d_cl] [v_op v_cl] d2a
Rop v_op 0 100k
Rcl v_cl 0 100k

* Setpoint steps 2.4V -> 1.0V
Vsp v_sp 0 PWL(0 2.4 500u 2.4 510u 1.0 950u 1.0)
* Actuator plant integrates PID PWM commands (open raises v_fb, close lowers v_fb)
Cpos v_fb 0 50n IC=0.8
Bdrv v_fb 0 I=(V(v_op) > 1.5 ? -350u : (V(v_cl) > 1.5 ? 350u : 0))

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_sp] v_m0 jit_adc0
a_adc1 [v_fb] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 950u 0 2u UIC
.control
set wr_vecnames
run
wrdata {wave} v(v_sp) v(v_fb) v(v_op) v(v_cl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fb, _, _ = ys
        fb_hi = val_at(t, v_fb, 460e-6)
        fb_lo = val_at(t, v_fb, 920e-6)
        ok = (2.1 < fb_hi < 2.7) and (0.7 < fb_lo < 1.3)
        return ok, f"fb_hi={fb_hi:.2f}V (target 2.4V), fb_lo={fb_lo:.2f}V (target 1.0V)"

    return build_and_run(148, SUITE, "hvac_blend_servo", "Throttle/Blend-Door PID (TIM2)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 149: Trailer brake-controller proportional PWM driver
# ---------------------------------------------------------------------------
def ex149() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_sample_tick = 0U;

void EXTI0_IRQHandler(void) {}
/* IRQ 28: TIM2 20us PWM frame (UIF turns on & requests ADC update, CC1IF turns off) */
void TIM2_IRQHandler(void) {
    uint32_t sr = TIM2_SR;
    TIM2_SR = 0UL;
    if (sr & 1UL) {
        g_sample_tick = 1U;
        if (TIM2_CCR1 > 0U) {
            GPIOA_ODR = 1U;
        } else {
            GPIOA_ODR = 0U;
        }
    } else if (sr & 2UL) {
        if (TIM2_CCR1 < 20U) {
            GPIOA_ODR = 0U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 9); /* GPIOA, ADC1 */
    RCC_APB1ENR |= (1UL << 0);              /* TIM2 */
    GPIOA_CRL = 0x00000003UL; /* PA0=BRK_PWM */
    GPIOA_ODR = 0U;
    ADC1_CR2  = 1UL;

    /* TIM2: 8 MHz / 8 = 1 MHz, ARR = 19 (20us PWM frame) */
    TIM2_PSC   = 7U;
    TIM2_ARR   = 19U;
    TIM2_CCR1  = 0U;
    TIM2_CCMR1 = 0x00000060UL; /* PWM1 */
    TIM2_CCER  = 0x00000001UL; /* CC1E */
    TIM2_EGR   = 1UL;
    TIM2_SR    = 0UL;
    TIM2_DIER  = 3UL; /* UIE | CC1IE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1   = 1UL;

    for (;;) {
        while (!g_sample_tick) {
            __asm__ volatile("wfi");
        }
        g_sample_tick = 0U;
        uint32_t decel = adc1_read_sync(0U);
        uint32_t duty = (decel * 20U) >> 12;
        if (duty > 20U) duty = 20U;
        TIM2_CCR1 = duty;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex149: Trailer Brake Proportional PWM (TIM2 + VDMOS + Flyback + TVS)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model dtvs D(Is=1e-9 N=1.1 Rs=0.3 BV=3.1 IBV=1m)
.model dfly D(Is=1e-9 N=1.1 Rs=0.2)
.model nmos_brk VDMOS(Rg=3 Vto=1.5 Rd=0.06 Rs=0.02 Kp=15 Cgdmax=200p Cgs=500p)
a_out [d_pwm] [v_pwm] d2a
Rpwm_pd v_pwm 0 100k

* Deceleration sensor with transient spike clamped by TVS + RC anti-alias filter
Vdec v_dec_raw 0 PWL(0 0.5 300u 0.5 310u 1.8 400u 1.8 410u 5.0 422u 1.8 600u 1.8 610u 3.0 900u 3.0)
Rprot v_dec_raw v_dec 220
D_tvs 0 v_dec dtvs
Caa v_dec 0 2n

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_dec] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

* Duty-cycle low-pass monitor
Rflt v_pwm v_avg 2k
Cflt v_avg 0 20n

* 12V inductive trailer brake magnet coil driven by VDMOS + flyback diode
V12 v_bat 0 DC 12
Lcoil v_bat v_c1 200u
Rcoil v_c1 v_coil_d 4.0
D_fly v_coil_d v_bat dfly
M_brk v_coil_d v_pwm 0 0 nmos_brk

.tran 2u 900u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dec) v(v_avg) v(v_coil_d)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_dec, v_avg, v_coil_d = ys
        a1 = avg_in(t, v_avg, 180e-6, 290e-6)
        a2 = avg_in(t, v_avg, 480e-6, 590e-6)
        a3 = avg_in(t, v_avg, 780e-6, 890e-6)
        c_win = v_coil_d[(t >= 780e-6) & (t <= 890e-6)]
        c_min = float(np.min(c_win))
        c_max = float(np.max(c_win))
        tvs_pk = float(np.max(v_dec))
        ok = (a1 < a2 < a3) and (a1 < 1.0) and (a3 > 2.2) and (c_min < 0.5) and (11.5 < c_max < 14.0) and (tvs_pk < 3.6)
        return ok, f"tvs_pk={tvs_pk:.2f}V, light={a1:.2f}V, med={a2:.2f}V, hard={a3:.2f}V, coil={c_min:.2f}..{c_max:.1f}V"

    return build_and_run(149, SUITE, "trailer_brake_pwm", "Trailer Brake PWM (TIM2+VDMOS+TVS)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 150: Automotive wake-on-CAN activity rail enabler
# ---------------------------------------------------------------------------
def ex150() -> ExampleResult:
    c_code = _MCU_IRQ_HDR + r"""
static volatile uint32_t g_dom_edges = 0U;

void TIM2_IRQHandler(void) {}
/* IRQ 6: EXTI0 falling edge on PA0 (dominant CAN wake pulse) wakes CPU from WFI */
void EXTI0_IRQHandler(void) {
    EXTI_PR = 1UL;
    g_dom_edges++;
    if (g_dom_edges >= 2U) {
        GPIOB_BSRR = (1UL << 0); /* latch ECU power rail ON */
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3) | (1UL << 0);
    GPIOA_CRL = 0x00000004UL; /* PA0=CAN_RX (EXTI0) */
    GPIOB_CRL = 0x00000003UL; /* PB0=RAIL_EN */
    GPIOB_ODR = 0U;

    EXTI_FTSR = 1UL; /* falling edge (recessive->dominant) */
    EXTI_IMR  = 1UL;
    NVIC_ISER0 = (1UL << 6);

    for (;;) {
        __asm__ volatile("wfi");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex150: Wake-on-CAN Rail Enabler (EXTI0 Wake + BJT Input + TVS)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
.model q_can NPN(Is=1e-14 Bf=150 Vaf=80 Rb=50 Cje=8p Cjc=4p)
.model dtvs_6 D(Is=1e-9 N=1.1 Rs=0.3 BV=5.6 IBV=1m)

* CAN transceiver dominant-high bursts inverted by NPN BJT stage into active-low PA0
Vcan_drv v_can_drv 0 PWL(0 0 200u 0 205u 3.3 225u 3.3 230u 0 260u 0 265u 3.3 285u 3.3 290u 0 600u 0)
V33 v_3v3 0 DC 3.3
Rb_can v_can_drv v_bc 4.7k
Q_can v_can_rx v_bc 0 q_can
Rpu_can v_3v3 v_can_rx 2.2k

a_in [v_can_rx] [d_can] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PB0"] delay=1n)
a_mcu [d_can] [d_en] null mcu

a_out [d_en] [v_en] d2a
Ren v_en 0 100k

* Switched 5V ECU rail with transient surge clamped by 5.6V TVS
V5 v_sup_raw 0 PWL(0 5.0 400u 5.0 420u 12.0 440u 5.0 600u 5.0)
Rsup v_sup_raw v_sup 2.0
D_tvs 0 v_sup dtvs_6
S_rail v_sup v_rail v_en 0 sw1
Rrail v_rail 0 100
Crail v_rail 0 10n

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_can_rx) v(v_en) v(v_rail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_en, v_rail = ys
        r_pre = val_at(t, v_rail, 150e-6)
        e_post = val_at(t, v_en, 500e-6)
        r_post = val_at(t, v_rail, 500e-6)
        r_pk = float(np.max(v_rail))
        ok = (r_pre < 0.2) and (e_post > 3.0) and (4.5 < r_post < 5.5) and (r_pk < 7.0)
        return ok, f"rail_pre={r_pre:.2f}V, en_post={e_post:.2f}V, rail_post={r_post:.2f}V, tvs_pk={r_pk:.2f}V"

    return build_and_run(150, SUITE, "wake_on_can_rail", "Wake-on-CAN (EXTI0+BJT+TVS)", c_code, netlist, 3, verify)


ALL_RUNNERS = [
    ex126, ex127, ex128, ex129, ex130,
    ex131, ex132, ex133, ex134, ex135,
    ex136, ex137, ex138, ex139, ex140,
    ex141, ex142, ex143, ex144, ex145,
    ex146, ex147, ex148, ex149, ex150,
]


if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
