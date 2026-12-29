#!/usr/bin/env python3
"""Suite 11 (Examples 201-225): Audio Electronics, Synthesizers & Analog/Digital DSP.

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

SUITE = "suite_11_audio_synth_dsp"

# 16-point sine LUT centered at 2048 (~0.65V..2.65V on 3.3V ref)
_SINE16_C = """static const uint16_t kSine16[16] = {
    2048, 2522, 2925, 3194, 3289, 3194, 2925, 2522,
    2048, 1574, 1171,  902,  807,  902, 1171, 1574
};"""


# Shared bare-metal STM32F103 preamble with 72 MHz HSE->PLL x9, full NVIC vector
# table including EXTI0 (IRQ 6) and TIM2 (IRQ 28), DMA1_CH1, ADC1, and dual DAC.
def _stm32_preamble(exti0: bool = False, tim2: bool = True) -> str:
    exti_decl = "void EXTI0_IRQHandler(void);\n" if exti0 else ""
    tim2_decl = "void TIM2_IRQHandler(void);\n" if tim2 else ""
    exti_vec = "EXTI0_IRQHandler" if exti0 else "Default_Handler"
    tim2_vec = "TIM2_IRQHandler" if tim2 else "Default_Handler"
    return f"""#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* Flash & RCC */
#define FLASH_ACR    REG32(0x40022000UL)
#define RCC_CR       REG32(0x40021000UL)
#define RCC_CFGR     REG32(0x40021004UL)
#define RCC_AHBENR   REG32(0x40021014UL)
#define RCC_APB2ENR  REG32(0x40021018UL)
#define RCC_APB1ENR  REG32(0x4002101CUL)

/* GPIOA */
#define GPIOA_CRL    REG32(0x40010800UL)
#define GPIOA_IDR    REG32(0x40010808UL)
#define GPIOA_ODR    REG32(0x4001080CUL)
#define GPIOA_BSRR   REG32(0x40010810UL)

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

/* DMA1 Channel 1 (0x40020000) -> ADC1 */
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
{exti_decl}{tim2_decl}
__attribute__((section(".isr_vector"), used))
const uint32_t vector_table[16 + 29] = {{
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
    (uint32_t){exti_vec},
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

void Default_Handler(void) {{
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}

static inline void clock_init_72mhz(void) {{
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {{}}
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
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

static inline void exti0_init_both_edges(void) {{
    EXTI_RTSR |= (1UL << 0);
    EXTI_FTSR |= (1UL << 0);
    EXTI_PR    = (1UL << 0);
    EXTI_IMR  |= (1UL << 0);
    NVIC_ISER0 = (1UL << 6);
}}

static inline void dma1_adc1_init(volatile uint16_t *buf, uint32_t len, uint32_t ch) {{
    RCC_AHBENR  |= (1UL << 0); /* DMA1 */
    RCC_APB2ENR |= (1UL << 9); /* ADC1 */
    DMA1_CCR1   = 0U;
    DMA1_CPAR1  = ADC1_DR_ADDR;
    DMA1_CMAR1  = (uint32_t)buf;
    DMA1_CNDTR1 = len;
    /* MSIZE=16b | PSIZE=16b | MINC | CIRC | EN */
    DMA1_CCR1   = (1UL << 10) | (1UL << 8) | (1UL << 7) | (1UL << 5) | (1UL << 0);
    ADC1_SQR3   = ch & 0x1FU;
    ADC1_CR2    = (1UL << 8) | 1UL; /* DMA | ADON */
}}

static inline void startup_copy_init(void) {{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    for (dst = &_sbss; dst < &_ebss; dst++) *dst = 0U;
}}
"""


_STM32_AUDIO_PREAMBLE = _stm32_preamble(exti0=False, tim2=True)


def _rising_edges(t: np.ndarray, y: np.ndarray, thr: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    m = (t >= t0) & (t <= t1)
    ym = y[m]
    if ym.size < 2:
        return 0
    return int(np.sum((ym[:-1] < thr) & (ym[1:] >= thr)))


def ex201_fuzz_diode_clipper() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static void update_relay(void) {{
    uint32_t bypass = GPIOA_IDR & 1U;
    GPIOA_ODR = bypass ? 0U : (1UL << 1); /* PA1 relay ON when fuzz active */
}}

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    update_relay();
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);
    /* PA0 input (EXTI0 bypass footswitch), PA1 output (VSWITCH bypass relay) */
    GPIOA_CRL = 0x00000034UL;
    update_relay();
    exti0_init_both_edges();
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex201: 72MHz EXTI0/WFI Guitar Fuzz D1N4148 Soft-Clipper + Class-AB Buffer + VSWITCH Bypass
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_mux VSWITCH(Ron=0.5 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)

* Bypass footswitch: LOW (fuzz active) 0..0.5m, HIGH (bypass) 0.5m..1.0m -> EXTI0
Vbyp v_byp 0 PULSE(0 3.3 0.5m 1u 1u 0.5m 2m)
a_in [v_byp] [d_byp] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_byp] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rrly v_rly 0 100k

* Input guitar signal (10kHz, 2.0Vpk) -> antiparallel D1N4148 soft clipper
Vin v_in 0 SIN(0 2.0 10k)
Rser v_in v_fuzz 2.2k
D1 v_fuzz 0 D1N4148
D2 0 v_fuzz D1N4148
Rld v_fuzz 0 100k

* VSWITCH analog mux selects fuzz vs dry bypass
S1 v_fuzz v_mux v_rly 0 sw_mux
B_byp v_byp_inv 0 V=(3.3 - V(v_rly))
S2 v_in v_mux v_byp_inv 0 sw_mux
Rmux v_mux 0 100k

* Diode-biased 2N2222 / 2N3906 Class-AB push-pull line buffer
E_buf v_buf 0 v_mux 0 1.0
Vp v_cc 0 DC 5.0
Vm v_ee 0 DC -5.0
Rbh v_cc v_bh 4.7k
Db1 v_bh v_buf D1N4148
Db2 v_buf v_bl D1N4148
Rbl v_bl v_ee 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp v_ee v_bl v_e2 Q2N3906
Re1 v_e1 v_out 10
Re2 v_out v_e2 10
Rout v_out 0 1k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_fuzz) v(v_out) v(v_rly)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vfuzz, vout, vrly = ys
        p_in = ptp_in(t, vin, 0.15e-3, 0.45e-3)
        p_fuzz = ptp_in(t, vfuzz, 0.15e-3, 0.45e-3)
        p_out_fuzz = ptp_in(t, vout, 0.15e-3, 0.45e-3)
        p_out_byp = ptp_in(t, vout, 0.55e-3, 0.95e-3)
        rly_on = avg_in(t, vrly, 0.15e-3, 0.45e-3)
        rly_off = avg_in(t, vrly, 0.6e-3, 0.9e-3)
        ok = (p_fuzz < 0.6 * p_in) and (p_out_byp > 1.8 * p_out_fuzz) and (rly_on > 3.0) and (rly_off < 0.3)
        return ok, f"in={p_in:.2f}Vpp, fuzz={p_fuzz:.2f}Vpp, out_fuzz={p_out_fuzz:.2f}Vpp, out_byp={p_out_byp:.2f}Vpp"

    return build_and_run(201, SUITE, "fuzz_diode_clipper", "EXTI0 Fuzz D1N4148 + Class-AB + VSWITCH", c_code, netlist, 4, verify)


def ex202_tremolo_lfo_modulator() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}
{_SINE16_C}

static volatile uint32_t g_idx = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t i = (g_idx++) & 15U;
    DAC_DHR12R1 = kSine16[i];
    GPIOA_ODR = (i < 8U) ? 1UL : 0UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 sync / VSWITCH chop gate */
    DAC_CR = (1UL << 0);        /* EN1 */
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) -> 3.125 kHz LFO sine */
    tim2_init_irq(8U, 159U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex202: 72MHz TIM2-ISR Tremolo LFO + Sallen-Key LPF + VSWITCH VCA Gate
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_vca VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
Rs v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

* 2nd-order Sallen-Key Butterworth LPF smooths DAC LFO steps (fc = 11.25 kHz)
R1 v_dac0 v_n1 1k
R2 v_n1   v_n2 1k
C1 v_n1   v_lfo 20n
C2 v_n2   0     10n
E_op v_lfo 0 v_n2 0 1.0
Rlfo v_lfo 0 10k

* Carrier audio (20kHz, 1.0Vpk) -> VCA multiplier + VSWITCH tremolo sync gate
Vaud v_aud 0 SIN(0 1.0 20k)
B_mod v_mod_raw 0 V=(V(v_aud) * (V(v_lfo) / 3.3))
S_chop v_mod_raw v_mod v_sync 0 sw_vca
Rbleed v_mod_raw v_mod 100k
Rmod v_mod 0 100k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lfo) v(v_mod) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlfo, vmod, vsync = ys
        p_lfo = ptp_in(t, vlfo, 100e-6, 1.0e-3)
        p_mod = ptp_in(t, vmod, 100e-6, 1.0e-3)
        p_sync = ptp_in(t, vsync, 50e-6, 1.0e-3)
        ok = (p_lfo > 1.5) and (p_mod > 0.8) and (p_sync > 3.0)
        return ok, f"LFO p2p={p_lfo:.2f}V, Mod p2p={p_mod:.2f}V, Sync p2p={p_sync:.1f}V"

    return build_and_run(202, SUITE, "tremolo_lfo_modulator", "TIM2 Tremolo + Sallen-Key + VSWITCH VCA", c_code, netlist, 3, verify)


def ex203_wah_envelope_follower() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define ENV_BUF_LEN 2U
static volatile uint16_t g_env_buf[ENV_BUF_LEN];
static volatile uint32_t g_last_dac = 0xFFFFU;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    /* Trigger ADC1 CH0 -> DMA1_CH1 circular buffer */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000033UL;   /* PA0=low-band, PA1=high-band wah switch */
    DAC_CR = (1UL << 0);        /* EN1 */
    dma1_adc1_init(g_env_buf, ENV_BUF_LEN, 0U);
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t env = ((uint32_t)g_env_buf[0] + (uint32_t)g_env_buf[1]) >> 1;
        uint32_t dac_val = (env > 3900U) ? 3900U : env;
        if (dac_val != g_last_dac) {{
            DAC_DHR12R1 = dac_val;
            g_last_dac = dac_val;
        }}
        GPIOA_ODR = (env > 1861U) ? (1UL << 1) : (1UL << 0);
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex203: 72MHz TIM2/DMA1 Wah-Wah Sallen-Key Active Filter + VSWITCH Band Select
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_wah VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_lo d_hi] null mcu
a_out [d_lo d_hi] [v_lo v_hi] d2a
Rlo v_lo 0 100k
Rhi v_hi 0 100k

* Envelope input ramps low (0.5V) -> high (2.6V) at 0.4m
Venv v_env 0 PULSE(0.5 2.6 0.4m 20u 20u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_env] v_env_m jit_adc0
Rm0 v_env_m 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_ctrl jit_dac0
Rctrl v_ctrl 0 100k

* Active 2nd-order Sallen-Key wah filter with VSWITCH-switched shunt capacitor C2
Vaud v_aud 0 SIN(0 1.0 15k)
R1 v_aud v_n1 2.2k
R2 v_n1  v_n2 2.2k
C1 v_n1  v_wah 4.7n
C2b v_n2 0 1.5n
S_wah v_n2 v_c2 v_lo 0 sw_wah
C2 v_c2 0 47n
E_op v_wah 0 v_n2 0 1.0
Rld v_wah 0 10k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_env) v(v_ctrl) v(v_hi) v(v_wah)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        venv, vctrl, vhi, vwah = ys
        ctrl_lo = avg_in(t, vctrl, 0.1e-3, 0.35e-3)
        ctrl_hi = avg_in(t, vctrl, 0.55e-3, 0.95e-3)
        hi_lo = avg_in(t, vhi, 0.1e-3, 0.35e-3)
        hi_hi = avg_in(t, vhi, 0.55e-3, 0.95e-3)
        p_lo = ptp_in(t, vwah, 0.1e-3, 0.35e-3)
        p_hi = ptp_in(t, vwah, 0.55e-3, 0.95e-3)
        ok = (ctrl_hi > ctrl_lo + 1.0) and (hi_lo < 0.3) and (hi_hi > 3.0) and (p_hi > p_lo)
        return ok, f"ctrl={ctrl_lo:.2f}->{ctrl_hi:.2f}V, hi_pin={hi_lo:.1f}->{hi_hi:.1f}V, wah_p2p={p_lo:.2f}->{p_hi:.2f}V"

    return build_and_run(203, SUITE, "wah_envelope_follower", "TIM2/DMA1 Wah Sallen-Key + VSWITCH", c_code, netlist, 4, verify)


def ex204_3band_eq_monitor() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define EQ_BUF_LEN 1U
static volatile uint16_t g_eq_buf[EQ_BUF_LEN];
static volatile uint32_t g_ch = 0U;
static volatile uint32_t g_bands[3] = {{ 0U, 0U, 0U }};

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    /* Trigger ADC1 conversion for current band -> DMA1_CH1 */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000333UL;   /* PA0=Low, PA1=Mid, PA2=High alert */
    dma1_adc1_init(g_eq_buf, EQ_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) -> full 3-band scan every 30 us */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        g_bands[g_ch] = (uint32_t)g_eq_buf[0] & 0x0FFFU;
        g_ch++;
        if (g_ch >= 3U) g_ch = 0U;
        ADC1_SQR3 = g_ch;
        uint32_t out = 0U;
        if (g_bands[0] > 1861U) out |= (1UL << 0); /* > 1.5V */
        if (g_bands[1] > 1861U) out |= (1UL << 1);
        if (g_bands[2] > 1861U) out |= (1UL << 2);
        GPIOA_ODR = out;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex204: 72MHz TIM2/DMA1 3-band graphic EQ monitor + D1N4148 rail clamps
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_lo d_mid d_hi] null mcu
a_out [d_lo d_mid d_hi] [v_lo v_mid v_hi] d2a
R0 v_lo 0 100k
R1 v_mid 0 100k
R2 v_hi 0 100k

Vdd v_dd 0 DC 3.3
* Band levels: Low=2.5V, Mid=0.8V, High=2.2V with RC filter + D1N4148 ESD clamps
Vlo v_s0 0 DC 2.5
Vmid v_s1 0 DC 0.8
Vhi v_s2 0 DC 2.2
Rs0 v_s0 v_in0 100
Rs1 v_s1 v_in1 100
Rs2 v_s2 v_in2 100
C0 v_in0 0 1n
C1 v_in1 0 1n
C2 v_in2 0 1n
D0p v_in0 v_dd D1N4148
D0n 0 v_in0 D1N4148
D1p v_in1 v_dd D1N4148
D1n 0 v_in1 D1N4148
D2p v_in2 v_dd D1N4148
D2n 0 v_in2 D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_in0] v_m0 jit_adc0
a_adc1 [v_in1] v_m1 jit_adc1
a_adc2 [v_in2] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 0.5m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lo) v(v_mid) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlo, vmid, vhi = ys
        a0 = avg_in(t, vlo, 0.25e-3, 0.48e-3)
        a1 = avg_in(t, vmid, 0.25e-3, 0.48e-3)
        a2 = avg_in(t, vhi, 0.25e-3, 0.48e-3)
        ok = (a0 > 3.0) and (a1 < 0.3) and (a2 > 3.0)
        return ok, f"Low={a0:.1f}V, Mid={a1:.1f}V, High={a2:.1f}V"

    return build_and_run(204, SUITE, "3band_eq_monitor", "TIM2/DMA1 3-band EQ + D1N4148 clamps", c_code, netlist, 3, verify)


def ex205_class_d_pwm_lc() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_duty  = 2U;
static volatile uint32_t g_cnt   = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    GPIOA_ODR = (g_phase < g_duty) ? 1UL : 0UL;
    g_phase = (g_phase + 1U) & 7U;
    if (g_phase == 0U) {{
        g_cnt++;
        if ((g_cnt & 3U) == 0U) {{
            g_duty = (g_duty == 2U) ? 6U : 2U; /* step audio modulation */
        }}
    }}
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz push-pull PWM output */
    /* TIM2 @ 100 kHz slot rate (72 MHz / 9 / 80) -> 12.5 kHz PWM carrier */
    tim2_init_irq(8U, 79U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex205: 72MHz TIM2-ISR Class-D Audio PWM Modulator & Damped LC Demodulator
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pwm] null mcu
a_out [d_pwm] [v_pwm] d2a

* 2nd-order damped LC demodulator driving speaker load equivalent (Q ~ 1.0)
L1 v_pwm v_l 100u
Rser v_l v_spk 10
C1 v_spk 0 0.47u
Rspk v_spk 0 100

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pwm) v(v_spk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vpwm, vspk = ys
        p_pwm = ptp_in(t, vpwm, 50e-6, 1.0e-3)
        p_spk = ptp_in(t, vspk, 100e-6, 1.0e-3)
        a_spk = avg_in(t, vspk, 100e-6, 1.0e-3)
        ok = (p_pwm > 3.0) and (p_spk > 0.2) and (0.4 < a_spk < 2.9)
        return ok, f"PWM p2p={p_pwm:.2f}V, LC out p2p={p_spk:.2f}V, avg={a_spk:.2f}V"

    return build_and_run(205, SUITE, "class_d_pwm_lc", "TIM2 Class-D PWM + damped LC filter", c_code, netlist, 2, verify)


def ex206_phantom_power_protect() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define PH_BUF_LEN 1U
static volatile uint16_t g_ph_buf[PH_BUF_LEN];
static volatile uint32_t g_ch = 0U;
static volatile uint32_t g_vmon = 0U;
static volatile uint32_t g_imon = 0U;
static volatile uint32_t g_fault = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000033UL;   /* PA0=enable, PA1=fault */
    GPIOA_ODR = (1UL << 0);     /* enable 48V ramp at startup */
    dma1_adc1_init(g_ph_buf, PH_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) alternating CH0 (48V) & CH1 (Isense) */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t sample = (uint32_t)g_ph_buf[0] & 0x0FFFU;
        if (g_ch == 0U) {{
            g_vmon = sample;
            g_ch = 1U;
        }} else {{
            g_imon = sample;
            g_ch = 0U;
        }}
        ADC1_SQR3 = g_ch;
        if (g_imon > 2482U) {{ /* > 2.0V -> XLR short circuit! */
            g_fault = 1U;
        }}
        if (g_fault) {{
            GPIOA_ODR = (1UL << 1); /* disable PA0, latch PA1 fault */
        }} else {{
            GPIOA_ODR = (g_vmon > 300U) ? (1UL << 0) : (1UL << 0);
        }}
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex206: 72MHz TIM2/DMA1 48V Phantom-Power Ramp + VSWITCH + D1N4148 Clamps
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_ph VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_en d_flt] null mcu
a_out [d_en d_flt] [v_en v_flt] d2a
Ren v_en 0 100k
Rflt v_flt 0 100k

Vdd v_dd 0 DC 3.3
* 48V phantom source switched via VSWITCH through ramp RC filter
V48 v_src 0 DC 48
S1 v_src v_sw v_en 0 sw_ph
Rramp v_sw v_ph 1k
Cramp v_ph 0 47n
Rdiv1 v_ph v_mon 140k
Rdiv2 v_mon 0 10k
Dm_p v_mon v_dd D1N4148
Dm_n 0 v_mon D1N4148

* Current sense spikes high at 0.5m simulating XLR short
Vcs v_cs 0 PULSE(0.2 2.8 0.5m 2u 2u 0.5m 2m)
Dc_p v_cs v_dd D1N4148
Dc_n 0 v_cs D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_mon] v_m0 jit_adc0
a_adc1 [v_cs] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ph) v(v_en) v(v_flt) v(v_cs)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vph, ven, vflt, vcs = ys
        en_pre = avg_in(t, ven, 0.1e-3, 0.4e-3)
        en_post = avg_in(t, ven, 0.65e-3, 0.95e-3)
        flt_pre = avg_in(t, vflt, 0.1e-3, 0.4e-3)
        flt_post = avg_in(t, vflt, 0.65e-3, 0.95e-3)
        ph_peak = float(np.max(vph[t <= 0.45e-3]))
        ok = (en_pre > 3.0) and (en_post < 0.3) and (flt_pre < 0.3) and (flt_post > 3.0) and (ph_peak > 40.0)
        return ok, f"48V_peak={ph_peak:.1f}V, EN={en_pre:.1f}->{en_post:.1f}V, FLT={flt_pre:.1f}->{flt_post:.1f}V"

    return build_and_run(206, SUITE, "phantom_power_protect", "TIM2/DMA1 48V phantom + VSWITCH + clamps", c_code, netlist, 4, verify)


def ex207_stereo_balance_panner() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define PAN_BUF_LEN 2U
static volatile uint16_t g_pan_buf[PAN_BUF_LEN];
static volatile uint32_t g_last_pan = 0xFFFFU;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 side indicator */
    DAC_CR = (1UL << 0) | (1UL << 16); /* EN1 | EN2 */
    dma1_adc1_init(g_pan_buf, PAN_BUF_LEN, 0U);
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t pan = ((uint32_t)g_pan_buf[0] + (uint32_t)g_pan_buf[1]) >> 1;
        if (pan > 4000U) pan = 4000U;
        if (pan != g_last_pan) {{
            DAC_DHR12R1 = 4000U - pan; /* Left channel */
            DAC_DHR12R2 = pan;         /* Right channel */
            g_last_pan = pan;
        }}
        GPIOA_ODR = (pan > 2000U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex207: 72MHz TIM2/DMA1 Stereo Balance Panner + Matched Sallen-Key LPFs + Class-AB Buffer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_side] null mcu
a_out [d_side] [v_side] d2a
Rs v_side 0 100k

* Pan control sweeps from hard-left (0.3V) to hard-right (2.9V)
Vpan v_pan 0 PULSE(0.3 2.9 0.4m 10u 10u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_pan] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_dl jit_dac0
a_dac1 [v_zero] v_dr jit_dac1

* Matched 2nd-order Sallen-Key Butterworth LPFs (L & R channels)
RL1 v_dl v_ln1 1k
RL2 v_ln1 v_ln2 1k
CL1 v_ln1 v_lbuf 20n
CL2 v_ln2 0 10n
E_L v_lbuf 0 v_ln2 0 1.0

RR1 v_dr v_rn1 1k
RR2 v_rn1 v_rn2 1k
CR1 v_rn1 v_right 20n
CR2 v_rn2 0 10n
E_R v_right 0 v_rn2 0 1.0
Rr v_right 0 10k

* Diode-biased 2N2222 / 2N3906 Class-AB push-pull buffer on Left output
Vcc v_cc 0 DC 5.0
Rbh v_cc v_bh 4.7k
Db1 v_bh v_lbuf D1N4148
Db2 v_lbuf v_bl D1N4148
Rbl v_bl 0 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp 0    v_bl v_e2 Q2N3906
Re1 v_e1 v_left 10
Re2 v_left v_e2 10
Rl v_left 0 1k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pan) v(v_left) v(v_right) v(v_side)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vpan, vl, vr, vside = ys
        l_pre = avg_in(t, vl, 0.1e-3, 0.35e-3)
        r_pre = avg_in(t, vr, 0.1e-3, 0.35e-3)
        l_post = avg_in(t, vl, 0.55e-3, 0.85e-3)
        r_post = avg_in(t, vr, 0.55e-3, 0.85e-3)
        ok = (l_pre > r_pre + 1.5) and (r_post > l_post + 1.5)
        return ok, f"Pre L/R={l_pre:.2f}/{r_pre:.2f}V, Post L/R={l_post:.2f}/{r_post:.2f}V"

    return build_and_run(207, SUITE, "stereo_balance_panner", "TIM2/DMA1 Panner + Sallen-Key + Class-AB", c_code, netlist, 4, verify)


def ex208_audio_crossfader_ab() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define XF_BUF_LEN 2U
static volatile uint16_t g_xf_buf[XF_BUF_LEN];
static volatile uint32_t g_last_f = 0xFFFFU;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 A/B select */
    DAC_CR = (1UL << 0) | (1UL << 16); /* EN1 | EN2 */
    dma1_adc1_init(g_xf_buf, XF_BUF_LEN, 0U);
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) */
    tim2_init_irq(8U, 159U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t f = ((uint32_t)g_xf_buf[0] + (uint32_t)g_xf_buf[1]) >> 1;
        if (f > 4000U) f = 4000U;
        if (f != g_last_f) {{
            DAC_DHR12R1 = 4000U - f; /* Gain A */
            DAC_DHR12R2 = f;         /* Gain B */
            g_last_f = f;
        }}
        GPIOA_ODR = (f >= 2000U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex208: 72MHz TIM2/DMA1 Audio Crossfader A/B + Sallen-Key CV Filters
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_ab VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ab] null mcu
a_out [d_ab] [v_ab] d2a
Rab v_ab 0 100k

Vfad v_fad 0 PULSE(0.2 3.0 0.4m 10u 10u 0.6m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fad] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_ga_raw jit_dac0
a_dac1 [v_zero] v_gb_raw jit_dac1

* Sallen-Key smoothing LPFs on dual-DAC gain CVs (fc = 11.25 kHz)
RA1 v_ga_raw v_an1 1k
RA2 v_an1 v_an2 1k
CA1 v_an1 v_ga 20n
CA2 v_an2 0 10n
E_A v_ga 0 v_an2 0 1.0

RB1 v_gb_raw v_bn1 1k
RB2 v_bn1 v_bn2 1k
CB1 v_bn1 v_gb 20n
CB2 v_bn2 0 10n
E_B v_gb 0 v_bn2 0 1.0

* Track A = 1.0V DC+AC, Track B = 2.0V DC+AC -> analog crossfader + VSWITCH boost
Va v_a 0 SIN(1.0 0.5 10k)
Vb v_b 0 SIN(2.0 0.5 25k)
B_mix v_mix 0 V=((V(v_a)*V(v_ga) + V(v_b)*V(v_gb)) / 3.3)
Rmix v_mix 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ga) v(v_gb) v(v_mix) v(v_ab)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vga, vgb, vmix, vab = ys
        m_pre = avg_in(t, vmix, 0.1e-3, 0.35e-3)
        m_post = avg_in(t, vmix, 0.55e-3, 0.85e-3)
        ab_pre = avg_in(t, vab, 0.1e-3, 0.35e-3)
        ab_post = avg_in(t, vab, 0.55e-3, 0.85e-3)
        ok = (m_post > m_pre + 0.4) and (ab_pre < 0.3) and (ab_post > 3.0)
        return ok, f"mix avg={m_pre:.2f}->{m_post:.2f}V, AB={ab_pre:.1f}->{ab_post:.1f}V"

    return build_and_run(208, SUITE, "audio_crossfader_ab", "TIM2/DMA1 Crossfader + Sallen-Key CVs", c_code, netlist, 4, verify)


def ex209_sub_octave_divider() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static volatile uint32_t g_cnt = 0U;

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    g_cnt++;
    uint32_t out = 0U;
    if (g_cnt & 1U) out |= (1UL << 1);
    if (g_cnt & 2U) out |= (1UL << 2);
    GPIOA_ODR = out;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0 input (EXTI0), PA1=f/2 output, PA2=f/4 output */
    GPIOA_CRL = 0x00000334UL;
    /* Rising-edge trigger on EXTI0 (IRQ 6) */
    EXTI_RTSR |= (1UL << 0);
    EXTI_PR    = (1UL << 0);
    EXTI_IMR  |= (1UL << 0);
    NVIC_ISER0 = (1UL << 6);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex209: 72MHz EXTI0/WFI Sub-octave frequency divider + D1N4148 input clamp
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
* 20 kHz square wave input (period 50us -> 16 cycles in 800us) with D1N4148 ESD clamps
Vin v_src 0 PULSE(0 3.3 0 1u 1u 24u 50u)
Rser v_src v_in 100
Dp v_in v_dd D1N4148
Dn 0 v_in D1N4148
a_in [v_in] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_in] [d_f2 d_f4] null mcu
a_out [d_f2 d_f4] [v_f2 v_f4] d2a
R1 v_f2 0 100k
R2 v_f4 0 100k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_f2) v(v_f4)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vf2, vf4 = ys
        e_in = _rising_edges(t, vin, 1.65, 0.0, 0.8e-3)
        e_f2 = _rising_edges(t, vf2, 1.65, 0.0, 0.8e-3)
        e_f4 = _rising_edges(t, vf4, 1.65, 0.0, 0.8e-3)
        ok = (e_in >= 14) and (abs(e_f2 * 2 - e_in) <= 2) and (abs(e_f4 * 4 - e_in) <= 3)
        return ok, f"edges in={e_in}, f/2={e_f2}, f/4={e_f4}"

    return build_and_run(209, SUITE, "sub_octave_divider", "EXTI0 sub-octave divider + D1N4148 clamp", c_code, netlist, 3, verify)


def ex210_ring_modulator_monitor() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define RM_BUF_LEN 1U
static volatile uint16_t g_rm_buf[RM_BUF_LEN];

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000033UL;   /* PA0=active, PA1=peak */
    dma1_adc1_init(g_rm_buf, RM_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)g_rm_buf[0] & 0x0FFFU;
        uint32_t out = 0U;
        if (v > 1241U) out |= (1UL << 0); /* > 1.0V */
        if (v > 2482U) out |= (1UL << 1); /* > 2.0V */
        GPIOA_ODR = out;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex210: 72MHz TIM2/DMA1 Ring-modulator multiplier monitor + D1N4148 clamp + Sallen-Key LPF
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_act d_pk] null mcu
a_out [d_act d_pk] [v_act v_pk] d2a
R0 v_act 0 100k
R1 v_pk 0 100k

Vdd v_dd 0 DC 3.3
Vcar v_car 0 SIN(0 1.0 25k)
Vsig v_sig 0 SIN(0 1.0 5k)
B_rm v_rm_raw 0 V=(1.65 + 1.4 * V(v_car) * V(v_sig))

* 2nd-order Sallen-Key anti-alias LPF (fc ~ 100 kHz) + D1N4148 rail clamp
R1f v_rm_raw v_n1 560
R2f v_n1 v_n2 560
C1f v_n1 v_rm 3.9n
C2f v_n2 0 2.0n
E_op v_rm 0 v_n2 0 1.0
Dp v_rm v_dd D1N4148
Dn 0 v_rm D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_rm] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_rm) v(v_act) v(v_pk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vrm, vact, vpk = ys
        p_rm = ptp_in(t, vrm, 0.0, 0.8e-3)
        act_hi = float(np.max(vact[t >= 50e-6]))
        pk_hi = float(np.max(vpk[t >= 50e-6]))
        pk_lo = float(np.min(vpk[t >= 50e-6]))
        ok = (p_rm > 2.2) and (act_hi > 3.0) and (pk_hi > 3.0) and (pk_lo < 0.3)
        return ok, f"RM p2p={p_rm:.2f}V, act_max={act_hi:.1f}V, pk={pk_lo:.1f}/{pk_hi:.1f}V"

    return build_and_run(210, SUITE, "ring_modulator_monitor", "TIM2/DMA1 Ring-mod + Sallen-Key + clamps", c_code, netlist, 3, verify)


def ex211_white_noise_lfsr_dac() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

static volatile uint32_t g_lfsr = 0xACE1U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t l = g_lfsr;
    uint32_t bit = ((l >> 0) ^ (l >> 2) ^ (l >> 3) ^ (l >> 5)) & 1U;
    l = (l >> 1) | (bit << 15);
    g_lfsr = l;
    DAC_DHR12R1 = (l & 0x0FFFU);
    GPIOA_ODR = l & 1U;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 LSB sync */
    DAC_CR = (1UL << 0);        /* EN1 */
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) Galois LFSR white noise */
    tim2_init_irq(8U, 79U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex211: 72MHz TIM2-ISR LFSR White-Noise DAC + Sallen-Key LPF + Class-AB Buffer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lsb] null mcu
a_out [d_lsb] [v_lsb] d2a
R0 v_lsb 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_raw jit_dac0

* 2nd-order Sallen-Key Butterworth anti-alias LPF (fc ~ 40 kHz)
R1 v_raw v_n1 560
R2 v_n1  v_n2 560
C1 v_n1  v_buf 10n
C2 v_n2  0     5n
E_op v_buf 0 v_n2 0 1.0

* Diode-biased 2N2222 / 2N3906 Class-AB push-pull line driver
Vcc v_cc 0 DC 5.0
Rbh v_cc v_bh 4.7k
Db1 v_bh v_buf D1N4148
Db2 v_buf v_bl D1N4148
Rbl v_bl 0 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp 0    v_bl v_e2 Q2N3906
Re1 v_e1 v_noise 10
Re2 v_noise v_e2 10
Rn v_noise 0 1k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_noise) v(v_lsb)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vn, vlsb = ys
        p_n = ptp_in(t, vn, 50e-6, 0.8e-3)
        std_n = float(np.std(vn[t >= 50e-6]))
        p_lsb = ptp_in(t, vlsb, 50e-6, 0.8e-3)
        ok = (p_n > 2.0) and (std_n > 0.45) and (p_lsb > 3.0)
        return ok, f"Noise p2p={p_n:.2f}V, std={std_n:.2f}V, LSB p2p={p_lsb:.1f}V"

    return build_and_run(211, SUITE, "white_noise_lfsr_dac", "TIM2 LFSR + Sallen-Key + Class-AB", c_code, netlist, 2, verify)


def ex212_chord_arpeggiator() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

/* 4-note chord period ticks @ 50 kHz TIM2 tick rate */
static const uint32_t kDiv[4] = {{ 2U, 2U, 1U, 1U }};
static volatile uint32_t g_note   = 0U;
static volatile uint32_t g_cycles = 0U;
static volatile uint32_t g_div    = 0U;
static volatile uint32_t g_tog    = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    g_div++;
    if (g_div >= kDiv[g_note]) {{
        g_div = 0U;
        g_tog ^= 1U;
        GPIOA_ODR = g_tog | (g_note << 1);
        DAC_DHR12R1 = 800U + g_note * 900U;
        g_cycles++;
        if (g_cycles >= 8U) {{
            g_cycles = 0U;
            g_note = (g_note + 1U) & 3U;
        }}
    }}
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000333UL;   /* PA0=audio out, PA1..PA2=note idx */
    DAC_CR = (1UL << 0);        /* EN1 */
    /* TIM2 @ 50 kHz (72 MHz / 9 / 160) arpeggiator clock */
    tim2_init_irq(8U, 159U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex212: 72MHz TIM2-ISR Chord Arpeggiator + Sallen-Key Pitch CV + Class-AB Buffer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_aud d_n0 d_n1] null mcu
a_out [d_aud d_n0 d_n1] [v_aud v_n0 v_n1] d2a
R0 v_aud 0 100k
R1 v_n0 0 100k
R2 v_n1 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_raw jit_dac0

* 2nd-order Sallen-Key Butterworth LPF on pitch CV (fc = 11.25 kHz)
R1f v_raw v_n1f 1k
R2f v_n1f v_n2f 1k
C1f v_n1f v_buf 20n
C2f v_n2f 0 10n
E_op v_buf 0 v_n2f 0 1.0

* Class-AB 2N2222/2N3906 push-pull CV buffer
Vcc v_cc 0 DC 5.0
Rbh v_cc v_bh 4.7k
Db1 v_bh v_buf D1N4148
Db2 v_buf v_bl D1N4148
Rbl v_bl 0 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp 0    v_bl v_e2 Q2N3906
Re1 v_e1 v_cv 10
Re2 v_cv v_e2 10
Rcv v_cv 0 1k

.tran 2u 1.0m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_aud) v(v_cv) v(v_n0) v(v_n1)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vaud, vcv, vn0, vn1 = ys
        e_aud = _rising_edges(t, vaud, 1.65, 0.0, 1.0e-3)
        p_cv = ptp_in(t, vcv, 0.0, 1.0e-3)
        p_n0 = ptp_in(t, vn0, 0.0, 1.0e-3)
        ok = (e_aud >= 4) and (p_cv > 1.5) and (p_n0 > 3.0)
        return ok, f"edges={e_aud}, pitchCV p2p={p_cv:.2f}V, note0 p2p={p_n0:.1f}V"

    return build_and_run(212, SUITE, "chord_arpeggiator", "TIM2 Arpeggiator + Sallen-Key + Class-AB", c_code, netlist, 4, verify)


def ex213_metronome_accent_beat() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

static volatile uint32_t g_beat = 0U;
static volatile uint32_t g_sub  = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    if (g_sub == 0U) {{
        uint32_t is_accent = (g_beat == 0U) ? 1U : 0U;
        GPIOA_ODR = (1UL << 0) | (is_accent << 1);
        DAC_DHR12R1 = is_accent ? 3800U : 1900U;
    }} else if (g_sub == 1U) {{
        GPIOA_ODR = 0U;
        DAC_DHR12R1 = 0U;
    }}
    g_sub++;
    if (g_sub >= 3U) {{
        g_sub = 0U;
        g_beat = (g_beat + 1U) & 3U;
    }}
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000033UL;   /* PA0=click, PA1=accent beat-1 */
    DAC_CR = (1UL << 0);        /* EN1 */
    /* TIM2 @ 50 kHz (72 MHz / 9 / 160) beat scheduler */
    tim2_init_irq(8U, 159U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex213: 72MHz TIM2-ISR Metronome Accent-Beat + D1N4148 Woodblock Shaper + VSWITCH Gate
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw_acc VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_clk d_acc] null mcu
a_out [d_clk d_acc] [v_clk v_acc] d2a
R0 v_clk 0 100k
R1 v_acc 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_amp jit_dac0

* VSWITCH accent-boost path + antiparallel D1N4148 transient shaper
S_acc v_amp v_sh v_acc 0 sw_acc
Rbleed v_amp v_sh 4.7k
D1 v_sh 0 D1N4148
D2 0 v_sh D1N4148
Ra v_amp 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_clk) v(v_acc) v(v_amp)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vclk, vacc, vamp = ys
        e_clk = _rising_edges(t, vclk, 1.65, 0.0, 0.9e-3)
        e_acc = _rising_edges(t, vacc, 1.65, 0.0, 0.9e-3)
        p_amp = ptp_in(t, vamp, 0.0, 0.9e-3)
        ok = (e_clk >= 4) and (e_acc >= 1) and (e_clk > e_acc) and (p_amp > 2.5)
        return ok, f"clicks={e_clk}, accents={e_acc}, amp p2p={p_amp:.2f}V"

    return build_and_run(213, SUITE, "metronome_accent_beat", "TIM2 Metronome + D1N4148 + VSWITCH", c_code, netlist, 3, verify)


def ex214_guitar_tuner_leds() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=True)}

#define TIM2_CNT REG32(0x40000024UL)

static volatile uint32_t g_last_cnt = 0U;
static volatile uint32_t g_has_edge = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
}}

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    uint32_t now = TIM2_CNT;
    if (g_has_edge) {{
        uint32_t period = (now - g_last_cnt) & 0xFFFFU;
        if (period > 60U) {{
            GPIOA_ODR = (1UL << 1); /* period long -> pitch LOW */
        }} else if (period < 48U) {{
            GPIOA_ODR = (1UL << 3); /* period short -> pitch HIGH */
        }} else {{
            GPIOA_ODR = (1UL << 2); /* in-tune */
        }}
    }}
    g_last_cnt = now;
    g_has_edge = 1U;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0=pitch in (EXTI0), PA1=low, PA2=in-tune, PA3=high */
    GPIOA_CRL = 0x00003334UL;
    /* Free-running TIM2 at 1 MHz (72 MHz / 72 -> 1 us/tick) */
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC = 71U;
    TIM2_ARR = 0xFFFFU;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_CR1 = 1U;
    /* Rising-edge trigger on EXTI0 (IRQ 6) */
    EXTI_RTSR |= (1UL << 0);
    EXTI_PR    = (1UL << 0);
    EXTI_IMR  |= (1UL << 0);
    NVIC_ISER0 = (1UL << 6);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex214: 72MHz EXTI0 + TIM2_CNT Guitar tuner pitch LEDs + D1N4148 input clamp
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
* Fast input (high pitch, 40us period) with D1N4148 ESD clamps -> lights PA3 high LED
Vin v_src 0 PULSE(0 3.3 0 1u 1u 19u 40u)
Rser v_src v_in 100
Dp v_in v_dd D1N4148
Dn 0 v_in D1N4148
a_in [v_in] [d_in] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2;PA3"] delay=1n)
a_mcu [d_in] [d_lo d_ok d_hi] null mcu
a_out [d_lo d_ok d_hi] [v_lo v_ok v_hi] d2a
R0 v_lo 0 100k
R1 v_ok 0 100k
R2 v_hi 0 100k

.tran 2u 0.6m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_lo) v(v_ok) v(v_hi)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vin, vlo, vok, vhi = ys
        lo_m = avg_in(t, vlo, 0.2e-3, 0.55e-3)
        ok_m = avg_in(t, vok, 0.2e-3, 0.55e-3)
        hi_m = avg_in(t, vhi, 0.2e-3, 0.55e-3)
        lit = (lo_m > 2.5) or (ok_m > 2.5) or (hi_m > 2.5)
        ok = lit and ((lo_m + ok_m + hi_m) < 4.5)
        return ok, f"LOW={lo_m:.1f}V, OK={ok_m:.1f}V, HIGH={hi_m:.1f}V"

    return build_and_run(214, SUITE, "guitar_tuner_leds", "EXTI0+TIM2_CNT guitar tuner + clamps", c_code, netlist, 4, verify)


def ex215_speaker_dc_offset_protect() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define DC_BUF_LEN 1U
static volatile uint16_t g_dc_buf[DC_BUF_LEN];
static volatile uint32_t g_tripped = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00000033UL;   /* PA0=speaker relay, PA1=fault LED */
    GPIOA_ODR = (1UL << 0);     /* engage speaker relay when normal */
    dma1_adc1_init(g_dc_buf, DC_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)g_dc_buf[0] & 0x0FFFU;
        /* Bias centered at 1.65V (2048); DC offset > 0.5V means > 2668 or < 1428 */
        if ((v > 2668U) || (v < 1428U)) {{
            g_tripped = 1U;
        }}
        GPIOA_ODR = g_tripped ? (1UL << 1) : (1UL << 0);
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex215: 72MHz TIM2/DMA1 Speaker DC-offset protection + VSWITCH + RC/D1N4148 sense
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_rly VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rly d_flt] null mcu
a_out [d_rly d_flt] [v_rly v_flt] d2a
Rr v_rly 0 100k
Rf v_flt 0 100k

Vdd v_dd 0 DC 3.3
* Normal 1.65V bias 0..0.45m, then +1.0V DC fault (2.65V) from 0.45m onward
Vamp v_amp 0 PULSE(1.65 2.65 0.45m 5u 5u 0.6m 2m)
S1 v_amp v_spk v_rly 0 sw_rly
Rspk v_spk 0 10k

* RC DC-sense low-pass filter (tau=10us) + D1N4148 rail clamp
Rsense v_amp v_sense 1k
Csense v_sense 0 10n
Dp v_sense v_dd D1N4148
Dn 0 v_sense D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sense] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_amp) v(v_rly) v(v_flt) v(v_spk)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vamp, vrly, vflt, vspk = ys
        r_pre = avg_in(t, vrly, 0.1e-3, 0.4e-3)
        r_post = avg_in(t, vrly, 0.6e-3, 0.85e-3)
        f_post = avg_in(t, vflt, 0.6e-3, 0.85e-3)
        spk_post = avg_in(t, vspk, 0.6e-3, 0.85e-3)
        ok = (r_pre > 3.0) and (r_post < 0.3) and (f_post > 3.0) and (spk_post < 0.2)
        return ok, f"RLY={r_pre:.1f}->{r_post:.1f}V, FLT={f_post:.1f}V, SPK_post={spk_post:.2f}V"

    return build_and_run(215, SUITE, "speaker_dc_offset_protect", "TIM2/DMA1 DC protect + VSWITCH + clamp", c_code, netlist, 4, verify)


def ex216_audio_limiter() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define LIM_BUF_LEN 1U
static volatile uint16_t g_lim_buf[LIM_BUF_LEN];
static volatile uint32_t g_gain   = 3800U;
static volatile uint32_t g_last_g = 3800U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0=limiting active / VSWITCH clamp */
    DAC_CR = (1UL << 0);        /* EN1 */
    DAC_DHR12R1 = g_gain;
    dma1_adc1_init(g_lim_buf, LIM_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) for fast-attack peak limiter */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t level = (uint32_t)g_lim_buf[0] & 0x0FFFU;
        if (level > 2482U) {{ /* > 2.0V -> fast attack reduce gain */
            if (g_gain > 1200U) {{
                g_gain = (g_gain > 1600U) ? (g_gain - 400U) : 1200U;
            }}
            GPIOA_ODR = 1UL;
        }} else {{ /* slow release back toward unity */
            if (g_gain < 3800U) g_gain += 40U;
            GPIOA_ODR = 0UL;
        }}
        if (g_gain != g_last_g) {{
            DAC_DHR12R1 = g_gain;
            g_last_g = g_gain;
        }}
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex216: 72MHz TIM2/DMA1 Audio Limiter + D1N4148 Safety Clipper + VSWITCH Clamp
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=40n t_fall=40n)
.model sw_lim VSWITCH(Ron=1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_lim] null mcu
a_out [d_lim] [v_lim] d2a
R0 v_lim 0 100k

* Loud burst from 0.25m..0.55m
Vlvl v_lvl 0 PULSE(0.8 2.8 0.25m 5u 5u 0.3m 2m)
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_lvl] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_gain jit_dac0
Rg v_gain 0 100k

* VSWITCH engages antiparallel D1N4148 safety clipper when limiting active
S_lim v_lvl v_clip v_lim 0 sw_lim
Rser v_lvl v_clip 10k
D1 v_clip 0 D1N4148
D2 0 v_clip D1N4148

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lvl) v(v_gain) v(v_lim)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlvl, vgain, vlim = ys
        g_pre = avg_in(t, vgain, 0.15e-3, 0.24e-3)
        g_att = avg_in(t, vgain, 0.35e-3, 0.52e-3)
        lim_att = avg_in(t, vlim, 0.3e-3, 0.5e-3)
        ok = (g_pre > 2.5) and (g_att < g_pre - 1.0) and (lim_att > 3.0)
        return ok, f"gain pre={g_pre:.2f}V, attack={g_att:.2f}V, lim_LED={lim_att:.1f}V"

    return build_and_run(216, SUITE, "audio_limiter", "TIM2/DMA1 Limiter + D1N4148 + VSWITCH", c_code, netlist, 3, verify)


def ex217_karplus_strong_pluck() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

static uint16_t g_ks_buf[8] = {{ 3800U, 900U, 3500U, 1100U, 3200U, 1300U, 2900U, 1500U }};
static volatile uint32_t g_ks_idx = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t idx = g_ks_idx;
    uint32_t nxt = (idx + 1U) & 7U;
    uint32_t avg = (g_ks_buf[idx] + g_ks_buf[nxt]) >> 1;
    g_ks_buf[idx] = (uint16_t)avg;
    DAC_DHR12R1 = avg;
    GPIOA_ODR = (idx == 0U) ? 1UL : 0UL;
    g_ks_idx = nxt;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 pluck sync */
    DAC_CR = (1UL << 0);        /* EN1 */
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) Karplus-Strong delay line */
    tim2_init_irq(8U, 159U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex217: 72MHz TIM2-ISR Karplus-Strong Plucked-String + Sallen-Key LPF + Class-AB Buffer
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model Q2N3906 PNP(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
R0 v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_raw jit_dac0

* 2nd-order Sallen-Key Butterworth body-resonance LPF (fc ~ 40 kHz)
R1 v_raw v_n1 560
R2 v_n1  v_n2 560
C1 v_n1  v_buf 10n
C2 v_n2  0     5n
E_op v_buf 0 v_n2 0 1.0

* Diode-biased 2N2222 / 2N3906 Class-AB push-pull line driver
Vcc v_cc 0 DC 5.0
Rbh v_cc v_bh 4.7k
Db1 v_bh v_buf D1N4148
Db2 v_buf v_bl D1N4148
Rbl v_bl 0 4.7k
Q_npn v_cc v_bh v_e1 Q2N2222
Q_pnp 0    v_bl v_e2 Q2N3906
Re1 v_e1 v_ks 10
Re2 v_ks v_e2 10
Rks v_ks 0 1k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ks) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vks, vsync = ys
        p_early = ptp_in(t, vks, 0.02e-3, 0.25e-3)
        p_late = ptp_in(t, vks, 0.55e-3, 0.9e-3)
        p_sync = ptp_in(t, vsync, 0.0, 0.9e-3)
        ok = (p_early > 0.8) and (p_late < p_early * 0.6) and (p_sync > 3.0)
        return ok, f"early p2p={p_early:.2f}V, late p2p={p_late:.2f}V, sync={p_sync:.1f}V"

    return build_and_run(217, SUITE, "karplus_strong_pluck", "TIM2 Karplus-Strong + Sallen-Key + Class-AB", c_code, netlist, 2, verify)


def ex218_dual_dac_fm_synth() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}
{_SINE16_C}

static volatile uint32_t g_m_idx   = 0U;
static volatile uint32_t g_c_phase = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    uint32_t mod = kSine16[(g_m_idx++) & 15U];
    DAC_DHR12R2 = mod;                  /* modulator output */
    uint32_t step = 1U + (mod >> 11);   /* FM phase increment */
    g_c_phase += step;
    DAC_DHR12R1 = kSine16[g_c_phase & 15U]; /* carrier output */
    GPIOA_ODR = (g_c_phase & 8U) ? 1UL : 0UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0 carrier sync */
    DAC_CR = (1UL << 0) | (1UL << 16); /* EN1 | EN2 */
    /* TIM2 @ 50 kSa/s (72 MHz / 9 / 160) dual-DAC FM DDS */
    tim2_init_irq(8U, 159U);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex218: 72MHz TIM2-ISR Dual-DAC FM Synth + Sallen-Key LPF + D1N4148 Waveshaper
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sync] null mcu
a_out [d_sync] [v_sync] d2a
R0 v_sync 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_car_raw jit_dac0
a_dac1 [v_zero] v_mod jit_dac1
Rm v_mod 0 100k

* 2nd-order Sallen-Key Butterworth reconstruction filter on FM carrier (fc ~ 22.5 kHz)
R1 v_car_raw v_n1 1k
R2 v_n1 v_n2 1k
C1 v_n1 v_car 10n
C2 v_n2 0 5n
E_op v_car 0 v_n2 0 1.0
Rc v_car 0 10k

* Warm saturation tap via antiparallel D1N4148 waveshaper (AC-coupled around 1.65V)
Rws v_car v_ws 2.2k
D1 v_ws v_bias D1N4148
D2 v_bias v_ws D1N4148
Vbias v_bias 0 DC 1.65

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_car) v(v_mod) v(v_sync)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vc, vm, vs = ys
        pc = ptp_in(t, vc, 50e-6, 0.9e-3)
        pm = ptp_in(t, vm, 50e-6, 0.9e-3)
        ps = ptp_in(t, vs, 50e-6, 0.9e-3)
        ok = (pc > 1.5) and (pm > 1.5) and (ps > 3.0)
        return ok, f"Carrier p2p={pc:.2f}V, Mod p2p={pm:.2f}V, sync={ps:.1f}V"

    return build_and_run(218, SUITE, "dual_dac_fm_synth", "TIM2 Dual-DAC FM + Sallen-Key + D1N4148", c_code, netlist, 3, verify)


def ex219_headphone_jack_mute() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static void update_routing(void) {{
    uint32_t plugged = GPIOA_IDR & 1U;
    GPIOA_ODR = plugged ? (1UL << 2) : (1UL << 1);
}}

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    update_routing();
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0=jack detect input (EXTI0), PA1=speaker enable, PA2=headphone enable */
    GPIOA_CRL = 0x00000334UL;
    update_routing();
    exti0_init_both_edges();
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex219: 72MHz EXTI0/WFI Headphone jack sense + VSWITCH mute + D1N4148 clamps
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw_hp VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
Vjack v_src 0 PULSE(0 3.3 0.4m 2u 2u 0.6m 2m)
Rser v_src v_jack 100
Dp v_jack v_dd D1N4148
Dn 0 v_jack D1N4148
a_in [v_jack] [d_jack] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_jack] [d_spk d_hp] null mcu
a_out [d_spk d_hp] [v_spk_en v_hp_en] d2a
R0 v_spk_en 0 100k
R1 v_hp_en 0 100k

Vaud v_aud 0 SIN(0 1.5 15k)
S_spk v_aud v_spk v_spk_en 0 sw_hp
S_hp  v_aud v_hp  v_hp_en  0 sw_hp
Rsp v_spk 0 10k
Rhp v_hp  0 10k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_jack) v(v_spk) v(v_hp) v(v_spk_en)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vjack, vspk, vhp, vspken = ys
        sp_pre = ptp_in(t, vspk, 0.05e-3, 0.35e-3)
        sp_post = ptp_in(t, vspk, 0.45e-3, 0.78e-3)
        hp_pre = ptp_in(t, vhp, 0.05e-3, 0.35e-3)
        hp_post = ptp_in(t, vhp, 0.45e-3, 0.78e-3)
        ok = (sp_pre > 2.5) and (sp_post < 0.2) and (hp_pre < 0.2) and (hp_post > 2.5)
        return ok, f"SPK={sp_pre:.2f}->{sp_post:.2f}Vpp, HP={hp_pre:.2f}->{hp_post:.2f}Vpp"

    return build_and_run(219, SUITE, "headphone_jack_mute", "EXTI0 jack sense + VSWITCH + clamps", c_code, netlist, 4, verify)


def ex220_clap_switch_relay() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static volatile uint32_t g_state = 0U;

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    g_state ^= 1U;
    GPIOA_ODR = g_state ? (1UL << 1) : 0U;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0=mic clap comparator in (EXTI0), PA1=relay toggle out */
    GPIOA_CRL = 0x00000034UL;
    /* Rising-edge trigger on EXTI0 (IRQ 6) */
    EXTI_RTSR |= (1UL << 0);
    EXTI_PR    = (1UL << 0);
    EXTI_IMR  |= (1UL << 0);
    NVIC_ISER0 = (1UL << 6);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex220: 72MHz EXTI0/WFI Clap-switch toggle relay + VSWITCH + D1N4148 flyback/clamp
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw_rly VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
* Two clap pulses at 0.2m and 0.55m with D1N4148 ESD clamps
Vclap v_src 0 PWL(0 0 0.19m 0 0.20m 3.3 0.24m 3.3 0.25m 0 0.54m 0 0.55m 3.3 0.59m 3.3 0.60m 0)
Rser v_src v_clap 100
Dp v_clap v_dd D1N4148
Dn 0 v_clap D1N4148
a_in [v_clap] [d_clap] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_clap] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rr v_rly 0 100k

Vlamp v_lamp 0 DC 12
S1 v_lamp v_load v_rly 0 sw_rly
Rl v_load 0 100
Dfly v_load v_lamp D1N4148

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_clap) v(v_rly) v(v_load)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vclap, vrly, vload = ys
        r0 = avg_in(t, vrly, 0.05e-3, 0.15e-3)
        r1 = avg_in(t, vrly, 0.30e-3, 0.48e-3)
        r2 = avg_in(t, vrly, 0.65e-3, 0.78e-3)
        ok = (r0 < 0.3) and (r1 > 3.0) and (r2 < 0.3)
        return ok, f"RLY states={r0:.1f}->{r1:.1f}->{r2:.1f}V"

    return build_and_run(220, SUITE, "clap_switch_relay", "EXTI0 clap relay + VSWITCH + flyback", c_code, netlist, 3, verify)


def ex221_intercom_ptt_switch() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static void update_ptt(void) {{
    uint32_t ptt = GPIOA_IDR & 1U;
    GPIOA_ODR = ptt ? (1UL << 1) : (1UL << 2);
}}

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    update_ptt();
}}

void Reset_Handler(void) {{
    startup_copy_init();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0=PTT button in (EXTI0), PA1=TX enable, PA2=RX enable */
    GPIOA_CRL = 0x00000334UL;
    update_ptt();
    clock_init_72mhz();
    exti0_init_both_edges();
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex221: 72MHz EXTI0/WFI Intercom PTT half-duplex switch + VSWITCH + D1N4148 clamps
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw_ptt VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
Vptt v_src 0 PULSE(0 3.3 0.35m 2u 2u 0.45m 2m)
Rser v_src v_ptt 100
Dp v_ptt v_dd D1N4148
Dn 0 v_ptt D1N4148
a_in [v_ptt] [d_ptt] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ptt] [d_tx d_rx] null mcu
a_out [d_tx d_rx] [v_tx v_rx] d2a
R0 v_tx 0 100k
R1 v_rx 0 100k

Vmic v_mic 0 SIN(0 1.2 15k)
S_tx v_mic v_bus v_tx 0 sw_ptt
Rbus v_bus 0 10k

.tran 2u 0.8m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ptt) v(v_tx) v(v_rx) v(v_bus)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vptt, vtx, vrx, vbus = ys
        tx0 = avg_in(t, vtx, 0.05e-3, 0.3e-3)
        rx0 = avg_in(t, vrx, 0.05e-3, 0.3e-3)
        tx1 = avg_in(t, vtx, 0.45e-3, 0.75e-3)
        rx1 = avg_in(t, vrx, 0.45e-3, 0.75e-3)
        b0 = ptp_in(t, vbus, 0.05e-3, 0.3e-3)
        b1 = ptp_in(t, vbus, 0.45e-3, 0.75e-3)
        ok = (tx0 < 0.3) and (rx0 > 3.0) and (tx1 > 3.0) and (rx1 < 0.3) and (b0 < 0.2) and (b1 > 1.8)
        return ok, f"TX={tx0:.1f}->{tx1:.1f}V, RX={rx0:.1f}->{rx1:.1f}V, bus={b0:.2f}->{b1:.2f}Vpp"

    return build_and_run(221, SUITE, "intercom_ptt_switch", "EXTI0 PTT switch + VSWITCH + clamps", c_code, netlist, 4, verify)


def ex222_siren_sweep_oscillator() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

static volatile uint32_t g_arr = 360U;
static volatile int32_t  g_dir = -1;
static volatile uint32_t g_tog = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    g_tog ^= 1U;
    GPIOA_ODR = g_tog;
    if ((g_tog & 1U) == 0U) {{
        if (g_dir < 0) {{
            if (g_arr > 160U) g_arr -= 40U;
            else g_dir = 1;
        }} else {{
            if (g_arr < 360U) g_arr += 40U;
            else g_dir = -1;
        }}
        TIM2_ARR = g_arr;
    }}
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000003UL;  /* PA0 50 MHz siren output */
    /* TIM2 tick = 8 MHz (72 MHz / 9) -> sweeps ARR 360..160 (11.1..25 kHz) */
    tim2_init_irq(8U, g_arr);
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex222: 72MHz TIM2-ISR Siren sweep oscillator + 2N2222 driver + D1N4148 flyback
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
.model Q2N2222 NPN(IS=1e-14 BF=200 VAF=100)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_sir] null mcu
a_out [d_sir] [v_sir] d2a
R0 v_sir 0 100k

* NPN 2N2222 piezo/horn driver stage with D1N4148 flyback clamp
Vcc v_cc 0 DC 5.0
Rb v_sir v_b 4.7k
Q1 v_drv v_b 0 Q2N2222
Rhorn v_cc v_drv 100
Dfly v_drv v_cc D1N4148

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_sir)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        (vsir,) = ys
        edges = _rising_edges(t, vsir, 1.65, 0.0, 0.9e-3)
        p = ptp_in(t, vsir, 0.0, 0.9e-3)
        ok = (edges >= 4) and (p > 3.0)
        return ok, f"siren_edges={edges}, p2p={p:.2f}V"

    return build_and_run(222, SUITE, "siren_sweep_oscillator", "TIM2 siren sweep + 2N2222 + flyback", c_code, netlist, 1, verify)


def ex223_audio_ducking_sidechain() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define VOX_BUF_LEN 1U
static volatile uint16_t g_vox_buf[VOX_BUF_LEN];
static volatile uint32_t g_last_g = 0xFFFFU;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    RCC_APB1ENR |= (1UL << 29); /* DAC */
    GPIOA_CRL = 0x00000003UL;   /* PA0=ducking active */
    DAC_CR = (1UL << 0);        /* EN1 */
    dma1_adc1_init(g_vox_buf, VOX_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t voice = (uint32_t)g_vox_buf[0] & 0x0FFFU;
        uint32_t g = (voice > 1861U) ? 800U : 3800U; /* voice lowers music gain */
        if (g != g_last_g) {{
            DAC_DHR12R1 = g;
            g_last_g = g;
        }}
        GPIOA_ODR = (voice > 1861U) ? 1UL : 0UL;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex223: 72MHz TIM2/DMA1 Audio ducking sidechain + Sallen-Key CV LPF + D1N4148 clamp
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_duck] null mcu
a_out [d_duck] [v_duck] d2a
R0 v_duck 0 100k

Vdd v_dd 0 DC 3.3
* Voice detector goes HIGH at 0.35m..0.75m with D1N4148 clamp
Vvox v_vox 0 PULSE(0.3 2.7 0.35m 5u 5u 0.4m 2m)
Dp v_vox v_dd D1N4148
Dn 0 v_vox D1N4148
Vref0 v_zero 0 DC 0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_vox] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_mg_raw jit_dac0

* 2nd-order Sallen-Key smoothing LPF on music gain CV
R1f v_mg_raw v_n1 1k
R2f v_n1 v_n2 1k
C1f v_n1 v_mgain 10n
C2f v_n2 0 5n
E_op v_mgain 0 v_n2 0 1.0

Vmus v_mus 0 SIN(0 1.5 15k)
B_out v_out 0 V=(V(v_mus) * (V(v_mgain) / 3.3))
Rout v_out 0 100k

.tran 2u 0.85m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vox) v(v_mgain) v(v_out) v(v_duck)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vvox, vmg, vout, vduck = ys
        p_pre = ptp_in(t, vout, 0.05e-3, 0.3e-3)
        p_mid = ptp_in(t, vout, 0.42e-3, 0.72e-3)
        d_mid = avg_in(t, vduck, 0.42e-3, 0.72e-3)
        ok = (p_pre > 2.0) and (p_mid < p_pre * 0.45) and (d_mid > 3.0)
        return ok, f"music pre={p_pre:.2f}Vpp, ducked={p_mid:.2f}Vpp, duck_pin={d_mid:.1f}V"

    return build_and_run(223, SUITE, "audio_ducking_sidechain", "TIM2/DMA1 ducking + Sallen-Key + clamp", c_code, netlist, 4, verify)


def ex224_subwoofer_phase_invert() -> ExampleResult:
    c_code = f"""{_stm32_preamble(exti0=True, tim2=False)}

static void update_phase(void) {{
    uint32_t inv = GPIOA_IDR & 1U;
    GPIOA_ODR = inv ? (1UL << 2) : (1UL << 1);
}}

void EXTI0_IRQHandler(void) {{
    EXTI_PR = (1UL << 0); /* W1C */
    update_phase();
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    /* PA0=phase select input (EXTI0), PA1=normal, PA2=invert */
    GPIOA_CRL = 0x00000334UL;
    update_phase();
    exti0_init_both_edges();
    for (;;) {{
        __asm__ volatile("wfi");
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex224: 72MHz EXTI0/WFI Sub-woofer Sallen-Key crossover + VSWITCH phase-invert + clamps
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model sw_ph VSWITCH(Ron=0.1 Roff=10Meg Von=2.0 Voff=0.8)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)

Vdd v_dd 0 DC 3.3
Vph v_src 0 PULSE(0 3.3 0.45m 2u 2u 0.6m 2m)
Rser v_src v_ph 100
Dp v_ph v_dd D1N4148
Dn 0 v_ph D1N4148
a_in [v_ph] [d_ph] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_ph] [d_nrm d_inv] null mcu
a_out [d_nrm d_inv] [v_nrm v_inv] d2a
R0 v_nrm 0 100k
R1 v_inv 0 100k

* 2nd-order Sallen-Key Butterworth low-pass crossover (fc ~ 16 kHz)
Vsub v_sub 0 SIN(0 1.5 10k)
Rlp1 v_sub v_n1 1k
Rlp2 v_n1 v_n2 1k
Clp1 v_n1 v_lp 14n
Clp2 v_n2 0 7n
E_lp v_lp 0 v_n2 0 1.0
B_neg v_lp_neg 0 V=(-V(v_lp))
S_nrm v_lp v_out v_nrm 0 sw_ph
S_inv v_lp_neg v_out v_inv 0 sw_ph
Ro v_out 0 100k

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_lp) v(v_out) v(v_inv)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vlp, vout, vinv = ys
        m_pre = (t >= 0.05e-3) & (t <= 0.4e-3)
        m_post = (t >= 0.52e-3) & (t <= 0.85e-3)
        corr_pre = float(np.corrcoef(vlp[m_pre], vout[m_pre])[0, 1])
        corr_post = float(np.corrcoef(vlp[m_post], vout[m_post])[0, 1])
        ok = (corr_pre > 0.9) and (corr_post < -0.9)
        return ok, f"corr_pre={corr_pre:+.3f}, corr_post={corr_post:+.3f}"

    return build_and_run(224, SUITE, "subwoofer_phase_invert", "EXTI0 phase invert + Sallen-Key + VSWITCH", c_code, netlist, 3, verify)


def ex225_vu_peak_hold_bargraph() -> ExampleResult:
    c_code = f"""{_STM32_AUDIO_PREAMBLE}

#define VU_BUF_LEN 1U
static volatile uint16_t g_vu_buf[VU_BUF_LEN];
static volatile uint32_t g_peak = 0U;

void TIM2_IRQHandler(void) {{
    TIM2_SR = 0U;
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;
}}

void Reset_Handler(void) {{
    startup_copy_init();
    clock_init_72mhz();
    RCC_APB2ENR |= (1UL << 2);  /* GPIOA */
    GPIOA_CRL = 0x00003333UL;   /* PA0..PA3 VU bargraph */
    dma1_adc1_init(g_vu_buf, VU_BUF_LEN, 0U);
    /* TIM2 @ 100 kSa/s (72 MHz / 9 / 80) for peak-hold + decay bargraph */
    tim2_init_irq(8U, 79U);

    for (;;) {{
        while ((DMA1_ISR & (1UL << 1)) == 0UL) {{
            __asm__ volatile("wfi");
        }}
        DMA1_IFCR = (1UL << 1);
        uint32_t v = (uint32_t)g_vu_buf[0] & 0x0FFFU;
        if (v > g_peak) {{
            g_peak = v;
        }} else if (g_peak > 120U) {{
            g_peak -= 120U; /* hardware-timed decay step */
        }} else {{
            g_peak = 0U;
        }}
        uint32_t bar = 0U;
        if (g_peak > 620U)  bar |= (1UL << 0); /* > 0.5V */
        if (g_peak > 1241U) bar |= (1UL << 1); /* > 1.0V */
        if (g_peak > 1861U) bar |= (1UL << 2); /* > 1.5V */
        if (g_peak > 2482U) bar |= (1UL << 3); /* > 2.0V */
        GPIOA_ODR = bar;
    }}
}}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex225: 72MHz TIM2/DMA1 VU peak-hold bargraph w/ decay + D1N4148 rail clamps
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
.model D1N4148 D(IS=2.52e-9 N=1.752 RS=0.568)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_b0 d_b1 d_b2 d_b3] null mcu
a_out [d_b0 d_b1 d_b2 d_b3] [v_b0 v_b1 v_b2 v_b3] d2a
R0 v_b0 0 100k
R1 v_b1 0 100k
R2 v_b2 0 100k
R3 v_b3 0 100k

Vdd v_dd 0 DC 3.3
* Short loud audio peak burst 0.1m..0.25m, then silence to verify peak hold + decay
Vvu v_src 0 PULSE(0.2 2.9 0.1m 5u 5u 0.15m 2m)
Rser v_src v_vu 100
Dp v_vu v_dd D1N4148
Dn 0 v_vu D1N4148

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_vu] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 0.9m 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vu) v(v_b0) v(v_b1) v(v_b2) v(v_b3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        vvu, b0, b1, b2, b3 = ys
        hi_during = (avg_in(t, b3, 0.15e-3, 0.25e-3) > 2.5)
        hold_after = (val_at(t, b3, 0.30e-3) > 2.5) or (val_at(t, b2, 0.35e-3) > 2.5)
        decayed_end = (avg_in(t, b3, 0.78e-3, 0.89e-3) < 0.3)
        ok = hi_during and hold_after and decayed_end
        return ok, f"b3_during={hi_during}, hold_after={hold_after}, b3_decayed={decayed_end}"

    return build_and_run(225, SUITE, "vu_peak_hold_bargraph", "TIM2/DMA1 VU peak-hold + D1N4148 clamps", c_code, netlist, 5, verify)


RUNNERS = [
    ex201_fuzz_diode_clipper,
    ex202_tremolo_lfo_modulator,
    ex203_wah_envelope_follower,
    ex204_3band_eq_monitor,
    ex205_class_d_pwm_lc,
    ex206_phantom_power_protect,
    ex207_stereo_balance_panner,
    ex208_audio_crossfader_ab,
    ex209_sub_octave_divider,
    ex210_ring_modulator_monitor,
    ex211_white_noise_lfsr_dac,
    ex212_chord_arpeggiator,
    ex213_metronome_accent_beat,
    ex214_guitar_tuner_leds,
    ex215_speaker_dc_offset_protect,
    ex216_audio_limiter,
    ex217_karplus_strong_pluck,
    ex218_dual_dac_fm_synth,
    ex219_headphone_jack_mute,
    ex220_clap_switch_relay,
    ex221_intercom_ptt_switch,
    ex222_siren_sweep_oscillator,
    ex223_audio_ducking_sidechain,
    ex224_subwoofer_phase_invert,
    ex225_vu_peak_hold_bargraph,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS)
    sys.exit(0 if all(r.passed for r in results) else 1)
