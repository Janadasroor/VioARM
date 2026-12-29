#!/usr/bin/env python3
"""Suite 14 (Examples 276-300): Robotics, Drones/Aerospace & Automated Test Equipment."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

SUITE_DIR = Path(__file__).resolve().parent
if str(SUITE_DIR) not in sys.path:
    sys.path.insert(0, str(SUITE_DIR))

from common_harness import ExampleResult, avg_in, build_and_run, ptp_in, run_suite, val_at

SUITE = "suite_14_robotics_aero_test"


def _rising_edges(t: np.ndarray, y: np.ndarray, thresh: float = 1.65, t0: float = 0.0, t1: float = 1.0) -> int:
    mask = (t >= t0) & (t <= t1)
    ym = y[mask]
    if len(ym) < 2:
        return 0
    return int(np.sum((ym[:-1] < thresh) & (ym[1:] >= thresh)))


# Shared verified SPICE device models (VioMATRIXC)
_SPICE_IRFZ44N = (
    ".model IRFZ44N VDMOS(Rg=2.5 Vto=3.7 Rd=12m Rs=10m Rb=10m Kp=22 "
    "Cgdmax=1.2n Cgdmin=60p Cgs=1.5n Cjo=1.1n Is=1e-11 mtriode=1.2)"
)
_SPICE_DFW = ".model D_FW D(Is=1e-6 Rs=0.05 N=1.05 BV=40 Cjo=200p)"
_SPICE_DSCH = ".model D_SCH D(Is=1e-5 Rs=0.2 N=1.05 BV=30 Cjo=50p)"
_SPICE_2N2222 = ".model Q2N2222 NPN(Is=1e-14 Bf=200 Vaf=100 Ikf=0.3 Rc=1 Rb=10)"
_SPICE_VSW = ".model sw1 VSWITCH(Ron=0.1 Roff=1Meg Von=2.0 Voff=0.8)"


def _stm32_head(exti0: bool = False, tim2: bool = False, pll: bool = True) -> str:
    exti0_decl = "void EXTI0_IRQHandler(void);\n" if exti0 else ""
    tim2_decl = "void TIM2_IRQHandler(void);\n" if tim2 else ""
    exti0_vec = "EXTI0_IRQHandler" if exti0 else "Default_Handler"
    tim2_vec = "TIM2_IRQHandler" if tim2 else "Default_Handler"
    pll_call = "sysclk_72mhz_init();" if pll else ""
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
void app_main(void);
static void Default_Handler(void) {{ for (;;) {{ __asm__ volatile("wfi"); }} }}
{exti0_decl}{tim2_decl}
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
    if (((RCC_CFGR >> 2) & 3UL) == 2UL) {{
        return; /* PLL already locked */
    }}
    FLASH_ACR = (1UL << 4) | 2UL; /* PRFTBE + 2 wait states */
    RCC_CR |= (1UL << 16);        /* HSEON */
    while ((RCC_CR & (1UL << 17)) == 0UL) {{}}
    /* PLLSRC=HSE, PLLMUL=x9 (72 MHz), ADCPRE=/6, PPRE1=/2 */
    RCC_CFGR = (7UL << 18) | (1UL << 16) | (2UL << 14) | (4UL << 8);
    RCC_CR |= (1UL << 24);        /* PLLON */
    while ((RCC_CR & (1UL << 25)) == 0UL) {{}}
    RCC_CFGR = (RCC_CFGR & ~3UL) | 2UL; /* SW = PLL */
    while (((RCC_CFGR >> 2) & 3UL) != 2UL) {{}}
}}

static inline void tim2_init_irq(uint32_t psc, uint32_t arr) {{
    RCC_APB1ENR |= (1UL << 0);
    TIM2_PSC = psc;
    TIM2_ARR = arr;
    TIM2_EGR = 1U;
    TIM2_SR  = 0U;
    TIM2_DIER = 1U; /* UIE */
    NVIC_ISER0 = (1UL << 28);
    TIM2_CR1 = 1U;
}}

static inline void adc1_dma_init(void) {{
    RCC_AHBENR |= (1UL << 0);   /* DMA1EN */
    RCC_APB2ENR |= (1UL << 9);  /* ADC1EN */
    ADC1_CR2 = (1UL << 8) | 1UL; /* DMA | ADON */
}}

static inline uint32_t adc1_dma_sample(uint32_t ch, volatile uint16_t *dst) {{
    ADC1_SQR3 = ch & 0x1FUL;
    DMA1_CCR1 = 0U;
    DMA1_IFCR = (1UL << 1);
    DMA1_CPAR1 = ADC1_DR_ADDR;
    DMA1_CMAR1 = (uint32_t)dst;
    DMA1_CNDTR1 = 1U;
    DMA1_CCR1 = (1UL << 10) | (1UL << 8) | (1UL << 0); /* 16b mem/periph, EN */
    ADC1_CR2 = (1UL << 22) | (1UL << 8) | 1UL;         /* SWSTART | DMA | ADON */
    while ((DMA1_ISR & (1UL << 1)) == 0UL) {{}}
    DMA1_IFCR = (1UL << 1);
    return (uint32_t)(*dst) & 0x0FFFU;
}}

static inline void dac_init_dual_hw(void) {{
    RCC_APB1ENR |= (1UL << 29); /* DACEN */
    DAC_CR = (1UL << 16) | 1UL; /* EN2 | EN1 */
}}

void Reset_Handler(void) {{
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {{
        *dst++ = *src++;
    }}
    for (dst = &_sbss; dst < &_ebss; dst++) {{
        *dst = 0U;
    }}
    {pll_call}
    app_main();
    for (;;) {{ __asm__ volatile("wfi"); }}
}}
"""



# ---------------------------------------------------------------------------
# 276: Line-following robot 3-sensor (TIM2+DMA1+WFI+IRFZ44N RL motors+D_FW)
# ---------------------------------------------------------------------------
def ex276() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_buf[3];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t l = adc1_dma_sample(0U, &g_adc_buf[0]);
    uint32_t c = adc1_dma_sample(1U, &g_adc_buf[1]);
    uint32_t r = adc1_dma_sample(2U, &g_adc_buf[2]);
    uint32_t ml = 1U, mr = 1U;
    if (l > 2400U && c < 1500U) {
        ml = 0U; mr = 1U; /* steer left */
    } else if (r > 2400U && c < 1500U) {
        ml = 1U; mr = 0U; /* steer right */
    }
    GPIOA_ODR = (ml << 0) | (mr << 1);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=M_LEFT, PA1=M_RIGHT (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex276: Line-Following Robot 3-Sensor Differential Steering (TIM2+DMA1+IRFZ44N)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ml d_mr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ml d_mr] [v_ml v_mr] d2a
R0 v_ml 0 100k
R1 v_mr 0 100k

* Dual 12 V IRFZ44N VDMOS low-side motor drivers w/ R-L coils & D_FW flyback
Vbus v_12 0 DC 12
Bgl g_ml 0 V = (v(v_ml) > 1.65) ? 10.0 : 0.0
Bgr g_mr 0 V = (v(v_mr) > 1.65) ? 10.0 : 0.0
Rml v_12 n_ml 12
Lml n_ml d_l 200u
Dfl d_l v_12 D_FW
Mml d_l g_ml 0 0 IRFZ44N

Rmr v_12 n_mr 12
Lmr n_mr d_r 200u
Dfr d_r v_12 D_FW
Mmr d_r g_mr 0 0 IRFZ44N

* Line sensors: Center (0-200u), Left (200-400u), Right (400-600u)
Vl v_l 0 PWL(0 0.3 190u 0.3 200u 2.8 390u 2.8 400u 0.3 600u 0.3)
Vc v_c 0 PWL(0 2.8 190u 2.8 200u 0.3 600u 0.3)
Vr v_r 0 PWL(0 0.3 390u 0.3 400u 2.8 600u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
a_adc0 [v_l] v_m0 jit_adc0
a_adc1 [v_c] v_m1 jit_adc1
a_adc2 [v_r] v_m2 jit_adc2
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ml) v(v_mr) v(d_l) v(d_r)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_ml, v_mr, d_l, d_r = ys
        c_ok = (val_at(t, v_ml, 120e-6) > 3.0) and (val_at(t, v_mr, 120e-6) > 3.0) and (val_at(t, d_l, 120e-6) < 1.0) and (val_at(t, d_r, 120e-6) < 1.0)
        l_ok = (val_at(t, v_ml, 320e-6) < 0.2) and (val_at(t, v_mr, 320e-6) > 3.0) and (val_at(t, d_l, 320e-6) > 10.0) and (val_at(t, d_r, 320e-6) < 1.0)
        r_ok = (val_at(t, v_ml, 520e-6) > 3.0) and (val_at(t, v_mr, 520e-6) < 0.2) and (val_at(t, d_l, 520e-6) < 1.0) and (val_at(t, d_r, 520e-6) > 10.0)
        return c_ok and l_ok and r_ok, f"Ctr={c_ok}, Left={l_ok}, Right={r_ok}"

    return build_and_run(276, SUITE, "line_follower_3s", "Line-Follower 3-Sensor (TIM2+DMA1+IRFZ44N)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 277: Obstacle-avoidance proximity arbitrator (TIM2+DMA1+VSW+D_FW+D_SCH)
# ---------------------------------------------------------------------------
def ex277() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_prox[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t pl = adc1_dma_sample(0U, &g_prox[0]);
    uint32_t pr = adc1_dma_sample(1U, &g_prox[1]);
    uint32_t out = 0U;
    if (pl > 2400U && pr > 2400U) {
        out = (1UL << 2);
    } else if (pl > 2400U) {
        out = (1UL << 0);
    } else if (pr > 2400U) {
        out = (1UL << 1);
    }
    GPIOA_ODR = out;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL; /* PA0=TURN_R, PA1=TURN_L, PA2=STOP_REV (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex277: Obstacle-Avoidance Rover Proximity Arbitrator (TIM2+DMA1+VSW+D_SCH)
{_SPICE_VSW}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_tr d_tl d_sr] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_tr d_tl d_sr] [v_tr v_tl v_sr] d2a
R0 v_tr 0 100k
R1 v_tl 0 100k
R2 v_sr 0 100k

* VSWITCH brake/reverse actuator coil w/ D_FW flyback gated by STOP_REV
V33 v_3v3 0 DC 3.3
Sbrk v_3v3 v_brk v_sr 0 sw1
Rbrk v_brk n_brk 47
Lbrk n_brk 0 100u
Df_b 0 v_brk D_FW

* Proximity: Clear (0-150u), Left blk (150-300u), Right blk (300-450u), Both (450-600u)
Vpl v_pl 0 PWL(0 0.4 140u 0.4 150u 2.8 290u 2.8 300u 0.4 440u 0.4 450u 2.8 600u 2.8)
Vpr v_pr 0 PWL(0 0.4 290u 0.4 300u 2.8 600u 2.8)
Dcl v_pl v_3v3 D_SCH
Dcr v_pr v_3v3 D_SCH

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_pl] v_m0 jit_adc0
a_adc1 [v_pr] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tr) v(v_tl) v(v_sr)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_tr, v_tl, v_sr = ys
        clr = (val_at(t, v_tr, 80e-6) < 0.2) and (val_at(t, v_tl, 80e-6) < 0.2) and (val_at(t, v_sr, 80e-6) < 0.2)
        lb = (val_at(t, v_tr, 230e-6) > 3.0) and (val_at(t, v_tl, 230e-6) < 0.2)
        rb = (val_at(t, v_tl, 380e-6) > 3.0) and (val_at(t, v_tr, 380e-6) < 0.2)
        bb = (val_at(t, v_sr, 530e-6) > 3.0)
        return clr and lb and rb and bb, f"Clr={clr}, Lblk={lb}, Rblk={rb}, Both={bb}"

    return build_and_run(277, SUITE, "obstacle_arb", "Obstacle Arb (TIM2+DMA1+VSW+D_SCH)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 278: Self-balancing robot tilt-angle motor command (TIM2+DMA1+IRFZ44N+D_SCH)
# ---------------------------------------------------------------------------
def ex278() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_tilt_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t tilt = adc1_dma_sample(0U, &g_tilt_raw);
    if (tilt > 2295U) {
        GPIOA_ODR = (1UL << 0);
    } else if (tilt < 1800U) {
        GPIOA_ODR = (1UL << 1);
    } else {
        GPIOA_ODR = 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=FWD, PA1=REV */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex278: Self-Balancing Robot Tilt-Angle Motor Command (TIM2+DMA1+IRFZ44N+D_SCH)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_fwd d_rev] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_fwd d_rev] [v_fwd v_rev] d2a
R0 v_fwd 0 100k
R1 v_rev 0 100k

* Dual IRFZ44N VDMOS FWD/REV actuator stages w/ R-L coil & D_FW flyback
Vbus v_12 0 DC 12
Bgf g_f 0 V = (v(v_fwd) > 1.65) ? 10.0 : 0.0
Bgr g_r 0 V = (v(v_rev) > 1.65) ? 10.0 : 0.0
Rfwd v_12 n_f 12
Lfwd n_f df 200u
Dff df v_12 D_FW
Mfwd df g_f 0 0 IRFZ44N

Rrev v_12 n_r 12
Lrev n_r dr 200u
Dfr dr v_12 D_FW
Mrev dr g_r 0 0 IRFZ44N

* IMU tilt input w/ Schottky clamp protection to 3.3 V rail
Vvdd v_3v3 0 DC 3.3
Vtilt v_tilt_src 0 PWL(0 1.65 180u 1.65 200u 2.3 380u 2.3 400u 1.0 600u 1.0)
Rprot v_tilt_src v_tilt 100
Dch v_tilt v_3v3 D_SCH
Dcl 0 v_tilt D_SCH

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tilt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tilt) v(v_fwd) v(v_rev) v(df)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_fwd, v_rev, df = ys
        bal = (val_at(t, v_fwd, 100e-6) < 0.2) and (val_at(t, v_rev, 100e-6) < 0.2) and (val_at(t, df, 100e-6) > 10.0)
        fwd = (val_at(t, v_fwd, 300e-6) > 3.0) and (val_at(t, v_rev, 300e-6) < 0.2) and (val_at(t, df, 300e-6) < 1.0)
        rev = (val_at(t, v_fwd, 500e-6) < 0.2) and (val_at(t, v_rev, 500e-6) > 3.0) and (val_at(t, df, 500e-6) > 10.0)
        return bal and fwd and rev, f"Bal={bal}, Fwd={fwd}, Rev={rev}"

    return build_and_run(278, SUITE, "self_balance_tilt", "Self-Balancing Tilt (TIM2+DMA1+IRFZ44N)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 279: Quadcopter ESC 4-motor arming & throttle ramp (TIM2 IRQ + WFI + IRFZ44N)
# ---------------------------------------------------------------------------
def ex279() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick < 6U) {
        GPIOA_ODR = 0x00U; /* unarmed idle */
    } else if (g_tick < 38U) {
        uint32_t ph = (g_tick - 6U) & 3U;
        uint32_t duty = 1U + ((g_tick - 6U) >> 3); /* 1..4 of 4 */
        GPIOA_ODR = (ph < duty) ? 0x0FU : 0x00U;
    } else {
        GPIOA_ODR = 0x0FU; /* full throttle hold */
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00003333UL; /* PA0..PA3 ESC PWM */
    GPIOA_ODR = 0U;
    tim2_init_irq(71U, 14U); /* 15 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex279: Quadcopter ESC 4-Motor Arming & Throttle Ramp (TIM2+IRFZ44N+RL)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a

R0 v0 f0 10k
C0 f0 0 10n
R1 v1 f1 10k
C1 f1 0 10n
R2 v2 f2 10k
C2 f2 0 10n
R3 v3 f3 10k
C3 f3 0 10n

* Representative IRFZ44N ESC phase driver w/ RL motor winding & D_FW flyback
Vbus v_12 0 DC 12
Bg0 g0 0 V = (v(v0) > 1.65) ? 10.0 : 0.0
Rm0 v_12 n0 12
Lm0 n0 d_m0 100u
Df0 d_m0 v_12 D_FW
Mm0 d_m0 g0 0 0 IRFZ44N

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(f0) v(f1) v(f2) v(f3)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        f0, f1, f2, f3 = ys
        low_init = all(val_at(t, f, 20e-6) < 0.2 for f in ys)
        high_end = [val_at(t, f, 750e-6) for f in ys]
        ok = low_init and all(v > 1.8 for v in high_end)
        return ok, f"InitLow={low_init}, End={high_end[0]:.2f}/{high_end[1]:.2f}/{high_end[2]:.2f}/{high_end[3]:.2f}V"

    return build_and_run(279, SUITE, "quad_esc_ramp", "Quadcopter ESC 4-Motor (TIM2+IRFZ44N)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 280: Drone battery-low RTL failsafe (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex280() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_vbat_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vb = adc1_dma_sample(0U, &g_vbat_raw);
    if (vb < 2295U) { /* < 1.85V scaled (11.1V 3S/4S low threshold) */
        GPIOA_ODR = (1UL << 0);
    } else {
        GPIOA_ODR = (1UL << 1);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=RTL_TRIG, PA1=MISSION_OK (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex280: Drone Battery-Low RTL Failsafe Trigger (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_rtl d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_rtl d_ok] [v_rtl v_ok] d2a
R0 v_rtl 0 100k
R1 v_ok 0 100k

V33 v_3v3 0 DC 3.3
Vbat v_bat 0 PWL(0 2.5 220u 2.5 250u 1.65 550u 1.65)
Cbat v_bat 0 100p
Dch v_bat v_3v3 D_SCH

* 2N2222 NPN RTL beacon driver stage
Rb_rtl v_rtl b_rtl 10k
Rc_rtl v_3v3 c_rtl 1k
Qrtl c_rtl b_rtl 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_bat] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 550u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_bat) v(v_rtl) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_rtl, v_ok = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_rtl, 120e-6) < 0.2)
        post = (val_at(t, v_rtl, 420e-6) > 3.0) and (val_at(t, v_ok, 420e-6) < 0.2)
        return pre and post, f"PreOK={pre}, PostRTL={post}"

    return build_and_run(280, SUITE, "drone_bat_rtl", "Drone RTL (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 281: Gimbal pitch stabilizer closed-loop servo (TIM2+DMA1+IRFZ44N+RL+D_FW)
# ---------------------------------------------------------------------------
def ex281() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_imu_raw;
static volatile uint32_t g_phase = 0U;
static volatile uint32_t g_duty = 2U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_phase == 0U) {
        uint32_t imu = adc1_dma_sample(0U, &g_imu_raw);
        g_duty = 1U + (imu >> 9); /* 1..7 out of 8 */
        if (g_duty > 7U) g_duty = 7U;
    }
    GPIOA_ODR = (g_phase < g_duty) ? 1U : 0U;
    g_phase = (g_phase + 1U) & 7U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=SERVO_PWM */
    adc1_dma_init();
    tim2_init_irq(71U, 9U); /* 10 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex281: Gimbal Pitch Stabilizer Closed-Loop Servo (TIM2+DMA1+IRFZ44N+RL)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_srv] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_srv] [v_srv] d2a
Rlp v_srv v_cmd 10k
Clp v_cmd 0 10n

* Gimbal actuator IRFZ44N low-side VDMOS + R-L coil + D_FW flyback
Vbus v_12 0 DC 12
Bg g_srv 0 V = (v(v_srv) > 1.65) ? 10.0 : 0.0
Ract v_12 n_act 12
Lact n_act d_act 150u
Df d_act v_12 D_FW
Mact d_act g_srv 0 0 IRFZ44N

Vimu v_imu 0 PWL(0 0.6 350u 0.6 370u 2.8 800u 2.8)

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_imu] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 800u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_imu) v(v_cmd)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_cmd = ys
        low_cmd = avg_in(t, v_cmd, 180e-6, 330e-6)
        hi_cmd = avg_in(t, v_cmd, 580e-6, 780e-6)
        ok = (hi_cmd > low_cmd + 0.6) and (low_cmd > 0.1)
        return ok, f"LowCmd={low_cmd:.2f}V, HighCmd={hi_cmd:.2f}V"

    return build_and_run(281, SUITE, "gimbal_pitch", "Gimbal Pitch (TIM2+DMA1+IRFZ44N)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 282: Robotic gripper force-feedback pinch limiter (EXTI0+DMA1+VSWITCH+RL)
# ---------------------------------------------------------------------------
def ex282() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint16_t g_fsr_raw;
static volatile uint32_t g_latched = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = (1UL << 0);
    g_latched = 1U;
    GPIOA_ODR = (1UL << 2); /* immediate hardware fault cutoff */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t fsr = adc1_dma_sample(0U, &g_fsr_raw);
    if (fsr > 2730U) {
        g_latched = 1U;
    }
    GPIOA_ODR = g_latched ? (1UL << 2) : (1UL << 1);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA + AFIO */
    /* PA0=FORCE_FAULT (EXTI0 in), PA1=CLOSE_EN (out), PA2=LIMIT_HIT (out) */
    GPIOA_CRL = 0x00000334UL;
    EXTI_RTSR = (1UL << 0);
    EXTI_IMR  = (1UL << 0);
    NVIC_ISER0 = (1UL << 6); /* EXTI0 IRQ 6 */
    adc1_dma_init();
    GPIOA_ODR = (1UL << 1);
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex282: Robotic Gripper Force-Feedback Pinch Limiter (EXTI0+DMA1+VSWITCH+RL)
{_SPICE_VSW}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_flt] [d_en d_lim] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_in [v_flt] [d_flt] a2d
a_out [d_en d_lim] [v_en v_lim] d2a
R0 v_en 0 100k
R1 v_lim 0 100k

* Fixed VSWITCH motor cutoff + R-L gripper coil + D_FW flyback
Vmot v_mot 0 DC 3.3
S1 v_mot v_act v_en 0 sw1
Ract v_act n_act 100
Lact n_act 0 50u
Df_g 0 v_act D_FW

Vfsr v_fsr 0 PWL(0 0.2 280u 2.8 500u 2.8)
Bflt v_flt 0 V = (v(v_fsr) > 2.2) ? 3.3 : 0.0

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_fsr] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_fsr) v(v_act) v(v_lim)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_act, v_lim = ys
        pre = (val_at(t, v_act, 100e-6) > 3.0) and (val_at(t, v_lim, 100e-6) < 0.2)
        post = (val_at(t, v_act, 400e-6) < 0.2) and (val_at(t, v_lim, 400e-6) > 3.0)
        return pre and post, f"PreClose={pre}, PostLimit={post}"

    return build_and_run(282, SUITE, "gripper_fsr_limit", "Gripper Pinch Limiter (EXTI0+DMA1+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 283: Autonomous rover cliff/drop-off IR E-stop (EXTI0+DMA1+IRFZ44N+D_FW)
# ---------------------------------------------------------------------------
def ex283() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static volatile uint16_t g_ir_raw;
static volatile uint32_t g_estop = 0U;

void EXTI0_IRQHandler(void) {
    EXTI_PR = (1UL << 0);
    g_estop = 1U;
    GPIOA_ODR = (1UL << 2); /* immediate latched E-stop */
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t ir = adc1_dma_sample(0U, &g_ir_raw);
    if (ir < 993U) {
        g_estop = 1U;
    }
    GPIOA_ODR = g_estop ? (1UL << 2) : (1UL << 1);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA + AFIO */
    /* PA0=CLIFF_INT (EXTI0 in), PA1=DRIVE_EN (out), PA2=E_STOP (out) */
    GPIOA_CRL = 0x00000334UL;
    EXTI_FTSR = (1UL << 0);
    EXTI_IMR  = (1UL << 0);
    NVIC_ISER0 = (1UL << 6); /* EXTI0 IRQ 6 */
    adc1_dma_init();
    GPIOA_ODR = (1UL << 1);
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex283: Autonomous Rover Cliff/Drop-Off Emergency Stop (EXTI0+DMA1+IRFZ44N)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_clf] [d_drv d_es] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_in [v_clf] [d_clf] a2d
a_out [d_drv d_es] [v_drv v_es] d2a
R0 v_drv 0 100k
R1 v_es 0 100k

* IRFZ44N rover drive-enable stage w/ R-L coil & D_FW flyback
Vbus v_12 0 DC 12
Bg g_d 0 V = (v(v_drv) > 1.65) ? 10.0 : 0.0
Rdrv v_12 n_d 12
Ldrv n_d d_mot 150u
Df_d d_mot v_12 D_FW
Mdrv d_mot g_d 0 0 IRFZ44N

* Floor=2.6V, drop-off cliff=0.2V at 200u, recovers at 350u (latch must hold)
Vir v_ir 0 PWL(0 2.6 190u 2.6 200u 0.2 340u 0.2 350u 2.6 500u 2.6)
Bclf v_clf 0 V = (v(v_ir) < 0.8) ? 0.0 : 3.3

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_ir] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ir) v(v_drv) v(v_es)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_drv, v_es = ys
        pre = (val_at(t, v_drv, 100e-6) > 3.0) and (val_at(t, v_es, 100e-6) < 0.2)
        cliff = (val_at(t, v_drv, 280e-6) < 0.2) and (val_at(t, v_es, 280e-6) > 3.0)
        latched = (val_at(t, v_drv, 450e-6) < 0.2) and (val_at(t, v_es, 450e-6) > 3.0)
        return pre and cliff and latched, f"Pre={pre}, Cliff={cliff}, Latched={latched}"

    return build_and_run(283, SUITE, "rover_cliff_estop", "Rover Cliff E-Stop (EXTI0+IRFZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 284: Solar-tracker dual-LDR (vioarm_adc0 East vs vioarm_adc1 West) pan actuator
# ---------------------------------------------------------------------------
def ex284() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_ldr[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t e = adc1_dma_sample(0U, &g_ldr[0]);
    uint32_t w = adc1_dma_sample(1U, &g_ldr[1]);
    if (e > w + 250U) {
        GPIOA_ODR = (1UL << 0);
    } else if (w > e + 250U) {
        GPIOA_ODR = (1UL << 1);
    } else {
        GPIOA_ODR = 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=PAN_EAST, PA1=PAN_WEST (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex284: Solar-Tracker Dual-LDR Pan Actuator (TIM2+DMA1+IRFZ44N+D_SCH)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_e d_w] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_e d_w] [v_pe v_pw] d2a
R0 v_pe 0 100k
R1 v_pw 0 100k

* Dual IRFZ44N VDMOS pan actuator drivers w/ R-L coils & D_FW flyback
Vbus v_12 0 DC 12
Bge g_e 0 V = (v(v_pe) > 1.65) ? 10.0 : 0.0
Bgw g_w 0 V = (v(v_pw) > 1.65) ? 10.0 : 0.0
Re v_12 n_e 12
Le n_e d_me 200u
Dfe d_me v_12 D_FW
Mpe d_me g_e 0 0 IRFZ44N

Rw v_12 n_w 12
Lw n_w d_mw 200u
Dfw d_mw v_12 D_FW
Mpw d_mw g_w 0 0 IRFZ44N

V33 v_3v3 0 DC 3.3
Ve v_e 0 PWL(0 2.6 190u 2.6 200u 1.6 390u 1.6 400u 0.9 600u 0.9)
Vw v_w 0 PWL(0 0.9 190u 0.9 200u 1.6 390u 1.6 400u 2.6 600u 2.6)
Dce v_e v_3v3 D_SCH
Dcw v_w v_3v3 D_SCH

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_e] v_m0 jit_adc0
a_adc1 [v_w] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_pe) v(v_pw)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_pe, v_pw = ys
        east = (val_at(t, v_pe, 120e-6) > 3.0) and (val_at(t, v_pw, 120e-6) < 0.2)
        bal = (val_at(t, v_pe, 310e-6) < 0.2) and (val_at(t, v_pw, 310e-6) < 0.2)
        west = (val_at(t, v_pe, 520e-6) < 0.2) and (val_at(t, v_pw, 520e-6) > 3.0)
        return east and bal and west, f"East={east}, Bal={bal}, West={west}"

    return build_and_run(284, SUITE, "solar_tracker_ldr", "Solar Tracker (TIM2+DMA1+IRFZ44N)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 285: Rocket/UAV barometric apogee drogue trigger (TIM2+DMA1+Q2N2222 squib+D_SCH)
# ---------------------------------------------------------------------------
def ex285() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_alt_raw;
static volatile uint32_t g_peak = 0U;
static volatile uint32_t g_fired = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t alt = adc1_dma_sample(0U, &g_alt_raw);
    if (alt > g_peak) {
        g_peak = alt;
    } else if (g_peak > 2000U && (alt + 250U) < g_peak) {
        g_fired = 1U;
    }
    GPIOA_ODR = g_fired;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=DROGUE_FIRE */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex285: Rocket/UAV Barometric Apogee Drogue Trigger (TIM2+DMA1+Q2N2222 squib)
{_SPICE_2N2222}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_drg] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drg] [v_drg] d2a
R0 v_drg 0 100k

* 2N2222 NPN squib/pyro igniter driver w/ R-L bridgewire & D_FW flyback
Vpyro v_12 0 DC 12
Rb_sq v_drg b_sq 220
Qsq c_sq b_sq 0 Q2N2222
Rsq v_12 n_sq 47
Lsq n_sq c_sq 100u
Df_sq c_sq v_12 D_FW

* Barometric altitude sensor w/ Schottky input clamp
Vvdd v_3v3 0 DC 3.3
Valt v_alt_src 0 PWL(0 0.2 250u 2.6 500u 1.2)
Rprot v_alt_src v_alt 100
Dch v_alt v_3v3 D_SCH
Dcl 0 v_alt D_SCH

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_alt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_alt) v(v_drg) v(c_sq)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_drg, c_sq = ys
        pre = (val_at(t, v_drg, 200e-6) < 0.2) and (val_at(t, c_sq, 200e-6) > 10.0)
        post = (val_at(t, v_drg, 420e-6) > 3.0) and (val_at(t, c_sq, 420e-6) < 1.5)
        return pre and post, f"AscentLow={pre}, PostApogeeFire={post}"

    return build_and_run(285, SUITE, "apogee_drogue", "Apogee Drogue (TIM2+DMA1+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 286: Parachute release w/ dual-arming safety pin (EXTI0+TIM2+Q2N2222 solenoid)
# ---------------------------------------------------------------------------
def ex286() -> ExampleResult:
    c_code = _stm32_head(exti0=True, tim2=True) + """
static void update_release(void) {
    uint32_t in = GPIOA_IDR & 0x03U;
    GPIOA_ODR = (in == 0x03U) ? (1UL << 2) : 0U;
}

void EXTI0_IRQHandler(void) {
    EXTI_PR = (1UL << 0);
    update_release();
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    update_release();
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 0); /* GPIOA + AFIO */
    /* PA0=ARM1 (EXTI0 in), PA1=ARM2 (in), PA2=RELEASE (out) */
    GPIOA_CRL = 0x00000344UL;
    EXTI_RTSR = (1UL << 0);
    EXTI_FTSR = (1UL << 0);
    EXTI_IMR  = (1UL << 0);
    NVIC_ISER0 = (1UL << 6); /* EXTI0 IRQ 6 */
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex286: Parachute Release w/ Dual-Arming Safety Pin (EXTI0+TIM2+Q2N2222)
{_SPICE_2N2222}
{_SPICE_DFW}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_a1 d_a2] [d_rel] null mcu

.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_in [v_a1 v_a2] [d_a1 d_a2] a2d
a_out [d_rel] [v_rel] d2a
R0 v_rel 0 100k

* 2N2222 NPN solenoid release driver w/ R-L coil & D_FW flyback
Vsol v_12 0 DC 12
Rb_sol v_rel b_sol 220
Qsol c_sol b_sol 0 Q2N2222
Rsol v_12 n_sol 47
Lsol n_sol c_sol 150u
Df_sol c_sol v_12 D_FW

* Neither (0-150u), ARM1 only (150-300u), BOTH (300-450u), ARM2 only (450-600u)
Va1 v_a1 0 PWL(0 0 140u 0 150u 3.3 440u 3.3 450u 0 600u 0)
Va2 v_a2 0 PWL(0 0 290u 0 300u 3.3 600u 3.3)

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_a1) v(v_a2) v(v_rel) v(c_sol)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_rel, c_sol = ys
        s0 = (val_at(t, v_rel, 80e-6) < 0.2) and (val_at(t, c_sol, 80e-6) > 10.0)
        s1 = (val_at(t, v_rel, 230e-6) < 0.2) and (val_at(t, c_sol, 230e-6) > 10.0)
        s2 = (val_at(t, v_rel, 380e-6) > 3.0) and (val_at(t, c_sol, 380e-6) < 1.5)
        s3 = (val_at(t, v_rel, 530e-6) < 0.2) and (val_at(t, c_sol, 530e-6) > 10.0)
        return s0 and s1 and s2 and s3, f"None={s0}, A1={s1}, Both={s2}, A2={s3}"

    return build_and_run(286, SUITE, "chute_dual_arm", "Parachute Release (EXTI0+2N2222)", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 287: Satellite reaction-wheel desaturation (TIM2+DMA1+IRFZ44N+D_FW+D_SCH)
# ---------------------------------------------------------------------------
def ex287() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_tach_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t tach = adc1_dma_sample(0U, &g_tach_raw);
    if (tach > 3102U) { /* > 2.5V saturation */
        GPIOA_ODR = (1UL << 1);
    } else {
        GPIOA_ODR = (1UL << 0);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=SPIN_EN, PA1=DESAT_MAG (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex287: Satellite Reaction-Wheel Spin-Up & Desaturation Monitor (TIM2+DMA1+IRFZ44N)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_sp d_ds] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_sp d_ds] [v_sp v_ds] d2a
R0 v_sp 0 100k
R1 v_ds 0 100k

* IRFZ44N VDMOS magnetorquer coil driver w/ R-L & D_FW flyback
Vbus v_12 0 DC 12
Bg_m g_m 0 V = (v(v_ds) > 1.65) ? 10.0 : 0.0
Rmtq v_12 n_m 24
Lmtq n_m d_m 200u
Df_m d_m v_12 D_FW
Mmtq d_m g_m 0 0 IRFZ44N

V33 v_3v3 0 DC 3.3
Vtach v_tach 0 PWL(0 0.5 300u 3.0 420u 3.0 550u 1.8)
Dch v_tach v_3v3 D_SCH

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_tach] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 550u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_tach) v(v_sp) v(v_ds)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_sp, v_ds = ys
        spin = (val_at(t, v_sp, 100e-6) > 3.0) and (val_at(t, v_ds, 100e-6) < 0.2)
        desat = (val_at(t, v_sp, 360e-6) < 0.2) and (val_at(t, v_ds, 360e-6) > 3.0)
        rec = (val_at(t, v_sp, 520e-6) > 3.0) and (val_at(t, v_ds, 520e-6) < 0.2)
        return spin and desat and rec, f"Spin={spin}, Desat={desat}, Recov={rec}"

    return build_and_run(287, SUITE, "sat_rw_desat", "Sat RW Desat (TIM2+DMA1+IRFZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 288: ATE automated resistor tolerance tester (TIM2+DMA1+VSWITCH+D_SCH)
# ---------------------------------------------------------------------------
def ex288() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_v_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_dma_sample(0U, &g_v_raw);
    /* 1k +/-5% divider with 1k ref @ 3.3V -> 1.608V..1.690V (1995..2098) */
    if (v >= 1995U && v <= 2098U) {
        GPIOA_ODR = (1UL << 0);
    } else {
        GPIOA_ODR = (1UL << 1);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=PASS, PA1=FAIL */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex288: ATE Automated Resistor Tolerance Tester (TIM2+DMA1+VSWITCH+D_SCH)
{_SPICE_VSW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
R0 v_pass 0 100k
R1 v_fail 0 100k

* Fixture: Vref=3.3V -> Rref=1k -> v_mid -> Rdut=1k (good), parallel 1k via VSWITCH at 250u
Vref v_ref 0 DC 3.3
Rref v_ref v_mid 1k
Rdut v_mid 0 1k
Dch v_mid v_ref D_SCH
Dcl 0 v_mid D_SCH

Vfault v_flt 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_mid v_bad v_flt 0 sw1
Rbad v_bad 0 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_mid] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mid) v(v_pass) v(v_fail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_pass, v_fail = ys
        good = (val_at(t, v_pass, 120e-6) > 3.0) and (val_at(t, v_fail, 120e-6) < 0.2)
        bad = (val_at(t, v_pass, 400e-6) < 0.2) and (val_at(t, v_fail, 400e-6) > 3.0)
        return good and bad, f"Good1kPass={good}, Bad500R_Fail={bad}"

    return build_and_run(288, SUITE, "ate_res_tol", "ATE Resistor 1k (TIM2+DMA1+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 289: ATE capacitor RC time-constant checker (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex289() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_cap_raw;
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick >= 5U) { /* 200 us (~2*tau for 10k * 10n) */
        uint32_t vc = adc1_dma_sample(0U, &g_cap_raw);
        if (vc > 1000U && vc < 3950U) {
            GPIOA_ODR = (1UL << 0) | (1UL << 1);
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=CHG_DRV, PA1=CAP_PASS (50 MHz PP) */
    adc1_dma_init();
    GPIOA_ODR = (1UL << 0); /* charge RC immediately */
    tim2_init_irq(71U, 39U); /* 40 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex289: ATE Capacitor RC Time-Constant Value Checker (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_chg d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_chg d_pass] [v_chg v_pass] d2a
R1 v_pass 0 100k

V33 v_3v3 0 DC 3.3
Rrc v_chg v_cap 10k
Crc v_cap 0 10n
Dch v_cap v_3v3 D_SCH

* 2N2222 NPN pass-indicator driver stage
Rb_p v_pass b_p 10k
Rc_p v_3v3 c_p 1k
Qp c_p b_p 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_cap] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_cap) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_cap, v_pass = ys
        cap_mid = val_at(t, v_cap, 200e-6)
        ok = (cap_mid > 0.5) and (val_at(t, v_pass, 550e-6) > 3.0)
        return ok, f"Vcap@200u={cap_mid:.2f}V, Pass={val_at(t, v_pass, 550e-6):.2f}V"

    return build_and_run(289, SUITE, "ate_cap_rc", "ATE Cap RC (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 290: ATE diode forward-voltage (Vf) & polarity tester (TIM2+DMA1+VSWITCH+D_SCH)
# ---------------------------------------------------------------------------
def ex290() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_vf_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vf = adc1_dma_sample(0U, &g_vf_raw);
    /* Si diode Vf ~0.55..0.85V (682..1055) */
    if (vf >= 600U && vf <= 1200U) {
        GPIOA_ODR = (1UL << 0);
    } else {
        GPIOA_ODR = (1UL << 1);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=VF_PASS, PA1=VF_FAIL */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex290: ATE Diode Forward-Voltage (Vf) & Polarity Tester (TIM2+DMA1+VSWITCH)
{_SPICE_VSW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_pass d_fail] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass d_fail] [v_pass v_fail] d2a
R0 v_pass 0 100k
R1 v_fail 0 100k

Vsrc v_src 0 DC 3.3
Rlim v_src v_d 1k
.model dsi D(Is=1e-14 N=1.05 Rs=0.5)
D1 v_d 0 dsi
Dch v_d v_src D_SCH

* Inject open/reversed fault via fixed VSWITCH (pull v_d to 3.3V) at 250u
Vflt v_flt 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_src v_d v_flt 0 sw1

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_d] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d) v(v_pass) v(v_fail)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d, v_pass, v_fail = ys
        vf_ok = 0.45 < val_at(t, v_d, 100e-6) < 0.90
        good = (val_at(t, v_pass, 120e-6) > 3.0) and (val_at(t, v_fail, 120e-6) < 0.2)
        bad = (val_at(t, v_pass, 400e-6) < 0.2) and (val_at(t, v_fail, 400e-6) > 3.0)
        return vf_ok and good and bad, f"Vf={val_at(t, v_d, 100e-6):.2f}V, Pass={good}, FaultFail={bad}"

    return build_and_run(290, SUITE, "ate_diode_vf", "ATE Diode Vf (TIM2+DMA1+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 291: ATE Zener breakdown voltage verifier (TIM2+DMA1+Zener+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex291() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_raw;
static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_vz_lo = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick == 1U) {
        DAC_DHR12R1 = 1000U; /* ~0.80V below Zener knee */
    } else if (g_tick == 2U) {
        g_vz_lo = adc1_dma_sample(0U, &g_adc_raw);
        DAC_DHR12R1 = 3850U; /* ~3.10V above Zener knee */
    } else {
        uint32_t vz = adc1_dma_sample(0U, &g_adc_raw);
        /* Expect 2.0V Zener clamp in [1.7V, 2.3V] => [2110, 2855] */
        if (vz >= 2110U && vz <= 2855U && vz > g_vz_lo) {
            GPIOA_ODR = 1U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=ZENER_OK (50 MHz PP) */
    adc1_dma_init();
    dac_init_dual_hw();
    tim2_init_irq(71U, 49U); /* 50 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex291: ATE Zener Breakdown Voltage Verifier (TIM2+DMA1+Zener+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
V33 v_3v3 0 DC 3.3
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_dac0 jit_dac0

Rz v_dac0 v_z 1k
.model dzen D(Is=1e-9 N=1.1 Rs=0.5 BV=2.0 IBV=1m)
Dz 0 v_z dzen
Dch v_z v_3v3 D_SCH
Cfilt v_z 0 220p

* 2N2222 NPN pass-indicator driver stage
Rb_ok v_ok b_ok 10k
Rc_ok v_3v3 c_ok 1k
Qok c_ok b_ok 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_z] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_dac0) v(v_z) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_z, v_ok = ys
        vz_hi = val_at(t, v_z, 400e-6)
        ok = (1.7 < vz_hi < 2.3) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"Vz={vz_hi:.2f}V, OK={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(291, SUITE, "ate_zener_bv", "ATE Zener BV (TIM2+DMA1+Zener+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 292: ATE op-amp gain & offset production tester (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex292() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_raw;
static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_y1 = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick == 1U) {
        /* Point 1: Vin=0.5V -> expected Vout=1.05V (G=2, Vos=0.05) */
        DAC_DHR12R1 = 620U;
    } else if (g_tick == 2U) {
        g_y1 = adc1_dma_sample(0U, &g_adc_raw);
        /* Point 2: Vin=1.0V -> expected Vout=2.05V */
        DAC_DHR12R1 = 1241U;
    } else if (g_tick == 3U) {
        uint32_t y2 = adc1_dma_sample(0U, &g_adc_raw);
        uint32_t dy = (y2 > g_y1) ? (y2 - g_y1) : 0U;
        /* Expected dy ~ 1241 counts (+/- 15%) */
        if (dy >= 1050U && dy <= 1450U) {
            GPIOA_ODR = 1U;
        }
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=OPAMP_PASS (50 MHz PP) */
    adc1_dma_init();
    dac_init_dual_hw();
    tim2_init_irq(71U, 49U); /* 50 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex292: ATE Op-Amp Gain & Offset Production Tester (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
R0 v_pass 0 100k

Vref0 v_zero 0 DC 0
V33 v_3v3 0 DC 3.3
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_in jit_dac0

Bamp v_out 0 V = min(3.3, max(0, 2.0 * v(v_in) + 0.05))
Rfilt v_out v_adc 100
Cfilt v_adc 0 470p
Dch v_adc v_3v3 D_SCH
Dcl 0 v_adc D_SCH

* 2N2222 NPN pass-indicator driver stage
Rb_p v_pass b_p 10k
Rc_p v_3v3 c_p 1k
Qp c_p b_p 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_adc] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_out) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_out, v_pass = ys
        vo_hi = val_at(t, v_out, 400e-6)
        ok = (1.85 < vo_hi < 2.25) and (val_at(t, v_pass, 450e-6) > 3.0)
        return ok, f"Vout2={vo_hi:.2f}V, Pass={val_at(t, v_pass, 450e-6):.2f}V"

    return build_and_run(292, SUITE, "ate_opamp_test", "ATE Op-Amp Test (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 293: ATE LDO line-regulation & dropout verifier (TIM2+DMA1+IRFZ44N+D_SCH)
# ---------------------------------------------------------------------------
def ex293() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_ldo_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t v = adc1_dma_sample(0U, &g_ldo_raw);
    /* 1/2 divider: 3.3V -> 1.65V (2048); OK if > 1.50V (1861) */
    GPIOA_ODR = (v > 1861U) ? (1UL << 0) : (1UL << 1);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=REG_OK, PA1=DROPOUT (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex293: ATE LDO Line-Regulation & Dropout Verifier (TIM2+DMA1+IRFZ44N+D_SCH)
{_SPICE_IRFZ44N}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ok d_do] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok d_do] [v_ok v_do] d2a
R0 v_ok 0 100k
R1 v_do 0 100k

V33 v_3v3 0 DC 3.3
Vin v_in 0 PWL(0 4.5 220u 4.5 280u 2.8 500u 2.8)
Bldo v_ldo 0 V = min(3.3, max(0, v(v_in) - 0.3))
Rdiv1 v_ldo v_sns 10k
Rdiv2 v_sns 0 10k
Cdiv v_sns 0 100p
Dch v_sns v_3v3 D_SCH

* IRFZ44N active load switch gated by REG_OK
Bg_ld g_ld 0 V = (v(v_ok) > 1.65) ? 10.0 : 0.0
Rld v_ldo d_ld 33
Mld d_ld g_ld 0 0 IRFZ44N

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_sns] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_ldo) v(v_ok) v(v_do)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ok, v_do = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_do, 120e-6) < 0.2)
        drop = (val_at(t, v_ok, 420e-6) < 0.2) and (val_at(t, v_do, 420e-6) > 3.0)
        return pre and drop, f"RegOK={pre}, DropoutFlag={drop}"

    return build_and_run(293, SUITE, "ate_ldo_drop", "ATE LDO Dropout (TIM2+DMA1+IRFZ44N+D_SCH)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 294: ATE logic-gate truth-table automated verifier (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex294() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_tt[2];
static volatile uint32_t g_step = 0U;
static volatile uint32_t g_pass = 1U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    if (g_step < 8U) {
        uint32_t vec = g_step >> 1;
        uint32_t a = vec & 1U;
        uint32_t b = (vec >> 1) & 1U;
        if ((g_step & 1U) == 0U) {
            GPIOA_ODR = (a << 0) | (b << 1);
        } else {
            uint32_t and_hi = (adc1_dma_sample(0U, &g_tt[0]) > 2000U) ? 1U : 0U;
            uint32_t xor_hi = (adc1_dma_sample(1U, &g_tt[1]) > 2000U) ? 1U : 0U;
            if (and_hi != (a & b) || xor_hi != (a ^ b)) {
                g_pass = 0U;
            }
        }
        g_step++;
    } else {
        GPIOA_ODR = g_pass ? (1UL << 2) : 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL; /* PA0=A, PA1=B, PA2=TT_PASS (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 39U); /* 40 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex294: ATE Logic-Gate Truth-Table Verifier (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_a d_b d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_a d_b d_pass] [v_a v_b v_pass] d2a
R0 v_pass 0 100k

V33 v_3v3 0 DC 3.3
Band v_and 0 V = 3.3 * u(v(v_a) - 1.65) * u(v(v_b) - 1.65)
Bxor v_xor 0 V = 3.3 * abs(u(v(v_a) - 1.65) - u(v(v_b) - 1.65))
Dand v_and v_3v3 D_SCH
Dxor v_xor v_3v3 D_SCH

* 2N2222 NPN pass-indicator driver stage
Rb_p v_pass b_p 10k
Rc_p v_3v3 c_p 1k
Qp c_p b_p 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_and] v_m0 jit_adc0
a_adc1 [v_xor] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_and) v(v_xor) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, _, v_pass = ys
        ok = val_at(t, v_pass, 450e-6) > 3.0
        return ok, f"TT_Pass={val_at(t, v_pass, 450e-6):.2f}V"

    return build_and_run(294, SUITE, "ate_logic_tt", "ATE Logic TT (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 295: ATE cable continuity & short-circuit tester (TIM2+DMA1+VSWITCH+D_SCH)
# ---------------------------------------------------------------------------
def ex295() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_w[2];

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t w1 = adc1_dma_sample(0U, &g_w[0]);
    uint32_t w2 = adc1_dma_sample(1U, &g_w[1]);
    if (w1 > 2800U && w2 < 500U) {
        GPIOA_ODR = (1UL << 0) | (1UL << 1);
    } else {
        GPIOA_ODR = (1UL << 0) | (1UL << 2);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000333UL; /* PA0=DRV, PA1=CONT_OK, PA2=FAULT */
    adc1_dma_init();
    GPIOA_ODR = (1UL << 0);
    tim2_init_irq(71U, 19U); /* 20 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex295: ATE Cable Continuity & Short-Circuit Tester (TIM2+DMA1+VSWITCH+D_SCH)
{_SPICE_VSW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_drv d_ok d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_drv d_ok d_flt] [v_drv v_ok v_flt] d2a
R0 v_ok 0 100k
R1 v_flt 0 100k

* Wire 1 continuity, Wire 2 nominal low (shorted to Wire 1 via VSWITCH at 250u)
Vvdd v_3v3 0 DC 3.3
Rw1 v_drv v_w1 10
Rpd1 v_w1 0 10k
Rpd2 v_w2 0 10k
Dch1 v_w1 v_3v3 D_SCH
Dch2 v_w2 v_3v3 D_SCH

Vsh v_sh 0 PWL(0 0 240u 0 250u 3.3 500u 3.3)
S1 v_w1 v_w2 v_sh 0 sw1

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
a_adc0 [v_w1] v_m0 jit_adc0
a_adc1 [v_w2] v_m1 jit_adc1
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_w2) v(v_ok) v(v_flt)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_ok, v_flt = ys
        pre = (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_flt, 120e-6) < 0.2)
        shorted = (val_at(t, v_ok, 400e-6) < 0.2) and (val_at(t, v_flt, 400e-6) > 3.0)
        return pre and shorted, f"ContOK={pre}, ShortDetected={shorted}"

    return build_and_run(295, SUITE, "ate_cable_test", "ATE 3-Wire Cable (TIM2+DMA1+VSW)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 296: ATE current-sink electronic load (TIM2+DMA1+IRFZ44N VDMOS+Rshunt)
# ---------------------------------------------------------------------------
def ex296() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_vs_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vs = adc1_dma_sample(0U, &g_vs_raw);
    if (vs >= 1650U && vs <= 2100U) {
        GPIOA_ODR = 1U;
    } else {
        GPIOA_ODR = 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=TRACK_OK */
    adc1_dma_init();
    dac_init_dual_hw();
    /* Iset = 1.5V (1861) -> IRFZ44N regulates Ishunt = 150mA across Rshunt=10 ohm */
    DAC_DHR12R1 = 1861U;
    tim2_init_irq(71U, 24U); /* 25 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex296: ATE Current-Sink Electronic Load (TIM2+DMA1+IRFZ44N+Rshunt)
{_SPICE_IRFZ44N}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_iset jit_dac0

* Real IRFZ44N VDMOS electronic load sinking 150 mA through 10 ohm shunt
Vdut v_dut 0 DC 12
Bg_err g_el 0 V = min(12.0, max(0.0, 200.0 * (v(v_iset) - v(v_shunt))))
Meload v_dut g_el v_shunt v_shunt IRFZ44N
Rshunt v_shunt 0 10

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_shunt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_iset) v(v_shunt) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_iset, v_shunt, v_ok = ys
        vs = val_at(t, v_shunt, 400e-6)
        ok = (1.35 < vs < 1.65) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"Iset={val_at(t, v_iset, 400e-6):.2f}V, Vshunt={vs:.2f}V, OK={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(296, SUITE, "ate_eload_sink", "ATE E-Load (TIM2+DMA1+IRFZ44N)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 297: ATE frequency-response 2-tone filter checker (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex297() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_adc_raw;
static volatile uint32_t g_tick = 0U;
static volatile uint32_t g_v_lo = 0U;
static volatile uint32_t g_v_hi_max = 0U;
static volatile uint32_t g_v_hi_min = 4095U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    uint32_t v = adc1_dma_sample(0U, &g_adc_raw);
    if (g_tick <= 10U) {
        /* Low-freq in-band check (0..130u) */
        g_v_lo = v;
    } else if (g_tick >= 25U && g_tick <= 39U) {
        /* High-freq stopband (325..507u, non-aliasing 13 us sampling vs 20 us period) */
        if (v > g_v_hi_max) g_v_hi_max = v;
        if (v < g_v_hi_min) g_v_hi_min = v;
    }
    if (g_tick >= 39U && g_v_lo > 1500U && (g_v_hi_max - g_v_hi_min) < 1200U) {
        GPIOA_ODR = 1U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=FLT_PASS (50 MHz PP) */
    adc1_dma_init();
    tim2_init_irq(71U, 12U); /* 13 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex297: ATE Frequency-Response 2-Tone Filter Checker (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_pass] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_pass] [v_pass] d2a
R0 v_pass 0 100k

* DC+in-band 1.65V -> switch to 1.65 + 1.0*sin(2*pi*50k*t)
V33 v_3v3 0 DC 3.3
Bin v_in 0 V = (time < 200u) ? 1.65 : (1.65 + 1.0 * sin(2 * 3.14159 * 50000 * time))
R1 v_in v_flt 10k
C1 v_flt 0 2.2n
Dch v_flt v_3v3 D_SCH
Dcl 0 v_flt D_SCH

* 2N2222 NPN pass-indicator driver stage
Rb_p v_pass b_p 10k
Rc_p v_3v3 c_p 1k
Qp c_p b_p 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
a_adc0 [v_flt] v_m0 jit_adc0
Rm0 v_m0 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_in) v(v_flt) v(v_pass)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_flt, v_pass = ys
        ptp_hf = ptp_in(t, v_flt, 350e-6, 550e-6)
        ok = (ptp_hf < 1.0) and (val_at(t, v_pass, 550e-6) > 3.0)
        return ok, f"HF_Ptp={ptp_hf:.2f}V, Pass={val_at(t, v_pass, 550e-6):.2f}V"

    return build_and_run(297, SUITE, "ate_2tone_filter", "ATE 2-Tone Filter (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 298: ATE brownout-reset threshold sweep verifier (TIM2+DMA1+VSW+D_SCH+BOR)
# ---------------------------------------------------------------------------
def ex298() -> ExampleResult:
    c_code = _stm32_head(tim2=True, pll=False) + """
static volatile uint16_t g_vdd_raw;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    uint32_t vsns = adc1_dma_sample(0U, &g_vdd_raw);
    GPIOA_ODR = (vsns > 1500U) ? 0x02U : 0x00U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000033UL; /* PA0=BOOT_PULSE, PA1=ALIVE (50 MHz PP) */
    adc1_dma_init();

    /* Emit observable boot pulse for BOR verification */
    GPIOA_ODR = 0x03U;
    for (volatile uint32_t i = 0U; i < 20U; i++) { __asm__ volatile("nop"); }
    GPIOA_ODR = 0x02U;

    tim2_init_irq(7U, 19U); /* 20 us @ 8 MHz HSI (fast BOR recovery) */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex298: ATE Brownout-Reset Threshold Sweep Verifier (TIM2+DMA1+VSW+D_SCH+BOR)
{_SPICE_VSW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_p d_a] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_p d_a] [v_p v_a] d2a
R0 v_p 0 100k
R1 v_a 0 100k

V33 v_3v3 0 DC 3.3
Vvdd v_vdd 0 PWL(0 3.3 180u 3.3 220u 1.2 320u 1.2 360u 3.3 600u 3.3)
Rdiv1 v_vdd v_vsns 10k
Rdiv2 v_vsns 0 10k
Dch v_vsns v_3v3 D_SCH

* VSWITCH power-good load switch gated by ALIVE
Spg v_vdd v_pg v_a 0 sw1
Rpg v_pg 0 1k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_vdd viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_vsns] v_m0 jit_adc0
a_vdd [v_vdd] v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 600u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_vdd) v(v_p) v(v_a)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        _, v_p, v_a = ys
        edges = _rising_edges(t, v_p, 1.65, 0.0, 580e-6)
        alive_pre = val_at(t, v_a, 140e-6) > 3.0
        alive_post = val_at(t, v_a, 540e-6) > 3.0
        ok = (edges >= 2) and alive_pre and alive_post
        return ok, f"BootPulses={edges}, AlivePre={alive_pre}, AlivePost={alive_post}"

    return build_and_run(298, SUITE, "ate_bor_sweep", "ATE BOR Sweep (TIM2+DMA1+VSW+D_SCH)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 299: ATE dual-DAC + quad-ADC loopback board self-test (TIM2+DMA1+D_SCH+2N2222)
# ---------------------------------------------------------------------------
def ex299() -> ExampleResult:
    c_code = _stm32_head(tim2=True) + """
static volatile uint16_t g_bist[4];
static volatile uint32_t g_tick = 0U;

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    g_tick++;
    if (g_tick == 1U) {
        DAC_DHR12R1 = 2482U; /* ~2.00V */
        DAC_DHR12R2 = 1489U; /* ~1.20V */
    } else {
        uint32_t a0 = adc1_dma_sample(0U, &g_bist[0]); /* ~2482 */
        uint32_t a1 = adc1_dma_sample(1U, &g_bist[1]); /* ~1241 */
        uint32_t a2 = adc1_dma_sample(2U, &g_bist[2]); /* ~1489 */
        uint32_t a3 = adc1_dma_sample(3U, &g_bist[3]); /* ~744 */
        uint32_t ok = (a0 > 2200U && a0 < 2750U) &&
                      (a1 > 1050U && a1 < 1450U) &&
                      (a2 > 1300U && a2 < 1700U) &&
                      (a3 > 600U && a3 < 900U);
        GPIOA_ODR = ok ? 1U : 0U;
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000003UL; /* PA0=BIST_PASS (50 MHz PP) */
    adc1_dma_init();
    dac_init_dual_hw();
    tim2_init_irq(71U, 49U); /* 50 us @ 72 MHz */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex299: ATE Dual-DAC + Quad-ADC Loopback Self-Test (TIM2+DMA1+D_SCH+2N2222)
{_SPICE_DSCH}
{_SPICE_2N2222}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ok] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_ok] [v_ok] d2a
R0 v_ok 0 100k

Vref0 v_zero 0 DC 0
V33 v_3v3 0 DC 3.3
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
.model jit_dac1 viospice_jit(jit_id="vioarm_dac1")
a_dac0 [v_zero] v_d0 jit_dac0
a_dac1 [v_zero] v_d1 jit_dac1

R0a v_d0 v_d0h 10k
R0b v_d0h 0 10k
C0b v_d0h 0 100p
D0h v_d0h v_3v3 D_SCH

R1a v_d1 v_d1h 10k
R1b v_d1h 0 10k
C1b v_d1h 0 100p
D1h v_d1h v_3v3 D_SCH

* 2N2222 NPN BIST-pass indicator driver
Rb_ok v_ok b_ok 10k
Rc_ok v_3v3 c_ok 1k
Qok c_ok b_ok 0 Q2N2222

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
a_adc0 [v_d0] v_m0 jit_adc0
a_adc1 [v_d0h] v_m1 jit_adc1
a_adc2 [v_d1] v_m2 jit_adc2
a_adc3 [v_d1h] v_m3 jit_adc3
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg

.tran 2u 500u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_d0) v(v_d1) v(v_ok)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_d0, v_d1, v_ok = ys
        ok = (1.8 < val_at(t, v_d0, 400e-6) < 2.2) and (1.0 < val_at(t, v_d1, 400e-6) < 1.4) and (val_at(t, v_ok, 450e-6) > 3.0)
        return ok, f"D0={val_at(t, v_d0, 400e-6):.2f}V, D1={val_at(t, v_d1, 400e-6):.2f}V, BIST={val_at(t, v_ok, 450e-6):.2f}V"

    return build_and_run(299, SUITE, "ate_bist_2d4a", "ATE BIST 2D4A (TIM2+DMA1+D_SCH+2N2222)", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 300: Grand Finale - Spacecraft EPS (TIM2+DMA1+IRFZ44N+D_FW+D_SCH+BOR+DAC)
# ---------------------------------------------------------------------------
def ex300() -> ExampleResult:
    c_code = _stm32_head(tim2=True, pll=False) + """
static volatile uint16_t g_rails[4];
static volatile uint32_t g_last_tlm = 0xFFFFU;

static void eps_step(void) {
    uint32_t solar = adc1_dma_sample(0U, &g_rails[0]);
    uint32_t bat   = adc1_dma_sample(1U, &g_rails[1]);
    uint32_t r3v3  = adc1_dma_sample(2U, &g_rails[2]);
    uint32_t r5v   = adc1_dma_sample(3U, &g_rails[3]);

    uint32_t mppt = (solar >= 1800U && solar <= 3100U) ? 1U : 0U;
    uint32_t shed = (bat < 2200U) ? 1U : 0U;
    uint32_t rails_ok = (r3v3 > 1800U && r5v > 2200U && !shed) ? 1U : 0U;

    uint32_t tlm = rails_ok ? 3000U : 1200U;
    if (tlm != g_last_tlm) {
        DAC_DHR12R1 = tlm;
        g_last_tlm = tlm;
    }
    GPIOA_ODR = (mppt << 0) | (shed << 1) | (rails_ok << 2);
}

void TIM2_IRQHandler(void) {
    TIM2_SR = 0U;
    eps_step();
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00003333UL; /* PA0=MPPT, PA1=LOAD_SHED, PA2=EPS_OK, PA3=BOOT_PULSE */
    adc1_dma_init();
    dac_init_dual_hw();

    /* Emit observable boot pulse for BOR verification */
    GPIOA_ODR = (1UL << 3);
    for (volatile uint32_t i = 0U; i < 20U; i++) { __asm__ volatile("nop"); }
    eps_step();

    tim2_init_irq(7U, 19U); /* 20 us @ 8 MHz HSI (fast BOR recovery) */
    for (;;) { __asm__ volatile("wfi"); }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex300: Grand Finale Spacecraft EPS (TIM2+DMA1+IRFZ44N+D_FW+D_SCH+BOR+DAC)
{_SPICE_IRFZ44N}
{_SPICE_DFW}
{_SPICE_DSCH}
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d_mppt d_shed d_ok d_bp] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=50n t_fall=50n)
a_out [d_mppt d_shed d_ok d_bp] [v_mppt v_shed v_ok v_bp] d2a
R0 v_mppt 0 100k
R1 v_shed 0 100k
R2 v_ok 0 100k
R3 v_bp 0 100k

* IRFZ44N payload bus load-shed switch (OFF when v_shed HIGH) w/ R-L & D_FW
Vbus v_12 0 DC 12
Bg_sh g_sh 0 V = (v(v_shed) > 1.65) ? 0.0 : 10.0
Rpl v_12 n_pl 12
Lpl n_pl d_pl 200u
Df_pl d_pl v_12 D_FW
Msh d_pl g_sh 0 0 IRFZ44N

* Solar array V (MPPT active + Schottky clamp), Battery V (sags at 440u), 3.3V & 5V/2 rails
V33 v_3v3 0 DC 3.3
Vsol v_sol 0 DC 2.1
Dsol v_sol v_3v3 D_SCH
Vbat v_bat 0 PWL(0 2.5 420u 2.5 440u 1.5 700u 1.5)
Vr33 v_r33 0 DC 2.0
Vr5v v_r5v 0 DC 2.5

* Hardware BOR dip & recovery
Vvdd v_vdd 0 PWL(0 3.3 180u 3.3 210u 1.2 280u 1.2 310u 3.3 700u 3.3)

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_tlm jit_dac0
Rtlm v_tlm 0 100k

.model jit_adc0 viospice_jit(jit_id="vioarm_adc0")
.model jit_adc1 viospice_jit(jit_id="vioarm_adc1")
.model jit_adc2 viospice_jit(jit_id="vioarm_adc2")
.model jit_adc3 viospice_jit(jit_id="vioarm_adc3")
.model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
a_adc0 [v_sol] v_m0 jit_adc0
a_adc1 [v_bat] v_m1 jit_adc1
a_adc2 [v_r33] v_m2 jit_adc2
a_adc3 [v_r5v] v_m3 jit_adc3
a_vdd  [v_vdd] v_vm jit_vdd
Rm0 v_m0 0 1Meg
Rm1 v_m1 0 1Meg
Rm2 v_m2 0 1Meg
Rm3 v_m3 0 1Meg
Rmv v_vm 0 1Meg

.tran 2u 700u 0 2u
.control
set wr_vecnames
run
wrdata {wave} v(v_mppt) v(v_shed) v(v_ok) v(v_bp) v(v_tlm) v(d_pl)
quit
.endc
.end
"""

    def verify(t: np.ndarray, ys: list[np.ndarray]) -> tuple[bool, str]:
        v_mppt, v_shed, v_ok, v_bp, v_tlm, d_pl = ys
        boots = _rising_edges(t, v_bp, 1.65, 0.0, 680e-6)
        nom = (val_at(t, v_mppt, 120e-6) > 3.0) and (val_at(t, v_ok, 120e-6) > 3.0) and (val_at(t, v_tlm, 120e-6) > 2.0) and (val_at(t, d_pl, 120e-6) < 1.0)
        sag = (val_at(t, v_shed, 600e-6) > 3.0) and (val_at(t, v_ok, 600e-6) < 0.2) and (val_at(t, v_tlm, 600e-6) < 1.5) and (val_at(t, d_pl, 600e-6) > 10.0)
        ok = (boots >= 2) and nom and sag
        return ok, f"Boots={boots}, NomOK={nom}, SagShed={sag}, Tlm={val_at(t, v_tlm, 120e-6):.2f}->{val_at(t, v_tlm, 600e-6):.2f}V"

    return build_and_run(300, SUITE, "spacecraft_eps_finale", "Spacecraft EPS Finale (TIM2+DMA1+IRFZ44N)", c_code, netlist, 6, verify)


ALL_RUNNERS = [
    ex276, ex277, ex278, ex279, ex280,
    ex281, ex282, ex283, ex284, ex285,
    ex286, ex287, ex288, ex289, ex290,
    ex291, ex292, ex293, ex294, ex295,
    ex296, ex297, ex298, ex299, ex300,
]

if __name__ == "__main__":
    results = run_suite(SUITE, ALL_RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
