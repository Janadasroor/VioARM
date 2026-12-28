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


# ---------------------------------------------------------------------------
# 226: UART-style 8N1 async serial bit-bang TX (PA0) frame verifier
# ---------------------------------------------------------------------------
def ex226() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

static void uart_tx_byte(uint8_t b) {
    /* START bit (0) */
    GPIOA_ODR = 0U;
    delay_loops(18U);
    /* 8 data bits LSB-first */
    for (uint32_t i = 0U; i < 8U; i++) {
        GPIOA_ODR = (b >> i) & 1U;
        delay_loops(18U);
    }
    /* STOP bit (1) */
    GPIOA_ODR = 1U;
    delay_loops(24U);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0 TX */
    GPIOA_ODR = 1U;           /* Idle high */
    delay_loops(24U);
    uart_tx_byte(0xA5U);      /* LSB-first: 1,0,1,0,0,1,0,1 */
    for (;;) {
        GPIOA_ODR = 1U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex226: UART 8N1 Async Serial Bit-Bang TX (0xA5)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_tx] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_tx] [v_tx] d2a
Rtx v_tx 0 100k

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

    return build_and_run(226, SUITE, "uart_tx_8n1", "UART 8N1 Bit-Bang TX Frame", c_code, netlist, 1, verify)


# ---------------------------------------------------------------------------
# 227: SPI Mode-0 master SCK/MOSI/CS burst generator (PA0..PA2)
# ---------------------------------------------------------------------------
def ex227() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000222UL; /* PA0=SCK, PA1=MOSI, PA2=CS */
    GPIOA_ODR = (1UL << 2);   /* CS idle high, SCK low */
    delay_loops(20U);

    uint8_t byte = 0xB2U;     /* 10110010 MSB-first */
    GPIOA_ODR = 0U;           /* CS low */
    delay_loops(10U);
    for (int32_t i = 7; i >= 0; i--) {
        uint32_t mosi = ((uint32_t)byte >> i) & 1U;
        GPIOA_ODR = (mosi << 1);            /* SCK=0, setup MOSI */
        delay_loops(10U);
        GPIOA_ODR = (mosi << 1) | 1U;       /* SCK=1, sample edge */
        delay_loops(10U);
    }
    GPIOA_ODR = (1UL << 2);   /* CS high, SCK low */
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex227: SPI Mode-0 Master SCK/MOSI/CS Burst (0xB2)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2"] delay=1n)
a_mcu null [d_sck d_mosi d_cs] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_sck d_mosi d_cs] [v_sck v_mosi v_cs] d2a
R0 v_sck 0 100k
R1 v_mosi 0 100k
R2 v_cs 0 100k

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

    return build_and_run(227, SUITE, "spi_mode0", "SPI Mode-0 Master Burst", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 228: I2C open-drain START/byte/STOP bus waveform generator (PA0 SCL, PA1 SDA)
# ---------------------------------------------------------------------------
def ex228() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

static void i2c_set(uint32_t scl, uint32_t sda) {
    GPIOA_ODR = (scl & 1U) | ((sda & 1U) << 1);
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=SCL, PA1=SDA */
    i2c_set(1U, 1U);          /* Idle high/high */
    delay_loops(18U);

    /* START: SDA drops while SCL is high */
    i2c_set(1U, 0U);
    delay_loops(12U);
    i2c_set(0U, 0U);
    delay_loops(10U);

    /* 8 data bits: 0x55 */
    uint8_t byte = 0x55U;
    for (int32_t i = 7; i >= 0; i--) {
        uint32_t bit = ((uint32_t)byte >> i) & 1U;
        i2c_set(0U, bit);
        delay_loops(8U);
        i2c_set(1U, bit);
        delay_loops(10U);
        i2c_set(0U, bit);
        delay_loops(6U);
    }

    /* STOP: SDA rises while SCL is high */
    i2c_set(0U, 0U);
    delay_loops(8U);
    i2c_set(1U, 0U);
    delay_loops(10U);
    i2c_set(1U, 1U);
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex228: I2C Open-Drain START/Byte/STOP Bus Generator
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_scl d_sda] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_scl d_sda] [v_scl_d v_sda_d] d2a

* Open-drain pull-up bus emulation via diodes + 4.7k pull-ups
Vdd v_vdd 0 DC 3.3
.model d_od D(Is=1e-9 N=1.05 Rs=1)
Rpu_scl v_vdd v_scl 4.7k
Rpu_sda v_vdd v_sda 4.7k
D_scl v_scl v_scl_d d_od
D_sda v_sda v_sda_d d_od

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

    return build_and_run(228, SUITE, "i2c_open_drain", "I2C Open-Drain START/Byte/STOP", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 229: 1-Wire reset pulse & presence-detect handshake (PA0/PA1)
# ---------------------------------------------------------------------------
def ex229() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000242UL; /* PA0=DQ_TX(out), PA1=PRES_IN(in), PA2=OK_FLAG(out) */
    GPIOA_ODR = 1U;           /* Idle high */
    delay_loops(20U);

    /* Master reset pulse low */
    GPIOA_ODR = 0U;
    delay_loops(45U);
    /* Release line high */
    GPIOA_ODR = 1U;

    /* Wait for slave presence pulse (PA1 low) */
    uint32_t saw_pres = 0U;
    for (uint32_t i = 0U; i < 800U; i++) {
        if ((GPIOA_IDR & (1UL << 1)) == 0U) {
            saw_pres = 1U;
            break;
        }
    }
    GPIOA_ODR = 1U | (saw_pres << 2);
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex229: 1-Wire Reset Pulse & Presence-Detect Handshake
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Slave pulls presence line low between 260u..360u after master reset release
Vpres v_pres 0 PWL(0 3.3  255u 3.3  260u 0.0  360u 0.0  365u 3.3  800u 3.3)
a_in [v_pres] [d_pres] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA1" "PA0;PA2"] delay=1n)
a_mcu [d_pres] [d_tx d_ok] null mcu
a_out [d_tx d_ok] [v_tx v_ok] d2a
R0 v_tx 0 100k
R1 v_ok 0 100k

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

    return build_and_run(229, SUITE, "onewire_handshake", "1-Wire Reset & Presence Handshake", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 230: Manchester line-code encoder (PA0 data -> PA1 Manchester)
# ---------------------------------------------------------------------------
def ex230() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=DATA_IN, PA1=MANCH_OUT */
    for (;;) {
        uint32_t bit = GPIOA_IDR & 1U;
        /* IEEE 802.3 Manchester: 0 -> H then L, 1 -> L then H */
        GPIOA_ODR = (bit ? 0U : 1U) << 1;
        delay_loops(12U);
        GPIOA_ODR = (bit ? 1U : 0U) << 1;
        delay_loops(12U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex230: Manchester Line-Code Encoder (PA0 -> PA1)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vdata v_data 0 PWL(0 0  180u 0  185u 3.3  420u 3.3  425u 0  700u 0  705u 3.3  900u 3.3)
a_in [v_data] [d_data] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_data] [d_man] null mcu
a_out [d_man] [v_man] d2a
Rm v_man 0 100k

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

    return build_and_run(230, SUITE, "manchester_enc", "Manchester Line-Code Encoder", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 231: NRZ-to-RZ pulse shaper & RC channel eye monitor
# ---------------------------------------------------------------------------
def ex231() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=NRZ, PA1=RZ */
    static const uint8_t bits[8] = {1U, 1U, 0U, 1U, 1U, 1U, 0U, 1U};
    for (uint32_t i = 0U; i < 8U; i++) {
        uint32_t b = bits[i];
        GPIOA_ODR = b | (b << 1);  /* First half of bit */
        delay_loops(14U);
        GPIOA_ODR = b;             /* Second half: RZ returns to 0 */
        delay_loops(14U);
    }
    GPIOA_ODR = 0U;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex231: NRZ-to-RZ Pulse Shaper & RC Channel Eye Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_nrz d_rz] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_nrz d_rz] [v_nrz v_rz] d2a
R0 v_nrz 0 100k
R1 v_rz 0 100k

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

    return build_and_run(231, SUITE, "nrz_to_rz_eye", "NRZ-to-RZ Pulse Shaper & Eye", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 232: RS-485 differential driver DE/RE direction controller (PA0 TX, PA1 DE)
# ---------------------------------------------------------------------------
def ex232() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=TX, PA1=DE */
    GPIOA_ODR = 0U;           /* DE=0 (listen/Hi-Z) */
    delay_loops(30U);

    /* Enable driver DE=1 and transmit alternating bits */
    for (uint32_t i = 0U; i < 6U; i++) {
        uint32_t tx = i & 1U;
        GPIOA_ODR = (1UL << 1) | tx;
        delay_loops(18U);
    }
    /* Return to DE=0 */
    GPIOA_ODR = 0U;
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex232: RS-485 Differential Driver DE/RE Direction Controller
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_tx d_de] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_tx d_de] [v_tx v_de] d2a
R0 v_tx 0 100k
R1 v_de 0 100k

* Differential driver active when DE=1, tri-stated to 1.65V bias when DE=0
Vhi v_hi 0 DC 3.3
Vlo v_lo 0 DC 0.0
Vmid v_mid 0 DC 1.65
B_a_drv v_a_drv 0 V=(V(v_tx) > 1.65 ? 3.3 : 0.0)
B_b_drv v_b_drv 0 V=(V(v_tx) > 1.65 ? 0.0 : 3.3)

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
S_a v_a_drv v_a v_de 0 sw1
S_b v_b_drv v_b v_de 0 sw1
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

    return build_and_run(232, SUITE, "rs485_de_ctrl", "RS-485 DE/RE Differential Driver", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 233: CAN-bus recessive/dominant differential transceiver monitor
# ---------------------------------------------------------------------------
def ex233() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=DOM_DETECT */
    adc1_init();
    for (;;) {
        uint32_t v = adc1_read(0U);
        /* v_diff is 0V recessive, 2.0V dominant; trip > 1.0V (1241) */
        GPIOA_ODR = (v > 1241U) ? 1U : 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex233: CAN-Bus Recessive/Dominant Differential Transceiver Monitor
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_det] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_det] [v_det] d2a
Rdet v_det 0 100k

* CAN TXD command: 1=recessive (0V diff), 0=dominant (2.0V diff)
Vdom v_dom 0 PWL(0 0  150u 0  155u 3.3  350u 3.3  355u 0  550u 0  555u 3.3  700u 3.3  705u 0  850u 0)
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
Vch_hi v_ch_hi 0 DC 3.5
Vcl_lo v_cl_lo 0 DC 1.5
Vrec v_rec 0 DC 2.5
S_ch v_ch_hi v_canh v_dom 0 sw1
S_cl v_cl_lo v_canl v_dom 0 sw1
R_ch_rec v_canh v_rec 10k
R_cl_rec v_canl v_rec 10k
R_term v_canh v_canl 120

B_diff v_diff 0 V=(V(v_canh) - V(v_canl))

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

    return build_and_run(233, SUITE, "can_diff_mon", "CAN Recessive/Dominant Monitor", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 234: IR NEC 38kHz carrier burst modulator (PA0) + RC envelope demod
# ---------------------------------------------------------------------------
def ex234() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

static void carrier_burst(uint32_t cycles) {
    for (uint32_t i = 0U; i < cycles; i++) {
        GPIOA_ODR = 1U;
        delay_loops(3U);
        GPIOA_ODR = 0U;
        delay_loops(3U);
    }
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=IR_LED */
    GPIOA_ODR = 0U;
    carrier_burst(20U);  /* Mark 1 */
    delay_loops(70U);    /* Space 1 */
    carrier_burst(12U);  /* Mark 2 */
    for (;;) {
        GPIOA_ODR = 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex234: IR NEC Carrier Burst Modulator + RC Envelope Demod
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_ir] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=20n t_fall=20n)
a_out [d_ir] [v_ir] d2a
Rir v_ir 0 100k

* Diode-RC envelope detector
.model d_env D(Is=1e-6 N=1.05 Rs=1)
D1 v_ir v_env d_env
Cenv v_env 0 10n
Renv v_env 0 6.8k

.tran 2u 950u 0 2u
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
        edges = _rising_edges(t, v_ir, 1.65, 0.0, 950e-6)
        env_peak = float(np.max(v_env))
        env_end = val_at(t, v_env, 920e-6)
        ok = (edges >= 20) and (env_peak > 1.8) and (env_end < 0.8)
        return ok, f"carrier_edges={edges}, env_peak={env_peak:.2f}V, env_end={env_end:.2f}V"

    return build_and_run(234, SUITE, "ir_nec_carrier", "IR NEC Carrier Burst & Demod", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 235: RF RSSI logarithmic detector signal-strength bargraph (vioarm_adc0)
# ---------------------------------------------------------------------------
def ex235() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002222UL; /* PA0..PA3 bargraph */
    adc1_init();
    for (;;) {
        uint32_t v = adc1_read(0U);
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
        return f"""* Ex235: RF RSSI Logarithmic Detector Bargraph (vioarm_adc0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1;PA2;PA3"] delay=1n)
a_mcu null [d0 d1 d2 d3] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d0 d1 d2 d3] [v0 v1 v2 v3] d2a
R0 v0 0 100k
R1 v1 0 100k
R2 v2 0 100k
R3 v3 0 100k

* Stepped RSSI detector voltage
Vrssi v_rssi 0 PWL(0 0.4  190u 0.4  200u 1.2  390u 1.2  400u 2.0  590u 2.0  600u 2.8  800u 2.8)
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

    return build_and_run(235, SUITE, "rf_rssi_bar", "RF RSSI Log Detector Bargraph", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 236: RF PA VSWR reflected-power foldback (vioarm_adc0..1)
# ---------------------------------------------------------------------------
def ex236() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=VSWR_FAULT */
    dac_init_dual();
    adc1_init();

    uint32_t last_dac = 0xFFFFU;
    for (;;) {
        uint32_t fwd = adc1_read(0U);
        uint32_t ref = adc1_read(1U);
        uint32_t fault = (ref * 5U > fwd * 2U) ? 1U : 0U; /* ref/fwd > 0.4 */
        GPIOA_ODR = fault;
        uint32_t target = fault ? 1241U : 3103U; /* 1.0V foldback vs 2.5V nominal */
        if (target != last_dac) {
            DAC_DHR12R1 = target;
            last_dac = target;
        }
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex236: RF PA VSWR Reflected-Power Foldback (vioarm_adc0..1 + dac0)
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_flt] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_flt] [v_flt] d2a
Rflt v_flt 0 100k

Vref0 v_zero 0 DC 0
.model jit_dac0 viospice_jit(jit_id="vioarm_dac0")
a_dac0 [v_zero] v_drv jit_dac0
Rdrv v_drv 0 100k

Vfwd v_fwd 0 DC 2.0
Vref v_ref 0 PWL(0 0.2  240u 0.2  250u 1.4  540u 1.4  550u 0.2  800u 0.2)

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

    return build_and_run(236, SUITE, "rf_vswr_foldback", "RF PA VSWR Reflected Foldback", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 237: PLL phase-frequency detector (PFD) charge-pump filter lock monitor
# ---------------------------------------------------------------------------
def ex237() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002244UL; /* PA0=REF, PA1=FB, PA2=UP, PA3=DN */
    for (;;) {
        uint32_t ref = GPIOA_IDR & 1U;
        uint32_t fb  = (GPIOA_IDR >> 1) & 1U;
        uint32_t up = (ref && !fb) ? 1U : 0U;
        uint32_t dn = (!ref && fb) ? 1U : 0U;
        GPIOA_ODR = (up << 2) | (dn << 3);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex237: PLL PFD Charge-Pump Filter Lock Monitor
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

* Charge-pump RC loop filter (up charges toward 3.3V, dn discharges toward 0V)
B_cp v_cp 0 V=(1.65 + 0.5*(V(v_up) - V(v_dn)))
Rlf v_cp v_vc 10k
Clf v_vc 0 10n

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

    return build_and_run(237, SUITE, "pll_pfd_cp", "PLL PFD Charge-Pump Monitor", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 238: FSK 2-tone frequency-shift modulator (PA0 bit -> PA1 FSK)
# ---------------------------------------------------------------------------
def ex238() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=DATA_BIT, PA1=FSK_OUT */
    uint32_t out = 0U;
    for (;;) {
        uint32_t bit = GPIOA_IDR & 1U;
        out ^= 1U;
        GPIOA_ODR = (out << 1);
        delay_loops(bit ? 5U : 22U);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex238: FSK 2-Tone Frequency-Shift Modulator (PA0 -> PA1)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

Vbit v_bit 0 PWL(0 0  490u 0  500u 3.3  1.0m 3.3)
a_in [v_bit] [d_bit] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_bit] [d_fsk] null mcu
a_out [d_fsk] [v_fsk] d2a
Rf v_fsk 0 100k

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

    return build_and_run(238, SUITE, "fsk_2tone_mod", "FSK 2-Tone Modulator", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 239: ASK/OOK RF envelope detector & data slicer
# ---------------------------------------------------------------------------
def ex239() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=DATA_OUT */
    adc1_init();
    for (;;) {
        uint32_t env = adc1_read(0U);
        GPIOA_ODR = (env > 1117U) ? 1U : 0U; /* Slice at 0.9V */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex239: ASK/OOK RF Envelope Detector & Data Slicer
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0"] delay=1n)
a_mcu null [d_out] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

* 50kHz carrier gated by baseband OOK envelope
Vcar v_car 0 SIN(0 2.5 50k)
Vmod v_mod 0 PWL(0 0  190u 0  195u 1  480u 1  485u 0  800u 0)
B_ook v_ook 0 V=(V(v_car) * V(v_mod))

.model d_env D(Is=1e-6 N=1.05 Rs=1)
D1 v_ook v_env d_env
Cenv v_env 0 10n
Renv v_env 0 6.8k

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

    return build_and_run(239, SUITE, "ask_ook_slicer", "ASK/OOK Envelope & Slicer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 240: Pulse-Position Modulation (PPM) 2-channel frame encoder
# ---------------------------------------------------------------------------
def ex240() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

static void ppm_pulse(void) {
    GPIOA_ODR = 1U;
    delay_loops(6U);
    GPIOA_ODR = 0U;
}

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000022UL; /* PA0=PPM, PA1=SYNC_MARKER */
    for (uint32_t f = 0U; f < 2U; f++) {
        GPIOA_ODR = 0x3U;     /* Sync pulse */
        delay_loops(6U);
        GPIOA_ODR = 0U;
        delay_loops(14U);     /* CH0 short slot */
        ppm_pulse();
        delay_loops(38U);     /* CH1 long slot */
        ppm_pulse();
        delay_loops(20U);
    }
    for (;;) {
        GPIOA_ODR = 0U;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex240: Pulse-Position Modulation (PPM) 2-Channel Frame Encoder
.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "-" "PA0;PA1"] delay=1n)
a_mcu null [d_ppm d_sync] null mcu

.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)
a_out [d_ppm d_sync] [v_ppm v_sync] d2a
R0 v_ppm 0 100k
R1 v_sync 0 100k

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

    return build_and_run(240, SUITE, "ppm_2ch_enc", "PPM 2-Channel Frame Encoder", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 241: Watchdog window timer (rejects too-early and too-late kicks)
# ---------------------------------------------------------------------------
def ex241() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000224UL; /* PA0=KICK, PA1=WDG_OK, PA2=WDG_FAULT */
    uint32_t prev = 0U;
    uint32_t cnt = 0U;
    uint32_t fault = 0U;
    uint32_t ok = 1U;
    for (;;) {
        uint32_t k = GPIOA_IDR & 1U;
        if (k && !prev) {
            if (cnt < 20U) {
                /* Too-early kick -> fault */
                fault = 1U;
                ok = 0U;
            } else {
                /* In-window kick -> clear/ok */
                fault = 0U;
                ok = 1U;
            }
            cnt = 0U;
        } else {
            cnt++;
            if (cnt > 120U) {
                /* Too-late (timeout) -> fault */
                fault = 1U;
                ok = 0U;
            }
        }
        prev = k;
        GPIOA_ODR = (ok << 1) | (fault << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex241: Watchdog Window Timer (Rejects Early & Late Kicks)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Valid kick at 140u, then TOO-EARLY kick at 165u, then valid kick at 360u, then timeout
Vkick v_kick 0 PWL(0 0  135u 0  140u 3.3  150u 3.3  155u 0  165u 0  170u 3.3  180u 3.3  185u 0  355u 0  360u 3.3  370u 3.3  375u 0  900u 0)
a_in [v_kick] [d_kick] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1;PA2"] delay=1n)
a_mcu [d_kick] [d_ok d_flt] null mcu
a_out [d_ok d_flt] [v_ok v_flt] d2a
R0 v_ok 0 100k
R1 v_flt 0 100k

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

    return build_and_run(241, SUITE, "wwdg_timer", "Window Watchdog Timer", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 242: Precision one-shot monostable pulse stretcher (PA0 in -> PA1 fixed width)
# ---------------------------------------------------------------------------
def ex242() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=TRIG, PA1=ONE_SHOT */
    uint32_t prev = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            GPIOA_ODR = (1UL << 1);
            delay_loops(80U);
            GPIOA_ODR = 0U;
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex242: Precision One-Shot Monostable Pulse Stretcher
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Two narrow 15us trigger pulses
Vtrig v_trig 0 PWL(0 0  95u 0  100u 3.3  115u 3.3  120u 0  545u 0  550u 3.3  565u 3.3  570u 0  900u 0)
a_in [v_trig] [d_trig] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_trig] [d_out] null mcu
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

.tran 2u 900u 0 2u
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

    return build_and_run(242, SUITE, "oneshot_stretcher", "One-Shot Monostable Stretcher", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 243: Phase-shift detector between two square waves (PA0/PA1)
# ---------------------------------------------------------------------------
def ex243() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000244UL; /* PA0=CLK_A, PA1=CLK_B, PA2=XOR_OUT */
    for (;;) {
        uint32_t a = GPIOA_IDR & 1U;
        uint32_t b = (GPIOA_IDR >> 1) & 1U;
        GPIOA_ODR = ((a ^ b) << 2);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex243: Phase-Shift Detector (XOR + RC Low-Pass Filter)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Two 5kHz square waves shifted by 90 deg (50us)
Va v_a 0 PULSE(0 3.3 0 1u 1u 99u 200u)
Vb v_b 0 PULSE(0 3.3 50u 1u 1u 99u 200u)
a_in [v_a v_b] [d_a d_b] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1" "PA2"] delay=1n)
a_mcu [d_a d_b] [d_xor] null mcu
a_out [d_xor] [v_xor] d2a
Rxor v_xor 0 100k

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

    return build_and_run(243, SUITE, "phase_shift_det", "Phase-Shift XOR Detector", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 244: Programmable clock divider (/2, /4, /8 selected by PA1/PA2)
# ---------------------------------------------------------------------------
def ex244() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002444UL; /* PA0=CLK_IN, PA1=SEL0, PA2=SEL1, PA3=CLK_OUT */
    uint32_t prev = 0U;
    uint32_t cnt = 0U;
    uint32_t out = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t clk = idr & 1U;
        uint32_t sel = (idr >> 1) & 3U;
        uint32_t div_half = (sel == 0U) ? 1U : ((sel == 1U) ? 2U : 4U); /* /2, /4, /8 */
        if (clk && !prev) {
            cnt++;
            if (cnt >= div_half) {
                cnt = 0U;
                out ^= 1U;
                GPIOA_ODR = (out << 3);
            }
        }
        prev = clk;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex244: Programmable Clock Divider (/2, /4, /8)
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
a_out [d_out] [v_out] d2a
Ro v_out 0 100k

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

    return build_and_run(244, SUITE, "prog_clk_div", "Programmable Clock Divider /2/4/8", c_code, netlist, 2, verify)


# ---------------------------------------------------------------------------
# 245: Edge-triggered SR flip-flop with async clear (PA0..PA2)
# ---------------------------------------------------------------------------
def ex245() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002444UL; /* PA0=SET, PA1=RST, PA2=CLR, PA3=Q */
    uint32_t q = 0U;
    uint32_t ps = 0U, pr = 0U;
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t s = idr & 1U;
        uint32_t r = (idr >> 1) & 1U;
        uint32_t clr = (idr >> 2) & 1U;
        if (clr) {
            q = 0U;
        } else {
            if (s && !ps) q = 1U;
            if (r && !pr) q = 0U;
        }
        ps = s;
        pr = r;
        GPIOA_ODR = (q << 3);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex245: Edge-Triggered SR Flip-Flop with Async Clear
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* SET at 100u & 450u, RST at 280u, CLR at 620u
Vset v_set 0 PWL(0 0  95u 0  100u 3.3  140u 3.3  145u 0  445u 0  450u 3.3  490u 3.3  495u 0  800u 0)
Vrst v_rst 0 PWL(0 0  275u 0  280u 3.3  320u 3.3  325u 0  800u 0)
Vclr v_clr 0 PWL(0 0  615u 0  620u 3.3  660u 3.3  665u 0  800u 0)
a_in [v_set v_rst v_clr] [d_s d_r d_c] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PA3"] delay=1n)
a_mcu [d_s d_r d_c] [d_q] null mcu
a_out [d_q] [v_q] d2a
Rq v_q 0 100k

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

    return build_and_run(245, SUITE, "sr_ff_clr", "Edge-Triggered SR FF w/ Clear", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 246: Digital majority voter (2-of-3 triple-modular redundancy PA0..PA2)
# ---------------------------------------------------------------------------
def ex246() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00002444UL; /* PA0..PA2 inputs, PA3=VOTE */
    for (;;) {
        uint32_t idr = GPIOA_IDR;
        uint32_t a = idr & 1U;
        uint32_t b = (idr >> 1) & 1U;
        uint32_t c = (idr >> 2) & 1U;
        uint32_t maj = ((a + b + c) >= 2U) ? 1U : 0U;
        GPIOA_ODR = (maj << 3);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex246: Digital Majority Voter (2-of-3 TMR)
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Windows (150u each): 000, 100, 110, 011, 001, 111
Va v_a 0 PWL(0 0  145u 0  150u 3.3  445u 3.3  450u 0  745u 0  750u 3.3  900u 3.3)
Vb v_b 0 PWL(0 0  295u 0  300u 3.3  595u 3.3  600u 0  745u 0  750u 3.3  900u 3.3)
Vc v_c 0 PWL(0 0  445u 0  450u 3.3  900u 3.3)
a_in [v_a v_b v_c] [d_a d_b d_c] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0;PA1;PA2" "PA3"] delay=1n)
a_mcu [d_a d_b d_c] [d_v] null mcu
a_out [d_v] [v_v] d2a
Rv v_v 0 100k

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

    return build_and_run(246, SUITE, "tmr_majority_voter", "2-of-3 TMR Majority Voter", c_code, netlist, 4, verify)


# ---------------------------------------------------------------------------
# 247: 4-to-1 analog multiplexer channel scanner (PB0..PB1 sel -> vioarm_adc0)
# ---------------------------------------------------------------------------
def ex247() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA & GPIOB */
    GPIOA_CRL = 0x00000022UL; /* PA0..PA1 echo decoded channel */
    GPIOB_CRL = 0x00000022UL; /* PB0..PB1 mux select */
    adc1_init();

    for (uint32_t ch = 0U; ch < 4U; ch++) {
        GPIOB_ODR = ch;
        delay_loops(28U);
        uint32_t v = adc1_read(0U);
        uint32_t dec = 0U;
        if (v > 1055U) dec = 1U; /* > 0.85V */
        if (v > 1986U) dec = 2U; /* > 1.60V */
        if (v > 2979U) dec = 3U; /* > 2.40V */
        GPIOA_ODR = dec;
        delay_loops(20U);
    }
    for (;;) {
        __asm__ volatile("nop");
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex247: 4-to-1 Analog Multiplexer Channel Scanner (PB0..PB1 -> ADC0)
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

.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
S0 v_c0 v_mux v_e0 0 sw1
S1 v_c1 v_mux v_e1 0 sw1
S2 v_c2 v_mux v_e2 0 sw1
S3 v_c3 v_mux v_e3 0 sw1
Rmux v_mux 0 100k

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

    return build_and_run(247, SUITE, "amux_4to1_scan", "4-to-1 Analog Mux Scanner", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 248: Parity error-flag generator on 4-bit parallel bus (PA0..PA3)
# ---------------------------------------------------------------------------
def ex248() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00024444UL; /* PA0..PA3 inputs, PA4=EVEN_PARITY */
    for (;;) {
        uint32_t d = GPIOA_IDR & 0x0FU;
        uint32_t p = (d ^ (d >> 1) ^ (d >> 2) ^ (d >> 3)) & 1U;
        GPIOA_ODR = (p << 4);
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex248: Parity Error-Flag Generator on 4-Bit Parallel Bus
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
a_out [d_par] [v_par] d2a
Rp v_par 0 100k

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

    return build_and_run(248, SUITE, "parity_4bit", "4-Bit Bus Parity Generator", c_code, netlist, 5, verify)


# ---------------------------------------------------------------------------
# 249: Bistable latch / toggle relay on rising button edge
# ---------------------------------------------------------------------------
def ex249() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000024UL; /* PA0=BTN, PA1=RELAY */
    uint32_t state = 0U;
    uint32_t prev = 0U;
    for (;;) {
        uint32_t cur = GPIOA_IDR & 1U;
        if (cur && !prev) {
            state ^= 1U;
            GPIOA_ODR = (state << 1);
        }
        prev = cur;
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex249: Bistable Latch / Toggle Relay on Rising Button Edge
.model a2d adc_bridge(in_low=0.8 in_high=2.0)
.model d2a dac_bridge(out_low=0.0 out_high=3.3 t_rise=30n t_fall=30n)

* Three clean button presses
Vbtn v_btn 0 PWL(0 0  145u 0  150u 3.3  200u 3.3  205u 0  395u 0  400u 3.3  450u 3.3  455u 0  645u 0  650u 3.3  700u 3.3  705u 0  850u 0)
a_in [v_btn] [d_btn] a2d

.model mcu d_cosim(simulation="{shim}" lib_args=["stm32f103" "{fw}" "PA0" "PA1"] delay=1n)
a_mcu [d_btn] [d_rly] null mcu
a_out [d_rly] [v_rly] d2a
Rr v_rly 0 100k

* Relay contacts switch 5V to load resistor
Vsup v_sup 0 DC 5.0
.model sw1 SW(Ron=0.1 Roff=1Meg Vt=1.5 Vh=0.2)
S_rly v_sup v_load v_rly 0 sw1
Rload v_load 0 1k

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

    return build_and_run(249, SUITE, "bistable_relay", "Bistable Toggle Relay Latch", c_code, netlist, 3, verify)


# ---------------------------------------------------------------------------
# 250: Power-line carrier burst detector & ACK responder
# ---------------------------------------------------------------------------
def ex250() -> ExampleResult:
    c_code = """
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2);
    GPIOA_CRL = 0x00000002UL; /* PA0=ACK_OUT */
    adc1_init();
    for (;;) {
        uint32_t env = adc1_read(0U);
        GPIOA_ODR = (env > 620U) ? 1U : 0U; /* Trip > 0.5V */
    }
}
"""

    def netlist(shim: Path, fw: Path, wave: Path) -> str:
        return f"""* Ex250: Power-Line Carrier Burst Detector & ACK Responder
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

* High-pass filter strips 2kHz AC, passes 40kHz carrier
Chp v_plc v_hp 4.7n
Rhp v_hp 0 10k

* Envelope detector into vioarm_adc0
.model d_env D(Is=1e-6 N=1.05 Rs=1)
Denv v_hp v_env d_env
Cenv v_env 0 2.2n
Renv v_env 0 22k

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

    return build_and_run(250, SUITE, "plc_burst_ack", "PLC Carrier Burst Detector & ACK", c_code, netlist, 2, verify)


RUNNERS = [
    ex226, ex227, ex228, ex229, ex230, ex231, ex232, ex233, ex234, ex235,
    ex236, ex237, ex238, ex239, ex240, ex241, ex242, ex243, ex244, ex245,
    ex246, ex247, ex248, ex249, ex250,
]


if __name__ == "__main__":
    results = run_suite(SUITE, RUNNERS, max_workers=6)
    sys.exit(0 if all(r.passed for r in results) else 1)
