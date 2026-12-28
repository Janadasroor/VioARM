/* Example 3: Dual-DAC Audio/Function Generator & Live VU Meter (STM32F103)
 *
 * Synthesizes two simultaneous analog waveforms via hardware DAC1 + DAC2:
 *   - DAC1 (vioarm_dac0): 16-point sine wave (0.65 V .. 2.65 V)
 *   - DAC2 (vioarm_dac1): 2x harmonic triangle wave (0.85 V .. 2.45 V)
 * Reads the analog RC-filtered mixed sum back on ADC1 CH0 (vioarm_adc0)
 * and drives a 3-LED VU bargraph on PA0 (>1.0 V), PA1 (>1.5 V), PA2 (>2.0 V).
 */
#include "stm32f103_common.h"

static const uint16_t kSine16[16] = {
    2048, 2522, 2925, 3194, 3289, 3194, 2925, 2522,
    2048, 1574, 1171,  902,  807,  902, 1171, 1574
};

static const uint16_t kTri8[8] = {
    1055, 1551, 2048, 2544, 3040, 2544, 2048, 1551
};

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0..PA2 output */
    dac_init_dual();
    adc1_init();

    uint32_t idx = 0U;
    for (;;) {
        DAC_DHR12R1 = kSine16[idx & 15U];
        DAC_DHR12R2 = kTri8[(idx * 2U) & 7U];

        uint32_t mix = adc1_read(0U);
        uint32_t vu = 0U;
        if (mix > 1241U) vu |= (1UL << 0); /* > 1.0 V */
        if (mix > 1861U) vu |= (1UL << 1); /* > 1.5 V */
        if (mix > 2482U) vu |= (1UL << 2); /* > 2.0 V */
        GPIOA_ODR = vu;

        delay_loops(18U);
        idx++;
    }
}
