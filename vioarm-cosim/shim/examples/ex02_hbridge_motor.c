/* Example 2: Bidirectional H-Bridge DC Motor Controller with Over-Current Protection
 *
 * Digital inputs:
 *   PA0 = FWD command
 *   PA1 = REV command
 * Analog input:
 *   ADC1 CH0 (vioarm_adc0) = current-sense amplifier output (1.0 V/A; trip > 2.2 V)
 * Digital outputs:
 *   PB0 = IN1 (High-side A / Low-side B pair -> Forward)
 *   PB1 = IN2 (High-side B / Low-side A pair -> Reverse)
 *   PA2 = OC_FAULT latched indicator
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2) | (1UL << 3); /* GPIOA + GPIOB */
    /* PA0, PA1 floating input (0x4), PA2 push-pull output (0x2) */
    GPIOA_CRL = 0x00000244UL;
    /* PB0, PB1 push-pull output (0x2) */
    GPIOB_CRL = 0x00000022UL;
    GPIOA_ODR = 0U;
    GPIOB_ODR = 0U;
    adc1_init();

    uint32_t fault = 0U;
    for (;;) {
        uint32_t isense = adc1_read(0U);
        if (isense > 2730U) { /* > 2.20 V over-current trip */
            fault = 1U;
        }

        uint32_t idr = GPIOA_IDR;
        uint32_t fwd = (idr >> 0) & 1U;
        uint32_t rev = (idr >> 1) & 1U;

        if (fault || (fwd && rev)) {
            /* Safe brake/coast on fault or simultaneous FWD+REV */
            GPIOB_ODR = 0U;
        } else if (fwd) {
            GPIOB_ODR = (1UL << 0);
        } else if (rev) {
            GPIOB_ODR = (1UL << 1);
        } else {
            GPIOB_ODR = 0U;
        }

        GPIOA_ODR = (fault << 2);
    }
}
