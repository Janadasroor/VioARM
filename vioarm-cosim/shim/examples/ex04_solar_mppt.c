/* Example 4: Solar Panel Buck Converter with Perturb-and-Observe MPPT (STM32F103)
 *
 * Dual-channel ADC sensing:
 *   - ADC1 CH0 (vioarm_adc0) = Vpv / 6  (18 V Voc -> 3.0 V; 9 V MPP -> 1.5 V)
 *   - ADC1 CH1 (vioarm_adc1) = Ipv * 1.0 V/A (1.5 A MPP -> 1.5 V)
 * Software PWM on PA0 drives the buck MOSFET gate; PA1 indicates MPPT lock.
 * Computes live power P = Vcode * Icode and nudges duty via P&O hill-climbing.
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PWM gate, PA1 = MPPT_ACTIVE */
    adc1_init();

    int32_t duty = 24;         /* out of 64 (starts at 37.5%) */
    int32_t dir = 1;
    uint32_t prev_power = 0U;
    uint32_t cycle = 0U;

    for (;;) {
        /* 64-slice software PWM frame */
        for (int32_t s = 0; s < 64; s++) {
            uint32_t gate = (s < duty) ? 1U : 0U;
            GPIOA_ODR = gate | (1UL << 1);
            __asm__ volatile("nop");
        }

        cycle++;
        if ((cycle & 3U) == 0U) {
            uint32_t vpv = adc1_read(0U);
            uint32_t ipv = adc1_read(1U);
            uint32_t power = vpv * ipv;
            if (power < prev_power) {
                dir = -dir;
            }
            prev_power = power;
            duty += dir * 2;
            if (duty < 12) duty = 12;
            if (duty > 54) duty = 54;
        }
    }
}
