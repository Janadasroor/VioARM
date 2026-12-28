/* Example 6: Potentiometer-Controlled Proportional Actuator / RC Servo (STM32F103)
 *
 * Reads user potentiometer wiper on ADC1 CH0 (vioarm_adc0, 0..3.3 V -> 0..4095)
 * and generates a proportional PWM signal on PA0 (duty 10%..90%) driving an
 * analog RC actuator / servo integrator.
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000002UL;  /* PA0 push-pull output */
    adc1_init();

    for (;;) {
        uint32_t pot = adc1_read(0U); /* 0..4095 */
        /* Map 0..4095 -> duty 6..58 out of 64 (~9.4% .. 90.6%) */
        uint32_t duty = 6U + ((pot * 52U) >> 12);
        for (uint32_t s = 0U; s < 64U; s++) {
            GPIOA_ODR = (s < duty) ? 1U : 0U;
            __asm__ volatile("nop");
        }
    }
}
