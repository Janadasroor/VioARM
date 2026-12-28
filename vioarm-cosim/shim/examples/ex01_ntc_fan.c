/* Example 1: Smart NTC Thermistor Fan Controller (STM32F103)
 *
 * Reads NTC temperature voltage on ADC1 CH0 (vioarm_adc0):
 *   - Higher voltage = hotter (NTC on high-side divider: 0.8V=25C, 2.0V=55C, 2.8V=75C)
 *   - Hysteretic fan control on PA0 (turns ON > 1.80 V [code 2234], OFF < 1.30 V [code 1613])
 *   - Over-temperature alarm LED on PA1 (turns ON > 2.45 V [code 3040])
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0, PA1 push-pull output */
    GPIOA_ODR = 0U;
    adc1_init();

    uint32_t fan_on = 0U;
    for (;;) {
        uint32_t code = adc1_read(0U);
        if (!fan_on && code > 2234U) {
            fan_on = 1U;
        } else if (fan_on && code < 1613U) {
            fan_on = 0U;
        }
        uint32_t overtemp = (code > 3040U) ? 1U : 0U;
        GPIOA_ODR = (fan_on << 0) | (overtemp << 1);
    }
}
