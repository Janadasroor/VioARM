/* Example 7: 3-Channel Industrial Sensor Monitor & Window Alarm (STM32F103)
 *
 * Simultaneously polls 3 independent analog sensors on isolated ADC1 channels:
 *   - CH0 (vioarm_adc0): 24 V bus divider (valid window: 1.70 V .. 2.30 V -> 2110..2854)
 *   - CH1 (vioarm_adc1): 4-20 mA loop across 150 Ohm (valid: 0.60 V .. 3.00 V -> 745..3723)
 *   - CH2 (vioarm_adc2): Process temperature sensor (valid: < 2.20 V -> < 2730)
 *
 * Outputs:
 *   - PA0 = GREEN_OK (1 when all 3 sensors are in-window)
 *   - PA1 = RED_FAULT (1 when any sensor is out-of-window)
 *   - PA2 = BUZZER_EN (mirrors RED_FAULT)
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000222UL;  /* PA0..PA2 outputs */
    adc1_init();

    for (;;) {
        uint32_t bus  = adc1_read(0U);
        uint32_t loop = adc1_read(1U);
        uint32_t temp = adc1_read(2U);

        uint32_t ok0 = (bus >= 2110U && bus <= 2854U) ? 1U : 0U;
        uint32_t ok1 = (loop >= 745U && loop <= 3723U) ? 1U : 0U;
        uint32_t ok2 = (temp < 2730U) ? 1U : 0U;

        uint32_t all_ok = ok0 & ok1 & ok2;
        uint32_t fault = all_ok ^ 1U;
        GPIOA_ODR = (all_ok << 0) | (fault << 1) | (fault << 2);
    }
}
