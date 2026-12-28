/* Example 5: Battery Backup / UPS Failover & Brownout Recovery (STM32F103)
 *
 * Monitors mains-sense rail on ADC1 CH0 (vioarm_adc0):
 *   - Normal mains: ~2.50 V (PA0 = SYS_ALIVE = 1, PA1 = MAINS_LOSS = 0)
 *   - Mains drop (< 1.80 V [code 2234]): asserts PA1 = MAINS_LOSS = 1
 *   - When VDD (vioarm_vdd) droops below BOR (~2.0 V), hardware resets MCU
 *     so PA0 drops to 0 V; once VDD recovers to 3.3 V, MCU cleanly reboots
 *     and re-asserts PA0 = 1.
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = SYS_ALIVE, PA1 = MAINS_LOSS */
    adc1_init();

    for (;;) {
        uint32_t mains = adc1_read(0U);
        uint32_t loss = (mains < 2234U) ? 1U : 0U;
        GPIOA_ODR = (1UL << 0) | (loss << 1);
    }
}
