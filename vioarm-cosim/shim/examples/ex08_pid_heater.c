/* Example 8: Closed-Loop PI Thermal / Plant Controller with Dynamic Setpoint Step
 *
 * - Drives a 2-stage RC thermal plant via PWM on PA0
 * - Reads plant temperature feedback on ADC1 CH0 (vioarm_adc0)
 * - Outputs the active setpoint on DAC1 (vioarm_dac0) for scope plotting
 * - Steps setpoint from 1.10 V (code 1365) to 2.10 V (code 2606) mid-run
 */
#include "stm32f103_common.h"

void app_main(void) {
    RCC_APB2ENR |= (1UL << 2); /* GPIOA */
    GPIOA_CRL = 0x00000022UL;  /* PA0 = PWM heater, PA1 = SETPOINT_HIGH */
    dac_init_dual();
    adc1_init();

    int32_t integ = 20 << 8; /* Q8 fixed-point integrator */
    int32_t last_sp = -1;
    uint32_t frame = 0U;

    for (;;) {
        uint32_t hi = (frame >= 20U) ? 1U : 0U;
        int32_t sp = hi ? 2606 : 1365; /* 2.10 V vs 1.10 V */
        if (sp != last_sp) {
            DAC_DHR12R1 = (uint32_t)sp;
            last_sp = sp;
        }

        int32_t meas = (int32_t)adc1_read(0U);
        int32_t err = sp - meas;

        /* Fixed-point PI: Kp = 1/32, Ki = 1/64 in Q8 duty units */
        integ += (err << 1);
        if (integ < 0) integ = 0;
        if (integ > (64 << 8)) integ = (64 << 8);

        int32_t duty = (err >> 4) + (integ >> 8);
        if (duty < 0) duty = 0;
        if (duty > 64) duty = 64;

        for (int32_t s = 0; s < 64; s++) {
            uint32_t pwm = (s < duty) ? 1U : 0U;
            GPIOA_ODR = pwm | (hi << 1);
            __asm__ volatile("nop");
        }
        frame++;
    }
}
