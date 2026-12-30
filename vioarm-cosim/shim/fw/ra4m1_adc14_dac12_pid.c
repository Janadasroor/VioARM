
#include <stdint.h>

extern uint32_t _estack;
void Reset_Handler(void);
void ICU_IRQ0_Handler(void);
void Default_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t vectors[48] = {
    [0]      = (uint32_t)&_estack,
    [1]      = (uint32_t)Reset_Handler,
    [2]      = (uint32_t)Default_Handler,
    [3]      = (uint32_t)Default_Handler,
    [16 + 0] = (uint32_t)ICU_IRQ0_Handler, // IELSR0 -> NVIC IRQ 0
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))
#define REG8(a)  (*(volatile uint8_t  *)(a))

#define ICU_BASE   0x40006000u
#define ADC_BASE   0x4005C000u
#define DAC_BASE   0x4005E000u
#define AGT0_BASE  0x40084000u
#define NVIC_ISER0 0xE000E100u
#define SCB_CPACR  0xE000ED88u

static volatile uint32_t g_ticks = 0;

void ICU_IRQ0_Handler(void) {
    REG8(AGT0_BASE + 0x08) = REG8(AGT0_BASE + 0x08) & (uint8_t)~(1u << 5); // W0C TUNDF
    REG32(ICU_BASE + 0x300) = REG32(ICU_BASE + 0x300) & ~(1u << 16);      // W0C IELSR0.IR
    g_ticks++;
}

int main(void) {
    // Enable FPU
    REG32(SCB_CPACR) |= (0xFu << 20);
    __asm__ volatile ("dsb; isb");

    // Configure ADC140 for native 14-bit right-aligned single scan on AN000
    REG16(ADC_BASE + 0x00E) = 0x0006u; // ADCER.ADPRC = 3 (14-bit)
    REG16(ADC_BASE + 0x004) = 0x0001u; // ADANSA0 = AN000

    // Enable DAC12 channel 0 (A0)
    REG16(DAC_BASE + 0x00) = 2048u;
    REG8(DAC_BASE + 0x04)  = 0x40u; // DACR.DAOE0 = 1

    // Configure AGT0 @ 100 us (48 MHz / 8 = 6 MHz -> reload 600 = 100 us) -> ICU IELSR0 (0x1E)
    REG32(ICU_BASE + 0x300) = 0x1Eu; // AGT0_INT
    REG32(NVIC_ISER0) = 1u;
    REG8(AGT0_BASE + 0x09)  = (1u << 4); // AGTMR1.TCK = PCLKB/8
    REG16(AGT0_BASE + 0x00) = 599u;      // 600 counts = 100 us
    REG8(AGT0_BASE + 0x08)  = 1u;        // TSTART

    float integ = 2048.0f;
    uint32_t last_tick = 0;

    while (1) {
        __asm__ volatile ("cpsid i");
        if (g_ticks == last_tick) {
            __asm__ volatile ("dsb; wfi; isb");
        }
        __asm__ volatile ("cpsie i; isb");
        uint32_t t = g_ticks;
        if (t == last_tick) continue;
        last_tick = t;

        // Trigger 14-bit ADC140 conversion of loaded 2-stage RC plant output
        REG16(ADC_BASE + 0x000) = 0x8000u; // ADST
        while ((REG16(ADC_BASE + 0x000) & 0x8000u) != 0u) {}
        float v_plant = ((float)REG16(ADC_BASE + 0x020)) * (3.3f / 16383.0f);

        // Setpoint: 1.20 V (t < 5 ms) -> 1.90 V (t >= 5 ms)
        float v_sp = (t < 50u) ? 1.20f : 1.90f;
        float err  = v_sp - v_plant;
        integ += err * 500.0f;
        if (integ < 0.0f) integ = 0.0f;
        if (integ > 4095.0f) integ = 4095.0f;
        float u = integ + err * 900.0f;
        if (u < 0.0f) u = 0.0f;
        if (u > 4095.0f) u = 4095.0f;

        REG16(DAC_BASE + 0x00) = (uint16_t)u;
    }
}

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

void Reset_Handler(void) {
    uint32_t *src = &_sidata, *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;
    main();
}
