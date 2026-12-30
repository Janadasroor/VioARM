
#include <stdint.h>

extern uint32_t _estack;
void Reset_Handler(void);
void TIMER_IRQ_0_Handler(void);
void Default_Handler(void) { while (1) {} }

__attribute__((section(".isr_vector"), used))
const uint32_t vectors[48] = {
    [0]  = (uint32_t)&_estack,
    [1]  = (uint32_t)Reset_Handler,
    [2]  = (uint32_t)Default_Handler,
    [3]  = (uint32_t)Default_Handler,
    [16] = (uint32_t)TIMER_IRQ_0_Handler,
};

#define REG32(a) (*(volatile uint32_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))

#define RESETS_BASE   0x4000C000u
#define CLOCKS_BASE   0x40008000u
#define XOSC_BASE     0x40024000u
#define PLL_SYS_BASE  0x40028000u
#define IO_BANK0_BASE 0x40014000u
#define ADC_BASE      0x4004C000u
#define TIMER_BASE    0x40054000u
#define PIO0_BASE     0x50200000u
#define NVIC_ISER     0xE000E100u

static volatile uint32_t g_ticks = 0;

void TIMER_IRQ_0_Handler(void) {
    REG32(TIMER_BASE + 0x3000 + 0x34) = 1u; // W1C INTR.ALARM_0
    uint32_t now = REG32(TIMER_BASE + 0x28);
    REG32(TIMER_BASE + 0x10) = now + 100u;  // 100 us control period (10 kHz)
    g_ticks++;
}

int main(void) {
    // Unreset all + bring up 125 MHz PLL_SYS
    REG32(RESETS_BASE + 0x3000 + 0x00) = 0x01FFFFFFu;
    REG32(XOSC_BASE + 0x00) = 0x00FABAA0u;
    while ((REG32(XOSC_BASE + 0x04) & (1u << 31)) == 0u) {}
    REG32(PLL_SYS_BASE + 0x00) = 1u;
    REG32(PLL_SYS_BASE + 0x08) = 125u;
    REG32(PLL_SYS_BASE + 0x04) = 0u;
    REG32(PLL_SYS_BASE + 0x0C) = (6u << 16) | (2u << 12);
    while ((REG32(PLL_SYS_BASE + 0x00) & (1u << 31)) == 0u) {}
    REG32(CLOCKS_BASE + 0x3C) = 1u;

    // Route GP0 -> PIO0 (FUNCSEL=6)
    REG32(IO_BANK0_BASE + 0 * 8 + 4) = 6u;

    // PIO0 SM0 32-step hardware PWM program (shifts 32-bit duty bitmask out on GP0):
    //   0: PULL NOBLOCK   (0x8080) -> OSR = TXF0 if non-empty else X (keeps last pattern!)
    //   1: MOV X, OSR     (0xA027) -> save pattern in X
    //   2: OUT PINS, 1    (0x6001) -> drive GP0 with next bit of 32-bit PWM pattern
    //   3: JMP !OSRE, 2   (0x00E2) -> repeat until all 32 bits shifted out
    REG16(PIO0_BASE + 0x048) = 0x8080u;
    REG16(PIO0_BASE + 0x04C) = 0xA027u;
    REG16(PIO0_BASE + 0x050) = 0x6001u;
    REG16(PIO0_BASE + 0x054) = 0x00E2u;

    // Set GP0 pindir=1 via forced SM0_INSTR: SET PINDIRS, 1 (0xE081)
    REG32(PIO0_BASE + 0x0DC) = (1u << 26) | (1u << 20); // SET_COUNT=1, OUT_COUNT=1, bases=0
    REG32(PIO0_BASE + 0x0D8) = 0xE081u;
    // WRAP_TOP=3, WRAP_BOTTOM=0
    REG32(PIO0_BASE + 0x0CC) = (3u << 12);
    // CLKDIV = 125.0 (1 MHz PIO clock -> ~15 kHz 32-bit PWM frame rate)
    REG32(PIO0_BASE + 0x0C8) = (125u << 16);
    // Start with 50% pattern (16 ones)
    REG32(PIO0_BASE + 0x010) = 0x0000FFFFu;
    REG32(PIO0_BASE + 0x000) = 1u; // enable SM0

    // Enable ADC0
    REG32(ADC_BASE + 0x00) = 1u; // EN=1

    // Arm TIMER ALARM0 @ 100 us + NVIC IRQ 0
    REG32(TIMER_BASE + 0x38) = 1u;
    REG32(NVIC_ISER) = 1u;
    REG32(TIMER_BASE + 0x10) = REG32(TIMER_BASE + 0x28) + 100u;

    int32_t integ = 16 * 256; // Q8 duty in [0..32]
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

        // Read closed-loop feedback v_out on ADC CH0 (12-bit: 0..4095 -> 0..3.3V)
        REG32(ADC_BASE + 0x00) = (1u << 2) | 1u; // START_ONCE | EN
        while ((REG32(ADC_BASE + 0x00) & (1u << 8)) == 0u) {}
        int32_t adc = (int32_t)(REG32(ADC_BASE + 0x04) & 0x0FFFu);

        // Setpoint: 1.65 V (2048) for t < 5 ms (50 ticks), then 2.30 V (2854) for t >= 5 ms
        int32_t sp = (t < 50u) ? 2048 : 2854;
        int32_t err = sp - adc;
        integ += (err * 3) / 16;
        if (integ < 0) integ = 0;
        if (integ > 32 * 256) integ = 32 * 256;
        int32_t u = (integ + (err * 3) / 4) >> 8;
        if (u < 0) u = 0;
        if (u > 32) u = 32;

        // Build u-bit high mask out of 32 bits and push to PIO0 TXF0 if room
        uint32_t pat = (u == 0) ? 0u : (u >= 32 ? 0xFFFFFFFFu : ((1u << (uint32_t)u) - 1u));
        if ((REG32(PIO0_BASE + 0x004) & (1u << 16)) == 0u) {
            REG32(PIO0_BASE + 0x010) = pat;
        }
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
