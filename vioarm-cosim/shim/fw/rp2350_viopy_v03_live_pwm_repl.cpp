// VioPy 0.3 — Bare-metal C++17 OOP Python Interpreter with `def` functions, `return`,
// `global`, hardware `pwm()`, `adc_mv()`, `timer_us()`, `mem32_read/write`, and
// concurrent PL011 UART0 interactive REPL + 4 kHz TIMER1 closed-loop PWM PID controller.
// Target: Raspberry Pi Pico 2 (RP2350, ARM Cortex-M33 @ 150 MHz + FPv5 FPU), zero heap.

#include <stdint.h>
#include <stddef.h>

static volatile uint32_t g_timer_ticks = 0;

static inline volatile uint32_t &reg32(uint32_t addr) {
    return *reinterpret_cast<volatile uint32_t *>(addr);
}

static constexpr uint32_t SCB_CPACR     = 0xE000ED88u;
static constexpr uint32_t NVIC_ISER0    = 0xE000E100u;
static constexpr uint32_t CLOCKS_BASE   = 0x40010000u;
static constexpr uint32_t RESETS_BASE   = 0x40020000u;
static constexpr uint32_t IO_BANK0_BASE = 0x40028000u;
static constexpr uint32_t XOSC_BASE     = 0x40048000u;
static constexpr uint32_t PLL_SYS_BASE  = 0x40050000u;
static constexpr uint32_t UART0_BASE    = 0x40070000u;
static constexpr uint32_t ADC_BASE      = 0x400A0000u;
static constexpr uint32_t PWM_BASE      = 0x400A8000u;
static constexpr uint32_t TIMER1_BASE   = 0x400B8000u;
static constexpr uint32_t SIO_BASE      = 0xD0000000u;

extern "C" {
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
using InitFn = void (*)();
extern InitFn __init_array_start[], __init_array_end[];
void Reset_Handler(void);
void HardFault_Handler(void) { while (1) {} }
void Default_Handler(void) { while (1) {} }

void TIMER1_IRQ_0_Handler(void) {
    reg32(TIMER1_BASE + 0x3000u + 0x3Cu) = 1u; // W1C INTR.ALARM_0
    uint32_t now = reg32(TIMER1_BASE + 0x28u);
    reg32(TIMER1_BASE + 0x10u) = now + 250u;   // 250 us (4 kHz)
    g_timer_ticks = g_timer_ticks + 1u;
}

void *memset(void *dst, int c, size_t n) {
    auto *p = static_cast<uint8_t *>(dst);
    for (size_t i = 0; i < n; ++i) p[i] = static_cast<uint8_t>(c);
    return dst;
}
void *memcpy(void *dst, const void *src, size_t n) {
    auto *d = static_cast<uint8_t *>(dst);
    auto *s = static_cast<const uint8_t *>(src);
    for (size_t i = 0; i < n; ++i) d[i] = s[i];
    return dst;
}
}

__attribute__((section(".isr_vector"), used))
const uint32_t g_vectors[64] = {
    reinterpret_cast<uint32_t>(&_estack),            // 0: SP
    reinterpret_cast<uint32_t>(Reset_Handler),       // 1: Reset
    reinterpret_cast<uint32_t>(Default_Handler),     // 2: NMI
    reinterpret_cast<uint32_t>(HardFault_Handler),   // 3: HardFault
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,              // 4..15
    0, 0, 0, 0,                                      // IRQ 0..3
    reinterpret_cast<uint32_t>(TIMER1_IRQ_0_Handler),// IRQ 4 (index 20)
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                    // IRQ 5..14
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,                    // IRQ 15..24
    0, 0, 0, 0, 0, 0, 0, 0,                          // IRQ 25..32
    0,
};

// ============================================================================
// 1. RP2350 Hardware OOP Drivers (PL011 UART0, SIO GPIO, 12-Slice PWM, ADC0)
// ============================================================================

class Pl011Uart {
    uint32_t base_;
public:
    explicit Pl011Uart(uint32_t base) : base_(base) {}

    void init() const {
        reg32(base_ + 0x24u) = 81u; // IBRD (115200 @ 150 MHz)
        reg32(base_ + 0x28u) = 24u; // FBRD
        reg32(base_ + 0x2Cu) = (3u << 5) | (1u << 4); // 8N1 | FEN (32-byte HW RX FIFO)
        reg32(base_ + 0x30u) = (1u << 9) | (1u << 8) | 1u; // RXE | TXE | UARTEN
    }

    void putc(char c) const {
        while ((reg32(base_ + 0x18u) & (1u << 5)) != 0u) {} // wait !TXFF
        reg32(base_ + 0x00u) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    }

    bool try_getc(char &out) const {
        if ((reg32(base_ + 0x18u) & (1u << 4)) != 0u) return false; // UARTFR.RXFE
        out = static_cast<char>(reg32(base_ + 0x00u) & 0xFFu);
        return true;
    }

    void puts(const char *s) const { while (*s) putc(*s++); }
    void write_slice(const char *s, size_t n) const { for (size_t i = 0; i < n; ++i) putc(s[i]); }

    void put_int(int32_t v) const {
        if (v < 0) {
            putc('-');
            if (v == (-2147483647 - 1)) { puts("2147483648"); return; }
            v = -v;
        }
        char buf[12]; int len = 0;
        do { buf[len++] = static_cast<char>('0' + (v % 10)); v /= 10; } while (v > 0);
        while (len--) putc(buf[len]);
    }

    void put_hex(uint32_t v) const {
        static const char kHex[] = "0123456789abcdef";
        puts("0x");
        for (int shift = 28; shift >= 0; shift -= 4) {
            putc(kHex[(v >> shift) & 0xFu]);
        }
    }

    void put_float(float f) const {
        if (f < 0.0f) { putc('-'); f = -f; }
        int32_t whole = static_cast<int32_t>(f);
        int32_t frac  = static_cast<int32_t>((f - static_cast<float>(whole)) * 1000.0f + 0.5f);
        if (frac >= 1000) { whole += 1; frac -= 1000; }
        put_int(whole);
        putc('.');
        putc(static_cast<char>('0' + (frac / 100) % 10));
        putc(static_cast<char>('0' + (frac / 10) % 10));
        putc(static_cast<char>('0' + frac % 10));
    }
};

class Rp2350Gpio {
public:
    void init_output(uint32_t pin) const {
        if (pin >= 30u) return;
        reg32(IO_BANK0_BASE + pin * 8u + 4u) = 5u; // FUNCSEL = SIO
        reg32(SIO_BASE + 0x38u) = (1u << pin);     // GPIO_OE_SET
    }
    void write_pin(uint32_t pin, bool high) const {
        if (pin >= 30u) return;
        reg32(SIO_BASE + (high ? 0x18u : 0x20u)) = (1u << pin);
    }
    bool read_pin(uint32_t pin) const {
        if (pin >= 30u) return false;
        return ((reg32(SIO_BASE + 0x10u) >> pin) & 1u) != 0u;
    }
};

class Rp2350Pwm {
    static constexpr uint32_t TOP = 999u; // 150 MHz / 1000 = 150 kHz PWM
public:
    void init_slice0() const {
        // GP0 -> PWM0_A (FUNCSEL=4), GP1 -> PWM0_B (FUNCSEL=4)
        reg32(IO_BANK0_BASE + 0u * 8u + 4u) = 4u;
        reg32(IO_BANK0_BASE + 1u * 8u + 4u) = 4u;
        reg32(PWM_BASE + 0x04u) = (15u << 4); // CH0_DIV = 15.0 (10 kHz PWM)
        reg32(PWM_BASE + 0x10u) = TOP;       // CH0_TOP = 999
        reg32(PWM_BASE + 0x0Cu) = 500u;      // 50% initial duty on CH0_A
        reg32(PWM_BASE + 0x00u) = 1u;        // CH0_CSR.EN = 1
    }

    void set_duty_pct(uint32_t ch, float pct) const {
        if (pct < 0.0f) pct = 0.0f;
        if (pct > 100.0f) pct = 100.0f;
        uint32_t cc = static_cast<uint32_t>(pct * (static_cast<float>(TOP + 1u) / 100.0f) + 0.5f);
        if (cc > TOP + 1u) cc = TOP + 1u;
        uint32_t cur = reg32(PWM_BASE + 0x0Cu);
        if (ch == 0u) cur = (cur & 0xFFFF0000u) | (cc & 0xFFFFu);
        else          cur = (cur & 0x0000FFFFu) | ((cc & 0xFFFFu) << 16);
        reg32(PWM_BASE + 0x0Cu) = cur;
    }
};

class Rp2350Adc {
public:
    void init() const {
        reg32(ADC_BASE + 0x00u) = 1u; // CS.EN = 1
    }
    float read_mv(uint32_t ch) const {
        reg32(ADC_BASE + 0x00u) = ((ch & 7u) << 12) | (1u << 2) | 1u; // AINSEL | START_ONCE | EN
        while ((reg32(ADC_BASE + 0x00u) & (1u << 8)) == 0u) {}        // READY
        return static_cast<float>(reg32(ADC_BASE + 0x04u) & 0x0FFFu) * (3300.0f / 4095.0f);
    }
};

static Pl011Uart  g_uart0(UART0_BASE);
static Rp2350Gpio g_gpio;
static Rp2350Pwm  g_pwm;
static Rp2350Adc  g_adc;

// ============================================================================
// 2. VioPy v0.3 Value, Symbol Table, Function Table & Lexer (Zero Heap)
// ============================================================================

struct StrSlice {
    const char *ptr = nullptr;
    size_t len = 0;
    bool eq(const char *lit) const {
        size_t i = 0;
        while (lit[i] != '\0') { if (i >= len || ptr[i] != lit[i]) return false; ++i; }
        return i == len;
    }
};

struct IdentName {
    static constexpr size_t CAP = 16;
    char buf[CAP]{};
    uint8_t len = 0;

    void assign(const char *p, size_t n) {
        if (n >= CAP) n = CAP - 1;
        for (size_t i = 0; i < n; ++i) buf[i] = p[i];
        buf[n] = '\0';
        len = static_cast<uint8_t>(n);
    }
    bool eq(const IdentName &o) const {
        if (len != o.len) return false;
        for (uint8_t i = 0; i < len; ++i) if (buf[i] != o.buf[i]) return false;
        return true;
    }
    bool eq(const char *lit) const {
        size_t i = 0;
        while (lit[i] != '\0') { if (i >= len || buf[i] != lit[i]) return false; ++i; }
        return i == len;
    }
};

struct Value {
    enum Kind : uint8_t { None, Int, Float, Bool, Str, Hex } kind = None;
    int32_t i = 0;
    float f = 0.0f;
    StrSlice s{};

    static Value none() { return Value{}; }
    static Value from_int(int32_t v) { Value r; r.kind = Int; r.i = v; return r; }
    static Value from_float(float v) { Value r; r.kind = Float; r.f = v; return r; }
    static Value from_bool(bool b) { Value r; r.kind = Bool; r.i = b ? 1 : 0; return r; }
    static Value from_str(StrSlice sl) { Value r; r.kind = Str; r.s = sl; return r; }
    static Value from_hex(uint32_t v) { Value r; r.kind = Hex; r.i = static_cast<int32_t>(v); return r; }

    bool is_float() const { return kind == Float; }
    float as_float() const { return kind == Float ? f : static_cast<float>(i); }
    bool truthy() const {
        if (kind == None) return false;
        if (kind == Float) return f != 0.0f;
        if (kind == Str) return s.len > 0;
        return i != 0;
    }

    void print(const Pl011Uart &u) const {
        switch (kind) {
            case None:  u.puts("None"); break;
            case Int:   u.put_int(i); break;
            case Float: u.put_float(f); break;
            case Bool:  u.puts(i ? "True" : "False"); break;
            case Str:   u.write_slice(s.ptr, s.len); break;
            case Hex:   u.put_hex(static_cast<uint32_t>(i)); break;
        }
    }
};

struct VarSlot { IdentName name; Value val; };

struct Frame {
    static constexpr size_t MAX_VARS = 24;
    static constexpr size_t MAX_GLOBALS_DECL = 8;
    VarSlot vars[MAX_VARS]{};
    uint8_t count = 0;
    IdentName global_decls[MAX_GLOBALS_DECL]{};
    uint8_t global_count = 0;

    Value *find(const IdentName &name) {
        for (uint8_t i = 0; i < count; ++i) if (vars[i].name.eq(name)) return &vars[i].val;
        return nullptr;
    }
    void set(const IdentName &name, Value v) {
        if (Value *p = find(name)) { *p = v; return; }
        if (count < MAX_VARS) { vars[count].name = name; vars[count].val = v; ++count; }
    }
    void mark_global(const IdentName &name) {
        for (uint8_t i = 0; i < global_count; ++i) if (global_decls[i].eq(name)) return;
        if (global_count < MAX_GLOBALS_DECL) global_decls[global_count++] = name;
    }
    bool is_global_decl(const IdentName &name) const {
        for (uint8_t i = 0; i < global_count; ++i) if (global_decls[i].eq(name)) return true;
        return false;
    }
};

struct FuncDef {
    static constexpr size_t MAX_PARAMS = 6;
    static constexpr size_t MAX_BODY = 384;
    IdentName name{};
    IdentName params[MAX_PARAMS]{};
    uint8_t nparams = 0;
    char body[MAX_BODY]{};
    uint16_t body_len = 0;
};

enum class TokKind : uint8_t {
    Eof, Int, Float, Str, Ident,
    Plus, Minus, Star, Slash, SlashSlash, Percent,
    Amp, Pipe, Caret, LShift, RShift,
    Eq, EqEq, NotEq, Lt, Le, Gt, Ge,
    LParen, RParen, Comma, Colon,
    KwAnd, KwOr, KwNot, KwTrue, KwFalse, KwNone
};

struct Token {
    TokKind kind = TokKind::Eof;
    int32_t ival = 0;
    float fval = 0.0f;
    StrSlice str{};
    IdentName ident{};
};

class ExprLexer {
    const char *p_;
    const char *end_;
public:
    ExprLexer(const char *s, size_t n) : p_(s), end_(s + n) {}

    static bool is_digit(char c) { return c >= '0' && c <= '9'; }
    static bool is_hex(char c) { return is_digit(c) || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
    static uint32_t hex_val(char c) {
        if (is_digit(c)) return static_cast<uint32_t>(c - '0');
        if (c >= 'a' && c <= 'f') return static_cast<uint32_t>(c - 'a' + 10);
        return static_cast<uint32_t>(c - 'A' + 10);
    }
    static bool is_alpha(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }

    Token next() {
        while (p_ < end_ && (*p_ == ' ' || *p_ == '\t')) ++p_;
        Token t;
        if (p_ >= end_) return t;
        char c = *p_;

        if (c == '0' && p_ + 1 < end_ && (p_[1] == 'x' || p_[1] == 'X')) {
            p_ += 2;
            uint32_t v = 0;
            while (p_ < end_ && is_hex(*p_)) { v = (v << 4) | hex_val(*p_++); }
            t.kind = TokKind::Int;
            t.ival = static_cast<int32_t>(v);
            return t;
        }
        if (is_digit(c)) {
            int32_t v = 0;
            while (p_ < end_ && is_digit(*p_)) { v = v * 10 + (*p_++ - '0'); }
            if (p_ < end_ && *p_ == '.') {
                ++p_;
                float f = static_cast<float>(v);
                float scale = 0.1f;
                while (p_ < end_ && is_digit(*p_)) {
                    f += static_cast<float>(*p_++ - '0') * scale;
                    scale *= 0.1f;
                }
                t.kind = TokKind::Float;
                t.fval = f;
                return t;
            }
            t.kind = TokKind::Int;
            t.ival = v;
            return t;
        }
        if (c == '\'' || c == '"') {
            char q = *p_++;
            const char *st = p_;
            while (p_ < end_ && *p_ != q) ++p_;
            t.kind = TokKind::Str;
            t.str = StrSlice{st, static_cast<size_t>(p_ - st)};
            if (p_ < end_) ++p_;
            return t;
        }
        if (is_alpha(c)) {
            const char *st = p_;
            while (p_ < end_ && (is_alpha(*p_) || is_digit(*p_))) ++p_;
            StrSlice sl{st, static_cast<size_t>(p_ - st)};
            if (sl.eq("and"))   { t.kind = TokKind::KwAnd; return t; }
            if (sl.eq("or"))    { t.kind = TokKind::KwOr; return t; }
            if (sl.eq("not"))   { t.kind = TokKind::KwNot; return t; }
            if (sl.eq("True"))  { t.kind = TokKind::KwTrue; return t; }
            if (sl.eq("False")) { t.kind = TokKind::KwFalse; return t; }
            if (sl.eq("None"))  { t.kind = TokKind::KwNone; return t; }
            t.kind = TokKind::Ident;
            t.ident.assign(sl.ptr, sl.len);
            return t;
        }
        ++p_;
        char nxt = (p_ < end_) ? *p_ : '\0';
        switch (c) {
            case '+': t.kind = TokKind::Plus; break;
            case '-': t.kind = TokKind::Minus; break;
            case '*': t.kind = TokKind::Star; break;
            case '/': if (nxt == '/') { ++p_; t.kind = TokKind::SlashSlash; } else t.kind = TokKind::Slash; break;
            case '%': t.kind = TokKind::Percent; break;
            case '&': t.kind = TokKind::Amp; break;
            case '|': t.kind = TokKind::Pipe; break;
            case '^': t.kind = TokKind::Caret; break;
            case '(': t.kind = TokKind::LParen; break;
            case ')': t.kind = TokKind::RParen; break;
            case ',': t.kind = TokKind::Comma; break;
            case ':': t.kind = TokKind::Colon; break;
            case '=': if (nxt == '=') { ++p_; t.kind = TokKind::EqEq; } else t.kind = TokKind::Eq; break;
            case '!': if (nxt == '=') { ++p_; t.kind = TokKind::NotEq; } break;
            case '<':
                if (nxt == '=') { ++p_; t.kind = TokKind::Le; }
                else if (nxt == '<') { ++p_; t.kind = TokKind::LShift; }
                else t.kind = TokKind::Lt;
                break;
            case '>':
                if (nxt == '=') { ++p_; t.kind = TokKind::Ge; }
                else if (nxt == '>') { ++p_; t.kind = TokKind::RShift; }
                else t.kind = TokKind::Gt;
                break;
            default: break;
        }
        return t;
    }
};

// ============================================================================
// 3. VioPy v0.3 Interpreter (`def`, `return`, `global`, `pwm()`, Live REPL)
// ============================================================================

struct Line {
    uint8_t indent = 0;
    const char *text = nullptr;
    uint16_t len = 0;
};

class VioPyV03 {
    static constexpr size_t MAX_LINES = 48;
    static constexpr size_t MAX_FUNCS = 10;
    static constexpr size_t MAX_DEPTH = 6;

    const Pl011Uart  &uart_;
    const Rp2350Gpio &gpio_;
    const Rp2350Pwm  &pwm_;
    const Rp2350Adc  &adc_;

    Frame globals_{};
    FuncDef funcs_[MAX_FUNCS]{};
    uint8_t nfuncs_ = 0;
    bool quit_ = false;

    struct CallState {
        Frame *local = nullptr;
        bool returned = false;
        Value ret_val = Value::none();
        uint8_t depth = 0;
    };

    Value lookup_var(const IdentName &id, CallState &cs) {
        if (cs.local && !cs.local->is_global_decl(id)) {
            if (Value *p = cs.local->find(id)) return *p;
        }
        if (Value *p = globals_.find(id)) return *p;
        return Value::none();
    }

    void store_var(const IdentName &id, Value v, CallState &cs) {
        if (cs.local && !cs.local->is_global_decl(id)) {
            cs.local->set(id, v);
        } else {
            globals_.set(id, v);
        }
    }

    FuncDef *find_func(const IdentName &name) {
        for (uint8_t i = 0; i < nfuncs_; ++i) {
            if (funcs_[i].name.eq(name)) return &funcs_[i];
        }
        return nullptr;
    }

    struct Parser {
        VioPyV03 &vm;
        CallState &cs;
        ExprLexer lex;
        Token cur;
        Parser(VioPyV03 &v, CallState &c, const char *s, size_t n) : vm(v), cs(c), lex(s, n) { cur = lex.next(); }
        void bump() { cur = lex.next(); }

        Value parse_expr() { return parse_or(); }
        Value parse_or() {
            Value v = parse_and();
            while (cur.kind == TokKind::KwOr) { bump(); Value r = parse_and(); v = Value::from_bool(v.truthy() || r.truthy()); }
            return v;
        }
        Value parse_and() {
            Value v = parse_not();
            while (cur.kind == TokKind::KwAnd) { bump(); Value r = parse_not(); v = Value::from_bool(v.truthy() && r.truthy()); }
            return v;
        }
        Value parse_not() {
            if (cur.kind == TokKind::KwNot) { bump(); return Value::from_bool(!parse_not().truthy()); }
            return parse_cmp();
        }
        Value parse_cmp() {
            Value l = parse_bitor();
            while (cur.kind == TokKind::EqEq || cur.kind == TokKind::NotEq ||
                   cur.kind == TokKind::Lt   || cur.kind == TokKind::Le    ||
                   cur.kind == TokKind::Gt   || cur.kind == TokKind::Ge) {
                TokKind op = cur.kind; bump();
                Value r = parse_bitor();
                bool flt = l.is_float() || r.is_float();
                float lf = l.as_float(), rf = r.as_float();
                bool eq_val = false;
                if (l.kind == Value::None || r.kind == Value::None) {
                    eq_val = (l.kind == Value::None && r.kind == Value::None);
                } else if (l.kind == Value::Str || r.kind == Value::Str) {
                    eq_val = (l.kind == Value::Str && r.kind == Value::Str && l.s.len == r.s.len);
                    for (size_t k = 0; eq_val && k < l.s.len; ++k) {
                        if (l.s.ptr[k] != r.s.ptr[k]) eq_val = false;
                    }
                } else {
                    eq_val = flt ? (lf == rf) : (l.i == r.i);
                }
                bool res = false;
                if (op == TokKind::EqEq)  res = eq_val;
                if (op == TokKind::NotEq) res = !eq_val;
                if (op == TokKind::Lt)    res = flt ? (lf <  rf) : (l.i <  r.i);
                if (op == TokKind::Le)    res = flt ? (lf <= rf) : (l.i <= r.i);
                if (op == TokKind::Gt)    res = flt ? (lf >  rf) : (l.i >  r.i);
                if (op == TokKind::Ge)    res = flt ? (lf >= rf) : (l.i >= r.i);
                l = Value::from_bool(res);
            }
            return l;
        }
        Value parse_bitor() {
            Value v = parse_bitxor();
            while (cur.kind == TokKind::Pipe) { bump(); Value r = parse_bitxor(); v = Value::from_int(v.i | r.i); }
            return v;
        }
        Value parse_bitxor() {
            Value v = parse_bitand();
            while (cur.kind == TokKind::Caret) { bump(); Value r = parse_bitand(); v = Value::from_int(v.i ^ r.i); }
            return v;
        }
        Value parse_bitand() {
            Value v = parse_shift();
            while (cur.kind == TokKind::Amp) { bump(); Value r = parse_shift(); v = Value::from_int(v.i & r.i); }
            return v;
        }
        Value parse_shift() {
            Value v = parse_add();
            while (cur.kind == TokKind::LShift || cur.kind == TokKind::RShift) {
                TokKind op = cur.kind; bump();
                Value r = parse_add();
                uint32_t sh = static_cast<uint32_t>(r.i) & 31u;
                v = (op == TokKind::LShift)
                    ? Value::from_int(static_cast<int32_t>(static_cast<uint32_t>(v.i) << sh))
                    : Value::from_int(static_cast<int32_t>(static_cast<uint32_t>(v.i) >> sh));
            }
            return v;
        }
        Value parse_add() {
            Value v = parse_mul();
            while (cur.kind == TokKind::Plus || cur.kind == TokKind::Minus) {
                TokKind op = cur.kind; bump();
                Value r = parse_mul();
                if (v.is_float() || r.is_float()) {
                    v = Value::from_float(op == TokKind::Plus ? (v.as_float() + r.as_float())
                                                              : (v.as_float() - r.as_float()));
                } else {
                    uint32_t lu = static_cast<uint32_t>(v.i), ru = static_cast<uint32_t>(r.i);
                    v = Value::from_int(static_cast<int32_t>(op == TokKind::Plus ? (lu + ru) : (lu - ru)));
                }
            }
            return v;
        }
        Value parse_mul() {
            Value v = parse_unary();
            while (cur.kind == TokKind::Star || cur.kind == TokKind::Slash ||
                   cur.kind == TokKind::SlashSlash || cur.kind == TokKind::Percent) {
                TokKind op = cur.kind; bump();
                Value r = parse_unary();
                if (op == TokKind::Slash) {
                    float d = r.as_float();
                    v = Value::from_float(d != 0.0f ? (v.as_float() / d) : 0.0f);
                } else if (v.is_float() || r.is_float()) {
                    float lf = v.as_float(), rf = r.as_float();
                    if (op == TokKind::Star) {
                        v = Value::from_float(lf * rf);
                    } else if (rf == 0.0f) {
                        v = Value::from_float(0.0f);
                    } else {
                        float qf = lf / rf;
                        int32_t qi = static_cast<int32_t>(qf);
                        if (static_cast<float>(qi) > qf) --qi;
                        float fl = static_cast<float>(qi);
                        v = Value::from_float(op == TokKind::SlashSlash ? fl : (lf - fl * rf));
                    }
                } else if (op == TokKind::Star) {
                    v = Value::from_int(static_cast<int32_t>(static_cast<uint32_t>(v.i) * static_cast<uint32_t>(r.i)));
                } else if (op == TokKind::SlashSlash) {
                    v = Value::from_int((r.i == 0 || (v.i == (-2147483647 - 1) && r.i == -1)) ? 0 : (v.i / r.i));
                } else {
                    v = Value::from_int((r.i == 0 || (v.i == (-2147483647 - 1) && r.i == -1)) ? 0 : (v.i % r.i));
                }
            }
            return v;
        }
        Value parse_unary() {
            if (cur.kind == TokKind::Minus) {
                bump(); Value v = parse_unary();
                return v.is_float() ? Value::from_float(-v.f)
                                    : Value::from_int(static_cast<int32_t>(0u - static_cast<uint32_t>(v.i)));
            }
            if (cur.kind == TokKind::Plus) { bump(); return parse_unary(); }
            return parse_primary();
        }
        Value parse_primary() {
            if (cur.kind == TokKind::Int)     { int32_t v = cur.ival; bump(); return Value::from_int(v); }
            if (cur.kind == TokKind::Float)   { float v = cur.fval; bump(); return Value::from_float(v); }
            if (cur.kind == TokKind::Str)     { StrSlice s = cur.str; bump(); return Value::from_str(s); }
            if (cur.kind == TokKind::KwTrue)  { bump(); return Value::from_bool(true); }
            if (cur.kind == TokKind::KwFalse) { bump(); return Value::from_bool(false); }
            if (cur.kind == TokKind::KwNone)  { bump(); return Value::none(); }
            if (cur.kind == TokKind::LParen) {
                bump(); Value v = parse_expr();
                if (cur.kind == TokKind::RParen) bump();
                return v;
            }
            if (cur.kind == TokKind::Ident) {
                IdentName id = cur.ident;
                bump();
                if (cur.kind == TokKind::LParen) {
                    bump();
                    Value args[6];
                    uint8_t nargs = 0;
                    while (cur.kind != TokKind::RParen && cur.kind != TokKind::Eof) {
                        Value a = parse_expr();
                        if (nargs < 6) args[nargs++] = a;
                        if (cur.kind == TokKind::Comma) bump();
                        else if (cur.kind != TokKind::RParen) break;
                    }
                    if (cur.kind == TokKind::RParen) bump();
                    return vm.call_func(id, args, nargs, cs);
                }
                return vm.lookup_var(id, cs);
            }
            return Value::none();
        }
    };

    Value eval_expr(const char *s, size_t n, CallState &cs) {
        Parser p(*this, cs, s, n);
        return p.parse_expr();
    }

    Value call_func(const IdentName &name, const Value *args, uint8_t nargs, CallState &caller_cs) {
        // User-defined `def` functions take priority
        if (FuncDef *fn = find_func(name)) {
            if (caller_cs.depth >= MAX_DEPTH) return Value::none();
            Frame local_frame{};
            for (uint8_t i = 0; i < fn->nparams && i < nargs; ++i) {
                local_frame.set(fn->params[i], args[i]);
            }
            CallState child{};
            child.local = &local_frame;
            child.depth = static_cast<uint8_t>(caller_cs.depth + 1u);
            run_chunk_in(fn->body, false, child);
            return child.returned ? child.ret_val : Value::none();
        }
        // Built-ins
        if (name.eq("print")) {
            for (uint8_t i = 0; i < nargs; ++i) {
                if (i) uart_.putc(' ');
                args[i].print(uart_);
            }
            uart_.putc('\n');
            return Value::none();
        }
        if (name.eq("hex") && nargs >= 1) {
            return Value::from_hex(static_cast<uint32_t>(args[0].i));
        }
        if (name.eq("mem32_read") && nargs >= 1) {
            uint32_t addr = static_cast<uint32_t>(args[0].i);
            if ((addr & 3u) != 0u) return Value::none();
            return Value::from_int(static_cast<int32_t>(reg32(addr)));
        }
        if (name.eq("mem32_write") && nargs >= 2) {
            uint32_t addr = static_cast<uint32_t>(args[0].i);
            if ((addr & 3u) != 0u) return Value::none();
            reg32(addr) = static_cast<uint32_t>(args[1].i);
            return Value::none();
        }
        if (name.eq("pwm") && nargs >= 2) {
            pwm_.set_duty_pct(static_cast<uint32_t>(args[0].i), args[1].as_float());
            return Value::none();
        }
        if (name.eq("adc_mv") && nargs >= 1) {
            return Value::from_float(adc_.read_mv(static_cast<uint32_t>(args[0].i)));
        }
        if (name.eq("led") && nargs >= 2) {
            gpio_.write_pin(static_cast<uint32_t>(args[0].i), args[1].truthy());
            return Value::none();
        }
        if (name.eq("read_pin") && nargs >= 1) {
            return Value::from_int(gpio_.read_pin(static_cast<uint32_t>(args[0].i)) ? 1 : 0);
        }
        if (name.eq("timer_us")) {
            return Value::from_int(static_cast<int32_t>(reg32(TIMER1_BASE + 0x28u)));
        }
        if (name.eq("abs") && nargs >= 1) {
            return args[0].is_float() ? Value::from_float(args[0].f < 0 ? -args[0].f : args[0].f)
                                      : Value::from_int(args[0].i < 0 ? -args[0].i : args[0].i);
        }
        if (name.eq("quit")) {
            quit_ = true;
            return Value::none();
        }
        return Value::none();
    }

    static bool starts_kw(const Line &ln, const char *kw, size_t &rest_off) {
        size_t k = 0;
        while (kw[k] != '\0') { if (k >= ln.len || ln.text[k] != kw[k]) return false; ++k; }
        if (k < ln.len && (ExprLexer::is_alpha(ln.text[k]) || ExprLexer::is_digit(ln.text[k]))) return false;
        rest_off = k;
        while (rest_off < ln.len && ln.text[rest_off] == ' ') ++rest_off;
        return true;
    }

    static size_t strip_colon(const char *s, size_t n) {
        while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == ':')) --n;
        return n;
    }

    static uint16_t skip_block(const Line *lines, uint16_t nlines, uint16_t idx, uint8_t min_indent) {
        while (idx < nlines && lines[idx].indent >= min_indent) ++idx;
        return idx;
    }

    uint16_t exec_block(const Line *lines, uint16_t nlines, uint16_t idx, uint8_t indent,
                        bool echo_expr, CallState &cs) {
        while (idx < nlines && lines[idx].indent == indent && !quit_ && !cs.returned) {
            const Line &ln = lines[idx];
            size_t off = 0;

            // `def name(p1, p2, ...):` — supports both single-line and multi-line bodies!
            if (starts_kw(ln, "def", off)) {
                ExprLexer lx(ln.text + off, ln.len - off);
                Token fname = lx.next();
                FuncDef *slot = find_func(fname.ident);
                if (!slot && nfuncs_ < MAX_FUNCS) slot = &funcs_[nfuncs_++];
                if (slot) {
                    slot->name = fname.ident;
                    slot->nparams = 0;
                    slot->body_len = 0;
                    Token tk = lx.next(); // '('
                    if (tk.kind == TokKind::LParen) {
                        tk = lx.next();
                        while (tk.kind == TokKind::Ident && slot->nparams < FuncDef::MAX_PARAMS) {
                            slot->params[slot->nparams++] = tk.ident;
                            tk = lx.next();
                            if (tk.kind == TokKind::Comma) tk = lx.next();
                        }
                    }
                    // Check for inline body after ':' (e.g. `def f(x): return x * 2`)
                    const char *colon = ln.text + off;
                    const char *end = ln.text + ln.len;
                    while (colon < end && *colon != ':') ++colon;
                    if (colon < end) ++colon;
                    while (colon < end && *colon == ' ') ++colon;
                    if (colon < end) {
                        size_t blen = static_cast<size_t>(end - colon);
                        if (blen + 2 >= FuncDef::MAX_BODY) blen = FuncDef::MAX_BODY - 2;
                        for (size_t i = 0; i < blen; ++i) slot->body[i] = colon[i];
                        slot->body[blen] = '\n';
                        slot->body[blen + 1] = '\0';
                        slot->body_len = static_cast<uint16_t>(blen + 1);
                        ++idx;
                        continue;
                    }
                    // Multi-line indented body
                    uint16_t body = idx + 1;
                    uint8_t bind = (body < nlines) ? lines[body].indent : static_cast<uint8_t>(indent + 1u);
                    uint16_t after = skip_block(lines, nlines, body, bind);
                    size_t pos = 0;
                    for (uint16_t k = body; k < after; ++k) {
                        uint8_t rel = (lines[k].indent >= bind) ? static_cast<uint8_t>(lines[k].indent - bind) : 0u;
                        for (uint8_t sp = 0; sp < rel && pos + 2 < FuncDef::MAX_BODY; ++sp) slot->body[pos++] = ' ';
                        for (uint16_t j = 0; j < lines[k].len && pos + 2 < FuncDef::MAX_BODY; ++j) {
                            slot->body[pos++] = lines[k].text[j];
                        }
                        if (pos + 1 < FuncDef::MAX_BODY) slot->body[pos++] = '\n';
                    }
                    slot->body[pos] = '\0';
                    slot->body_len = static_cast<uint16_t>(pos);
                    idx = after;
                    continue;
                }
                ++idx;
                continue;
            }

            // `global a, b, c`
            if (starts_kw(ln, "global", off)) {
                if (cs.local) {
                    ExprLexer lx(ln.text + off, ln.len - off);
                    Token tk = lx.next();
                    while (tk.kind == TokKind::Ident) {
                        cs.local->mark_global(tk.ident);
                        tk = lx.next();
                        if (tk.kind == TokKind::Comma) tk = lx.next();
                    }
                }
                ++idx;
                continue;
            }

            // `return [expr]`
            if (starts_kw(ln, "return", off)) {
                cs.ret_val = (off < ln.len) ? eval_expr(ln.text + off, ln.len - off, cs) : Value::none();
                cs.returned = true;
                return idx + 1;
            }

            // `if / elif / else`
            if (starts_kw(ln, "if", off)) {
                bool taken = false;
                uint16_t cur = idx;
                while (cur < nlines && lines[cur].indent == indent) {
                    const Line &cl = lines[cur];
                    size_t coff = 0;
                    bool is_if   = (cur == idx) && starts_kw(cl, "if", coff);
                    bool is_elif = (cur > idx)  && starts_kw(cl, "elif", coff);
                    bool is_else = (cur > idx)  && starts_kw(cl, "else", coff);
                    if (!is_if && !is_elif && !is_else) break;
                    bool cond = false;
                    if (!taken) {
                        if (is_else) cond = true;
                        else {
                            size_t elen = strip_colon(cl.text + coff, cl.len - coff);
                            cond = eval_expr(cl.text + coff, elen, cs).truthy();
                        }
                    }
                    uint16_t body = cur + 1;
                    uint8_t bind = (body < nlines) ? lines[body].indent : static_cast<uint8_t>(indent + 1u);
                    if (cond) { taken = true; cur = exec_block(lines, nlines, body, bind, false, cs); }
                    else      { cur = skip_block(lines, nlines, body, bind); }
                    if (cs.returned) return cur;
                }
                idx = cur;
                continue;
            }

            // `for var in range(start, stop):`
            if (starts_kw(ln, "for", off)) {
                ExprLexer lx(ln.text + off, ln.len - off);
                Token var = lx.next();
                const char *p = ln.text + off;
                const char *end = ln.text + ln.len;
                while (p < end && *p != '(') ++p;
                if (p < end) ++p;
                const char *rp = end;
                while (rp > p && rp[-1] != ')') --rp;
                if (rp > p) --rp;
                const char *comma = p;
                while (comma < rp && *comma != ',') ++comma;
                int32_t start = 0, stop = 0;
                if (comma < rp) {
                    start = eval_expr(p, static_cast<size_t>(comma - p), cs).i;
                    stop  = eval_expr(comma + 1, static_cast<size_t>(rp - (comma + 1)), cs).i;
                } else {
                    stop  = eval_expr(p, static_cast<size_t>(rp - p), cs).i;
                }
                uint16_t body = idx + 1;
                uint8_t bind = (body < nlines) ? lines[body].indent : static_cast<uint8_t>(indent + 1u);
                uint16_t after = skip_block(lines, nlines, body, bind);
                for (int32_t v = start; v < stop && !quit_ && !cs.returned; ++v) {
                    store_var(var.ident, Value::from_int(v), cs);
                    exec_block(lines, nlines, body, bind, false, cs);
                }
                idx = after;
                continue;
            }

            ExprLexer lx(ln.text, ln.len);
            Token t0 = lx.next();
            Token t1 = lx.next();
            if (t0.kind == TokKind::Ident && t1.kind == TokKind::Eq) {
                const char *eq = ln.text;
                while (*eq != '=') ++eq;
                ++eq;
                store_var(t0.ident, eval_expr(eq, static_cast<size_t>((ln.text + ln.len) - eq), cs), cs);
            } else {
                Value res = eval_expr(ln.text, ln.len, cs);
                if (echo_expr && res.kind != Value::None) {
                    res.print(uart_);
                    uart_.putc('\n');
                }
            }
            ++idx;
        }
        return idx;
    }

    void run_chunk_in(const char *src, bool echo_single, CallState &cs) {
        Line lines[MAX_LINES];
        uint16_t nlines = 0;
        const char *p = src;
        while (*p && nlines < MAX_LINES) {
            uint8_t ind = 0;
            while (*p == ' ') { ++ind; ++p; }
            const char *st = p;
            while (*p && *p != '\n' && *p != '\r') ++p;
            const char *en = p;
            while (en > st && en[-1] == ' ') --en;
            if (en > st && *st != '#') {
                lines[nlines++] = Line{ind, st, static_cast<uint16_t>(en - st)};
            }
            while (*p == '\r' || *p == '\n') ++p;
        }
        if (nlines > 0) {
            exec_block(lines, nlines, 0, lines[0].indent, echo_single && nlines == 1, cs);
        }
    }

    void run_global(const char *src, bool echo_single) {
        CallState top{};
        run_chunk_in(src, echo_single, top);
    }

public:
    VioPyV03(const Pl011Uart &u, const Rp2350Gpio &g, const Rp2350Pwm &p, const Rp2350Adc &a)
        : uart_(u), gpio_(g), pwm_(p), adc_(a) {}

    void run_live_pwm_pid_repl() {
        static const char kBootPy[] =
            "sp = 1550.0\n"
            "kp = 0.045\n"
            "ki = 0.018\n"
            "kd = 0.004\n"
            "integ = 55.0\n"
            "prev_err = 0.0\n"
            "u_pct = 55.0\n"
            "err = 0.0\n"
            "def clamp(x, lo, hi):\n"
            "    if x < lo:\n"
            "        return lo\n"
            "    if x > hi:\n"
            "        return hi\n"
            "    return x\n"
            "def pid_step(v_mv):\n"
            "    global integ, prev_err, u_pct, err\n"
            "    err = sp - v_mv\n"
            "    integ = clamp(integ + err * ki, 0.0, 100.0)\n"
            "    u_pct = clamp(integ + err * kp + (err - prev_err) * kd, 0.0, 100.0)\n"
            "    prev_err = err\n"
            "    pwm(0, u_pct)\n"
            "    if sp > 1800.0:\n"
            "        led(25, 1)\n"
            "    else:\n"
            "        led(25, 0)\n"
            "    return u_pct\n"
            "pwm(0, 55.0)\n";

        uart_.puts("VioPy 0.3 (def + pwm) Live RP2350 Pico 2 Controller + UART0 REPL\n");
        run_global(kBootPy, false);
        uart_.puts(">>> ");

        IdentName pid_fn_name;
        pid_fn_name.assign("pid_step", 8);

        char line[160];
        size_t pos = 0;
        uint32_t last_tick = g_timer_ticks;

        while (!quit_) {
            // 1. 4 kHz (250 us) Python `pid_step(adc_mv(0))` control tick
            uint32_t now = g_timer_ticks;
            if (now != last_tick) {
                last_tick = now;
                Value arg = Value::from_float(adc_.read_mv(0u));
                CallState top{};
                call_func(pid_fn_name, &arg, 1u, top);
            }

            // 2. Non-blocking UART0 IRQ-buffered REPL
            char c = 0;
            while (uart_.try_getc(c)) {
                if (c == '\r') continue;
                if (c == '\n') {
                    line[pos] = '\0';
                    if (pos > 0) {
                        uart_.write_slice(line, pos);
                        uart_.putc('\n');
                        run_global(line, true);
                    }
                    pos = 0;
                    if (!quit_) uart_.puts(">>> ");
                } else if ((c == '\b' || c == 0x7F) && pos > 0) {
                    --pos;
                } else if (pos + 1 < sizeof(line)) {
                    line[pos++] = c;
                }
            }
        }
        uart_.puts("Bye!\n");
    }
};

static void rp2350_clock_init_150mhz() {
    // Unreset all 29 RP2350 peripherals and wait for RESETS_DONE
    reg32(RESETS_BASE + 0x3000u + 0x00u) = 0x1FFFFFFFu;
    while ((reg32(RESETS_BASE + 0x08u) & 0x1FFFFFFFu) != 0x1FFFFFFFu) {}

    // XOSC 12 MHz -> PLL_SYS 150 MHz (12 * 125 / (5 * 2))
    reg32(XOSC_BASE + 0x00u) = 0x00FABAA0u;
    while ((reg32(XOSC_BASE + 0x04u) & (1u << 31)) == 0u) {}
    reg32(PLL_SYS_BASE + 0x00u) = 1u;
    reg32(PLL_SYS_BASE + 0x08u) = 125u;
    reg32(PLL_SYS_BASE + 0x04u) = 0u;
    reg32(PLL_SYS_BASE + 0x0Cu) = (5u << 16) | (2u << 12);
    while ((reg32(PLL_SYS_BASE + 0x00u) & (1u << 31)) == 0u) {}
    reg32(CLOCKS_BASE + 0x40u) = 0x00010000u; // CLK_SYS_DIV = 1.0
    reg32(CLOCKS_BASE + 0x3Cu) = 1u;          // CLK_SYS -> PLL_SYS
}

static void rp2350_timer1_init_250us() {
    reg32(TIMER1_BASE + 0x40u) = 1u; // INTE ALARM0
    reg32(NVIC_ISER0) = (1u << 4);   // NVIC IRQ 4 = TIMER1_IRQ_0
    reg32(TIMER1_BASE + 0x10u) = reg32(TIMER1_BASE + 0x28u) + 250u;
}

int main() {
    rp2350_clock_init_150mhz();
    g_uart0.init();
    g_gpio.init_output(25u); // Pico 2 onboard LED (co-sim PB9)
    g_pwm.init_slice0();     // 150 kHz hardware PWM on GP0 (co-sim PA0)
    g_adc.init();
    rp2350_timer1_init_250us();

    VioPyV03 py(g_uart0, g_gpio, g_pwm, g_adc);
    py.run_live_pwm_pid_repl();

    while (1) { __asm__ volatile ("wfi"); }
}

extern "C" void Reset_Handler(void) {
    reg32(SCB_CPACR) |= (0xFu << 20); // Enable Cortex-M33 FPv5 FPU
    __asm__ volatile ("dsb; isb");

    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;

    for (InitFn *fn = __init_array_start; fn < __init_array_end; ++fn) (*fn)();
    main();
    while (1) {}
}
