// VioPy 0.2 REPL — Bare-metal C++17 OOP Interactive Python REPL & Hardware Debugger
// Target: STM32F407 (Cortex-M4F + FPU), USART1 interactive RX/TX, zero heap.

#include <stdint.h>
#include <stddef.h>

static volatile uint32_t g_systick_ticks = 0;
static volatile uint8_t  g_uart_rx_buf[128];
static volatile uint8_t  g_uart_rx_head = 0;
static volatile uint8_t  g_uart_rx_tail = 0;

extern "C" {
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
using InitFn = void (*)();
extern InitFn __init_array_start[], __init_array_end[];
void Reset_Handler(void);
void HardFault_Handler(void) { while (1) {} }
void Default_Handler(void) { while (1) {} }
void SysTick_Handler(void) { g_systick_ticks = g_systick_ticks + 1u; }
void USART1_IRQHandler(void) {
    volatile uint32_t &sr = *reinterpret_cast<volatile uint32_t *>(0x40011000u);
    volatile uint32_t &dr = *reinterpret_cast<volatile uint32_t *>(0x40011004u);
    while (sr & (1u << 5)) {
        uint8_t b = static_cast<uint8_t>(dr & 0xFFu);
        uint8_t next = static_cast<uint8_t>((g_uart_rx_head + 1u) & 127u);
        if (next != g_uart_rx_tail) {
            g_uart_rx_buf[g_uart_rx_head] = b;
            g_uart_rx_head = next;
        }
    }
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
    reinterpret_cast<uint32_t>(&_estack),         // 0: SP
    reinterpret_cast<uint32_t>(Reset_Handler),    // 1: Reset
    reinterpret_cast<uint32_t>(Default_Handler),  // 2: NMI
    reinterpret_cast<uint32_t>(HardFault_Handler),// 3: HardFault
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,              // 4..14
    reinterpret_cast<uint32_t>(SysTick_Handler),  // 15: SysTick
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0,
    reinterpret_cast<uint32_t>(USART1_IRQHandler),// 53: IRQ 37 = USART1
};

static inline volatile uint32_t &reg32(uint32_t addr) {
    return *reinterpret_cast<volatile uint32_t *>(addr);
}

// ============================================================================
// 1. STM32F407 Hardware OOP Drivers (USART1 RX/TX, GPIOD, ADC1, DAC12)
// ============================================================================

class UartPort {
    uint32_t base_;
public:
    explicit UartPort(uint32_t base) : base_(base) {}

    void init() const {
        reg32(0x40023844u) |= (1u << 4); // RCC_APB2ENR.USART1EN
        reg32(base_ + 0x08u) = 139u;     // 115200 @ 16 MHz
        reg32(base_ + 0x0Cu) = (1u << 13) | (1u << 5) | (1u << 3) | (1u << 2); // UE | RXNEIE | TE | RE
        reg32(0xE000E104u) = (1u << 5);  // NVIC ISER1 bit 5 = IRQ 37 (USART1)
    }

    bool try_getc(char &out) const {
        if (g_uart_rx_tail == g_uart_rx_head) return false;
        out = static_cast<char>(g_uart_rx_buf[g_uart_rx_tail]);
        g_uart_rx_tail = static_cast<uint8_t>((g_uart_rx_tail + 1u) & 127u);
        return true;
    }

    void putc(char c) const {
        while ((reg32(base_ + 0x00u) & (1u << 7)) == 0u) {} // SR.TXE
        reg32(base_ + 0x04u) = static_cast<uint32_t>(static_cast<uint8_t>(c));
    }

    char getc() const {
        while ((reg32(base_ + 0x00u) & (1u << 5)) == 0u) {} // SR.RXNE
        return static_cast<char>(reg32(base_ + 0x04u) & 0xFFu);
    }

    size_t readline(char *buf, size_t cap) const {
        size_t n = 0;
        while (true) {
            char c = getc();
            if (c == '\r') continue;
            if (c == '\n') {
                buf[n] = '\0';
                return n;
            }
            if ((c == '\b' || c == 0x7F) && n > 0) {
                --n;
                continue;
            }
            if (n + 1 < cap) {
                buf[n++] = c;
            }
        }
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

class GpioPort {
    uint32_t base_;
    uint32_t rcc_bit_;
public:
    GpioPort(uint32_t base, uint32_t rcc_bit) : base_(base), rcc_bit_(rcc_bit) {}
    void init_outputs(uint32_t pin_mask) const {
        reg32(0x40023830u) |= (1u << rcc_bit_);
        for (uint32_t p = 0; p < 16; ++p) {
            if (pin_mask & (1u << p)) {
                uint32_t m = reg32(base_ + 0x00u);
                m &= ~(3u << (p * 2u));
                m |=  (1u << (p * 2u));
                reg32(base_ + 0x00u) = m;
            }
        }
    }
    void write_pin(uint32_t pin, bool high) const {
        if (pin >= 16u) return;
        reg32(base_ + 0x18u) = high ? (1u << pin) : (1u << (pin + 16u));
    }
    bool read_pin(uint32_t pin) const {
        if (pin >= 16u) return false;
        return ((reg32(base_ + 0x14u) >> pin) & 1u) != 0u;
    }
};

class Adc1Driver {
    uint32_t base_;
public:
    explicit Adc1Driver(uint32_t base) : base_(base) {}
    void init() const {
        reg32(0x40023844u) |= (1u << 8); // RCC_APB2ENR.ADC1EN
        reg32(base_ + 0x08u) = 1u;       // CR2.ADON
    }
    float read_mv(uint32_t ch) const {
        reg32(base_ + 0x34u) = (ch & 0x1Fu);       // SQR3
        reg32(base_ + 0x08u) = (1u << 30) | 1u;    // SWSTART | ADON
        while ((reg32(base_ + 0x00u) & 2u) == 0u) {} // SR.EOC
        return static_cast<float>(reg32(base_ + 0x4Cu) & 0x0FFFu) * (3300.0f / 4095.0f);
    }
};

class DacDriver {
    uint32_t base_;
public:
    explicit DacDriver(uint32_t base) : base_(base) {}
    void init() const {
        reg32(0x40023840u) |= (1u << 29);           // RCC_APB1ENR.DACEN
        reg32(base_ + 0x00u) = (1u << 0) | (1u << 16); // EN1 | EN2
    }
    void write_mv(uint32_t ch, float mv) const {
        if (mv < 0.0f) mv = 0.0f;
        if (mv > 3300.0f) mv = 3300.0f;
        uint32_t code = static_cast<uint32_t>(mv * (4095.0f / 3300.0f) + 0.5f);
        if (code > 4095u) code = 4095u;
        if (ch == 0u) reg32(base_ + 0x08u) = code; // DHR12R1
        else          reg32(base_ + 0x14u) = code; // DHR12R2
    }
};

static UartPort   g_uart1(0x40011000u);
static GpioPort   g_gpiod(0x40020C00u, 3u);
static Adc1Driver g_adc1(0x40012000u);
static DacDriver  g_dac(0x40007400u);

// ============================================================================
// 2. VioPy Fixed-Capacity Value, Symbol Table & Lexer (Zero Heap)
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

    void print(const UartPort &u) const {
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
    VarSlot vars[MAX_VARS]{};
    uint8_t count = 0;

    Value *find(const IdentName &name) {
        for (uint8_t i = 0; i < count; ++i) if (vars[i].name.eq(name)) return &vars[i].val;
        return nullptr;
    }
    void set(const IdentName &name, Value v) {
        if (Value *p = find(name)) { *p = v; return; }
        if (count < MAX_VARS) { vars[count].name = name; vars[count].val = v; ++count; }
    }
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
            case '<': if (nxt == '=') { ++p_; t.kind = TokKind::Le; }
                      else if (nxt == '<') { ++p_; t.kind = TokKind::LShift; }
                      else t.kind = TokKind::Lt;
                      break;
            case '>': if (nxt == '=') { ++p_; t.kind = TokKind::Ge; }
                      else if (nxt == '>') { ++p_; t.kind = TokKind::RShift; }
                      else t.kind = TokKind::Gt;
                      break;
            default: break;
        }
        return t;
    }
};

// ============================================================================
// 3. Interactive VioPy REPL Interpreter
// ============================================================================

struct Line {
    uint8_t indent = 0;
    const char *text = nullptr;
    uint16_t len = 0;
};

class ReplInterpreter {
    static constexpr size_t MAX_BLOCK_BUF = 512;
    static constexpr size_t MAX_LINES = 32;

    const UartPort   &uart_;
    const GpioPort   &gpio_;
    const Adc1Driver &adc_;
    const DacDriver  &dac_;
    Frame globals_{};
    Line lines_[MAX_LINES]{};
    uint16_t nlines_ = 0;
    bool quit_ = false;

    struct Parser {
        ReplInterpreter &vm;
        ExprLexer lex;
        Token cur;
        Parser(ReplInterpreter &v, const char *s, size_t n) : vm(v), lex(s, n) { cur = lex.next(); }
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
                bool res = false;
                if (op == TokKind::EqEq)  res = flt ? (lf == rf) : (l.i == r.i);
                if (op == TokKind::NotEq) res = flt ? (lf != rf) : (l.i != r.i);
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
                    v = Value::from_int(op == TokKind::Plus ? (v.i + r.i) : (v.i - r.i));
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
                    v = Value::from_float(op == TokKind::Star ? (lf * rf) : (rf != 0.0f ? (lf / rf) : 0.0f));
                } else if (op == TokKind::Star) {
                    v = Value::from_int(v.i * r.i);
                } else if (op == TokKind::SlashSlash) {
                    v = Value::from_int(r.i ? (v.i / r.i) : 0);
                } else {
                    v = Value::from_int(r.i ? (v.i % r.i) : 0);
                }
            }
            return v;
        }
        Value parse_unary() {
            if (cur.kind == TokKind::Minus) {
                bump(); Value v = parse_unary();
                return v.is_float() ? Value::from_float(-v.f) : Value::from_int(-v.i);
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
                    }
                    if (cur.kind == TokKind::RParen) bump();
                    return vm.call_builtin(id, args, nargs);
                }
                if (Value *p = vm.globals_.find(id)) return *p;
                return Value::none();
            }
            return Value::none();
        }
    };

    Value eval_expr(const char *s, size_t n) { Parser p(*this, s, n); return p.parse_expr(); }

    Value call_builtin(const IdentName &name, const Value *args, uint8_t nargs) {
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
            if ((addr & 3u) != 0u) {
                uart_.puts("ValueError: unaligned mem32_read\n");
                return Value::none();
            }
            return Value::from_int(static_cast<int32_t>(reg32(addr)));
        }
        if (name.eq("mem32_write") && nargs >= 2) {
            uint32_t addr = static_cast<uint32_t>(args[0].i);
            if ((addr & 3u) != 0u) {
                uart_.puts("ValueError: unaligned mem32_write\n");
                return Value::none();
            }
            reg32(addr) = static_cast<uint32_t>(args[1].i);
            return Value::none();
        }
        if (name.eq("led") && nargs >= 2) {
            gpio_.write_pin(static_cast<uint32_t>(args[0].i), args[1].truthy());
            return Value::none();
        }
        if (name.eq("read_pin") && nargs >= 1) {
            return Value::from_int(gpio_.read_pin(static_cast<uint32_t>(args[0].i)) ? 1 : 0);
        }
        if (name.eq("adc_mv") && nargs >= 1) {
            return Value::from_float(adc_.read_mv(static_cast<uint32_t>(args[0].i)));
        }
        if (name.eq("dac_mv") && nargs >= 2) {
            dac_.write_mv(static_cast<uint32_t>(args[0].i), args[1].as_float());
            return Value::none();
        }
        if (name.eq("abs") && nargs >= 1) {
            return args[0].is_float() ? Value::from_float(args[0].f < 0 ? -args[0].f : args[0].f)
                                      : Value::from_int(args[0].i < 0 ? -args[0].i : args[0].i);
        }
        if (name.eq("ticks")) {
            return Value::from_int(static_cast<int32_t>(g_systick_ticks));
        }
        if (name.eq("quit")) {
            quit_ = true;
            return Value::none();
        }
        return Value::none();
    }

    uint16_t skip_block(uint16_t idx, uint8_t min_indent) const {
        while (idx < nlines_ && lines_[idx].indent >= min_indent) ++idx;
        return idx;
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

    uint16_t exec_block(uint16_t idx, uint8_t indent, bool echo_expr) {
        while (idx < nlines_ && lines_[idx].indent == indent && !quit_) {
            const Line &ln = lines_[idx];
            size_t off = 0;

            if (starts_kw(ln, "if", off)) {
                bool taken = false;
                uint16_t cur = idx;
                while (cur < nlines_ && lines_[cur].indent == indent) {
                    const Line &cl = lines_[cur];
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
                            cond = eval_expr(cl.text + coff, elen).truthy();
                        }
                    }
                    uint16_t body = cur + 1;
                    uint8_t bind = (body < nlines_) ? lines_[body].indent : indent + 1;
                    if (cond) { taken = true; cur = exec_block(body, bind, false); }
                    else      { cur = skip_block(body, bind); }
                }
                idx = cur;
                continue;
            }

            if (starts_kw(ln, "for", off)) {
                ExprLexer lx(ln.text + off, ln.len - off);
                Token var = lx.next();
                const char *p = ln.text + off;
                const char *end = ln.text + ln.len;
                while (p < end && *p != '(') ++p;
                if (p < end) ++p;
                const char *rp = end;
                while (rp > p && *rp != ')') --rp;
                const char *comma = p;
                while (comma < rp && *comma != ',') ++comma;
                int32_t start = 0, stop = 0;
                if (comma < rp) {
                    start = eval_expr(p, static_cast<size_t>(comma - p)).i;
                    stop  = eval_expr(comma + 1, static_cast<size_t>(rp - (comma + 1))).i;
                } else {
                    stop  = eval_expr(p, static_cast<size_t>(rp - p)).i;
                }
                uint16_t body = idx + 1;
                uint8_t bind = (body < nlines_) ? lines_[body].indent : indent + 1;
                uint16_t after = skip_block(body, bind);
                for (int32_t v = start; v < stop && !quit_; ++v) {
                    globals_.set(var.ident, Value::from_int(v));
                    exec_block(body, bind, false);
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
                globals_.set(t0.ident, eval_expr(eq, static_cast<size_t>((ln.text + ln.len) - eq)));
            } else {
                Value res = eval_expr(ln.text, ln.len);
                if (echo_expr && res.kind != Value::None) {
                    res.print(uart_);
                    uart_.putc('\n');
                }
            }
            ++idx;
        }
        return idx;
    }

    void run_chunk(const char *src, bool echo_single) {
        nlines_ = 0;
        const char *p = src;
        while (*p && nlines_ < MAX_LINES) {
            uint8_t ind = 0;
            while (*p == ' ') { ++ind; ++p; }
            const char *st = p;
            while (*p && *p != '\n' && *p != '\r') ++p;
            const char *en = p;
            while (en > st && en[-1] == ' ') --en;
            if (en > st && *st != '#') {
                lines_[nlines_++] = Line{ind, st, static_cast<uint16_t>(en - st)};
            }
            while (*p == '\r' || *p == '\n') ++p;
        }
        if (nlines_ > 0) {
            exec_block(0, lines_[0].indent, echo_single && nlines_ == 1);
        }
    }

public:
    ReplInterpreter(const UartPort &u, const GpioPort &g, const Adc1Driver &a, const DacDriver &d)
        : uart_(u), gpio_(g), adc_(a), dac_(d) {}

    void run_live_pid_with_repl() {
        static const char kInitPy[] =
            "sp = 1100.0\n"
            "kp = 0.80\n"
            "ki = 0.45\n"
            "kd = 0.05\n"
            "integ = 1550.0\n"
            "prev_err = 0.0\n"
            "v_mv = 0.0\n"
            "u_mv = 0.0\n"
            "err = 0.0\n"
            "dac_mv(0, 1550.0)\n";

        static const char kPidTickPy[] =
            "v_mv = adc_mv(0)\n"
            "err = sp - v_mv\n"
            "integ = integ + err * ki\n"
            "if integ > 3300.0:\n"
            "    integ = 3300.0\n"
            "if integ < 0.0:\n"
            "    integ = 0.0\n"
            "u_mv = err * kp + integ + (err - prev_err) * kd\n"
            "if u_mv > 3300.0:\n"
            "    u_mv = 3300.0\n"
            "if u_mv < 0.0:\n"
            "    u_mv = 0.0\n"
            "dac_mv(0, u_mv)\n"
            "prev_err = err\n"
            "if sp > 1500.0:\n"
            "    led(12, 1)\n"
            "else:\n"
            "    led(12, 0)\n";

        uart_.puts("VioPy 0.2 Live PID + USART1 REPL on STM32F407\n");
        run_chunk(kInitPy, false);
        uart_.puts(">>> ");

        char line[128];
        size_t pos = 0;
        uint32_t last_tick = g_systick_ticks;

        while (!quit_) {
            uint32_t now = g_systick_ticks;
            if (now != last_tick) {
                last_tick = now;
                run_chunk(kPidTickPy, false);
            }

            char c = 0;
            while (uart_.try_getc(c)) {
                if (c == '\r') continue;
                if (c == '\n') {
                    line[pos] = '\0';
                    if (pos > 0) {
                        uart_.write_slice(line, pos);
                        uart_.putc('\n');
                        run_chunk(line, true);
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

static void systick_init_500us() {
    reg32(0xE000E014u) = 8000u - 1u; // 16 MHz * 500 us = 8000 cycles
    reg32(0xE000E018u) = 0u;
    reg32(0xE000E010u) = 7u;         // ENABLE | TICKINT | CLKSOURCE=HCLK
}

int main() {
    g_uart1.init();
    g_gpiod.init_outputs((1u << 12) | (1u << 13) | (1u << 14) | (1u << 15));
    g_adc1.init();
    g_dac.init();
    systick_init_500us();

    ReplInterpreter py(g_uart1, g_gpiod, g_adc1, g_dac);
    py.run_live_pid_with_repl();

    while (1) { __asm__ volatile ("wfi"); }
}

extern "C" void Reset_Handler(void) {
    reg32(0xE000ED88u) |= (0xFu << 20); // Enable Cortex-M4F FPU
    __asm__ volatile ("dsb; isb");

    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;
    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0;

    for (InitFn *fn = __init_array_start; fn < __init_array_end; ++fn) (*fn)();
    main();
    while (1) {}
}
