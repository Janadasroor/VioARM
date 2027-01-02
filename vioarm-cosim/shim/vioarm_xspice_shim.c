/* vioarm_xspice_shim.c — Thin XSPICE d_cosim + analog/VDD bridge for VioARM ↔ VioMATRIXC.
 *
 * Digital d_cosim usage in a SPICE netlist:
 *   .model mcu d_cosim(
 *   +  simulation="/path/to/libvioarm_xspice_shim.so"
 *   +  lib_args=["stm32f103" "/path/to/fw.hex" "PA1" "PA0;PA2"]
 *   +  delay=1n)
 *   a_mcu [in0] [out0 out1] null mcu
 *
 * Analog & VDD bridge usage via VioMATRIXC's built-in `viospice_jit` model (analog.cm):
 *   .model jit_dac0 viospice_jit(jit_id="vioarm_dac0")   * dac0..1
 *   .model jit_adc0 viospice_jit(jit_id="vioarm_adc0")   * adc0..15
 *   .model jit_vdd  viospice_jit(jit_id="vioarm_vdd")
 *   a_dac0 [0] v_dac0 jit_dac0
 *   a_adc0 [v_div0] v_adc0_mon jit_adc0
 *   a_vdd  [v_vdd] v_vdd_mon jit_vdd
 *
 * lib_args:
 *   [0] board name (e.g. "stm32f103", "virtual")
 *   [1] firmware file path (.bin loaded at 0x0, .hex, or .elf)
 *   [2] semicolon/comma-separated input pins (e.g. "PA1;PB0" or "-" for none)
 *   [3] semicolon/comma-separated output pins (e.g. "PA0;PA2" or "-" for none)
 *   [4] (optional) semicolon/comma-separated inout pins (or "-" for none)
 */

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(_WIN32)
#  include <windows.h>
#  if defined(_MSC_VER)
#    define strcasecmp  _stricmp
#    define strncasecmp _strnicmp
#    define strtok_r    strtok_s
#    define strdup      _strdup
#  endif
static SRWLOCK g_shim_lock = SRWLOCK_INIT;
static inline void shim_lock(void)   { AcquireSRWLockExclusive(&g_shim_lock); }
static inline void shim_unlock(void) { ReleaseSRWLockExclusive(&g_shim_lock); }
#else
#  include <pthread.h>
#  include <strings.h>
static pthread_mutex_t g_shim_lock = PTHREAD_MUTEX_INITIALIZER;
static inline void shim_lock(void)   { (void)pthread_mutex_lock(&g_shim_lock); }
static inline void shim_unlock(void) { (void)pthread_mutex_unlock(&g_shim_lock); }
#endif

#include "ngspice/cmtypes.h"
#include "ngspice/cosim.h"
#include "vioarm_cosim.h"
#include "vioarm_cosim_abi.h"

#define MAX_PINS 128
#define NUM_DAC_CH 2
#define NUM_ADC_CH 16
#define MAX_REGISTERED_CHIPS 8

typedef struct {
    uint32_t port;
    uint32_t pin;
} PinSpec;

typedef struct {
    struct VioArmHandle *vio;
    int chip_slot;
    double last_time;
    uint64_t last_quantum;
    uint8_t halted_logged;
    uint8_t trace_faults;
    uint32_t last_fault_ipsr;
    uint32_t last_fault_cfsr;
    double cached_dac[NUM_DAC_CH];
    unsigned int in_count;
    unsigned int out_count;
    unsigned int inout_count;
    PinSpec in_pins[MAX_PINS];
    PinSpec out_pins[MAX_PINS];
    PinSpec inout_pins[MAX_PINS];
    Digital_t last_out[MAX_PINS * 2];
    uint8_t out_init[MAX_PINS * 2];
} ShimCtx;

/* Multi-chip handle & context registry mirroring VioAVR's avr_cosim_shim.cpp.
 * All reads and writes to g_chip_handles, g_chip_ctxs, and g_active_ctx are
 * serialized by g_shim_lock so concurrent setup/cleanup/viospice_jit callbacks
 * cannot race or dereference a freed ShimCtx. */
static struct VioArmHandle *g_chip_handles[MAX_REGISTERED_CHIPS] = { NULL };
static ShimCtx *g_chip_ctxs[MAX_REGISTERED_CHIPS] = { NULL };
static ShimCtx *g_active_ctx = NULL;

static int register_chip_ctx_locked(ShimCtx *ctx) {
    if (!ctx || !ctx->vio) return -1;
    for (int i = 0; i < MAX_REGISTERED_CHIPS; i++) {
        if (!g_chip_handles[i] && !g_chip_ctxs[i]) {
            g_chip_handles[i] = ctx->vio;
            g_chip_ctxs[i] = ctx;
            return i;
        }
    }
    return -1;
}

static void unregister_chip_ctx_locked(int slot, ShimCtx *ctx) {
    if (slot >= 0 && slot < MAX_REGISTERED_CHIPS && g_chip_ctxs[slot] == ctx) {
        g_chip_handles[slot] = NULL;
        g_chip_ctxs[slot] = NULL;
    }
}

static ShimCtx *find_fallback_live_ctx_locked(void) {
    for (int i = MAX_REGISTERED_CHIPS - 1; i >= 0; i--) {
        if (g_chip_ctxs[i] && g_chip_ctxs[i]->vio) return g_chip_ctxs[i];
    }
    return NULL;
}

VIOARM_COSIM_EXPORT const char *vioarm_cosim_abi_tag(void) {
    return VIOARM_COSIM_ABI_TAG;
}

VIOARM_COSIM_EXPORT int vioarm_cosim_bridge_abi_version(void) {
    return VIOARM_COSIM_BRIDGE_ABI_VERSION;
}

VIOARM_COSIM_EXPORT int vioarm_cosim_get_chip_count(void) {
    shim_lock();
    int count = 0;
    for (int i = 0; i < MAX_REGISTERED_CHIPS; i++) {
        if (g_chip_handles[i]) count = i + 1;
    }
    shim_unlock();
    return count;
}

VIOARM_COSIM_EXPORT void *vioarm_cosim_get_chip_handle(int chip_index) {
    if (chip_index < 0 || chip_index >= MAX_REGISTERED_CHIPS) return NULL;
    shim_lock();
    void *h = g_chip_handles[chip_index];
    shim_unlock();
    return h;
}

/* ---------------------------------------------------------------------------
 * VioMATRIXC `viospice_jit` V2 bridge callbacks (resolved via RTLD_DEFAULT)
 * --------------------------------------------------------------------------- */

typedef void (*viospice_jit_v2_func_t)(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian);

/* Route a `viospice_jit` callback to a specific MCU instance when `block_id`
 * carries an explicit `chip<N>_` or `mcu<N>_` prefix; otherwise fall back to
 * the active context (or any remaining live registered context).
 * Caller must hold g_shim_lock. */
static ShimCtx *resolve_jit_ctx_locked(const char *block_id) {
    if (block_id) {
        const char *p = block_id;
        if (*p == '\"' || *p == '\'') p++;
        if ((strncmp(p, "chip", 4) == 0 && p[4] >= '0' && p[4] <= '9') ||
            (strncmp(p, "mcu", 3) == 0 && p[3] >= '0' && p[3] <= '9')) {
            const char *digits = (p[0] == 'c') ? (p + 4) : (p + 3);
            char *end = NULL;
            errno = 0;
            long idx = strtol(digits, &end, 10);
            if (errno == 0 && end != digits &&
                (*end == '_' || *end == '\"' || *end == '\'' || *end == '\0') &&
                idx >= 0 && idx < MAX_REGISTERED_CHIPS &&
                g_chip_ctxs[idx] && g_chip_ctxs[idx]->vio) {
                return g_chip_ctxs[idx];
            }
        }
    }
    if (g_active_ctx && g_active_ctx->vio) return g_active_ctx;
    return find_fallback_live_ctx_locked();
}

static inline void vioarm_jit_dac_ch(
    const char *block_id,
    uint32_t ch,
    double *output,
    double *jacobian) {
    if (!output) return;
    shim_lock();
    ShimCtx *ctx = resolve_jit_ctx_locked(block_id);
    double v = (ctx && ch < NUM_DAC_CH) ? ctx->cached_dac[ch] : 0.0;
    struct VioArmHandle *h = (ctx && ctx->vio) ? ctx->vio : vioarm_cosim_get_active_handle();
    if (h) {
        if (vioarm_cosim_get_dac_voltage(h, ch, &v) == 0 && ctx && ch < NUM_DAC_CH) {
            ctx->cached_dac[ch] = v;
        }
    }
    shim_unlock();
    *output = v;
    if (jacobian) jacobian[0] = 0.0;
}

static inline void vioarm_jit_adc_ch(
    const char *block_id,
    uint32_t ch,
    const double *inputs,
    double *output,
    double *jacobian) {
    if (!output) return;
    double vin = inputs ? inputs[0] : 0.0;
    shim_lock();
    ShimCtx *ctx = resolve_jit_ctx_locked(block_id);
    struct VioArmHandle *h = (ctx && ctx->vio) ? ctx->vio : vioarm_cosim_get_active_handle();
    if (h) {
        (void)vioarm_cosim_set_external_voltage(h, ch, vin);
    }
    shim_unlock();
    *output = vin;
    if (jacobian) jacobian[0] = 1.0;
}

#define DEFINE_DAC_CB(N)                                                   \
    static void vioarm_jit_dac##N(                                         \
        const char *block_id, double t, const double *inputs,              \
        double *output, double *jacobian) {                                \
        (void)t; (void)inputs;                                             \
        vioarm_jit_dac_ch(block_id, (N), output, jacobian);                \
    }

#define DEFINE_ADC_CB(N)                                                   \
    static void vioarm_jit_adc##N(                                         \
        const char *block_id, double t, const double *inputs,              \
        double *output, double *jacobian) {                                \
        (void)t;                                                           \
        vioarm_jit_adc_ch(block_id, (N), inputs, output, jacobian);                  \
    }

DEFINE_DAC_CB(0)
DEFINE_DAC_CB(1)

DEFINE_ADC_CB(0)
DEFINE_ADC_CB(1)
DEFINE_ADC_CB(2)
DEFINE_ADC_CB(3)
DEFINE_ADC_CB(4)
DEFINE_ADC_CB(5)
DEFINE_ADC_CB(6)
DEFINE_ADC_CB(7)
DEFINE_ADC_CB(8)
DEFINE_ADC_CB(9)
DEFINE_ADC_CB(10)
DEFINE_ADC_CB(11)
DEFINE_ADC_CB(12)
DEFINE_ADC_CB(13)
DEFINE_ADC_CB(14)
DEFINE_ADC_CB(15)

static const viospice_jit_v2_func_t g_dac_cbs[NUM_DAC_CH] = {
    vioarm_jit_dac0, vioarm_jit_dac1,
};

static const viospice_jit_v2_func_t g_adc_cbs[NUM_ADC_CH] = {
    vioarm_jit_adc0,  vioarm_jit_adc1,  vioarm_jit_adc2,  vioarm_jit_adc3,
    vioarm_jit_adc4,  vioarm_jit_adc5,  vioarm_jit_adc6,  vioarm_jit_adc7,
    vioarm_jit_adc8,  vioarm_jit_adc9,  vioarm_jit_adc10, vioarm_jit_adc11,
    vioarm_jit_adc12, vioarm_jit_adc13, vioarm_jit_adc14, vioarm_jit_adc15,
};

static void vioarm_jit_vdd(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian) {
    (void)t;
    if (!output) return;
    double vdd = inputs ? inputs[0] : 3.3;
    shim_lock();
    ShimCtx *ctx = resolve_jit_ctx_locked(block_id);
    struct VioArmHandle *h = (ctx && ctx->vio) ? ctx->vio : vioarm_cosim_get_active_handle();
    if (h) {
        (void)vioarm_cosim_set_operating_voltage(h, vdd);
    }
    shim_unlock();
    *output = vdd;
    if (jacobian) jacobian[0] = 1.0;
}

static int id_eq(const char *raw, const char *target) {
    if (!raw || !target) return 0;
    while (*raw == '"' || *raw == '\'') raw++;
    size_t len = strlen(raw);
    while (len > 0 && (raw[len - 1] == '"' || raw[len - 1] == '\'')) len--;
    return strlen(target) == len && strncasecmp(raw, target, len) == 0;
}

static int parse_indexed_id(const char *raw, const char *prefix, int max_exclusive) {
    if (!raw || !prefix) return -1;
    while (*raw == '"' || *raw == '\'') raw++;
    size_t len = strlen(raw);
    while (len > 0 && (raw[len - 1] == '"' || raw[len - 1] == '\'')) len--;
    size_t plen = strlen(prefix);
    if (len <= plen || strncasecmp(raw, prefix, plen) != 0) return -1;
    int val = 0;
    for (size_t i = plen; i < len; i++) {
        unsigned char c = (unsigned char)raw[i];
        if (!isdigit(c)) return -1;
        val = val * 10 + (c - '0');
        if (val >= max_exclusive) return -1;
    }
    return val;
}

static const char *strip_chip_prefix(const char *raw) {
    if (!raw) return NULL;
    while (*raw == '"' || *raw == '\'') raw++;
    const char *p = NULL;
    if (strncasecmp(raw, "chip", 4) == 0) {
        p = raw + 4;
    } else if (strncasecmp(raw, "mcu", 3) == 0) {
        p = raw + 3;
    }
    if (p && isdigit((unsigned char)*p)) {
        while (isdigit((unsigned char)*p)) p++;
        if (*p == '_') return p + 1;
    }
    return raw;
}

VIOARM_COSIM_EXPORT
void *viospice_jit_lookup_v2(const char *block_id) {
    const char *base_id = strip_chip_prefix(block_id);
    int idx = parse_indexed_id(base_id, "vioarm_dac", NUM_DAC_CH);
    if (idx >= 0) return (void *)g_dac_cbs[idx];
    idx = parse_indexed_id(base_id, "vioarm_adc", NUM_ADC_CH);
    if (idx >= 0) return (void *)g_adc_cbs[idx];
    if (id_eq(base_id, "vioarm_vdd")) return (void *)vioarm_jit_vdd;
    return NULL;
}

/* ---------------------------------------------------------------------------
 * Pin & firmware parsing helpers
 * --------------------------------------------------------------------------- */

static int parse_one_pin(const char *tok, PinSpec *out) {
    if (!tok || !*tok) return -1;
    if ((tok[0] == 'P' || tok[0] == 'p') && isalpha((unsigned char)tok[1])) {
        int port = toupper((unsigned char)tok[1]) - 'A';
        if (!isdigit((unsigned char)tok[2])) {
            return -1;
        }
        char *end = NULL;
        long pin = strtol(tok + 2, &end, 10);
        if (end == tok + 2 || *end != '\0' || port < 0 || port >= 16 || pin < 0 || pin > 31) {
            return -1;
        }
        out->port = (uint32_t)port;
        out->pin = (uint32_t)pin;
        return 0;
    }
    const char *colon = strchr(tok, ':');
    if (colon) {
        if (!isdigit((unsigned char)tok[0]) || !isdigit((unsigned char)colon[1])) {
            return -1;
        }
        char *end1 = NULL, *end2 = NULL;
        long port = strtol(tok, &end1, 10);
        long pin = strtol(colon + 1, &end2, 10);
        if (end1 != colon || end2 == colon + 1 || *end2 != '\0' || port < 0 || port >= 16 || pin < 0 || pin > 31) {
            return -1;
        }
        out->port = (uint32_t)port;
        out->pin = (uint32_t)pin;
        return 0;
    }
    return -1;
}

static int parse_pin_list(const char *spec, PinSpec *dst, unsigned int max_pins, unsigned int *out_count) {
    *out_count = 0;
    if (!spec || !*spec || strcmp(spec, "-") == 0 || strcasecmp(spec, "none") == 0) {
        return 0;
    }
    char *copy = strdup(spec);
    if (!copy) return -1;
    unsigned int count = 0;
    char *save = NULL;
    for (char *tok = strtok_r(copy, ",; ", &save); tok;
         tok = strtok_r(NULL, ",; ", &save)) {
        if (count >= max_pins) {
            fprintf(stderr, "vioarm_xspice_shim: too many pins (max %u) at '%s'\n", max_pins, tok);
            free(copy);
            return -1;
        }
        if (parse_one_pin(tok, &dst[count]) == 0) {
            count++;
        } else {
            fprintf(stderr, "vioarm_xspice_shim: invalid pin spec '%s'\n", tok);
            free(copy);
            return -1;
        }
    }
    free(copy);
    *out_count = count;
    return 0;
}

static int is_ascii_hex(uint8_t c) {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

static uint32_t detect_fw_format(const char *path, const uint8_t *buf, size_t len) {
    /* Content magic-byte detection first (supports extensionless Cargo/GCC ELFs). */
    if (len >= 4 && buf[0] == 0x7Fu && buf[1] == 'E' && buf[2] == 'L' && buf[3] == 'F') {
        return VIOARM_FW_ELF;
    }
    if (len >= 11 && buf[0] == ':') {
        int all_hex = 1;
        for (size_t i = 1; i < 9; i++) {
            if (!is_ascii_hex(buf[i])) {
                all_hex = 0;
                break;
            }
        }
        if (all_hex) return VIOARM_FW_HEX;
    }
    size_t n = strlen(path);
    if (n >= 4 && strcasecmp(path + n - 4, ".elf") == 0) return VIOARM_FW_ELF;
    if (n >= 4 && strcasecmp(path + n - 4, ".hex") == 0) return VIOARM_FW_HEX;
    return VIOARM_FW_BIN;
}

static uint8_t *read_file_all(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return NULL;
    }
    long sz = ftell(f);
    if (sz <= 0 || sz > (64L * 1024L * 1024L)) {
        fclose(f);
        return NULL;
    }
    rewind(f);
    uint8_t *buf = (uint8_t *)malloc((size_t)sz);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t got = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    if (got != (size_t)sz) {
        free(buf);
        return NULL;
    }
    *out_len = got;
    return buf;
}

/* ---------------------------------------------------------------------------
 * XSPICE d_cosim entry points
 * --------------------------------------------------------------------------- */

static void vioarm_in(struct co_info *pinfo, unsigned int bit, Digital_t *val) {
    if (!pinfo || !val) return;
    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx) return;
    shim_lock();
    if (!ctx->vio) {
        shim_unlock();
        return;
    }
    PinSpec p;
    if (bit < ctx->in_count) {
        p = ctx->in_pins[bit];
    } else if (bit - ctx->in_count < ctx->inout_count) {
        p = ctx->inout_pins[bit - ctx->in_count];
    } else {
        shim_unlock();
        return;
    }
    uint8_t level = (val->state == ONE) ? 1 : 0;
    (void)vioarm_cosim_pin_set(ctx->vio, p.port, p.pin, level);
    shim_unlock();
}

static uint8_t env_flag_enabled(const char *name) {
    const char *v = getenv(name);
    if (!v || !*v) return 0;
    if (strcmp(v, "0") == 0 || strcasecmp(v, "false") == 0 ||
        strcasecmp(v, "no") == 0 || strcasecmp(v, "off") == 0) {
        return 0;
    }
    return 1;
}

static uint32_t read_u32_le(struct VioArmHandle *vio, uint32_t addr) {
    uint32_t val = 0;
    for (uint32_t i = 0; i < 4; i++) {
        uint8_t b = 0;
        if (vioarm_cosim_read_data(vio, addr + i, &b) != 0) return 0;
        val |= ((uint32_t)b) << (i * 8u);
    }
    return val;
}

static const char *fault_ipsr_name(uint32_t ipsr) {
    switch (ipsr) {
    case 3u: return "HardFault";
    case 4u: return "MemManage";
    case 5u: return "BusFault";
    case 6u: return "UsageFault";
    case 7u: return "SecureFault";
    default: return NULL;
    }
}

static void format_cfsr_flags(uint32_t cfsr, char *buf, size_t cap) {
    static const struct { uint32_t bit; const char *name; } k_flags[] = {
        { 1u << 0,  "IACCVIOL"    },
        { 1u << 1,  "DACCVIOL"    },
        { 1u << 3,  "MUNSTKERR"   },
        { 1u << 4,  "MSTKERR"     },
        { 1u << 5,  "MLSPERR"     },
        { 1u << 8,  "IBUSERR"     },
        { 1u << 9,  "PRECISERR"   },
        { 1u << 10, "IMPRECISERR" },
        { 1u << 11, "UNSTKERR"    },
        { 1u << 12, "STKERR"      },
        { 1u << 13, "LSPERR"      },
        { 1u << 16, "UNDEFINSTR"  },
        { 1u << 17, "INVSTATE"    },
        { 1u << 18, "INVPC"       },
        { 1u << 19, "NOCP"        },
        { 1u << 20, "STKOF"       },
        { 1u << 24, "UNALIGNED"   },
        { 1u << 25, "DIVBYZERO"   },
    };
    if (!buf || cap == 0) return;
    buf[0] = '\0';
    size_t pos = 0;
    for (size_t i = 0; i < sizeof(k_flags) / sizeof(k_flags[0]); i++) {
        if ((cfsr & k_flags[i].bit) == 0u) continue;
        int n = snprintf(buf + pos, cap - pos, "%s%s",
                         pos > 0 ? "," : "", k_flags[i].name);
        if (n < 0 || (size_t)n >= cap - pos) {
            pos = cap - 1;
            break;
        }
        pos += (size_t)n;
    }
}

static void check_and_warn_fault_locked(ShimCtx *ctx, double sim_time) {
    if (!ctx || !ctx->vio || !ctx->trace_faults) return;
    uint32_t xpsr = 0;
    if (vioarm_cosim_reg_read(ctx->vio, 16u, &xpsr) != 0) return;
    uint32_t ipsr = xpsr & 0x1FFu;
    const char *fname = fault_ipsr_name(ipsr);
    if (!fname) {
        ctx->last_fault_ipsr = 0;
        ctx->last_fault_cfsr = 0;
        return;
    }
    uint32_t cfsr = read_u32_le(ctx->vio, 0xE000ED28u);
    uint32_t hfsr = read_u32_le(ctx->vio, 0xE000ED2Cu);
    if (ipsr != ctx->last_fault_ipsr || cfsr != ctx->last_fault_cfsr) {
        uint32_t pc = vioarm_cosim_get_pc(ctx->vio);
        uint32_t lr = 0;
        (void)vioarm_cosim_reg_read(ctx->vio, 14u, &lr);
        char flags[192];
        format_cfsr_flags(cfsr, flags, sizeof(flags));
        fprintf(stderr,
                "vioarm_xspice_shim: WARNING t=%.9gs chip%d %s (IPSR=%u) pc=0x%08x lr=0x%08x cfsr=0x%08x%s%s%s hfsr=0x%08x\n",
                sim_time, ctx->chip_slot, fname, ipsr, pc, lr, cfsr,
                flags[0] ? "(" : "", flags, flags[0] ? ")" : "", hfsr);
        ctx->last_fault_ipsr = ipsr;
        ctx->last_fault_cfsr = cfsr;
    }
}

static void vioarm_step(struct co_info *pinfo) {
    if (!pinfo) return;
    double target = pinfo->vtime;
    if (!isfinite(target)) return;

    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx) return;

    unsigned int pending_idx[MAX_PINS * 2];
    Digital_t pending_val[MAX_PINS * 2];
    unsigned int pending_count = 0;

    shim_lock();
    if (!ctx->vio) {
        shim_unlock();
        return;
    }
    g_active_ctx = ctx;

    uint32_t hz_before = vioarm_cosim_cpu_hz(ctx->vio);
    /* Auto-scale peripheral quantum above 16 MHz (<=0.25 us granularity, 0 at <=16 MHz). */
    uint64_t want_q = (hz_before > 16000000u) ? (uint64_t)(hz_before / 8000000u) : 0u;
    if (want_q > 32u) want_q = 32u;
    if (want_q != ctx->last_quantum) {
        (void)vioarm_cosim_set_fast_quantum(ctx->vio, want_q);
        ctx->last_quantum = want_q;
    }
    /* Integrate MCU simulated time incrementally across steps rather than
     * computing total_cycles / current_hz, which breaks on dynamic clock
     * switches (e.g. 8 MHz -> 72 MHz PLL lock or 72 MHz -> 8 MHz BOR reset). */
    double dt = target - ctx->last_time;
    if (dt > 0.0 && isfinite(dt)) {
        uint64_t cyc_before = vioarm_cosim_get_cycles(ctx->vio);
        int32_t rc = vioarm_cosim_step_duration(ctx->vio, dt);
        if (rc < 0) {
            fprintf(stderr, "vioarm_xspice_shim: step_duration(%.9g) failed (%d): %s\n",
                    dt, rc, vioarm_cosim_last_error());
        } else if (rc > 0) {
            if (!ctx->halted_logged) {
                const char *kind = (rc == VIOARM_STEP_BREAKPOINT) ? "breakpoint" : "halted";
                uint32_t pc = vioarm_cosim_get_pc(ctx->vio);
                fprintf(stderr,
                        "vioarm_xspice_shim: WARNING t=%.9gs chip%d %s (%d) pc=0x%08x: %s\n",
                        target, ctx->chip_slot, kind, rc, pc, vioarm_cosim_last_error());
                ctx->halted_logged = 1;
            }
        } else {
            ctx->halted_logged = 0;
        }
        check_and_warn_fault_locked(ctx, target);
        uint32_t hz_after = vioarm_cosim_cpu_hz(ctx->vio);
        uint64_t cyc_after = vioarm_cosim_get_cycles(ctx->vio);
        if (rc == 0 && hz_before > 0 && hz_after == hz_before && cyc_after >= cyc_before) {
            ctx->last_time += (double)(cyc_after - cyc_before) / (double)hz_before;
        } else if (rc >= 0) {
            ctx->last_time = target;
            uint64_t new_q = (hz_after > 16000000u) ? (uint64_t)(hz_after / 8000000u) : 0u;
            if (new_q > 32u) new_q = 32u;
            if (new_q != ctx->last_quantum) {
                (void)vioarm_cosim_set_fast_quantum(ctx->vio, new_q);
                ctx->last_quantum = new_q;
            }
        }
    }

    if (pinfo->out_fn) {
        unsigned int total_out = ctx->out_count + ctx->inout_count;
        if (total_out > MAX_PINS * 2) total_out = MAX_PINS * 2;
        for (unsigned int i = 0; i < total_out; i++) {
            PinSpec p = (i < ctx->out_count) ? ctx->out_pins[i] : ctx->inout_pins[i - ctx->out_count];
            uint8_t level = 0, driving = 0;
            uint32_t mode = 0;
            if (vioarm_cosim_pin_get(ctx->vio, p.port, p.pin, &level, &driving, &mode) != 0) {
                continue;
            }
            Digital_t d;
            d.state = level ? ONE : ZERO;
            d.strength = driving ? STRONG : HI_IMPEDANCE;
            if (!ctx->out_init[i] || d.state != ctx->last_out[i].state ||
                d.strength != ctx->last_out[i].strength) {
                ctx->out_init[i] = 1;
                ctx->last_out[i] = d;
                pending_idx[pending_count] = i;
                pending_val[pending_count] = d;
                pending_count++;
            }
        }
    }
    shim_unlock();

    for (unsigned int k = 0; k < pending_count; k++) {
        (*pinfo->out_fn)(pinfo, pending_idx[k], &pending_val[k]);
    }
}

static void vioarm_cleanup(struct co_info *pinfo) {
    if (!pinfo) return;
    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx) return;
    shim_lock();
    struct VioArmHandle *vio = ctx->vio;
    ctx->vio = NULL;
    unregister_chip_ctx_locked(ctx->chip_slot, ctx);
    if (g_active_ctx == ctx) {
        g_active_ctx = find_fallback_live_ctx_locked();
    }
    shim_unlock();
    if (vio) {
        vioarm_cosim_destroy(vio);
    }
    free(ctx);
    pinfo->handle = NULL;
}

#if defined(_MSC_VER)
#  pragma comment(linker, "/EXPORT:Cosim_setup")
#else
VIOARM_COSIM_EXPORT
#endif
void Cosim_setup(struct co_info *pinfo) {
    if (!pinfo) return;
    pinfo->in_count = 0;
    pinfo->out_count = 0;
    pinfo->inout_count = 0;
    pinfo->step = NULL;
    pinfo->in_fn = NULL;
    pinfo->cleanup = NULL;
    pinfo->handle = NULL;
    if (pinfo->lib_argc < 4) {
        fprintf(stderr,
                "vioarm_xspice_shim: expected lib_args=[board fw_path in_pins out_pins [inout_pins]]\n");
        return;
    }

    const char *board = pinfo->lib_argv[0];
    const char *fw_path = pinfo->lib_argv[1];
    const char *in_spec = pinfo->lib_argv[2];
    const char *out_spec = pinfo->lib_argv[3];
    const char *inout_spec = (pinfo->lib_argc >= 5) ? pinfo->lib_argv[4] : "-";

    size_t fw_len = 0;
    uint8_t *fw_buf = read_file_all(fw_path, &fw_len);
    if (!fw_buf) {
        fprintf(stderr, "vioarm_xspice_shim: failed to read firmware '%s'\n", fw_path);
        return;
    }

    ShimCtx *ctx = (ShimCtx *)calloc(1, sizeof(ShimCtx));
    if (!ctx) {
        free(fw_buf);
        return;
    }
    ctx->chip_slot = -1;
    ctx->trace_faults = env_flag_enabled("VIOARM_TRACE_FAULTS");

    if (parse_pin_list(in_spec, ctx->in_pins, MAX_PINS, &ctx->in_count) != 0 ||
        parse_pin_list(out_spec, ctx->out_pins, MAX_PINS, &ctx->out_count) != 0 ||
        parse_pin_list(inout_spec, ctx->inout_pins, MAX_PINS, &ctx->inout_count) != 0) {
        fprintf(stderr, "vioarm_xspice_shim: aborting Cosim_setup due to invalid pin list\n");
        free(fw_buf);
        free(ctx);
        return;
    }

    uint32_t fmt = detect_fw_format(fw_path, fw_buf, fw_len);
    ctx->vio = vioarm_cosim_create(board, fw_buf, fw_len, fmt, 0);
    free(fw_buf);
    if (!ctx->vio) {
        fprintf(stderr, "vioarm_xspice_shim: vioarm_cosim_create('%s') failed: %s\n",
                board, vioarm_cosim_last_error());
        free(ctx);
        return;
    }
    shim_lock();
    ctx->chip_slot = register_chip_ctx_locked(ctx);
    g_active_ctx = ctx;
    shim_unlock();

    pinfo->in_count = ctx->in_count;
    pinfo->out_count = ctx->out_count;
    pinfo->inout_count = ctx->inout_count;
    pinfo->step = vioarm_step;
    pinfo->in_fn = vioarm_in;
    pinfo->cleanup = vioarm_cleanup;
    pinfo->method = Normal;
    pinfo->handle = ctx;
}
