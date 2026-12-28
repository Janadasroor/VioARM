/* vioarm_xspice_shim.c — Thin XSPICE d_cosim + analog/VDD bridge for VioARM ↔ VioMATRIXC.
 *
 * Digital d_cosim usage in a SPICE netlist:
 *   .model mcu d_cosim(
 *   +  simulation="/path/to/libvioarm_xspice_shim.so"
 *   +  lib_args=["stm32f103" "/path/to/fw.bin" "PA1" "PA0,PA2"]
 *   +  delay=1n)
 *   a_mcu [in0] [out0 out1] null mcu
 *
 * Analog & VDD bridge usage via VioMATRIXC's built-in `viospice_jit` model (analog.cm):
 *   .model jit_dac viospice_jit(jit_id="vioarm_dac0")
 *   .model jit_adc viospice_jit(jit_id="vioarm_adc0")
 *   .model jit_vdd viospice_jit(jit_id="vioarm_vdd")
 *   a_dac [0] v_dac jit_dac
 *   a_adc [v_div] v_adc_mon jit_adc
 *   a_vdd [v_vdd] v_vdd_mon jit_vdd
 *
 * lib_args:
 *   [0] board name (e.g. "stm32f103", "virtual")
 *   [1] firmware file path (.bin loaded at 0x0, .hex, or .elf)
 *   [2] comma-separated input pins (e.g. "PA1,PB0" or "-" for none)
 *   [3] comma-separated output pins (e.g. "PA0,PA2" or "-" for none)
 *   [4] (optional) comma-separated inout pins (or "-" for none)
 */

#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "ngspice/cmtypes.h"
#include "ngspice/cosim.h"
#include "vioarm_cosim.h"

#define MAX_PINS 128

typedef struct {
    uint32_t port;
    uint32_t pin;
} PinSpec;

typedef struct {
    struct VioArmHandle *vio;
    double last_time;
    unsigned int in_count;
    unsigned int out_count;
    unsigned int inout_count;
    PinSpec in_pins[MAX_PINS];
    PinSpec out_pins[MAX_PINS];
    PinSpec inout_pins[MAX_PINS];
    Digital_t last_out[MAX_PINS * 2];
    uint8_t out_init[MAX_PINS * 2];
} ShimCtx;

/* Cached last DAC0 voltage (held across steps when firmware hasn't staged a new word). */
static double g_cached_dac0 = 0.0;

/* ---------------------------------------------------------------------------
 * VioMATRIXC `viospice_jit` V2 bridge callbacks (resolved via RTLD_DEFAULT)
 * --------------------------------------------------------------------------- */

typedef void (*viospice_jit_v2_func_t)(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian);

static void vioarm_jit_dac0(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian) {
    (void)block_id;
    (void)t;
    (void)inputs;
    struct VioArmHandle *h = vioarm_cosim_get_active_handle();
    if (h) {
        double v = g_cached_dac0;
        if (vioarm_cosim_get_dac_voltage(h, 0, &v) == 0) {
            g_cached_dac0 = v;
        }
    }
    *output = g_cached_dac0;
    if (jacobian) jacobian[0] = 0.0;
}

static void vioarm_jit_adc0(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian) {
    (void)block_id;
    (void)t;
    double vin = inputs ? inputs[0] : 0.0;
    struct VioArmHandle *h = vioarm_cosim_get_active_handle();
    if (h) {
        (void)vioarm_cosim_set_external_voltage(h, 0, vin);
    }
    *output = vin;
    if (jacobian) jacobian[0] = 1.0;
}

static void vioarm_jit_vdd(
    const char *block_id,
    double t,
    const double *inputs,
    double *output,
    double *jacobian) {
    (void)block_id;
    (void)t;
    double vdd = inputs ? inputs[0] : 3.3;
    struct VioArmHandle *h = vioarm_cosim_get_active_handle();
    if (h) {
        (void)vioarm_cosim_set_operating_voltage(h, vdd);
    }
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

__attribute__((visibility("default")))
void *viospice_jit_lookup_v2(const char *block_id) {
    if (id_eq(block_id, "vioarm_dac0")) return (void *)vioarm_jit_dac0;
    if (id_eq(block_id, "vioarm_adc0")) return (void *)vioarm_jit_adc0;
    if (id_eq(block_id, "vioarm_vdd")) return (void *)vioarm_jit_vdd;
    return NULL;
}

/* ---------------------------------------------------------------------------
 * Pin & firmware parsing helpers
 * --------------------------------------------------------------------------- */

static int parse_one_pin(const char *tok, PinSpec *out) {
    if (!tok || !*tok) return -1;
    if ((tok[0] == 'P' || tok[0] == 'p') && isalpha((unsigned char)tok[1])) {
        int port = toupper((unsigned char)tok[1]) - 'A';
        char *end = NULL;
        long pin = strtol(tok + 2, &end, 10);
        if (end == tok + 2 || *end != '\0' || port < 0 || pin < 0 || pin > 31) {
            return -1;
        }
        out->port = (uint32_t)port;
        out->pin = (uint32_t)pin;
        return 0;
    }
    const char *colon = strchr(tok, ':');
    if (colon) {
        char *end1 = NULL, *end2 = NULL;
        long port = strtol(tok, &end1, 10);
        long pin = strtol(colon + 1, &end2, 10);
        if (end1 != colon || end2 == colon + 1 || *end2 != '\0' || port < 0 || pin < 0 || pin > 31) {
            return -1;
        }
        out->port = (uint32_t)port;
        out->pin = (uint32_t)pin;
        return 0;
    }
    return -1;
}

static unsigned int parse_pin_list(const char *spec, PinSpec *dst, unsigned int max_pins) {
    if (!spec || !*spec || strcmp(spec, "-") == 0 || strcasecmp(spec, "none") == 0) {
        return 0;
    }
    char *copy = strdup(spec);
    if (!copy) return 0;
    unsigned int count = 0;
    char *save = NULL;
    for (char *tok = strtok_r(copy, ",; ", &save); tok && count < max_pins;
         tok = strtok_r(NULL, ",; ", &save)) {
        if (parse_one_pin(tok, &dst[count]) == 0) {
            count++;
        } else {
            fprintf(stderr, "vioarm_xspice_shim: invalid pin spec '%s'\n", tok);
        }
    }
    free(copy);
    return count;
}

static uint32_t detect_fw_format(const char *path) {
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
    if (sz < 0) {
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
    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx || !ctx->vio || !val) return;
    PinSpec p;
    if (bit < ctx->in_count) {
        p = ctx->in_pins[bit];
    } else if (bit - ctx->in_count < ctx->inout_count) {
        p = ctx->inout_pins[bit - ctx->in_count];
    } else {
        return;
    }
    uint8_t level = (val->state == ONE) ? 1 : 0;
    (void)vioarm_cosim_pin_set(ctx->vio, p.port, p.pin, level);
}

static void vioarm_step(struct co_info *pinfo) {
    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx || !ctx->vio) return;

    double target = pinfo->vtime;
    uint32_t hz = vioarm_cosim_cpu_hz(ctx->vio);
    double mcu_time = (hz > 0) ? ((double)vioarm_cosim_get_cycles(ctx->vio) / (double)hz) : ctx->last_time;
    double dt = target - mcu_time;
    if (dt > 0.0) {
        int32_t rc = vioarm_cosim_step_duration(ctx->vio, dt);
        if (rc < 0) {
            fprintf(stderr, "vioarm_xspice_shim: step_duration(%.9g) failed (%d): %s\n",
                    dt, rc, vioarm_cosim_last_error());
        }
        ctx->last_time = target;
    }

    unsigned int total_out = ctx->out_count + ctx->inout_count;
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
            (*pinfo->out_fn)(pinfo, i, &d);
        }
    }
}

static void vioarm_cleanup(struct co_info *pinfo) {
    ShimCtx *ctx = (ShimCtx *)pinfo->handle;
    if (!ctx) return;
    if (ctx->vio) {
        vioarm_cosim_destroy(ctx->vio);
        ctx->vio = NULL;
    }
    g_cached_dac0 = 0.0;
    free(ctx);
    pinfo->handle = NULL;
}

__attribute__((visibility("default")))
void Cosim_setup(struct co_info *pinfo) {
    if (!pinfo) return;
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

    g_cached_dac0 = 0.0;
    uint32_t fmt = detect_fw_format(fw_path);
    ctx->vio = vioarm_cosim_create(board, fw_buf, fw_len, fmt, 0);
    free(fw_buf);
    if (!ctx->vio) {
        fprintf(stderr, "vioarm_xspice_shim: vioarm_cosim_create('%s') failed: %s\n",
                board, vioarm_cosim_last_error());
        free(ctx);
        return;
    }

    ctx->in_count = parse_pin_list(in_spec, ctx->in_pins, MAX_PINS);
    ctx->out_count = parse_pin_list(out_spec, ctx->out_pins, MAX_PINS);
    ctx->inout_count = parse_pin_list(inout_spec, ctx->inout_pins, MAX_PINS);

    pinfo->in_count = ctx->in_count;
    pinfo->out_count = ctx->out_count;
    pinfo->inout_count = ctx->inout_count;
    pinfo->step = vioarm_step;
    pinfo->in_fn = vioarm_in;
    pinfo->cleanup = vioarm_cleanup;
    pinfo->method = Normal;
    pinfo->handle = ctx;
}
