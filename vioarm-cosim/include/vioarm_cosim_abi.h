#ifndef VIOARM_COSIM_ABI_H
#define VIOARM_COSIM_ABI_H

/* Shared ABI contract between libvioarm_xspice_shim (d_cosim shim),
 * viospice_jit analog/VDD bridges, and VioMATRIXC's d_cosim code model.
 * Mirrors VioAVR's cosim/avr_cosim_abi.h for uniform VioraEDA integration. */

#define VIOARM_COSIM_ABI_TAG            "viospice-cm-abi-v1"
#define VIOARM_COSIM_BRIDGE_ABI_VERSION 1

#if defined(_WIN32) || defined(__MINGW32__) || defined(__CYGWIN__)
#  define VIOARM_COSIM_EXPORT __declspec(dllexport)
#else
#  if defined(__GNUC__) && __GNUC__ >= 4
#    define VIOARM_COSIM_EXPORT __attribute__((visibility("default")))
#  else
#    define VIOARM_COSIM_EXPORT
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Returns VIOARM_COSIM_ABI_TAG for engine/plugin ABI verification. */
VIOARM_COSIM_EXPORT const char* vioarm_cosim_abi_tag(void);

/* Returns VIOARM_COSIM_BRIDGE_ABI_VERSION for analog bridge verification. */
VIOARM_COSIM_EXPORT int vioarm_cosim_bridge_abi_version(void);

/* Returns the total number of registered ARM chip slots (including gaps). */
VIOARM_COSIM_EXPORT int vioarm_cosim_get_chip_count(void);

/* Returns the VioArmHandle for the given global chip index, or NULL. */
VIOARM_COSIM_EXPORT void* vioarm_cosim_get_chip_handle(int chip_index);

#ifdef __cplusplus
}
#endif

#endif /* VIOARM_COSIM_ABI_H */
