#ifndef FSL_COMMON_H_SHIM_
#define FSL_COMMON_H_SHIM_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/toolchain.h>

typedef int32_t status_t;
#define kStatus_Success 0
#define kStatus_Fail 1

#ifndef SDK_ALIGN
#define SDK_ALIGN(var, alignbytes) var __aligned(alignbytes)
#endif

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif

#endif /* FSL_COMMON_H_SHIM_ */
