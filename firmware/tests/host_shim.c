/* Host-only helpers for the Python harness: struct sizes, so ctypes layouts are checked. */
#include <stddef.h>

#include "bbw_ctrl.h"

size_t bbw_sizeof_ctrl(void);
size_t bbw_sizeof_config(void);
size_t bbw_sizeof_frame(void);

size_t bbw_sizeof_ctrl(void) { return sizeof(bbw_ctrl_t); }
size_t bbw_sizeof_config(void) { return sizeof(bbw_config_t); }
size_t bbw_sizeof_frame(void) { return sizeof(bbw_can_frame_t); }
