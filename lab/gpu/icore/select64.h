// select64.h: the probe for drivers that miscompile a 64-bit select of a constant whose high word is not 0 or -1 (the
// GB10's 580.82.09: graveyard 2026-12-04-m12-gb10-select64); families.c excuses a failing device's differences only
#include "vk_util.h"

// select64.spv (beside exe) on g: true when a select came back wrong; a missing probe is said and excuses nothing
bool lpSelect64_KnownBad( VkGpu* g, const char* exe );
