// SPDX-License-Identifier: MIT
// The engine's own programs (lpf_bench, lpf_test, the sandbox) run unattended on test machines: a crash or an abort
// must end the process with its exit code, never wait at a dialog for someone to close it.

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Call first in main. On Windows: no Windows Error Reporting dialog for a crash (SetErrorMode, WerSetFlags; the
// fault is still reported as an exit code), no system box for a missing drive or file, and the CRT's abort() and
// error messages go to stderr instead of a message box or a fault report. Elsewhere it does nothing.
void lpUnattended( void );

#ifdef __cplusplus
}
#endif
