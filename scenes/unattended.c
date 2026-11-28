// SPDX-License-Identifier: MIT

#include "unattended.h"

#if defined( _WIN32 )
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <werapi.h>
#if defined( _MSC_VER )
#include <crtdbg.h>
#include <stdlib.h>
#endif
#endif

void lpUnattended( void )
{
#if defined( _WIN32 )
	SetErrorMode( SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX | SEM_NOOPENFILEERRORBOX );
	// Fail-fast exits (abort's report, /GS) go to WER whatever the error mode: no UI for those either
	WerSetFlags( WER_FAULT_REPORTING_NO_UI );
#if defined( _MSC_VER )
	_set_error_mode( _OUT_TO_STDERR );
	_set_abort_behavior( 0, _CALL_REPORTFAULT ); // abort() writes its message and exits 3, no fault report
	_CrtSetReportMode( _CRT_ASSERT, _CRTDBG_MODE_FILE ); // debug CRT builds only (nothing in Release)
	_CrtSetReportFile( _CRT_ASSERT, _CRTDBG_FILE_STDERR );
	_CrtSetReportMode( _CRT_ERROR, _CRTDBG_MODE_FILE );
	_CrtSetReportFile( _CRT_ERROR, _CRTDBG_FILE_STDERR );
#endif
#endif
}
