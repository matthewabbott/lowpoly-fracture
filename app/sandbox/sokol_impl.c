// SPDX-License-Identifier: MIT
// Single translation unit for the sokol implementations (D3D11 on Windows, GL core on X11 elsewhere).

#define SOKOL_IMPL
#define SOKOL_NO_ENTRY

#include "sokol_gfx.h"
#include "sokol_app.h"
#include "sokol_glue.h"
#include "sokol_log.h"

// The window moved to (x, y) on the desktop without taking focus (agent-driven tests tile their windows). Here
// because this file already sees windows.h and Xlib.h.
void Sandbox_PlaceWindow( int x, int y )
{
#if defined( _WIN32 )
	SetWindowPos( (HWND)sapp_win32_get_hwnd(), NULL, x, y, 0, 0, SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE );
#elif defined( SOKOL_GLCORE ) && defined( __linux__ )
	Display* display = (Display*)sapp_x11_get_display();
	XMoveWindow( display, (Window)(uintptr_t)sapp_x11_get_window(), x, y );
	XFlush( display );
#else
	(void)x;
	(void)y;
#endif
}
