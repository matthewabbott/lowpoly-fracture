# Local patches to sokol

Re-apply these when `sokol_app.h` is refreshed; each is marked `Local patch` in the source.

- **High-DPI window size** (`_sapp_win32_create_window`): with `high_dpi` set, `desc.width` and `desc.height` are
  framebuffer pixels instead of 100%-DPI logical pixels.
- **A window that does not take focus** (`sapp_win32_desc.no_activate`, `_sapp_win32_create_window`): shown with
  `SW_SHOWNOACTIVATE`, for the sandbox's `--background` (agent-driven co-op tests open windows while someone works).
  X11 reads the same flag (`_sapp_x11_show_window`): `_NET_WM_USER_TIME` 0 set before mapping, which tells an EWMH
  window manager not to focus the window, and no `XRaiseWindow`.
