use std::ffi::c_void;
use std::mem::size_of;

use raw_window_handle::{HasWindowHandle, RawWindowHandle};
use windows::Win32::Foundation::{HWND, POINT};
use windows::Win32::Graphics::Dwm::{
    DWMWA_BORDER_COLOR, DWMWA_COLOR_NONE, DWMWA_WINDOW_CORNER_PREFERENCE, DWMWCP_DONOTROUND,
    DwmSetWindowAttribute,
};
use windows::Win32::Graphics::Gdi::InvalidateRect;
use windows::Win32::UI::WindowsAndMessaging::{
    GWL_EXSTYLE, GetWindowLongPtrW, HWND_TOPMOST, SW_HIDE, SW_SHOWNOACTIVATE, SWP_FRAMECHANGED,
    SWP_NOACTIVATE, SetWindowLongPtrW, SetWindowPos, ShowWindow, WS_EX_LAYERED, WS_EX_NOACTIVATE,
    WS_EX_TOOLWINDOW, WS_EX_TRANSPARENT, WindowFromPoint,
};

use super::mouse_hook::MonitorRect;

#[derive(Debug, Clone, Copy)]
pub struct OverlayHwnd(pub HWND);

// SAFETY: Win32 HWND is just an opaque handle passed back to Win32 APIs.
unsafe impl Send for OverlayHwnd {}
unsafe impl Sync for OverlayHwnd {}

impl OverlayHwnd {
    pub fn from_has_window_handle<W: HasWindowHandle>(w: &W) -> Option<Self> {
        let handle = w.window_handle().ok()?;
        match handle.as_raw() {
            RawWindowHandle::Win32(h) => Some(Self(HWND(h.hwnd.get() as *mut c_void))),
            _ => None,
        }
    }

    /// Configures the GPUI window as a click-through, non-activating, topmost, tool overlay.
    pub fn configure_overlay(self, bounds: MonitorRect) {
        unsafe {
            let ex = GetWindowLongPtrW(self.0, GWL_EXSTYLE);
            // WS_EX_LAYERED is REQUIRED alongside WS_EX_TRANSPARENT on Windows so that
            // cross-process mouse hit-testing (WindowFromPoint / DWM) passes completely through
            // a DirectComposition (WS_EX_NOREDIRECTIONBITMAP) window.
            let flags = (WS_EX_LAYERED.0
                | WS_EX_TRANSPARENT.0
                | WS_EX_TOOLWINDOW.0
                | WS_EX_NOACTIVATE.0) as isize;
            let _ = SetWindowLongPtrW(self.0, GWL_EXSTYLE, ex | flags);

            // Disable Windows 11 rounded corners and border stroke on transparent overlay
            let corner = DWMWCP_DONOTROUND;
            let _ = DwmSetWindowAttribute(
                self.0,
                DWMWA_WINDOW_CORNER_PREFERENCE,
                &corner as *const _ as *const c_void,
                size_of::<u32>() as u32,
            );
            let border_none: u32 = DWMWA_COLOR_NONE;
            let _ = DwmSetWindowAttribute(
                self.0,
                DWMWA_BORDER_COLOR,
                &border_none as *const _ as *const c_void,
                size_of::<u32>() as u32,
            );

            let _ = SetWindowPos(
                self.0,
                Some(HWND_TOPMOST),
                bounds.x,
                bounds.y,
                bounds.width,
                bounds.height,
                SWP_NOACTIVATE | SWP_FRAMECHANGED,
            );
        }
    }

    pub fn reposition(self, bounds: MonitorRect) {
        unsafe {
            let _ = SetWindowPos(
                self.0,
                Some(HWND_TOPMOST),
                bounds.x,
                bounds.y,
                bounds.width,
                bounds.height,
                SWP_NOACTIVATE,
            );
        }
    }

    pub fn set_visible(self, visible: bool) {
        unsafe {
            let _ = ShowWindow(self.0, if visible { SW_SHOWNOACTIVATE } else { SW_HIDE });
            if visible {
                let _ = InvalidateRect(Some(self.0), None, false);
            }
        }
    }

    /// Verifies WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE are active.
    pub fn is_click_through(self) -> bool {
        let ex = unsafe { GetWindowLongPtrW(self.0, GWL_EXSTYLE) } as u32;
        let expected = WS_EX_LAYERED.0 | WS_EX_TRANSPARENT.0 | WS_EX_NOACTIVATE.0;
        (ex & expected) == expected
    }

    /// Verifies via real Windows OS hit-testing (`WindowFromPoint`) that mouse input
    /// at the center of the overlay passes through to whatever window lies underneath.
    pub fn verify_os_click_through(self, bounds: MonitorRect) -> bool {
        let pt = POINT {
            x: bounds.x + bounds.width / 2,
            y: bounds.y + bounds.height / 2,
        };
        let hit = unsafe { WindowFromPoint(pt) };
        hit != self.0
    }
}
