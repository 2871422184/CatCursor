use windows::Win32::Foundation::{HWND, RECT};
use windows::Win32::Graphics::Gdi::{
    GetMonitorInfoW, MONITOR_DEFAULTTONEAREST, MONITORINFO, MonitorFromWindow,
};
use windows::Win32::System::Threading::GetCurrentProcessId;
use windows::Win32::UI::Shell::{
    QUNS_BUSY, QUNS_PRESENTATION_MODE, QUNS_RUNNING_D3D_FULL_SCREEN, SHQueryUserNotificationState,
};
use windows::Win32::UI::WindowsAndMessaging::{
    GWL_STYLE, GetClassNameW, GetForegroundWindow, GetWindowLongPtrW, GetWindowRect,
    GetWindowThreadProcessId, IsIconic, IsWindowVisible, WS_CAPTION, WS_THICKFRAME,
};

fn is_shell_or_desktop_class(hwnd: HWND) -> bool {
    let mut buf = [0u16; 128];
    let len = unsafe { GetClassNameW(hwnd, &mut buf) };
    if len <= 0 {
        return false;
    }
    let name = String::from_utf16_lossy(&buf[..len as usize]);
    matches!(
        name.as_str(),
        "Progman"
            | "WorkerW"
            | "Shell_TrayWnd"
            | "Shell_SecondaryTrayWnd"
            | "NotifyIconOverflowWindow"
            | "Windows.UI.Core.CoreWindow"
            | "MultitaskingViewFrame"
            | "TaskListThumbnailWnd"
    )
}

/// Detects whether a fullscreen game, presentation, or borderless fullscreen video/app
/// is currently active in the foreground (ignoring the Windows desktop/taskbar and our own process).
pub fn is_fullscreen_app_active() -> bool {
    unsafe {
        // 1. Official Windows Shell notification state (covers D3D exclusive fullscreen,
        // presentation mode, and fullscreen apps reporting QUNS_BUSY).
        if let Ok(state) = SHQueryUserNotificationState() {
            if state == QUNS_RUNNING_D3D_FULL_SCREEN
                || state == QUNS_PRESENTATION_MODE
                || state == QUNS_BUSY
            {
                // Double-check foreground isn't our own Settings window
                let fg = GetForegroundWindow();
                if !fg.0.is_null() {
                    let mut pid = 0u32;
                    let _ = GetWindowThreadProcessId(fg, Some(&mut pid));
                    if pid != GetCurrentProcessId() && !is_shell_or_desktop_class(fg) {
                        return true;
                    }
                } else {
                    return true;
                }
            }
        }

        // 2. Borderless windowed fullscreen / fullscreen browser video detection.
        let fg = GetForegroundWindow();
        if fg.0.is_null()
            || !IsWindowVisible(fg).as_bool()
            || IsIconic(fg).as_bool()
            || is_shell_or_desktop_class(fg)
        {
            return false;
        }
        let mut pid = 0u32;
        let _ = GetWindowThreadProcessId(fg, Some(&mut pid));
        if pid == 0 || pid == GetCurrentProcessId() {
            return false;
        }

        let mut rect = RECT::default();
        if GetWindowRect(fg, &mut rect).is_err() {
            return false;
        }
        let hmon = MonitorFromWindow(fg, MONITOR_DEFAULTTONEAREST);
        let mut info = MONITORINFO {
            cbSize: std::mem::size_of::<MONITORINFO>() as u32,
            ..Default::default()
        };
        if !GetMonitorInfoW(hmon, &mut info).as_bool() {
            return false;
        }
        let mon = info.rcMonitor;
        let covers_monitor = rect.left <= mon.left
            && rect.top <= mon.top
            && rect.right >= mon.right
            && rect.bottom >= mon.bottom;
        if !covers_monitor {
            return false;
        }

        // If the taskbar is auto-hidden (rcWork == rcMonitor), distinguish true borderless
        // fullscreen from a normal maximized desktop window by checking caption + sizing border.
        let work = info.rcWork;
        let auto_hide_taskbar = work.left == mon.left
            && work.top == mon.top
            && work.right == mon.right
            && work.bottom == mon.bottom;
        if auto_hide_taskbar {
            let style = GetWindowLongPtrW(fg, GWL_STYLE) as u32;
            let has_caption = (style & WS_CAPTION.0) == WS_CAPTION.0;
            let has_thick = (style & WS_THICKFRAME.0) != 0;
            if has_caption && has_thick {
                return false;
            }
        }
        true
    }
}
