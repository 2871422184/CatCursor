use std::sync::OnceLock;
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread::{self, JoinHandle};

use crossbeam_channel::{Receiver, Sender, unbounded};
use windows::Win32::Foundation::{LPARAM, LRESULT, POINT, WPARAM};
use windows::Win32::Graphics::Gdi::{
    GetMonitorInfoW, MONITOR_DEFAULTTONEAREST, MONITORINFO, MonitorFromPoint,
};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::System::Threading::GetCurrentThreadId;
use windows::Win32::UI::HiDpi::{GetDpiForMonitor, MDT_EFFECTIVE_DPI};
use windows::Win32::UI::Input::KeyboardAndMouse::{
    GetAsyncKeyState, VK_LBUTTON, VK_VOLUME_DOWN, VK_VOLUME_MUTE, VK_VOLUME_UP,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CallNextHookEx, GetCursorPos, GetMessageW, HHOOK, KBDLLHOOKSTRUCT, MSG, MSLLHOOKSTRUCT,
    PostThreadMessageW, SetWindowsHookExW, UnhookWindowsHookEx, WH_KEYBOARD_LL, WH_MOUSE_LL,
    WM_KEYDOWN, WM_LBUTTONDOWN, WM_LBUTTONUP, WM_MBUTTONDOWN, WM_MOUSEHWHEEL, WM_MOUSEMOVE,
    WM_MOUSEWHEEL, WM_QUIT, WM_RBUTTONDOWN, WM_SYSKEYDOWN,
};

#[derive(Debug, Clone, Copy)]
pub enum MouseHookEvent {
    LeftDown(i32, i32),
    LeftUp(i32, i32),
    RightDown(i32, i32),
    MiddleDown(i32, i32),
    Scroll { x: i32, y: i32, dx: i32, dy: i32 },
    /// Triggered by global volume keys: VolumeUp => loud=true (`MEOW!`),
    /// VolumeDown / VolumeMute => loud=false (`MEOW`).
    VolumeMeow { loud: bool },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MonitorRect {
    pub x: i32,
    pub y: i32,
    pub width: i32,
    pub height: i32,
    pub dpi: u32,
}

impl MonitorRect {
    pub fn scale_factor(self) -> f64 {
        (self.dpi.max(96) as f64) / 96.0
    }
}

static HOOK_TX: OnceLock<Sender<MouseHookEvent>> = OnceLock::new();

unsafe extern "system" fn mouse_proc(code: i32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
    if code >= 0 {
        let msg = wparam.0 as u32;
        if msg != WM_MOUSEMOVE {
            // SAFETY: When code >= 0 for WH_MOUSE_LL, lparam points to a valid MSLLHOOKSTRUCT.
            let info = unsafe { &*(lparam.0 as *const MSLLHOOKSTRUCT) };
            let x = info.pt.x;
            let y = info.pt.y;
            let delta = ((info.mouseData >> 16) as i16) as i32;
            let ev = match msg {
                WM_LBUTTONDOWN => Some(MouseHookEvent::LeftDown(x, y)),
                WM_LBUTTONUP => Some(MouseHookEvent::LeftUp(x, y)),
                WM_RBUTTONDOWN => Some(MouseHookEvent::RightDown(x, y)),
                WM_MBUTTONDOWN => Some(MouseHookEvent::MiddleDown(x, y)),
                WM_MOUSEWHEEL => Some(MouseHookEvent::Scroll {
                    x,
                    y,
                    dx: 0,
                    dy: -delta,
                }),
                WM_MOUSEHWHEEL => Some(MouseHookEvent::Scroll {
                    x,
                    y,
                    dx: delta,
                    dy: 0,
                }),
                _ => None,
            };
            if let (Some(ev), Some(tx)) = (ev, HOOK_TX.get()) {
                let _ = tx.try_send(ev);
            }
        }
    }
    unsafe { CallNextHookEx(Some(HHOOK::default()), code, wparam, lparam) }
}

unsafe extern "system" fn keyboard_proc(code: i32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
    if code >= 0 {
        let msg = wparam.0 as u32;
        if msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN {
            // SAFETY: When code >= 0 for WH_KEYBOARD_LL, lparam points to a valid KBDLLHOOKSTRUCT.
            let info = unsafe { &*(lparam.0 as *const KBDLLHOOKSTRUCT) };
            let vk = info.vkCode as u16;
            let ev = if vk == VK_VOLUME_UP.0 {
                Some(MouseHookEvent::VolumeMeow { loud: true })
            } else if vk == VK_VOLUME_DOWN.0 || vk == VK_VOLUME_MUTE.0 {
                Some(MouseHookEvent::VolumeMeow { loud: false })
            } else {
                None
            };
            if let (Some(ev), Some(tx)) = (ev, HOOK_TX.get()) {
                let _ = tx.try_send(ev);
            }
        }
    }
    unsafe { CallNextHookEx(Some(HHOOK::default()), code, wparam, lparam) }
}

pub struct MouseHook {
    rx: Receiver<MouseHookEvent>,
    thread_id: std::sync::Arc<AtomicU32>,
    join: Option<JoinHandle<()>>,
}

impl MouseHook {
    pub fn start() -> Result<Self, String> {
        let (tx, rx) = unbounded();
        let _ = HOOK_TX.set(tx);
        let thread_id = std::sync::Arc::new(AtomicU32::new(0));
        let tid_clone = thread_id.clone();
        let (init_tx, init_rx) = crossbeam_channel::bounded::<Result<(), String>>(1);

        let join = thread::Builder::new()
            .name("catcursor-input-hook".into())
            .spawn(move || unsafe {
                let tid = GetCurrentThreadId();
                tid_clone.store(tid, Ordering::Release);
                let hmod = GetModuleHandleW(None).ok().map(Into::into);
                match SetWindowsHookExW(WH_MOUSE_LL, Some(mouse_proc), hmod, 0) {
                    Ok(mouse_hook) => {
                        let kbd_hook =
                            SetWindowsHookExW(WH_KEYBOARD_LL, Some(keyboard_proc), hmod, 0).ok();
                        let _ = init_tx.send(Ok(()));
                        let mut msg = MSG::default();
                        while GetMessageW(&mut msg, None, 0, 0).as_bool() {}
                        if let Some(kh) = kbd_hook {
                            let _ = UnhookWindowsHookEx(kh);
                        }
                        let _ = UnhookWindowsHookEx(mouse_hook);
                    }
                    Err(e) => {
                        let _ = init_tx.send(Err(format!("SetWindowsHookExW failed: {e}")));
                    }
                }
            })
            .map_err(|e| format!("spawn input hook thread failed: {e}"))?;

        match init_rx.recv() {
            Ok(Ok(())) => Ok(Self {
                rx,
                thread_id,
                join: Some(join),
            }),
            Ok(Err(e)) => Err(e),
            Err(_) => Err("input hook thread exited unexpectedly".into()),
        }
    }

    pub fn receiver(&self) -> &Receiver<MouseHookEvent> {
        &self.rx
    }
}

impl Drop for MouseHook {
    fn drop(&mut self) {
        let tid = self.thread_id.load(Ordering::Acquire);
        if tid != 0 {
            unsafe {
                let _ = PostThreadMessageW(tid, WM_QUIT, WPARAM(0), LPARAM(0));
            }
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

pub fn get_cursor_pos() -> Option<(i32, i32)> {
    let mut pt = POINT::default();
    unsafe { GetCursorPos(&mut pt) }.ok()?;
    Some((pt.x, pt.y))
}

pub fn is_left_button_down() -> bool {
    unsafe { GetAsyncKeyState(VK_LBUTTON.0 as i32) < 0 }
}

pub fn monitor_from_point(x: i32, y: i32) -> MonitorRect {
    unsafe {
        let hmon = MonitorFromPoint(POINT { x, y }, MONITOR_DEFAULTTONEAREST);
        let mut info = MONITORINFO {
            cbSize: std::mem::size_of::<MONITORINFO>() as u32,
            ..Default::default()
        };
        let _ = GetMonitorInfoW(hmon, &mut info);
        let mut dpi_x = 96u32;
        let mut dpi_y = 96u32;
        let _ = GetDpiForMonitor(hmon, MDT_EFFECTIVE_DPI, &mut dpi_x, &mut dpi_y);
        MonitorRect {
            x: info.rcMonitor.left,
            y: info.rcMonitor.top,
            width: info.rcMonitor.right - info.rcMonitor.left,
            height: info.rcMonitor.bottom - info.rcMonitor.top,
            dpi: dpi_x.max(96),
        }
    }
}
