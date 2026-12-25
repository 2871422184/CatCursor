use std::os::windows::ffi::OsStrExt;
use std::process::{Child, Command};

use windows::Win32::Foundation::{CloseHandle, HANDLE, WAIT_OBJECT_0};
use windows::Win32::System::Threading::{
    CreateEventW, EVENT_MODIFY_STATE, INFINITE, OpenEventW, OpenProcess, PROCESS_SYNCHRONIZE,
    ResetEvent, SYNCHRONIZATION_ACCESS_RIGHTS, SetEvent, WaitForSingleObject,
};
use windows::core::PCWSTR;

use super::cursor::{apply_laser_cursor, restore_system_cursors};

fn to_wide(s: &str) -> Vec<u16> {
    std::ffi::OsStr::new(s).encode_wide().chain(Some(0)).collect()
}

fn active_event_name(pid: u32) -> String {
    format!("Local\\CatCursor.Active.{pid}")
}

fn ready_event_name(pid: u32) -> String {
    format!("Local\\CatCursor.Active.{pid}.Ready")
}

/// Entrypoint for `--guard <parent_pid>`.
/// Waits until the parent exits; if the parent left custom cursors active, restores Windows cursors.
pub fn run_guard_process(parent_pid: u32) -> i32 {
    let active_w = to_wide(&active_event_name(parent_pid));
    let ready_w = to_wide(&ready_event_name(parent_pid));

    unsafe {
        let Ok(active_evt) = OpenEventW(
            SYNCHRONIZATION_ACCESS_RIGHTS(0x0010_0000), // SYNCHRONIZE
            false,
            PCWSTR(active_w.as_ptr()),
        ) else {
            return 1;
        };
        let Ok(parent) = OpenProcess(PROCESS_SYNCHRONIZE, false, parent_pid) else {
            let _ = CloseHandle(active_evt);
            return 1;
        };
        let Ok(ready_evt) = OpenEventW(EVENT_MODIFY_STATE, false, PCWSTR(ready_w.as_ptr())) else {
            let _ = CloseHandle(parent);
            let _ = CloseHandle(active_evt);
            return 1;
        };

        let _ = SetEvent(ready_evt);
        let _ = WaitForSingleObject(parent, INFINITE);
        if WaitForSingleObject(active_evt, 0) == WAIT_OBJECT_0 {
            restore_system_cursors();
        }

        let _ = CloseHandle(ready_evt);
        let _ = CloseHandle(parent);
        let _ = CloseHandle(active_evt);
    }
    0
}

/// Host-side manager for the crash-safe cursor watchdog process and system cursor state.
pub struct CursorGuardHost {
    active_evt: HANDLE,
    child: Option<Child>,
    active: bool,
}

impl CursorGuardHost {
    pub fn new() -> Result<Self, String> {
        let pid = std::process::id();
        let active_w = to_wide(&active_event_name(pid));
        let active_evt = unsafe { CreateEventW(None, true, false, PCWSTR(active_w.as_ptr())) }
            .map_err(|e| format!("CreateEventW(Active) failed: {e}"))?;
        Ok(Self {
            active_evt,
            child: None,
            active: false,
        })
    }

    pub fn start_guard(&mut self) -> Result<(), String> {
        if self.child.is_some() {
            return Ok(());
        }
        let pid = std::process::id();
        let ready_w = to_wide(&ready_event_name(pid));
        let ready_evt = unsafe { CreateEventW(None, true, false, PCWSTR(ready_w.as_ptr())) }
            .map_err(|e| format!("CreateEventW(Ready) failed: {e}"))?;

        let exe = std::env::current_exe().map_err(|e| format!("current_exe failed: {e}"))?;
        let child = Command::new(exe)
            .args(["--guard", &pid.to_string()])
            .spawn()
            .map_err(|e| format!("spawn guard failed: {e}"))?;

        let wait_res = unsafe { WaitForSingleObject(ready_evt, 5000) };
        unsafe {
            let _ = CloseHandle(ready_evt);
        }
        if wait_res != WAIT_OBJECT_0 {
            return Err("指针恢复进程启动超时".into());
        }
        self.child = Some(child);
        Ok(())
    }

    pub fn is_guard_alive(&mut self) -> bool {
        match self.child.as_mut() {
            Some(c) => matches!(c.try_wait(), Ok(None)),
            None => false,
        }
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    pub fn apply(&mut self, hidden: bool) -> Result<(), String> {
        if !self.is_guard_alive() {
            return Err("指针恢复进程未就绪".into());
        }
        unsafe {
            let _ = SetEvent(self.active_evt);
        }
        self.active = true;
        apply_laser_cursor(hidden)
    }

    pub fn restore(&mut self) {
        if self.active && restore_system_cursors() {
            unsafe {
                let _ = ResetEvent(self.active_evt);
            }
            self.active = false;
        }
    }
}

impl Drop for CursorGuardHost {
    fn drop(&mut self) {
        self.restore();
        if !self.active_evt.is_invalid() {
            unsafe {
                let _ = CloseHandle(self.active_evt);
            }
        }
    }
}
