use windows::Win32::Foundation::{CloseHandle, ERROR_ALREADY_EXISTS, GetLastError, HANDLE};
use windows::Win32::System::Threading::CreateMutexW;
use windows::core::w;

pub struct SingleInstanceGuard {
    handle: HANDLE,
}

impl SingleInstanceGuard {
    /// Acquires `Local\CatCursor.Windows`. Returns `None` if another instance is already running.
    pub fn acquire() -> Option<Self> {
        // SAFETY: Win32 CreateMutexW with a valid null-terminated UTF-16 literal.
        let handle = unsafe { CreateMutexW(None, true, w!("Local\\CatCursor.Windows")) }.ok()?;
        let last_err = unsafe { GetLastError() };
        if last_err == ERROR_ALREADY_EXISTS {
            unsafe {
                let _ = CloseHandle(handle);
            }
            return None;
        }
        Some(Self { handle })
    }
}

impl Drop for SingleInstanceGuard {
    fn drop(&mut self) {
        if !self.handle.is_invalid() {
            // SAFETY: handle was created by CreateMutexW and is owned solely by this guard.
            unsafe {
                let _ = CloseHandle(self.handle);
            }
        }
    }
}
