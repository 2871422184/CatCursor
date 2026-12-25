use std::ffi::c_void;
use std::mem::size_of;

use tiny_skia::{Color, FillRule, Paint, PathBuilder, Pixmap, Transform};
use windows::core::BOOL;
use windows::Win32::Graphics::Gdi::{
    BI_RGB, BITMAPINFO, BITMAPINFOHEADER, CreateBitmap, CreateDIBSection, DIB_RGB_COLORS,
    DeleteObject, HGDIOBJ,
};
use windows::Win32::UI::WindowsAndMessaging::{
    CreateIconIndirect, GetSystemMetrics, HCURSOR, ICONINFO, SM_CXCURSOR, SPI_SETCURSORS,
    SYSTEM_CURSOR_ID, SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS, SetSystemCursor, SystemParametersInfoW,
};

const SYSTEM_CURSOR_IDS: [u32; 14] = [
    32512, 32513, 32514, 32515, 32516, 32642, 32643, 32644, 32645, 32646, 32648, 32649, 32650,
    32651,
];

/// Reloads the user's Windows cursor scheme without modifying the registry.
pub fn restore_system_cursors() -> bool {
    // SAFETY: SPI_SETCURSORS with null pvParam reloads the current user's cursor scheme.
    unsafe { SystemParametersInfoW(SPI_SETCURSORS, 0, None, SYSTEM_PARAMETERS_INFO_UPDATE_FLAGS(0)) }
        .is_ok()
}

fn render_laser_bgra(size: u32, hidden: bool) -> Vec<u8> {
    let mut pix = Pixmap::new(size, size).expect("cursor pixmap");
    pix.fill(Color::TRANSPARENT);
    if !hidden {
        let s = size as f32;
        let tf = Transform::from_translate(s * 0.5 + 0.5, s * 0.5 + 0.5)
            .pre_scale(s / 32.0, s / 32.0);
        let fill_circle = |pix: &mut Pixmap, r: f32, rgba: (u8, u8, u8, u8)| {
            if let Some(path) = PathBuilder::from_circle(0.0, 0.0, r) {
                let mut paint = Paint::default();
                paint.anti_alias = true;
                paint.set_color_rgba8(rgba.0, rgba.1, rgba.2, rgba.3);
                pix.fill_path(&path, &paint, FillRule::Winding, tf, None);
            }
        };
        for r in (6..=12).rev() {
            fill_circle(&mut pix, r as f32, (255, 12, 20, 30));
        }
        fill_circle(&mut pix, 5.0, (255, 255, 255, 255));
        fill_circle(&mut pix, 3.5, (255, 0, 0, 255));
        fill_circle(&mut pix, 1.0, (255, 255, 255, 255));
    }
    // tiny-skia stores premultiplied RGBA8; Windows 32-bit cursor DIB expects premultiplied BGRA8.
    let src = pix.data();
    let mut bgra = vec![0u8; src.len()];
    for (s, d) in src.chunks_exact(4).zip(bgra.chunks_exact_mut(4)) {
        d[0] = s[2];
        d[1] = s[1];
        d[2] = s[0];
        d[3] = s[3];
    }
    bgra
}

pub fn apply_laser_cursor(hidden: bool) -> Result<(), String> {
    // SAFETY: GetSystemMetrics is thread-safe and read-only.
    let raw_size = unsafe { GetSystemMetrics(SM_CXCURSOR) };
    let size = raw_size.max(32) as u32;
    let bgra = render_laser_bgra(size, hidden);

    let bmi = BITMAPINFO {
        bmiHeader: BITMAPINFOHEADER {
            biSize: size_of::<BITMAPINFOHEADER>() as u32,
            biWidth: size as i32,
            biHeight: -(size as i32), // top-down DIB
            biPlanes: 1,
            biBitCount: 32,
            biCompression: BI_RGB.0,
            ..Default::default()
        },
        ..Default::default()
    };

    unsafe {
        let mut bits: *mut c_void = std::ptr::null_mut();
        let color_bmp = CreateDIBSection(None, &bmi, DIB_RGB_COLORS, &mut bits, None, 0)
            .map_err(|e| format!("CreateDIBSection failed: {e}"))?;
        if bits.is_null() {
            let _ = DeleteObject(HGDIOBJ(color_bmp.0));
            return Err("CreateDIBSection returned null buffer".into());
        }
        std::ptr::copy_nonoverlapping(bgra.as_ptr(), bits as *mut u8, bgra.len());

        // Build 1bpp top-down AND mask matching GDI+ Bitmap.GetHicon() semantics:
        // bit = 1 for fully transparent pixels (alpha == 0), bit = 0 for visible pixels.
        // Crucially, when hidden == true (all color alpha == 0), Windows treats the cursor
        // as legacy 24-bit + 1bpp AND mask; all-1s mask ensures complete invisibility
        // instead of a solid black square!
        let mask_stride = ((size + 15) / 16) * 2;
        let mut mask_bytes = vec![0u8; (mask_stride * size) as usize];
        for y in 0..size {
            let row_off = (y * mask_stride) as usize;
            for x in 0..size {
                let alpha = bgra[((y * size + x) * 4 + 3) as usize];
                if alpha == 0 {
                    mask_bytes[row_off + (x / 8) as usize] |= 0x80 >> (x % 8);
                }
            }
        }
        let mask_bmp = CreateBitmap(
            size as i32,
            size as i32,
            1,
            1,
            Some(mask_bytes.as_ptr() as *const c_void),
        );
        if mask_bmp.is_invalid() {
            let _ = DeleteObject(HGDIOBJ(color_bmp.0));
            return Err("CreateBitmap mask failed".into());
        }

        let info = ICONINFO {
            fIcon: BOOL(0),
            xHotspot: size / 2,
            yHotspot: size / 2,
            hbmMask: mask_bmp,
            hbmColor: color_bmp,
        };

        let mut err_out: Option<String> = None;
        for id in SYSTEM_CURSOR_IDS {
            match CreateIconIndirect(&info) {
                Ok(hicon) => {
                    if let Err(e) = SetSystemCursor(HCURSOR(hicon.0), SYSTEM_CURSOR_ID(id)) {
                        err_out = Some(format!("SetSystemCursor({id}) failed: {e}"));
                        break;
                    }
                }
                Err(e) => {
                    err_out = Some(format!("CreateIconIndirect failed: {e}"));
                    break;
                }
            }
        }

        let _ = DeleteObject(HGDIOBJ(mask_bmp.0));
        let _ = DeleteObject(HGDIOBJ(color_bmp.0));

        if let Some(err) = err_out {
            return Err(err);
        }
    }
    Ok(())
}
