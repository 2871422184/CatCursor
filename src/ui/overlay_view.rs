use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use gpui_kit::*;

use crate::config::AppConfig;
use crate::core::controller::{CatController, GrabOpts, PawSide};
use crate::core::math::{cos_e, sin_e};
use crate::core::rig::RigWorkspace;
use crate::core::yarn::YarnSim;
use crate::platform::cursor::restore_system_cursors;
use crate::platform::fullscreen::is_fullscreen_app_active;
use crate::platform::guard::CursorGuardHost;
use crate::platform::mouse_hook::{
    MonitorRect, MouseHook, MouseHookEvent, get_cursor_pos, is_left_button_down, monitor_from_point,
};
use crate::platform::overlay_hwnd::OverlayHwnd;
use crate::platform::tray::{AppTray, TrayCommand};
use crate::render::canvas2d::Canvas2D;
use crate::render::cat_painter::{CatDrawOptions, draw_cat};
use crate::render::yarn_painter::draw_yarn;

use super::SharedState;
use super::settings_window::open_settings_window;

const CANVAS_LOGICAL: u32 = 300;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunMode {
    Normal,
    SelfTest,
    BenchmarkDrag,
}

#[derive(Debug, Clone, Copy)]
struct SpriteRect {
    x: f32,
    y: f32,
    w: f32,
    h: f32,
}

pub struct OverlayView {
    shared: Arc<Mutex<SharedState>>,
    mode: RunMode,
    hwnd: Option<OverlayHwnd>,
    monitor: MonitorRect,

    hook: Option<MouseHook>,
    guard: Option<CursorGuardHost>,
    tray: Option<AppTray>,

    cat: Option<CatController>,
    rig_ws: RigWorkspace,
    yarn: Option<YarnSim>,
    held: bool,
    grabbed: bool,
    grip_time: f64,
    released_ms: f64,

    origin_pt: Option<(i32, i32)>,
    prev_pt: Option<(i32, i32)>,
    dragging: bool,
    drawn: bool,
    paused: bool,
    fullscreen_paused: bool,
    last_fs_check: Instant,
    closing: bool,

    cat_canvas: Canvas2D,
    yarn_canvas: Canvas2D,
    cat_img: Option<Arc<RenderImage>>,
    yarn_img: Option<Arc<RenderImage>>,
    cat_rect: Option<SpriteRect>,
    yarn_rect: Option<SpriteRect>,

    start_instant: Instant,
    last_frame: Instant,
    fps_window_start: f64,
    fps_frames: u32,
    fps_worst_ms: f64,
    bench_cpu_ms_sum: f64,
    bench_cpu_ms_max: f64,
    bench_cpu_frames: u32,

    // Self-test state machine
    test_step: usize,
    test_last_step: Instant,
    test_pt: (i32, i32),
    test_result: Option<Result<String, String>>,
}

impl OverlayView {
    pub fn new(
        shared: Arc<Mutex<SharedState>>,
        mode: RunMode,
        initial_monitor: MonitorRect,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Self {
        let hwnd = OverlayHwnd::from_has_window_handle(window);
        if let Some(h) = hwnd {
            h.configure_overlay(initial_monitor);
        }

        let (cfg, paused) = {
            let st = shared.lock().unwrap();
            (st.config.clone(), st.paused)
        };

        let mut guard = None;
        let mut hook = None;
        let mut tray = None;

        if mode == RunMode::Normal {
            if let Ok(mut g) = CursorGuardHost::new() {
                let _ = g.start_guard();
                guard = Some(g);
            }
            if let Ok(h) = MouseHook::start() {
                hook = Some(h);
            }
            if let Ok(t) = AppTray::new(&cfg, paused) {
                tray = Some(t);
            }
        }

        // Background ticker to poll tray events and Settings requests (including
        // waking the overlay from hidden/paused state via ShowWindow before cx.notify()).
        cx.spawn(async move |this: WeakEntity<Self>, cx: &mut AsyncApp| {
            loop {
                smol::Timer::after(Duration::from_millis(40)).await;
                let keep_going = this
                    .update(cx, |view, cx| {
                        if view.closing {
                            return false;
                        }
                        if view.poll_tray_and_requests(cx) {
                            cx.notify();
                        }
                        true
                    })
                    .unwrap_or(false);
                if !keep_going {
                    break;
                }
            }
        })
        .detach();

        let now = Instant::now();
        let dpi_px = (CANVAS_LOGICAL as f64 * initial_monitor.scale_factor()).round() as u32;
        let test_pt = (
            initial_monitor.x + initial_monitor.width / 2,
            initial_monitor.y + initial_monitor.height / 2,
        );

        Self {
            shared,
            mode,
            hwnd,
            monitor: initial_monitor,
            hook,
            guard,
            tray,
            cat: None,
            rig_ws: RigWorkspace::new(),
            yarn: None,
            held: false,
            grabbed: false,
            grip_time: 0.0,
            released_ms: 0.0,
            origin_pt: None,
            prev_pt: None,
            dragging: false,
            drawn: false,
            paused,
            fullscreen_paused: false,
            last_fs_check: now,
            closing: false,
            cat_canvas: Canvas2D::new(dpi_px, dpi_px),
            yarn_canvas: Canvas2D::new(dpi_px, dpi_px),
            cat_img: None,
            yarn_img: None,
            cat_rect: None,
            yarn_rect: None,
            start_instant: now,
            last_frame: now,
            fps_window_start: 0.0,
            fps_frames: 0,
            fps_worst_ms: 0.0,
            bench_cpu_ms_sum: 0.0,
            bench_cpu_ms_max: 0.0,
            bench_cpu_frames: 0,
            test_step: 0,
            test_last_step: now,
            test_pt,
            test_result: None,
        }
    }

    fn now_ms(&self) -> f64 {
        self.start_instant.elapsed().as_secs_f64() * 1000.0
    }

    fn reset_fps_window(&mut self) {
        self.fps_window_start = 0.0;
        self.fps_frames = 0;
        self.fps_worst_ms = 0.0;
        self.last_frame = Instant::now();
    }

    #[inline]
    fn effectively_paused(&self) -> bool {
        self.paused || self.fullscreen_paused
    }

    fn apply_cursor_policy(&mut self) {
        if self.mode != RunMode::Normal {
            return;
        }
        let keep_sys = self.shared.lock().unwrap().config.keep_system_cursor;
        let eff_paused = self.effectively_paused();
        let drawn = self.drawn;
        let dragging = self.dragging;
        if let Some(guard) = self.guard.as_mut() {
            if eff_paused || keep_sys || !drawn {
                guard.restore();
            } else {
                let _ = guard.apply(dragging);
            }
        }
    }

    fn apply_effective_pause_transition(&mut self, was_paused: bool) {
        let now_paused = self.effectively_paused();
        if was_paused == now_paused {
            return;
        }
        self.dragging = false;
        self.origin_pt = None;
        self.prev_pt = None;
        if now_paused {
            self.apply_cursor_policy();
            restore_system_cursors();
            self.held = false;
            self.grabbed = false;
            self.yarn = None;
            self.cat = None;
            self.cat_rect = None;
            self.yarn_rect = None;
            if let Some(h) = self.hwnd {
                h.set_visible(false);
            }
        } else {
            if let Some(hook) = self.hook.as_ref() {
                while hook.receiver().try_recv().is_ok() {}
            }
            self.reset_fps_window();
            if let Some(h) = self.hwnd {
                h.set_visible(true);
            }
            self.apply_cursor_policy();
        }
    }

    /// Shows or hides the desktop pet overlay directly via Win32 `ShowWindow` so waking
    /// from paused/hidden state NEVER deadlocks waiting for `render()` on a hidden HWND.
    fn set_paused(&mut self, paused: bool) -> bool {
        if self.mode != RunMode::Normal || self.paused == paused {
            return false;
        }
        let was_eff = self.effectively_paused();
        self.paused = paused;
        if paused {
            self.fullscreen_paused = false;
        }

        {
            let mut st = self.shared.lock().unwrap();
            st.paused = self.paused;
            st.fullscreen_paused = self.fullscreen_paused;
            if let Some(tray) = self.tray.as_ref() {
                tray.sync_state(&st.config, self.paused);
            }
        }

        self.apply_effective_pause_transition(was_eff);
        true
    }

    fn set_fullscreen_paused(&mut self, fs_paused: bool) -> bool {
        if self.mode != RunMode::Normal || self.fullscreen_paused == fs_paused {
            return false;
        }
        let was_eff = self.effectively_paused();
        self.fullscreen_paused = fs_paused;
        {
            let mut st = self.shared.lock().unwrap();
            st.fullscreen_paused = fs_paused;
        }
        self.apply_effective_pause_transition(was_eff);
        true
    }

    fn stop_cat(&mut self, window: &mut Window) {
        self.held = false;
        self.grabbed = false;
        self.yarn = None;
        self.cat = None;
        self.cat_rect = None;
        self.yarn_rect = None;
        if let Some(img) = self.cat_img.take() {
            let _ = window.drop_image(img);
        }
        if let Some(img) = self.yarn_img.take() {
            let _ = window.drop_image(img);
        }
    }

    fn poll_tray_and_requests(&mut self, cx: &mut Context<Self>) -> bool {
        let mut changed = false;
        let cmds = self
            .tray
            .as_ref()
            .map(|t| t.poll_commands())
            .unwrap_or_default();

        for cmd in cmds {
            changed = true;
            match cmd {
                TrayCommand::SetCoat(coat) => {
                    let mut st = self.shared.lock().unwrap();
                    st.set_coat(coat);
                    if let Some(t) = self.tray.as_ref() {
                        t.sync_state(&st.config, st.paused);
                    }
                }
                TrayCommand::SetSize(size) => {
                    let mut st = self.shared.lock().unwrap();
                    st.set_size(size);
                    if let Some(t) = self.tray.as_ref() {
                        t.sync_state(&st.config, st.paused);
                    }
                }
                TrayCommand::SetDistance(dist) => {
                    let mut st = self.shared.lock().unwrap();
                    st.set_distance(dist);
                    if let Some(t) = self.tray.as_ref() {
                        t.sync_state(&st.config, st.paused);
                    }
                }
                TrayCommand::ToggleKeepSystemCursor => {
                    let mut st = self.shared.lock().unwrap();
                    let next = !st.config.keep_system_cursor;
                    st.set_keep_system_cursor(next);
                    if let Some(t) = self.tray.as_ref() {
                        t.sync_state(&st.config, st.paused);
                    }
                    drop(st);
                    self.apply_cursor_policy();
                }
                TrayCommand::ToggleAutoPauseFullscreen => {
                    let mut st = self.shared.lock().unwrap();
                    let next = !st.config.auto_pause_fullscreen;
                    st.set_auto_pause_fullscreen(next);
                    if let Some(t) = self.tray.as_ref() {
                        t.sync_state(&st.config, st.paused);
                    }
                }
                TrayCommand::OpenSettings => {
                    open_settings_window(self.shared.clone(), cx);
                }
                TrayCommand::TogglePause => {
                    let next = !self.paused;
                    if self.set_paused(next) {
                        changed = true;
                    }
                }
                TrayCommand::Quit => {
                    self.shutdown(cx);
                    return false;
                }
            }
        }

        // Sync changes triggered from SettingsWindow
        let (want_open, want_quit, want_paused, dirty) = {
            let mut st = self.shared.lock().unwrap();
            let o = std::mem::take(&mut st.request_open_settings);
            let q = std::mem::take(&mut st.request_quit);
            let p = st.request_set_paused.take();
            let d = std::mem::take(&mut st.settings_dirty);
            if d {
                if let Some(t) = self.tray.as_ref() {
                    t.sync_state(&st.config, st.paused);
                }
            }
            (o, q, p, d)
        };
        if want_quit {
            self.shutdown(cx);
            return false;
        }
        if let Some(p) = want_paused {
            if self.set_paused(p) {
                changed = true;
            }
        }
        if want_open {
            open_settings_window(self.shared.clone(), cx);
        }
        if dirty {
            changed = true;
            self.apply_cursor_policy();
        }

        // Periodically check whether a fullscreen game/video/app is active (~4 Hz).
        if self.mode == RunMode::Normal && self.last_fs_check.elapsed() >= Duration::from_millis(240)
        {
            self.last_fs_check = Instant::now();
            let auto_fs = self.shared.lock().unwrap().config.auto_pause_fullscreen;
            let want_fs = auto_fs && !self.paused && is_fullscreen_app_active();
            if self.set_fullscreen_paused(want_fs) {
                changed = true;
            }
        }
        changed
    }

    fn shutdown(&mut self, cx: &mut Context<Self>) {
        self.closing = true;
        if let Some(g) = self.guard.as_mut() {
            g.restore();
        }
        restore_system_cursors();
        self.hook = None;
        self.tray = None;
        cx.quit();
    }

    fn ensure_monitor(&mut self, px: i32, py: i32, window: &mut Window) {
        let mon = monitor_from_point(px, py);
        if mon != self.monitor {
            self.monitor = mon;
            if let Some(h) = self.hwnd {
                h.reposition(mon);
            }
            self.stop_cat(window);
            self.prev_pt = None;
        }
    }

    fn logical_size(&self) -> (f64, f64) {
        let sf = self.monitor.scale_factor();
        (self.monitor.width as f64 / sf, self.monitor.height as f64 / sf)
    }

    fn screen_to_logical(&self, px: i32, py: i32) -> (f64, f64) {
        let sf = self.monitor.scale_factor();
        (
            (px - self.monitor.x) as f64 / sf,
            (py - self.monitor.y) as f64 / sf,
        )
    }

    fn begin_yarn(&mut self, lx: f64, ly: f64, scale: f64) {
        let (lw, lh) = self.logical_size();
        let mut yarn = YarnSim::new();
        yarn.set_bounds(0.0, lw, 0.0, lh, scale, true);
        yarn.place_at_screen(lx, ly);
        let r = yarn.b.r;
        self.yarn = Some(yarn);
        self.held = true;
        self.grip_time = 0.0;
        self.grabbed = self
            .cat
            .as_mut()
            .map(|c| {
                c.grab(GrabOpts {
                    height: r * 1.45 / scale,
                    dy: r * cos_e(),
                    until_ms: f64::INFINITY,
                })
            })
            .unwrap_or(false);
    }

    fn release_yarn(&mut self, now_ms: f64) {
        if let Some(c) = self.cat.as_mut() {
            c.drop_grab();
        }
        self.held = false;
        self.released_ms = now_ms;
        if let Some(y) = self.yarn.as_mut() {
            y.release_clamp_speed();
        }
    }

    fn feed_input(
        &mut self,
        px: i32,
        py: i32,
        action: &str,
        dx: i32,
        dy: i32,
        now_ms: f64,
        window: &mut Window,
    ) {
        self.ensure_monitor(px, py, window);
        self.prev_pt = Some((px, py));
        let (lx, ly) = self.screen_to_logical(px, py);
        let (lw, lh) = self.logical_size();
        let (coat, scale, reach_scale) = {
            let st = self.shared.lock().unwrap();
            (
                st.config.coat,
                st.config.size.scale(),
                st.config.distance.reach_scale(),
            )
        };

        let cat = self.cat.get_or_insert_with(|| {
            let mut c = CatController::new(lx, ly, scale);
            c.set_bounds(lw, lh);
            c.set_reach_scale(reach_scale);
            c.set_animal(coat.animal());
            c
        });
        cat.set_scale(scale);
        cat.set_reach_scale(reach_scale);
        cat.set_animal(coat.animal());
        cat.pointer_move(lx, ly, now_ms);

        match action {
            "drag" => {
                if !self.held {
                    self.begin_yarn(lx, ly, scale);
                }
            }
            "drop" => {
                if self.held {
                    self.release_yarn(now_ms);
                }
            }
            "scroll" => {
                if let Some(c) = self.cat.as_mut() {
                    c.scroll(dx as f64, dy as f64, now_ms);
                }
            }
            "left" => {
                if let Some(c) = self.cat.as_mut() {
                    c.press(PawSide::Left, lx, ly, now_ms);
                }
            }
            "right" => {
                if let Some(c) = self.cat.as_mut() {
                    c.press(PawSide::Right, lx, ly, now_ms);
                }
            }
            "both" => {
                if let Some(c) = self.cat.as_mut() {
                    c.press(PawSide::Both, lx, ly, now_ms);
                }
            }
            _ => {}
        }
    }

    fn process_normal_inputs(&mut self, now_ms: f64, window: &mut Window) {
        let mut events = Vec::new();
        if let Some(hook) = self.hook.as_ref() {
            while let Ok(ev) = hook.receiver().try_recv() {
                events.push(ev);
            }
        }
        for ev in events {
            match ev {
                MouseHookEvent::LeftDown(x, y) => {
                    self.origin_pt = Some((x, y));
                    self.feed_input(x, y, "left", 0, 0, now_ms, window);
                }
                MouseHookEvent::LeftUp(x, y) => {
                    self.origin_pt = None;
                    if self.dragging {
                        self.dragging = false;
                        self.apply_cursor_policy();
                        self.feed_input(x, y, "drop", 0, 0, now_ms, window);
                    }
                }
                MouseHookEvent::RightDown(x, y) => {
                    self.feed_input(x, y, "right", 0, 0, now_ms, window);
                }
                MouseHookEvent::MiddleDown(x, y) => {
                    self.feed_input(x, y, "both", 0, 0, now_ms, window);
                }
                MouseHookEvent::Scroll { x, y, dx, dy } => {
                    self.feed_input(x, y, "scroll", dx, dy, now_ms, window);
                }
                MouseHookEvent::VolumeMeow { loud } => {
                    if let Some(cat) = self.cat.as_mut() {
                        cat.meow(if loud { 1.0 } else { 0.0 });
                    }
                }
            }
        }

        if let Some((px, py)) = get_cursor_pos() {
            if let Some((ox, oy)) = self.origin_pt {
                if !is_left_button_down() {
                    self.origin_pt = None;
                    if self.dragging {
                        self.dragging = false;
                        self.apply_cursor_policy();
                        self.feed_input(px, py, "drop", 0, 0, now_ms, window);
                    }
                } else if !self.dragging {
                    let dx = (px - ox) as i64;
                    let dy = (py - oy) as i64;
                    if dx * dx + dy * dy >= 9 {
                        self.dragging = true;
                        self.apply_cursor_policy();
                        self.feed_input(px, py, "drag", 0, 0, now_ms, window);
                    }
                }
            }
            if self.prev_pt != Some((px, py)) || self.cat.is_none() {
                self.feed_input(px, py, "", 0, 0, now_ms, window);
            }
        }
    }

    fn step_self_test(&mut self, now_ms: f64, window: &mut Window, cx: &mut Context<Self>) {
        const ACTIONS: [&str; 8] = ["", "left", "right", "both", "scroll", "drag", "", "drop"];
        if self.test_step < ACTIONS.len() {
            if self.test_step == 0 || self.test_last_step.elapsed() >= Duration::from_millis(180) {
                let action = ACTIONS[self.test_step];
                self.test_pt.0 += 10;
                self.test_pt.1 += 5;
                self.feed_input(
                    self.test_pt.0,
                    self.test_pt.1,
                    action,
                    0,
                    120,
                    now_ms,
                    window,
                );
                if action == "drag" && !(self.held && self.yarn.is_some()) {
                    self.test_result = Some(Err("drag failed: yarn not held".into()));
                }
                self.test_step += 1;
                self.test_last_step = Instant::now();
            }
        } else if self.test_last_step.elapsed() >= Duration::from_millis(180) {
            let visible = self.cat_canvas.visible_pixel_count();
            let click_ok = self.hwnd.map(|h| h.is_click_through()).unwrap_or(false);
            let os_hit_ok = self
                .hwnd
                .map(|h| h.verify_os_click_through(self.monitor))
                .unwrap_or(false);
            let res = if let Some(err) = self.test_result.take() {
                err
            } else if !self.drawn {
                Err("cat never drawn".into())
            } else if self.held || self.yarn.is_none() {
                Err(format!(
                    "expected released yarn (held={}, yarn={})",
                    self.held,
                    self.yarn.is_some()
                ))
            } else if visible < 10 || visible > 200_000 {
                Err(format!("unexpected visible pixels: {visible}"))
            } else if !click_ok {
                Err("overlay HWND missing WS_EX_LAYERED|WS_EX_TRANSPARENT|WS_EX_NOACTIVATE".into())
            } else if !os_hit_ok {
                Err("WindowFromPoint still hit overlay HWND (not click-through!)".into())
            } else {
                Ok(format!(
                    "PASS monitor={}x{}@{}dpi visible_pixels={} click_through=true os_hittest=true",
                    self.monitor.width, self.monitor.height, self.monitor.dpi, visible
                ))
            };
            let log_dir = AppConfig::data_dir();
            let _ = std::fs::create_dir_all(&log_dir);
            let log_path = log_dir.join("test.log");
            match res {
                Ok(msg) => {
                    let _ = std::fs::write(&log_path, &msg);
                    println!("{msg}");
                    self.closing = true;
                    cx.quit();
                }
                Err(err) => {
                    let _ = std::fs::write(&log_path, &err);
                    eprintln!("SELF-TEST FAILED: {err}");
                    self.closing = true;
                    std::process::exit(1);
                }
            }
        }
    }

    fn step_benchmark_drag(&mut self, now_ms: f64, window: &mut Window, cx: &mut Context<Self>) {
        let t = now_ms / 1000.0;
        let x = self.monitor.x + (650.0 + 220.0 * (t * 3.0).sin()).round() as i32;
        let y = self.monitor.y + (480.0 + 100.0 * (t * 2.0).cos()).round() as i32;
        let act = if !self.held { "drag" } else { "" };
        self.feed_input(x, y, act, 0, 0, now_ms, window);
        if t >= 3.6 {
            let st = self.shared.lock().unwrap();
            let avg_cpu = if self.bench_cpu_frames > 0 {
                self.bench_cpu_ms_sum / self.bench_cpu_frames as f64
            } else {
                0.0
            };
            println!(
                "fps {:.1} worstMs {:.1} avgCpuMs {:.2} maxCpuMs {:.2}",
                st.perf.fps, st.perf.worst_ms, avg_cpu, self.bench_cpu_ms_max
            );
            self.closing = true;
            cx.quit();
        }
    }

    fn tick_frame(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        if self.closing {
            return;
        }
        let want_paused = self.shared.lock().unwrap().request_set_paused.take();
        if let Some(p) = want_paused {
            self.set_paused(p);
        }
        if self.effectively_paused() {
            if let Some(img) = self.cat_img.take() {
                let _ = window.drop_image(img);
            }
            if let Some(img) = self.yarn_img.take() {
                let _ = window.drop_image(img);
            }
            return;
        }

        // Check guard watchdog health in Normal mode
        if self.mode == RunMode::Normal {
            if let Some(g) = self.guard.as_mut() {
                if !g.is_guard_alive() {
                    g.restore();
                    let _ = g.start_guard();
                }
            }
        }

        let now = Instant::now();
        let dt_ms = (now - self.last_frame).as_secs_f64() * 1000.0;
        let dt = (dt_ms / 1000.0).clamp(0.001, 0.05);
        self.last_frame = now;
        let now_ms = self.now_ms();

        // Sliding 3s FPS telemetry matching desktop.js
        if self.fps_window_start == 0.0 {
            self.fps_window_start = now_ms;
        }
        if now_ms > self.fps_window_start + 500.0 {
            self.fps_frames += 1;
            self.fps_worst_ms = self.fps_worst_ms.max(dt_ms);
            if now_ms > self.fps_window_start + 3500.0 {
                let elapsed = (now_ms - self.fps_window_start - 500.0).max(1.0);
                let fps = 1000.0 * self.fps_frames as f64 / elapsed;
                let worst = self.fps_worst_ms;
                let tip = format!("猫猫光标 · fps {:.1} worstMs {:.1}", fps, worst);
                if let Some(tray) = self.tray.as_ref() {
                    tray.set_tooltip(&tip);
                }
                {
                    let mut st = self.shared.lock().unwrap();
                    st.perf.fps = fps;
                    st.perf.worst_ms = worst;
                }
                self.fps_window_start = 0.0;
                self.fps_frames = 0;
                self.fps_worst_ms = 0.0;
            }
        }

        match self.mode {
            RunMode::Normal => self.process_normal_inputs(now_ms, window),
            RunMode::SelfTest => self.step_self_test(now_ms, window, cx),
            RunMode::BenchmarkDrag => self.step_benchmark_drag(now_ms, window, cx),
        }

        let (coat, scale, reach_scale) = {
            let st = self.shared.lock().unwrap();
            (
                st.config.coat,
                st.config.size.scale(),
                st.config.distance.reach_scale(),
            )
        };
        let Some(cat) = self.cat.as_mut() else {
            window.request_animation_frame();
            return;
        };
        cat.set_scale(scale);
        cat.set_reach_scale(reach_scale);
        cat.set_animal(coat.animal());

        let out = cat.update(dt, Some(now_ms));
        self.shared.lock().unwrap().perf.state = out.state;

        let sf = window.scale_factor() as f64;
        let px_dim = (CANVAS_LOGICAL as f64 * sf).round().max(1.0) as u32;
        let (lw, lh) = self.logical_size();

        // Render cat to local 300x300 logical canvas, then upload ONLY its tight cropped bbox
        let cx_off = out.x.round() - 150.0;
        let cy_off = out.y.round() - 190.0;
        self.cat_canvas.ensure_size(px_dim, px_dim);
        self.cat_canvas.clear();
        self.cat_canvas.scale(sf, sf);
        self.cat_canvas.translate(-cx_off, -cy_off);
        draw_cat(
            &mut self.cat_canvas,
            &mut self.rig_ws,
            &out.pose,
            CatDrawOptions {
                x: out.x,
                y: out.y,
                scale: out.scale,
                coat,
                view: Some([0.0, 0.0, lw, lh]),
            },
        );
        if let Some((ox, oy, cropped)) = self.cat_canvas.to_gpui_bgra_cropped() {
            let cw = cropped.width() as f64 / sf;
            let ch = cropped.height() as f64 / sf;
            let new_cat_img = Arc::new(RenderImage::new([image::Frame::new(cropped)]));
            if let Some(old) = self.cat_img.replace(new_cat_img) {
                let _ = window.drop_image(old);
            }
            self.cat_rect = Some(SpriteRect {
                x: (cx_off + ox as f64 / sf) as f32,
                y: (cy_off + oy as f64 / sf) as f32,
                w: cw as f32,
                h: ch as f32,
            });
        } else {
            self.cat_rect = None;
            if let Some(old) = self.cat_img.take() {
                let _ = window.drop_image(old);
            }
        }

        // Update & render yarn if active
        if self.yarn.is_some() {
            let sin = sin_e();
            let cos = cos_e();
            if self.held {
                if !self.grabbed {
                    let r = self.yarn.as_ref().unwrap().b.r;
                    self.grabbed = self
                        .cat
                        .as_mut()
                        .map(|c| {
                            c.grab(GrabOpts {
                                height: r * 1.45 / out.scale,
                                dy: r * cos,
                                until_ms: f64::INFINITY,
                            })
                        })
                        .unwrap_or(false);
                }
                self.grip_time += dt;
                let g = out.grip.map(|gr| gr.g).unwrap_or(0.0);
                let gx = out.grip.map(|gr| gr.x).unwrap_or(0.0);
                let gy = out.grip.map(|gr| gr.y).unwrap_or(0.0);
                let angle = out.pose.root.yaw;
                let yarn = self.yarn.as_mut().unwrap();
                let r = yarn.b.r;
                let hx = out.hotspot_x;
                let hy = out.hotspot_y + r * cos;
                let tx = hx + g * (gx + angle.sin() * r * 0.85 - hx);
                let ty = hy + g * (gy + angle.cos() * r * 0.85 * sin - hy);
                let blend = (1.0 - (-dt / 0.035).exp()).max((self.grip_time / 0.3).min(1.0));
                let nx = yarn.b.x + (tx - yarn.b.x) * blend;
                let nz = yarn.b.z + (ty / sin - yarn.b.z) * blend;
                yarn.carry(nx, nz, dt);
            } else if now_ms - self.released_ms >= 900.0 {
                self.yarn = None;
                self.yarn_rect = None;
                if let Some(old) = self.yarn_img.take() {
                    let _ = window.drop_image(old);
                }
            }
        }

        if let Some(yarn) = self.yarn.as_mut() {
            yarn.step(dt, self.held);
            let opacity = if self.held {
                1.0_f32
            } else {
                ((900.0 - (now_ms - self.released_ms)) / 500.0).clamp(0.0, 1.0) as f32
            };
            let yx = yarn.b.x.round() - 150.0;
            let yy = (yarn.b.z * sin_e()).round() - 150.0;
            self.yarn_canvas.ensure_size(px_dim, px_dim);
            self.yarn_canvas.clear();
            self.yarn_canvas.scale(sf, sf);
            self.yarn_canvas.translate(-yx, -yy);
            draw_yarn(&mut self.yarn_canvas, yarn, opacity);
            if let Some((ox, oy, cropped)) = self.yarn_canvas.to_gpui_bgra_cropped() {
                let cw = cropped.width() as f64 / sf;
                let ch = cropped.height() as f64 / sf;
                let new_yarn_img = Arc::new(RenderImage::new([image::Frame::new(cropped)]));
                if let Some(old) = self.yarn_img.replace(new_yarn_img) {
                    let _ = window.drop_image(old);
                }
                self.yarn_rect = Some(SpriteRect {
                    x: (yx + ox as f64 / sf) as f32,
                    y: (yy + oy as f64 / sf) as f32,
                    w: cw as f32,
                    h: ch as f32,
                });
            } else {
                self.yarn_rect = None;
                if let Some(old) = self.yarn_img.take() {
                    let _ = window.drop_image(old);
                }
            }
        }

        if !self.drawn {
            self.drawn = true;
            self.apply_cursor_policy();
        }

        if self.mode == RunMode::BenchmarkDrag {
            let cpu_ms = now.elapsed().as_secs_f64() * 1000.0;
            self.bench_cpu_ms_sum += cpu_ms;
            self.bench_cpu_ms_max = self.bench_cpu_ms_max.max(cpu_ms);
            self.bench_cpu_frames += 1;
        }

        window.request_animation_frame();
    }
}

impl Render for OverlayView {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        self.tick_frame(window, cx);

        let cat_img = self.cat_img.clone();
        let cat_rect = self.cat_rect;
        let yarn_img = self.yarn_img.clone();
        let yarn_rect = self.yarn_rect;

        div()
            .size_full()
            .bg(transparent_black())
            .child(
                canvas(
                    |bounds, _, _| bounds,
                    move |_, _, window, _| {
                        if let (Some(img), Some(r)) = (cat_img.clone(), cat_rect) {
                            let b = Bounds {
                                origin: point(px(r.x), px(r.y)),
                                size: size(px(r.w), px(r.h)),
                            };
                            let _ = window.paint_image(b, b, Corners::default(), img, 0, false);
                        }
                        if let (Some(img), Some(r)) = (yarn_img.clone(), yarn_rect) {
                            let b = Bounds {
                                origin: point(px(r.x), px(r.y)),
                                size: size(px(r.w), px(r.h)),
                            };
                            let _ = window.paint_image(b, b, Corners::default(), img, 0, false);
                        }
                    },
                )
                .size_full(),
            )
    }
}
