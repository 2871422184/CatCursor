use std::cell::Cell;
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use gpui_kit::component::TitleBar;
use gpui_kit::component::switch::Switch;
use gpui_kit::*;

use crate::config::{CatSize, FollowDistance};
use crate::core::clips::ClipId;
use crate::core::coats::{CoatId, Rgb};
use crate::core::controller::{CatController, GrabOpts, PawSide};
use crate::core::math::{cos_e, sin_e};
use crate::core::rig::RigWorkspace;
use crate::core::yarn::YarnSim;
use crate::render::canvas2d::{Canvas2D, ellipse_path};
use crate::render::cat_painter::{CatDrawOptions, draw_cat};
use crate::render::yarn_painter::draw_yarn;

use super::SharedState;

const WIN_W: f32 = 444.0;
const WIN_H: f32 = 664.0;
const PREVIEW_W: f32 = 392.0;
const PREVIEW_H: f32 = 166.0;
const STAGE_CX: f64 = PREVIEW_W as f64 * 0.5;
const STAGE_CY: f64 = PREVIEW_H as f64 * 0.68;

// Warm-cute macOS Light palette
const COL_BG: u32 = 0xF6F3EE;
const COL_CARD: u32 = 0xFFFFFF;
const COL_CARD_BORDER: u32 = 0xEAE3D8;
const COL_DIVIDER: u32 = 0xF2ECE4;
const COL_STAGE_BG: u32 = 0xFBF8F3;
const COL_STAGE_BORDER: u32 = 0xEDE5D9;
const COL_SEG_TRACK: u32 = 0xF0EBE3;
const COL_TEXT: u32 = 0x1E1B18;
const COL_MUTED: u32 = 0x7D7469;
const COL_ACCENT: u32 = 0xF97316;
const COL_ACCENT_SOFT: u32 = 0xFFF3E6;
const COL_ACCENT_BORDER: u32 = 0xFED7AA;
const COL_ACCENT_TEXT: u32 = 0xC2410C;

pub fn open_settings_window(shared: Arc<Mutex<SharedState>>, cx: &mut App) {
    if let Some(existing) = shared.lock().unwrap().settings_window {
        let activated = existing
            .update(cx, |_, window, _| {
                window.activate_window();
            })
            .is_ok();
        if activated {
            return;
        }
        shared.lock().unwrap().settings_window = None;
    }

    let bounds = Bounds::centered(None, size(px(WIN_W), px(WIN_H)), cx);
    let options = WindowOptions {
        window_bounds: Some(WindowBounds::Windowed(bounds)),
        window_background: WindowBackgroundAppearance::Opaque,
        is_resizable: false,
        focus: true,
        show: true,
        ..TitleBar::window_options()
    };

    let shared_clone = shared.clone();
    gpui_kit::open_window(options, cx, move |_, cx| {
        cx.new(|cx| SettingsView::new(shared_clone, cx))
    })
    .detach();
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DemoAction {
    Paw,
    Yarn,
    Roll,
    SoftMeow,
    LoudMeow,
    Purr,
    Spin,
    Sleep,
    Loading,
}

#[derive(Debug, Clone, Copy)]
struct CropRect {
    x: f32,
    y: f32,
    w: f32,
    h: f32,
}

pub struct SettingsView {
    shared: Arc<Mutex<SharedState>>,
    preview_cat: CatController,
    rig_ws: RigWorkspace,
    preview_yarn: Option<YarnSim>,
    yarn_held: bool,
    yarn_started_ms: f64,
    yarn_released_ms: f64,
    yarn_grip_time: f64,

    canvas: Canvas2D,
    preview_img: Option<Arc<RenderImage>>,
    preview_rect: Option<CropRect>,
    preview_origin: Rc<Cell<(f32, f32)>>,

    paw_cycle: usize,
    last_demo: Option<DemoAction>,
    start_instant: Instant,
    last_frame: Instant,
    last_bg_render: Instant,
    registered_handle: bool,
}

impl Drop for SettingsView {
    fn drop(&mut self) {
        if let Ok(mut st) = self.shared.lock() {
            st.settings_window = None;
        }
    }
}

impl SettingsView {
    pub fn new(shared: Arc<Mutex<SharedState>>, cx: &mut Context<Self>) -> Self {
        let (coat, scale, reach_scale) = {
            let st = shared.lock().unwrap();
            (
                st.config.coat,
                st.config.size.scale(),
                st.config.distance.reach_scale(),
            )
        };
        let mut cat = CatController::new(STAGE_CX, STAGE_CY, scale);
        cat.set_bounds(PREVIEW_W as f64, PREVIEW_H as f64);
        cat.set_reach_scale(reach_scale);
        cat.set_animal(coat.animal());
        cat.set_stay_at(Some((STAGE_CX, STAGE_CY)));
        cat.recenter_to(STAGE_CX, STAGE_CY);

        cx.spawn(async move |this: WeakEntity<Self>, cx: &mut AsyncApp| {
            loop {
                smol::Timer::after(Duration::from_millis(120)).await;
                let alive = this
                    .update(cx, |_, cx| {
                        cx.notify();
                        true
                    })
                    .unwrap_or(false);
                if !alive {
                    break;
                }
            }
        })
        .detach();

        let now = Instant::now();
        Self {
            shared,
            preview_cat: cat,
            rig_ws: RigWorkspace::new(),
            preview_yarn: None,
            yarn_held: false,
            yarn_started_ms: 0.0,
            yarn_released_ms: 0.0,
            yarn_grip_time: 0.0,
            canvas: Canvas2D::new(PREVIEW_W as u32, PREVIEW_H as u32),
            preview_img: None,
            preview_rect: None,
            preview_origin: Rc::new(Cell::new((0.0, 0.0))),
            paw_cycle: 0,
            last_demo: None,
            start_instant: now,
            last_frame: now,
            last_bg_render: now,
            registered_handle: false,
        }
    }

    fn now_ms(&self) -> f64 {
        self.start_instant.elapsed().as_secs_f64() * 1000.0
    }

    fn clear_preview_yarn(&mut self) {
        self.preview_yarn = None;
        self.yarn_held = false;
        self.yarn_grip_time = 0.0;
        self.preview_cat.drop_grab();
    }

    fn run_demo(&mut self, action: DemoAction) {
        let now_ms = self.now_ms();
        self.last_demo = Some(action);
        if action != DemoAction::Yarn {
            self.clear_preview_yarn();
        }
        self.preview_cat.set_stay_at(Some((STAGE_CX, STAGE_CY)));

        match action {
            DemoAction::Paw => {
                let clip = match self.paw_cycle % 3 {
                    0 => ClipId::PawLeft,
                    1 => ClipId::PawRight,
                    _ => ClipId::PawBoth,
                };
                self.paw_cycle = self.paw_cycle.wrapping_add(1);
                self.preview_cat.trigger(clip);
            }
            DemoAction::Yarn => {
                let scale = self.shared.lock().unwrap().config.size.scale();
                let mut yarn = YarnSim::new();
                yarn.set_bounds(
                    16.0,
                    PREVIEW_W as f64 - 16.0,
                    16.0,
                    PREVIEW_H as f64 - 12.0,
                    scale,
                    true,
                );
                let yx = STAGE_CX - 28.0 * scale;
                let yy = STAGE_CY + 18.0 * scale;
                yarn.place_at_screen(yx, yy);
                let r = yarn.b.r;
                self.preview_yarn = Some(yarn);
                self.yarn_held = true;
                self.yarn_started_ms = now_ms;
                self.yarn_grip_time = 0.0;
                self.preview_cat.grab(GrabOpts {
                    height: r * 1.45 / scale,
                    dy: r * cos_e(),
                    until_ms: now_ms + 1650.0,
                });
            }
            DemoAction::Roll => {
                self.preview_cat.trigger(ClipId::Roll);
            }
            DemoAction::SoftMeow => {
                self.preview_cat.meow(0.0);
            }
            DemoAction::LoudMeow => {
                self.preview_cat.meow(1.0);
            }
            DemoAction::Purr => {
                self.preview_cat.trigger(ClipId::Purr360);
            }
            DemoAction::Spin => {
                self.preview_cat.trigger(ClipId::SpinFall);
            }
            DemoAction::Sleep => {
                self.preview_cat.trigger(ClipId::LieDown);
            }
            DemoAction::Loading => {
                self.preview_cat.trigger(ClipId::Loading);
            }
        }
    }

    fn render_preview(&mut self, window: &mut Window) {
        let active = window.is_window_active();
        let (paused, fs_paused) = {
            let st = self.shared.lock().unwrap();
            (st.paused, st.fullscreen_paused)
        };
        let full_rate = active || paused || fs_paused;
        let now = Instant::now();
        if !full_rate
            && self.preview_img.is_some()
            && (now - self.last_bg_render) < Duration::from_millis(80)
        {
            return;
        }
        self.last_bg_render = now;

        let dt = (now - self.last_frame).as_secs_f64().clamp(0.001, 0.05);
        self.last_frame = now;
        let now_ms = self.now_ms();

        let (coat, scale, reach_scale) = {
            let st = self.shared.lock().unwrap();
            (
                st.config.coat,
                st.config.size.scale(),
                st.config.distance.reach_scale(),
            )
        };
        self.preview_cat.set_scale(scale);
        self.preview_cat.set_reach_scale(reach_scale);
        self.preview_cat.set_animal(coat.animal());
        let out = self.preview_cat.update(dt, Some(now_ms));

        if self.preview_yarn.is_some() {
            let sin = sin_e();
            if self.yarn_held {
                let elapsed = (now_ms - self.yarn_started_ms) / 1000.0;
                if elapsed >= 1.65 {
                    self.yarn_held = false;
                    self.yarn_released_ms = now_ms;
                    self.preview_cat.drop_grab();
                    if let Some(y) = self.preview_yarn.as_mut() {
                        y.b.vx = -220.0;
                        y.b.vz = 75.0;
                        y.release_clamp_speed();
                    }
                } else {
                    self.yarn_grip_time += dt;
                    let g = out.grip.map(|gr| gr.g).unwrap_or(0.0);
                    let gx = out.grip.map(|gr| gr.x).unwrap_or(STAGE_CX);
                    let gy = out.grip.map(|gr| gr.y).unwrap_or(STAGE_CY);
                    let angle = out.pose.root.yaw;
                    let yarn = self.preview_yarn.as_mut().unwrap();
                    let r = yarn.b.r;
                    let wobble_x = (elapsed * 6.5).sin() * 14.0;
                    let wobble_y = (elapsed * 4.5).cos() * 4.0;
                    let base_x = STAGE_CX - 26.0 * scale + wobble_x;
                    let base_y = STAGE_CY + 16.0 * scale + wobble_y;
                    let tx = base_x + g * (gx + angle.sin() * r * 0.85 - base_x);
                    let ty = base_y + g * (gy + angle.cos() * r * 0.85 * sin - base_y);
                    let blend =
                        (1.0 - (-dt / 0.04).exp()).max((self.yarn_grip_time / 0.25).min(1.0));
                    let nx = yarn.b.x + (tx - yarn.b.x) * blend;
                    let nz = yarn.b.z + (ty / sin - yarn.b.z) * blend;
                    yarn.carry(nx, nz, dt);
                }
            } else if now_ms - self.yarn_released_ms >= 1100.0 {
                self.preview_yarn = None;
            }
        }

        let sf = window.scale_factor() as f64;
        let pw = (PREVIEW_W as f64 * sf).round().max(1.0) as u32;
        let ph = (PREVIEW_H as f64 * sf).round().max(1.0) as u32;
        self.canvas.ensure_size(pw, ph);
        self.canvas.clear();
        self.canvas.scale(sf, sf);

        if let Some(pad) = ellipse_path(STAGE_CX, STAGE_CY + 4.0, 92.0, 20.0) {
            self.canvas.fill_rgb(&pad, Rgb(234, 224, 210), 0.45);
        }

        draw_cat(
            &mut self.canvas,
            &mut self.rig_ws,
            &out.pose,
            CatDrawOptions {
                x: out.x,
                y: out.y,
                scale: out.scale,
                coat,
                view: Some([0.0, 0.0, PREVIEW_W as f64, PREVIEW_H as f64]),
            },
        );

        if let Some(yarn) = self.preview_yarn.as_mut() {
            yarn.step(dt, self.yarn_held);
            let opacity = if self.yarn_held {
                1.0_f32
            } else {
                ((1100.0 - (now_ms - self.yarn_released_ms)) / 500.0).clamp(0.0, 1.0) as f32
            };
            draw_yarn(&mut self.canvas, yarn, opacity);
        }

        if let Some((ox, oy, cropped)) = self.canvas.to_gpui_bgra_cropped() {
            let cw = cropped.width() as f64 / sf;
            let ch = cropped.height() as f64 / sf;
            let img = Arc::new(RenderImage::new([image::Frame::new(cropped)]));
            if let Some(old) = self.preview_img.replace(img) {
                let _ = window.drop_image(old);
            }
            self.preview_rect = Some(CropRect {
                x: (ox as f64 / sf) as f32,
                y: (oy as f64 / sf) as f32,
                w: cw as f32,
                h: ch as f32,
            });
        }

        if full_rate {
            window.request_animation_frame();
        }
    }
}

fn seg_button<F>(id: &'static str, label: &'static str, active: bool, on_click: F) -> impl IntoElement
where
    F: Fn(&ClickEvent, &mut Window, &mut App) + 'static,
{
    let base = div()
        .id(id)
        .flex()
        .items_center()
        .justify_center()
        .px_3()
        .py_1()
        .rounded(px(7.0))
        .text_xs()
        .cursor_pointer()
        .on_click(on_click);

    if active {
        base.bg(rgb(COL_CARD))
            .text_color(rgb(COL_TEXT))
            .font_weight(FontWeight::SEMIBOLD)
            .shadow_xs()
            .child(label)
    } else {
        base.text_color(rgb(COL_MUTED))
            .hover(|s| s.text_color(rgb(COL_TEXT)))
            .child(label)
    }
}

fn pet_chip<F>(id: &'static str, coat: CoatId, active: bool, on_click: F) -> impl IntoElement
where
    F: Fn(&ClickEvent, &mut Window, &mut App) + 'static,
{
    let dot = coat.spec().fur.to_u32();
    let base = div()
        .id(id)
        .flex()
        .items_center()
        .justify_center()
        .gap_1p5()
        .px_2p5()
        .py(px(5.0))
        .rounded(px(9.0))
        .text_xs()
        .border_1()
        .cursor_pointer()
        .on_click(on_click);

    let styled = if active {
        base.bg(rgb(COL_ACCENT_SOFT))
            .border_color(rgb(COL_ACCENT_BORDER))
            .text_color(rgb(COL_ACCENT_TEXT))
            .font_weight(FontWeight::SEMIBOLD)
            .shadow_xs()
    } else {
        base.bg(rgb(0xFAF7F2))
            .border_color(rgb(0xECE5DA))
            .text_color(rgb(0x574F46))
            .hover(|s| {
                s.bg(rgb(0xF3EEE6))
                    .border_color(rgb(0xDFD6C8))
                    .text_color(rgb(COL_TEXT))
            })
    };

    styled
        .child(
            div()
                .size(px(9.0))
                .rounded_full()
                .bg(rgb(dot))
                .border_1()
                .border_color(rgba(0x00000022)),
        )
        .child(coat.label())
}

fn demo_pill<F>(id: &'static str, label: &'static str, active: bool, on_click: F) -> impl IntoElement
where
    F: Fn(&ClickEvent, &mut Window, &mut App) + 'static,
{
    let base = div()
        .id(id)
        .px_2p5()
        .py_1()
        .rounded_full()
        .text_xs()
        .border_1()
        .cursor_pointer()
        .on_click(on_click);

    if active {
        base.bg(rgb(COL_ACCENT_SOFT))
            .border_color(rgb(COL_ACCENT_BORDER))
            .text_color(rgb(COL_ACCENT_TEXT))
            .font_weight(FontWeight::MEDIUM)
            .child(label)
    } else {
        base.bg(rgb(0xFAF7F2))
            .border_color(rgb(0xECE5DA))
            .text_color(rgb(0x574F46))
            .hover(|s| {
                s.bg(rgb(COL_ACCENT_SOFT))
                    .border_color(rgb(COL_ACCENT_BORDER))
                    .text_color(rgb(COL_ACCENT_TEXT))
            })
            .child(label)
    }
}

fn inset_divider() -> impl IntoElement {
    div().h(px(1.0)).mx_3p5().bg(rgb(COL_DIVIDER))
}

impl Render for SettingsView {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        if !self.registered_handle {
            self.registered_handle = true;
            self.shared.lock().unwrap().settings_window = Some(window.window_handle());
        }
        self.render_preview(window);

        let (cfg, paused, fs_paused, perf) = {
            let st = self.shared.lock().unwrap();
            (
                st.config.clone(),
                st.paused,
                st.fullscreen_paused,
                st.perf.clone(),
            )
        };

        let preview_img = self.preview_img.clone();
        let preview_rect = self.preview_rect;
        let preview_origin_paint = self.preview_origin.clone();
        let last_demo = self.last_demo;
        let (soft_voice, loud_voice) = cfg.coat.voice_labels();

        let shared_enable = self.shared.clone();
        let shared_sz_s = self.shared.clone();
        let shared_sz_m = self.shared.clone();
        let shared_sz_l = self.shared.clone();
        let shared_dist_c = self.shared.clone();
        let shared_dist_m = self.shared.clone();
        let shared_dist_f = self.shared.clone();
        let shared_keep = self.shared.clone();
        let shared_fs = self.shared.clone();

        let (status_dot, status_bg, status_border, status_fg, status_text) = if paused {
            (0x9CA3AF, 0xF3F2EF, 0xE5E3DE, 0x6B7280, "已关闭".to_string())
        } else if fs_paused {
            (
                COL_ACCENT,
                COL_ACCENT_SOFT,
                COL_ACCENT_BORDER,
                COL_ACCENT_TEXT,
                "全屏暂停".to_string(),
            )
        } else if perf.fps > 0.0 {
            (
                0x22C55E,
                0xECFDF3,
                0xBBF7D0,
                0x15803D,
                format!("{:.0} FPS", perf.fps),
            )
        } else {
            (0x22C55E, 0xECFDF3, 0xBBF7D0, 0x15803D, "运行中".to_string())
        };

        let make_pet_chip = |id: &'static str, coat: CoatId| {
            let shared_c = self.shared.clone();
            pet_chip(id, coat, cfg.coat == coat, move |_, _, _| {
                shared_c.lock().unwrap().set_coat(coat);
            })
        };

        div()
            .flex()
            .flex_col()
            .size_full()
            .bg(rgb(COL_BG))
            .text_color(rgb(COL_TEXT))
            // Minimalist macOS-style Title Bar
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .h(px(40.0))
                    .px_3p5()
                    .border_b_1()
                    .border_color(rgb(0xECE6DC))
                    .child(
                        div()
                            .flex()
                            .flex_1()
                            .items_center()
                            .justify_between()
                            .h_full()
                            .pr_2()
                            .window_control_area(WindowControlArea::Drag)
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .size(px(22.0))
                                            .rounded(px(6.0))
                                            .bg(rgb(COL_ACCENT))
                                            .text_color(rgb(0xFFFFFF))
                                            .text_xs()
                                            .font_weight(FontWeight::BOLD)
                                            .child("猫"),
                                    )
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::SEMIBOLD)
                                            .child("猫猫光标"),
                                    ),
                            )
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_1p5()
                                    .px_2p5()
                                    .py(px(3.0))
                                    .rounded_full()
                                    .bg(rgb(status_bg))
                                    .border_1()
                                    .border_color(rgb(status_border))
                                    .child(div().size(px(6.0)).rounded_full().bg(rgb(status_dot)))
                                    .child(
                                        div()
                                            .text_xs()
                                            .font_weight(FontWeight::MEDIUM)
                                            .text_color(rgb(status_fg))
                                            .child(status_text),
                                    ),
                            ),
                    )
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1()
                            .child(
                                div()
                                    .id("win-min")
                                    .window_control_area(WindowControlArea::Min)
                                    .flex()
                                    .items_center()
                                    .justify_center()
                                    .size(px(26.0))
                                    .rounded(px(7.0))
                                    .text_sm()
                                    .text_color(rgb(COL_MUTED))
                                    .hover(|s| s.bg(rgb(0xE9E3D9)).text_color(rgb(COL_TEXT)))
                                    .cursor_pointer()
                                    .child("−"),
                            )
                            .child(
                                div()
                                    .id("win-close")
                                    .window_control_area(WindowControlArea::Close)
                                    .flex()
                                    .items_center()
                                    .justify_center()
                                    .size(px(26.0))
                                    .rounded(px(7.0))
                                    .text_sm()
                                    .text_color(rgb(COL_MUTED))
                                    .hover(|s| s.bg(rgb(0xFEE2E2)).text_color(rgb(0xDC2626)))
                                    .cursor_pointer()
                                    .child("×"),
                            ),
                    ),
            )
            // Body: 3 clean Apple cards (Stage + Appearance + Toggles)
            .child(
                div()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .px_3p5()
                    .py_3()
                    .gap_2p5()
                    // Card 1: Pure Showcase Stage + Action Pills
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_2p5()
                            .p_2p5()
                            .rounded(px(14.0))
                            .bg(rgb(COL_CARD))
                            .border_1()
                            .border_color(rgb(COL_CARD_BORDER))
                            .shadow_xs()
                            .child(
                                div()
                                    .id("preview-stage")
                                    .w(px(PREVIEW_W))
                                    .h(px(PREVIEW_H))
                                    .mx_auto()
                                    .rounded(px(11.0))
                                    .bg(rgb(COL_STAGE_BG))
                                    .border_1()
                                    .border_color(rgb(COL_STAGE_BORDER))
                                    .overflow_hidden()
                                    .on_mouse_move(cx.listener(|this, ev: &MouseMoveEvent, _, _| {
                                        let now = this.now_ms();
                                        let x: f32 = ev.position.x.into();
                                        let y: f32 = ev.position.y.into();
                                        let (ox, oy) = this.preview_origin.get();
                                        let lx = (x - ox).clamp(0.0, PREVIEW_W) as f64;
                                        let ly = (y - oy).clamp(0.0, PREVIEW_H) as f64;
                                        this.preview_cat.pointer_move(lx, ly, now);
                                    }))
                                    .on_mouse_down(
                                        MouseButton::Left,
                                        cx.listener(|this, _, _, _| {
                                            let now = this.now_ms();
                                            this.preview_cat.press(
                                                PawSide::Left,
                                                f64::NAN,
                                                f64::NAN,
                                                now,
                                            );
                                        }),
                                    )
                                    .on_mouse_down(
                                        MouseButton::Right,
                                        cx.listener(|this, _, _, _| {
                                            let now = this.now_ms();
                                            this.preview_cat.press(
                                                PawSide::Right,
                                                f64::NAN,
                                                f64::NAN,
                                                now,
                                            );
                                        }),
                                    )
                                    .on_scroll(cx.listener(|this, ev: &ScrollEvent, _, _| {
                                        let now = this.now_ms();
                                        let delta = ev.delta.pixel_delta(px(20.0));
                                        let dx: f32 = delta.x.into();
                                        let dy: f32 = delta.y.into();
                                        this.preview_cat.scroll(dx as f64, -dy as f64, now);
                                    }))
                                    .child(
                                        canvas(
                                            move |bounds, _, _| {
                                                let ox: f32 = bounds.origin.x.into();
                                                let oy: f32 = bounds.origin.y.into();
                                                preview_origin_paint.set((ox, oy));
                                                bounds
                                            },
                                            move |bounds, _, window, _| {
                                                if let (Some(img), Some(r)) =
                                                    (preview_img.clone(), preview_rect)
                                                {
                                                    let dst = Bounds {
                                                        origin: point(
                                                            bounds.origin.x + px(r.x),
                                                            bounds.origin.y + px(r.y),
                                                        ),
                                                        size: size(px(r.w), px(r.h)),
                                                    };
                                                    let _ = window.paint_image(
                                                        dst,
                                                        dst,
                                                        Corners::default(),
                                                        img,
                                                        0,
                                                        false,
                                                    );
                                                }
                                            },
                                        )
                                        .size_full(),
                                    ),
                            )
                            .child(
                                div()
                                    .flex()
                                    .flex_col()
                                    .gap_1p5()
                                    .pb_0p5()
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .gap_1p5()
                                            .child(demo_pill(
                                                "demo-paw",
                                                "拍爪",
                                                last_demo == Some(DemoAction::Paw),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Paw);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-yarn",
                                                "毛线球",
                                                last_demo == Some(DemoAction::Yarn),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Yarn);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-roll",
                                                "翻滚",
                                                last_demo == Some(DemoAction::Roll),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Roll);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-meow-s",
                                                soft_voice,
                                                last_demo == Some(DemoAction::SoftMeow),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::SoftMeow);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-meow-l",
                                                loud_voice,
                                                last_demo == Some(DemoAction::LoudMeow),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::LoudMeow);
                                                }),
                                            )),
                                    )
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .gap_1p5()
                                            .child(demo_pill(
                                                "demo-purr",
                                                "呼噜",
                                                last_demo == Some(DemoAction::Purr),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Purr);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-spin",
                                                "晕倒",
                                                last_demo == Some(DemoAction::Spin),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Spin);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-sleep",
                                                "打盹",
                                                last_demo == Some(DemoAction::Sleep),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Sleep);
                                                }),
                                            ))
                                            .child(demo_pill(
                                                "demo-loading",
                                                "发呆",
                                                last_demo == Some(DemoAction::Loading),
                                                cx.listener(|this, _, _, _| {
                                                    this.run_demo(DemoAction::Loading);
                                                }),
                                            )),
                                    ),
                            ),
                    )
                    // Card 2: Appearance (Pets + Size + Distance)
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .rounded(px(14.0))
                            .bg(rgb(COL_CARD))
                            .border_1()
                            .border_color(rgb(COL_CARD_BORDER))
                            .shadow_xs()
                            // 7-Pet Centered Picker
                            .child(
                                div()
                                    .flex()
                                    .flex_col()
                                    .gap_1p5()
                                    .px_3()
                                    .py_2p5()
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .gap_1p5()
                                            .child(make_pet_chip("pet-black", CoatId::Black))
                                            .child(make_pet_chip("pet-orange", CoatId::Orange))
                                            .child(make_pet_chip("pet-dog", CoatId::Dog))
                                            .child(make_pet_chip("pet-pug", CoatId::Pug)),
                                    )
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .justify_center()
                                            .gap_1p5()
                                            .child(make_pet_chip("pet-dachshund", CoatId::Dachshund))
                                            .child(make_pet_chip("pet-hamster", CoatId::Hamster))
                                            .child(make_pet_chip("pet-rabbit", CoatId::Rabbit)),
                                    ),
                            )
                            .child(inset_divider())
                            // Size
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .justify_between()
                                    .px_4()
                                    .py_2()
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::MEDIUM)
                                            .child("尺寸"),
                                    )
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .p(px(3.0))
                                            .gap_1()
                                            .rounded(px(9.0))
                                            .bg(rgb(COL_SEG_TRACK))
                                            .child(seg_button(
                                                "sz-s",
                                                "小",
                                                cfg.size == CatSize::Small,
                                                move |_, _, _| {
                                                    shared_sz_s
                                                        .lock()
                                                        .unwrap()
                                                        .set_size(CatSize::Small);
                                                },
                                            ))
                                            .child(seg_button(
                                                "sz-m",
                                                "中",
                                                cfg.size == CatSize::Medium,
                                                move |_, _, _| {
                                                    shared_sz_m
                                                        .lock()
                                                        .unwrap()
                                                        .set_size(CatSize::Medium);
                                                },
                                            ))
                                            .child(seg_button(
                                                "sz-l",
                                                "大",
                                                cfg.size == CatSize::Large,
                                                move |_, _, _| {
                                                    shared_sz_l
                                                        .lock()
                                                        .unwrap()
                                                        .set_size(CatSize::Large);
                                                },
                                            )),
                                    ),
                            )
                            .child(inset_divider())
                            // Distance
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .justify_between()
                                    .px_4()
                                    .py_2()
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::MEDIUM)
                                            .child("距离"),
                                    )
                                    .child(
                                        div()
                                            .flex()
                                            .items_center()
                                            .p(px(3.0))
                                            .gap_1()
                                            .rounded(px(9.0))
                                            .bg(rgb(COL_SEG_TRACK))
                                            .child(seg_button(
                                                "dist-close",
                                                "紧贴",
                                                cfg.distance == FollowDistance::Close,
                                                move |_, _, _| {
                                                    shared_dist_c
                                                        .lock()
                                                        .unwrap()
                                                        .set_distance(FollowDistance::Close);
                                                },
                                            ))
                                            .child(seg_button(
                                                "dist-med",
                                                "适中",
                                                cfg.distance == FollowDistance::Medium,
                                                move |_, _, _| {
                                                    shared_dist_m
                                                        .lock()
                                                        .unwrap()
                                                        .set_distance(FollowDistance::Medium);
                                                },
                                            ))
                                            .child(seg_button(
                                                "dist-far",
                                                "较远",
                                                cfg.distance == FollowDistance::Far,
                                                move |_, _, _| {
                                                    shared_dist_f
                                                        .lock()
                                                        .unwrap()
                                                        .set_distance(FollowDistance::Far);
                                                },
                                            )),
                                    ),
                            ),
                    )
                    // Card 3: Toggles (Desktop Pet + Native Cursor + Fullscreen Auto-Pause)
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .rounded(px(14.0))
                            .bg(rgb(COL_CARD))
                            .border_1()
                            .border_color(rgb(COL_CARD_BORDER))
                            .shadow_xs()
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .justify_between()
                                    .px_4()
                                    .py_2()
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::MEDIUM)
                                            .child("桌面宠物"),
                                    )
                                    .child(
                                        Switch::new("enable-desktop-cat")
                                            .checked(!paused)
                                            .on_click(move |checked, _, _| {
                                                let next_paused = !*checked;
                                                let mut st = shared_enable.lock().unwrap();
                                                st.paused = next_paused;
                                                st.request_set_paused = Some(next_paused);
                                            }),
                                    ),
                            )
                            .child(inset_divider())
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .justify_between()
                                    .px_4()
                                    .py_2()
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::MEDIUM)
                                            .child("保留原指针"),
                                    )
                                    .child(
                                        Switch::new("keep-sys-cursor")
                                            .checked(cfg.keep_system_cursor)
                                            .on_click(move |checked, _, _| {
                                                shared_keep
                                                    .lock()
                                                    .unwrap()
                                                    .set_keep_system_cursor(*checked);
                                            }),
                                    ),
                            )
                            .child(inset_divider())
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .justify_between()
                                    .px_4()
                                    .py_2()
                                    .child(
                                        div()
                                            .text_sm()
                                            .font_weight(FontWeight::MEDIUM)
                                            .child("全屏自动暂停"),
                                    )
                                    .child(
                                        Switch::new("auto-pause-fullscreen")
                                            .checked(cfg.auto_pause_fullscreen)
                                            .on_click(move |checked, _, _| {
                                                shared_fs
                                                    .lock()
                                                    .unwrap()
                                                    .set_auto_pause_fullscreen(*checked);
                                            }),
                                    ),
                            ),
                    ),
            )
    }
}
