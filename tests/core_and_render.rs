use cat_cursor::core::clips::{ClipId, DEFAULT_HEADING, eval_clip};
use cat_cursor::core::coats::CoatId;
use cat_cursor::core::controller::{CatController, GrabOpts, PawSide};
use cat_cursor::core::math::wrap_angle;
use cat_cursor::core::pose::{CatPose, ALL_CHANNELS};
use cat_cursor::core::rig::RigWorkspace;
use cat_cursor::core::yarn::YarnSim;
use cat_cursor::render::canvas2d::Canvas2D;
use cat_cursor::render::cat_painter::{CatDrawOptions, draw_cat};
use cat_cursor::render::yarn_painter::draw_yarn;

#[test]
fn all_16_clips_finite_across_timeline() {
    for clip in ClipId::ALL {
        for step in 0..=20 {
            let t = step as f64 / 20.0;
            let pose = eval_clip(clip, t, DEFAULT_HEADING);
            let packed = pose.pack_all();
            for (ch, v) in packed.iter().enumerate() {
                assert!(
                    v.is_finite(),
                    "clip {:?} t={} ch={} produced non-finite value {}",
                    clip,
                    t,
                    ch,
                    v
                );
            }
            assert_eq!(packed.len(), ALL_CHANNELS);
        }
    }
}

#[test]
fn pose_lerp_angle_wraps_shortest_path() {
    let mut a = CatPose::rest();
    let mut b = CatPose::rest();
    a.root.yaw = 3.0;
    b.root.yaw = -3.0;
    let mid = CatPose::lerp(&a, &b, 0.5);
    let d = wrap_angle(mid.root.yaw - std::f64::consts::PI).abs();
    assert!(d < 1e-6, "expected shortest path through PI, got yaw={}", mid.root.yaw);
}

#[test]
fn controller_idle_to_sit_to_sleep_and_wake() {
    let mut c = CatController::new(400.0, 400.0, 0.78);
    c.set_bounds(1920.0, 1080.0);
    let mut now = 0.0;
    let dt = 1.0 / 60.0;

    // Settle into sit after ~1.5s
    let mut saw_sit = false;
    let mut saw_sleep = false;
    for _ in 0..600 {
        now += dt * 1000.0;
        let out = c.update(dt, Some(now));
        if out.state == "sit" {
            saw_sit = true;
        }
        if out.state == "sleep" {
            saw_sleep = true;
            break;
        }
    }
    assert!(saw_sit, "cat should transition to sit when idle");
    assert!(saw_sleep, "cat should transition to sleep after sitting");

    // Wake up on pointer movement
    c.pointer_move(600.0, 400.0, now + 16.0);
    let out = c.update(dt, Some(now + 16.0));
    assert_ne!(out.state, "sleep", "cat should wake on cursor move");
}

#[test]
fn controller_paw_scroll_and_grab() {
    let mut c = CatController::new(400.0, 400.0, 0.78);
    c.set_bounds(1920.0, 1080.0);
    let mut now = 16.0;
    c.press(PawSide::Left, 400.0, 400.0, now);
    let out = c.update(0.016, Some(now));
    assert_eq!(out.state, "pawLeft");

    // Advance past paw
    for _ in 0..40 {
        now += 16.0;
        c.update(0.016, Some(now));
    }

    // Scroll triggers roll
    c.scroll(0.0, 240.0, now);
    now += 16.0;
    let out_roll = c.update(0.016, Some(now));
    assert_eq!(out_roll.state, "roll");

    // Grab switches to stretch
    assert!(c.grab(GrabOpts {
        height: 24.0,
        dy: 12.0,
        until_ms: f64::INFINITY,
    }));
    now += 16.0;
    let out_grab = c.update(0.016, Some(now));
    assert_eq!(out_grab.state, "stretch");
    c.drop_grab();
}

#[test]
fn yarn_simulation_rolls_and_bounces() {
    let mut y = YarnSim::new();
    y.set_bounds(0.0, 800.0, 0.0, 600.0, 0.78, true);
    y.place_at_screen(400.0, 300.0);
    y.carry(420.0, y.b.z + 10.0, 0.016);
    assert!(y.b.vx.hypot(y.b.vz) > 10.0);
    y.release_clamp_speed();
    for _ in 0..60 {
        y.step(0.016, false);
    }
    assert!(y.b.x.is_finite() && y.b.z.is_finite());
    assert_eq!(y.b.tail.len(), 15);
}

#[test]
fn render_black_and_orange_cats_and_yarn() {
    let mut ws = RigWorkspace::new();
    let mut canvas = Canvas2D::new(300, 300);

    for coat in [CoatId::Black, CoatId::Orange] {
        for clip in [ClipId::Idle, ClipId::Run, ClipId::Sleep, ClipId::Meow, ClipId::SpinFall] {
            let pose = eval_clip(clip, 0.35, DEFAULT_HEADING);
            canvas.clear();
            draw_cat(
                &mut canvas,
                &mut ws,
                &pose,
                CatDrawOptions {
                    x: 150.0,
                    y: 190.0,
                    scale: 0.78,
                    coat,
                    view: Some([0.0, 0.0, 300.0, 300.0]),
                },
            );
            let vis = canvas.visible_pixel_count();
            assert!(
                vis > 500 && vis < 80_000,
                "coat={:?} clip={:?} unexpected visible pixels: {}",
                coat,
                clip,
                vis
            );
        }
    }

    let mut yarn = YarnSim::new();
    yarn.set_bounds(0.0, 300.0, 0.0, 300.0, 0.78, true);
    yarn.place_at_screen(150.0, 150.0);
    yarn.step(0.016, true);
    canvas.clear();
    draw_yarn(&mut canvas, &yarn, 1.0);
    let yvis = canvas.visible_pixel_count();
    assert!(yvis > 200 && yvis < 50_000, "unexpected yarn pixels: {}", yvis);

    if let Ok(out_path) = std::env::var("CATCURSOR_CONTACT_SHEET") {
        let mut sheet = image::RgbaImage::from_pixel(900, 600, image::Rgba([230, 234, 240, 255]));
        let cells: [(CoatId, ClipId, f64); 5] = [
            (CoatId::Black, ClipId::Idle, 0.1),
            (CoatId::Orange, ClipId::Idle, 0.1),
            (CoatId::Orange, ClipId::Meow, 0.45),
            (CoatId::Black, ClipId::Sleep, 0.35),
            (CoatId::Orange, ClipId::SpinFall, 0.68),
        ];
        for (idx, (coat, clip, t)) in cells.iter().enumerate() {
            let pose = eval_clip(*clip, *t, DEFAULT_HEADING);
            canvas.clear();
            draw_cat(
                &mut canvas,
                &mut ws,
                &pose,
                CatDrawOptions {
                    x: 150.0,
                    y: 190.0,
                    scale: 0.9,
                    coat: *coat,
                    view: Some([0.0, 0.0, 300.0, 300.0]),
                },
            );
            let img = canvas.to_straight_rgba_image();
            let ox = (idx as u32 % 3) * 300;
            let oy = (idx as u32 / 3) * 300;
            for (x, y, px) in img.enumerate_pixels() {
                if px[3] > 0 {
                    let bg = sheet.get_pixel(ox + x, oy + y);
                    let a = px[3] as f32 / 255.0;
                    let blend = |f: u8, b: u8| (f as f32 * a + b as f32 * (1.0 - a)).round() as u8;
                    sheet.put_pixel(
                        ox + x,
                        oy + y,
                        image::Rgba([
                            blend(px[0], bg[0]),
                            blend(px[1], bg[1]),
                            blend(px[2], bg[2]),
                            255,
                        ]),
                    );
                }
            }
        }
        // Cell 6: Yarn ball
        canvas.clear();
        draw_yarn(&mut canvas, &yarn, 1.0);
        let yimg = canvas.to_straight_rgba_image();
        for (x, y, px) in yimg.enumerate_pixels() {
            if px[3] > 0 {
                let bg = sheet.get_pixel(600 + x, 300 + y);
                let a = px[3] as f32 / 255.0;
                let blend = |f: u8, b: u8| (f as f32 * a + b as f32 * (1.0 - a)).round() as u8;
                sheet.put_pixel(
                    600 + x,
                    300 + y,
                    image::Rgba([
                        blend(px[0], bg[0]),
                        blend(px[1], bg[1]),
                        blend(px[2], bg[2]),
                        255,
                    ]),
                );
            }
        }
        sheet.save(&out_path).expect("save contact sheet");
    }
}

#[test]
fn parity_with_original_cat_js_coordinates() {
    let mut c = CatController::new(500.0, 500.0, 0.78);
    c.set_bounds(1920.0, 1080.0);
    let mut now = 0.0;
    let mut out = c.update(1.0 / 60.0, Some(0.0));
    for _ in 0..60 {
        now += 16.666;
        c.pointer_move(500.0, 500.0, now);
        out = c.update(1.0 / 60.0, Some(now));
    }
    println!(
        "RUST_IDLE: x={:.3} y={:.3} away={:.3} yaw={:.4} state={}",
        out.x, out.y, out.away, out.pose.root.yaw, out.state
    );
    assert!((out.x - 523.055).abs() < 0.5, "idle x mismatch: {}", out.x);
    assert!((out.y - 491.364).abs() < 0.5, "idle y mismatch: {}", out.y);

    for _ in 0..30 {
        now += 16.666;
        c.pointer_move(800.0, 500.0, now);
        out = c.update(1.0 / 60.0, Some(now));
    }
    println!(
        "RUST_CHASE: x={:.3} y={:.3} away={:.3} dx={:.2} dy={:.2} state={}",
        out.x,
        out.y,
        out.away,
        800.0 - out.x,
        500.0 - out.y,
        out.state
    );
    assert!((out.x - 770.237).abs() < 1.0, "chase x mismatch: {}", out.x);
    assert!((out.y - 495.017).abs() < 1.0, "chase y mismatch: {}", out.y);
}

#[test]
fn follow_distance_and_paw_lean_in() {
    let mut near = CatController::new(500.0, 500.0, 0.78);
    near.set_bounds(1920.0, 1080.0);
    near.set_reach_scale(1.0);

    let mut far = CatController::new(500.0, 500.0, 0.78);
    far.set_bounds(1920.0, 1080.0);
    far.set_reach_scale(2.2);

    let mut now = 0.0;
    let mut out_near = near.update(1.0 / 60.0, Some(0.0));
    let mut out_far = far.update(1.0 / 60.0, Some(0.0));
    for _ in 0..90 {
        now += 16.666;
        near.pointer_move(800.0, 500.0, now);
        far.pointer_move(800.0, 500.0, now);
        out_near = near.update(1.0 / 60.0, Some(now));
        out_far = far.update(1.0 / 60.0, Some(now));
    }
    let dist_near = (out_near.x - 800.0).hypot(out_near.y - 500.0);
    let dist_far = (out_far.x - 800.0).hypot(out_far.y - 500.0);
    assert!(
        dist_far > dist_near + 20.0,
        "expected far distance ({dist_far:.1}) > near ({dist_near:.1}) + 20"
    );

    // Clicking should make the far cat lean in noticeably closer while pawing
    far.press(PawSide::Left, 800.0, 500.0, now);
    let mut min_paw_dist = dist_far;
    for _ in 0..20 {
        now += 16.666;
        let out = far.update(1.0 / 60.0, Some(now));
        min_paw_dist = min_paw_dist.min((out.x - 800.0).hypot(out.y - 500.0));
    }
    assert!(
        min_paw_dist < dist_far - 8.0,
        "expected paw lean-in ({min_paw_dist:.1}) < idle far ({dist_far:.1})"
    );
}

#[test]
fn preview_stay_at_keeps_cat_centered() {
    let mut cat = CatController::new(204.0, 125.0, 0.78);
    cat.set_bounds(408.0, 184.0);
    cat.set_stay_at(Some((204.0, 125.0)));
    cat.recenter_to(204.0, 125.0);

    let mut now = 0.0;
    let mut out = cat.update(1.0 / 60.0, Some(0.0));
    for i in 0..45 {
        now += 16.666;
        let mx = if i % 2 == 0 { 10.0 } else { 398.0 };
        cat.pointer_move(mx, 10.0, now);
        out = cat.update(1.0 / 60.0, Some(now));
    }
    assert!(
        (out.x - 204.0).abs() < 6.0 && (out.y - 125.0).abs() < 6.0,
        "cat drifted from center: ({:.1}, {:.1})",
        out.x,
        out.y
    );
}

#[test]
fn cropped_bgra_matches_full_canvas() {
    let mut ws = RigWorkspace::new();
    let mut canvas = Canvas2D::new(300, 300);
    let pose = eval_clip(ClipId::Idle, 0.1, DEFAULT_HEADING);
    draw_cat(
        &mut canvas,
        &mut ws,
        &pose,
        CatDrawOptions {
            x: 150.0,
            y: 190.0,
            scale: 0.78,
            coat: CoatId::Orange,
            view: Some([0.0, 0.0, 300.0, 300.0]),
        },
    );
    let full = canvas.to_gpui_bgra_image();
    let (ox, oy, cropped) = canvas.to_gpui_bgra_cropped().expect("non-empty crop");
    assert!(
        cropped.width() < 220 && cropped.height() < 220,
        "expected tight crop, got {}x{}",
        cropped.width(),
        cropped.height()
    );
    for (cx, cy, px) in cropped.enumerate_pixels() {
        assert_eq!(px, full.get_pixel(ox + cx, oy + cy));
    }
}

#[test]
fn render_all_seven_animals_and_contact_sheet() {
    use cat_cursor::core::animals::eval_clip_for;

    let mut ws = RigWorkspace::new();
    let mut canvas = Canvas2D::new(300, 300);

    for coat in CoatId::ALL {
        let animal = coat.animal();
        for clip in [
            ClipId::Idle,
            ClipId::Walk,
            ClipId::Run,
            ClipId::Sit,
            ClipId::Sleep,
            ClipId::Meow,
            ClipId::Purr360,
            ClipId::SpinFall,
            ClipId::Roll,
        ] {
            let pose = eval_clip_for(animal, clip, 0.35, DEFAULT_HEADING);
            canvas.clear();
            draw_cat(
                &mut canvas,
                &mut ws,
                &pose,
                CatDrawOptions {
                    x: 150.0,
                    y: 195.0,
                    scale: 0.78,
                    coat,
                    view: Some([0.0, 0.0, 300.0, 300.0]),
                },
            );
            let vis = canvas.visible_pixel_count();
            assert!(
                vis > 300 && vis < 90_000,
                "coat={:?} clip={:?} unexpected visible pixels: {}",
                coat,
                clip,
                vis
            );
        }
    }

    if let Ok(out_path) = std::env::var("CATCURSOR_ALL_PETS_SHEET") {
        // 4x2 grid: 7 pets in Idle + Meow/Bark/Squeak/Thump showcase
        let mut sheet = image::RgbaImage::from_pixel(1200, 600, image::Rgba([246, 243, 238, 255]));
        let cells: [(CoatId, ClipId, f64); 8] = [
            (CoatId::Black, ClipId::Idle, 0.1),
            (CoatId::Orange, ClipId::Idle, 0.1),
            (CoatId::Dog, ClipId::Meow, 0.45),
            (CoatId::Pug, ClipId::Sit, 0.3),
            (CoatId::Dachshund, ClipId::Idle, 0.1),
            (CoatId::Hamster, ClipId::Meow, 0.45),
            (CoatId::Rabbit, ClipId::Meow, 0.45),
            (CoatId::Pug, ClipId::Meow, 0.45),
        ];
        for (idx, (coat, clip, t)) in cells.iter().enumerate() {
            let pose = eval_clip_for(coat.animal(), *clip, *t, DEFAULT_HEADING);
            canvas.clear();
            draw_cat(
                &mut canvas,
                &mut ws,
                &pose,
                CatDrawOptions {
                    x: 150.0,
                    y: 205.0,
                    scale: 0.9,
                    coat: *coat,
                    view: Some([0.0, 0.0, 300.0, 300.0]),
                },
            );
            let img = canvas.to_straight_rgba_image();
            let ox = (idx as u32 % 4) * 300;
            let oy = (idx as u32 / 4) * 300;
            for (x, y, px) in img.enumerate_pixels() {
                if px[3] > 0 {
                    let bg = sheet.get_pixel(ox + x, oy + y);
                    let a = px[3] as f32 / 255.0;
                    let blend = |f: u8, b: u8| (f as f32 * a + b as f32 * (1.0 - a)).round() as u8;
                    sheet.put_pixel(
                        ox + x,
                        oy + y,
                        image::Rgba([
                            blend(px[0], bg[0]),
                            blend(px[1], bg[1]),
                            blend(px[2], bg[2]),
                            255,
                        ]),
                    );
                }
            }
        }
        sheet.save(&out_path).expect("save all-pets sheet");
    }
}

#[test]
fn preview_purr360_plays_full_cycle_in_stay_at_mode() {
    let mut cat = CatController::new(196.0, 113.0, 0.78);
    cat.set_bounds(392.0, 166.0);
    cat.set_stay_at(Some((196.0, 113.0)));
    cat.recenter_to(196.0, 113.0);

    let mut now = 0.0;
    let _ = cat.update(1.0 / 60.0, Some(0.0));
    // Simulate cursor sitting on the demo button far below the stage
    cat.pointer_move(10.0, 280.0, now);
    cat.trigger(ClipId::Purr360);

    let mut saw_purr_past_half_sec = false;
    for step in 1..=60 {
        now += 16.666;
        let out = cat.update(1.0 / 60.0, Some(now));
        if step >= 35 && out.state == "purr360" {
            saw_purr_past_half_sec = true;
        }
    }
    assert!(
        saw_purr_past_half_sec,
        "Purr360 should keep playing past 0.5s in stay_at preview mode even when pointer is far away"
    );
}
