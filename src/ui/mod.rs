pub mod overlay_view;
pub mod settings_window;

use std::sync::{Arc, Mutex};

use gpui_kit::AnyWindowHandle;

use crate::config::{AppConfig, CatSize, FollowDistance};
use crate::core::coats::CoatId;

#[derive(Debug, Clone, Default)]
pub struct PerfStats {
    pub fps: f64,
    pub worst_ms: f64,
    pub state: &'static str,
}

#[derive(Debug, Clone)]
pub struct SharedState {
    pub config: AppConfig,
    pub paused: bool,
    pub fullscreen_paused: bool,
    pub perf: PerfStats,
    pub settings_window: Option<AnyWindowHandle>,
    pub settings_dirty: bool,
    pub request_set_paused: Option<bool>,
    pub request_open_settings: bool,
    pub request_quit: bool,
}

impl SharedState {
    pub fn new(config: AppConfig) -> Arc<Mutex<Self>> {
        Arc::new(Mutex::new(Self {
            config,
            paused: false,
            fullscreen_paused: false,
            perf: PerfStats {
                fps: 0.0,
                worst_ms: 0.0,
                state: "idle",
            },
            settings_window: None,
            settings_dirty: false,
            request_set_paused: None,
            request_open_settings: false,
            request_quit: false,
        }))
    }

    pub fn set_coat(&mut self, coat: CoatId) {
        if self.config.coat != coat {
            self.config.coat = coat;
            self.config.save();
            self.settings_dirty = true;
        }
    }

    pub fn set_size(&mut self, size: CatSize) {
        if self.config.size != size {
            self.config.size = size;
            self.config.save();
            self.settings_dirty = true;
        }
    }

    pub fn set_distance(&mut self, distance: FollowDistance) {
        if self.config.distance != distance {
            self.config.distance = distance;
            self.config.save();
            self.settings_dirty = true;
        }
    }

    pub fn set_keep_system_cursor(&mut self, keep: bool) {
        if self.config.keep_system_cursor != keep {
            self.config.keep_system_cursor = keep;
            self.config.save();
            self.settings_dirty = true;
        }
    }

    pub fn set_auto_pause_fullscreen(&mut self, enabled: bool) {
        if self.config.auto_pause_fullscreen != enabled {
            self.config.auto_pause_fullscreen = enabled;
            self.config.save();
            self.settings_dirty = true;
        }
    }
}
