use std::path::PathBuf;

use serde::{Deserialize, Serialize};

use crate::core::coats::CoatId;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CatSize {
    Small = 55,
    Medium = 78,
    Large = 116,
}

impl Default for CatSize {
    fn default() -> Self {
        Self::Medium
    }
}

impl CatSize {
    pub const ALL: [CatSize; 3] = [Self::Small, Self::Medium, Self::Large];

    pub const fn scale(self) -> f64 {
        (self as u32) as f64 / 100.0
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Small => "小",
            Self::Medium => "中",
            Self::Large => "大",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FollowDistance {
    Close,
    Medium,
    Far,
}

impl Default for FollowDistance {
    fn default() -> Self {
        Self::Medium
    }
}

impl FollowDistance {
    pub const ALL: [FollowDistance; 3] = [Self::Close, Self::Medium, Self::Far];

    /// Multiplier applied to the base paw reach (`41.8` world units).
    pub const fn reach_scale(self) -> f64 {
        match self {
            Self::Close => 1.0,
            Self::Medium => 1.6,
            Self::Far => 2.2,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Close => "紧贴",
            Self::Medium => "适中",
            Self::Far => "较远",
        }
    }
}

const fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct AppConfig {
    #[serde(default)]
    pub coat: CoatId,
    #[serde(default)]
    pub size: CatSize,
    #[serde(default)]
    pub distance: FollowDistance,
    /// When true, do not replace Windows system cursors with the red laser dot;
    /// the pet simply chases the user's native cursor.
    #[serde(default)]
    pub keep_system_cursor: bool,
    /// When true, silently hide the overlay and restore Windows system cursors
    /// whenever a fullscreen game, video, or presentation app is active.
    #[serde(default = "default_true")]
    pub auto_pause_fullscreen: bool,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            coat: CoatId::Black,
            size: CatSize::Medium,
            distance: FollowDistance::Medium,
            keep_system_cursor: false,
            auto_pause_fullscreen: true,
        }
    }
}

impl AppConfig {
    pub fn data_dir() -> PathBuf {
        let base = std::env::var_os("LOCALAPPDATA")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("."));
        base.join("CatCursor")
    }

    pub fn config_path() -> PathBuf {
        Self::data_dir().join("config.toml")
    }

    pub fn load() -> Self {
        let path = Self::config_path();
        if let Ok(text) = std::fs::read_to_string(&path) {
            if let Ok(cfg) = toml::from_str::<AppConfig>(&text) {
                return cfg;
            }
        }
        Self::default()
    }

    pub fn save(&self) {
        let dir = Self::data_dir();
        let _ = std::fs::create_dir_all(&dir);
        if let Ok(text) = toml::to_string_pretty(self) {
            let _ = std::fs::write(Self::config_path(), text);
        }
    }
}
