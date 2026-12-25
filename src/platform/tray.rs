use tray_icon::menu::{
    CheckMenuItem, Menu, MenuEvent, MenuId, MenuItem, PredefinedMenuItem, Submenu,
};
use tray_icon::{Icon, MouseButton, TrayIcon, TrayIconBuilder, TrayIconEvent};

use crate::config::{AppConfig, CatSize, FollowDistance};
use crate::core::coats::CoatId;

const ICON_BYTES: &[u8] = include_bytes!("../../Assets/AppIcon.ico");

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrayCommand {
    SetCoat(CoatId),
    SetSize(CatSize),
    SetDistance(FollowDistance),
    ToggleKeepSystemCursor,
    ToggleAutoPauseFullscreen,
    OpenSettings,
    TogglePause,
    Quit,
}

pub struct AppTray {
    tray: TrayIcon,
    pet_items: Vec<(CoatId, CheckMenuItem)>,
    size_small: CheckMenuItem,
    size_medium: CheckMenuItem,
    size_large: CheckMenuItem,
    dist_close: CheckMenuItem,
    dist_medium: CheckMenuItem,
    dist_far: CheckMenuItem,
    keep_cursor_item: CheckMenuItem,
    auto_fs_item: CheckMenuItem,
    settings_item: MenuItem,
    pause_item: MenuItem,
    quit_item: MenuItem,
}

impl AppTray {
    pub fn new(cfg: &AppConfig, paused: bool) -> Result<Self, String> {
        let img = image::load_from_memory(ICON_BYTES)
            .map_err(|e| format!("decode AppIcon.ico failed: {e}"))?
            .into_rgba8();
        let (w, h) = img.dimensions();
        let icon = Icon::from_rgba(img.into_raw(), w, h)
            .map_err(|e| format!("Icon::from_rgba failed: {e}"))?;

        let pet_items: Vec<(CoatId, CheckMenuItem)> = CoatId::ALL
            .iter()
            .map(|&coat| {
                (
                    coat,
                    CheckMenuItem::new(coat.label(), true, cfg.coat == coat, None),
                )
            })
            .collect();
        let pet_refs: Vec<&dyn tray_icon::menu::IsMenuItem> = pet_items
            .iter()
            .map(|(_, item)| item as &dyn tray_icon::menu::IsMenuItem)
            .collect();
        let pet_sub = Submenu::with_items("选择宠物", true, &pet_refs)
            .map_err(|e| format!("pet submenu failed: {e}"))?;

        let size_small = CheckMenuItem::new("小", true, cfg.size == CatSize::Small, None);
        let size_medium = CheckMenuItem::new("中", true, cfg.size == CatSize::Medium, None);
        let size_large = CheckMenuItem::new("大", true, cfg.size == CatSize::Large, None);
        let size_sub = Submenu::with_items("宠物尺寸", true, &[&size_small, &size_medium, &size_large])
            .map_err(|e| format!("size submenu failed: {e}"))?;

        let dist_close =
            CheckMenuItem::new("紧贴（原版）", true, cfg.distance == FollowDistance::Close, None);
        let dist_medium =
            CheckMenuItem::new("适中（推荐）", true, cfg.distance == FollowDistance::Medium, None);
        let dist_far = CheckMenuItem::new("较远", true, cfg.distance == FollowDistance::Far, None);
        let dist_sub =
            Submenu::with_items("跟随距离", true, &[&dist_close, &dist_medium, &dist_far])
                .map_err(|e| format!("distance submenu failed: {e}"))?;

        let keep_cursor_item =
            CheckMenuItem::new("保留系统原指针", true, cfg.keep_system_cursor, None);
        let auto_fs_item =
            CheckMenuItem::new("全屏应用自动暂停", true, cfg.auto_pause_fullscreen, None);
        let settings_item = MenuItem::new("打开设置中心…", true, None);
        let pause_item = MenuItem::new(
            if paused {
                "恢复桌面宠物"
            } else {
                "暂停并恢复系统指针"
            },
            true,
            None,
        );
        let quit_item = MenuItem::new("退出", true, None);

        let menu = Menu::new();
        menu.append_items(&[
            &pet_sub,
            &size_sub,
            &dist_sub,
            &PredefinedMenuItem::separator(),
            &keep_cursor_item,
            &auto_fs_item,
            &settings_item,
            &PredefinedMenuItem::separator(),
            &pause_item,
            &quit_item,
        ])
        .map_err(|e| format!("menu append failed: {e}"))?;

        let tray = TrayIconBuilder::new()
            .with_menu(Box::new(menu))
            .with_tooltip("猫猫光标")
            .with_icon(icon)
            .build()
            .map_err(|e| format!("TrayIconBuilder failed: {e}"))?;

        Ok(Self {
            tray,
            pet_items,
            size_small,
            size_medium,
            size_large,
            dist_close,
            dist_medium,
            dist_far,
            keep_cursor_item,
            auto_fs_item,
            settings_item,
            pause_item,
            quit_item,
        })
    }

    pub fn sync_state(&self, cfg: &AppConfig, paused: bool) {
        for (coat, item) in &self.pet_items {
            item.set_checked(cfg.coat == *coat);
        }
        self.size_small.set_checked(cfg.size == CatSize::Small);
        self.size_medium.set_checked(cfg.size == CatSize::Medium);
        self.size_large.set_checked(cfg.size == CatSize::Large);
        self.dist_close
            .set_checked(cfg.distance == FollowDistance::Close);
        self.dist_medium
            .set_checked(cfg.distance == FollowDistance::Medium);
        self.dist_far
            .set_checked(cfg.distance == FollowDistance::Far);
        self.keep_cursor_item.set_checked(cfg.keep_system_cursor);
        self.auto_fs_item.set_checked(cfg.auto_pause_fullscreen);
        self.pause_item.set_text(if paused {
            "恢复桌面宠物"
        } else {
            "暂停并恢复系统指针"
        });
    }

    pub fn set_tooltip(&self, text: &str) {
        let _ = self.tray.set_tooltip(Some(text));
    }

    pub fn poll_commands(&self) -> Vec<TrayCommand> {
        let mut cmds = Vec::new();
        while let Ok(ev) = MenuEvent::receiver().try_recv() {
            if let Some(cmd) = self.map_menu_id(&ev.id) {
                cmds.push(cmd);
            }
        }
        while let Ok(ev) = TrayIconEvent::receiver().try_recv() {
            if let TrayIconEvent::DoubleClick {
                button: MouseButton::Left,
                ..
            } = ev
            {
                cmds.push(TrayCommand::TogglePause);
            }
        }
        cmds
    }

    fn map_menu_id(&self, id: &MenuId) -> Option<TrayCommand> {
        for (coat, item) in &self.pet_items {
            if id == item.id() {
                return Some(TrayCommand::SetCoat(*coat));
            }
        }
        if id == self.size_small.id() {
            Some(TrayCommand::SetSize(CatSize::Small))
        } else if id == self.size_medium.id() {
            Some(TrayCommand::SetSize(CatSize::Medium))
        } else if id == self.size_large.id() {
            Some(TrayCommand::SetSize(CatSize::Large))
        } else if id == self.dist_close.id() {
            Some(TrayCommand::SetDistance(FollowDistance::Close))
        } else if id == self.dist_medium.id() {
            Some(TrayCommand::SetDistance(FollowDistance::Medium))
        } else if id == self.dist_far.id() {
            Some(TrayCommand::SetDistance(FollowDistance::Far))
        } else if id == self.keep_cursor_item.id() {
            Some(TrayCommand::ToggleKeepSystemCursor)
        } else if id == self.auto_fs_item.id() {
            Some(TrayCommand::ToggleAutoPauseFullscreen)
        } else if id == self.settings_item.id() {
            Some(TrayCommand::OpenSettings)
        } else if id == self.pause_item.id() {
            Some(TrayCommand::TogglePause)
        } else if id == self.quit_item.id() {
            Some(TrayCommand::Quit)
        } else {
            None
        }
    }
}
