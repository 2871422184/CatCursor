fn main() {
    #[cfg(target_os = "windows")]
    {
        // Note: gpui-fast-windows already embeds a PerMonitorV2 + CommonControls manifest,
        // so we only embed the application icon here to avoid duplicate MANIFEST resources.
        let mut res = winresource::WindowsResource::new();
        res.set_icon("Assets/AppIcon.ico");
        if let Err(e) = res.compile() {
            println!("cargo:warning=winresource compile failed: {e}");
        }
    }
}
