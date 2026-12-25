<p align="center"><img src="Assets/AppIcon.png" width="136" alt="黑猫伸爪推着一团金色毛线"></p>
<h1 align="center">猫猫光标（Rust + GPUIkit 原生版）</h1>
<p align="center">一只住在 Windows 系统托盘里的桌面宠物，追着鼠标跑、拍爪、滚毛线球，纯 Rust 原生高刷渲染。</p>
<p align="center"><a href="#特性亮点">特性亮点</a> · <a href="#和宠物互动">和宠物互动</a> · <a href="#从源码构建">从源码构建</a> · <a href="LICENSE">MIT 许可</a></p>

移动鼠标，小动物会追着红点走，离得远了就跑起来；停一会儿，它会坐下、趴下，最后打盹睡着。**红点中心（或系统原指针）就是实际点击位置**，全透明窗口支持完整的底层鼠标穿透，无需等宠物追上来。

> 本项目基于开源项目 [SpaceX-Vision/CatCursor](https://github.com/SpaceX-Vision/CatCursor) 使用 **Rust + GPUIkit + tiny-skia + 原生 Win32 API** 完整重写为 Windows 单文件原生应用，无需 WebView2 与 .NET 运行时，并解锁了全部 7 只隐藏宠物与原生设置中心。

## 特性亮点

- **零依赖单文件分发**：编译产物为单个 `CatCursor.exe`，告别 WebView2 和 .NET 运行时，双击即用。
- **最高 144 Hz 满帧高刷**：基于 GPUIkit GPU 合成与局部裁剪增量上传，配合 `tiny-skia` 矢量抗锯齿渲染，丝滑跟手、CPU 占用低。
- **7 只可爱宠物随心切换**：黑猫、橘猫、小棕狗、巴哥犬、腊肠犬、小仓鼠、小灰兔，各自拥有专属造型、动作姿态与气泡叫声（`MEOW` / `WOOF` / `ARF` / `SQUEAK` / `THUMP`）。
- **暖萌极简设置中心**：内置居中实时互动舞台与 9 组动作演示按钮，支持一键切换宠物、尺寸、跟随距离与系统开关。
- **贴心桌面体验**：
  - **三档跟随距离**（紧贴 / 适中 / 较远），拍爪或抓毛线球时自动微微凑近，日常办公不遮挡视野。
  - **保留系统原指针模式**：可选择不替换为红色激光点，让小动物直接追随系统原箭头。
  - **全屏应用 / 游戏自动暂停**：检测到独占全屏、无边框全屏游戏或演示模式时自动静默暂停并恢复系统指针，退出全屏后自动恢复。
  - **系统托盘分级菜单**：支持在系统托盘快速切换宠物、尺寸、距离，双击托盘图标即可暂停或恢复。

## 和宠物互动

| 操作 | 效果 |
| --- | --- |
| 移动鼠标 | 小动物跟随行走或奔跑，静止一段时间后依次坐下、趴下、进入睡眠 |
| 单击左键 / 右键 / 中键 | 对应伸出左爪、右爪或双爪拍击 |
| 按住左键拖动 | 触发毛线球互动，宠物抱着毛线球移动；松手后毛线球惯性滚出并淡出 |
| 滚动鼠标滚轮 | 宠物顺着滚动方向原地翻滚 |
| 按下音量+ / 音量-（或静音） | 触发大声 / 轻声叫唤并弹出对应动物的气泡文字 |
| 轻晃鼠标 | 宠物开心转圈撒娇（呼噜） |
| 快速猛晃鼠标 | 宠物转晕倒地，随后晃晃脑袋爬起来 |
| 双击系统托盘图标 | 快速暂停 / 恢复桌面宠物 |

## 系统要求与使用说明

- **运行环境**：Windows 10（2004 及以上）或 Windows 11（x64）。
- **启动方式**：直接运行 `CatCursor.exe` 即可驻留在任务栏右下角系统托盘；左键点击托盘图标（或右键菜单选择「打开设置中心…」）可打开设置窗口。
- **配置存储**：所有用户偏好保存在 `%LOCALAPPDATA%\CatCursor\config.toml`，完全离线运行，不收集也不上传任何鼠标轨迹或数据。

### 恢复系统指针

关闭桌面宠物、触发全屏自动暂停或退出程序时，系统指针会自动恢复。此外程序启动时会伴随一个轻量守护进程（`--guard`），在主进程意外终止时自动还原系统指针。

若因极端情况两个进程同时被强制结束导致红点残留，可通过以下任一方式一键恢复：

1. 在程序目录打开终端执行：
   ```powershell
   .\CatCursor.exe --restore
   ```
2. 或按 `Win + R` 输入 `main.cpl`，在「指针」选项卡中重新应用当前指针方案。

## 从源码构建

### 环境准备

- Windows x64 + MSVC 工具链（Visual Studio Build Tools / C++ 桌面开发组件）
- Rust 工具链：仓库已通过 [rust-toolchain.toml](rust-toolchain.toml) 锁定为 `1.101.0`（Rustup 会自动切换）

### 编译与打包

直接编译 Release 可执行文件：

```powershell
cargo build --release --bin CatCursor
```

或运行打包脚本，自动构建并生成 `dist/CatCursor-Windows-x64.zip` 及其 SHA-256 校验值：

```powershell
.\build.ps1
```

### 测试与自检

运行核心动画、物理与渲染单元测试：

```powershell
cargo test --test core_and_render
```

退出正在运行的实例后，可运行内置自检与高刷压测（不会修改系统指针，结束后自动退出）：

```powershell
# 透明穿透与热区自检（日志输出到 %LOCALAPPDATA%\CatCursor\test.log）
(Start-Process .\target\release\CatCursor.exe -ArgumentList '--self-test' -Wait -PassThru).ExitCode

# 模拟拖拽帧率基准测试
.\target\release\CatCursor.exe --benchmark-drag
```

## 项目结构

```text
.
├── Assets/                  # 应用与托盘图标（AppIcon.png / AppIcon.ico）
├── src/
│   ├── core/                # 纯 Rust 动画内核（骨架、姿态、16 段动作、7 种动物、毛线球物理、状态机）
│   ├── render/              # tiny-skia 矢量 2D 渲染器与 7 种宠物绘制（含局部裁剪上传）
│   ├── platform/            # Win32 底层适配（全局鼠标/音量键钩子、透明穿透、指针切换与守护、全屏检测、托盘）
│   ├── ui/                  # GPUIkit 透明覆盖层与极简设置中心窗口
│   ├── config.rs            # TOML 配置持久化
│   └── main.rs              # 程序入口与 CLI 模式（--restore / --guard / --self-test / --benchmark-drag）
├── tests/                   # 核心与渲染集成测试
├── build.rs                 # Windows 图标资源嵌入
├── build.ps1                # Release 构建与 zip 打包脚本
└── rust-toolchain.toml      # Rust 工具链版本锁定
```

## 致谢与许可

- 原创意、角色设计与动作原型来自 [SpaceX-Vision/CatCursor](https://github.com/SpaceX-Vision/CatCursor)。
- 本项目遵循 [MIT License](LICENSE) 开源许可。
