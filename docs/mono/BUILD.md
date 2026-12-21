# 构建和复跑

在源码根目录执行。生产程序不需要 handoff、网络、照片集或 Python。测试从 handoff/CalibStudio_Mono_Codex_v1.0/fixtures 读取数学样例，测试数据与生产目标分离。

V2 需要 OpenCV ≥4.7（包含 features2d、objdetect 和 ArUco 接口）与 SQLite 开发库，桌面使用 Qt Widgets、Concurrent 和 Test。视频提帧测试需要 PATH 中的 ffmpeg 与 ffprobe。用 `ctest --preset win-release -L '^P04$' --no-tests=error --output-on-failure` 检查混合导入与桌面交互。数据准备及导入说明见 [工程与导入](../progress/PROJECTS.md)。

## Windows x64

实测 Windows 11、VS 2022 Community MSVC 14.44、C++17 Release /MD、CMake 4.3.3、vcpkg x64-windows 的 OpenCV 4.10.0、Ceres 2.2.0、Eigen 3.4.0、OpenSSL 3.4.1。Qt 6.8.3 MSVC2022_64，GoogleTest 1.15.2，nlohmann JSON 3.11.3。Debug /MDd 未验收。另装 Python 3.9+ 用于测试。使用已有 vcpkg 时将 VCPKG_ROOT 设为其根目录。公开仓库不包含 deps，请按下方说明安装依赖。

```powershell
$env:VCPKG_ROOT="$HOME/vcpkg"
# 新机可在 vcpkg 经典模式安装依赖，或使用本机等价安装
# vcpkg install opencv4 ceres eigen3 openssl sqlite3 gtest nlohmann-json --triplet x64-windows
# 也可将 googletest-1.15.2 源码及 json.hpp 放在 deps/ 下
# 将 Qt6_DIR 指向 Qt 的 lib/cmake/Qt6 或按下列方式安装
# python -m pip install aqtinstall
# python -m aqt install-qt windows desktop 6.8.3 win64_msvc2022_64 -O deps/Qt --archives qtbase qttools
cmake --preset win-release
cmake --build --preset win-release --parallel 1 -- /nr:false
python scripts/fetch_photos.py
ctest --preset win-release --output-on-failure
python scripts/accept_mono.py --out runs/new-accept
python scripts/accept_mono.py --out runs/new-region --region-baseline runs/new-accept
./scripts/package_windows.ps1 -Out dist/new-build
```

二进制在 build/win-release/bin。Qt 运行依赖由 windeployqt 复制，原生平台 qwindows，测试用 qoffscreen。Windows 原生截图用 build/win-release 作工作目录执行 bin/mono_ui_tests.exe -platform windows。测试目录里生成的离屏截图可能缺少系统中文字体。可在配置时附加 -DWITH_GUI=OFF 仅构建核心与命令行。更换依赖使用新的构建目录。输出目录必须不存在。

## Ubuntu 22.04 预设（未实测）

安装 CMake ≥3.22、Ninja、g++、OpenCV ≥4.7 开发包（发行版默认版本不足时使用独立安装）、libeigen3-dev、libssl-dev、libsqlite3-dev、nlohmann-json3-dev、libgtest-dev，另提供 Ceres ≥2.1 的开发包和 CMake 配置。设置 CMAKE_PREFIX_PATH 指向安装前缀。默认不构建 GUI。

```sh
cmake --preset linux-release
cmake --build --preset linux-release --parallel
ctest --preset linux-release --output-on-failure
python3 scripts/accept_mono.py --cli build/linux-release/bin/calib_cli --out runs/linux01
```

## 模块对应

src/core/Types.hpp 与 RunState.cpp 保存板、图像、请求、指纹。src/target/Checkerboard.cpp 合并导入、缓存与分组。src/models/CameraModel.hpp 集中四个模板分支，ModelRegistry.cpp 处理逆映射。src/solve 实现 OpenCV 种子、局部 IPPE、Ceres。src/eval/Metrics.cpp 集中评价、交叉验证和重采样。src/core/CalibrationService.cpp 编排两种入口。src/io、src/imaging 分别负责持久化和校正。src/gui/MonoWorkspace.cpp 包含视图与后台任务控制器。
