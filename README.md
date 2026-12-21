# CalibStudio · 单目内参

C++17 共享核心、命令行和 Qt 6 桌面工作台。支持 Pinhole RadTan、OpenCV Fisheye、Double Sphere 与 EUCM。

- [构建和复跑](docs/mono/BUILD.md)
- [用户操作](docs/mono/USER_GUIDE.md)
- [实拍验收与限制](docs/mono/ACCEPTANCE.md)

Windows 发行包解压后运行 CalibStudio.exe。请保留同目录 DLL 与插件文件夹。calib_cli.exe --help 查看命令行参数。

## 交付记录

- logs/ctest.log 和 logs/release-tests.log 为最终 Windows Release 的 13 项测试摘要和输出。logs/gui-1.txt、logs/gui-1.25.txt 记录原生窗口复核。T01 至 T11 文件为阶段记录，review-red.log 和 review-split-red.log 保留审查发现问题时的失败现场。
- runs/release 为实拍验收目录。源码包解压后可将证据包解压到相同根目录。logs/contract-check.log 为交接包校验器输出，logs/release-real.log 为独立逐点复算记录。校验器和真值与生产代码隔离。
- 另用运行包解压至干净目录，将测试进程 PATH 限制为 Windows 和 System32，原生启动退出码 0。包内 CLI 冷启动结果与验收记录的 parameters、fit、select、holdout、quality、split 相同。见 logs/package-smoke.log 和 logs/packaged-real.log。
- 源码包附带数学测试样例、合同、检查工具、GoogleTest 1.15.2 源码及 JSON 3.11.3 头文件。OpenCV、Ceres、Eigen、OpenSSL 和 Qt 的安装见构建说明。第三方照片仅用于本地回归，按 scripts/photos.json 获取并校验。程序不上传图片。


公开仓库包含源码、数学测试样例和实拍回归脚本。为避免再分发照片，原图、校正图和桌面截图保留在本地。可按构建说明下载原始样本并复跑。
