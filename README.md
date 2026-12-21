# CalibStudio · 单目内参

C++17 共享核心、命令行和 Qt 6 桌面工作台。支持 Pinhole RadTan、OpenCV Fisheye、Double Sphere 与 EUCM。

从棋盘格实拍图片自动求解内参与逐帧位姿，支持测量区统计、局部协方差、独立留出复核、校正预览以及工程版本恢复。实拍回归已覆盖四个模型，设备精度仍需独立验收。

- [构建和复跑](docs/mono/BUILD.md)
- [用户操作](docs/mono/USER_GUIDE.md)
- [实拍验收与限制](docs/mono/ACCEPTANCE.md)

Windows 发行包解压后运行 CalibStudio.exe。请保留同目录 DLL 与插件文件夹。calib_cli.exe --help 查看命令行参数。



公开仓库包含源码、数学测试样例和实拍回归脚本。为避免再分发照片，原图、校正图和桌面截图保留在本地。可按构建说明下载原始样本并复跑。
