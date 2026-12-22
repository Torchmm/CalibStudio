# CalibStudio · 多传感器标定工作台

C++17 共享核心、命令行和 Qt 6 桌面工作台。支持 Pinhole RadTan、OpenCV Fisheye、Double Sphere 与 EUCM。

从棋盘格实拍图片自动求解内参与逐帧位姿，支持测量区统计、局部协方差、独立留出复核、校正预览以及工程版本恢复。实拍回归已覆盖四个模型，设备精度仍需独立验收。

V2 开发版 J08 增加外参与时差弱方向分析、激光场景退化检查、按速度段留出、消融对照和验收包复放。外部 iKalibr 可准备 ROS 1 工作区，本机尚未跑通外部求解。随包的测试脚本可从空目录重新生成数值回归输入。

J05 支持从原图、逐点激光扫描及六轴 IMU 同时拟合连续轨迹、外参和时差。支持固定靶、自然特征、混合四目、分段采集和逐点动态投影。当前联合路径已做数值回归，同一设备的三类原始流实拍验收仍待完成。

L04 可从原始逐点发射时间与六轴 IMU 估计外参和时差。支持扫描配准、连续轨迹补偿、独立留出扫计分和分屏复核。已有实录样本可复算，跨次重复性尚待验证。

C03 新增从原图和整帧点云提取靶标、手动复选、静态雷达与相机外参求解、遮挡过滤与整组留出复核。V05 支持固定靶原图与六轴 IMU 的原生联合标定、锁定组内几何的多相机联合求解、独立复核、手动试算及 Kalibr 离线对照。D06 增加连续时间轨迹与六轴惯性残差，支持实拍固定靶和同轴表时差诊断。D04 支持分块点云查看和 ROS 1、ROS 2 离线导入。D02 增加 IMU 通道时间检查、静止段 Allan 偏差分析和噪声档案。M06 已接入共视图、混合模型多相机全局平差、双目校正、机架三维查看和换参考导出。支持锁定内参的双目联合优化、双向留出预测、误差叠加和结果导出。支持触发序号、停稳姿态号和修正时间窗配对，能查看双路原图、检测点与逐相机标定板姿态。现已提供四个原生工作台入口、照片和视频导入、内参档案、工程归档、后台作业和命令行预检。当前可以实际求解四种单目模型。四目现场验收尚缺。HTML 原型源码位于 docs/prototype，生成评审页面所需的本地交接材料及实拍图不随仓库发布。

- [J08 独立证据、消融与双侧留出](docs/progress/J08-CHECK.md)
- [J07 iKalibr 版本和环境要求](docs/progress/J07-EXTERNAL.md)
- [J06 可观测性、退化和补采动作](docs/progress/J06-OBSERVABILITY.md)
- [J05 联合复核工作台和复现步骤](docs/progress/J05-REVIEW.md)
- [J04 多路相机与多段采集](docs/progress/J04-RIG.md)
- [J03 自然特征](docs/progress/J03-NATURAL.md)
- [J02 联合优化与消融](docs/progress/J02-JOINT.md)
- [J01 三路同步初始化](docs/progress/J01-ALIGN.md)
- [L04 雷达惯性工作台与留出复核](docs/progress/L04-REVIEW.md)
- [L03 逐点联合优化](docs/progress/L03-LI.md)
- [L02 补偿与建图](docs/progress/L02-DESKEW.md)
- [L01 原始激光扫描与惯性初始化](docs/progress/L01-SCAN.md)
- [C03 投影和整组复核](docs/progress/C03-CHECK.md)
- [C02 静态外参求解](docs/progress/C02-SOLVE.md)
- [C01 原始图像与点云提取](docs/progress/C01-BOARD.md)
- [V05 两次采集复核和手动灵敏度](docs/progress/V05-REVIEW.md)
- [V04 Kalibr 交换与外部结果](docs/progress/V04-KALIBR.md)
- [V03 刚性多目与 IMU](docs/progress/V03-RIG-VI.md)
- [V02 视惯联合标定](docs/progress/V02-VI.md)
- [V01 固定靶运动和旋转初值](docs/progress/V01-HANDEYE.md)
- [D06 连续时间引擎与结点选型](docs/progress/D06-SPLINE.md)
- [D05 时差扫描与两次双路采集复核](docs/progress/D05-LAG.md)
- [D04 ROS 数据桥与真实录制](docs/progress/D04-BRIDGE.md)
- [D03 点云时间与分块查看](docs/progress/D03-CLOUD.md)
- [D02 六轴噪声与静止实测](docs/progress/D02-NOISE.md)
- [D01 惯性通道和时间质检](docs/progress/D01-CHANNELS.md)
- [M03–M06 共视图、全局平差、校正与机架导出](docs/progress/M06-REAL.md)
- [M02 双目求解、留出预测与实拍报告](docs/progress/M02-REAL.md)
- [M01 实拍配对、局部姿态与验收边界](docs/progress/M01-REAL.md)
- [桌面和命令行导入](docs/progress/PROJECTS.md)
- [P05–P06 数学、靶标与实拍回归](docs/progress/P06-REAL.md)
- [P04 实拍与集成验收](docs/progress/P04-REAL.md)
- [开发进度](docs/progress/tasks.csv)
- [构建和复跑](docs/mono/BUILD.md)
- [用户操作](docs/mono/USER_GUIDE.md)
- [实拍验收与限制](docs/mono/ACCEPTANCE.md)

Windows 发行包解压后运行 CalibStudio.exe。请保留同目录 DLL 与插件文件夹。calib_cli.exe --help 查看命令行参数。



公开仓库包含源码、数学测试样例和实拍回归脚本。为避免再分发照片，原图、校正图和桌面截图保留在本地。可按构建说明下载原始样本并复跑。
