# CalibStudio V2 工程定位

开发基线为 calibstudio-mono 的 1df37b5。Windows x64 构建使用 VS 2022、CMake 预设和 vcpkg。主入口保留 build/win-release/bin 下的 calib_cli 和 CalibStudio。工具链见 docs/mono/BUILD.md 和本目录中的版本记录。

|任务书路径|当前实现和入口|检查方法|
|---|---|---|
|core / models / target / solve / eval / imaging|src 同名子目录，src/core/CalibrationService.cpp 编排单目服务|tests/unit、tests/integration 中的 T01 至 T09|
|app / cli|src/app/Capabilities.cpp 和 src/cli/main.cpp|calib_cli doctor --json，tests/cli/P01.py|
|app / jobs|src/app/CalibrationService.cpp 统一预检与求解，src/jobs/RunQueue.cpp 负责队列、进度、取消、重试|tests/jobs/P03_Queue.cpp、T10_Workspace|
|运行目录|src/storage/RunStore.cpp 生成清单并恢复，DependencyGraph.cpp 事务登记|tests/cli/P02Runs.py、calib_cli recover --project lab/project.json|
|storage / io|src/io/ProjectStore.cpp 读写原始单目快照，src/storage/ProjectStore.cpp 负责迁移，src/io/ResultIO.cpp 导出|calib_cli migrate --project old.json --output new-dir，T09_Roundtrip|
|gui / streams|src/gui/MainWindow.cpp、ImportWizard.cpp、VideoSource.cpp、src/streams/ImageSource.cpp 负责四导航、导入、提帧和索引|P04_cli、P04_ui，操作见 PROJECTS.md|
|gui|src/gui/main.cpp、MonoWorkspace.cpp，工程菜单提供版本查询、复制迁移、来源检查、归档、预检和重跑|T10_Workspace 和 P01_desktop|
|core / time|src/core/FrameGraph.cpp 管理刚体关系，src/time/ClockMap.cpp 处理整数时钟，src/app/TransformService.cpp 供两个入口调用|工程 → 坐标与时钟换算，calib_cli transform，P05_Math、P05_cli 和 P05_ui|
|target / gui|src/target/TargetRegistry.cpp 处理模板和输出，AprilGrid.cpp 负责观测，src/gui/TargetEditor.cpp 提供编辑、打印和检测|工程 → 靶标编辑、检测与打印，calib_cli target，P06_Target、P06_cli、P06_ui|
|rig / app / gui|src/rig/GroupBuilder.cpp 和 TargetPose.cpp，src/app/RigPreparation.cpp，src/gui/RigInspector.cpp|calib_cli rig-groups，多目外参 → 同步组与板姿态，M01_Pose、M01_cli、M01_real、M01_ui|
|rig / gui|src/rig/PairSolver.cpp 联合优化与双向预测，src/gui/RigWorkspace.cpp 复查留出图与导出|calib_cli rig-pair，M02_Pair、M02_real、M02_ui，见 M02-REAL.md|
|rig / validation / export / gui|src/rig/RigInitializer.cpp、RigBundle.cpp、StereoRectifier.cpp，src/validation/RigChecks.cpp 和 src/export/RigIO.cpp，src/gui/RigGraph.cpp、RigAdjustment.cpp、StereoCheck.cpp、RigScene.cpp|rig-graph、rig-bundle、rig-check、rig-export，M03_Graph 至 M06_Archive、M02_real、M02_ui，见 M06-REAL.md|
|streams / time / gui|src/streams/CsvReader.cpp、src/time/Diagnostics.cpp、src/gui/Timeline.cpp|channels，D01_cli、D01_real、D01_ui，见 D01-CHANNELS.md|
|bridges / export|bridges/kalibr/bridge.py、src/export/KalibrIO.cpp|kalibr-export、kalibr-compare，V04_Kalibr、V04_real，见 V04-KALIBR.md|
|lc / gui|src/lc/BoardExtractor.cpp、src/gui/PlaneSelector.cpp|lc-extract，C01_Plane、C01_real、C01_ui，见 C01-BOARD.md|
|lc|src/lc/PlaneSeed.cpp、src/lc/LcSolver.cpp|lc-solve，C02_Static、C02_real，见 C02-SOLVE.md|
|lc / validation / gui|src/lc/Projection.cpp、src/validation/LcChecks.cpp、src/gui/LcWorkspace.cpp|lc、lc-check，C03_Projection、C03_real、C03_ui，见 C03-CHECK.md|
|li|src/li/ScanOdometry.cpp、src/li/LiSeed.cpp|li-seed，L01_Scan、L01_cli、L01_real，见 L01-SCAN.md|
|li|src/li/Deskewer.cpp、src/li/SurfelMap.cpp|li-deskew，L02_Deskew、L02_real，见 L02-DESKEW.md|
|li|src/li/LiSolver.cpp、src/li/PointPlaneFactor.hpp、src/li/LiInformation.cpp|li，L03_Point、L03_cli、L03_real，见 L03-LI.md|
|li / gui|src/gui/LiWorkspace.cpp、src/validation/LiChecks.cpp|li-check，L04_real、L04_ui，见 L04-REVIEW.md|
|lvi|src/lvi/JointInitializer.cpp、src/lvi/SessionAligner.cpp|lvi-seed，J01_cli，见 J01-ALIGN.md|
|lvi|src/lvi/JointProblem.cpp、src/lvi/JointSolver.cpp、src/lvi/JointGraph.cpp|lvi，J02_cli，见 J02-JOINT.md|
|lvi|src/lvi/FeatureTracks.cpp、src/lvi/Landmarks.cpp、src/lvi/TrackFactor.hpp|lvi natural，J03_Rays、J03_cli，见 J03-NATURAL.md|
|lvi|src/lvi/RigJoint.cpp、src/lvi/MultiSession.cpp|lvi sessions，J04_rig、J04_sessions，见 J04-RIG.md|
|lvi / gui|src/lvi/MotionProjection.cpp src/gui/LviWorkspace.cpp|lvi-project，J05_Motion、J05_cli、J05_ui，见 J05-REVIEW.md|
|validation / gui|src/validation/Observability.cpp src/validation/JointDiagnostics.cpp src/gui/WeakModes.cpp|scene-check、lvi-info，见 J06-OBSERVABILITY.md|
|bridges / export|bridges/ikalibr/bridge.py src/export/ExternalRun.cpp|prepare、run、ikalibr-replay，见 J07-EXTERNAL.md|
|validation / export / gui|src/validation/JointChecks.cpp src/export/JointReport.cpp src/gui/LviWorkspace.cpp|lvi-check、lvi-read、验收包，见 J08-CHECK.md|
|capture / gui|src/capture/DeviceRegistry.cpp src/capture/Recorder.cpp bridges/live.py src/gui/CaptureDock.cpp|devices、capture-ingest/read/recover，见 U01-CAPTURE.md|
|capture / gui|src/capture/Coach.cpp src/capture/Dataset.cpp src/gui/AcquisitionWizard.cpp|capture-dataset 和 dataset-read，见 U02-COACH.md|
|validation / gui|src/validation/ViChecks.cpp、src/gui/ViReviewer.cpp|vi-check，V05_real、V05_ui，见 V05-REVIEW.md|
|vi / gui|src/vi/Allan.cpp、src/vi/ImuProfile.cpp、src/gui/ImuNoise.cpp|allan，D02_Allan、D02_cli、D02_real、D02_ui，见 D02-NOISE.md|
|streams / gui|src/streams/PcdReader.cpp、src/streams/PointTime.cpp、src/gui/CloudViewer.cpp|cloud-index、cloud-block，D03_cli、D03_real、D03_ui，见 D03-CLOUD.md|
|trajectory|src/trajectory/Spline.cpp、src/trajectory/ImuFactors.hpp、src/trajectory/TimeSupport.cpp、src/trajectory/Selection.cpp|trajectory-check，D06_Spline、D06_real，见 D06-SPLINE.md|
|vi / gui|src/vi/RigViSolver.cpp、src/gui/ViWorkspace.cpp|vi-solve，V03_RigVi、V03_real、V03_ui，见 V03-RIG-VI.md|
|vi / trajectory|src/vi/ViSolver.cpp、src/vi/ViAdjustment.cpp、src/trajectory/SparseSolve.cpp|vi-solve，V02_Vi、V02_real，见 V02-VI.md|
|vi|src/vi/VisualMotion.cpp、src/vi/HandEyeSeed.cpp|vi-seed，V01_HandEye、V01_real，见 V01-HANDEYE.md|
|time / vi / gui|src/time/LagSearch.cpp、src/vi/VisualMotion.cpp、src/gui/LagPlot.cpp|board-motion、timecheck，D05_cli、D05_real、D05_ui，见 D05-LAG.md|
|bridges / streams / gui|bridges/bag.py、src/streams/BridgeReader.cpp、src/gui/BagImport.cpp|bridge-read，D04_real、D04_ui、accept_tum_bag.py，见 D04-BRIDGE.md|
|数据与交接|data/sample 13 张、data/wide 和 data/wide-right 各 34 张，handoff/CalibStudio_Mono_Codex_v1.0 下有数学样例及验收契约|T11_RealImages 和 scripts/accept_mono.py|
|原型|docs/prototype 内为离线评审工具，独立于原生应用|不作为求解或硬件验收证据|

## 缺口

OpenCV 提供左右配对图，但没有已核验的触发或曝光时间。尚缺可验证同步的双目及四目实拍、实体基线测量、原始硬件触发对照、动态点云、外部标定桥和目标设备验证。Ubuntu、Windows 调试配置及离线安装需单独验收。V2 其余工作以 tasks.csv 和 acceptance.csv 为准。
