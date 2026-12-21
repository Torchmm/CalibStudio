# P05–P06 坐标时间与靶标验收

Windows x64 Release，OpenCV 4.10、Qt 6.8.3。复现步骤见 [工程操作](PROJECTS.md)。构建配置见 [构建说明](../mono/BUILD.md)。

## 数学与接口

使用交接材料 contracts/frame_time_cases.json，测试进程仅传给 CLI 输入字段。两组非共轴旋转和平移把雷达点 (1, 2, 1) m 换算为相机点 (1, −2, 5) m，坐标和矩阵按 1e−9 容差比较。雷达时刻 1700000001000000000 ns 对应 IMU 1700000000997000000 ns、相机 1700000000995000000 ns。帧首加 30 ms、帧尾减 70 ms 均得到 1700000001030000000 ns，使用整数精确比较。

P05_Math 实际执行 6 条数学测试，覆盖图换参考、错误帧相接、非单位四元数和反射、单位、溢出、时钟重启、漂移、逆向缺失或多解、正负注入和重复修正。P05_cli 验证驱动补偿和曝光语义。P05_ui 验证改选参考后逆平移及错误输入清空输出。测试只证明已知参数的换算语义，未估计实机时差。

## 靶标

- P06_Target 实际执行 3 条测试。通过生成的五种图案验证正常、90° 旋转和镜像。局部 AprilGrid 保留 116/120 个点，重复标签 ID 被拒绝。局部 ChArUco 能识别。另验证 0.99 的输入缩放、−2 mm 面偏置、板厚越界、未知字典、双重间距输入和超出标签范围。
- P06_cli 与 P06_ui 使用实拍 data/sample/left01.jpg，640 × 480，检测到 54/54 个棋盘内角点。面内点凸包占画面 14.88%，平面单应残差 RMS 为 0.958 px。无方向证据，usable_for_rig 为 false。单应残差不代表相机标定误差。原图标注见 runs/v2-p06-check/overlay.png。
- 应用生成 dist/AprilGrid-5x4-25mm.pdf，标签 5 列 4 行，黑框边长 25 mm，净间隙 7.5 mm，带 50 mm 比例尺。使用 pdftoppm -singlefile -r 254 -png 进行数字回读，图像 1891 × 1715，检测到 80/80 个角点。首行跨四个间距回读平均 32.521 mm，单应残差 RMS 为 0.131 px。无实体测量，保留 unmeasured_print_scale。输出见 runs/v2-p06-print/observation.json。
- 实拍来源仅为已有棋盘照片。编码板、两种圆点板和打印缩放仍缺实机拍摄及量具独立核对。无编号板仍需独立方向依据或跨帧消歧。尚未把五类板全部接入单目内参优化，目前单目自动标定沿用棋盘。无新增同步多目采集。

## 发行包回归

使用包内 calib_cli.exe 复跑 scripts/accept_mono.py。输入为已有 13 张普通镜头和 34 张广角实拍，沿用 30 mm 假设。各模型单跑及 all 完成，独立复算见 runs/v2-p06-packaged/independent.json。下表单位为 px。

|模型|拟合 RMS|留出 RMS|最大独立复算差|运行 ID|
|---|---:|---:|---:|---|
|pinhole_radtan|0.260409|0.326397|2.620e-13|17978416269769922-2a043c0fbf-pinhole_radtan|
|opencv_fisheye|0.299050|0.206314|3.061e-13|17978416308337804-91aa5ecf14-opencv_fisheye|
|double_sphere|0.299332|0.206376|2.542e-13|17978416346947260-91aa5ecf14-double_sphere|
|eucm|0.299426|0.206234|4.687e-13|17978416389754462-91aa5ecf14-eucm|

全量 CTest 27 通过，0 失败，0 跳过。CalibStudio-2.0-P06-win64.zip 含 88 个文件，SHA-256 为 97ebff000081d56ef9deb5f6194a06c5a09ba58fb2f1dbe4c3c31071b4f9708f。校验 ZIP 并解压，PATH 限制到 Windows 和 System32，依赖版本、离屏启动、打印、时间换算和实拍角点通过。仍缺独立第二次采集、真实基线、硬件时间语义、Linux 及 Debug 验收。
