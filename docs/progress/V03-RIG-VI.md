# V03 刚性多相机视惯联合求解

Windows Release 构建 calib_cli、mono_tests、CalibStudio 与 import_ui_tests。执行 `ctest --preset win-release -L '^V03$' --output-on-failure --no-tests=error`。V03_RigVi 为数学输入检查，单路直接观测推导三路、四路直接观测均覆盖。V03_real 和 V03_ui 使用双路实拍，可设置 STUDIO_RIG_VI_REQUEST。缺数据或对照文件时返回 77。

相机–IMU 页选择“视惯联合”，打开 V02 单路配置或包含 rig 的多路 JSON。选择参考时差固定或自由、结点间隔并求解。表格按相机显示角点数、时钟、训练跨度和留出误差。选行显示相机到 IMU 的旋转与毫米制杆臂。保存到新目录后再次打开 vi.json 会核对摘要。求解配置及原始观测随本地报告保存，发布前须检查采集信息。

## 输入与来源

以主相机为参考机架 R，沿用 V02 的 camera 配置，新增 rig.reference 对应主相机 ID，rig.members 包含其余设备。每个成员需要 id、完整米制 T_R_C 与 clock，可提供独立 camera 配置。几何来源用 geometry_source 标注，进入残差后锁定。世界相机位姿 T_W_C = T_W_I T_I_R T_R_C。多路异步采样分别在各自曝光时间和时差处评价同一轨迹。

shared 复用参考偏移并要求 clock_evidence。independent 在训练区间单独扫描，粗估附近 ±4 ms 内参与联合精化。缺通道、峰不确定或共同支撑不足时保留机架几何推导并记录原因。未估计的独立偏移为 null。报告 direct_count 只统计实际向优化提供原始角点的相机。主通道需要足够姿态，其他路允许间断可见。

## 实拍对照

按 V02-VI.md 准备两段配置。此处使用 [TUM VI 官方包](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/pinhole-equi-512.zip) 的 T_cn_cnm1 的逆作为锁定组内几何。未向求解器提供 T_cam_imu。第二次记录核对超过 99% 的采集时间戳一致后共享时钟。独立脚本校验两路几何保持不变及评分帧与支撑帧不交叠。因参考和组内几何来源相同，附加路方向差与主相机相关。

```powershell
python scripts/prepare_tum_rig_vi.py --base runs/d04-tum1/converted
python scripts/prepare_tum_rig_vi.py --base runs/d04-tum2/converted --shared
$cli = "build/win-release/bin/calib_cli.exe"
python scripts/accept_rig_vi.py --config runs/d04-tum1/converted/vi-rig.json --output runs/v03-1-first --cli $cli
python scripts/accept_rig_vi.py --config runs/d04-tum2/converted/vi-rig-shared.json --output runs/v03-2-first --cli $cli
```

|记录 / 相机|时钟|训练角点|时差 ms|留出 RMS px|参考差 ° / mm|
|---|---|---:|---:|---:|---:|
|1 / cam0|独立|17545|0.05874|0.10150|0.02316 / 0.996|
|1 / cam1|独立|18155|0.05977|0.09563|0.02316 / 1.029|
|2 / cam0|共享|18201|0.02444|0.10131|0.05176 / 1.840|
|2 / cam1|共享|18729|0.02444|0.09695|0.05176 / 1.883|

当前实拍覆盖双目。未获得真实四目机架、独立组内实测和硬件触发对照，未完成整机验收。
