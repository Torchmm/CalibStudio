# J05 · 动态投影复核

从「三传感器联合」选择原始配置，执行联合求解到新目录，或打开该配置此前生成的结果目录。选择采集段、直接观测相机、原图序号。拖动分屏线查看原图，旋转三维点云，双击恢复视角。可按射线距离或轮廓误差着色。试算修改雷达在 IMU 系下的位姿和两路时差，撤销或复位均不修改原始解。导出目录含 overlay.png 与带图像摘要的 projection.json。

## 从空目录复算

按仓库构建说明编译 win-release。Python 测试使用 NumPy、带 aruco 的 OpenCV。以下生成的是数值回归的原始图像、扫描和惯性流，随后运行实际求解器，不可用于整机精度验收。目录若已存在请另取新名，并同步设置 CMake 缓存 STUDIO_JOINT_CONFIG 和 STUDIO_JOINT_NATIVE。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
python -B tests/cli/prepare_joint_review.py $cli build/j04-reg runs/j04-stable
& $cli lvi-project --input runs/j04-stable --config build/j04-reg/review.json --output runs/j05-check
ctest --preset win-release -L "^J05$" --output-on-failure
```

review.json 至少包含 `{"source":"rig.json","camera_id":"front","sequence":141}`。source 和灰度 mask 文件路径相对复核配置。可指定从零起的 segment、扫描 ID scan、color 为 residual。rotation_deg 为旋转向量，translation_mm 为三维平移，扰动左乘 T_I_L。laser_ms_add、camera_ms_add 分别增量调整采样到 IMU 的时差。源配置、原图摘要与索引须和求解时一致。

每点按发射时间加雷达时差进入世界系，再按曝光中心加相机时差变到相机系。默认选最近扫描，超出 250 ms 或样条支持范围不外推。输出原始点号、纳秒、像素、射线距离、线号和匹配距离。轮廓取激光深度跃变近侧与图像边缘的近邻距离，只接受 10 px 内的候选。匹配不足 6 点返回 null。该量受场景重复纹理影响，只供复核。分别记录相机与扫描是否留出，禁止将单侧留出当作独立验证。

J05_Motion 验证静止、正反转和慢转。J05_cli 检查留出、遮罩、无共视、不同相机时钟、源丢失与复位一致。J05_ui 检查多相机选择、分屏、交互试算、重开及从原始配置重新求解。三项均通过。E06 缺同机实拍、独立靶标与跨次复测，verified 始终为 false。
