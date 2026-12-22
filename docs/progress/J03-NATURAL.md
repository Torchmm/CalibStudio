# J03 无靶跟踪与米制路标

本阶段构建需 OpenCV video 组件。配置和命令沿用 [J02](J02-JOINT.md)，mode 改为 natural，删除 camera.target 和固定板要求。camera 中保留版本化内参、快门、时间表和曝光含义。提供近似 initial_T_I_C 或 initial_T_C_L 之一，initial_camera_ms 为到 IMU 的粗偏移，默认零。该安装值只用于初始射线和迭代起点，不加先验。初始误差超出搜索范围时需要更好的初值。

```powershell
cmake --preset win-release
cmake --build --preset win-release --parallel 1 --target calib_cli mono_tests -- /nr:false
ctest --preset win-release --no-tests=error --output-on-failure -L '^J03$'
build/win-release/bin/calib_cli.exe lvi --config natural.json --output runs/new-natural
```

图像按 6×4 网格补点，金字塔光流往返检查并验证归一化图块相似性。每 11 帧预留第 6 帧，其特征由前一个训练帧单独跟踪，不传递给后续图像，不用于路标定位或筛选。遇相机时间间断重建特征轨迹。按实际模型转为单位射线，由逐点扫描和惯性初值提供米制位姿，不直接使用无尺度轨迹。

每条轨迹至少五次训练观测，基线不小于 35 mm，视差至少 2°，检查交会矩阵特征值、沿射线正向距离、角度与像素一致性。过远或不可分辨深度不建立有限路标。camera.max_tracks 默认 220，camera.initial_gate_px 默认 14。固定一个参考控制位姿消除世界系自由度。保留的路标三维位置在同一个优化问题中更新，重投影用独立的稳健损失。输出 graph、landmarks 及 initializer.track_quality。

## 测试与限制

J03_Rays 检查已知交点、纯旋转、负深度和远距离退化。J03_cli 重新渲染无标靶纹理和无纹理原图。初次跟踪有可逆误匹配，训练和留出为 2.666、2.016 px，超过 1.4、2 px 预设门槛。增加图块归一化检查，并核验每个训练点的初始重投影。未使用留出重投影筛选。复验 runs/j03-ncc 的 220 条路标、2763 个视觉因子、187 个共同控制量，训练 0.177 px，留出 240 点为 0.199 px。相机与雷达安装平移误差分别为 0.658、1.867 mm，时差误差 0.0004、0.0187 ms。无纹理输入拒绝。属于数值回归，真实室内全链路仍缺独立验收。
