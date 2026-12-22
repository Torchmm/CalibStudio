# V02 原生视惯联合优化

按 D05-LAG.md 解包两次双路采集并准备配置。构建 Windows Release 的 mono_tests、calib_cli。执行 `ctest --preset win-release -L '^V02$' --output-on-failure --no-tests=error`。V02_Vi 从数学运动的原始角点与六轴样本开始，覆盖自由时差、固定时差和纯旋转风险。V02_real 使用真实原图和六轴流，可用 STUDIO_VI_REQUEST 指定，缺数据返回 77。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
foreach ($i in 1,2) {
  foreach ($k in 0,1) {
    $base = "runs/d04-tum$i/converted"
    python scripts/prepare_tum_vi.py --motion "$base/motion-cam$k.json"
    python scripts/accept_vi.py --cli $cli --config "$base/vi-motion-cam$k-20.json" --output "runs/v02-$i-$k-first"
  }
}
```

独立运行 `calib_cli vi-solve --config INPUT.json --output NEW_DIR`。相机需固定编码靶、全局快门、已知内参和曝光语义，IMU 需六轴与连续时间。分段后分别求解，禁止跨空洞插值。配置沿用 D05，增加 vi.noise，格式与 D02 显式 SI 系数档案一致。本次使用 [TUM VI 官方 512 包](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/pinhole-equi-512.zip) 的 imu-imucalib.yaml 陀螺与加计噪声系数。原始流已校正，程序未自行重标 IMU 内参。配置不含参考外参、偏移或轨迹。脚本只在求解结束后读取参考矩阵进行对照。

## 方法与边界

- 模长时差与旋转由 V01 求出。用训练窗内的不等间距二阶差分和三角窗积分的比力方程求杆臂、重力和加计偏置。检查奇异值，固定重力模长后复估。此处采用积分形式以避免直接微分噪声角速度。
- 世界系锚定在印刷板。姿态和位置连续时间样条按 D06 求值。原始角点与六轴 IMU 共同约束同一轨迹。每个时间范围使用完整控制点并集，包含跨结点时间导数。姿态与重力方向使用流形。先做五轮轨迹预热，再释放旋转、平移、重力方向与偏置，最后精化偏移。vi.fixed_ms 存在时锁定为指定值，允许零。自由模式默认范围为粗估附近 ±4 ms 并与扫描范围取交集。方向 t_imu = t_camera + δ。
- vi.step_ms 默认 20，vi.bias_step_ms 默认 1000。三模态 Huber 尺度默认 2、4、4，像素标准差 0.35 px。各模态输出物理 RMS、白化平方和及稳健代价。Ceres 负责自动微分、稳健损失和局部参数，Eigen 稀疏 LDLT 求阻尼正规方程，兼容缺少稀疏后端的 Ceres 构建。按实际与预测代价下降比调节阻尼，不接受的步长恢复前一状态。
- 留出段与训练段的惯性采样不重叠。冻结内外参、重力及时差，留出段按合格帧从第 3 帧起每隔 5 帧抽取评分帧，其余帧与 IMU 估计新轨迹和偏置。报告保留 ID、原始观测、控制点、零偏节点、迭代代价、两种变换方向和摘要。独立脚本用 OpenCV 重新计算样条姿态和鱼眼投影。
- 轨迹预热轮次封顶会明确记录。末轮或留出支持未收敛、平移激励不足或留出 RMS 达到 2 px 时降级。平移控制点空间离散度 2 cm 和初始化奇异值比 1e−4 是局部保守筛查，不能代替整机可观测性和独立计量。实拍脚本还检查参考差低于 1°、15 mm，偏移绝对值低于 2 ms，留出 RMS 低于 1 px。这些为本数据回归门槛。

## 实拍对照

|采集 / 相机|与参考差 °|杆臂差 mm|偏移 ms|留出角点|留出 RMS px|
|---|---:|---:|---:|---:|---:|
|1 / cam0|0.01725|1.198|+0.0132|716|0.10000|
|1 / cam1|0.03501|1.356|+0.0413|868|0.10284|
|2 / cam0|0.05802|2.052|+0.0032|990|0.09821|
|2 / cam1|0.06183|2.193|−0.0047|798|0.09349|

四次的空间、时差和留出轨迹均收敛。独立复投 RMS 与程序的绝对差均小于 3e−12 px。公开数据已做时间校正，数值为残余时差，不能推出原始触发精度。不同设备、实测板尺寸、已知触发和硬件复采仍需独立验收。
