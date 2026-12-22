# V01 固定靶时差与旋转初值

按 D05-LAG.md 准备输入。Windows Release 构建 calib_cli、mono_tests。执行 `ctest --preset win-release -L '^V01$' --output-on-failure --no-tests=error`。V01_HandEye 使用数学运动回归正负时差、单轴、饱和和运动不一致。V01_real 需要 TUM VI 第一段配置与官方 512 内参包，缺数据时返回 77。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli vi-seed --config runs/d04-tum1/converted/motion-cam0.json --output runs/seed-check
foreach ($i in 1,2) {
  foreach ($k in 0,1) {
    python scripts/accept_handeye.py --config "runs/d04-tum$i/converted/motion-cam$k.json" --output "runs/v01-$i-$k" --reference build/tum-512.zip --cli $cli
  }
}
```

输入必须声明固定板，移动整套相机和 IMU。保存 seed.json、摘要及内嵌时差诊断。用 D05 共同支撑和训练分窗，按原始采样区间逐段积分陀螺旋转。对 A R_I_C = R_I_C B 取旋转对数，带正行列式约束和偏置中心化，迭代重加权求旋转。按旋转群闭合误差在首峰附近 0.5 ms、0.05 ms 两轮细搜。R_I_C 把相机向量转到 IMU，时间遵循 t_imu = t_camera + δ。保留按主方向统计的正反激励、三轴误差、训练与留出指标。低激励、多峰、饱和、单轴及显著不一致时不输出可用解。未知量程和快门会给出警告。仅凭运动不一致无法唯一认定标定板移动。

## 两次实拍与参考对照

求解后才使用 [TUM VI 的公开参考](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/pinhole-equi-512.zip) 中的 T_cam_imu。通过 R_I_C R_C_I,ref 的旋转角比较方向。配套配置只含同来源相机内参与板几何，外参不参与拟合。误差是与参考的差异，未验证设备触发绝对精度。

|采集 / 相机|与参考差 °|残余时差 ms|留出区间数|三轴合成 RMS rad/s|
|---|---:|---:|---:|---:|
|1 / cam0|0.04864|0.00|153|0.07898|
|1 / cam1|0.03321|0.10|158|0.06813|
|2 / cam0|0.04753|0.05|166|0.07432|
|2 / cam1|0.08049|0.10|167|0.08353|

cam0 两次方向差 0.06614°，cam1 为 0.08473°。V01 只报告旋转、时差与陀螺残差初值。完整时空参数、独立轨迹验证与多相机刚性约束见后续 V02–V05。
