# D05 时差扫描与实拍复核

Windows Release 按仓库构建说明配置，构建 calib_cli、CalibStudio 与 import_ui_tests。复核命令为 `ctest --preset win-release -L '^D05$' --output-on-failure --no-tests=error`。配对测试与 Qt 操作不需要数据集。实拍项需要 Python、NumPy 2 与 STUDIO_MOTION_REQUEST，缺数据时返回 77。

## 两个入口

相机–IMU 页打开“时差扫描”，可直接选配对 CSV、固定靶配置或带同目录摘要的 timecheck.json。也可从时间质检选择配对通道。“下载配对测试样例”输出原型的数学波形，仅用于诊断回归。点击扫描图或拖动游标，数值框以 0.1 ms 步长定位。读数标明曲线实际采样点，分轴曲线始终对应首峰。原图入口仅比较模长，未做空间对齐时不可直接相减不同传感器的轴向分量。

配对 CSV 表头 t_ms,gx,gy,gz,vx,vy,vz。角速度使用 rad/s，视觉信号已转至同一坐标系。最小配置如下。

```json
{"channels":[{"id":"paired","path":"paired.csv"}],"lag":{"min_ms":-40,"max_ms":40}}
```

`calib_cli timecheck --config config.json --output new-directory` 生成报告、SHA-256 与扫描曲线。原图配置也支持 `calib_cli board-motion --config config.json` 查看观测和筛除理由。固定靶使用编码板，指定布局、内参、标定板参数、曝光语义及桥输出 timing.csv。起点及终点语义还需恒定曝光时长。标记点依次记录 ID、板系米制坐标 xyz、原图像素 uv。

时间方向为 t_imu = t_camera + δ。已应用的驱动修正 driver_applied_ns 只计入总量，禁止再次叠加。相邻合格帧使用旋转对数求平均角速度，陀螺按分段线性信号在相同曝光中心区间积分。前半秒仅在通过静止检查时用于去偏。按整个搜索范围筛共同样本，避开空洞。取前 80% 估计并分三窗，隔离可能复用 IMU 的区间后单独统计尾段。粗步长 1 ms，局部 0.1 ms。平坦、低激励、边界、近等多峰、分窗不一致等情况保留曲线并置空确认值。近峰宽度为距最高相关系数 0.005 内的粗网格总长度，不代表置信区间。

## 实拍

使用 [TUM VI](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) 已校正的 calib-imu1、calib-imu2，两次 ROS 1 录制分别解出 12421、12695 条图像和 IMU 消息。按[论文](https://arxiv.org/pdf/1804.06120)使用曝光中心时间。下载 [512 内参](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/pinhole-equi-512.zip) 与 [标定板](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/april_6x6_80x80cm.zip) 至 build/tum-512.zip、build/tum-board.zip。仅提取公开内参与板参数，未载入参考外参或偏移。Python 另需桥依赖和 ruamel.yaml。以下在新目录执行。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
foreach ($i in 1,2) {
  python scripts/accept_tum_bag.py --cli $cli --input "build/dataset-calib-imu${i}_512_16.bag" --out "runs/d04-tum$i"
  foreach ($k in 0,1) {
    $base = "runs/d04-tum$i/converted"
    $out = "runs/d05-$i-$k-plane"
    python scripts/prepare_tum_motion.py --record $base --camera "cam$k"
    & $cli timecheck --config "$base/motion-cam$k.json" --output $out > $null
    python scripts/accept_lag.py --config "$base/motion-cam$k.json" --report "$out/timecheck.json"
  }
}
```

|采集 / 相机|合格姿态 / 原图|训练 / 留出|候选 ms|训练 / 留出相关|留出 RMS 零偏移 → 候选 rad/s|
|---|---:|---:|---:|---:|---:|
|1 / cam0|857 / 1038|616 / 153|+0.2|0.99893 / 0.99753|0.049363 → 0.049350|
|1 / cam1|868 / 1038|634 / 158|+0.2|0.99926 / 0.99812|0.042444 → 0.042426|
|2 / cam0|905 / 1061|669 / 166|−0.1|0.99846 / 0.96957|0.046283 → 0.046302|
|2 / cam1|895 / 1060|668 / 167|+0.1|0.99873 / 0.95162|0.057544 → 0.057573|

独立脚本复核源文件摘要、旋转差、分段积分、隔离区间和留出指标，角速度最大差 4.48e−12 rad/s。近峰宽 33–37 ms，第二次采集的零偏移略优。此处只评估已校正数据中的残余时差，不主张亚毫秒触发精度。E03 仍需联合求解和独立硬件对照。
