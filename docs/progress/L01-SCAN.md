# L01 扫描运动与雷达惯性初值

原始记录来自 [Zenodo 18007539](https://zenodo.org/records/18007539)，公开的双 MID-360 搜救训练记录。下载 continousScanning_0078.zip，取编号 0034、0049、0010 的 lidarNNNN.laz、lidarNNNN.sn、imuNNNN.csv 到 build/mid360-raw。本次按 ZIP 中央目录分段读取，逐文件验证 CRC 和长度，未校验完整压缩包。未使用配置内两台雷达间的标定结果。

```powershell
python -m pip install --no-deps --only-binary=:all: --target build/laz-tools laspy==2.6.1 lazrs==0.7.0
$env:PYTHONPATH="build/laz-tools"
foreach($n in 34,49,10) {
  $root = "runs/mid-$n-50-0"
  python scripts/prepare_mid360.py --data build/mid360-raw --chunk $n --sensor 0 --ms 50 --output $root
  build/win-release/bin/calib_cli.exe cloud-index --config "$root/raw.json" --output "$root/indexed"
  build/win-release/bin/calib_cli.exe li-seed --config "$root/li.json" --output "runs/l01-replay-$n"
}
ctest --preset win-release -L '^L01$' --no-tests=error --output-on-failure
```

按 user_data 与 imuId 选择同一设备，陀螺按 rad/s，加速度按 g。按 LAZ 中的浮点秒保存点时，整数纳秒为换算单位，原始分辨率受双精度限制。过滤距离不超过 0.25 m 的近点和无返回，稳定排序后按 50 ms 分组。原始内容 SHA-256 记录于 li.json 中 source.sha256。第 34 段 LAZ 摘要 99e3b876cced49ef35cbe2992febd38b2c515d9ca074c1e0b326f3c5cfe838bd。

配准按 1.2、0.8、0.5 m 体素逐级使用局部平面法向，按对应数量、覆盖、法向谱、正规方程条件数和残差检查。降采样回选原始点。只累积最近至多六帧成功扫描，失败即分段。最长连续段用于初值。等效扫描时间取实际首末点的中点，非重复扫描默认跨约 100 ms 取相对旋转，可用 angular_interval_ms 修改。该跨度用于平滑短时配准噪声。以真实起止时间对照陀螺积分，复用角速度相关、稳健手眼和三角窗比力初始化。只有通过质量检查后才输出 T_I_L 与时差初值，方向为 t_imu = t_lidar + δL。失败保留诊断，退出码 4。

|段|最长连续帧|结果|
|---|---:|---|
|0034|198|相关 0.993，三个局部峰为 10.1、6.8、8.5 ms，三轴精化初值 8.25 ms。138 个比力窗，杆臂初值 (−13.2, −20.7, 24.2) mm|
|0049|117|局部峰 3.6、6.3、11.3 ms，窗口分歧，未给出外参|
|0010|5|重叠与连续性不足，未给出外参|

证据 runs/l01-stride-34、runs/l01-stride-49、runs/l01-map-10。34 段留出角速度中位误差 0.0629 rad/s。调试时尝试 25 ms 分组，两段均不稳定。信号窗口是同一采集内的诊断，不能替代独立批次。tests/cli/L01.py 另用解析轨迹和带逐点时间的六面房间射线，覆盖机械与非重复扫描的正负延时数值回归。尚缺机械扫描实拍、独立第二次采集和已知触发。
