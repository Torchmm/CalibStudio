# L03 原始逐点雷达与六轴惯性优化

在 L01-SCAN.md 的输入目录中，复制 li.json 为 solve.json。顶层 holdout_ids 是预先冻结的扫描清单。本次按 raw.json 的扫描编号从第 15 个零基索引开始，每隔 17 帧取一帧，尾部预留 3 帧。命令如下。

```powershell
$root = "runs/mid-34-50-0"
python -c "import json,pathlib; d=pathlib.Path('runs/mid-34-50-0'); r=json.loads((d/'li.json').read_bytes()); r['holdout_ids']=[s['id'] for s in json.loads((d/'raw.json').read_bytes())['scans']][15:-3:17]; (d/'solve.json').open('x').write(json.dumps(r))"
build/win-release/bin/calib_cli.exe li --config "$root/solve.json" --output runs/l03-replay
ctest --preset win-release -L '^L03$' --no-tests=error --output-on-failure
```

留出激光扫描不参与轨迹初值、建图、关联或内部优化。对应时段的 IMU 可作为轨迹支撑。保留完整起止时间和点时，原始点按时间、距离、方位、法向与高低分层采样。每个内循环固定对应关系。第一轮固定安装参数和时差，随后联合优化 T_I_L、时差、连续轨迹、重力方向、分段陀螺和加计偏置。每轮从原始测量重新建图，末轮后重新关联计分。可配置 optimization.fixed_ms、search_ms、passes、iterations、points_per_scan、gyro_sigma_rad_s、accel_sigma_m_s2、gyro_walk、accel_walk、point_sigma_m。默认噪声为标称值。时间方向为 t_imu = t_lidar + δL。

条件信息矩阵消除轨迹、重力与偏置，采用相对阻尼 1e-10 的稀疏 LDLT。姿态按四元数局部半角，完整转角尺度 1°，平移 1 cm，时间 1 ms。报告特征值、弱方向和触边。该分析固定地图和对应，不报告无条件协方差。内部迭代次数达到上限仍保留诊断，不宣称收敛或生产可用。

L04 复核暴露首尾控制点支撑不足，旧结果 runs/l03-first-1 作废。现按所有扫描内的发射时间极值、搜索范围及前后各一个网格步长选取惯性数据，固定无有效惯性支撑的填充控制点。详见 L04-REVIEW.md 中的复算结果。第 49 段仍因时间窗口分歧而拒绝。

tests/cli/L03.py 独立数值回归使用已知延时 11 ms，8 秒三轴运动和逐点射线。使用数值回归专用噪声权重与 10 次重关联，另核验锁定时差、时间缺失、错误单位及补偿状态。该短段不代替 R01 的 60 秒试验或真实硬件验收。
