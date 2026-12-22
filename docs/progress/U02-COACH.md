# U02 采集引导与回放

“采集”中选择靶标 JSON 和版式。常规靶标用 Studio，Kalibr 打印的 AprilGrid 需显式切换。未选靶标也能录制。录制时可切换自动选帧，手动保留绑定预览的通道和原始帧序号。暂停、重连和时钟回绕的边界在录制中保留。预览限频并使用缩略图，覆盖统计为抽样估计。结束后以原文件计算，静态选帧和动态任务都不删除原始数据。

配置中的 coach 支持 target、layout（studio 或 kalibr）、automatic 和 interval（1 至 1000，默认 1）。选帧比较归一化中心、尺度、平面方向和透视变化，描述向量距离至少 0.09 或增加 8×6 覆盖格即保留，至少八点、面积比例至少 0.005。仅用于采集建议。相同明确时钟域、设备戳、同段、相距小于 25 ms 的靶标检测一对一计入候选共视。不能据此证明同步。IMU 按 ±0.2 rad/s 双向运动和低于 0.04 rad/s 的静止样本给提示。点云用局部平面法向矩阵最小与最大特征值之比提示场景单一。间隔超过期望周期的 1.6 倍或序号异常时提示缺口。

录制正常结束自动生成 dataset/。已有录制可独立重建。输出需用新目录。

```powershell
calib_cli capture-dataset --input runs/u01-replay --output runs/rebuilt
calib_cli dataset-read --input runs/rebuilt
python -B bridges/live.py preview --config runs/rebuilt/replay-1.json
ctest --preset win-release -L '^U0[12]$' --no-tests=error --output-on-failure -V
```

每段有独立回放配置。dataset.json 中 streams 是各段相对路径，coach.selected 是各通道跨段的零基样本序号。events.ndjson 保留录制事件中的原始时间信息，timing.csv 使用 D04 列定义。目录通过清单和文件 SHA-256 回读再发布。若生成失败，可保留录制块另行重建。

## 本机复核

U01/U02 共 5 项通过，0 失败，0 跳过。U02_real 用 STUDIO_MOTION_REQUEST 指向 D04 导入的 TUM VI calib-imu1 motion-cam0.json。先前通用版式两路均未检出，切换 Kalibr 后每 10 帧抽 1 帧，两路各检查 104 帧，检出 100、102 帧，覆盖 27、29 格，自动选中 68、71 帧，共视候选 98 对。逐文件核对 2076 张原图字节、10345 条六轴读数及各路设备和记录时间，全部一致。IMU 峰值 4.55435 rad/s。数据为实录回放，E07 在线硬件仍缺实测。
