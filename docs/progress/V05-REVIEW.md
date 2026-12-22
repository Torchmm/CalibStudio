# V05 视惯独立复核

构建 Windows Release 的 calib_cli、CalibStudio、import_ui_tests。执行 `ctest --preset win-release -L '^V05$' --output-on-failure --no-tests=error`，使用 V03 的两次真实双路联合结果。缺输入返回跳过。可通过 STUDIO_VI_NATIVE 与 STUDIO_VI_SECOND 指定位置。

## 操作

相机–IMU → 视惯联合 → 打开 vi.json → 独立复核与试算。选择相机和训练或留出区间。查看参考时差扫描、分轴角速度、比力、位置、两类偏置、重力、杆臂。新求解的快照保留采样时刻和六轴测量，支持实测减预测的三轴残差。旧快照无原始惯性样本时按结点显示模型曲线，隐藏残差入口。

载入同机架另一次采集的 vi.json，按相机 ID 比较方向、杆臂、时差差和留出 RMS。程序同时检查惯性源摘要不同和两段记录时间不重叠。此检查不能证明两次安装刚性相同，仍需核对设备与安装记录。

手动试算保持轨迹、偏置及全部原始评分点固定。旋转以 IMU 坐标轴左乘扰动，仅改变方向。杆臂增量按 IMU 轴以毫米输入。时差按毫秒叠加。超出轨迹支撑或投影域时拒绝比较。复位恢复 A 的参数，试算不写回存档。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli vi-check --input runs/v03-1-first --compare runs/v03-2-first
& $cli vi-check --input runs/v03-1-first --camera cam1 --dy-mm 3
& $cli vi-check --input runs/v03-1-first --rx-deg 0.2 --dt-ms -1
```

## 两次独立记录

沿用 V03 的原始图像与六轴来源。A 使用独立相机时差，B 使用已核验的共同时钟。两组使用相同的组内几何。相机相对方向差由共享刚性机架决定。重复性受时钟模型差异影响。

|相机|方向差 °|杆臂差 mm|时差 B − A ms|留出 A / B px|
|---|---:|---:|---:|---:|
|cam0|0.03419|1.00886|−0.03430|0.10150 / 0.10131|
|cam1|0.03419|1.01230|−0.03533|0.09563 / 0.09695|

Qt 复核 cam1 在同一批 866 个评分点上试加 Y 方向 3 mm，RMS 从 0.09563 升到 0.35082 px。CLI 另外核对独立旋转、平移、时差扰动和两个源存档未变。数据集已做时钟校正，不能替代已知硬件触发验收。
