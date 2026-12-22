# D01 通道与时间质检

在相机–IMU 或 LVI 页选择“IMU 时间质检”。单表用“打开 CSV / JSON”查看开头几行、指定分隔符、首行类型、时间和传感器单位。映射写作 `stamp=time,gx=wx,gy=wy,gz=wz`，其余按标准列名匹配。无表头用从 0 开始的列号。视图按原始顺序绘制角速度模长，每段显示最小值与最大值，橙线标记异常。点击曲线定位记录，或按“下一处异常”循环检查。源行从 1 开始，包含表头和空行。

多路输入可打开 JSON 清单。相对路径以清单目录为准。只有已确认共用时基的通道才能填写相同 clock。频率、各轴绝对量程用输入单位，未提供量程则饱和比例为空。

```json
{
  "channels": [
    {"id":"imu0", "path":"imu.csv", "clock":"trigger1",
     "gyro_unit":"deg/s", "gyro_limit":500, "accel_unit":"g", "accel_limit":16, "expected_hz":200},
    {"id":"gyro1", "path":"angular.txt", "clock":"trigger1", "separator":";",
     "header":false, "time_unit":"us", "columns":{"stamp":0,"gx":2,"gy":3,"gz":4}}
  ]
}
```

- 标准表头为 stamp_ns,gx,gy,gz,ax,ay,az，可选 temperature、status、host_ns。原型表 t_ms,gx,gy,gz 可附 vx,vy,vz，表示同轴视觉角速度。含视觉列的配对表只做时差诊断。缺加速度不能解算六自由度。
- CSV 使用 UTF-8，允许 BOM、带引号的单行字段、逗号、分号、制表符或竖线分隔。默认 rad/s 和 m/s2。角速度含视觉列统一乘 π/180 转换 deg/s，加速度以 9.80665 换算 g。时间支持 s、ms、us、ns，按十进制精确解析到整数纳秒，禁止舍入亚纳秒。主机时刻独立保留，不能代替采样戳。
- 命令行用 `calib_cli channels --config input.json --output new-dir`。新目录内 diagnostics.json 保存输入摘要、原始配置、指纹、映射、换算系数、事件计数、有效时长和共同覆盖。0.csv、1.csv 等按输入顺序逐行给出源行、段号（从 0 开始）、SI 值和事件。重开输出目录的 request.json 可按源路径、指纹和配置重新计算。源文件被改动时拒绝复用。已有目录禁止覆盖。

## 统计约定

正的相邻时差按最近秩求中位数、P95 和最大值，以中位周期的倒数估计标称频率。表头冲突直接拒绝。频率超过期望值 100 倍或不到其百分之一时要求复查单位，无频率先验时粗检 0.01 Hz 到 1 MHz。自定义时间字段需显式选单位，单凭数值不能判别全部误选。

记录相等采样时刻和相邻主机同戳，后者提示批量到达。短回跳标乱序，回跳至少 8 个中位周期或无法确定周期则按疑似重启独立分段。超过 1.5 个周期的间隔按四舍五入周期数减 1 估计缺样，达到 20 个周期则判为停采并从丢样推断中排除。估计缺样占比为估计数除以样本数与估计数之和。过滤重复和短回跳后，仅累加连续区间的有效时长。跨流取有效区间交集，时钟不明或跨重启则返回空。以上均为诊断规则，需结合设备记录核实。

## 真实记录复核

使用 [TUM VI 公开静止采集](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) 的 [static2 NPY](https://cvg.cit.tum.de/tumvi/imu_static/)。取前 48 MiB，固定字节范围和 SHA-256。脚本从第 80 字节起读取完整的 8 列小端双精度记录，仅相对秒按最近纳秒转换。加速度、角速度和温度按原值保存。此段不代表全部 111 小时。

```powershell
curl.exe -fL --max-filesize 50331648 -r 0-50331647 https://cvg.cit.tum.de/tumvi/imu_static/dataset-calib-imu-static2.npy -o build/imu-prefix.bin
python scripts/prepare_tum_imu.py build/imu-prefix.bin runs/d01-tum
python scripts/accept_channels.py --cli build/win-release/bin/calib_cli.exe --config runs/d01-tum/request.json --out runs/d01-real
```

原始片段 SHA-256 为 `3eb10c75141df7d608f840409e91d5b54b06b06cbf80fe227b7bfc12c075e701`，输入 CSV 为 `0cc5f9b5499bb78c7aafc7592d4862219b61ae5790b3d5a2ba10ac6fb17f1688`。共 786430 条，时长 3944.628152 s，频率 199.362041 Hz，间隔中位数 5.016 ms、P95 5.017 ms、最大 5.046 ms。未检测到时间断点。无主机戳和量程，不能推断主机批量或饱和情况。独立脚本核对全部时间戳、源行、摘要和每 997 行的传感器值及末行。人工边界输入仅用来检查异常标志和单位换算。缺真实多通道同步及动态复采，E03 保留待验收。
