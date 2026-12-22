# D03 点云读取、时间检查与静态实测

## 导入与重开

进入 LVI 联合 → 点云查看，打开 PCD、XYZ、CSV 或 JSON 扫描清单，选择新目录作为索引。重开时选该目录内的 cloud.json。直接选文件默认单位为米，处理状态和时间含义未知。动态用途必须通过清单声明，程序不会按文件名或方位角推断逐点时间。整帧预览按点的原始顺序分层抽样，每层选一个源点。可切到完整分块，按距离、强度、线号、相对首个可用点的时间或 Z 值着色。缺字段时显示灰色。悬停查看源点信息，左右键分别旋转和平移，滚轮缩放，双击复位。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli cloud-index --config scans.json --output runs/cloud
& $cli cloud-block --input runs/cloud --scan 0 --block 0
```

路径相对清单。scan 和 block 从 0 开始。索引保存元数据、每块指纹和原文件指纹。单块最多 16384 个有效点，CBOR 存储，按需校验读取。request.json 可复用原始输入并核对指纹。非有限坐标不进入分块，源点序号仍按原始数据从 0 计。解压或解码时需要容纳一帧，单帧上限一千万点，二进制载荷上限 1 GiB。

```json
{
  "scans": [{
    "id":"lidar0",
    "path":"scan.csv",
    "format":"table",
    "state":"raw",
    "xyz_scale":1.0,
    "duration_ns":100000000,
    "time":{"field":"offset_ns","unit":"ns","reference":"start","sign":1}
  }]
}
```

- table 为带列名的逗号分隔数值表。标准列为 scan_id,scan_ns,x,y,z,offset_ns,intensity,ring。除坐标均可省略。多帧按 scan_id 连续分组。xyz 为以空白分隔的三列坐标，可加第四列强度。
- pcd 支持 [PCD 0.7](https://pointclouds.org/documentation/tutorials/pcd_file_format.html) 的 ASCII、binary 和 binary_compressed，按 SIZE、TYPE、COUNT 读取小端数据，压缩模式解码 LZF 和按字段排列的数组。时间字段由 time.field 指定。
- pointcloud2 的 path 指向消息 data 原始字节。在同一对象提供 [PointCloud2](https://github.com/ros2/common_interfaces/blob/humble/sensor_msgs/msg/PointCloud2.msg) 的 width、height、is_bigendian、point_step、row_step 和 fields。每个字段提供 name、offset、datatype、count。保留组织行之间的填充，按行优先恢复源点。
- livox 的 path 指向解包后的 [CustomMsg](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomMsg.msg) JSON，读取 timebase、point_num、points。按 [CustomPoint](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomPoint.msg) 的 reflectivity、tag、line 和 offset_time 保存。采用 timebase 纳秒、正向帧首偏移，偏移单位经设备确认后在 time 中声明。此处未验收真实 Livox 硬件。

## 时间判定

扫描戳为整数 stamp_ns，或使用点表 scan_ns、Livox timebase。start 和 end 分别表示帧首和帧尾，点时 = 扫描戳 + sign × 偏移。帧尾向前的正距离用 −1，原始负偏移用 1。absolute 使用绝对时间，扫描戳表示帧首。支持 s、ms、us、ns。大纪元纳秒用整数字段，拒绝超出精确整数范围的浮点换算。xyz_scale 是输入距离转米的正系数。

处理状态为 raw、compensated 或 unknown。仅 raw 且有完整时间定义、时长与逐点时刻才可能通过初筛。越界、回绕、倒序、跨帧重叠、相邻扫描周期偏离声明时长超过 20%、点时间跨度低于声明时长 1% 均提示检查。无有效时间的记录仍可静态查看。dynamic_eligible 只是时间与处理状态的预检，不能证明设备同步、激励或绝对精度。

## 公开静态记录

采用 [PCL LMS400 桌面场景](https://github.com/PointCloudLibrary/data/blob/master/tutorials/table_scene_lms400.pcd)。SHA-256 为 `e285d415641e0d9de695b611db874cc8fe995e8089b77a50d6056d24d8cbcc58`。

```powershell
curl.exe -fL https://raw.githubusercontent.com/PointCloudLibrary/data/master/tutorials/table_scene_lms400.pcd -o build/table_scene_lms400.pcd
python scripts/accept_cloud.py --cli build/win-release/bin/calib_cli.exe --input build/table_scene_lms400.pcd --out runs/d03-lms
```

原文件压缩流后有 3870 字节零填充。现仅允许压缩模式尾部至多 4096 个零字节，非零尾部和损坏的 LZF 引用均被拒绝。共 460400 个有效点、29 块，预览 92086 点。独立 Python 解压后逐一对照首、中、末块 34416 个点的 XYZ 和强度，完全相同。范围约为 (−1.1263, −0.6922, −1.9211) 至 (0.9297, 0.5333, −1.0252) m。逐点时刻覆盖 0%，未确认为原始扫描，动态标定被阻止。帧首尾时间等价、大小端、非紧凑行、Livox、故意损坏分块由格式测试验证。仍需带时间和实际设备参数的原始扫描复测 E04–E06。
