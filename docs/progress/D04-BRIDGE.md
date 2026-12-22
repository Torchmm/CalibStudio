# D04 ROS 数据桥和回读

桥接器独立于 C++ 与 Qt 进程运行。本机验证 Windows x64、Python 3.12、rosbags 0.11.3，版本见 bridges/requirements.txt。核心不依赖 ROS。calib_cli doctor 中 bridges 的布尔值仅表示原生链接能力，bridge_read 表示能回读转换目录。用 external_bridge_probe 所示的命令确认 Python 环境。

## 离线运行

```powershell
python -m pip install -r bridges/requirements.txt
python bridges/bag.py doctor
python bridges/bag.py list --input session.bag
python bridges/bag.py convert --input session.bag --config map.json --output runs/new-session
build/win-release/bin/calib_cli.exe bridge-read --input runs/new-session
```

在联网的相同 Python 版本和平台上可用 `python -m pip download -r bridges/requirements.txt -d wheels` 准备安装文件。离线机安装时给 pip install 加 `--no-index --find-links wheels`。不随 Windows 包附送 Python 运行环境。也可在另一台机器转换后复制整个目录。

“工程 → ROS 数据桥”可选择 ROS 1 的 bag 文件，或包含 metadata.yaml 的 ROS 2 录制目录。Qt 调用程序旁的 bridges/bag.py，Windows 默认使用 python，Linux 使用 python3，可用 CALIB_PYTHON 指定解释器绝对路径。缺桥时仍能回读。ROS 2 压缩和分片优先选择整个目录，保留原 metadata.yaml。rosbags 0.11.3 直接构造 SQLite URI，请避免数据库所在路径含 # 和 ?。单个未压缩 db3 和 MCAP 文件也可选择。重复 --input 可按记录时刻合并同一 ROS 版本的文件，保留重复记录。

列出话题后勾选并修改传感器 ID，或载入以下形式的映射。自定义 ID 须以英文字母开头，后续可用字母、数字、下划线或连字符，最长 64 字符。激光雷达时间语义和处理状态需核对实际驱动后按 [D03](D03-CLOUD.md) 指定。未确认时留空，保留静态预览。CLI 省略映射时选取支持的非空话题。转换输出进度至 stderr，指定 --cancel-file 后创建该文件可取消。取消会清理未发布的临时目录。

```json
{"topics":{"/cam0/image_raw":{"id":"cam0"},"/imu0":{"id":"imu0"}}}
```

Image 支持 mono8、mono16、8UC1、16UC1、RGB/BGR 和 RGBA/BGRA 八位通道，处理组织行跨度和端序。CompressedImage 解码后无损保存 PNG。Imu 只记录有效角速度与线加速度，按 rad/s 和 m/s² 处理。每路 timing.csv 分开保留消息头和记录时刻，正的有效消息头优先，缺失或零值时保留 record 标志。含回退的 IMU 不自动声明共用时钟。PointCloud2 的原始字节和字段信息、Livox 两版 CustomMsg 的 timebase、逐点 offset_time、tag、line 和强度传入 scans.json。只注册已知定义，未知话题进入 skipped，新增自定义消息需安装匹配版本定义并实现对应转换与回读。

bridge.json 记录通道、计数、首末时刻和文件 SHA-256。回读检查每个文件、时刻、图像解码、IMU 数量及点云布局。图像文件可直接导入。IMU 通道的 request.json 可用于时间质检，雷达通道的 scans.json 可用于点云查看。数据目录保留在本机。

## 独立复核

```powershell
python scripts/accept_bag.py --cli build/win-release/bin/calib_cli.exe --out runs/d04-repeat
ctest --preset win-release --no-tests=error --output-on-failure -L '^D04$'
```

使用 D01 的 120 条真实 IMU 样本和单目实拍左图，写入 ROS 1 LZ4、ROS 2 SQLite3 消息级 Zstandard 和 MCAP 后重新解包。每种格式有 124 条支持的消息、一个不支持的话题。含两条仅用于检查结构的雷达消息。验证图像原始与压缩分支逐像素相等、IMU 的 6 个分量及整数时刻完全相等、两种雷达点时恢复、零戳回退、分片合并、取消和损坏拒绝。封装用的时间原点和记录延迟是测试条件，照片和惯性记录不属于同一采集。桌面程序额外核对话题映射和输出回读。

### TUM VI 实际录制

```powershell
$bag = "dataset-calib-imu1_512_16.bag"
$url = "https://cvg.cit.tum.de/tumvi/calibrated/512_16/$bag"
curl.exe -fL $url -o build/$bag
curl.exe -fL "$url.md5" -o "build/$bag.md5"
python scripts/accept_tum_bag.py --cli build/win-release/bin/calib_cli.exe --input build/$bag --out runs/d04-tum1
```

[TUM VI 官方数据集](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) 已校正序列 calib-imu1，SHA-256 为 `45de668a7d1402de67964f148d6d10be0ce3c0289834a8daeca0a8f0c140d061`。与官方文件摘要一致。runs/d04-tum1/evidence.json、listing.json、readback.json 保存复核记录。核对全部消息数、记录时刻和三路首中末 9 个样本的传感器时刻与值。图像保持 512 × 512 单通道 16 位。未支持的 TransformStamped 动捕通道 5696 条未参与计算。

| 通道 | 消息数 | 首戳 ns | 末戳 ns |
|---|---:|---:|---:|
| cam0 | 1038 | 1520527958463478167 | 1520528010315098167 |
| cam1 | 1038 | 1520527958463478167 | 1520528010315098167 |
| imu0 | 10345 | 1520527958474741167 | 1520528010358996167 |

现场 ROS 2 和 Livox 录制、多台设备的时间语义、外部对照与下游加载仍需独立验证。E08 尚未通过。
