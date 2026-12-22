# U01 · 多路采集与中断恢复

从顶栏「采集」选择任务、采集段、通道和时钟域。USB 发现读取 Windows DirectShow 或 Linux V4L2。使用设备路径摘要绑定，能读取独立序列号时同时匹配。无序列号时仅绑定接口，换端口须重新核实。加入前逐项设置分辨率、帧率、曝光、增益、焦点和触发。仅预览可检查实际 readback 和驱动 set 返回状态，返回 0 不证明支持。RTSP 输入环境变量名，例如 CALIB_RTSP_URL。不要把密码放在通道配置。需要有 FFmpeg 后端的 OpenCV Python。

ROS 1 在已加载的 rospy 环境发现话题。ROS 2 使用 rclpy 与 sensor data QoS。支持 Image、CompressedImage、Imu、PointCloud2 和 Livox CustomMsg。使用目标工作区安装对应消息类型。原始图像支持 mono8、mono16、bgr8、rgb8。复杂时间字段需在配置中指定 time、duration_ns、state。可选 trigger_field 和 pps_ns_field 取整数消息字段，不推断同步。设备时间缺失时用主机接收时间。USB、RTSP 不提供认证曝光中心时间。RTSP 解码 PTS 单列。

## 终端使用

从源码运行时加 --cli 指向本机构建的 calib_cli。打包版脚本默认使用同级 bin。Python 依赖见 bridges/requirements.txt。桌面可设 CALIB_PYTHON。以下使用完整的 D04 转换目录回放。将下方 JSON 存为 replay.json。

```json
{
  "task":"vi", "session":"TUM VI calib-imu1",
  "channels":[
    {"id":"cam0","kind":"image","source":"replay","path":"converted/cam0","expected_hz":20,"clock":"tum"},
    {"id":"cam1","kind":"image","source":"replay","path":"converted/cam1","expected_hz":20,"clock":"tum"},
    {"id":"imu0","kind":"imu","source":"replay","path":"converted/imu0","expected_hz":200,"clock":"tum"}
  ]
}
```

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli devices
python -B bridges/live.py preview --config replay.json --cli $cli --duration 3
python -B bridges/live.py record --config replay.json --cli $cli --output new-record --interactive
& $cli capture-read --input new-record
& $cli capture-recover --input interrupted-record --output recovered
```

交互命令 pause、resume、stop 每条单独一行。非交互录制可限定 --duration 秒。设备示例可在桌面生成。USB 的 source 为 usb，device_id 为 devices 返回的 id。RTSP 的 source 为 rtsp，url_env 指定变量名。ROS 通道用 ros1 或 ros2、topic、message_type，例如 sensor_msgs/msg/Imu。Python 进程仅作设备桥，二进制样本交由 C++ 的 capture-ingest 写入。

- session.json 仅保存通道描述。*.block 为逐条 JSON 头加 size 字节负载，图像 PNG、IMU 六轴和原始云。每 256 条、约 8 MiB 或距上个块 1 秒后的下一条样本以及控制事件均触发封块。部分文件关闭后改名，blocks.ndjson 按序记录摘要。默认保留 256 MiB，可设置 reserve_mb。暂停及掉线恢复分段，不拼接回绕时间。
- 预览限频，录制独立计数。来源序号可用时记录缺失量，只有采样时间时记录间隔。驱动或中间件内部已丢弃的无序号数据无法精确反推。结束后重新验证各块、计数与时间，生成 capture.json 及摘要。恢复只复制有完整清单且校验通过的块，保留原目录，未封块的尾部可能丢失。不得用恢复记录或回放证明在线硬件同步。

## 验证边界

U01_cli 测试暂停、断线、缺号、中文路径、低空间、尾部损坏、恢复与重复目录拒绝。U01_bridge 经双路输入预览并暂停、恢复和停止。U01_ui 验证桌面两次启动、图像预览与录制回读。三项通过。

D04 多通道回放 123 条，双相机、点云和 IMU 同盘。真实 TUM VI calib-imu1 两路各 1038 帧及 10345 条惯性，合计 12421，103 块，回读一致，桥报告丢样 0。回放来源明确标记 replay。Windows 宿主 DirectShow 发现 0 台相机。缺真实双机、在线 ROS、RTSP 地址和 Linux 目标环境。E07 未测。
