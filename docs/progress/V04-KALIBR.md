# V04 Kalibr 对照

采用独立结果回读路径。原生标定、第三方输入和外部参考分目录管理。Windows Release 构建 calib_cli、mono_tests，离线桥运行 Python 3.12 与 bridges/requirements.txt 的依赖。执行 `ctest --preset win-release -L '^V04$' --output-on-failure --no-tests=error`。实拍脚本需要 V03 生成的 STUDIO_VI_NATIVE、原始转换目录及 build/tum-512.zip，缺数据返回 77。

## 准备标准输入

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli kalibr-export --input runs/v03-1-first --output runs/v04-export
python bridges/kalibr/bridge.py prepare --input runs/v04-export --base runs/d04-tum1/converted --output runs/v04-input
```

exchange.json 用于审计，保留原生解及时间方向。新目录内 camchain.yaml 去掉外参及偏移答案，只保留锁定的相邻几何、相机参数和话题。另生成标定板 target.yaml、惯性 imu.yaml、ROS 1 输入包 input.bag 与参数清单 job.json。采集时间取曝光中心、原始 IMU 采样时刻。校验源文件摘要和 bag 回读逐消息时间。输出灰度 mono8，与检测入口一致，16 位源取高字节。原图和录制包只在本地生成。命令清单供有 Kalibr 环境时使用。本次未运行新的 Linux Kalibr 求解。

适配规则依据 [Kalibr 模型定义](https://github.com/ethz-asl/kalibr/wiki/supported-models) 与 [YAML 格式](https://github.com/ethz-asl/kalibr/wiki/yaml-formats)。T_cam_imu 为原生 T_I_C 的完整逆，timeshift_cam_imu 等于秒制 δ，方向 t_imu = t_camera + δ。相邻几何为 inv(T_I_Ci) T_I_C(i−1)。四参数 radtan 无法表达非零 k3 时拒绝。鱼眼使用 equidistant。ds 和 eucm 将两项模型参数放在焦距、主点之前，不附加畸变。仅导出 Kalibr 36h11 零起号板、各传感器三轴相同的噪声系数、规范 SI CSV。缺通道的派生路不进入 bag。

## 导入独立结果

从 [TUM VI 官方 512 包](https://cvg.cit.tum.de/_media/data/datasets/visual-inertial-dataset/pinhole-equi-512.zip) 的 pinhole-equi-512 目录读取原始 Kalibr 相机链、文本报告与日志。以下假定三份文件位于 build/v04-source。

```powershell
python bridges/kalibr/bridge.py import --chain build/v04-source/camchain-imucam-imucalib.yaml --report build/v04-source/results-imucam-imucalib.txt --log build/v04-source/imucalib.log --output runs/v04-external
& $cli kalibr-compare --input runs/v03-1-first --external runs/v04-external --output runs/v04-comp
```

核对报告中 T_ci 与 YAML 变换、时差符号、残差统计和日志完成标志。报告仅记录差异，不会写回原生解。要求 camN 对应相同传感器 ID，单路可通过 sensor_id 显式指定。

实际导出 cam0、cam1 各 1038 帧与 10345 条六轴消息。独立参考日志含 9694 条 IMU 消息，采集区间不同，残差均值不宜直接比较。相机内参来自同一公开配置，各 117 条探测射线的投影差为 0 px，只反映模型表达一致。两路相对参考方向差均为 0.02316°，杆臂差为 0.996 / 1.029 mm，时差差值为 +0.05874 / +0.05977 ms。实际 Kalibr 可执行文件加载与下游记录仍待验收。
