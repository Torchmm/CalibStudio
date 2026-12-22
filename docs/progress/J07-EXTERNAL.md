# J07 · iKalibr 外部对照

已完成输入准备、独立进程编排和结果交换代码。**外部端到端未通过验收**。本机没有可用的 ROS 1、COLMAP 和已安装的 WSL 发行版，两次实录试跑都在预检停止。没有外部标定值。

## 版本与边界

固定 [iKalibr 7785ce756](https://github.com/Unsigned-Long/iKalibr/tree/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2)，参照该提交的 [Configor 序列化](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/include/config/configor.h)、[命令及时间约定](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/src/solver/calib_solver_common_impl.cpp)、[参数格式](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/include/calib/calib_param_manager.h) 和 [程序退出逻辑](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/exe/solver/main.cpp)。外部依赖由用户环境提供，发行包不包含其源代码和可执行文件。

- 一路参考 IMU，单位 rad/s 配 m/s² 或 g，可配一台 Livox CustomMsg 和一台全局快门原图或压缩图。IMU 可提供目标原生 intrinsics 文件。示例显式认可单位映射与零偏零初值的工厂假设，不代表 IMU 已校验。权重与样条步距为起始配置，保存到 config.yaml。
- [Brown](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/config/cam-intri-pinhole-brown.yaml) 写入 k1 k2 k3 p1 p2，[Fisheye](https://github.com/Unsigned-Long/iKalibr/blob/7785ce756290b0113cdaa0ce3037d5e3d6bae0d2/config/cam-intri-pinhole-fisheye.yaml) 写入 k1 k2 k3 k4。Double Sphere、EUCM、滚动快门与多余系数明确拒绝。相机配置使用原生 schema_version 1 档案。
- ROS 1 目标环境需构建固定提交并加载工作区，在有 Python 3.11+ 和 bridges/requirements.txt 的环境运行。不要跨机器搬运失效的绝对路径，换目录须重新 prepare。图像路径先启动初始化，检查匹配和图像清单，再调用 COLMAP 提取、导入匹配、重建、转 TXT，最后重新启动求解。命令分参数执行，忽略输出目录中的 shell 脚本。保留 plan.json、各步日志、输出原件、版本和摘要。不能通过进程退出码单独认定成功。检测源码版本不证明 ROS 事先编译的二进制来自同一构建，应在独立干净工作区复建。
- CalibParam 中 Br 为参考 IMU，SO3_CmToBr、POS_CmInBr 和对应 Lk 字段构成 T_I_C、T_I_L。TO_CmToBr 与 TO_LkToBr 按秒加到传感器时刻。读回校验参考 IMU 单位变换和零偏移，输出 ms。

## 重跑

将示例请求和同名公开包放在同一目录，修改示例中的 bag 路径亦可。两个示例分别检查 VI 和 LI，不得将无关设备拼成一套。三传感器对照要求同一包内同时具备 camera 和 laser，原生配置须有相同 session、原始包 bag_sha256、内参档案和参考相机。动态回放借用原生轨迹，对同一时间点、同一扫描计算差异，仅作对照。

```sh
python bridges/ikalibr/bridge.py prepare --config J07-flat.json --output work-flat
python bridges/ikalibr/bridge.py run --input work-flat
python bridges/ikalibr/bridge.py prepare --config J07-tum.json --output work-tum
python bridges/ikalibr/bridge.py run --input work-tum
calib_cli ikalibr-replay --input NATIVE_JOINT --external WORK_LVI --config review.json --output REPLAY
```

|实录|SHA-256|消息数|本机阻断项|
|---|---|---|---|
|flatwall_06.bag|933afb11da1d03e1e68f24498f15cfb1654b55ff02dac8f2251c1bf4e004aa67|1801 IMU、89 自定义扫描|rospack、roslaunch|
|dataset-calib-imu1_512_16.bag|45de668a7d1402de67964f148d6d10be0ce3c0289834a8daeca0a8f0c140d061|10345 IMU、相机 0 共 1038 帧|rospack、roslaunch、colmap|

原始工作区 runs/j07-flat 和 runs/j07-tum 留在本地。J07_cli 检查配置、坐标方向、模型拒绝、版本及失败时不生成结果。E08 中外部求解及真实重放仍未测。
