# J01 有靶联合初始化

```powershell
cmake --build --preset win-release --parallel 1 --target calib_cli -- /nr:false
build/win-release/bin/calib_cli.exe lvi-seed --config joint.json --output runs/aligned
ctest --preset win-release -L '^J01$' --no-tests=error --output-on-failure
```

使用一份 UTF-8 JSON 描述同次采集。顶层 mode 取 board，session 标记采集，camera 使用 V01 固定编码靶、全局快门、版本 1 内参及原始图像时间表，channels 为一颗六轴 IMU，cloud 和 holdout_ids 按 L03。所有路径相对于该 JSON。可给出 profile_digest 以锁定内参规范化 JSON 的 SHA-256。输出 joint.json 和 joint.sha256，已存在目录拒绝覆盖。

由像素和逐点扫描分别初始化。核查 IMU 摘要与分段、时间交集、激励、尺度和重力。用直线加速度积分估计相机杆臂，按各自时差将两个轨迹换成同一时刻的 IMU 位姿，以几何中位数稳健估 T_B_W。板和扫描均为米制，尺度固定为 1。仅采用训练帧，另存留出相机 ID。当前为单相机，拒绝静默忽略机架。输出 aligned_seed 明确 joint=false，无附加先验。

只预览时使用 mode=preview 和两个合法的 T_I_C、T_I_L，生成 derived_preview，不产生时差或共享轨迹。

J01_cli 使用 tests/cli/JointInput.py 和 L01.py 独立渲染 8 秒原始灰度图、带发射时间的 PCD 及六轴表。数值试验 runs/j01-run3 中，127 帧满足共同支撑，轨迹对齐中位差 0.318°、14.458 mm，重力差 0.290°，相机与激光的初始时差分别为 −8.25 与 9.80 ms。测试包含缺原始输入、过期内参、时间分离、矩阵预览。此为数值验证。E06 缺同机实录，分开的相机与激光样本不拼接。
