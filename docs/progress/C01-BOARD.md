# C01 静态标定板提取

## 输入和复跑

在 Windows Release 构建 calib_cli、mono_tests、import_ui_tests。数据来自 [IRCVLab 公开示例](https://github.com/IRCVLab/LiDAR_CAMERA_Calibration/tree/0ba4a2c2d4d99b5fc0003b47d2795a8b65987e3f)。将该提交的 example/Image 和 example/PCD 放在 build/ir-data 下，复制 configs/example.yaml 到 build/ir-data/example.yaml。无需预裁剪文件、人工选点或参考变换。保留原仓库的许可限制，不随源码分发数据。

```powershell
curl.exe -fL "https://api.github.com/repos/IRCVLab/LiDAR_CAMERA_Calibration/git/trees/0ba4a2c2d4d99b5fc0003b47d2795a8b65987e3f?recursive=1" -o build/tree-IRCVLab.json
python scripts/prepare_ir_board.py
python scripts/prepare_ir_board.py --expanded
build/win-release/bin/calib_cli.exe lc-extract --config build/ir-data/request.json --output runs/planes-new
ctest --preset win-release --no-tests=error --output-on-failure -L '^C01$'
```

准备脚本依赖 numpy、opencv-python、ruamel.yaml，逐文件复算 Git blob ID，拒绝覆盖。如只做基础检查，取 000000 至 000065 步长 5 的 14 对并跳过 expanded。扩展版另取 32 到 65 间全部配对，单独冻结为 expanded.json。原图 1920×1080，源 YAML 宽高颠倒，按解码结果修正，保留原 K 和四项鱼眼畸变。使用源 run_calibration.sh 所列的 5×6 内角及 150 mm 方格。边框暂按 25 mm，实际板厚、静止状态和同步均未经独立确认。

## 工作台

雷达页打开“靶标提取”，选择配置或已保存的 lc.json。左侧为姿态和分组，查看原图角点，切换 XY、XZ、YZ 点云投影。橙色高亮当前候选，切换下拉项仅预览。确认按钮重提取当前组并标注人工辅助。按住 Shift 拖选点云矩形可调整两轴范围，保留其余轴，恢复自动时清除该组选择。保存到新目录，重开时校验摘要和原始内容。记录包含本地绝对根目录，外发前须脱敏。

每组提供唯一 id、static=true、split 为 fit 或 holdout、image 与 cloud。相对路径以配置所在目录为准。可选 reader 沿用 D03。支持 AprilGrid、ChArUco 与棋盘，棋盘仅利用板平面，不推断有向角点身份。按图像板心距离和安装范围筛点，再做体素连通、稳健拟合、平面内重新聚类、长宽、凸包和内部占用检查。朝向传感器的单位法向对应正 d。候选得分差低于 0.07 时保留歧义。无合格板面也保留失败记录。

## 开发数据

14 组原始帧各 230400 点。首轮仅按外轮廓会把 pose000、pose020 的背景选为板。加入占用与离散度检查后，两组均拒绝。runs/c01-grid 中 6 组得到自动候选，pose050 存在歧义，6 组无合格平面，pose065 缺少角点。角点二次搜索恢复了 010、025、045。独立脚本按原始行索引重读点云及复算平面 RMS。公开示例仅用作开发复核。E04 还缺独立采集、实测板厚和单独验证的外参。
