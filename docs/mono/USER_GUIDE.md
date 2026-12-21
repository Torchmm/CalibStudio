# 单目内参工作台

1. 运行 CalibStudio.exe。使用固定分辨率、焦点、焦距、裁切、机内校正和方向的一组照片。先填实测格长和内角点数量，例如 10×7 方格对应 9×6 内角点。导入文件夹会递归扫描，请把输出放在源图目录之外。也可多选或拖放。
2. 检查左侧识别结果，点击图像选择角点。绿色为检测，蓝色为投影，黄色为放大残差，数字使用原始 px。滚轮缩放、拖动平移、双击适应。至少 6 个不同拟合视图，建议 30–50 张，包含俯仰、偏航、距离变化和四角覆盖。遇到尺寸或方向不一致先拆分数据。
3. 默认按路径顺序和近重复姿态分组。优先使用 CSV 确认真实采集组。表头为 relative_path,group_id,split,enabled，路径以照片目录为基准，分隔符 /，用途为 fit、select 或 holdout，启用为 1 或 0。用户需确认独立性。
4. 点自动标定，或点全部四模型，再用右侧下拉框切换结果。默认自动，辅助模式才使用手填初值和锁定。误差柱、覆盖格、姿态图可跳转。点击最高帧误差定位最差拟合帧。0.5 px 仅筛选提示。
5. 保存 A 后多选拟合帧进行启停，检查旧参数统计和覆盖变化，再重算 B。可撤销、回滚 A 或分屏拖动比较。工程另存到新 JSON，照片与工程保持相对位置。若图像被替换，请重新检测。变更行列后会重检并保留采集组和帧启停。若文件或编号已变化，先恢复被排除的点，再复查。
6. 只用 select 做选择。冻结参数后点击最终复核，holdout 每帧按棋盘奇偶分两折，互换定姿与评分数据。若再调参必须另留独立照片。fit_only 缺少最终评分，review 仍要复核，二者均不代表设备精度合格。
7. 导出当前模型至新运行目录。勾选附带校正图可按当前视场和观察方向保存各活动帧与有效掩膜。加载参数校正同分辨率照片。透视视场和观察方向可调，无效区使用深色并另存 mask。单张透视图无法保留整个超广角视场。

点击可信度可查看局部秩、尺度、倾角、覆盖缺口、独立评分和留组重算。异常角点可定位，或预览停用建议和覆盖损失。应用后先重算才能再导出。若要单独预览手填参数，勾选辅助模式，填写初始列，点击手填预览。另存文件标明 manual 和 unverified。最终复核只消耗有效留出图，保存工程会保留复核记录，回滚 A 不能将已用留出集恢复为未使用。

## 内参不确定度

在右侧点击“内参不确定度”，或将鼠标停在结果值上看标准差。窗口和 HTML 报告列出自由内参的局部标准差和相关性最强的另一项。焦距和主点的单位为像素，形状和畸变系数无量纲。绝对相关系数接近 1 时，应结合采集分布和留组重算结果检查耦合。锁定内参不参与估计。

仅使用拟合观测，假设标定板及锁定值精确、各坐标噪声独立且同方差。该估计不能覆盖镜头变化、板形变或系统误差。全锁定、自由参数触边、Huber 实际降权、秩或自由度不足时不给出普通最小二乘协方差。完整矩阵及行列顺序见 quality.json 的 uncertainty.covariance 和 uncertainty.order。旧版工程可继续查看已有结果，需重新求解才能生成新统计。

## 测量区

在原图、角点与投影或残差箭头视图，按住 Shift 并用鼠标左键拖出矩形。可先滚轮放大再拖选。下方“测量区”会显示原图左上角坐标、宽高及各分组的误差。切换照片或模型时共用该区域。点击“清除选区”移除。校正图与分屏使用不同坐标，需先点击“查看原图”。工程保存选区，新导入或重检时分辨率变化会清除选区。

区域仅用于检查现有结果。按观测点原始像素坐标统计，包含左边和上边，排除右边和下边。帧数只计有有效点的不同帧。输入点包括区内已评估的无效投影，排除已停用和已剔除的点。中位数、RMS、P95 和最大值只使用有效点，单位 px。没有有效点显示“未验证”。未复核的留出集显示“未打开”。请在复核前确定测量区，依据留出表现修改区域后需换一批独立照片复核。

命令行可用 `--config region.json`，例如 1280×800 原图的中央区域可写成 `{"measurement_roi":[256,160,768,480]}`。四项依次为 x、y、宽和高，要求整数、非空且在原图内。选区随报告导出至 report.html、quality.json 的 measurement_roi 和 result.json / result.yaml 的 quality.measurement_roi。未选择时省略该字段。

## 命令行

```powershell
$cli='./build/win-release/bin/calib_cli.exe'
& $cli mono --images data/wide --config ./handoff/CalibStudio_Mono_Codex_v1.0/contracts/mono.example.json --board 8x6 --model all --output runs/new-wide
& $cli mono --images data/wide --board 8x6 --square-mm 30 --model eucm --final-model eucm --no-cache --output runs/new-eucm
& $cli rectify --calibration runs/new-eucm/eucm/result.json --image data/wide/stereo_pair_033.jpg --output runs/new-check.png --hfov 90 --yaw 0
python handoff/CalibStudio_Mono_Codex_v1.0/tools/check_result.py runs/new-eucm/eucm --model eucm
```

模型标识为 pinhole_radtan、opencv_fisheye、double_sphere、eucm。--manifest 指定 CSV，--rectify 同步输出活动图校正文件。--final-model auto 缺少公平比较样本时保留候选。退出码 0 表示全部求解成功，2 为输入或检测不足，3 全部失败，4 部分失败，5 导出异常，6 取消。原生 YAML 采用 YAML 1.2 兼容 JSON 语法。T_C_B 是逐帧板到相机的变换，不是设备安装外参。
