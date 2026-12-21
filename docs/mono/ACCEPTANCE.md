# 实拍验收记录 · 2026-12-21

> 公开版保留测试摘要。文中的截图、全部日志及 runs 目录均指本地验收包。请按 BUILD.md 复跑以生成新的逐点证据。

**Windows x64 实拍功能跑通，四个候选均为 review。未验收设备级精度。** 本记录对应 runs/release，证据索引 independent.json。每行单跑在对应模型目录下保存独立日志和运行产物，例 runs/release/eucm.log、runs/release/eucm/{run.json,manifest.csv,detection.csv,readback.png}、runs/release/eucm/eucm/{result.json,solver.json,quality.json,frames.csv,corners.csv,poses.csv,report.html}。每行完整 run_id 为表中前缀加连字符及 model_id。所有误差单位 px。预注册范围见 SCOPE.md。

|编号 / model_id|run_id 前缀|自动初值|拟合帧/点|RMS|留出帧/点|RMS|留出外圈 P95|无效点|停止 / 回读|风险|
|---|---|---|---:|---:|---:|---:|---|---:|---|---|
|R1 pinhole_radtan|17978179110946276-2a043c0fbf|OpenCV RadTan|9/486|0.260409|2/108|0.326397|未测|0|函数容差 / 通过|样本少|
|R2 opencv_fisheye|17978179148830422-91aa5ecf14|OpenCV Fisheye|24/1152|0.299050|5/240|0.206314|未测|0|函数容差 / 通过|仅前向|
|R3 double_sphere|17978179191279795-91aa5ecf14|局部 IPPE 多起点|24/1152|0.299332|5/240|0.206376|未测|0|函数容差 / 通过|参数耦合|
|R4 eucm|17978179236645428-91aa5ecf14|鱼眼射线拟合尺度后 IPPE|24/1152|0.299426|5/240|0.206234|未测|0|函数容差 / 通过|参数耦合|

## 数据和复核

- [OpenCV 样例](https://github.com/opencv/opencv/tree/5.x/samples/data) leftNN.jpg 13 张，640×480，9×6。 [opencv_extra 鱼眼](https://github.com/opencv/opencv_extra/tree/5.x/testdata/cv/cameracalibration/fisheye/calib-3_stereo_from_JY/left) 000–033 共 34 张，1280×800，8×6。逐图 Git blob 标识与 URL 在 scripts/photos.json。检查了原图、SB 板型和内容哈希。仅作本机回归，照片不随运行包分发。opencv_extra 未核实独立照片再分发许可。格长按 30 mm 假设，平移绝对尺度未验收。实际批次及镜头状态不详，按排序和姿态近重复分组，不能确认跨采集独立性。
- scripts/accept_mono.py 从原图禁缓存运行，逐点用独立 Python 公式、CSV 四元数和参数复算 fit/select/holdout，最大坐标差 4.69e−13 px。各模型载入参数校正首张留出图。R1 同点 OpenCV 基线 RMS 0.260408614857，精化后 0.260408614838。R2 拟合观测最大角 61.73°，单调分支采样上限约 89.47°，不外推。R3 ξ −0.2 → −0.213547，α 0.55 → 0.585628。R4 α 0.75 → 0.621281，β 0.7 → 1.084877。形状参数在最终阶段均自由，初末 K 和完整系数见 solver.json。
- R5 同一广角集 all，run_id 17978179279988312-91aa5ecf14。四个模型均收敛，三种广角模型单跑与批跑逐项相同。240 个共同 select 评分点，针孔 / 鱼眼 / DS / EUCM 分别 0.281984 / 0.218791 / 0.218621 / 0.218594。无外圈样本，不推荐模型。拟合覆盖普通 41/60，广角 51/60，留出外圈均 0 个点，未检验后向光线。
- R6 仅参数回读和另一张照片校正通过。第二次独立采集、实物检查、170° / 185° 自有镜头与毫米级测量均 **BLOCKED_REAL_DATA**。Ubuntu、Debug 及全新 Windows 主机未测。Windows 原生缩放 1 与 1.25 测试均通过，1366×768 截图见 screens。1920×1080 客户区在本机受任务栏和边框限制，原生 100% 实际 1920×1061。不能据此确认全部 DPI 组合。
- 复跑按 BUILD.md。阶段记录 logs/T01.log 至 T11.log，logs/ctest.log 汇总。合成报告 logs/T06.log 包含参数绝对/相对差、共同射线误差和有效率，T07.log 含留出结果。无噪拟合最大 3.28e−7、留出最大 2.15e−7，带噪最大 0.20759 与 0.22460。T03 检查坏图、重复、尺寸、错误板、同名替换；T04 少帧；T06 重复姿态、锁定、取消；T09 中断、过期及回读；T10 取消重启、定位、失效、参数对照。单元和界面测试不能证明设备精度。

## 复核和异常诊断

- 先用 Ceres 的逐点导数消去每帧 6 个位姿方向，对内参雅可比按列归一化后做 SVD，以最大奇异值的 1e−8 为局部秩阈值。R1 至 R4 依次为 9/9、8/8、6/6、6/6。此检查只能发现局部退化，不能证明全局唯一或设备稳定。
- 按拟合点误差的中位数加 max(0.05 px, 4.5 × 1.4826 × MAD) 标记，R1 至 R4 分别提示 17、7、6、6 个角点。验收保留全部原始检测点。候选详情见各模型 quality.json 的 outliers、rank 和 leave_group_out。
- 最终修订回归覆盖交叉分组、行列互换、共线观测、纯正视、同名图替换、工程输出被改动、无留出图以及 A 回滚后的重复复核。logs/review-red.log 与 logs/review-split-red.log 保留修复前的失败记录。最终实拍记录以 logs/release-real.log 及 runs/release 为准。复跑使用同一公开数据，只能作为软件回归，不能视为独立重复采集。

## 测量区回归 · 2026-12-21

在同一 Windows Release 版本上运行无选区对照 runs/roi-control 和有选区 runs/roi。两次均从 47 张公开实拍照片冷启动，单跑四个模型后再批跑。按 SCOPE.md 预先约定的中央矩形对照，独立 Python 程序从角点、位姿和内参复算区域统计，误差统计量差值均小于 1e−6 px。分组、全图统计、参数、状态及推荐均与无选区对照一致。批跑未打开留出集。图形界面截图是自由拖选示例，坐标与下表的固定选区不同。

|模型|拟合有效点|选模有效点|留出有效点|留出 RMS (px)|留出 P95 (px)|
|---|---:|---:|---:|---:|---:|
|Pinhole RadTan|395|85|96|0.320509|0.775438|
|OpenCV Fisheye|780|226|212|0.215755|0.434846|
|Double Sphere|780|226|212|0.215911|0.433860|
|EUCM|780|226|212|0.215731|0.434401|

CTest 13 项通过，0 失败，0 跳过。原生 Qt 在 100% 和 125% 缩放下分别通过 3 项。日志见 logs/roi-ctest.log、logs/roi-native*.log、logs/roi-real.log 和 logs/roi-control.log。越界输入返回 2 且不发布输出。使用说明与复跑命令见 USER_GUIDE.md 和 BUILD.md。中央区域的误差不能证明外圈、后向光线或实物精度，四项仍为 review。

## 已知边界

核心只支持棋盘格。未自动判断镜头对焦、裁剪或光学配置。默认矩形、固定 10×6 和奇偶两折。测量区支持单个原图矩形。广角候选要求所有拟合帧 IPPE 定姿成功，再在固定 6 帧上做短迭代，最多 3 个起点参与全量求解。稳定性最多留出三组分别精化。未提供正式设备验收策略、全域可逆证明、协方差、多版本历史浏览及跨工程留出集追踪。导出保留实际来源，未提供 OpenCV FileStorage 适配器。
