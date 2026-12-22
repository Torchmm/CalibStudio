# CalibStudio 2.0 工程操作（P01–P06、M01–M06）

此构建面向已有单目工程，原生求解仍支持针孔、鱼眼、DS、EUCM 四种模型。应用内的「工程」菜单可查看依赖版本、复制迁移、检查来源和归档。原有「打开」支持 V1 单目文件和迁移生成的 V2 project.json。「保存」继续写入新的 V1 单目快照。完整多传感器工作台尚在开发。

## 命令行

在程序目录运行。输出目录须为新目录。

```powershell
./calib_cli.exe doctor --json
./calib_cli.exe migrate --project old.json --output lab
./calib_cli.exe inspect --project lab/project.json --output checks
./calib_cli.exe archive --project lab/project.json --output portable
```

1. migrate 保留原文件，在 lab/backup/project.v1.json 写入字节一致的备份。lab/project.json 保存快照和迁移后的原图引用，lab/index.sqlite 索引当前样本、观测、排除项、结果和引用。未知的拍摄时刻保留为 NULL。迁移不会复制照片。
2. inspect 输出 JSON，指定 --output 时也写入 inspection.json。命令成功表示检查完成。请分别核对 sources_ok（所有引用的文件内容匹配）、snapshot_stale（当前求解的输入是否已改变）、issues（含 current、A、history/N 来源）和 stale_artifacts（当前依赖链中受影响的结果）。检查操作不修改版本。
3. archive 将原图、快照、旧版备份和索引复制到新目录，复制后复核内容。使用 portable/project.json 重新打开。仅对单目迁移目录提供此功能。复制前确认有权处理全部原图并留够磁盘空间。外部运行目录及其他模块的独立文件不包含在内。
4. 原文件遗失、改名或同名替换时，可以给 archive 追加 --reconnect 新的原图目录。仅复制指纹匹配的文件，保留原工程。请选择只包含所需照片的目录，避免大范围递归读取。原工程各帧路径应位于对应原图根目录内，包含上级跳转的路径不支持归档。
5. 只打开可信来源的工程。运行中断后先保留原工程，检查新目录中是否有完整的 project.json、index.sqlite 和 backup，再执行 inspect。未发布的 .partial-* 目录不能视作有效工程。

Windows 构建另外需要 vcpkg 的 sqlite3，Ubuntu 需要 libsqlite3-dev。若要从仓库运行测试，请安装 Python 3。完整实拍复核条件见 ACCEPTANCE.md。

## P03 单目预检与重跑

在桌面导入照片并检测后，点击「工程 → 预检当前模型（自动模式）」查看待估内参数量、标定板姿态自由度、拟合/选模/留出分组及输入指纹。预检不求解，也不打开最终复核集。预检通过只表示输入符合当前工作流的基本要求，不保证姿态可辨识或一定收敛。

在已打开、未改动且尚未最终复核的 V2 自动模式工程中，选择相机模型，点击「工程 → 按 V2 工程快照重跑当前模型」。新结果进入 runs 目录，旧工程快照不变。重新打开工程时仍以原快照为准，日志显示已发布记录和恢复情况。普通“自动标定”保留原来在内存里计算、按需保存的行为。取消后可立即提交新任务，旧作业到达取消检查点后退出，迟到消息不能覆盖新选择。

命令行示例使用实际棋盘的内角点数和格长，以下尺寸仅作示例。工程名和输出目录均使用未占用的路径。

```powershell
./calib_cli.exe mono --images photos --board 9x6 --square-mm 30 --model pinhole_radtan --no-cache --output first --save-project
./calib_cli.exe migrate --project first/project.json --output studio
./calib_cli.exe mono --project studio/project.json --model pinhole_radtan --dry-run
./calib_cli.exe mono --project studio/project.json --model pinhole_radtan
./calib_cli.exe recover --project studio/project.json
```

- --save-project 在原来的导出目录内额外写入可迁移的单目快照。--project 使用冻结的原始观测及标定设置，检查原图内容后重新求解。也可选择 all。已使用最终复核的快照不接受此操作。
- --dry-run 不发布结果。工程模式按行输出 JSON 事件，最后一条返回运行目录和状态。输入错误返回 2，全部模型求解失败返回 4，取消返回 6，运行发布或索引写入错误返回 7。原图片目录模式沿用旧版退出码。
- runs/<id> 包含请求、环境、原图清单、分组、迭代日志、验证记录、报告和校验文件。每个模型的详细结果位于同名子目录。求解失败会保留诊断文件，没有可用模型时不会把失败记录计入可用结果。
- 正式目录改名完成但索引未提交时，可重新打开工程或运行 recover。该命令仅补录完整、符合当前输入的目录。请分别检查 recovered、available、failed、incomplete 和 invalid。不完整目录保留用于排查。归档只复制已提交的运行记录，请先检查恢复报告。

## P04 桌面导入

1. 启动 CalibStudio.exe，点「导入数据」或拖入本地文件和文件夹。可以在同一批中添加照片、短视频和已有内参。已保存的工程从「打开」进入，也可运行 `CalibStudio.exe --project lab/project.json`。
2. 检查文件后选择通道行，查看首、中、末样本。双击通道、序列号和安装位可以修改。模板保存在本机，按来源路径、通道建议、类型和尺寸匹配。下表列出每个文件的读取状态，悬停查看原路径和跳过原因。相同内容的照片仅计一次。
3. 选单目通道和分辨率，确认棋盘内角点和实际方格边长。例图 data/sample 使用 9 × 6，data/wide 使用 8 × 6。回归使用 30 mm 假设。实测时请填写真实值。采集类型和批次用于记录来源，不能证明多路同步。
4. 确认后后台检测角点并替换当前工作区，请先另存仍需保留的工程。取消保留旧工作区。仅导入已有内参会追加到档案列表。选择「内参档案」核对通道、尺寸、安装位及镜头状态后，可将参数填入辅助模式的初始列。自动标定不会将档案当作求解结果。多目、相机–IMU 和 LVI 入口可查看清单、输入要求和异常，求解尚未接入。
5. 「保存」写独立单目快照。通过「工程 → 复制迁移旧工程」生成带 SQLite 索引的版本，使用「归档」复制原图及已接受的清单文件。移动项目请保留完整目录。归档也保留原始备份，分享前检查路径及拍摄内容。

支持 JPG、JPEG、PNG、BMP、WebP，支持 CalibStudio schema_version 1 结果 JSON 和 OpenCV FileStorage YAML。后者要求 image_width、image_height、camera_matrix、distortion_coefficients、distortion_model。支持 plumb_bob 五项和 equidistant 四项。未知格式在检查表给出原因。

视频可选安装 FFmpeg 和 ffprobe 并加入 PATH。体验包不含这两个工具。每段最多 2000 帧、20 亿像素，超过时请先截取短片。保留视频及解码帧的指纹、序号、展示时间和时间基，未知曝光和触发时刻留空。确认后提帧目录保留在本机应用数据目录的 video 下，归档前请勿清理。数据包读取、IMU 和点云导入另有开发阶段。

### 命令行建工程

将以下内容存为源码根目录的 import.json。输入路径相对于该配置，输出必须使用新目录。命令行导入照片和已有参数，视频请用桌面提帧。

```json
{
  "paths": ["data/sample", "data/wide"],
  "mapping": {"cam0": "front"},
  "active_channel": "front",
  "size": [640, 480],
  "board": {"type": "checkerboard", "inner_cols": 9, "inner_rows": 6, "square_mm": 30}
}
```

```powershell
./calib_cli.exe import --config import.json --project lab/project.json --dry-run
./calib_cli.exe import --config import.json --project lab/project.json
./calib_cli.exe inspect --project lab/project.json
./calib_cli.exe mono --project lab/project.json --model pinhole_radtan --dry-run
```

检查阶段不写工程。images 表示选中张数，skipped 为有问题的文件数。其他通道或尺寸仍可在数据清单查看，不混入这次单目求解。

## P05 坐标与时钟换算

在「工程 → 坐标与时钟换算」打开 transform.example.json，可改选参考坐标系、复制或导出派生结果。也可执行 `calib_cli transform --config transform.example.json`。示例是数学测试输入。此工具只处理给定变换和已知时差，不能从中估计外参、验证同步或证明装机精度。它不会写入标定工程。

- transforms 中的 to、from_id 明确目标和来源。matrix 为 4 × 4 行主序矩阵，左乘列向量。也可用 xyzw 四元数和 translation 三元组代替矩阵。unit 支持 m、cm、mm，输出单位 m。points 中 xyz_m 始终为米。相机光学坐标为右、下、前，请先按驱动实际轴定义录入变换。图不连通、环不一致、非单位四元数与反射矩阵会报错。
- 时刻和时差使用有符号十进制字符串，单位 ns。clock_ref 是参考 IMU。clocks 按 clock 与 segment 区分，anchor_ns 为漂移基准，source 和 uncertainty_ns 记录依据与不确定度。first_ns、last_ns 可限制原始输入范围。粗对时 epoch_offset_ns、驱动补偿 driver_ns 默认为零，residual_ns 为额外修正。参考钟各修正必须为零。
- 样本保留 raw_ns、trigger_ns、driver_stamp_ns 和 host_ns。禁止用主机接收时或视频展示时替代设备采集时。已做驱动补偿时同时输入原始和驱动时刻，并核对两者之差。total_ns 相对原始时刻，downstream_ns 相对已提供的驱动时刻，二者不能叠加。已转换到参考钟的样本标记 compensated 后禁止再次输入。
- meaning 取 instant、start、mid、end。曝光开始和结束需要 exposure_ns，按半时长加或减至中点，半纳秒向远离零取整。已经做过中点修正时使用 mid 和 midpoint_applied。漂移先按窗口验证，只有 drift_verified 为真才允许非零 drift_ppm，分辨率 0.001 ppm，范围 ±10000 ppm。参考时刻等于原始时刻加中点修正、粗对时、驱动补偿、剩余时差和基于中点的漂移量。逆换算仅接受唯一且精确的目标时钟整数刻度。
- 采集重启、原始时刻回跳或触发重新编号需分段。不同设备分别定义时钟，这一版不自动共享修正。point_times 中 scan_ns 加有符号 offset_ns 得到同一设备时钟的点时刻。

## P06 靶标编辑、检测与打印

从「工程 → 靶标编辑、检测与打印」进入。可打开 target.example.json 生成 AprilGrid，或者打开 checkerboard.example.json 检测原有 data/sample 照片。「检测当前图像」使用进入编辑器时选中的单目图像，亦可另选文件。编辑器对当前照片单独检查，不修改工程的棋盘角点和标定模型。模板和打印文件须写到新路径。

|类型|行列定义|feature_mm|附加参数|
|---|---|---|---|
|checkerboard|内角点|格长|无|
|aprilgrid|标签|黑框外边长|36h11、25h9 或 16h5，起始 ID 与净间隙|
|charuco|方格|格长|4x4_250 或 5x5_1000，起始 ID 与码边长 marker_mm|
|circles|圆心|相邻中心距|圆直径 marker_mm|
|asymmetric_circles|圆心|相邻行距，同一行中心距为其两倍|圆直径 marker_mm|

坐标从图案左上起算，向右为 X 正向，向下为 Y 正向。圆点板从第一个圆心起算。白边不计入点坐标。AprilGrid 标签按行递增，角点顺序为标签自身左上、右上、右下、左下。净间隙 gap_mm 与 gap_ratio 二选一，后者在读入时乘黑框边长，保存统一为 mm。所有模板只接受连续 ID。

打印选择「实际尺寸 PDF」，打印机设置 100% 且关闭自动适应页面。检查纸张能容纳整页。用量具核对 50 mm 比例尺，并在 X、Y 两向跨多个特征测量后取单位长度。若各向缩放明显不一致，请重新印制。输入实测特征长度 measured_feature_mm 和 measurement_source 以修正观测点坐标。板厚 thickness_mm 与相对于板参考面的有符号图案面偏置 face_offset_mm 单独填写，不随打印比例缩放。

```powershell
./CalibStudio.exe --print-target target.example.json board.pdf
./calib_cli.exe target --config target.example.json --output layout
./calib_cli.exe target --config checkerboard.example.json --output check --image left01.jpg
```

layout.json 记录标称图案范围（含白边）。board.png 是无编号底图，numbered.png 是编号示意图。输入照片时还会生成 overlay.png 和 observation.json，其中含每点原始像素、板坐标（米）、图像与模板指纹、占图比例、平面单应残差以及未通过原因。命令执行成功只表示已生成检查报告，请核对 detected、reason 与 usable_for_rig。无编号图案的点序缺少独立方向证据，不能直接进入外参。编码板也必须核对方向、几何一致性与实测尺寸。单应残差仅作筛查，强畸变镜头可能需要模型相关的后续复核。

## 多目外参 → 同步组与板姿态

先打开采集清单并预检。随包的 rig.example.json 只用于演示触发记录的配对检查，结果应为一组、B2 缺少同组帧。它不含照片或内参，不能求姿态。生成完整实拍清单的方法见下方。检测时输入尚不存在的目录名。再次打开采集清单时可勾选复用上次观测。选择“打开已有结果”并定位到 rig.json 可直接复查，切换组和两路相机，在原图上滚轮缩放、双击复位。橙色行表示缺少视图或未选出姿态。

在源码根目录运行以下命令。第一次下载需要联网，输出目录每次换新。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
python scripts/fetch_photos.py
python scripts/accept_rig.py --cli $cli --out runs/rig-review
& $cli rig-groups --config runs/rig-review/input.json --dry-run
& $cli rig-groups --config runs/rig-review/input.json --output runs/new-pass --reuse runs/rig-review/prepared
```

### 清单字段

- schema_version 为 2。sensors 列出至少两路不同的相机 ID。每个 frames 项提供字符串 sensor_id、frame_id、session、segment 和 split。单路 frame_id 唯一，同组必须同会话、同段、同 split。支持 fit、select、holdout 与 inspection。跨段不能拼组，不能由排序或文件名推断时间。
- association 选择一种证据。trigger 要求逐帧 trigger_id 字符串，stationary 要求 pose_id 字符串及 stationary 为 true。相同键下同路多帧将列为冲突。三路及以上允许按明确的键组成缺席部分相机的组。
- time 要求顶层 clock_ref、实测像素速度上界 max_motion_px_s 和像移预算 allowed_shift_px。逐帧 reference_ns 是映射到该参考时钟的十进制整数字符串，time_source 必须为 corrected。窗口取 floor(1e9 × 允许像移 / 速度上界) 纳秒。时间模式要求所有列出的相机到齐，按严格单调顺序先最大化组数，再最小化各组跨度之和。全局并列保留候选，不自动选帧。单个时间连通区超过 4096 个有效组合会停止，请核实速度、缩小预算或按真实采集段拆分。
- dataset_pair 只供检查有公开配对依据的图集，提供 pair_source 和逐帧 pair_id。不能证明曝光同步，不可用于拟合。
- 预检只检查配对元数据。求姿态还需顶层 target（P06 模板）、profiles 和逐帧 path，可用 sha256 锁定每张原图。profiles 以相机 ID 为键，每项给出单目 result.json 的 path、对应 run_id 作为 profile_id，以及文件字节的 sha256。输入路径相对清单，结果中的观测路径相对 rig.json。禁止同一照片重复进入清单。
- 输出 rig.json 保存清单、内参快照、组、未配原因、原始像素、米制板点、候选矩阵与误差。复用时检查结果校验和、图片、模板、内参、相机与算法版本，跨组投票重新计算。未知时间用 null 表示。普通棋盘只给局部网格姿态。已选姿态数包含局部解，可拟合组还需要可靠配对及至少两路方向与实测尺寸均确认的 fit 观测。M01 的 rig.json 是 M02 的输入，尚不包含相机间外参。

## 多目外参 → 同步组与板姿态 → 双目求解与导出

### 自有采集

1. 先分别用单目工作台或 CLI 标定两路内参，保存各自的 result.json。把路径、run_id 和 SHA-256 按上一节写入 profiles。内参独立估计，可选择不同投影模型。留出图像不得用于训练内参或挑选参数。自有清单需自行核对内参采集来源。
2. 使用可靠的触发号、停稳姿态号或修正时间配对。清单仅列两台相机。使用已测量、方向已确认的编码板，在 target 中记录 measured_feature_mm 与 measurement_source。准备姿态有变化的 fit 组，另外预留 holdout 组。至少 3 个通过筛查的拟合组，两个方向都必须有可评分的留出组。这是运行条件，设备验收还需要足够的姿态覆盖和基线复测。
3. 在“同步组与板姿态”中检测并求姿态，或打开已有 rig.json。进入“双目求解与导出”，可输入独立测得的相机光心间距（毫米），点击“联合求解”。缺少实测值时保留空值。基线差按估计值减实测值计算，复测值不参与优化。
4. 点留出组查看目标图像，绿色圆圈标示原始观测，橙色线段表示从观测到预测的偏差，显示长度放大 10 倍。交换方向会改用另一路的源图姿态重新展示该方向的评分。点击“导出双向结果”并填写新目录名。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli rig-groups --config my-rig.json --output runs/observed
& $cli rig-pair --input runs/observed --output runs/pair
# 另有实测基线时，将测量值存入 $measuredMm 后执行
& $cli rig-pair --input runs/observed --output runs/compared --baseline-mm $measuredMm
```

pair.json 保存 profile 快照、标定板、同步方式、输入摘要、初始化权重、排除原因、逐组板姿态、稳健代价与基线。directions 中的 4×4 matrix 左乘 from 坐标系下的齐次列向量得到 to 坐标，平移以米计。boards 中的矩阵将板坐标变换到第一台相机。per_group 包含源图姿态和目标图的预测、观测像素。预测只使用源相机解出的姿态。目标相机只贡献评分点，其板姿态不参与该方向的预测。输出拒绝覆盖，发布前回读检查两方向互逆。

### 公开配对图的算法复现

在源码根目录另开新实验。下列脚本重新训练两路内参，保留最后 10 对作双向预测，生成可直接在桌面打开的 runs/pair-review/prepared/rig.json 和命令行结果 runs/pair-review/pair/pair.json。

```powershell
python scripts/fetch_photos.py
python scripts/accept_rig.py --cli build/win-release/bin/calib_cli.exe --pair --out runs/pair-review
build/win-release/bin/calib_cli.exe rig-pair --input runs/pair-review/prepared --output runs/pair-replay --dataset-review
```

图集复现只接受 dataset_pair 的 inspection 帧。两路在同一组内必须使用相同的 review_partition，分别为 development 与 evaluation。仅支持两台相机大致同向且行方向近水平的完整非方形棋盘，每张图独立统一列递增方向。不能沿用 M01 使用全部图像训练内参的旧清单。输出带有 dataset_review 和 nominal_scale_sync_unknown 标记，禁止输入实测基线作比较。

## 多目外参 → 同步组与板姿态 → 共视图

在已有姿态结果中打开共视图，点击节点改变参考相机，点击边查看初值、逐组权重与筛查结果。橙色桥边被忽略会使初始化路径断开。矩阵为米制，边从 from 变换到 to，节点矩阵从各相机变换到参考相机。参考不可达的矩阵为 null。初值采用最大权生成森林，权重综合有效点数、像素 RMS、保留比例与变换离散度。独立环计数描述图拓扑，多路同见一板产生的环不构成独立采集证据。

```powershell
& $cli rig-graph --input runs/observed --reference cam0
& $cli rig-graph --input runs/observed --reference cam0 --ignore cam0 cam1
& $cli rig-graph --input runs/pair-review/prepared --reference right --dataset-review
```

--ignore 只忽略成对初值边。--remove 后跟 rig.json 中 observations 的零起始索引，仅移除指定拟合观测，受影响的共视边与组会重算。两种选项均可重复。原始文件保持不变。

## 共视图 → 全局平差

在共视图切换参考、检查连通性后点击全局平差。每个有效同步组只优化一个板姿态。同一原始点参与一次，保留每点残差与来源。默认内参锁定。需要释放指定参数时载入 JSON，例如 `{"cam0":{"fx":{"sigma":1.2,"source":"独立标定批次编号"}}}`。均值取对应档案中的参数，标准差必须来自独立测量，焦距与主点以像素计。示例值不能直接当成测量证据。命令行为 `calib_cli rig-bundle --input runs/observed --reference cam0 --output runs/adjusted`，可附加 --priors 文件名和共视图选项。

bundle.json 中 poses 将相机坐标变换到参考坐标，boards 将板坐标变换到参考坐标。弱方向使用参考系到各相机的角轴和平移参数。按组消除板姿态，用尺度归一化后的信息矩阵报告秩与最弱特征向量。分别输出仅数据和含先验的结果。此处的局部线性分析不能替代独立实测。

## 全局平差 → 双目校正与复核

选择有重叠视域的两路，运行复核。点击留出帧，放大查看水平线对齐。可导出未绘线的左右校正图、两幅有效区域掩膜、交集掩膜和 checks.json。命令为 `calib_cli rig-check --input runs/observed --bundle runs/adjusted --cameras cam0 cam1 --output runs/checks`。正式数据可加 --baseline-mm 实测值。输入快照必须与平差一致。预测报告用源图与最终内参重新求板姿态。目标图只评分。没有观测的分位数为 null。

虚拟相机采用相同焦距、主点和水平基线，视差为左 u 减右 u，Q 生成校正左相机坐标系下的米制坐标。以较小宽高和水平 90° 构造完整输出，交集比例以虚拟图像为分母。基线与光轴近似平行、光轴相反或有效交集小于 5% 时停止校正，仍提供机架变换。每个基本环的 disjoint_groups 表示各边是否使用互不重叠的同步组，不能据此断定采集物理独立。

## 机架复查、重开与导出

共视图中双击边表或选中后点击查看共视原图。可切换帧查看同组各相机拍摄的图像。在“启停观测”中选定一帧，先看相关相机、有效组、有效边、连通分量和显式停用的像素数量变化，再停用或恢复。点击“撤销上次修改”可回到此前的边与观测选择。有效组只剩一台相机时整组不再进入联合优化。关闭前导出平差结果以保留本次求解状态。

保存平差时请一起保留 prepared 目录、原图和结果目录中的 bundle.json、bundle.sha256。重新打开同一 rig.json，选择原始参考相机，点击“全局平差 → 重开”，恢复内参释放设置、停用项和求解结果。校验旧快照、内参版本和结果指纹。重新计算时保留此前选择。M04 开发期无校验文件的临时结果请从原有观测重新平差。

“机架与导出”可旋转、缩放三维机架，显示真实估计的光心和光轴。切换参考只改变表示，保留原优化的线性化参考。选择两台相机，可复制相对矩阵或保存 transforms.json。poses 是到新参考的矩阵，pair.matrix 把 from 坐标变换到 to 坐标，pair.inverse 为反向。direct_support 为 false 时依赖共视路径。单位米，图集复现仅代表名义尺度。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
python scripts/accept_rig.py --cli $cli --pair --out runs/new-review
& $cli rig-export --input runs/new-review/prepared --bundle runs/new-review/bundle-right --reference left --cameras left right --output runs/new-transforms
```

上述复跑同时验证共视图、换参考、双向预测、校正图导出及结果指纹。实机使用时需单独核实时间语义、实测打印尺度、实体基线、独立留出和复测。
