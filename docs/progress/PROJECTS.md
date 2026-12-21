# CalibStudio 2.0 工程操作（P01–P04）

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
