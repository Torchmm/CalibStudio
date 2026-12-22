# V2 开发接续

从 1df37b5 开始，开发分支 calibstudio-mono。Windows Release 已验证 P01，未改动原生标定算法。模板与输入数据留在本机。逻辑路径见 repo-map.md。读取 V2 总任务书、tasks.csv、acceptance.csv 和本文件后，复核工作树和测试，继续首个可执行未完成项。剩余编号以 tasks.csv 非 verified 行为准。

## P01

- 基线 ctest --preset win-release --no-tests=error --output-on-failure，13 通过，0 失败，0 跳过。见 build/v2-baseline.log。
- python scripts/accept_mono.py --out runs/v2-p01-real，4 个单跑和 all 均退出 0。独立复算最大误差 4.69e-13 px。见 runs/v2-p01-real/independent.json。R6 缺独立采集和实测尺寸，E01 仍未通过。
- 初始 P01.py 复现旧 CLI 不支持 doctor。设置 VCPKG_ROOT 后 cmake --preset win-release，cmake --build --preset win-release --parallel 1 -- /nr:false。多进程 MSBuild 在沙箱内挂起，改用单进程构建成功。Qt 部署提示缺少翻译目录，应用自身中文界面不依赖该目录。
- ctest --preset win-release -L '^P01$' --no-tests=error --output-on-failure --output-log build/v2-p01.log，3 通过。去掉 -L 和过滤值，日志改为 build/v2-p01-full.log，全量 15 通过，0 失败，0 跳过。未验证 Linux、Debug、实际 ROS 桥和目标硬件。
- build/win-release/bin/calib_cli.exe doctor --json 输出构建能力。核对 win-release.lock.json。桌面可用“工程”菜单查看。
- build/win-release/bin/calib_cli.exe migrate --project old.json --output new-dir 复制到新目录。旧文件逐字节保存在 backup/project.v1.json。项目打开时校验快照，保持 A、历史版本及留出复核记录。原图保留外部引用。旧版“保存”仍输出兼容单目快照，禁止覆盖。
## P02 当前进度

- 工程使用说明见 PROJECTS.md，实拍摘要见 P02-REAL.md。已实现单目快照的事务建库与归档、只读检查、按指纹重连、传递影响预览和损坏缓存重建。SQLite 索引当前单目快照，历史及 A 仍由 project.json 提供。仅迁移目录支持来源检查与打包归档。
- 初测发现合法形状的角点缓存发生偏移后被复用，历史照片缺失时来源检查漏报，归档可能丢失扩展元数据，Windows 深目录下的长路径会导致归档失败。已分别增加校验与回归，采用 SQLite 备份接口保留依赖，实拍照片按清单去重后使用短目录。
- cmake --build --preset win-release --parallel 1 -- /nr:false 构建通过。ctest --preset win-release -L '^P02$' --no-tests=error --output-on-failure --output-log build/v2-p02-check.log 为 3/3。移除过滤选项，全量 17 通过，0 失败，0 跳过，见 build/v2-p02-full.log。追加 SQLite 写进程中断测试后单独复测 P02_cli 为 1/1，见 build/v2-p02-crash.log。该用例用隔离数据库与 SQLite 可写重开触发回滚。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-P02-win64 生成体验包，ZIP 校验、依赖检查、包内 doctor 和离屏启动均通过。ZIP SHA-256 为 013D766ED55033642F8EE03254EB2B4BC6B1B848E3BB19330DB4B3CC086E1540。
- python scripts/accept_mono.py --cli dist/CalibStudio-2.0-P02-win64/calib_cli.exe --out runs/v2-p02-packaged 返回 0。复跑请改用新输出目录。
- P02 保持 implemented。进程中断回滚和人工构造的多级依赖图已有测试，仍需完成 runs 目录中断发布、启动时孤立目录恢复、实际多相机版本切换验证。尚未进行物理断电验证。P03 统一作业服务未开始。
- 下一条命令为 ctest --preset win-release -L '^P02$' --no-tests=error --output-on-failure。继续验证新运行的事务发布和中断恢复，并接入 P03。

## P02 续做

开发基线 4f57115。增加 --save-project、mono --project 和 recover 以及桌面打开时扫描运行记录。迁移后保留快照，重跑写入 runs/<id>。第一次测试旧版 CLI 拒绝 --save-project。单进程构建后 ctest --preset win-release -L '^P02$' --no-tests=error --output-on-failure --output-log build/v2-p02-runs.log，4 通过 0 失败 0 跳过。P02_runs 用真实照片注入索引提交失败，确认旧版本保留、缺图和文件损坏阻断、恢复幂等及归档可读。未测试物理掉电及真实机架换镜头。下一条命令为 ctest --preset win-release -L '^P03$' --no-tests=error --output-on-failure。

## P03 当前接续点

- 3cfe15d 之后新增独立于 Qt 的有界作业队列、单目预检、冻结、进度、错误、取消、重试。CLI 和桌面共享求解服务，桌面按票据 ID 隔离迟到回调。V2 重跑写入独立运行目录，旧快照不被替换。说明见 PROJECTS.md。
- 基线无 P03 标签。旧 CLI 不识别 --dry-run。复核后补测失败结果误报可用、旧工程无索引和旧任务迟到，修复全部候选失败覆盖旧结果的问题。单进程构建命令为 cmake --build --preset win-release --parallel 1 -- /nr:false。
- ctest --preset win-release -L '^P03$' --no-tests=error --output-on-failure --output-log build/v2-p03-check.log，3 通过 0 失败 0 跳过。ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-p03-full.log，19 通过 0 失败 0 跳过。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-P03-win64 和 python scripts/accept_mono.py --cli dist/CalibStudio-2.0-P03-win64/calib_cli.exe --out runs/v2-p03-packaged 成功。构建与打包时 VCPKG_ROOT 指向本机 vcpkg。原图保存在本地，体验包不包含工程数据。复测输出目录另取新名。详情见 P03-REAL.md。
- 单目以外模块、真实机架换档案、硬件掉电、R6 独立实拍、Debug 和 Linux 均无新增通过证据。下一条命令为 ctest --preset win-release -L '^P03$' --no-tests=error --output-on-failure。复核后继续 P04 桌面外壳和导入，P05 坐标与时间库也已具备依赖。尚未完成的编号见 tasks.csv，整机验收见 acceptance.csv。

## P04 桌面外壳和导入

- 982ce92 上复测 P03 通过。旧 CLI 缺少 import，增加 P04_cli 后验证建工程、预检、尺寸隔离和内参独立性。搬迁负例见 build/v2-p04-archive-red.log，修复归档清单和来源校验。Qt 桌面新增四导航、LVI 子页、映射预览和异步提帧。界面检查见 build/win-release/p04-*.png。
- ctest --preset win-release -L '^P04$' --no-tests=error --output-on-failure --output-log build/v2-p04-check.log 为 2/2。去掉过滤条件，全量日志 build/v2-p04-full.log 为 21/21，0 失败、0 跳过。
- 体验包 dist/CalibStudio-2.0-P04-win64.zip，示例 runs/v2-p04-example/lab/project.json。包内 CLI 实拍复算、归档和解压启动见 P04-REAL.md。操作及限制见 PROJECTS.md。
- 下一步复测 P04，按 P05 实现坐标与时间库。时间未知的帧不能由展示时间或帧率生成同步观测。P04 状态为 implemented，实机同步、曝光和多设备换档案仍需后续验收。

## P05 坐标与时间库

- 从 eea51ab 续做。基线 ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-resume-p04.log 为 20 通过、1 失败、0 跳过。T09 在 Windows 重命名时遇到访问拒绝，重复运行第二次复现。持有子文件可复现错误 5，关闭句柄后成功。发布目录现在只对 Windows 临时访问冲突限时重试，保留取消和拒绝覆盖。未确定最初占用进程。加受控占用测试后 -R T09_Roundtrip --repeat until-fail:4 连续通过，见 build/v2-p05-t09-fixed.log。
- P05_cli 在原程序上拒绝 transform，现从 frame_time_cases.json 只读输入并在进程外断言结果。新增 CTest 条件防止增量构建枚举到文件但实际 GTest 执行 0 项。直接运行 build/win-release/bin/mono_tests.exe --gtest_filter=P05.* 确认 6 个数学用例执行并通过。
- cmake --build --preset win-release --parallel 1 -- /nr:false。ctest --preset win-release -L '^P05$' --no-tests=error --output-on-failure --output-log build/v2-p05-final.log 为 3/3。去掉标签筛选，build/v2-p05-full.log 为 24 通过、0 失败、0 跳过。P05 验收仅涵盖几何和时间映射，未估计实机时差，E02–E06 没有新增通过记录。下一项 P06。

## P06 靶标编辑和观测检查

- P05 提交 83ac471 后，旧 CLI 不识别 target。实现模板、五种图案、实际尺寸打印和检测。OpenCV 最低 4.7，需 objdetect 和 features2d。新增测试源时先 cmake --preset win-release，随后 cmake --build --preset win-release --parallel 1 -- /nr:false。
- ctest --preset win-release -L '^P06$' --no-tests=error --output-on-failure --output-log build/v2-p06-final.log 为 3/3，ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-p06-full.log 为 27 通过、0 失败、0 跳过。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-P06-win64。python scripts/accept_mono.py --cli dist/CalibStudio-2.0-P06-win64/calib_cli.exe --out runs/v2-p06-packaged。VCPKG_ROOT 预设到本机 vcpkg，复跑另取新输出目录。发行包及数据边界见 P06-REAL.md。
- 下一条命令 ctest --preset win-release -L '^P06$' --no-tests=error --output-on-failure。继续 M01。现有单目图像没有真实同步标识，不允许按文件名拼成立体对。实拍和硬件缺口见 tasks.csv 与 acceptance.csv。

## M01 同步组与板姿态

- 基线 P06 复测 3/3，见 build/v2-resume-p06.log。先做三种采集配对规则、四模型板姿态数学测试与 CLI，随后接 Qt 复查。原版不识别 rig-groups，新增测试另复现时间跨段的错误诊断，修复后通过。
- cmake --preset win-release 后运行 cmake --build --preset win-release --parallel 1 -- /nr:false。ctest --preset win-release -L '^M01$' --no-tests=error --output-on-failure --output-log build/v2-m01-final.log 通过 4/4。补充重复原图和损坏缓存拒绝测试后，ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-m01-full.log 为 31 通过、0 失败、0 跳过。
- 设置 VCPKG_ROOT 后运行 ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-M01-win64。包内 calib_cli.exe 分别用 scripts/accept_rig.py 和 scripts/accept_mono.py 的 --cli 指定，--out 目录为 runs/v2-m01-packaged 和 runs/v2-m01-mono。复跑用新目录。实拍与限制见 M01-REAL.md。ZIP 解压后限制 PATH，检查启动、依赖、PDF、时钟、实拍检测、组预检均通过。
- 下一条命令 ctest --preset win-release -L '^M01$' --no-tests=error --output-on-failure。接 M02 双目最小闭环。锁定不同内参，求相对位姿初值并联合细化外参与每组板姿态。实拍验收需可核验的配对依据、测量尺寸和基线、能确定物理朝向的板、多姿态拟合与独立留出。公开图集的 inspection 不得转为 fit。

## M02 双目最小闭环

- 从 M01 的 e863443 继续。ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-resume-m01.log -L '^M01$' 为 4 通过、0 失败、0 跳过。新增实拍测试首先复现旧 CLI 不支持 rig-pair。初次 M02_Pair 内有 1 个测试失败，测试夹具缺少靶标类型，修正后 3 个数学用例通过。
- cmake --preset win-release 后运行 cmake --build --preset win-release --parallel 1 -- /nr:false。先构建 calib_cli 和 mono_tests，ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-m02-core.log -L '^M02$' 为 2/2。加入桌面后同命令日志改为 build/v2-m02-final.log，3 通过、0 失败、0 跳过。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-M02-win64。python scripts/accept_rig.py --cli dist/CalibStudio-2.0-M02-win64/calib_cli.exe --pair --out runs/v2-m02-packaged。python scripts/accept_mono.py --cli dist/CalibStudio-2.0-M02-win64/calib_cli.exe --out runs/v2-m02-mono。复跑换新目录。设备证据不足，M02 状态 implemented，E02 blocked。详见 M02-REAL.md。
- ctest --preset win-release --no-tests=error --output-on-failure --output-log build/v2-m02-full.log 为 34 通过、0 失败、0 跳过。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^M02$'。接 M03 共视图初始化，先测试链式连通、断边拒绝与恢复冗余，保留每边证据与初值路径。实际四目采集未提供。

## M03 共视图初始化

- 2b50082 基线 ctest --preset win-release --no-tests=error --output-on-failure -L '^M02$' 为 3/3。旧版拒绝 rig-graph。cmake --preset win-release 后 cmake --build --preset win-release --parallel 1 -- /nr:false。ctest --preset win-release --no-tests=error --output-on-failure -R 'M03_Graph|M02_Pair' 为 2/2，-R M02_real 为 1/1。加入桌面后 -L '^M03$' 为 3 通过、0 失败、0 跳过，见 build/v2-m03-final.log。
- 运行 build/win-release/bin/calib_cli.exe rig-graph --input runs/v2-m02-packaged/prepared --reference right --dataset-review，22 个开发组，10 个留出组，单桥边权重 604.46，0 环。角度、平移偏差中位数为 0.233°、1.444 mm（名义尺度），对应初始化分散度。四相机链、断桥、成环、离群、三机共享观测均属数学测试，四目实拍仍缺。截图 build/win-release/p04-graph.png。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^M03$'，接 M04。

## M04 多目全局平差

- M03 基线 3/3。重新配置并用单进程构建，ctest --preset win-release --no-tests=error --output-on-failure 分别加 -R M04_Bundle、-R M02_real、-L '^M04$'，对应 build/v2-m04-math.log、build/v2-m04-cli.log、build/v2-m04-final.log 为 1/1、1/1、3/3，均无跳过。五机链、混合模型、三机共享、换参考、内参释放与断连拒绝属于数学测试。图集复现用 build/win-release/bin/calib_cli.exe rig-bundle --input runs/v2-m02-packaged/prepared --reference right --dataset-review --output runs/m04-first。22 组、2112 个原始点、RMS 0.432315 px，数据秩 6/6，桌面与 CLI 导出一致。参见 build/win-release/p04-bundle.png。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^M04$'，接 M05。

## M05 双目校正与独立验证

- M04 基线 3/3，重新配置后单进程构建。ctest --preset win-release --no-tests=error --output-on-failure -R M05_Rectify 为 1/1。首次 -R M02_real 在 build/v2-m05-cli.log 为 0/1，提前倒置棋盘点序改变了 right029 的双解收敛。先按检测顺序求解再统一方向，保持阈值，新增两方向评分点数一致断言。-L '^M05$' 为 3 通过、0 失败、0 跳过，见 build/v2-m05-final.log。
- build/win-release/bin/calib_cli.exe rig-check --input runs/v2-m02-packaged/prepared --bundle runs/m04-first --cameras left right --output runs/m05-order。公开图集双向各 480 点，公共视域 470 对，绝对纵向视差 P95 2.19977 px。检查 build/win-release/p04-rectification.png。M05 无四目实拍闭环结论。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^M05$'，接 M06。

## M06 多目交互与归档

- M05 基线 3/3。重新配置、单进程构建通过。ctest --preset win-release --no-tests=error --output-on-failure 分别加 -R M06_Archive、-R M02_real、-L '^M06$' 和不加过滤，分别为 1/1、1/1、3/3、38/38，均 0 失败、0 跳过。日志 build/v2-m06-{math,cli,final,full}.log。检查 build/win-release/p04-scene.png。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-M06-win64。压缩包 SHA-256 为 ef159df47315279de93a1014ca3a4c0f3c40b92c408a49a8bb6d37f10bb55a8a，解压后隔离 PATH 复核 89 项、依赖、离屏启动和换参考导出。实拍命令、数据与验收缺口见 M06-REAL.md，E02 仍缺实测基线、同步和四目采集。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^M06$'。继续 D01。

## D01 通道和时间质检

- M06 基线 3/3，全量 38/38。原程序运行 python tests/cli/D01.py build/win-release/bin/calib_cli.exe 拒绝 --config。重配并单进程构建后 ctest --preset win-release --no-tests=error --output-on-failure -R D01_cli 通过 1/1。真实数据准备与命令见 D01-CHANNELS.md。786430 条时间戳全部核对一致，尚缺真实多设备重启与批量到达样本。
- 设置 $env:D01_REAL=(Resolve-Path runs/d01-tum/request.json).Path 后 ctest --preset win-release --no-tests=error --output-on-failure -L '^D01$' 首测和列宽调整后均 3 通过、0 失败、0 跳过。见 build/v2-d01-{first,final}.log、build/win-release/p04-timing-real.png、runs/d01-real/diagnostics.json。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^D01$'，继续 D02。

## D02 六轴噪声与静止分析

- D01 基线 3/3。旧 CLI 拒绝 allan。重配后修正局部函数命名冲突，单进程构建通过。ctest --preset win-release --no-tests=error --output-on-failure -R 'D02_Allan|D02_cli' 为 2/2，-R D02_ui 为 1/1。实测命令见 D02-NOISE.md，复跑改用 runs/d02-verified。目录含静止片段、单位、斜率范围及原始指纹。补充 D01 重新打开清单与 D02 重算，修改输入指纹时阻止复用。
- $env:D01_REAL=(Resolve-Path runs/d01-tum/request.json).Path，$env:D02_COMPARE=(Resolve-Path runs/d02-verified/noise.json).Path，ctest --preset win-release --no-tests=error --output-on-failure -L '^D0[12]$' 为 7 通过、0 失败、0 跳过。见 build/v2-d02-{first,ui,final}.log 与 build/win-release/p04-noise.png。实测六轴白噪声，缺随机游走主导区。仍需尺度核对和独立动态复采。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-D02-win64。压缩包 91 项，SHA-256 为 1eb1da4737bbaf2bfeba30e3289b85aa7d95da19edc8b1bba6c155b4df18fedc。隔离 PATH 后启动、依赖清单和静止段复算与 CLI 存档一致。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^D02$'，继续 D03。

## D03 点云读取与索引

- D01–D02 基线 7/7，旧 CLI 不支持 cloud-index。重配并构建后 ctest --preset win-release --no-tests=error --output-on-failure -R D03_cli 通过 1/1。首次运行 scripts/accept_cloud.py 在源文件长度断言失败，确认真实压缩流后有 3870 个零字节。加入有界兼容和损坏反例后 -R D03_cli 与 -R D03_ui 各 1/1。补充时间跨度预检并重构建后 -L '^D03$' 为 3 通过、0 失败、0 跳过。见 build/v2-d03-{cli,cli2,ui,final}.log。
- 数据、复核命令与限制见 D03-CLOUD.md。证据 runs/d03-lms/cloud.json、build/win-release/p04-cloud.png。公开点云仅能验证静态场景。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^D03$'，继续 D04。

## D04 离线 ROS 数据桥

- D03 基线 3/3。原程序不支持 bridge-read。单进程构建后 python scripts/accept_bag.py --cli build/win-release/bin/calib_cli.exe --out runs/d04-repeat 验证三种容器各 124 条。ctest --preset win-release --no-tests=error --output-on-failure -L '^D04$' 初测 0/2。SQLite URI 遇沙箱临时路径中的 # 发生截断，复现后将测试录制目录改至 build，加入分片测试。复跑 2 通过、0 失败、0 跳过，见 build/v2-d04-{first,repeat}.log，截图 build/win-release/p04-bag-read.png。
- 另运行 scripts/accept_tum_bag.py 检查官方校正序列 12421 条图像和 IMU 消息。实测命令见 D04-BRIDGE.md 和 runs/d04-tum1/evidence.json。独立设备 ROS 2 和 Livox 实录仍缺。下一条命令 ctest --preset win-release --no-tests=error --output-on-failure -L '^D04$'，继续 D05。

## D05 时差扫描与复核

- D04 桌面包 SHA-256 为 a0db9eae716cf27f6ed97f978981bcf191a37fddeda98baf8ff5a767780fffbd。第二段官方动态录制由 scripts/accept_tum_bag.py 读回 12695 条，见 runs/d04-tum2/evidence.json。
- 配对正负及退化命令行 1/1，见 build/v2-d05-cli.log。实拍初次因角点内缩缺共同样本。原图亚像素后第二段两路留出相关 0.825、0.842 未通过。加入切平面单应筛选，保留原复核门槛，四组均通过独立复算。详情见 D05-LAG.md，证据 runs/d05-{1,2}-{0,1}-plane。第二段留出零偏移略优，不能直接确认为硬件延时。
- 补齐 Qt 测试缺失的声明后，ctest --preset win-release --no-tests=error --output-on-failure -L '^D05$' 为 3 通过、0 失败、0 跳过。见 build/v2-d05-final.log，桌面截图 build/win-release/p04-lag.png。下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests -- /nr:false，继续 D06。

## D06 连续时间公共引擎

- 初次构建 D06_Spline 缺 ImuFactors.hpp。实现后 build/v2-d06-initial.log 通过 1/1，增加自动微分与求解回归后 5 项 GoogleTest 全过。基线 CLI 不识别 trajectory-check。添加后重配 Windows Release 并全量构建，ctest --preset win-release --no-tests=error --output-on-failure -L '^D06$' 为 2 通过、0 失败、0 跳过。见 build/v2-d06-final.log。结点复核命令和指标见 D06-SPLINE.md，数据见 build/d06-knots.json。
- 全量去掉 -L 和过滤值，55 通过、0 失败、0 跳过，见 build/v2-d06-full.log。./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-D06-win64 生成 99 项压缩包，SHA-256 为 f9a00430a04dad3812f5458a1bd78d4b5603f72b6ea1180538b9fb5ad258dafc。隔离 PATH 复测桌面、依赖、点云、桥回读、实拍时差及结点选型，验算与存档一致。下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 V01。

## V01 固定靶运动与旋转初值

- 基线 CLI 未识别 vi-seed，修复 Eigen 显式构造后执行 ctest --preset win-release --no-tests=error --output-on-failure -L '^V01$'，2 通过、0 失败、0 跳过。见 build/v2-v01-first.log。两次双路原图分别经独立脚本复核，证据 runs/v01-{1,2}-{0,1}/independent.json。命令与方向见 V01-HANDEYE.md。
- D06 已发布到 codex/v2-d06，GitHub 7ddfeeb51b7a497f4869aa281c53576b23143a43。下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 V02。

## V02 原生视惯联合优化

- 旧 CLI 不支持 vi-solve。首次自动化失败由本机 Ceres 禁用稀疏后端引起，见 build/v2-v02-first.log。保留 Ceres 流形和自动微分，改用 Eigen 稀疏阻尼求解。数学回归 1/1，见 build/v2-v02-math.log。ctest --preset win-release --no-tests=error --output-on-failure -L '^V02$' 为 2 通过、0 失败、0 跳过，见 build/v2-v02-final.log。
- 真实数据复核命令见 V02-VI.md。证据 runs/v02-{1,2}-{0,1}-first/{vi.json,independent.json}。下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 V03。

## V03 刚性多路视惯

- Windows Release 重新配置后构建 mono_tests、calib_cli、import_ui_tests。V02 与 V03 数学测试 2/2，见 build/v2-v03-math.log。ctest --preset win-release --no-tests=error --output-on-failure -L '^V03$' 为 3 通过、0 失败、0 跳过，见 build/v2-v03-final.log。实拍及桌面命令见 V03-RIG-VI.md。截图 build/win-release/p04-vi.png。两组实拍独立与共享时钟结果 runs/v03-{1,2}-first/independent.json。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 V04。

## V04 Kalibr 交换与对照

- Windows Release 重配构建 mono_tests、calib_cli。四模型回归 1/1，见 build/v2-v04-math.log。ctest --preset win-release --no-tests=error --output-on-failure -L '^V04$' 为 2 通过、0 失败、0 跳过，见 build/v2-v04-final.log。桌面新增对照和交换清单入口，构建 import_ui_tests 后 V03_ui 1/1，见 build/v2-v04-ui.log。
- 真实数据命令见 V04-KALIBR.md。证据 runs/v04-{export,input,external,comp}。只核对已有 Kalibr 独立结果及输入回读。下一条命令 cmake --build --preset win-release --parallel 1 --target calib_cli -- /nr:false，继续 V05。

## V05 视惯复核

- 旧 CLI 不识别 vi-check。重新配置后 Windows Release 命令行 1/1，构建桌面后 ctest --preset win-release --no-tests=error --output-on-failure -L '^V05$' 为 2 通过，见 build/v2-v05-cli.log 和 build/v2-v05-final.log。命令与两次采集证据见 V05-REVIEW.md、build/win-release/p04-vi-review.png。全量去掉 -L 和过滤值，66 通过、0 失败、0 跳过，见 build/v2-v05-full.log。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-V05-win64。压缩包 105 项，SHA-256 为 eccb3d401451bc11fe8f985795ace0fd16c51b6d46dc02789dd300f8a0c1dfa6。隔离 PATH 后复核桌面启动、依赖、时差、结点选型、点云及数据桥、双路视惯独立复核与 Kalibr 对照。下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 C01。

## C01 静态标定板提取

- Windows Release 重配构建 calib_cli、mono_tests、import_ui_tests。ctest --preset win-release --no-tests=error --output-on-failure 分别加 -R '^C01_(Plane|real)$' 和 -R '^C01_ui$'，2/2 和 1/1，见 build/v2-c01-core.log、build/v2-c01-ui.log。核对截图 build/win-release/p04-planes.png。数据与命令见 C01-BOARD.md。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 C02。

## C02 静态平面求解

- Windows Release 构建 calib_cli、mono_tests。原 CLI 不识别 lc-solve，新增后 ctest --preset win-release --no-tests=error --output-on-failure -L '^C02$' 得到 2/2，见 build/v2-c02-final.log。数据 runs/c01-block、runs/c02-first 与命令见 C02-SOLVE.md。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 C03。

## C03 静态投影与留出复核

- Windows Release 构建 calib_cli、mono_tests、import_ui_tests。ctest --preset win-release --no-tests=error --output-on-failure -L '^C03$' 为 3/3，见 build/v2-c03-final.log。命令见 C03-CHECK.md。证据 runs/c03-first、build/win-release/p04-lc.png。全量首轮 73/74，见 build/v2-c03-full.log。M01_ui 的困难帧被 C01 二次搜索改变，已将二次搜索限定为静态雷达相机专用，保持双目旧检测和缓存行为。重建全目标后加 -R '^(M01_ui|C01_real)$' 为 2/2，见 build/v2-c03-fix.log。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-C03.1-win64，108 项，SHA-256 为 2b0aef953046d1d1e182d9c0a707943a2c0d1c94ce0e8fd62c86cfcf718fdf50。隔离 PATH 复验启动、依赖、数据桥、视惯、点云、实拍静态外参和留出报告。使用 C03.1，弃用初版 C03。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 L01。

## L01 扫描运动和轨迹初值

- Windows Release 重配构建 calib_cli、mono_tests。ctest --preset win-release -L '^L01$' --no-tests=error --output-on-failure 为 3/3，见 build/v2-l01-final.log。实拍三段数据与命令见 L01-SCAN.md。第 34 段为初值，其余两段按质量检查降级。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 L02。

## L02 逐点补偿与局部地图

- L01 测试清单全量回归 77/77，无跳过，见 build/v2-l01-full.log。Windows Release 重配构建 mono_tests 和 calib_cli。ctest --preset win-release -L '^L02$' --no-tests=error --output-on-failure 为 2/2，见 build/v2-l02-final.log。命令和实测数据见 L02-DESKEW.md、runs/l02-first。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 L03。

## L03 雷达惯性联合优化

- Windows Release 重配构建 mono_tests 和 calib_cli。ctest --preset win-release -L '^L03$' --no-tests=error --output-on-failure 为 3/3，见 build/v2-l03-final.log。初次单元编译发现测试命名空间未闭合，修复并重跑。初版首尾控制点支撑不足，原数值作废。复算见 L04。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 L04。

## L04 雷达惯性复核

- Windows Release 构建 import_ui_tests、mono_tests 及依赖。修复 L03 时间边界支撑，见 L04-REVIEW.md。首版固定过多控制点导致 11.58 mm 杆臂误差，修复后 1.40 mm。导出前 L04_real 缺表测试失败，补全 CSV 和校验后重跑 ctest --preset win-release --no-tests=error --output-on-failure -L '^L0[34]$' 得到 5/5，见 build/v2-l04-final.log。证据 runs/l04-final-0、build/win-release/p04-li.png。
- ./scripts/package_windows.ps1 -Out dist/CalibStudio-2.0-L04-win64，112 项，SHA-256 为 278044947a56ccf9646d778c7f30072af77a3bed0b4c90c5912e8f6389c9d820。隔离 PATH 复验桌面、依赖、数据桥、视惯、点云、静态标定和雷达惯性报告。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target mono_tests calib_cli -- /nr:false，继续 J01。

## J01 共同初始化

- L04 全量回归 83/84，D04_ui 遇命令行重链接文件占用 WinError 32，链接完成后 ctest --preset win-release -R '^D04_ui$' 复跑 1/1，见 build/v2-l04-full.log 和 build/v2-l04-bridge-replay.log。
- Windows Release 重配构建 calib_cli。前两次重链接遇 LNK1104，旧二进制不认识新命令。重新链接后 ctest --preset win-release --no-tests=error --output-on-failure -L '^J01$' 通过 1/1，见 build/v2-j01-verified.log、runs/j01-run3、J01-ALIGN.md。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target calib_cli -- /nr:false，继续 J02。

## J02 有靶联合求解

- Windows Release 重配构建 calib_cli 和 mono_tests。局部固定平面引起杆臂收敛慢，引入跨扫平面变量后通过原预设门槛，见 J02-JOINT.md、runs/j02-final。ctest --preset win-release --no-tests=error --output-on-failure -L '^J02$' 为 1/1（含三种逐项剔除）。再加 -L '^L0[23]$' 回归 5/5。日志 build/v2-j02-recovery.log 和 build/v2-j02-li-check.log。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target calib_cli -- /nr:false，继续 J03。

## J03 无靶场景

- Windows Release 重配 OpenCV video 并构建 calib_cli、mono_tests。ctest --preset win-release -L '^J03$' --no-tests=error --output-on-failure 首轮 1/2，修复图块误匹配后 2/2。见 build/v2-j03-first.log、build/v2-j03-ncc.log、runs/j03-ncc、J03-NATURAL.md。
- 继续核验同机实录，下一条命令 cmake --build --preset win-release --parallel 1 --target calib_cli -- /nr:false，进入 J04。

## J04 刚性四目与分段时钟

- Windows Release 重配构建 calib_cli。首轮辅助相机角点指针引用了临时副本，改为引用初始化数据中的稳定原始行。ctest --preset win-release -L '^J04$' --no-tests=error --output-on-failure 为 2/2，额外 -R '^J04_rig$' 为 1/1，包含单路掉线。见 build/v2-j04-check.log、build/v2-j04-offline.log、runs/j04-stable 与 runs/j04-combined。
- 下一条命令 cmake --build --preset win-release --parallel 1 --target calib_cli mono_tests -- /nr:false，进入 J05。

## J05 动态投影

- 逐点补偿到曝光时间，按段和相机复核，可导出原始索引与试算差值。算法、CLI、Qt 均完成数值回归，见 J05-REVIEW.md。继续 J06，E06 保留阻断。

## J06 可观测性

- 纯数据与加偏置约束的条件信息谱、弱方向、时差触边、相关性、先验试算、按段重采样及 Qt 复核。公开 Livox 原始扫描 89 扫中 6 扫时序异常，独立裁剪墙面 40/40 阻断。继续 J07。

## J07 外部联合对照

- 固定版本与独立工作区。两份实录准备通过，缺 ROS 1 和 COLMAP，实跑阻断，无外部结果。继续 J08。

## J08 独立联合复核

- 四目原始流求解、同配置三次消融、分速度段留出、双侧留出回放与 Qt 验收包通过数值回归。现场 E06 仍缺，继续 U01 取流录制。

## U01 设备与录制

- USB、RTSP、ROS 1/2 设备桥和分段录制、恢复、预览。TUM VI 回放 12421 条回读一致，实机 E07 未测。继续 U02。

## U02 采集引导

- 在 U01 基础上新增实时提示、选帧和数据集生成。ctest --preset win-release -L '^U0[12]$' -V 通过 5 失败 0 跳过 0。见 build/v2-u02-final.log 和 U02-COACH.md。缺 E07 真机。下一步 python -B tests/cli/U03.py build/win-release/bin/calib_cli.exe runs 验证复核索引。
