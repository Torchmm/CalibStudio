# C02 静态雷达与相机外参

沿用 C01-BOARD.md 的原始数据。扩展集最后一处板心位置从第 53 组开始，53–65 整段留出。初版以 54 为起点，检查板心分布发现跨组后废弃旧清单。以下命令从空目录复跑。输入文件和整帧点云不进 Git。

```powershell
python scripts/prepare_ir_board.py --expanded --output build/ir-data/block.json
build/win-release/bin/calib_cli.exe lc-extract --config build/ir-data/block.json --output runs/c01-block
build/win-release/bin/calib_cli.exe lc-solve --input runs/c01-block --output runs/c02-first
ctest --preset win-release --no-tests=error --output-on-failure -L '^C02$'
```

配置顶层可提供 surface.thickness_mm 和 surface.signed_offset_mm。法向单位化并朝向各自传感器，沿相机法向从印刷面到反射面的有符号偏移 h 满足 d_reflect = d_print − h。板材厚度只限制偏移范围。没有测量时厚度保持 null，偏移按同面假设 0 记录。估计偏移的增广线性诊断只用于查错，不回填实测值。若实测外缘可靠，可配置正值 surface.edge_sigma_px。仅在凸包覆盖至少 92%、足够稠密且四边各至少 6 段得到支持时加入局部投影边段约束。

逐姿态等量投票，按角差、平面偏差和中心一致性形成共识。用加权 SVD 估计正旋转和杆臂，条件数大于 50 或无多数共识时拒绝。每姿态最多 1200 个点面因子，共享该姿态权重，使用 Huber 损失。时差字段为空。单元测试使用已知几何覆盖负、零、正偏移、法向翻转、矛盾中心、平行板和错误板厚，理想例限差 0.1° 和 1 mm。仅作为数值回归。

实拍 41 组中得到 28 组候选。17 组求解候选排除 pose032 后使用 16 组，条件数 2.541，18903 个点面因子，代价从 62.474 降至 31.023，T_C_L 平移约 (−0.04133, −0.18382, −0.69672) m。未用手框，未启用未经测量的边缘约束。NumPy 独立复算加权初值和正逆矩阵。pose030 点面均值偏差约 −56 mm，偏移诊断为 −108 ± 40 mm，受板姿态估计和尺寸误差影响，不能当作真实板厚。E04 保留阻断，尚需独立批次、测量尺寸和参考外参。
