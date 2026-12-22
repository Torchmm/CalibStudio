# C03 静态雷达与相机投影复核

按 C01-BOARD.md 和 C02-SOLVE.md 准备实拍输入。加载求解时的提取记录和已冻结变换。若希望一次跑完，也可以用 lc 命令从原始配置直接生成复核目录。

```powershell
build/win-release/bin/calib_cli.exe lc-check --input runs/c01-block --solution runs/c02-first --output runs/c03-first
build/win-release/bin/calib_cli.exe lc --config build/ir-data/block.json --output runs/c03-from-raw
ctest --preset win-release --no-tests=error --output-on-failure -L '^C03$'
```

雷达页进入“静态外参”。打开原始配置或“靶标提取”保存的 lc.json，选择新目录求解并复核。打开复核目录内的 lc.json 可重读，选择姿态查看原分辨率投影，切换 T_C_L 与 T_L_C。橙色表示可见板面点，紫色是图像端按名义尺寸计算的板边，青绿色表示其余可见点。人工选板或裁剪会标记辅助来源。静态时差为空。输出的投影图含原始场景，仅供本地复核。

对整帧原始点做模型有效域和边界检查，每像素保留射线距离最近点。DS、EUCM 在有效域内可保留负 Z。以板面点在雷达板平面凸包 12 mm 内的外缘为测量轮廓，计算其可见投影至图像端分段投影板边的最短像素距离。无共视则不报分数。每行结果见 planes.csv，报告、图像和 CSV 通过摘要校验。汇总按可见点计权。

|实拍开发复核|姿态数|可见板面点|点面 RMS mm|轮廓样本|中位数 px|P95 px|
|---|---:|---:|---:|---:|---:|---:|
|求解|16|105291|19.882|2239|2.800|13.017|
|留出|11|91180|30.924|1565|9.519|23.089|

pose032 被求解器剔除，仍保留诊断。53–65 连续留出组中 063、065 未检测到靶标。其余姿态全部计分，包括点面 RMS 最高的 064（67.917 mm）。tests/cli/C03.py 直接读二进制 PCD，用 OpenCV fisheye 与 NumPy 独立筛选可见点，复算留出 RMS 为 30.924147265672193 mm。四模型、遮挡与无效域还另有数值回归。实拍只覆盖鱼眼。板厚、印刷尺寸、扫描停稳及同步未实测，外缘由名义尺寸推算。该批原始帧曾用于开发诊断，缺另一批独立外参参考。E04 未放行。
