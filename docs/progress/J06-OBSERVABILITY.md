# J06 · 外参与时差的可观测性

新版本运行 lvi 后，在联合工作台按采集段打开「可观测性」。旧结果需要重算，消融结果不用于通过判定。以下命令基于 J05-REVIEW.md 的原始输入。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
& $cli scene-check --config build/j04-reg/rig.json
& $cli lvi --config build/j04-reg/rig.json --output runs/j06-rig
& $cli lvi-info --input runs/j06-rig
'{"R_I_L.x":0.00001}' | Set-Content prior.json -Encoding ascii
& $cli lvi-info --input runs/j06-rig --config prior.json
ctest --preset win-release -L "^J06$" --output-on-failure
```

## 计算与边界

- 保持最终对应和稳健损失。在控制点切空间分别计算纯观测、加偏置随机游走两组雅可比。固定靶定义世界系，自然场景固定参考控制位姿。锁定的时差、内参、机架几何和边界填充控制点单列。自由变量含可优化的共享平面、路标、轨迹、重力及偏置。局部固定面片仍是条件量。
- 消元使用对角均衡后的稀疏 LDLT。主元不超过 1e-11 时改用带列主元的稀疏 QR。秩不足时在法方程值域内求解，不直接求逆或引入正则化伪约束。旋转 1° 对应 Ceres 四元数半角 π/360，平移 0.01 m，时间 0.001 s。阈值取 1e-6 和最大特征值乘 1e-6 的较大者。保存归一化矩阵、特征值、弱方向和尺度。
- 满秩才计算条件相关性。绝对相关系数达到 0.98、零空间、时差距边界小于 0.01 ms 或先验在最依赖方向的信息占比达到 90% 均提示复核。报告不以零方差表达不可观方向。可选 prior.json 为额外独立先验的标准差，单位分别为度、毫米、毫秒，键必须对应 parameters 中的自由量。只对保存的局部信息做灵敏度试算，绝不覆盖原始解。
- 运动检测使用体角速度和世界系速度，法向用训练扫描。单轴恒速、低旋转、匀速直走、长廊、平行墙面各有原因和补采动作。scene-check 可在求解前运行，按单扫雷达坐标分析几何与未校偏的陀螺。0.25、0.4、0.65 m 网格中只取有最多有效面片的一级，至少 20 个面片。不得将单扫轴当作世界系轴。不能从未配准的单扫推断直行速度。
- 多段配置先保存各段独立拟合值，再共用安装参数。按整段有放回抽样 1000 次，统计均值百分位区间。时间按实际时钟 epoch 分组，仅一段返回 null。少量样本、采集段独立性未确认、混合运动和固定关联均限制解释，不能作为产品精度证书。

## 回归与真实负例

四目数值回归单段 7248 个点面因子，1620 组惯性采样，消除 1322 个干扰自由度，数据秩 15/15，含随机游走秩 15/15。最大先验占比 81.65%。强先验试算检出依赖，原解回读不变。单元测试还覆盖奇异干扰矩阵和仅在加先验后满秩的例子。J02 消融、J03 自然特征、J04 多段、J05 Qt 交互均已重跑。

[公开实录 flatwall_06.bag](https://zenodo.org/records/7641866) 的 MD5 为 a5f36b4171313b2bc92b47109ff9db33。ROS 1 Livox 传感器，陀螺 rad/s，加计 g，逐点 offset_time 单位 ns。仅用于退化与输入失效检查。转换映射及重跑方式如下。

```powershell
'{"topics":{"/livox/imu":{"id":"imu"},"/livox/lidar":{"id":"avia","state":"raw","duration_ns":100000000}}}' | Set-Content flat-map.json -Encoding ascii
python bridges/bag.py convert --input build/flatwall_06.bag --config flat-map.json --output runs/j06-flat
python -B scripts/check_flatwall.py $cli runs/j06-flat runs/j06-real-ms
```

全流 1801 个惯性样本和 89 扫，15 扫单法向，19 扫缺第三方向。6 扫发射时序异常，动态求解拒绝。独立压力用例对前 40 扫逐扫用固定种子选主平面，保留 25 mm 内原始返回和原索引，不生成点。固定 0.65 m 时只有 13 扫检出单平面，其余缺足够的面片。按采样密度选尺度后 40/40 检出，仍有 2 扫时序异常。全流与裁剪报告分开保存，无相机同机流、无外参、无精度通过结论。
