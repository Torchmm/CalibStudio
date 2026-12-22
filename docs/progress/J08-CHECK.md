# J08 · 联合结果的独立复核

原生工作台选采集段后点击「验收包」，可导出当前记录或加入独立证据。导出包含原始配置、轨迹、传感器关联和少量带投影的留出图像，注意本地数据权限。原始流仍由原始配置定位。不得将包含实拍图像的包上传到公共仓库。

## 运行与回读

按 J05-REVIEW.md 准备数值测试输入，再按 J06-OBSERVABILITY.md 求解。最小检查配置和命令如下。

```powershell
$cli = "build/win-release/bin/calib_cli.exe"
'{"source":"j04-reg/rig.json"}' | Set-Content build/check.json -Encoding ascii
& $cli lvi-check --input runs/j06-rig --config build/check.json --output runs/j08-review
& $cli lvi-read --input runs/j08-review --config build/j04-reg/rig.json
ctest --preset win-release -L "^J08$" --output-on-failure
```

检查索引 JSON 路径相对自身文件夹。segment 从 0 开始。以下各证据可省略，缺项进入 blockers。桌面使用当前打开的原始配置与段号。

```json
{
  "source":"data/solve.json",
  "segment":0,
  "repeat":"second-run",
  "static_check":"reserved-c03",
  "static_extraction":"reserved-c01",
  "ablations":{"camera":"without-camera","laser":"without-laser","imu":"without-imu"}
}
```

- 实拍声明 source 为 real，并记录 rig_id 和独立 session。复测必须是另一原生单段解，IMU、点云索引、原图指纹不能重复。两次配置 clock_epochs 中的同名设备时钟代号相同时报告时间差，否则为空。laser 指雷达，相机使用实际 ID。
- 静态参考只能用另采的 C01 提取目录与其对应的 C03 检查目录。采集前声明 purpose 为 independent_check，同一 rig_id 与参考相机内参，不同 session。该记录不得用于初始化、调参和训练。核对原图摘要、板厚、整组留出和轮廓。含静态外参初值的任务须单独核实独立性，当前不放行。
- 对同一配置分别只添加 omit 字段，取值 camera、laser、imu。用 lvi 各运行一次，保存到指定目录。检查消融图实际缺少对应残差、其余模态仍在、共同控制量归零。初始化仍使用原始三路，不表示单独运行被保留传感器即可恢复被移除的参数。
- 主记录重新统计有非零导数的共用控制点。静止、慢速、快速按角速率模长 0.05 与 0.4 rad/s 分组，图像按曝光时刻、激光按扫描中点。留出 RMS 以有效点数加权。两路样本各自计分。对每路直接相机另外选时间最接近且相隔不足 250 ms 的双侧留出配对。派生相机没有独立投影得分。
- 输出 joint.json、source.json、report.json 和 view-N 目录。发布前重新读取并逐点复投影，核对点号、时间、原图与结果 PNG 摘要。回读需要一致的原始配置、图像、索引、算法和编码环境。evidence_complete 仅指该段材料齐备，verified、deployable 保持 false。还需独立重复性、真实记录与产品门槛复核。

## 实际执行记录

J08_cli、J05_ui（含验收包）通过。检查了拒绝自身复测、把联合结果当静态参考、伪消融以及图像被改动。另执行四路混合模型和三次等配置完整消融，输出 runs/j08-combined。均为原始流数值回归，不是实拍精度。

|留出角速度段|雷达点数|点面 RMS mm|参考相机角点数|重投影 RMS px|
|---|---:|---:|---:|---:|
|静止|0|未测|0|未测|
|慢速|2349|5.435|579|0.354|
|快速|18690|3.823|2402|0.294|

|关闭残差|相机安装平移变化 mm|激光安装平移变化 mm|留出重投影 RMS px|留出点面 RMS mm|
|---|---:|---:|---:|---:|
|相机|11.800|0.202|5.816|4.113|
|激光|0.921|38.516|0.807|7.396|
|惯性|13.762|13.719|0.348|5.778|

cam1、cam2、cam3 的图像 152 对扫描 s151，front 的图像 135 对 s134。四路回读一致。无足够轮廓对应，轮廓像素 RMS 为 null。当前缺同机实拍、独立静态参考和跨次重复性，E06 保持阻断。
