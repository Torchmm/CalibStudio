# J04 刚性机架与多段联合求解

沿用 [J02](J02-JOINT.md) 的 lvi 命令。顶层 camera 为机架参考相机，rig.reference 为标识，rig.members 是其余相机，每项含 id、T_R_C、clock。输入 camera 时用实际配置和同板原图建因子。每路使用自己的模型、内参及时间表。可选 profile_digest 锁定参数版本。缺少图像的成员只派生空间关系，独立时钟输出 null。clock 为 independent 或 shared，后者要求非空 clock_evidence。没有共用触发证据时禁止填 shared。掉线整路从该成员移除 camera，保留安装与时钟信息。无靶模式目前支持参考相机参与、其他相机派生，全路直接方案使用固定板。

结果 cameras 逐路记录 direct、source、T_I_C、T_C_I、T_C_L、时间、有效角点和独立复核。固定机架满足 T_I_Ci = T_I_R T_R_Ci。共同触发实际共用一个优化参数，独立时钟从对应图像的运动序列和 IMU 初始化。缺训练支撑或时间不可辨识时保留原因。弱复核不标 usable。

## 跨采集段

```json
{
  "mode": "sessions",
  "rig_id": "unit-A",
  "sessions": [
    {"config":"a/config.json","rig_id":"unit-A","camera_epoch":"boot1","laser_epoch":"pps"},
    {"config":"b/config.json","rig_id":"unit-A","camera_epoch":"boot2","laser_epoch":"pps"}
  ]
}
```

每个 config 文件为独立 J02 或 J03 输入，包含唯一 session 名称，路径相对于该文件。支持 2 至 8 段，安装 ID、参考内参、锁定机架几何一致。拒绝重复输入、拆装和冲突时钟约束。不同相机或雷达时钟段给不同 epoch，独立成员默认分段，可按 member_epochs 的相机 ID 指定时钟来源。请勿在设备重启后沿用旧 epoch。

每段各自初始化、更新地图和筛选观测，末次固定对应后在一个 Ceres 问题中汇集全部原始残差，共用安装和同源时钟，轨迹、平面、偏置和重力按段独立。再回写各段，重新关联并评分。global_fit 报告统一代价和参数分组。各段 information 来自各自的局部问题，不能作为合并后置信区间。

## 回归

tests/cli/J04.py 渲染四种模型的原始图像，逐路检测和求解。runs/j04-stable 参考针孔、鱼眼、双球、EUCM 的独立复核 RMS 为 0.307、0.426、0.377、0.367 px。三路共享估计 −7.983 ms，双球独立估计 6.015 ms。另测掉线与仅参考参与，缺少触发证据时拒绝。

tests/cli/J04Sessions.py 用 8 秒及 7 秒数值序列测试分段时钟和重启。runs/j04-combined 的 15408 个残差块合并优化后代价 21244.66 → 21157.84。相机偏移 −8.012 和 5.977 ms，激光共用 10.997 ms。两路结果的安装完全一致。这两段使用重叠的运动函数，不能作为独立实拍证据。E06 真实四目及跨次采集未验收。
