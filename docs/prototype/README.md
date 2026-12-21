# CalibStudio 2.0 离线评审原型

在本地 `handoff/CalibStudio_Mono_Codex_v1.0/reference/` 下双击 `CalibStudio_v2.0.html`。推荐使用 Edge 或 Chrome，桌面窗口宽度 1366 像素以上。`CalibStudio_v2.0_gallery.html` 提供 26 张放大预览，两个文件放在同一目录时可从总览跳回工作台。

## 评审路径

- 右上角打开「功能导航」，可按 62 个任务编号定位相关界面，或进入 E01–E10 整机验收矩阵。「V0.5 经典原型」保留旧版入口。
- 单目内参页切换四种模型，点击误差柱定位帧，点击角点查看残差，按住 Shift 在原图上框选区域。保存 A 后更改虚拟针孔视场，在「A/B 对照」点击「A/B 校正分屏」拖动分界线。
- 多目外参页选中共视边，预览停用对可达性和独立环的影响。相机–IMU 页可切换三轴和试选时差。LVI 联合下有雷达–相机、雷达–IMU、三传感器联合和独立验证四个入口。
- 在工程管理中新建空工程，导入本机照片查看预览。保存的原型 JSON 仅保留清单和配置，重开后需重新连接本机图片。刷新前请保存要保留的操作。
- 左右键切换样本，空格播放，F 聚焦，? 打开导航，Esc 关闭弹窗。小屏下横向滚动工具和指标栏。

## 数据边界

单目回放使用已有自动标定记录。针孔使用 13 张普通镜头图片，鱼眼、DS 和 EUCM 共用 34 张广角图片。跨数据集的数字不能直接比较。校正图由浏览器根据参数重映射，编辑或停用样本不会重新运行标定求解器。其他工作台、外部适配、采集、作业和验收展示流程，示例量不用于部署。任务索引表达界面对应关系，不代表研发进度。

## 从本机工作区重新生成

在项目根目录执行以下命令。构建使用 Python 3 标准库，浏览器测试需 Node.js、可解析的 Playwright 模块和 Microsoft Edge。

```powershell
python docs/prototype/build.py
node docs/prototype/test.cjs
python docs/prototype/gallery.py
node docs/prototype/test.cjs --gallery
```

构建需要本地 V2.0 任务书、V0.5 HTML、`data/sample`、`data/wide` 和 `runs/uncertainty/<model>/<model>` 下的实拍标定记录及上一级检测表。测试离线运行并在 `build/proto-test` 生成截图。生成文件内嵌实拍照片或截图，保留在本机。图标授权见 `LUCIDE-LICENSE.txt`。
