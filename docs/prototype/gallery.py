"""Collect the browser review screenshots into a portable, offline contact sheet."""
from base64 import b64encode
from pathlib import Path

root = Path(__file__).resolve().parents[2]
out = root / 'handoff/CalibStudio_Mono_Codex_v1.0/reference/CalibStudio_v2.0_gallery.html'
groups = {
    '工作台': [('mono','单目内参'),('rig','多目外参'),('vi','相机–IMU'),('lc','雷达–相机'),('li','雷达–IMU'),('joint','三传感器联合'),('verify','独立验证')],
    '实拍回放': [('mono4','原图与校正'),('mono5','空间覆盖'),('mono6','标定板位姿'),('mono7','径向误差')],
    '工程与采集': [('help','功能导航'),('project','工程管理'),('device','设备与通道'),('target','标定板编辑器'),('import','导入数据'),('capture','在线采集'),('time','时间质检'),('allan','IMU 噪声')],
    '复核与交付': [('trust','可信度'),('history','版本与依赖'),('batch','批量作业'),('bridge','外部对照'),('report','报告中心'),('export','导出向导'),('release','整机验收')]
}
page = """<!doctype html><html lang="zh-CN"><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CalibStudio 2.0 · 界面总览</title>
<style>
*{box-sizing:border-box}body{background:#080f17;color:#e7f0fc;margin:auto;max-width:1800px;font:15px "Microsoft Yahei",sans-serif;padding:0 4vw 50px}header{position:sticky;top:0;display:flex;align-items:center;flex-wrap:wrap;gap:16px;background:#080f17ee;padding:20px 0;border-bottom:1px solid #284057}b{font-size:19px;margin-right:auto}a{color:#55e2ca;text-decoration:none}header a:last-child{color:#081c1a;background:#44dcc1;border-radius:6px;padding:9px 16px}p{color:#99adc3}h2{scroll-margin-top:135px;margin:35px 0 12px}section{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(530px,100%),1fr));gap:22px}figure{margin:0}img{width:100%;border:1px solid #2d4459;cursor:zoom-in;border-radius:8px}img:hover{border-color:#44dcc1}figcaption{margin:9px 0;color:#bccfe3}dialog{padding:0;border:0;background:transparent;max-width:98vw}dialog img{max-height:94vh;width:auto;max-width:98vw;cursor:zoom-out}dialog::backdrop{background:#030810ed}
</style><header><b>CalibStudio 2.0　/　界面总览</b>"""
page += ''.join(f'<a href="#g{i}">{title}</a>' for i,title in enumerate(groups))
page += '<a href="CalibStudio_v2.0.html">打开交互原型 ↗</a></header><p>点击截图放大，再次点击返回。单目使用已有实拍记录，其他模块展示交互流程。</p>'
n = 0
for i,(title,items) in enumerate(groups.items()):
    page += f'<h2 id="g{i}">{title}</h2><section>'
    for key,label in items:
        n += 1
        image = b64encode((root / f'build/proto-test/{key}.png').read_bytes()).decode()
        page += f'<figure><img loading="lazy" alt="{label}" src="data:image/png;base64,{image}"><figcaption>{n:02}　{label}</figcaption></figure>'
    page += '</section>'
page += """<dialog><img alt="放大预览"></dialog><script>
const d=document.querySelector("dialog")
d.onclick=()=>d.close()
for(const img of document.querySelectorAll("figure img"))img.onclick=()=>{d.firstChild.src=img.src;d.showModal()}
</script></html>"""
out.write_text(page,encoding='utf-8')
print(n, out, out.stat().st_size)
