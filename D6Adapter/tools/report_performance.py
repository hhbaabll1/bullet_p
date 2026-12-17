#!/usr/bin/env python3
"""Create a self-contained view of measured points only. Run after scoring."""
from pathlib import Path
import json,csv,sys,re
tag=sys.argv[1]
assert re.fullmatch('step13-[A-Za-z0-9_-]+',tag)
root=Path(__file__).resolve().parents[1]
folder=root/'results'/tag/'performance'
assert folder.resolve()==folder
def read(name):
    with (folder/name).open() as stream:
        return json.dumps(list(csv.DictReader(stream))).replace('<','\\u003c')
page="""<!doctype html><html lang="zh-CN"><meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>外部 D6 · 等精度与性能对照</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f5f6f8;color:#152633;font:15px/1.65 system-ui,"Microsoft YaHei",sans-serif}
main{max-width:1180px;margin:auto;padding:35px 24px}h1{font-weight:750;font-size:clamp(25px,4vw,38px);margin:5px 0 12px}h2{font-size:21px;margin:0}
small,p{color:#526575}b{font-weight:650}.k{color:#076960;letter-spacing:1.5px;font-size:13px;font-weight:bold}
section{margin:19px 0;padding:22px;border:1px solid #dde4e9;background:white;border-radius:13px}
.controls{display:flex;gap:16px;flex-wrap:wrap;align-items:center;margin:16px 0}
select{font:inherit;border:1px solid #aab7c0;border-radius:7px;padding:6px;background:white;color:#163748}
.scroll{overflow-x:auto}table{border-collapse:collapse;white-space:nowrap;width:100%;font-variant-numeric:tabular-nums}
th,td{padding:8px 10px;text-align:right;border-bottom:1px solid #e6edf0}
th{font-size:13px;color:#526575;background:#f8fafb}th:first-child,td:first-child{text-align:left}
.bar{min-width:200px;position:relative;isolation:isolate;font-weight:650}
.bar i{position:absolute;left:4px;top:8px;bottom:8px;border-radius:3px;background:#dce7f7;z-index:-1}
.o i{background:#f7e4c4}.e i{background:#bde8db}.ok{color:#00674d}.bad{color:#9d4c16}
footer{font-size:13px;overflow-wrap:anywhere;color:#526575}label{font-size:14px}
summary{cursor:pointer;color:#086558;font-weight:600;padding:12px 0}p{margin:8px 0}
</style>
<main><div class="k">D6ADAPTER　/　12　·　CPU 性能实验</div>
<h1>达到相同误差目标，需要多少时间？</h1>
<p>8 个单位质量刚体沿 X 轴串联，首端固定。尾端每 8 步切换 ±16 N，步长 1/128 秒。误差覆盖 40 步，耗时包含施力、步进和写回。每档 4 次独立启动，每次取 5 组 32 步样本的中位数，再取 4 次中位数。条形越短越快。</p>
<section><h2>按物理误差筛选</h2>
<div class="controls">
<label>宿主精度 <select id="precision"><option value="float">float</option><option value="double">double</option></select></label>
<label>位置与间隙 / 速度上限 <select id="target"><option value="strict">0.1 mm / 5 mm/s</option><option value="loose">1 mm / 50 mm/s</option></select></label>
<label>适配版本 <select id="version"><option value="after">顺序 12</option><option value="before">顺序 11</option></select></label>
</div><div class="scroll" id="best"></div>
<p>仅列每条路径达标的最快实测档。原仓保持 FP32，双精度视图中的原仓仅供参考。k 表示每阶段配置预算，TwoPhasePGS 为 k+k，宿主 PGS 为 k，TGS 为 k+1。预算不等于实际执行次数。</p>
<details><summary>查看全部预算和未达标点</summary><div class="scroll" id="all"></div></details></section>
<section><h2>同一宿主的优化前后对照</h2>
<p>下表使用另一组独立驱动场景。关节规模影响世界步进，单次接口测量固定为一个关节。构行调用与分配数据来自独立计数进程。</p>
<div class="controls"><label>关节数 <select id="scale"><option>128</option><option>32</option><option>8</option></select></label></div>
<div class="scroll" id="speed"></div><p>节省比例为耗时降幅。负值表示实测耗时增加。胜出次数表示 4 轮配对计时中新版较快的次数。对齐分配包括宿主和适配器。</p></section>
<footer>4090 服务器 CPU · Intel Xeon E5-2650 v4 · 核心 2　/　RUN_TAG<br>全部数据来自 cost_grid.csv 和 profile.csv。原仓 96 组矩阵另见 matrix96.csv。</footer></main>
<script>
const grid=GRID_DATA, profiles=PROFILE_DATA, pick=id=>document.getElementById(id);
const fmt=(n,d=3)=>Number(n).toFixed(d);
function table(id,headers,rows) {
  pick(id).innerHTML='<table><thead><tr>'+headers.map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(x=>x.startsWith('<td')?x:'<td>'+x+'</td>').join('')+'</tr>').join('')+'</tbody></table>'
}
function title(r) { return ({original:'原仓',external:'外部 D6',builtin:'宿主内置 D6',bullet:'Bullet 6DoF Spring2'})[r.impl]+' · '+(r.backend==='two_phase'?'TwoPhasePGS':r.backend.toUpperCase())+(r.mode==='plain'?'':' · '+r.mode) }
function show(){
  const p=pick('precision').value,v=pick('version').value,t=pick('target').value,n=pick('scale').value;
  const rows=grid.filter(r=>r.impl==='original'||(r.precision===p&&r.version===v));
  const labels=[...new Set(rows.map(title))];
  function render(data,id) {
    const max=Math.max(...data.map(r=>+r.step_us))
    table(id,['路径','耗时 μs/步','k','位置 mm','间隙 mm','速度 mm/s','达标'],data.map(r=>[
      title(r),'<td class="bar '+r.impl[0]+'"><i style="width:'+fmt(92*r.step_us/max)+'%"></i>'+fmt(r.step_us)+'</td>',r.k,
      fmt(1000*r.max_position_m,5),fmt(1000*r.max_link_gap_m,5),fmt(1000*r.max_speed_m_s,4),r[t]==='1'?'是':'否']))
  }
  render(labels.map(l=>rows.filter(r=>title(r)===l&&r[t]==='1').sort((a,b)=>a.step_us-b.step_us)[0]).filter(Boolean).sort((a,b)=>a.step_us-b.step_us),'best')
  render(rows,'all')
  table('speed',['工况','之前 μs','之后 μs','节省','胜出','构行次数','对齐分配次数'],profiles.filter(r=>r.precision===p&&(r.joints===n||r.joints==='1')).map(r=>[
    r.mode,fmt(r.before_us),fmt(r.after_us),'<td class="'+(r.saving_pct>=0?'ok':'bad')+'">'+fmt(r.saving_pct,1)+'%</td>',r.faster_pairs+'/4',
    r.before_provider_calls+' → '+r.after_provider_calls,r.before_aligned_count+' → '+r.after_aligned_count]))
}
document.querySelectorAll('select').forEach(s=>s.onchange=show);show()
</script></html>"""
(folder/'report.html').write_text(page.replace('RUN_TAG',tag).replace('GRID_DATA',read('cost_grid.csv')).replace('PROFILE_DATA',read('profile.csv')),encoding='utf-8')

