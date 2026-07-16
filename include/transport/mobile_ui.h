#pragma once

#include <Arduino.h>

static const char CAMERA_MOBILE_UI[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>平衡车相机调试</title><style>
:root{color-scheme:dark;--bg:#111827;--card:#1f2937;--line:#374151;--blue:#38bdf8;--red:#fb7185}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:#e5e7eb;font-family:system-ui,"Microsoft YaHei",sans-serif}
header{position:sticky;top:0;z-index:3;background:#0f172a;padding:12px 14px;border-bottom:1px solid var(--line)}
h1{font-size:18px;margin:0}.online{color:#4ade80}.offline{color:var(--red)}main{max-width:980px;margin:auto;padding:10px}
.view{background:#020617;border-radius:10px;overflow:hidden;aspect-ratio:4/3;display:grid;place-items:center}
.view img{width:100%;height:100%;object-fit:contain;image-rendering:auto}.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;margin:9px 0}
.stat,.card{background:var(--card);border:1px solid var(--line);border-radius:9px}.stat{padding:8px;text-align:center}.stat b{display:block;color:var(--blue);font-size:17px}
details{margin:9px 0;background:var(--card);border:1px solid var(--line);border-radius:9px}summary{padding:13px;font-weight:700;cursor:pointer}.grid{padding:0 12px 12px;display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:9px}
label{font-size:12px;color:#cbd5e1}input,select{width:100%;margin-top:4px;padding:10px;border-radius:7px;border:1px solid #4b5563;background:#111827;color:white;font-size:16px}
.actions{position:sticky;bottom:0;background:#0f172aee;padding:9px;display:grid;grid-template-columns:repeat(2,1fr);gap:8px}button{min-height:45px;border:0;border-radius:8px;background:#0284c7;color:white;font-weight:700;font-size:15px}button.alt{background:#475569}button.warn{background:#be123c}.message{padding:8px;font-size:13px;min-height:34px}
@media(min-width:700px){.grid{grid-template-columns:repeat(4,minmax(0,1fr))}.stats{grid-template-columns:repeat(6,1fr)}}
</style></head><body><header><h1>ESP32-S3 相机专用调试 <span id="online" class="offline">离线</span></h1></header><main>
<div class="view"><img id="frame" alt="等待画面"></div>
<div class="stats"><div class="stat">状态<b id="path">-</b></div><div class="stat">有效<b id="valid">-</b></div><div class="stat">质量<b id="quality">-</b></div><div class="stat">近/中/远<b id="points">-</b></div><div class="stat">原始转差<b id="rawdv">-</b></div><div class="stat">最终转差<b id="finaldv">-</b></div></div>
<div id="forms"></div><div class="card message" id="message">连接相机热点后自动读取参数。</div>
<div class="actions"><button onclick="applyConfig()">临时应用</button><button onclick="saveConfig()">保存到设备</button><button class="alt" onclick="loadConfig()">重新读取</button><button class="warn" onclick="resetConfig()">恢复算法默认</button></div>
</main><script>
const groups=[
['图像传输',[['jpeg_quality','JPEG质量','number'],['stream_fps','图传FPS','number'],['view_mode','画面模式','select',[[0,'原图'],[1,'掩膜'],[2,'叠加']]]]],
['黑色掩膜',[['fixed_threshold','固定阈值','number'],['use_otsu','启用Otsu','check'],['otsu_min','Otsu下限','number'],['otsu_max','Otsu上限','number'],['black_max_channel','最大通道','number'],['chroma_max','最大色差','number'],['local_contrast_min','局部对比阈值','number']]],
['路径筛选',[['roi_top','ROI上沿','number'],['roi_bottom','ROI下沿','number'],['min_line_width','最小线宽','number'],['max_line_width','最大线宽','number'],['max_row_gap','最大断行','number'],['min_vertical_span','最小纵向跨度','number'],['minimum_quality','最低质量','number']]],
['直道控制',[['straight_deadband_px','横向死区px','number'],['heading_deadband_cdeg','航向死区0.01°','number'],['straight_max_delta_mmps','直道最大转差mm/s','number'],['straight_filter_ms','直道滤波ms','number']]],
['弯道控制',[['curve_reference_delta_mmps','大弯基准mm/s','number'],['s_reference_delta_mmps','S弯基准mm/s','number'],['reference_speed_mmps','参考速度mm/s','number'],['visual_trim_limit_mmps','视觉修正上限mm/s','number'],['maximum_delta_mmps','总转差上限mm/s','number']]],
['路径状态判断',[['curve_enter_ms','普通弯道确认ms','number'],['curve_exit_ms','连续直线退出ms','number'],['curve_memory_ms','上一弯向记忆ms','number'],['s_reverse_confirm_ms','S弯反向确认ms','number']]],
['转差输出滤波',[['attack_filter_ms','弯道增长ms(越小越快)','number'],['release_filter_ms','缓慢释放/反向ms','number']]]];
let revision=0,config={};const forms=document.getElementById('forms');
for(const [title,fields] of groups){const d=document.createElement('details');d.open=title==='图像传输'||title==='弯道控制';d.innerHTML=`<summary>${title}</summary><div class="grid"></div>`;const grid=d.querySelector('.grid');for(const [key,label,type,opts] of fields){const l=document.createElement('label');l.textContent=label;let e;if(type==='select'){e=document.createElement('select');for(const [v,n] of opts)e.add(new Option(n,v));}else{e=document.createElement('input');e.type=type==='check'?'checkbox':'number';e.step='1';}e.id='f_'+key;l.appendChild(e);grid.appendChild(l);}forms.appendChild(d)}
function msg(t,bad=false){const e=document.getElementById('message');e.textContent=t;e.style.color=bad?'#fb7185':'#a7f3d0'}
function formData(){const p=new URLSearchParams();p.set('expected_revision',revision);for(const [k,v] of Object.entries(config)){const e=document.getElementById('f_'+k);if(!e)continue;p.set(k,e.type==='checkbox'?(e.checked?'1':'0'):e.value)}return p}
function fill(c){config=c;for(const [k,v] of Object.entries(c)){const e=document.getElementById('f_'+k);if(!e)continue;if(e.type==='checkbox')e.checked=!!v;else e.value=v}}
async function loadConfig(){try{const r=await fetch('/api/v1/config',{cache:'no-store'}),j=await r.json();if(!j.ok)throw Error(j.error);revision=j.revision;fill(j.config);msg(`已读取 revision ${revision}，标定误差 ${j.calibration.reprojection_error_px}px`)}catch(e){msg('读取失败：'+e,true)}}
async function applyConfig(){try{const r=await fetch('/api/v1/config',{method:'PUT',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:formData()}),j=await r.json();if(!j.ok)throw Error(j.error);revision=j.revision;fill(j.config);msg(`设备已确认应用 revision ${revision}`)}catch(e){msg('应用失败：'+e,true);await loadConfig()}}
async function post(path,text){try{const r=await fetch(path,{method:'POST'}),j=await r.json();if(!j.ok)throw Error(j.error);await loadConfig();msg(text)}catch(e){msg('操作失败：'+e,true)}}
function saveConfig(){post('/api/v1/config/save','参数已保存到设备')};function resetConfig(){if(confirm('恢复算法默认？标定数据不会改变。'))post('/api/v1/config/reset','已恢复算法默认')}
async function statusLoop(){try{const r=await fetch('/api/v1/status',{cache:'no-store'}),s=await r.json();document.getElementById('online').textContent='在线';document.getElementById('online').className='online';const names=['直道','弯道','S过渡','丢线'];document.getElementById('path').textContent=names[s.path_state]||'?';document.getElementById('valid').textContent=s.valid?'1':'0';document.getElementById('quality').textContent=s.quality;document.getElementById('points').textContent=`${s.near_x}/${s.middle_x}/${s.far_x}`;document.getElementById('rawdv').textContent=s.raw_delta_mmps;document.getElementById('finaldv').textContent=s.final_delta_mmps}catch(e){document.getElementById('online').textContent='离线';document.getElementById('online').className='offline'}setTimeout(statusLoop,500)}
let frameBusy=false;async function frameLoop(){if(frameBusy)return;frameBusy=true;try{const r=await fetch('/frame?t='+Date.now(),{cache:'no-store'});if(r.ok){const b=await r.blob(),u=URL.createObjectURL(b),img=document.getElementById('frame'),old=img.dataset.url;img.src=u;img.dataset.url=u;if(old)URL.revokeObjectURL(old)}}catch(e){}finally{frameBusy=false;setTimeout(frameLoop,200)}}
loadConfig();statusLoop();frameLoop();
</script></body></html>
)HTML";
