"""Self-contained desktop trajectory report, with no ROS or network dependency."""

import json
from pathlib import Path


def write_report(cases, output):
    if not cases:
        raise ValueError("至少需要一组轨迹")
    data = json.dumps(cases, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    path = Path(output)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        _HTML.replace("__CASES__", data.replace("<", r"\u003c")), encoding="utf-8"
    )


_HTML = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<title>SCORPIO · 里程计融合实验</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#eff3f6;color:#152a42;font:15px/1.6 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
main{max-width:1480px;min-width:1060px;margin:auto;padding:34px 4%}header,.row,nav{display:flex;align-items:center;justify-content:space-between;gap:12px}
small{font-size:12px;color:#08665f;font-weight:700;letter-spacing:2px}h1,h2,p{margin:0}h1{font-size:30px}h2{font-size:18px}
nav{justify-content:flex-start;margin:24px 0 16px;flex-wrap:wrap;gap:7px}
button{font:inherit;cursor:pointer;padding:7px 15px;border:1px solid #cad5df;color:#40556b;border-radius:8px;background:#fff}
button:hover{border-color:#0d887d}button[aria-pressed=true]{background:#183851;border-color:#183851;color:white}
article{display:grid;grid-template-columns:minmax(0,1.6fr) minmax(390px,1fr);gap:16px}
section{border:1px solid #dce4ea;background:white;border-radius:14px;padding:22px}
svg{width:100%;display:block;margin:14px 0;font:13px system-ui;fill:#52687a}
#legend{display:flex;gap:14px;flex-wrap:wrap;font-size:13px;margin-top:8px}
label{cursor:pointer;font-weight:600}input{accent-color:#087a70;vertical-align:middle}input[type=range]{flex:1;min-width:50px}
p,footer{color:#53677a;font-size:14px;margin-top:12px}footer{font-size:13px}
#source,header span{background:#dcebe9;color:#125b56;padding:4px 10px;border-radius:6px;font-size:13px}
table{border-collapse:collapse;width:100%;font-size:14px;margin:14px 0 22px}
th,td{text-align:right;border-bottom:1px solid #e4eaf0;padding:12px 2px}
th{font-size:12px;color:#516779;font-weight:500}th:first-child,td:first-child{text-align:left}
#status{padding:12px 14px;margin-top:16px;background:#eff5fa;border-radius:8px;color:#314d65;font-size:14px}
#status.warn{background:#fff0d8;color:#864104}
#counts{display:flex;gap:20px;color:#53677a;font-size:13px;margin-top:14px}
strong{font-size:22px;color:#173853;display:block}
</style>
<main>
<header><div><small>SCORPIO　/　OFFLINE</small><h1>里程计融合实验</h1></div><span>本地离线分析 · 不连接小车</span></header>
<nav aria-label="选择场景" id="cases"></nav>
<article>
<section>
<div class="row"><h2>平面轨迹</h2><span id="source"></span></div>
<div id="legend"></div>
<svg id="plot" role="img" aria-label="相同横纵比例的轨迹对照" viewBox="0 0 660 410"></svg>
<div class="row"><label for="time">回放</label><input id="time" type="range" min="0" step="any"><output id="clock"></output></div>
<p>后轴滤波结果已换算到车体中心。圆点显示当前样本，超过 0.25 秒的间隔断开连线。</p>
<p id="uncertainty"></p>
</section>
<section>
<h2 id="metricTitle"></h2>
<p id="note"></p>
<table><thead><tr><th>轨迹</th><th>终点距离<br>厘米</th><th>位置均方根差<br>厘米</th><th>终点航向差<br>度</th></tr></thead><tbody id="errors"></tbody></table>
<h2>输入检查</h2>
<div id="counts"></div><div id="status"></div>
<p id="detail"></p>
</section>
</article>
<footer>表格使用整段回放中可配对的样本。合成噪声与故障为实验设定，不能据此判断实车定位精度或放行自动驾驶。</footer>
</main>
<script type="application/json" id="data">__CASES__</script>
<script>
const $=id=>document.getElementById(id), cases=JSON.parse($('data').textContent);
const names={encoder_turn:'编码器转弯倒车',encoder:'实录 · 编码器',speed_lag:'轮速滞后',stationary:'静止漂移',turn_reverse:'转弯倒车',ramp:'过坡',laser_fault:'激光异常',wheel_dropout:'轮速断流',forward:'课程包 · 直行',right:'课程包 · 右转'};
const colors={reference:'#20354e',ekf:'#007e72',assisted:'#ba520d',delta:'#a34d14',laser:'#805bb1'};
const labels={ekf:'轮速 + IMU',assisted:'再加激光',delta:'里程增量 + IMU',laser:'激光里程计'};
const describe={
 encoder_turn:'10 Hz 有符号编码器增量经过毫米量化，与 21 Hz IMU 异步输入。车辆左转 90° 后停车，再以 45 厘米后轴半径沿弧线倒车。',
 encoder:'只使用原始编码器增量和 IMU，忽略同时录制的 /odom。',
 speed_lag:'速度字段人为滞后 1.25 秒。另由带噪轮速和陀螺仪合成毫米量化的里程，比较两种输入在转弯和倒车时的表现。',
 stationary:'车体静止，给激光里程计加入缓慢漂移，观察融合轨迹能否保持原位。',
 turn_reverse:'直行后左转 90°，停车再倒车 35 厘米。转弯期间包含减速和恢复。',
 ramp:'模拟 11° 上下坡。轮速沿坡面测量，参考位置使用水平投影。',
 laser_fault:'第 6 至 8 秒无激光输入，第 10 秒单帧位置和航向突变。该帧前后的两次差分都受影响。',
 wheel_dropout:'第 6 至 8 秒缺少轮速，此时车速先降后升。沿用断流前的速度会多算 6 厘米。'
};
let sample,visible,scale;
const fmt=(v,m=1)=>Number.isFinite(v)?(v*m).toFixed(2):'—';
function select(i){
 sample=cases[i];
 const bag=sample.source==='bag', stats=sample.stats||{};
 [...$('cases').children].forEach((el,n)=>el.setAttribute('aria-pressed',n===i));
 const raw=stats.wheel_source==='encoder';
 labels.ekf=raw?'编码器 + IMU':sample.tracks.delta?'速度字段 + IMU':'轮速 + IMU';
 labels.reference=bag?'原始里程计':'仿真真值';
 $('source').textContent=bag?'录包 · 无独立真值':'合成实验 · 有真值';
 $('metricTitle').textContent=bag?(raw?'无参考轨迹':'与原始里程计的差异'):'相对仿真真值的误差';
 $('errors').closest('table').hidden=!sample.tracks.reference;
 $('note').textContent=bag?(raw?'录包没有独立真值，仅显示轨迹和输入质量。':'增量由原始里程计同一轨迹计算。差异小只代表一致性，不能证明实车精度。'):'参考轨迹仅参与评分，不输入滤波器。';
 $('detail').textContent=describe[sample.name]||(bag?'课程包来自历史记录，原始里程计与 IMU 的航向可能同源。':'');
 const lag=sample.metadata?.lag;
 if(bag&&lag){
   $('detail').textContent='速度字段的变化比位置变化约晚 '+fmt(lag.lag_s)+' 秒。增量方案只用前后相邻两帧的位移，保留倒车方向。延迟估计只用于诊断。';
 }
 const gaps=(sample.outages||[]).concat(sample.metadata?.delta_outages||[]);
 const wheel=sample.name==='wheel_dropout'||stats.wheel_gap>0||gaps.some(g=>g.source==='wheel');
 const gap=wheel||stats.imu_gap>0||gaps.length>0;
 $('status').className=gap||stats.lost_encoder_interval?'warn':'';
 $('status').textContent=gap?(wheel?'轮速':'IMU')+'断流，期间及其后的累计位置不可信。请勿将轨迹用于导航。':bag?'仅比较记录中的传感器数据。':'实验使用预设运动和传感器噪声。';
 if(stats.lost_encoder_interval)$('status').textContent='存在无效、重叠或丢失的编码器采样区间。此后累计位置不可信。';
 if(gaps.length)$('status').textContent+=' 首段超时 '+fmt(gaps[0].start)+'–'+fmt(gaps[0].end)+' 秒。';
 $('counts').replaceChildren();
 const fields=raw ? [['encoder','有效增量'],['encoder_invalid','拒收增量'],['encoder_missing','缺测区间']] : lag ? [['lag_s','滞后秒数'],['zero_lag_correlation','原始相关系数'],['correlation','对齐后相关系数']] : [['wheel_gap','轮速断流'],['laser_gap','激光断流'],['laser_jump','拒收差分帧']];
 for(const [key,title] of fields){
  const el=document.createElement('div'),val=document.createElement('strong');
  val.textContent=lag?fmt(lag[key]):key.startsWith('laser')&&!sample.tracks.laser?'—':stats[key]||0;
  el.append(val,title);$('counts').append(el);
 }
 $('legend').replaceChildren();$('errors').replaceChildren();
 visible=new Set(Object.keys(colors).filter(k=>sample.tracks[k]?.length));
 let end=0;
 for(const k of visible){
  const line=sample.tracks[k];end=Math.max(end,line[line.length-1][0]);
  const el=document.createElement('label'),box=document.createElement('input');
  el.style.color=colors[k];box.type='checkbox';box.checked=true;box.style.accentColor=colors[k];
  box.onchange=()=>{if(!box.checked&&visible.size===1){box.checked=true;return;}
   if(box.checked)visible.add(k);else visible.delete(k);fit();};
  el.append(box,labels[k]);$('legend').append(el);
  if(k==='reference')continue;
  const m=sample.metrics[k]||{},row=$('errors').insertRow();
  for(const text of [labels[k],fmt(m.end_m,100),fmt(m.rmse_m,100),fmt(m.end_yaw_deg)])row.insertCell().textContent=text;
  row.cells[0].style.color=colors[k];
 }
 end=sample.duration_s??end;
 $('time').max=end;$('time').value=end;fit();
}
function fit(){
 let x0=Infinity,x1=-Infinity,y0=Infinity,y1=-Infinity;
 for(const k of visible)for(const [,x,y] of sample.tracks[k]){
  x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y);
 }
 const s=Math.min(536/Math.max(.05,x1-x0),310/Math.max(.05,y1-y0));
 scale={s,x:(x0+x1)/2,y:(y0+y1)/2};
 draw();
}
function draw(){
 const {s,x,y}=scale,t=Number($('time').value),X=a=>352+(a-x)*s,Y=b=>195-(b-y)*s;
 $('clock').textContent=fmt(t)+' / '+fmt(+$('time').max)+' 秒';
 const u=sample.uncertainty_t_lateral_m_yaw_rad?.ekf;
 const point=u&&u.findLast(v=>v[0]<=t+1e-7);
 $('uncertainty').textContent=point&&t-point[0]<.25?
   '主滤波器估计标准差 · 横向 '+fmt(point[1],100)+' cm · 航向 '+fmt(point[2],180/Math.PI)+'°。过程噪声尚未实车标定。':'';
 const unit=Math.pow(10,Math.floor(Math.log10(64/s))),h=[1,2,5,10].find(n=>n*unit*s>=64)*unit;
 let svg='<text x="12" y="15">Y / m</text><text x="615" y="405">X / m</text>';
 for(let a=Math.ceil((x-286/s)/h)*h;a<=x+286/s;a+=h){
  svg+='<path stroke="#dee7ed" d="M'+X(a)+' 23v344"/><text text-anchor="middle" x="'+X(a)+'" y="388">'+Number(a.toFixed(4))+'</text>';
 }
 for(let b=Math.ceil((y-172/s)/h)*h;b<=y+172/s;b+=h){
  svg+='<path stroke="#dee7ed" d="M66 '+Y(b)+'h572"/><text text-anchor="end" x="59" y="'+(Y(b)+5)+'">'+Number(b.toFixed(4))+'</text>';
 }
 for(const k of ['laser','reference','ekf','assisted','delta']){
  if(!visible.has(k))continue;
  let d='',last=-Infinity,px,py;
  for(const [at,a,b] of sample.tracks[k]){
   if(at>t+1e-7)break;
   px=X(a);py=Y(b);d+=(at-last>.25?'M':'L')+px.toFixed(2)+' '+py.toFixed(2);last=at;
  }
  if(!d)continue;
  svg+='<path fill="none" stroke="'+colors[k]+'" stroke-width="'+(k==='reference'?4:2)+'" stroke-dasharray="'+((k==='assisted'||k==='delta')?'6 4':'none')+'" d="'+d+'"/>';
  if(t-last<.16)svg+='<circle cx="'+px+'" cy="'+py+'" r="4" fill="'+colors[k]+'" stroke="white"/>';
 }
 $('plot').innerHTML=svg;
}
cases.forEach((c,i)=>{const button=document.createElement('button');button.textContent=names[c.name]||c.name;button.onclick=()=>select(i);$('cases').append(button);});
$('time').oninput=draw;
select(0);
</script>
</html>"""
