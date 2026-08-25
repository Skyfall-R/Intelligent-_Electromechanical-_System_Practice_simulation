# -*- coding: utf-8 -*-
"""生成叶片参数面板（单文件 HTML）。

【为什么用生成的而不是手写死】面板要画的几何（铲板圆弧、舌头、门槛、舱口、拨轮轴）
全部来自 car_params，而 car_params 会随 CAD 更新。手写一份就必然和仿真跑偏，
"面板上调的和实际跑的不是一个东西"是这类工具最常见的坑。
所以这里把当前几何注入 HTML，重新 build 一次面板就同步一次。

    python3 tools_make_panel.py          # 生成 tools/blade_panel.html
"""
import json
import math
import os

import car_params as P

HERE = os.path.dirname(os.path.abspath(__file__))
GY = P.GROUND_Y


def mm(v):
    return round(v * 1000, 3)


geo = {
    "pivot": [mm(P.PADDLE_PIVOT[0]), mm(P.PADDLE_PIVOT[1] - GY)],
    "scoopR": mm(P.SCOOP_ARC_R),
    "scoopA": [math.degrees(P.SCOOP_ARC_SPAN[0]), math.degrees(P.SCOOP_ARC_SPAN[1])],
    "tongue": [[mm(P.SCOOP_TONGUE[0][0]), mm(P.SCOOP_TONGUE[0][1] - GY)],
               [mm(P.SCOOP_TONGUE[1][0]), mm(P.SCOOP_TONGUE[1][1] - GY)]],
    "sill": [mm(P.BIN_FLOOR_FRONT[0]), mm(P.BIN_FLOOR_FRONT[1] - GY)],
    "binRear": [mm(P.BIN_FLOOR_REAR[0]), mm(P.BIN_FLOOR_REAR[1] - GY)],
    "roofF": [mm(P.BIN_ROOF_FRONT[0]), mm(P.BIN_ROOF_FRONT[1] - GY)],
    "roofR": [mm(P.BIN_ROOF_REAR[0]), mm(P.BIN_ROOF_REAR[1] - GY)],
    "parkDeg": math.degrees(P.PADDLE_PARK),
    "servoStall": P.SERVO_STALL_NM,
    "servoRated": P.SERVO_RATED_NM,
    "servoNoload": P.SERVO_NOLOAD_W,
    "servoName": "ST-3032-C062 @12V（外推值）",
    "bladeMass": P.MASS_PADDLE_BLADE,
    "bladeW": P.PADDLE_W,
    "blockH": [25.0, 30.0],
}
with open(os.path.join(HERE, "blade_presets.json"), encoding="utf-8") as f:
    presets = json.load(f)

HTML = r"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>叶片参数面板 · 智能搬运小车</title>
<style>
 :root{--bg:#12141a;--fg:#e8eaf0;--dim:#8b93a7;--ln:#2a2f3d;--ok:#4ec9a5;--warn:#e8b84b;--bad:#e8685d;--acc:#6aa9ff}
 *{box-sizing:border-box}
 body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.6 "PingFang SC","Microsoft YaHei",system-ui,sans-serif}
 header{padding:14px 20px;border-bottom:1px solid var(--ln);display:flex;align-items:baseline;gap:16px;flex-wrap:wrap}
 h1{font-size:16px;margin:0;font-weight:600}
 .sub{color:var(--dim);font-size:12px}
 main{display:grid;grid-template-columns:340px 1fr 300px;gap:0;height:calc(100vh - 53px)}
 @media(max-width:1100px){main{grid-template-columns:1fr;height:auto}}
 section{padding:16px 18px;overflow:auto}
 #left{border-right:1px solid var(--ln)}
 #right{border-left:1px solid var(--ln)}
 h2{font-size:12px;color:var(--dim);text-transform:uppercase;letter-spacing:.08em;margin:18px 0 8px;font-weight:600}
 h2:first-child{margin-top:0}
 .row{display:flex;align-items:center;gap:10px;margin:9px 0}
 .row label{flex:0 0 96px;font-size:12.5px;color:var(--dim)}
 .row input[type=range]{flex:1;accent-color:var(--acc)}
 .row .val{flex:0 0 68px;text-align:right;font-variant-numeric:tabular-nums;font-size:12.5px}
 select,button,textarea{background:#1b1f29;color:var(--fg);border:1px solid var(--ln);border-radius:6px;padding:7px 10px;font:inherit}
 button{cursor:pointer}
 button:hover{border-color:var(--acc)}
 button.primary{background:var(--acc);color:#0b1020;border-color:var(--acc);font-weight:600}
 canvas{width:100%;height:auto;display:block;background:#0d0f14;border-radius:8px;border:1px solid var(--ln)}
 table{width:100%;border-collapse:collapse;font-size:12.5px}
 td{padding:4px 0;border-bottom:1px solid #1e222c}
 td:last-child{text-align:right;font-variant-numeric:tabular-nums}
 .ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}
 .note{font-size:12px;color:var(--dim);margin:8px 0 0;line-height:1.55}
 .chip{display:inline-block;padding:1px 7px;border-radius:99px;font-size:11px;border:1px solid var(--ln);color:var(--dim)}
 textarea{width:100%;height:150px;font:11.5px/1.45 ui-monospace,Consolas,monospace;resize:vertical}
 .btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}
</style></head><body>
<header>
  <h1>叶片参数面板</h1>
  <span class="sub">几何取自 <code>car_params.py</code>（重新运行 <code>tools_make_panel.py</code> 可同步）</span>
  <span class="sub">舵机：__SERVO_NAME__</span>
</header>
<main>
<section id="left">
  <h2>预设</h2>
  <div class="row"><label>当前</label><select id="sel" style="flex:1"></select></div>
  <div class="row"><label>名称</label><input id="label" style="flex:1;background:#1b1f29;color:var(--fg);border:1px solid var(--ln);border-radius:6px;padding:7px 10px"></div>

  <h2>形状</h2>
  <div class="row"><label>叶尖半径</label><input type="range" id="blade_r1" min="60" max="95" step="0.25"><span class="val" id="v_blade_r1"></span></div>
  <div class="row"><label>叶根半径</label><input type="range" id="blade_r0" min="2" max="20" step="0.25"><span class="val" id="v_blade_r0"></span></div>
  <div class="row"><label>叶片厚度</label><input type="range" id="blade_t" min="1" max="10" step="0.1"><span class="val" id="v_blade_t"></span></div>
  <div class="row"><label>碰撞厚度</label><input type="range" id="blade_t_col" min="2" max="14" step="0.1"><span class="val" id="v_blade_t_col"></span></div>

  <h2>刚度与摩擦</h2>
  <div class="row"><label>材料模量</label><input type="range" id="E_MPa" min="1" max="70000" step="1"><span class="val" id="v_E_MPa"></span></div>
  <div class="row"><label>阻尼</label><input type="range" id="damping" min="0.001" max="0.05" step="0.001"><span class="val" id="v_damping"></span></div>
  <div class="row"><label>对物块摩擦</label><input type="range" id="mu_blade_block" min="0.05" max="0.9" step="0.01"><span class="val" id="v_mu_blade_block"></span></div>

  <h2>运动</h2>
  <div class="row"><label>扫入终点</label><input type="range" id="sweep_in_deg" min="-186" max="-100" step="1"><span class="val" id="v_sweep_in_deg"></span></div>
  <div class="row"><label>扫入角速度</label><input type="range" id="sweep_w" min="0.5" max="13" step="0.1"><span class="val" id="v_sweep_w"></span></div>

  <h2>形状变体</h2>
  <div class="row"><label>后掠弯角</label><input type="range" id="curve_deg" min="0" max="60" step="1"><span class="val" id="v_curve_deg"></span></div>
  <div class="row"><label>第二片长度</label><input type="range" id="blade2_r1" min="40" max="95" step="0.5"><span class="val" id="v_blade2_r1"></span></div>
  <div class="row"><label>第二片错开</label><input type="range" id="blade2_off_deg" min="0" max="90" step="1"><span class="val" id="v_blade2_off_deg"></span></div>

  <h2>导出</h2>
  <div class="note">浏览器不能直接写文件。点"下载"拿到 <code>blade_presets.json</code>，覆盖到项目根目录即可；或者复制下面的文本自己贴。</div>
  <div class="btns">
    <button class="primary" id="dl">下载 blade_presets.json</button>
    <button id="copy">复制 JSON</button>
    <button id="newp">另存为新预设</button>
  </div>
  <textarea id="json" spellcheck="false"></textarea>
  <div class="btns"><button id="load">从上面的文本载入</button></div>
</section>

<section id="mid">
  <h2>侧视图（车体系，单位 mm；灰=车厢，绿=铲板，橙=叶片）</h2>
  <canvas id="cv" width="900" height="560"></canvas>
  <div class="row" style="margin-top:12px">
    <label>叶片角度</label><input type="range" id="ang" min="-186" max="96" step="1" value="0"><span class="val" id="v_ang"></span>
  </div>
  <div class="btns"><button id="play">▶ 播放一次扫入</button><span class="sub" id="phase"></span></div>
  <div class="note" id="story"></div>
</section>

<section id="right">
  <h2>算出来的数</h2>
  <table id="calc"></table>
  <h2>判据</h2>
  <table id="verdict"></table>
  <div class="note">
    这些判据是几何和力学直接算的，不是仿真结果。<b>能不能真收得动，还是要看夜跑测试的 20 局统计</b>——
    面板只负责先把明显不成立的组合筛掉。
  </div>
</section>
</main>
<script>
const GEO = __GEO__;
let DB = __PRESETS__;
const KEYS=["blade_r1","blade_r0","blade_t","blade_t_col","E_MPa","damping","mu_blade_block","sweep_in_deg","sweep_w","curve_deg","blade2_r1","blade2_off_deg"];
const MM=["blade_r1","blade_r0","blade_t","blade_t_col","blade2_r1"];   // 存 m，界面用 mm
const FMT={blade_r1:v=>v.toFixed(2)+" mm",blade_r0:v=>v.toFixed(2)+" mm",blade_t:v=>v.toFixed(1)+" mm",
           blade_t_col:v=>v.toFixed(1)+" mm",E_MPa:v=>v>=1000?(v/1000).toFixed(1)+" GPa":v.toFixed(0)+" MPa",
           damping:v=>v.toFixed(3),mu_blade_block:v=>v.toFixed(2),sweep_in_deg:v=>v.toFixed(0)+"°",
           sweep_w:v=>v.toFixed(1)+" rad/s",curve_deg:v=>v.toFixed(0)+"°",
           blade2_r1:v=>v.toFixed(1)+" mm",blade2_off_deg:v=>v.toFixed(0)+"°"};
// 悬臂板等效扭转刚度 k = 3EI/L，I = b t³/12 —— 和 car_params._blade_stiffness 同一个式子
function stiffness(p){const b=GEO.bladeW,t=p.blade_t,L=p.blade_r1-p.blade_r0;
  if(!p.E_MPa) return p.spring||0; return 3*(p.E_MPa*1e6)*(b*t*t*t/12)/Math.max(1e-6,L);}
function bladeMass(p){const L=p.blade_r1-p.blade_r0;return (p.density||1200)*GEO.bladeW*p.blade_t*L;}
let cur = DB.active in DB.presets ? DB.active : Object.keys(DB.presets)[0];

const $=id=>document.getElementById(id);
function get(k){ let v=DB.presets[cur][k]; return MM.includes(k)? v*1000 : v; }
function set(k,v){ DB.presets[cur][k] = MM.includes(k)? v/1000 : v; }

function fillSel(){ $("sel").innerHTML=Object.entries(DB.presets)
   .map(([k,p])=>`<option value="${k}"${k===cur?" selected":""}>${p.label||k}</option>`).join(""); }
const DEFAULTS={curve_deg:0,n_blade:1,blade2_r1:0.0825,blade2_off_deg:25,E_MPa:12,density:1200,
                damping:0.006,mu_blade_block:0.20};
function fillDefaults(){ const p=DB.presets[cur];
  for(const k in DEFAULTS) if(p[k]===undefined) p[k]=DEFAULTS[k]; }
function sync(){
  fillDefaults();
  $("label").value = DB.presets[cur].label||cur;
  KEYS.forEach(k=>{ $(k).value=get(k); $("v_"+k).textContent=FMT[k](get(k)); });
  $("json").value = JSON.stringify(DB,null,2);
  draw(); calc();
}
KEYS.forEach(k=>$(k).addEventListener("input",e=>{ set(k,parseFloat(e.target.value));
  $("v_"+k).textContent=FMT[k](get(k)); $("json").value=JSON.stringify(DB,null,2); draw(); calc(); }));
$("sel").addEventListener("change",e=>{ cur=e.target.value; DB.active=cur; sync(); });
$("label").addEventListener("input",e=>{ DB.presets[cur].label=e.target.value; fillSel(); $("json").value=JSON.stringify(DB,null,2); });
$("ang").addEventListener("input",e=>{ $("v_ang").textContent=(+e.target.value).toFixed(0)+"°"; draw(); });
$("dl").onclick=()=>{ const b=new Blob([JSON.stringify(DB,null,2)],{type:"application/json"});
  const a=document.createElement("a"); a.href=URL.createObjectURL(b); a.download="blade_presets.json"; a.click(); };
$("copy").onclick=()=>{ $("json").select(); document.execCommand("copy"); };
$("load").onclick=()=>{ try{ DB=JSON.parse($("json").value); cur=DB.active in DB.presets?DB.active:Object.keys(DB.presets)[0];
  fillSel(); sync(); }catch(err){ alert("JSON 解析失败："+err.message); } };
$("newp").onclick=()=>{ const n=prompt("新预设的名字（英文/数字/下划线）：","try1"); if(!n) return;
  DB.presets[n]=JSON.parse(JSON.stringify(DB.presets[cur])); DB.presets[n].label=n; cur=n; DB.active=n; fillSel(); sync(); };

let anim=null;
$("play").onclick=()=>{ if(anim){clearInterval(anim);anim=null;$("play").textContent="▶ 播放一次扫入";return;}
  $("play").textContent="■ 停"; const lo=DB.presets[cur].sweep_in_deg; let a=0,dir=-1;
  const w=DB.presets[cur].sweep_w, stepDeg=w*180/Math.PI*0.03;
  anim=setInterval(()=>{ a+=dir*stepDeg;
    if(a<=lo){a=lo;dir=1;} if(a>=0&&dir>0){a=0;clearInterval(anim);anim=null;$("play").textContent="▶ 播放一次扫入";}
    $("ang").value=a; $("v_ang").textContent=a.toFixed(0)+"°";
    $("phase").textContent = dir<0? "扫入中…" : "退回中…"; draw(); },30); };

// ---------------- 绘图 ----------------
function draw(){
  const c=$("cv"), g=c.getContext("2d"); const W=c.width,H=c.height;
  g.clearRect(0,0,W,H);
  const x0=-130, x1=310, S=(W-70)/(x1-x0);      // mm -> px
  const px=x=>40+(x-x0)*S, py=y=>H-60-y*S;      // y 是"离地 mm"
  // 地面 / 目标区台阶
  g.strokeStyle="#39405280"; g.lineWidth=1;
  for(let y=0;y<=180;y+=20){ g.beginPath(); g.moveTo(px(x0),py(y)); g.lineTo(px(x1),py(y)); g.stroke();
    g.fillStyle="#5a6070"; g.font="10px ui-monospace"; g.fillText(y+"",6,py(y)+3); }
  g.strokeStyle="#6f7788"; g.lineWidth=2; g.beginPath(); g.moveTo(px(x0),py(0)); g.lineTo(px(x1),py(0)); g.stroke();
  // 车厢：舱底斜坡 + 舱顶
  g.strokeStyle="#9aa3b5"; g.lineWidth=3;
  g.beginPath(); g.moveTo(px(GEO.binRear[0]),py(GEO.binRear[1])); g.lineTo(px(GEO.sill[0]),py(GEO.sill[1])); g.stroke();
  g.beginPath(); g.moveTo(px(GEO.roofR[0]),py(GEO.roofR[1])); g.lineTo(px(GEO.roofF[0]),py(GEO.roofF[1])); g.stroke();
  g.fillStyle="#9aa3b5"; g.font="11px system-ui";
  g.fillText("舱底（门槛 "+GEO.sill[1].toFixed(1)+" mm）",px(-120),py(GEO.binRear[1])+16);
  g.fillText("舱顶",px(-120),py(GEO.roofR[1])-8);
  // 门槛竖线
  g.setLineDash([4,4]); g.strokeStyle="#e8b84b"; g.lineWidth=1.5;
  g.beginPath(); g.moveTo(px(GEO.sill[0]),py(0)); g.lineTo(px(GEO.sill[0]),py(150)); g.stroke(); g.setLineDash([]);
  // 铲板：圆弧 + 舌头
  const P0=GEO.pivot, R=GEO.scoopR;
  g.strokeStyle="#4ec9a5"; g.lineWidth=3.5; g.beginPath();
  for(let i=0;i<=60;i++){ const a=(GEO.scoopA[0]+(GEO.scoopA[1]-GEO.scoopA[0])*i/60)*Math.PI/180;
    const X=P0[0]+R*Math.cos(a), Y=P0[1]+R*Math.sin(a); i?g.lineTo(px(X),py(Y)):g.moveTo(px(X),py(Y)); }
  g.stroke();
  g.beginPath(); g.moveTo(px(GEO.tongue[0][0]),py(GEO.tongue[0][1]));
  g.lineTo(px(GEO.tongue[1][0]),py(GEO.tongue[1][1])); g.stroke();
  g.fillStyle="#4ec9a5"; g.fillText("铲板（含尾部舌头）",px(150),py(30));
  // 拨轮轴
  g.fillStyle="#c8cede"; g.beginPath(); g.arc(px(P0[0]),py(P0[1]),4,0,7); g.fill();
  g.fillText("拨轮轴",px(P0[0])+8,py(P0[1])-6);
  // 叶片
  const p=DB.presets[cur], ang=(+$("ang").value)*Math.PI/180;
  const r0=p.blade_r0*1000, r1=p.blade_r1*1000, th=p.blade_t*1000;
  const ux=Math.cos(ang), uy=Math.sin(ang), nx=-uy, ny=ux;
  g.strokeStyle="#ff9b4a"; g.lineWidth=Math.max(2,th*S); g.lineCap="round";
  g.beginPath(); g.moveTo(px(P0[0]+r0*ux),py(P0[1]+r0*uy)); g.lineTo(px(P0[0]+r1*ux),py(P0[1]+r1*uy)); g.stroke();
  if((p.n_blade||1)>=2){ const a2=ang+(p.blade2_off_deg||0)*Math.PI/180, r2=(p.blade2_r1||p.blade_r1)*1000;
    g.strokeStyle="#ffd08a";
    g.beginPath(); g.moveTo(px(P0[0]+r0*Math.cos(a2)),py(P0[1]+r0*Math.sin(a2)));
    g.lineTo(px(P0[0]+r2*Math.cos(a2)),py(P0[1]+r2*Math.sin(a2))); g.stroke(); }
  g.lineCap="butt";
  // 叶片扫掠圆（虚线）
  g.setLineDash([3,5]); g.strokeStyle="#ff9b4a55"; g.lineWidth=1;
  g.beginPath(); g.arc(px(P0[0]),py(P0[1]),r1*S,0,7); g.stroke(); g.setLineDash([]);
  // 物块示意（25 立方 / Ø30 卧倒）放在甜点处
  const bx=__DOCK__;
  g.strokeStyle="#6aa9ff"; g.lineWidth=2;
  g.strokeRect(px(bx-12.5),py(25),25*S,25*S);
  g.fillStyle="#6aa9ff"; g.fillText("物块 25",px(bx-12.5),py(25)-6);
  // 间隙标注
  const gap=R-r1;
  g.fillStyle= gap<2? "#e8685d" : gap>12? "#e8b84b":"#4ec9a5";
  g.font="12px system-ui";
  g.fillText("叶尖-铲板间隙 "+gap.toFixed(2)+" mm",px(190),py(120));
}

// ---------------- 计算 ----------------
function calc(){
  const p=DB.presets[cur];
  const R=GEO.scoopR, rmax=Math.max(p.blade_r1,(p.n_blade||1)>=2?(p.blade2_r1||0):0);
  const r1=rmax*1000, gap=R-r1;   // 间隙按【最长那一片】算，双叶时短片不是包络
  const w=p.sweep_w, sweep=Math.abs(p.sweep_in_deg)*Math.PI/180;
  const tSweep=sweep/w, tCycle=2*tSweep;
  const tipV=w*rmax;
  const rBlock=rmax-0.0135;                  // 物块骑在叶面上的回转半径
  const aCent=w*w*rBlock, gRatio=aCent/9.81;
  const tipH=(GEO.pivot[1]+r1*Math.sin(GEO.parkDeg*Math.PI/180)).toFixed(1);
  const gravT=bladeMass(p)*9.81*p.blade_r1*0.5;    // 叶片自重最大力矩（质心≈半长）
  const flexT=stiffness(p)*0.15;                    // 挠曲 8.6° 时扭簧力矩
  const rows=[
   ["扫入用时", tSweep.toFixed(3)+" s"],
   ["一收一回", tCycle.toFixed(3)+" s"],
   ["叶尖线速度", tipV.toFixed(2)+" m/s"],
   ["物块向心加速度", aCent.toFixed(2)+" m/s² ("+gRatio.toFixed(2)+" g)"],
   ["叶尖-铲板间隙", gap.toFixed(2)+" mm"],
   ["停放角叶尖离地", tipH+" mm"],
   ["算出的扭簧刚度", stiffness(p).toFixed(3)+" N·m/rad"],
   ["算出的叶片质量", (bladeMass(p)*1000).toFixed(1)+" g"],
   ["材料", p.material||"—"],
   ["叶片自重力矩", gravT.toFixed(4)+" N·m"],
   ["挠曲 8.6° 的簧力矩", flexT.toFixed(4)+" N·m"],
   ["舵机额定", GEO.servoRated.toFixed(3)+" N·m"],
   ["舵机空载", GEO.servoNoload.toFixed(2)+" rad/s"],
  ];
  $("calc").innerHTML=rows.map(r=>`<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join("");

  const V=[];
  V.push(gap>=2.0 ? ["间隙 ≥2 mm，满载下垂也不蹭铲板","ok"]
        : gap>=0.8 ? ["间隙 "+gap.toFixed(1)+" mm 偏紧，铲板受力下垂就会蹭","warn"]
        : ["间隙 "+gap.toFixed(1)+" mm，几乎必然干涉","bad"]);
  V.push(gap<=25 ? ["间隙不至于漏掉物块（最小 25 mm）","ok"] : ["间隙 >25 mm，小物块会从缝里漏过去","bad"]);
  V.push(w<=GEO.servoNoload ? ["角速度在舵机空载 "+GEO.servoNoload.toFixed(1)+" rad/s 之内","ok"]
        : ["角速度超过舵机空载能力，实际达不到","bad"]);
  V.push(gRatio<=0.35 ? ["向心 "+gRatio.toFixed(2)+" g，重力压得住，物块不会脱手","ok"]
        : gRatio<=0.7 ? ["向心 "+gRatio.toFixed(2)+" g，接近脱手，可能把物块甩出去","warn"]
        : ["向心 "+gRatio.toFixed(2)+" g，物块会被甩飞","bad"]);
  V.push(flexT<GEO.servoRated ? ["挠曲 8.6° 的簧力矩低于额定，叶片能正常让位","ok"]
        : ["这个材料/厚度下叶片基本不让位（刚性件）——是不是想要的，看你测什么","warn"]);
  if((p.n_blade||1)>=2) V.push(["双叶：短 "+(p.blade_r1*1000).toFixed(0)+" mm 先到、长 "+
        ((p.blade2_r1||p.blade_r1)*1000).toFixed(0)+" mm 错开 "+(p.blade2_off_deg||0).toFixed(0)+"° 随后","ok"]);
  if((p.curve_deg||0)>0) V.push(["后掠 "+p.curve_deg.toFixed(0)+"°：兜形，但叶尖到铲板的间隙不再处处相等","warn"]);
  V.push(p.mu_blade_block>=0.15 ? ["叶片摩擦够，推得动物块","ok"] : ["摩擦过低，叶片会在物块表面打滑","warn"]);
  $("verdict").innerHTML=V.map(v=>`<tr><td class="${v[1]}">${v[1]==="ok"?"✓":v[1]==="warn"?"!":"✗"}</td><td class="${v[1]}">${v[0]}</td></tr>`).join("");

  $("story").innerHTML = "扫入 "+Math.abs(p.sweep_in_deg).toFixed(0)+"° 用 "+tSweep.toFixed(2)+
    " s，一收一回 "+tCycle.toFixed(2)+" s。加上前后两次相机计数，一轮进料约 "+
    (tCycle+0.8).toFixed(1)+" s。整局 10 个物块的进料时间合计约 "+((tCycle+0.8)*10).toFixed(0)+" s。";
}
fillSel(); sync(); $("v_ang").textContent="0°";
</script></body></html>
"""

dock = mm(P.INTAKE_DOCK_X)
out = (HTML.replace("__GEO__", json.dumps(geo, ensure_ascii=False))
           .replace("__PRESETS__", json.dumps(presets, ensure_ascii=False))
           .replace("__SERVO_NAME__", geo["servoName"])
           .replace("__DOCK__", repr(dock)))
os.makedirs(os.path.join(HERE, "tools"), exist_ok=True)
path = os.path.join(HERE, "tools", "blade_panel.html")
with open(path, "w", encoding="utf-8") as f:
    f.write(out)
print("已生成 %s（%d KB）" % (path, len(out) // 1024))
