/**
 * @file web_ui_html.h
 * @brief 内嵌 PROGMEM 轻量化现代单页 WebUI（无需额外刷写 SPIFFS，开箱即用）
 *
 * 功能：
 * - 实时仪表盘（档位、车速 km/h、左右轮 RPM、电量、前后障碍距离、侧翻风险）
 * - 触屏/鼠标虚拟摇杆遥控（100ms 持续心跳 + 后端 350ms 断联自动急停看门狗）
 * - 一键原地转向（PIVOT）/ 一键急停（E-STOP）/ 清除故障
 * - 踏板（非满量程）& 方向盘一键标定 + 保存 NVS
 * - 在线热调参（轴距、Expo、前进/倒车限速、加速度、怠速模式、超声保护开关）
 */

#pragma once

#include <Arduino.h>

namespace web {

static const char kWebUiHtml[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Ackermann S3 驾驶舱</title>
<style>
  :root{--bg:#0d1117;--card:#161b22;--bd:#30363d;--txt:#e6edf3;--sub:#8b949e;--pri:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;}
  *{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif;}
  body{margin:0;background:var(--bg);color:var(--txt);padding:10px;max-width:920px;margin:auto;}
  header{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;}
  .badge{padding:4px 10px;border-radius:999px;font-weight:700;font-size:13px;background:#1f2937;}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(270px,1fr));gap:10px;}
  .card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:12px;}
  h3{margin:0 0 8px;font-size:14px;color:var(--sub);display:flex;justify-content:space-between;}
  .big-row{display:flex;align-items:baseline;justify-content:space-between;margin:6px 0;}
  .gear{font-size:32px;font-weight:900;padding:2px 14px;border-radius:8px;background:var(--pri);color:#051018;}
  .speed{font-size:42px;font-weight:800;font-variant-numeric:tabular-nums;}
  .kv{display:grid;grid-template-columns:1fr 1fr;gap:6px;font-size:13px;margin-top:8px;}
  .kv div{background:#0f141b;padding:6px 8px;border-radius:6px;display:flex;justify-content:space-between;}
  .bar-wrap{height:8px;background:#0f141b;border-radius:4px;overflow:hidden;margin:4px 0 8px;}
  .bar{height:100%;background:var(--pri);transition:width .1s;}
  .btn-row{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px;}
  button{flex:1;min-width:90px;padding:10px;border:none;border-radius:8px;font-weight:700;font-size:13px;cursor:pointer;color:#fff;background:#2563eb;}
  button:active{transform:scale(.97);}
  .btn-err{background:var(--err);} .btn-warn{background:var(--warn);color:#111;} .btn-ok{background:var(--ok);color:#04200e;} .btn-sec{background:#30363d;}
  #joyBox{width:210px;height:210px;margin:8px auto;border-radius:50%;background:radial-gradient(circle,#1f2937 0%,#0b1017 75%);border:2px solid var(--bd);position:relative;touch-action:none;user-select:none;}
  #joyKnob{width:64px;height:64px;border-radius:50%;background:var(--pri);position:absolute;left:73px;top:73px;box-shadow:0 0 18px rgba(56,189,248,.55);}
  .param-row{display:flex;align-items:center;justify-content:space-between;margin:6px 0;font-size:13px;gap:8px;}
  .param-row input[type=number],.param-row select{width:96px;padding:5px;border-radius:6px;border:1px solid var(--bd);background:#0d1117;color:var(--txt);}
  .pill{font-size:11px;padding:2px 7px;border-radius:6px;background:#21262d;color:var(--sub);}
  .alert{color:var(--err);font-weight:700;}
</style>
</head>
<body>
<header>
  <div><b>Ackermann S3</b> <span id="wsState" class="badge">连接中...</span></div>
  <div id="batBox" class="badge">--.-V (--%)</div>
</header>

<div class="grid">
  <!-- 实时仪表盘 -->
  <div class="card">
    <h3>实时仪表盘 <span id="flags" class="pill">OK</span></h3>
    <div class="big-row">
      <div id="gear" class="gear">HOLD</div>
      <div><span id="spd" class="speed">0.0</span> <span style="color:var(--sub)">km/h</span></div>
    </div>
    <div class="kv">
      <div><span>左轮 RPM</span><b id="lrpm">0</b></div>
      <div><span>右轮 RPM</span><b id="rrpm">0</b></div>
      <div><span>方向盘</span><b id="steer">0°</b></div>
      <div><span>里程</span><b id="odo">0.0 m</b></div>
      <div><span>油门 ADC</span><b id="thAdc">0 (0%)</b></div>
      <div><span>刹车 ADC</span><b id="brAdc">0 (0%)</b></div>
    </div>
    <div style="margin-top:8px;font-size:12px;">
      前超声: <b id="fDist">4.00m</b>
      <div class="bar-wrap"><div id="fBar" class="bar" style="width:0%"></div></div>
      后超声: <b id="rDist">4.00m</b>
      <div class="bar-wrap"><div id="rBar" class="bar" style="width:0%;background:var(--warn)"></div></div>
      过弯侧翻风险 (LTR): <b id="ltr">0%</b>
      <div class="bar-wrap"><div id="ltrBar" class="bar" style="width:0%;background:var(--ok)"></div></div>
    </div>
    <div class="btn-row">
      <button class="btn-err" onclick="sendCmd({cmd:'estop',on:true})">急停 E-STOP</button>
      <button class="btn-ok" onclick="sendCmd({cmd:'estop',on:false})">解除急停</button>
      <button class="btn-warn" onclick="sendCmd({cmd:'pivot_toggle'})">原地转向</button>
    </div>
  </div>

  <!-- 手机虚拟摇杆遥控 -->
  <div class="card">
    <h3>虚拟遥控驾驶 <span id="rcBadge" class="pill">未接管</span></h3>
    <div style="font-size:12px;color:var(--sub);margin-bottom:4px;">开启后按住摇杆驾驶；松手即刹停，350ms 断联自动保护；踩物理踏板立即夺回控制权。</div>
    <div class="btn-row">
      <button id="rcToggleBtn" class="btn-sec" onclick="toggleRc()">开启手机遥控</button>
      <button class="btn-sec" onclick="sendCmd({cmd:'clear_fault'})">清除故障</button>
    </div>
    <div id="joyBox"><div id="joyKnob"></div></div>
    <div style="text-align:center;font-size:12px;color:var(--sub)">油门: <b id="rcTh">0%</b> | 转向: <b id="rcSt">0°</b></div>
  </div>

  <!-- 踏板与方向盘一键标定 -->
  <div class="card">
    <h3>非满量程踏板 & 方向盘标定 <span class="pill">存 NVS</span></h3>
    <div style="font-size:12px;color:var(--sub);margin-bottom:8px;">按顺序操作即可适配任意 0.8V~2.9V 非满量程踏板，无需改代码：</div>
    <div class="btn-row">
      <button class="btn-sec" onclick="sendCmd({cmd:'calib',step:'released'})">1.记录松开值</button>
      <button class="btn-sec" onclick="sendCmd({cmd:'calib',step:'th_full'})">2.记录油门满程</button>
      <button class="btn-sec" onclick="sendCmd({cmd:'calib',step:'br_full'})">3.记录刹车满程</button>
      <button class="btn-sec" onclick="sendCmd({cmd:'calib',step:'steer_zero'})">4.方向盘回正归零</button>
      <button class="btn-ok" onclick="sendCmd({cmd:'save_nvs'})">保存到 Flash</button>
    </div>
  </div>

  <!-- 在线热调参 -->
  <div class="card">
    <h3>在线热调参（即时生效）</h3>
    <div class="param-row"><label>虚拟轴距 L (m)</label><input id="p_wb" type="number" step="0.05" value="0.55"></div>
    <div class="param-row"><label>转向 Expo [0~1]</label><input id="p_expo" type="number" step="0.05" value="0.35"></div>
    <div class="param-row"><label>前进最高车速 (m/s)</label><input id="p_vmax" type="number" step="0.2" value="3.2"></div>
    <div class="param-row"><label>倒车最高车速 (m/s)</label><input id="p_vrev" type="number" step="0.1" value="1.0"></div>
    <div class="param-row"><label>匀加速度 (m/s²)</label><input id="p_acc" type="number" step="0.1" value="1.2"></div>
    <div class="param-row"><label>怠速车速 (m/s)</label><input id="p_idle" type="number" step="0.05" value="0.35"></div>
    <div class="param-row"><label>松电门策略</label>
      <select id="p_imode"><option value="0">自动挡怠速爬行</option><option value="1">滑行至停稳</option></select>
    </div>
    <div class="param-row"><label>前超声限速 / 后倒车AEB</label>
      <div><input id="p_fcap" type="checkbox" checked>前限速 <input id="p_raeb" type="checkbox" checked>后AEB</div>
    </div>
    <div class="btn-row">
      <button onclick="applyParams(false)">下发试驾</button>
      <button class="btn-ok" onclick="applyParams(true)">下发并存NVS</button>
    </div>
  </div>
</div>

<script>
let ws, rcEnabled=false, joyX=0, joyY=0, dragging=false;
const $=id=>document.getElementById(id);

function connectWs(){
  const host = location.hostname || '192.168.4.1';
  ws = new WebSocket(`ws://${host}:81/`);
  ws.onopen = ()=>{ $('wsState').textContent='已连接'; $('wsState').style.background='#14532d'; sendCmd({cmd:'get_cfg'}); };
  ws.onclose = ()=>{ $('wsState').textContent='已断开(重连中)'; $('wsState').style.background='#7f1d1d'; rcEnabled=false; updateRcBtn(); setTimeout(connectWs, 1200); };
  ws.onmessage = ev=>{
    try{
      const d = JSON.parse(ev.data);
      if(d.type==='cfg'){
        $('p_wb').value=d.wb; $('p_expo').value=d.expo; $('p_vmax').value=d.vmax;
        $('p_vrev').value=d.vrev; $('p_acc').value=d.acc; $('p_idle').value=d.idle;
        $('p_imode').value=d.imode; $('p_fcap').checked=!!d.fcap; $('p_raeb').checked=!!d.raeb;
        return;
      }
      $('gear').textContent = d.g;
      $('gear').style.background = d.g==='ESTOP'?'#ef4444':(d.g==='PIVOT'?'#f59e0b':(d.g==='R'?'#a855f7':'#38bdf8'));
      $('spd').textContent = Math.abs(d.kmh).toFixed(1);
      $('lrpm').textContent = Math.round(d.lr);
      $('rrpm').textContent = Math.round(d.rr);
      $('steer').textContent = Math.round(d.st)+'°';
      $('odo').textContent = d.odo.toFixed(1)+' m';
      $('thAdc').textContent = `${Math.round(d.ta)} (${Math.round(d.tn*100)}%)`;
      $('brAdc').textContent = `${Math.round(d.ba)} (${Math.round(d.bn*100)}%)`;
      $('batBox').textContent = `${d.bv.toFixed(1)}V (${d.bp}%)`;
      $('fDist').textContent = d.fd.toFixed(2)+'m';
      $('rDist').textContent = d.rd.toFixed(2)+'m';
      $('fBar').style.width = Math.max(0,Math.min(100,(2.0-d.fd)/1.8*100))+'%';
      $('rBar').style.width = Math.max(0,Math.min(100,(2.0-d.rd)/1.8*100))+'%';
      $('ltr').textContent = Math.round(d.ltr)+'%';
      $('ltrBar').style.width = Math.min(100,d.ltr)+'%';
      $('ltrBar').style.background = d.ltr>55?'#ef4444':(d.ltr>35?'#f59e0b':'#22c55e');
      $('rcBadge').textContent = d.wrc ? '遥控接管中' : (rcEnabled?'待命':'未接管');
      const fl=[];
      if(d.raeb) fl.push('后AEB急刹'); if(d.fcap) fl.push('前渐进限速');
      if(d.pf) fl.push('踏板故障'); if(d.ez) fl.push('请归零解锁');
      if(d.lb) fl.push('低电压限速'); if(d.ah) fl.push('自动驻车');
      $('flags').textContent = fl.length ? fl.join(' / ') : '正常';
      $('flags').className = fl.length ? 'pill alert' : 'pill';
    }catch(e){}
  };
}
function sendCmd(obj){ if(ws && ws.readyState===1) ws.send(JSON.stringify(obj)); }
function updateRcBtn(){
  $('rcToggleBtn').textContent = rcEnabled ? '关闭手机遥控' : '开启手机遥控';
  $('rcToggleBtn').className = rcEnabled ? 'btn-warn' : 'btn-sec';
}
function toggleRc(){
  rcEnabled = !rcEnabled; joyX=0; joyY=0; resetKnob(); updateRcBtn();
  sendCmd({cmd:'rc', en:rcEnabled, th:0, st:0, br:false});
}
function applyParams(save){
  sendCmd({
    cmd:'set_cfg', save:save,
    wb:parseFloat($('p_wb').value), expo:parseFloat($('p_expo').value),
    vmax:parseFloat($('p_vmax').value), vrev:parseFloat($('p_vrev').value),
    acc:parseFloat($('p_acc').value), idle:parseFloat($('p_idle').value),
    imode:parseInt($('p_imode').value,10), fcap:$('p_fcap').checked?1:0, raeb:$('p_raeb').checked?1:0
  });
}

// 虚拟摇杆交互（100ms 持续心跳）
const box=$('joyBox'), knob=$('joyKnob');
function resetKnob(){ knob.style.left='73px'; knob.style.top='73px'; $('rcTh').textContent='0%'; $('rcSt').textContent='0°'; }
function handleJoy(cx,cy){
  const r=box.getBoundingClientRect(), dx=cx-(r.left+r.width/2), dy=cy-(r.top+r.height/2);
  const maxR=r.width/2-32, dist=Math.hypot(dx,dy), sc=dist>maxR?maxR/dist:1;
  const nx=dx*sc, ny=dy*sc;
  knob.style.left=(r.width/2-32+nx)+'px'; knob.style.top=(r.height/2-32+ny)+'px';
  joyX = nx/maxR; joyY = -ny/maxR; // 上推为正油门，左推为正左转
  $('rcTh').textContent = Math.round(joyY*100)+'%';
  $('rcSt').textContent = Math.round(-joyX*180)+'°';
}
box.addEventListener('pointerdown',e=>{ dragging=true; box.setPointerCapture(e.pointerId); handleJoy(e.clientX,e.clientY); });
box.addEventListener('pointermove',e=>{ if(dragging) handleJoy(e.clientX,e.clientY); });
const endDrag=()=>{ dragging=false; joyX=0; joyY=0; resetKnob(); if(rcEnabled) sendCmd({cmd:'rc',en:true,th:0,st:0,br:false}); };
box.addEventListener('pointerup',endDrag); box.addEventListener('pointercancel',endDrag);

setInterval(()=>{
  if(rcEnabled && ws && ws.readyState===1){
    sendCmd({cmd:'rc', en:true, th:+joyY.toFixed(3), st:+(-joyX*180).toFixed(1), br:false});
  }
}, 100);

connectWs();
</script>
</body>
</html>
)rawliteral";

} // namespace web
