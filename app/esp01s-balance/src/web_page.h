/* 自动生成，请勿手改。源文件：app/web/index.html
   重新生成：python app/tools/embed_page.py */

#ifndef WEB_PAGE_H
#define WEB_PAGE_H

#include <Arduino.h>

static const char WEB_PAGE[] PROGMEM = R"HTMLPAGE(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover,user-scalable=no">
<meta name="theme-color" content="#0a0e13">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<title>Balance Car</title>
<style>
  :root{
    --bg:#0a0e13; --panel:#141b24; --panel2:#0f151d;
    --line:#22303f; --txt:#e8f1f8; --dim:#7c8fa3;
    --go:#22d3ee; --turn:#f59e0b; --bad:#ef4444; --ok:#34d399;
  }
  *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
  html,body{height:100%;margin:0}
  body{
    background:
      radial-gradient(1200px 600px at 50% -10%, #16202c 0%, transparent 60%),
      var(--bg);
    color:var(--txt);
    font-family:-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
    overflow:hidden; overscroll-behavior:none; touch-action:none;
    user-select:none; -webkit-user-select:none;
  }
  .app{
    height:100vh; height:100dvh; display:flex; flex-direction:column;
    padding:calc(env(safe-area-inset-top) + 10px) 14px calc(env(safe-area-inset-bottom) + 12px);
    gap:10px; min-height:0;
  }

  /* ---------- 顶栏 ---------- */
  header{display:flex;align-items:center;justify-content:space-between;flex:0 0 auto}
  .brand{font-size:15px;font-weight:700;letter-spacing:.14em}
  .brand span{color:var(--go)}
  .link{display:flex;align-items:center;gap:7px;font-size:12px;color:var(--dim);
        background:var(--panel);border:1px solid var(--line);border-radius:99px;padding:6px 11px}
  .link i{width:8px;height:8px;border-radius:50%;background:var(--bad);box-shadow:0 0 8px var(--bad)}
  .link.on i{background:var(--ok);box-shadow:0 0 10px var(--ok)}
  .link.on{color:var(--txt)}

  /* ---------- HUD ---------- */
  .hud{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;flex:0 0 auto}
  .cell{
    background:linear-gradient(180deg,var(--panel) 0%,var(--panel2) 100%);
    border:1px solid var(--line);border-radius:14px;padding:8px 10px;
  }
  .cell label{display:block;font-size:10px;color:var(--dim);letter-spacing:.08em;margin-bottom:2px}
  .cell b{font-size:19px;font-variant-numeric:tabular-nums;font-weight:600}
  .cell small{font-size:10px;color:var(--dim);margin-left:2px}
  #out{color:var(--go)}

  /* ---------- 摇杆区 ---------- */
  footer{display:flex;gap:10px;flex:1 1 auto;min-height:0}
  .pad{
    position:relative; flex:1 1 0; min-width:0;
    background:linear-gradient(180deg,#131a23,#0d131a);
    border:1px solid var(--line); border-radius:20px;
    overflow:hidden; touch-action:none;
    box-shadow:inset 0 1px 0 #ffffff08, 0 10px 30px #0009;
  }
  .pad.active{border-color:#ffffff22}
  .pad::after{ /* 十字准星 */
    content:""; position:absolute; inset:0; pointer-events:none;
    background:
      linear-gradient(var(--line),var(--line)) center/1px 44% no-repeat,
      linear-gradient(var(--line),var(--line)) center/44% 1px no-repeat;
    opacity:.55;
  }
  #padH::after{background:
      linear-gradient(var(--line),var(--line)) center/1px 34% no-repeat,
      linear-gradient(var(--line),var(--line)) center/34% 1px no-repeat}

  .knob{
    position:absolute; width:76px; height:76px; border-radius:50%;
    border:2px solid #ffffff1f; left:50%; top:50%;
    transform:translate(-50%,-50%);
    background:radial-gradient(circle at 35% 30%, #ffffff22, #ffffff08 60%, transparent 70%);
    box-shadow:0 6px 18px #000a, inset 0 0 18px #ffffff10;
    display:flex;align-items:center;justify-content:center;
    font-size:15px;font-weight:600;font-variant-numeric:tabular-nums;
    transition:box-shadow .15s;
  }
  .pad.active .knob{box-shadow:0 8px 26px #000c, inset 0 0 22px #ffffff18}
  #padV .knob{color:var(--go)}
  #padH .knob{color:var(--turn)}

  .cap{position:absolute;font-size:10px;color:var(--dim);letter-spacing:.1em}
  #padV .cap.t{top:10px;left:50%;transform:translateX(-50%)}
  #padV .cap.b{bottom:10px;left:50%;transform:translateX(-50%)}
  #padH .cap.l{left:12px;top:10px}
  #padH .cap.r{right:12px;top:10px}

  .tip{flex:0 0 auto;text-align:center;font-size:11px;color:var(--dim)}
  .tip b{color:var(--txt);font-weight:600}
</style>
</head>
<body>
<div class="app">
  <header>
    <div class="brand">BALANCE<span>·</span>CAR</div>
    <div class="link" id="link"><i></i><b>连接中…</b></div>
  </header>

  <div class="hud">
    <div class="cell"><label>倾角 PITCH</label><b id="pitch">--</b><small>°</small></div>
    <div class="cell"><label>车速 SPEED</label><b id="speed">--</b><small>m/s</small></div>
    <div class="cell"><label>输出 CMD</label><b id="out">0,0</b></div>
  </div>

  <footer>
    <div class="pad" id="padV">
      <div class="cap t">前进</div><div class="cap b">后退</div>
      <div class="knob" id="knobV">0</div>
    </div>
    <div class="pad" id="padH">
      <div class="cap l">左转</div><div class="cap r">右转</div>
      <div class="knob" id="knobH">0</div>
    </div>
  </footer>

  <div class="tip" id="tip">松手自动回中并发送 <b>(0,0)</b> · 断连 0.4 秒后小车自动停车</div>
</div>

<script>
(function(){
  "use strict";

  var DEADZONE = 5;        // 摇杆死区（±5 以内当 0），避免手抖导致车蠕动
  var SEND_MS  = 50;       // 20Hz 发送

  var sp = 0, tu = 0;      // 速度、转向，-100~100
  var ws = null, connected = false, retry = 0;

  var elLink  = document.getElementById('link');
  var elPitch = document.getElementById('pitch');
  var elSpeed = document.getElementById('speed');
  var elOut   = document.getElementById('out');
  var elTip   = document.getElementById('tip');

  /* ---------------- WebSocket ---------------- */
  function wsUrl(){
    // 页面由 ESP-01S 提供时，直接复用它的地址（192.168.4.1）
    var host = location.hostname || '192.168.4.1';
    return 'ws://' + host + ':81';
  }

  function setLink(on, text){
    connected = on;
    elLink.className = 'link' + (on ? ' on' : '');
    elLink.querySelector('b').textContent = text;
  }

  function connect(){
    try { ws = new WebSocket(wsUrl()); } catch(e){ schedule(); return; }
    ws.onopen = function(){
      retry = 0;
      setLink(true, '已连接');
      if (navigator.vibrate) navigator.vibrate(20);
    };
    ws.onclose = function(){
      setLink(false, '未连接');
      schedule();
    };
    ws.onerror = function(){ try{ ws.close(); }catch(e){} };
    ws.onmessage = function(ev){ onTelemetry(ev.data); };
  }

  function schedule(){
    retry = Math.min(retry + 1, 10);
    setTimeout(connect, 300 * retry);
  }

  /* ---------------- 遥测解析 ----------------
     固件发的是 FireWater 文本：  bal:-4.12,0.35,...,0.12
     通道顺序（main.c SendData_Proc）：
       0 pitch°  1 gyro  2 θ̇ref  3 θ̈ref  4 ωref  5 ωL  6 ωR
       7 pitch_acc  8 bias  9 使能  10 速度环目标  11 实际车速           */
  function onTelemetry(line){
    if (typeof line !== 'string') return;
    var i = line.indexOf(':');
    var body = i >= 0 ? line.slice(i + 1) : line;
    var f = body.split(',');
    if (f.length < 12) return;

    var pitch = parseFloat(f[0]);
    var vel   = parseFloat(f[11]);
    var en    = parseFloat(f[9]);

    if (isFinite(pitch)) elPitch.textContent = pitch.toFixed(1);
    if (isFinite(vel))   elSpeed.textContent = (vel >= 0 ? '+' : '') + vel.toFixed(2);

    if (en === 0){
      elTip.innerHTML = '电机未使能 —— 请按小车上的 <b>KEY1</b> 上电后再推摇杆';
      elTip.style.color = 'var(--turn)';
    }else{
      elTip.innerHTML = '松手自动回中并发送 <b>(0,0)</b> · 断连 0.4 秒后小车自动停车';
      elTip.style.color = '';
    }
  }

  /* ---------------- 发送 ---------------- */
  function send(){
    var msg = '(' + sp + ',' + tu + ')';
    if (connected && ws && ws.readyState === 1){
      ws.send(msg);
    }
    elOut.textContent = sp + ',' + tu;
  }
  setInterval(send, SEND_MS);

  function commit(){
    if (Math.abs(sp) < DEADZONE) sp = 0;
    if (Math.abs(tu) < DEADZONE) tu = 0;
    document.getElementById('knobV').textContent = sp;
    document.getElementById('knobH').textContent = tu;
  }

  /* ---------------- 摇杆 ----------------
     axis='y'：竖直摇杆，往上推 = 前进（正）
     axis='x'：水平摇杆，往左推 = 左转（正）
     用 Pointer Events 统一鼠标/触摸，并 setPointerCapture，
     这样手指滑出面板也不会丢事件（否则会一直保持最后的速度，很危险）。 */
  function bindStick(padId, knobId, axis, setter){
    var pad = document.getElementById(padId);
    var knob = document.getElementById(knobId);
    var pid = null;
    var R = 0;             // 最大偏移量（像素），每次按下重新量一次

    function apply(ev){
      var r = pad.getBoundingClientRect();
      var cx = r.left + r.width / 2;
      var cy = r.top + r.height / 2;
      var v;
      if (axis === 'y'){
        R = Math.min(r.height * 0.38, 150);
        v = (cy - ev.clientY) / R;          // 手指在中心上方 = 正
      }else{
        R = Math.min(r.width * 0.38, 150);
        v = (cx - ev.clientX) / R;          // 手指在中心左侧 = 正
      }
      if (v >  1) v =  1;
      if (v < -1) v = -1;
      setter(Math.round(v * 100));

      // 旋钮跟手（只在一个轴上动）
      if (axis === 'y') knob.style.transform = 'translate(-50%,-50%) translateY(' + (-v * R) + 'px)';
      else              knob.style.transform = 'translate(-50%,-50%) translateX(' + (-v * R) + 'px)';
      commit();
    }

    function up(){
      pid = null;
      pad.classList.remove('active');
      if (axis === 'y') knob.style.transform = 'translate(-50%,-50%)';
      else              knob.style.transform = 'translate(-50%,-50%)';
      setter(0);          // 松手立刻归零 —— 这是最重要的一行安全逻辑
      commit();
      send();             // 立刻把 (0,0) 发出去，不等下一个 50ms
    }

    pad.addEventListener('pointerdown', function(ev){
      ev.preventDefault();
      pid = ev.pointerId;
      try { pad.setPointerCapture(pid); } catch(e){}
      pad.classList.add('active');
      apply(ev);
    });
    pad.addEventListener('pointermove', function(ev){
      if (ev.pointerId !== pid) return;
      ev.preventDefault();
      apply(ev);
    });
    pad.addEventListener('pointerup', function(ev){ if (ev.pointerId === pid) up(); });
    pad.addEventListener('pointercancel', function(ev){ if (ev.pointerId === pid) up(); });
    pad.addEventListener('lostpointercapture', function(ev){ if (ev.pointerId === pid) up(); });
    // 防止 iOS 长按选中/弹出菜单
    pad.addEventListener('contextmenu', function(ev){ ev.preventDefault(); });
  }

  bindStick('padV','knobV','y', function(v){ sp = v; });
  bindStick('padH','knobH','x', function(v){ tu = v; });

  /* 页面切到后台 / 息屏时立刻停车，别让车带着最后的速度跑 */
  document.addEventListener('visibilitychange', function(){
    if (document.hidden){ sp = 0; tu = 0; commit(); send(); }
  });
  window.addEventListener('pagehide', function(){ sp = 0; tu = 0; send(); });

  connect();
  commit();
})();
</script>
</body>
</html>

)HTMLPAGE";

#endif /* WEB_PAGE_H */
