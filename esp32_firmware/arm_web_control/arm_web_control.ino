/*
  Dieu khien tay may 5 DOF + gripper bang web (WebSocket) - giao dien Galaxy
  ESP32 + PCA9685, 6 joint = 7 servo (khop vai J2 dung 2 servo)

  Tinh nang moi so voi ban truoc:
    - Giao dien nen ngan ha, thanh truot to, nut +/- chinh tung do
    - Hien thi dien ap / dong / cong suat nguon servo + do thi dong 30 giay
      (can cam bien INA260 - neu chua co, trang web van chay binh thuong, o do tu an)
    - Bao ve qua dong: dong > OC_LIMIT_A lien tuc OC_TIME_MS -> dung chuyen dong, khoa lenh cho den khi bam "Xoa canh bao"
    - Canh bao sut ap (< LOW_V)
    - Nut DUNG (dung chuyen dong tai cho)
    - 4 o luu tu the (P1..P4), luu trong bo nho flash cua ESP32

  Thu vien can cai (Library Manager):
    - "Adafruit PWM Servo Driver Library"
    - "WebSockets" (tac gia Markus Sattler / Links2004)
  (WebServer, WiFi, ESPmDNS, Preferences, Wire co san trong core ESP32;
   cam bien INA260 doc truc tiep qua I2C, khong can them thu vien)

  Noi INA260 (do dong tong cua nguon servo):
    Nguon tong +5V  ->  Vin+ cua INA260
    Vin-            ->  cuc V+ (coc vit) cua PCA9685
    VCC cua INA260 -> 3V3 ESP32, GND -> GND chung, SDA/SCL noi chung voi PCA9685 (GPIO21/22)
    !!! INA260 mac dinh co dia chi 0x40 TRUNG voi PCA9685. Hay han noi jumper A0 sang VS de doi thanh 0x41.

  Giao thuc WebSocket (cong 81), tin nhan dang text:
    j <chi_so_joint> <goc>       dat goc muc tieu, vi du: j 2 95.5
    all <j0> <j1> <j2> <j3> <j4> <j5>  dat dong bo ca 6 khop trong 1 goi
    home | off | stop | clr      ve Home (hoac bat servo) / nha servo / dung tai cho / xoa canh bao
    spd <he_so>                  he so toc do 0.2 .. 2.0
    acc <he_so>                  he so do em / gia toc 0.3 .. 2.0 (cang nho cang em)
    save <0..3> | go <0..3>      luu / goi tu the

  Ban nang cap V2 (Sieu Muot):
    - Noi suy S-Curve / Phanh mem co gioi han gia toc (vel + accel) -> het giat "dung dung"
    - Vi buoc min toi da PCA9685 12-bit (~0.44 do/tick) + lam tron lroundf + chan dt <= 30ms
    - I2C Fast Mode 400 kHz dong bo sat thoi gian 2 servo vai J2 + tat WiFi Sleep giam tre
    - Khoi dong phat ngay AP "RobotArm" trong 0.5s (khong phai cho 12s khi de TEN_WIFI)
*/

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

// ---------------- WiFi ----------------
const char* WIFI_SSID = "TEN_WIFI";
const char* WIFI_PASS = "MAT_KHAU";
const char* AP_SSID   = "RobotArm";     // WiFi du phong do ESP32 tu phat
const char* AP_PASS   = "12345678";

// ---------------- I2C / PCA9685 / INA260 ----------------
#define SDA_PIN 21
#define SCL_PIN 22
#define INA_ADDR 0x41                    // dia chi INA260 sau khi han jumper A0 -> VS
Adafruit_PWMServoDriver pwm(0x40);

// Nguong bao ve (nguon cua ban 5V 10A)
const float    OC_LIMIT_A = 8.0f;        // A: dong vuot nguong nay
const uint32_t OC_TIME_MS = 400;         // ms: ... trong thoi gian nay -> dung
const float    LOW_V      = 4.5f;        // V: sut ap duoi muc nay thi canh bao

// ---------------- Cau hinh servo / joint ----------------
struct ServoCfg {
  uint8_t ch;      // kenh PCA9685
  bool mirror;     // true: dung goc 180 - theta
  float trim;      // do, bu lech rieng
  int minUs;       // xung ung voi 0 do
  int maxUs;       // xung ung voi 180 do
  int lastUs;      // xung cuoi cung da ghi I2C (-1 = chua ghi)
};

struct Joint {
  const char* name;
  uint8_t nServos;       // 1 hoac 2
  ServoCfg servo[2];
  float minA, maxA;      // gioi han goc (do)
  float home;            // goc ve Home
  float speed;           // toc do toi da (do/giay)
  float accel;           // gia toc toi da (do/giay^2) - khoi hanh & phanh em
  float cur, tgt, vel;   // goc hien tai / goc muc tieu / van toc hien tai
};

const int NJ = 6;

// J2 (vai) DA CALIB xong: servo A kenh 1 mirror=false, servo B kenh 2 mirror=true,
//   trim = 0 cho ca hai, xung 500..2500 us, gioi han 20..160 do.
// Da tinh chinh toc do & gia toc (accel) em ai rieng cho tung khop nang/nhe:
Joint joints[NJ] = {
  // name                 n  servos (ch, mirror, trim, minUs, maxUs, lastUs)                             min    max     home   speed  accel   cur    tgt    vel
  {"J1 - Đế xoay",        1, {{0, false, 0.0f, 500, 2500, -1}, {0, false, 0.0f, 500, 2500, -1}},        0.0f,  180.0f, 90.0f, 50.0f,  70.0f, 90.0f, 90.0f, 0.0f},
  {"J2 - Vai (2 servo)",  2, {{1, false, 0.0f, 500, 2500, -1}, {2, true,  0.0f, 500, 2500, -1}},       20.0f,  160.0f, 90.0f, 28.0f,  42.0f, 90.0f, 90.0f, 0.0f},
  {"J3 - Khuỷu",          1, {{3, false, 0.0f, 500, 2500, -1}, {0, false, 0.0f, 500, 2500, -1}},       20.0f,  160.0f, 90.0f, 40.0f,  60.0f, 90.0f, 90.0f, 0.0f},
  {"J4 - Cổ tay 1",       1, {{4, false, 0.0f, 500, 2500, -1}, {0, false, 0.0f, 500, 2500, -1}},        0.0f,  180.0f, 90.0f, 55.0f,  85.0f, 90.0f, 90.0f, 0.0f},
  {"J5 - Cổ tay 2",       1, {{5, false, 0.0f, 500, 2500, -1}, {0, false, 0.0f, 500, 2500, -1}},        0.0f,  180.0f, 90.0f, 60.0f,  95.0f, 90.0f, 90.0f, 0.0f},
  {"J6 - Gripper",        1, {{6, false, 0.0f, 500, 2400, -1}, {0, false, 0.0f, 500, 2400, -1}},       20.0f,  125.0f, 45.0f, 90.0f, 180.0f, 45.0f, 45.0f, 0.0f},
};

// Goc mo / dong gripper da calib dung chieu thuc te (nut Mo/Dong tren web)
const float GRIP_OPEN  = 35.0f;
const float GRIP_CLOSE = 110.0f;

bool  enabled     = false;  // da gui xung toi servo chua
float speedScale  = 1.0f;   // he so toc do chung (0.2 .. 2.0)
float smoothScale = 1.0f;   // he so gia toc / do em (0.3 .. 2.0, cang nho cang em)

// ---------------- Do dien ap / dong (INA260) ----------------
bool     hasIna = false;
float    busV = 0, curA = 0, powW = 0;
uint32_t ocSince = 0;
bool     ocLatched = false;

// ---------------- Tu the luu san ----------------
const int NPOSE = 4;
float pose[NPOSE][NJ];
bool  poseOk[NPOSE];
Preferences prefs;

WebServer server(80);
WebSocketsServer ws(81);

// ---------------- Trang web (HTML + CSS + JS) ----------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#070816">
<title>Galaxy Arm</title>
<style>
:root{--tx:#eceaff;--mu:#9a96c8;--ac1:#7c5cff;--ac2:#2de2e6;--dg:#ff5a6e;--ok:#3df5b0;--card:rgba(22,20,56,.58);--bd:rgba(160,140,255,.25);color-scheme:dark}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0}
body{font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;color:var(--tx);background:#070816;min-height:100vh;padding:18px 14px 40px}
body::before{content:"";position:fixed;inset:0;z-index:-2;
 background:radial-gradient(ellipse 60% 40% at 15% 8%,rgba(124,92,255,.38),transparent 70%),
 radial-gradient(ellipse 55% 40% at 88% 28%,rgba(45,226,230,.2),transparent 70%),
 radial-gradient(ellipse 70% 40% at 50% 105%,rgba(255,80,160,.22),transparent 70%),#070816}
#stars{position:fixed;inset:0;z-index:-1;width:100%;height:100%}
.wrap{max-width:640px;margin:0 auto}
h1{margin:0;font-size:26px;letter-spacing:.5px;font-weight:700;background:linear-gradient(90deg,#c9bcff,#6ff3f5);-webkit-background-clip:text;background-clip:text;color:transparent}
.sub{color:var(--mu);font-size:13px;margin:2px 0 16px;display:flex;align-items:center;gap:8px}
.dot{width:10px;height:10px;border-radius:50%;background:var(--dg);box-shadow:0 0 10px var(--dg)}
.dot.ok{background:var(--ok);box-shadow:0 0 10px var(--ok)}
.card{background:var(--card);border:1px solid var(--bd);border-radius:20px;padding:16px;margin-bottom:14px;backdrop-filter:blur(14px);-webkit-backdrop-filter:blur(14px);box-shadow:0 8px 32px rgba(0,0,0,.35),inset 0 1px 0 rgba(255,255,255,.06)}
.ttl{font-size:12px;letter-spacing:1.4px;text-transform:uppercase;color:var(--mu);margin:0 0 10px}
.btns{display:flex;gap:10px;flex-wrap:wrap}
button{font:inherit;color:var(--tx);cursor:pointer;border:1px solid var(--bd);background:rgba(255,255,255,.06);border-radius:14px;padding:12px 14px;font-size:15px;transition:transform .08s,box-shadow .2s,background .2s}
button:active{transform:scale(.96)}
button:disabled{opacity:.35;cursor:not-allowed;transform:none}
.btns button{flex:1;min-width:104px}
.pri{border:0;background:linear-gradient(135deg,var(--ac1),var(--ac2));color:#0a0a1e;font-weight:700;box-shadow:0 0 18px rgba(124,92,255,.55)}
.dng{border-color:rgba(255,90,110,.6);color:#ffb3bd}
.stop{border:0;background:linear-gradient(135deg,#ff3d5a,#ff8a4c);color:#fff;font-weight:700;box-shadow:0 0 18px rgba(255,61,90,.55)}
.mets{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}
.met{background:rgba(255,255,255,.05);border:1px solid var(--bd);border-radius:14px;padding:10px 8px;text-align:center}
.met small{display:block;color:var(--mu);font-size:11px;letter-spacing:1px;text-transform:uppercase}
.met b{display:block;font-size:26px;margin-top:2px;font-variant-numeric:tabular-nums;background:linear-gradient(90deg,#d7ceff,#7ff6f8);-webkit-background-clip:text;background-clip:text;color:transparent}
.met i{font-style:normal;font-size:12px;color:var(--mu)}
#cv{width:100%;height:90px;display:block;margin-top:12px}
.note{font-size:12px;color:var(--mu);margin-top:8px}
.top{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:6px}
.nm{font-size:15px}
.val{font-size:24px;font-variant-numeric:tabular-nums;color:#fff;text-shadow:0 0 14px rgba(124,92,255,.9)}
.srow{display:flex;align-items:center;gap:10px}
.step{flex:0 0 46px;width:46px;height:46px;padding:0;font-size:22px;border-radius:50%}
.lbl{font-size:12px;color:var(--mu);margin-top:2px;text-align:center}
input[type=range]{-webkit-appearance:none;appearance:none;flex:1;min-width:0;height:48px;margin:0;background:transparent;--p:50%}
input[type=range]::-webkit-slider-runnable-track{height:16px;border-radius:8px;background:linear-gradient(90deg,var(--ac1),var(--ac2)) 0/var(--p) 100% no-repeat,rgba(255,255,255,.14);box-shadow:inset 0 1px 3px rgba(0,0,0,.5)}
input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:34px;height:34px;margin-top:-9px;border-radius:50%;background:radial-gradient(circle at 35% 30%,#fff,#cfc6ff 60%,#8d78ff);border:0;box-shadow:0 0 14px var(--ac1),0 0 30px rgba(45,226,230,.55)}
input[type=range]::-moz-range-track{height:16px;border-radius:8px;background:rgba(255,255,255,.14)}
input[type=range]::-moz-range-progress{height:16px;border-radius:8px;background:linear-gradient(90deg,var(--ac1),var(--ac2))}
input[type=range]::-moz-range-thumb{width:34px;height:34px;border-radius:50%;border:0;background:radial-gradient(circle at 35% 30%,#fff,#cfc6ff 60%,#8d78ff);box-shadow:0 0 14px var(--ac1),0 0 30px rgba(45,226,230,.55)}
input[type=range]:disabled{opacity:.4}
.grip{display:flex;gap:10px;margin-top:10px}
.grip button{flex:1}
.poses{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.pose{background:rgba(255,255,255,.05);border:1px solid var(--bd);border-radius:14px;padding:10px}
.pose .ph{display:flex;align-items:center;gap:8px;margin-bottom:8px;font-weight:700}
.pd{width:9px;height:9px;border-radius:50%;background:rgba(255,255,255,.2)}
.pd.on{background:var(--ac2);box-shadow:0 0 10px var(--ac2)}
.pose .pb{display:flex;gap:8px}
.pose .pb button{flex:1;padding:9px 6px;font-size:14px}
#alert{position:fixed;left:12px;right:12px;top:12px;z-index:10;max-width:616px;margin:0 auto;padding:12px 14px;border-radius:14px;background:rgba(70,10,24,.92);border:1px solid var(--dg);box-shadow:0 0 24px rgba(255,90,110,.5);display:none;align-items:center;gap:10px;justify-content:space-between}
#alert button{flex:0 0 auto;padding:8px 12px;font-size:14px}
</style>
</head>
<body>
<canvas id="stars"></canvas>
<div id="alert"><span id="alertTx"></span><button id="alertBtn">Xóa cảnh báo</button></div>
<div class="wrap">
  <h1>Galaxy Arm</h1>
  <div class="sub"><span class="dot" id="dot"></span><span id="stx">Đang kết nối...</span></div>

  <div class="card">
    <p class="ttl">Nguồn servo</p>
    <div class="mets">
      <div class="met"><small>Điện áp</small><b id="mV">--</b><i>V</i></div>
      <div class="met"><small>Dòng</small><b id="mI">--</b><i>A</i></div>
      <div class="met"><small>Công suất</small><b id="mW">--</b><i>W</i></div>
    </div>
    <canvas id="cv"></canvas>
    <div class="note" id="sens">Chưa có cảm biến INA260. Các chức năng khác vẫn dùng bình thường.</div>
  </div>

  <div class="card">
    <p class="ttl">Điều khiển chung</p>
    <div class="btns">
      <button class="pri" id="bOn">Bật servo (về Home)</button>
      <button id="bHome">Về Home</button>
      <button class="stop" id="bStop">DỪNG</button>
      <button class="dng" id="bOff">Nhả servo</button>
    </div>
    <div class="top" style="margin-top:14px"><span class="nm">Tốc độ chung</span><b class="val" id="vSpd">1.0x</b></div>
    <div class="srow"><input type="range" id="spd" min="0.2" max="2" step="0.1" value="1"></div>
    <div class="top" style="margin-top:12px"><span class="nm">Gia tốc (nhỏ = siêu êm)</span><b class="val" id="vAcc">1.0x</b></div>
    <div class="srow"><input type="range" id="acc" min="0.3" max="2" step="0.1" value="1"></div>
  </div>

  <div id="joints"></div>

  <div class="card">
    <p class="ttl">Tư thế đã lưu</p>
    <div class="poses" id="poses"></div>
  </div>
</div>

<script>
const $=id=>document.getElementById(id);
let ws=null,built=false,on=false,grip={open:35,close:110},lastIdx=-1,ocLim=8,nPose=4;
const pending={};let timer=null;
const hist=[],HMAX=150;

function send(t){if(ws&&ws.readyState===1)ws.send(t);}
function flush(){timer=null;for(const i in pending){send('j '+i+' '+pending[i]);delete pending[i];}}
function queue(i,v){pending[i]=v;if(!timer)timer=setTimeout(flush,40);}
function fill(s){const p=(s.value-s.min)/(s.max-s.min)*100;s.style.setProperty('--p',p+'%');}

function setStatus(ok){
  $('dot').className='dot'+(ok?' ok':'');
  $('stx').textContent=ok?(on?'Đã kết nối · servo đang bật':'Đã kết nối · servo đang tắt'):'Mất kết nối, đang thử lại...';
}

function setJoint(i,v){
  const s=$('s'+i);v=Math.max(+s.min,Math.min(+s.max,+v));
  s.value=v;fill(s);$('v'+i).textContent=Math.round(v)+'°';queue(i,v);
}

function build(m){
  const box=$('joints');box.innerHTML='';lastIdx=m.j.length-1;
  m.j.forEach((j,i)=>{
    const d=document.createElement('div');d.className='card';
    let h='<div class="top"><span class="nm">'+j.n+'</span><b class="val" id="v'+i+'">'+Math.round(j.t)+'°</b></div>'+
      '<div class="srow"><button class="step" data-i="'+i+'" data-d="-1">−</button>'+
      '<input type="range" id="s'+i+'" min="'+j.min+'" max="'+j.max+'" step="1" value="'+j.t+'">'+
      '<button class="step" data-i="'+i+'" data-d="1">+</button></div>'+
      '<div class="lbl">Giới hạn '+j.min+'° – '+j.max+'°</div>';
    if(i===lastIdx)h+='<div class="grip"><button id="gOpen">Mở gripper</button><button id="gClose">Đóng gripper</button></div>';
    d.innerHTML=h;box.appendChild(d);
    const s=d.querySelector('input');
    s.addEventListener('input',e=>{$('v'+i).textContent=e.target.value+'°';fill(e.target);queue(i,e.target.value);});
    d.querySelectorAll('.step').forEach(b=>b.onclick=()=>setJoint(i,+$('s'+i).value+(+b.dataset.d)));
  });
  $('gOpen').onclick=()=>setJoint(lastIdx,grip.open);
  $('gClose').onclick=()=>setJoint(lastIdx,grip.close);

  const pb=$('poses');pb.innerHTML='';
  for(let p=0;p<nPose;p++){
    const d=document.createElement('div');d.className='pose';
    d.innerHTML='<div class="ph"><span class="pd" id="pd'+p+'"></span>P'+(p+1)+'</div>'+
      '<div class="pb"><button id="pg'+p+'">Đến</button><button id="ps'+p+'">Lưu</button></div>';
    pb.appendChild(d);
    $('pg'+p).onclick=()=>send('go '+p);
    $('ps'+p).onclick=()=>send('save '+p);
  }
}

function apply(m){
  on=m.on;grip=m.grip;ocLim=m.lim;nPose=m.poses.length;
  if(!built){build(m);built=true;}
  m.j.forEach((j,i)=>{
    const s=$('s'+i);s.value=j.t;fill(s);s.disabled=!on;
    $('v'+i).textContent=Math.round(j.t)+'°';
    document.querySelectorAll('.step[data-i="'+i+'"]').forEach(b=>b.disabled=!on);
  });
  $('gOpen').disabled=!on;$('gClose').disabled=!on;
  $('bOn').disabled=on;$('bHome').disabled=!on;$('bOff').disabled=!on;$('bStop').disabled=!on;
  m.poses.forEach((ok,p)=>{$('pd'+p).className='pd'+(ok?' on':'');$('pg'+p).disabled=!(on&&ok);$('ps'+p).disabled=!on;});
  $('spd').value=m.spd;fill($('spd'));$('vSpd').textContent=Number(m.spd).toFixed(1)+'x';
  if(m.acc!==undefined){$('acc').value=m.acc;fill($('acc'));$('vAcc').textContent=Number(m.acc).toFixed(1)+'x';}
  setStatus(true);
}

function draw(){
  const c=$('cv'),dpr=window.devicePixelRatio||1,w=c.clientWidth*dpr,h=90*dpr;
  if(c.width!==w)c.width=w;if(c.height!==h)c.height=h;
  const x=c.getContext('2d');x.clearRect(0,0,w,h);
  const max=Math.max(ocLim*1.15,2);
  x.strokeStyle='rgba(255,255,255,.08)';x.lineWidth=1;
  for(let k=1;k<4;k++){const y=h*k/4;x.beginPath();x.moveTo(0,y);x.lineTo(w,y);x.stroke();}
  x.strokeStyle='rgba(255,90,110,.7)';x.setLineDash([6*dpr,6*dpr]);
  const yl=h-ocLim/max*h;x.beginPath();x.moveTo(0,yl);x.lineTo(w,yl);x.stroke();x.setLineDash([]);
  if(hist.length<2)return;
  const g=x.createLinearGradient(0,0,w,0);g.addColorStop(0,'#7c5cff');g.addColorStop(1,'#2de2e6');
  x.strokeStyle=g;x.lineWidth=2.5*dpr;x.lineJoin='round';x.beginPath();
  hist.forEach((v,k)=>{const px=k/(HMAX-1)*w,py=h-Math.min(v,max)/max*h;k?x.lineTo(px,py):x.moveTo(px,py);});
  x.stroke();
}

function tel(m){
  $('sens').style.display=m.has?'none':'block';
  if(m.has){
    $('mV').textContent=m.v.toFixed(2);$('mI').textContent=m.i.toFixed(2);$('mW').textContent=m.w.toFixed(1);
    hist.push(m.i);if(hist.length>HMAX)hist.shift();
  }
  draw();
  const a=$('alert');
  if(m.oc){a.style.display='flex';$('alertTx').textContent='Quá dòng! Đã dừng chuyển động. Kiểm tra cơ khí rồi xóa cảnh báo.';$('alertBtn').style.display='';}
  else if(m.lv){a.style.display='flex';$('alertTx').textContent='Điện áp nguồn thấp, servo có thể yếu hoặc reset.';$('alertBtn').style.display='none';}
  else a.style.display='none';
}

function connect(){
  ws=new WebSocket('ws://'+location.hostname+':81/');
  ws.onopen=()=>setStatus(true);
  ws.onclose=()=>{setStatus(false);setTimeout(connect,1000);};
  ws.onmessage=e=>{try{const m=JSON.parse(e.data);m.tel?tel(m):apply(m);}catch(err){}};
}

$('bOn').onclick=()=>send('home');
$('bHome').onclick=()=>send('home');
$('bOff').onclick=()=>send('off');
$('bStop').onclick=()=>send('stop');
$('alertBtn').onclick=()=>send('clr');
$('spd').addEventListener('input',e=>{fill(e.target);$('vSpd').textContent=Number(e.target.value).toFixed(1)+'x';send('spd '+e.target.value);});
$('acc').addEventListener('input',e=>{fill(e.target);$('vAcc').textContent=Number(e.target.value).toFixed(1)+'x';send('acc '+e.target.value);});
addEventListener('resize',draw);
connect();

(function(){
  const c=$('stars'),x=c.getContext('2d');let W,H,S=[];
  const reduce=matchMedia('(prefers-reduced-motion: reduce)').matches;
  function init(){W=c.width=innerWidth;H=c.height=innerHeight;S=[];
    const n=Math.floor(W*H/9000);
    for(let i=0;i<n;i++)S.push({x:Math.random()*W,y:Math.random()*H,r:Math.random()*1.4+.2,a:Math.random()*6.28,v:Math.random()*.02+.004,d:Math.random()*.12+.03});}
  function f(){
    x.clearRect(0,0,W,H);
    for(const s of S){
      s.a+=s.v;const o=.35+.65*Math.abs(Math.sin(s.a));
      x.fillStyle='rgba(255,255,255,'+o.toFixed(2)+')';
      x.beginPath();x.arc(s.x,s.y,s.r,0,6.283);x.fill();
      if(!reduce){s.y+=s.d;if(s.y>H){s.y=0;s.x=Math.random()*W;}}
    }
    if(!reduce)requestAnimationFrame(f);
  }
  addEventListener('resize',()=>{init();if(reduce)f();});
  init();f();
})();
</script>
</body>
</html>
)rawliteral";

// ---------------- INA260 (doc truc tiep qua I2C) ----------------
bool inaRead16(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)INA_ADDR, (uint8_t)2) != 2) return false;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  val = (hi << 8) | lo;
  return true;
}

bool inaWrite16(uint8_t reg, uint16_t v) {
  Wire.beginTransmission(INA_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(v >> 8));
  Wire.write((uint8_t)(v & 0xFF));
  return Wire.endTransmission() == 0;
}

void inaInit() {
  uint16_t id = 0;
  if (inaRead16(0xFE, id) && id == 0x5449) {   // 0x5449 = "TI"
    inaWrite16(0x00, 0x6527);                   // trung binh 16 mau, che do lien tuc
    hasIna = true;
    Serial.println("Tim thay INA260 o 0x41.");
  } else {
    hasIna = false;
    Serial.println("Khong thay INA260 (0x41) - bo qua hien thi dien ap/dong.");
  }
}

// ---------------- Dieu khien servo (vi buoc 12-bit + S-Curve sieu muot) ----------------
uint32_t lastMotionUs = 0;

void resetMotionClock() {
  lastMotionUs = micros();
}

void writeServo(ServoCfg &s, float theta, bool force) {
  float a = s.mirror ? (180.0f - theta) : theta;
  a = constrain(a + s.trim, 0.0f, 180.0f);
  // Lam tron lroundf de vi buoc PCA9685 deu 100% (~0.44 do/tick)
  int us = (int)lroundf(s.minUs + (a / 180.0f) * (s.maxUs - s.minUs));
  // Chi ghi I2C khi xung thay doi >= 3 us (hoac khi bat buoc luc ha canh/bat servo)
  if (!force && s.lastUs >= 0 && abs(us - s.lastUs) < 3) return;
  s.lastUs = us;
  pwm.writeMicroseconds(s.ch, us);
}

// Ghi tat ca servo cua 1 joint trong cung mot lan (J2: 2 servo dong bo tai 400 kHz I2C)
void writeJoint(int i, bool force) {
  Joint &j = joints[i];
  for (int k = 0; k < j.nServos; k++) writeServo(j.servo[k], j.cur, force);
}

void enableServos() {
  // Dua tung joint ve Home, cach nhau 150 ms de tranh dong khoi dong qua lon
  for (int i = 0; i < NJ; i++) {
    joints[i].cur = joints[i].tgt = joints[i].home;
    joints[i].vel = 0.0f;
    for (int k = 0; k < joints[i].nServos; k++) joints[i].servo[k].lastUs = -1;
    writeJoint(i, true);
    delay(150);
  }
  enabled = true;
  resetMotionClock();
}

void releaseServos() {
  for (int i = 0; i < NJ; i++) {
    joints[i].vel = 0.0f;
    for (int k = 0; k < joints[i].nServos; k++) {
      joints[i].servo[k].lastUs = -1;
      pwm.setPWM(joints[i].servo[k].ch, 0, 4096);   // tat han xung
    }
  }
  enabled = false;
  ocLatched = false;
  ocSince = 0;
}

// Dung tai cho: dat muc tieu = vi tri hien tai, xoa van toc
void freezeMotion() {
  for (int i = 0; i < NJ; i++) {
    joints[i].tgt = joints[i].cur;
    joints[i].vel = 0.0f;
  }
}

// Chuyen dong sieu muot (S-Curve / Phanh mem): dung nhip 50 Hz (20 ms) dong bo PCA9685
void updateMotion() {
  uint32_t nowUs = micros();
  if (lastMotionUs == 0) {
    lastMotionUs = nowUs;
    return;
  }
  uint32_t elapsedUs = nowUs - lastMotionUs;
  if (elapsedUs < 20000UL) return;
  lastMotionUs = nowUs;

  if (!enabled) return;

  // Chan dt toi da 30 ms -> triet tieu giat nhay goc khi Wi-Fi / WebSocket bi tre
  float dt = (float)elapsedUs * 1e-6f;
  if (dt > 0.030f) dt = 0.030f;

  const float SOFT_ZONE = 4.0f;   // Vung giam toc mu sieu em cuoi hanh trinh (do)

  for (int i = 0; i < NJ; i++) {
    Joint &j = joints[i];
    float err = j.tgt - j.cur;
    float absErr = fabsf(err);

    // Da ve sat dich va toc do da ha gan 0 -> khoa chuan dich
    if (absErr < 0.06f && fabsf(j.vel) < 0.8f) {
      if (absErr > 0.001f || fabsf(j.vel) > 0.001f) {
        j.cur = j.tgt;
        j.vel = 0.0f;
        writeJoint(i, true);
      }
      continue;
    }

    float maxV = j.speed * speedScale;
    float acc  = j.accel * smoothScale * speedScale;
    if (acc < 10.0f) acc = 10.0f;

    // Duong cong van toc phanh mem (parabol + giam toc mu -> 0 overshoot, khong rung)
    float desiredVel;
    if (absErr <= SOFT_ZONE) {
      float vEdge = fminf(sqrtf(1.4f * acc * SOFT_ZONE), maxV);
      desiredVel = (err / SOFT_ZONE) * vEdge;
    } else {
      float vMag = fminf(sqrtf(1.4f * acc * absErr), maxV);
      desiredVel = (err > 0.0f) ? vMag : -vMag;
    }

    // Gioi han gia toc (khoi hanh tu tu, khong giat cuc "dung dung")
    float maxDv = acc * dt;
    float dv = desiredVel - j.vel;
    if (dv >  maxDv) dv =  maxDv;
    if (dv < -maxDv) dv = -maxDv;
    j.vel += dv;

    // Tich phan vi buoc vi tri
    float step = j.vel * dt;
    if (fabsf(step) >= absErr && (step * err > 0.0f)) {
      j.cur = j.tgt;
      j.vel = 0.0f;
      writeJoint(i, true);
    } else {
      j.cur += step;
      writeJoint(i, false);
    }
  }
}

// ---------------- Tu the ----------------
void loadPoses() {
  prefs.begin("arm", false);
  for (int p = 0; p < NPOSE; p++) {
    String k = "p" + String(p);
    if (prefs.getBytesLength(k.c_str()) == sizeof(pose[p])) {
      prefs.getBytes(k.c_str(), pose[p], sizeof(pose[p]));
      poseOk[p] = true;
    } else {
      poseOk[p] = false;
    }
  }
  prefs.end();
}

void savePose(int p) {
  for (int j = 0; j < NJ; j++) pose[p][j] = joints[j].tgt;
  poseOk[p] = true;
  String k = "p" + String(p);
  prefs.begin("arm", false);
  prefs.putBytes(k.c_str(), pose[p], sizeof(pose[p]));
  prefs.end();
}

void goPose(int p) {
  if (!enabled || !poseOk[p]) return;
  for (int j = 0; j < NJ; j++) joints[j].tgt = constrain(pose[p][j], joints[j].minA, joints[j].maxA);
}

// ---------------- WebSocket ----------------
String stateJson() {
  String s = "{\"on\":";
  s += enabled ? "true" : "false";
  s += ",\"spd\":" + String(speedScale, 2);
  s += ",\"acc\":" + String(smoothScale, 2);
  s += ",\"lim\":" + String(OC_LIMIT_A, 1);
  s += ",\"grip\":{\"open\":" + String(GRIP_OPEN, 0) + ",\"close\":" + String(GRIP_CLOSE, 0) + "}";
  s += ",\"poses\":[";
  for (int p = 0; p < NPOSE; p++) {
    if (p) s += ",";
    s += poseOk[p] ? "true" : "false";
  }
  s += "],\"j\":[";
  for (int i = 0; i < NJ; i++) {
    if (i) s += ",";
    s += "{\"n\":\"" + String(joints[i].name) + "\"";
    s += ",\"min\":" + String(joints[i].minA, 0);
    s += ",\"max\":" + String(joints[i].maxA, 0);
    s += ",\"home\":" + String(joints[i].home, 0);
    s += ",\"t\":" + String(joints[i].tgt, 1) + "}";
  }
  s += "]}";
  return s;
}

void broadcastState() {
  String s = stateJson();
  ws.broadcastTXT(s);
}

void sendTelemetry() {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 200) return;
  last = now;
  if (ws.connectedClients() == 0) return;

  bool lowV = enabled && hasIna && busV < LOW_V;
  String s = "{\"tel\":1,\"has\":";
  s += hasIna ? "true" : "false";
  s += ",\"v\":" + String(busV, 2);
  s += ",\"i\":" + String(curA, 2);
  s += ",\"w\":" + String(powW, 1);
  s += ",\"oc\":";
  s += ocLatched ? "true" : "false";
  s += ",\"lv\":";
  s += lowV ? "true" : "false";
  s += "}";
  ws.broadcastTXT(s);
}

void updatePower() {
  static uint32_t last = 0;
  if (!hasIna) return;
  uint32_t now = millis();
  if (now - last < 100) return;
  last = now;

  uint16_t rawV, rawI;
  if (!inaRead16(0x02, rawV) || !inaRead16(0x01, rawI)) return;
  busV = rawV * 0.00125f;                       // 1.25 mV / LSB
  curA = fabsf((int16_t)rawI * 0.00125f);       // 1.25 mA / LSB
  powW = busV * curA;

  // Bao ve qua dong
  if (enabled && !ocLatched && curA > OC_LIMIT_A) {
    if (ocSince == 0) ocSince = now;
    else if (now - ocSince > OC_TIME_MS) {
      ocLatched = true;
      freezeMotion();
      broadcastState();
      Serial.println("QUA DONG - da dung chuyen dong.");
    }
  } else if (curA <= OC_LIMIT_A) {
    ocSince = 0;
  }
}

void handleCmd(const String &c) {
  int i, n;
  float v, a0, a1, a2, a3, a4, a5;
  if (sscanf(c.c_str(), "all %f %f %f %f %f %f", &a0, &a1, &a2, &a3, &a4, &a5) == 6) {
    if (!enabled || ocLatched) return;
    float vals[NJ] = {a0, a1, a2, a3, a4, a5};
    for (int k = 0; k < NJ; k++) joints[k].tgt = constrain(vals[k], joints[k].minA, joints[k].maxA);
  } else if (sscanf(c.c_str(), "j %d %f", &i, &v) == 2) {
    if (!enabled || ocLatched || i < 0 || i >= NJ) return;
    joints[i].tgt = constrain(v, joints[i].minA, joints[i].maxA);
  } else if (c == "home") {
    if (ocLatched) return;
    if (!enabled) {
      enableServos();
    } else {
      for (int k = 0; k < NJ; k++) joints[k].tgt = joints[k].home;
    }
    broadcastState();
  } else if (c == "off") {
    releaseServos();
    broadcastState();
  } else if (c == "stop") {
    freezeMotion();
    broadcastState();
  } else if (c == "clr") {
    ocLatched = false;
    ocSince = 0;
    broadcastState();
  } else if (sscanf(c.c_str(), "spd %f", &v) == 1) {
    speedScale = constrain(v, 0.2f, 2.0f);
  } else if (sscanf(c.c_str(), "acc %f", &v) == 1) {
    smoothScale = constrain(v, 0.3f, 2.0f);
  } else if (sscanf(c.c_str(), "save %d", &n) == 1) {
    if (enabled && n >= 0 && n < NPOSE) {
      savePose(n);
      broadcastState();
    }
  } else if (sscanf(c.c_str(), "go %d", &n) == 1) {
    if (!ocLatched && n >= 0 && n < NPOSE) {
      goPose(n);
      broadcastState();
    }
  }
}

void onWs(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) {
    String s = stateJson();
    ws.sendTXT(num, s);
  } else if (type == WStype_TEXT) {
    String cmd;
    cmd.reserve(length + 1);
    for (size_t k = 0; k < length; k++) cmd += (char)payload[k];
    cmd.trim();
    handleCmd(cmd);
  }
}

// ---------------- WiFi ----------------
void startWiFi() {
  bool hasStaCfg = (strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "TEN_WIFI") != 0);
  if (hasStaCfg) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("Dang ket noi WiFi");
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("Da ket noi. Mo: http://");
      Serial.println(WiFi.localIP());
      return;
    }
  }
  // Phat ngay AP "RobotArm" trong 0.5s (khong cho 12s vo ich)
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("Dang phat WiFi '");
  Serial.print(AP_SSID);
  Serial.print("' (mat khau ");
  Serial.print(AP_PASS);
  Serial.print("). Mo: http://");
  Serial.println(WiFi.softAPIP());
}

void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);   // I2C Fast Mode 400 kHz -> cap nhat 7 servo nhanh gap 4 lan, dong bo J2
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  delay(10);

  inaInit();
  loadPoses();

  startWiFi();
  if (MDNS.begin("robotarm")) Serial.println("Hoac mo: http://robotarm.local");

  server.on("/", []() { server.send_P(200, "text/html; charset=utf-8", INDEX_HTML); });
  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();

  ws.begin();
  ws.onEvent(onWs);
  Serial.println("San sang. Servo chua bat - bam 'Bat servo' tren web.");
}

void loop() {
  ws.loop();
  server.handleClient();
  updateMotion();
  updatePower();
  sendTelemetry();
}
