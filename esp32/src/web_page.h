// Bench page served at "/". The board sends one thing per request: GET /frame = the grey picture as JPEG with the
// tracker's result (JSON) appended after the JPEG's end marker, so picture and overlay always belong together and the
// browser draws the overlay itself (the board only encodes the JPEG).
#pragma once
#include <pgmspace.h>

static const char PAGE[] PROGMEM = R"HTML(<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Tracer ESP32-CAM</title>
<style>
:root{--bg:#14161a;--fg:#e8eaed;--mut:#9aa0a6;--card:#1e2126;--acc:#4da3ff;--ok:#3ddc84;--bad:#ff5c5c}
@media (prefers-color-scheme:light){:root{--bg:#f4f5f7;--fg:#1c1e21;--mut:#5f6368;--card:#fff;--acc:#1a73e8;--ok:#188038;--bad:#d93025}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 system-ui,sans-serif}
main{max-width:1100px;margin:0 auto;padding:12px 16px;display:grid;gap:12px;grid-template-columns:minmax(0,660px) minmax(280px,1fr)}
@media (max-width:860px){main{grid-template-columns:1fr}}
.card{background:var(--card);border-radius:10px;padding:12px}
h1{font-size:16px;margin:0 0 8px}h2{font-size:13px;margin:12px 0 6px;color:var(--mut);font-weight:600}
canvas{width:100%;height:auto;display:block;border-radius:6px;background:#000;image-rendering:pixelated}
.stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(110px,1fr));gap:6px;margin-top:8px}
.stat{background:var(--bg);border-radius:6px;padding:6px 8px}.stat b{display:block;font-size:18px;font-variant-numeric:tabular-nums}
.stat span{color:var(--mut);font-size:11px}
.row{display:grid;grid-template-columns:130px 1fr 54px;gap:6px;align-items:center;margin:3px 0}
.row label{color:var(--mut);font-size:12px}.row output{text-align:right;font-variant-numeric:tabular-nums;font-size:12px}
input[type=range]{width:100%}button,select{font:inherit;padding:5px 10px;border-radius:6px;border:1px solid var(--mut);background:var(--card);color:var(--fg);cursor:pointer}
button.p{background:var(--acc);border-color:var(--acc);color:#fff}
.bar{height:10px;background:var(--bg);border-radius:5px;position:relative;margin-top:6px}.bar i{position:absolute;top:0;bottom:0;width:4px;margin-left:-2px;background:var(--acc);border-radius:2px}
.bar:before{content:"";position:absolute;left:50%;top:-2px;bottom:-2px;width:1px;background:var(--mut)}
.lost{color:var(--bad)}.ok{color:var(--ok)}
.tools{display:flex;gap:8px;flex-wrap:wrap;margin-top:8px;align-items:center}
</style></head><body><main>
<section class="card">
  <h1>라인 트래커 <small id="net" style="color:var(--mut);font-weight:400"></small></h1>
  <canvas id="cv" width="640" height="480"></canvas>
  <div class="bar" title="오차 (왼쪽 -1 … 오른쪽 +1)"><i id="errbar" style="left:50%"></i></div>
  <div class="stats">
    <div class="stat"><span>상태</span><b id="s-state">-</b></div>
    <div class="stat"><span>오차 err</span><b id="s-err">-</b></div>
    <div class="stat"><span>방향 heading</span><b id="s-head">-</b></div>
    <div class="stat"><span>곡률 curv</span><b id="s-curv">-</b></div>
    <div class="stat"><span>코너 corner</span><b id="s-corner">-</b></div>
    <div class="stat"><span>트래커 ms</span><b id="s-ms">-</b></div>
    <div class="stat"><span>처리 fps</span><b id="s-fps">-</b></div>
    <div class="stat"><span>화면 fps</span><b id="s-vfps">-</b></div>
  </div>
  <div class="tools">
    <label>영상 최대 <select id="vmax"><option value="0">끔(숫자만)</option><option value="2">2 fps</option><option value="5">5 fps</option><option value="10" selected>10 fps</option><option value="30">제한 없음</option></select></label>
    <label><input type="checkbox" id="ov" checked> 겹쳐 그리기</label>
    <span id="msg" style="color:var(--mut)"></span>
  </div>
</section>
<section class="card">
  <h1>설정</h1>
  <div class="tools" style="margin:0 0 6px"><button class="p" id="save">저장(플래시)</button><button id="reset">기본값</button></div>
  <div id="params"></div>
  <h1 style="margin-top:16px">Wi-Fi</h1>
  <div id="wnow" style="color:var(--mut);margin-bottom:6px"></div>
  <div id="wlist"></div>
  <div class="row" style="grid-template-columns:1fr 1fr auto"><input id="wssid" placeholder="이름 (SSID)" autocomplete="off"><input id="wpass" type="password" placeholder="비밀번호 (없으면 비움)" autocomplete="new-password"><button class="p" id="wadd">추가</button></div>
  <div class="tools"><button id="wboot">다시 시작 (적용)</button><span id="wmsg" style="color:var(--mut)"></span></div>
  <div style="color:var(--mut);font-size:12px;margin-top:6px">여러 개를 저장해 두면 켤 때 신호가 가장 센 곳에 붙습니다(최대 5개). 이 페이지는 암호화되지 않은 HTTP입니다. 믿는 네트워크에서만 입력하세요.</div>
</section>
</main>
<script>
const $=id=>document.getElementById(id);
const LBL={LINE_MODE:'선 종류 (0 어두운 선, 2 밝은 선)',LINE_MIN_Y:'밝은선: 최소 밝기',ROI_TOP:'탐색창 위',ROI_BOTTOM:'탐색창 아래',ROI_LEFT:'탐색창 왼쪽 여백',ROI_RIGHT:'탐색창 오른쪽 여백',
TOPHAT_K:'TOPHAT_K (선보다 넓게)',MIN_AREA:'MIN_AREA',MIN_CONTRAST:'MIN_CONTRAST',THRESH_FRAC:'THRESH_FRAC',LOOKAHEAD:'LOOKAHEAD',COAST_S:'COAST_S (끊김 유지 s)',
BANDS:'BANDS (띠 수)',SIDE_BANDS:'SIDE_BANDS',EDGE_W:'EDGE_W',TRACK_GATE:'TRACK_GATE',EDGE_HOLD_S:'EDGE_HOLD_S',
AUTO_EXP:'자동 노출 (1 켬)',EXPOSURE:'노출 (수동)',GAIN:'게인 (수동)',VFLIP:'상하 뒤집기',HFLIP:'좌우 뒤집기',JPEG_Q:'JPEG 품질'};
const GRP={line:'선 인식',roi:'탐색창',cam:'카메라'};
let defs=[],busy=false,vcount=0,vt=performance.now();
async function loadParams(){
  defs=await (await fetch('/api/params')).json();
  const box=$('params');box.innerHTML='';let last='';
  for(const d of defs){
    if(d.g!==last){last=d.g;const h=document.createElement('h2');h.textContent=GRP[d.g]||d.g;box.appendChild(h)}
    const r=document.createElement('div');r.className='row';
    r.innerHTML=`<label for="p-${d.n}">${LBL[d.n]||d.n}</label><input type="range" id="p-${d.n}" min="${d.lo}" max="${d.hi}" step="${d.s}" value="${d.v}"><output id="o-${d.n}">${d.v}</output>`;
    box.appendChild(r);
    const inp=r.querySelector('input');
    inp.oninput=()=>{$('o-'+d.n).textContent=inp.value};
    inp.onchange=async()=>{const q=d.n+'='+inp.value;const j=await (await fetch('/api/set?'+q)).json();$('o-'+d.n).textContent=j.v&&j.v[d.n]!==undefined?j.v[d.n]:inp.value}
  }
}
$('save').onclick=async()=>{const j=await (await fetch('/api/save')).json();$('msg').textContent=j.ok?'저장됨':'저장 실패'};
$('reset').onclick=async()=>{await fetch('/api/reset');await loadParams()};
const cv=$('cv'),cx=cv.getContext('2d');
function draw(bmp,s){
  const k=2;cx.clearRect(0,0,640,480);
  if(bmp)cx.drawImage(bmp,0,0,640,480);else{cx.fillStyle='#000';cx.fillRect(0,0,640,480)}
  if(!$('ov').checked||!s)return;
  cx.lineWidth=2;cx.setLineDash([6,4]);cx.strokeStyle='rgba(255,215,0,.8)';
  const [x0,y0,x1,y1]=s.roi;cx.strokeRect(x0*k,y0*k,(x1-x0)*k,(y1-y0)*k);cx.setLineDash([]);
  cx.strokeStyle='rgba(255,255,255,.35)';cx.beginPath();cx.moveTo(320,0);cx.lineTo(320,480);cx.stroke();
  if(s.path&&s.path.length){cx.strokeStyle='#3ddc84';cx.lineWidth=3;cx.beginPath();s.path.forEach((p,i)=>i?cx.lineTo(p[0]*k,p[1]*k):cx.moveTo(p[0]*k,p[1]*k));cx.stroke()}
  if(s.pts){cx.fillStyle='#ff8a3d';for(const p of s.pts){cx.beginPath();cx.arc(p[0]*k,p[1]*k,4,0,7);cx.fill()}}
  if(s.target){const[tx,ty]=[s.target[0]*k,s.target[1]*k];cx.strokeStyle='#ff3b6b';cx.lineWidth=3;cx.beginPath();cx.arc(tx,ty,10,0,7);cx.moveTo(tx-16,ty);cx.lineTo(tx+16,ty);cx.moveTo(tx,ty-16);cx.lineTo(tx,ty+16);cx.stroke()}
}
function show(s){
  const st=$('s-state');
  if(s.lost){st.textContent='선 없음';st.className='lost'}else if(s.coast){st.textContent='끊김 유지';st.className=''}else if(s.edge){st.textContent=s.edge<0?'왼쪽 급코너':'오른쪽 급코너';st.className='ok'}else{st.textContent='추적 중';st.className='ok'}
  $('s-err').textContent=s.lost?'-':s.err.toFixed(3);
  $('s-head').textContent=s.lost?'-':s.heading.toFixed(2);
  $('s-curv').textContent=s.lost?'-':s.curv.toFixed(2);
  $('s-corner').textContent=s.lost?'-':s.corner.toFixed(2);
  $('s-ms').textContent=s.ms.toFixed(1);$('s-fps').textContent=s.fps.toFixed(1);
  $('errbar').style.left=(50+50*(s.lost?0:s.err))+'%';
  $('net').textContent=`· heap ${(s.heap/1024)|0}K · psram ${(s.psram/1024)|0}K · rssi ${s.rssi}`;
}
function parse(buf){
  const u=new Uint8Array(buf);
  if(u[0]===0x7B)return[null,JSON.parse(new TextDecoder().decode(u))];     // no picture, JSON only
  let e=u.length-1;while(e>0&&!(u[e-1]===0xFF&&u[e]===0xD9))e--;
  return[u.subarray(0,e+1),JSON.parse(new TextDecoder().decode(u.subarray(e+1)))];
}
async function tick(){
  const vmax=+$('vmax').value,t0=performance.now();
  try{
    const r=await fetch(vmax?'/frame':'/state',{cache:'no-store'});
    const [jpg,s]=parse(await r.arrayBuffer());
    let bmp=null;if(jpg)bmp=await createImageBitmap(new Blob([jpg],{type:'image/jpeg'}));
    draw(bmp,s);show(s);vcount++;
    const now=performance.now();if(now-vt>1000){$('s-vfps').textContent=(vcount*1000/(now-vt)).toFixed(1);vcount=0;vt=now}
    $('msg').textContent='';
  }catch(e){$('msg').textContent='연결 끊김, 다시 시도 중…'}
  const gap=vmax?Math.max(0,1000/vmax-(performance.now()-t0)):250;
  setTimeout(tick,vmax?gap:250);
}
const post=(u,b)=>fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b}).then(r=>r.json());
async function loadWifi(){
  const w=await (await fetch('/api/wifi',{cache:'no-store'})).json();
  $('wnow').textContent=(w.mode==='sta'?'연결됨: ':'접속점(AP) 모드: ')+w.ssid+(w.builtin?` · 펌웨어에 ${w.builtin}개 내장`:'');
  const box=$('wlist');box.innerHTML='';
  if(!w.saved.length)box.innerHTML='<div style="color:var(--mut)">저장된 네트워크 없음</div>';
  for(const n of w.saved){
    const r=document.createElement('div');r.className='row';r.style.gridTemplateColumns='1fr auto';
    const s=document.createElement('span');s.textContent=n.ssid;
    const b=document.createElement('button');b.textContent='삭제';
    b.onclick=async()=>{await post('/api/wifi/del','i='+n.i);loadWifi()};
    r.append(s,b);box.appendChild(r);
  }
}
$('wadd').onclick=async()=>{
  const j=await post('/api/wifi/add','ssid='+encodeURIComponent($('wssid').value)+'&pass='+encodeURIComponent($('wpass').value));
  $('wmsg').textContent=j.ok?'저장됨. "다시 시작"을 누르면 적용됩니다.':(j.error||'실패');
  if(j.ok){$('wssid').value='';$('wpass').value=''}loadWifi();
};
$('wboot').onclick=async()=>{await post('/api/reboot','');$('wmsg').textContent='다시 시작 중… 잠시 뒤 새 주소로 접속하세요(시리얼 모니터에 표시).'};
loadWifi();
loadParams().then(tick);
</script></body></html>)HTML";
