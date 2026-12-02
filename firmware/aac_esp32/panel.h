// The web panel served at http://aac.local/ : one page, no external files.
#pragma once

static const char PANEL_HTML[] PROGMEM = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>AI Automotive Computer</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#eee}
header{padding:14px 16px;background:#1c1c1c;display:flex;justify-content:space-between;align-items:center}
h1{font-size:17px;margin:0}main{padding:12px 16px;max-width:560px;margin:auto}
.row{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0}
button{flex:1 1 30%;padding:16px 6px;font-size:15px;border:0;border-radius:10px;background:#2a2a2a;color:#eee}
button.on{background:#2f6f3e}button.warn{background:#7a5a12}button.stop{background:#9b1c1c;font-weight:700}
.stat{display:grid;grid-template-columns:1fr 1fr;gap:6px;font-size:14px;background:#1c1c1c;padding:12px;border-radius:10px}
.stat b{font-weight:600}input{width:100%;padding:10px;font-size:15px;border-radius:8px;border:0;margin:6px 0}
#msg{min-height:20px;font-size:14px;color:#f0c674}
</style></head><body>
<header><h1>AI Automotive Computer</h1><span id="bat">--.- V</span></header>
<main>
<div id="login" style="display:none"><p>Enter the API token from secrets.h</p>
<input id="tok" type="password" placeholder="token"><button onclick="saveTok()">Save</button></div>
<div id="ui">
<div class="stat"><span>Engine</span><b id="eng">-</b><span>Start</span><b id="ph">-</b>
<span>Run time left</span><b id="left">-</b><span>Speed</span><b id="spd">-</b>
<span>CAN bus</span><b id="can">-</b><span>Last event</span><b id="ev">-</b></div>
<div class="row"><button class="warn" onclick="api('start')">Start engine</button>
<button onclick="api('stop')">Stop engine</button><button onclick="api('keepalive')">+15 min</button></div>
<div class="row" id="chans"></div>
<div class="row"><button class="stop" onclick="api('estop')">EMERGENCY STOP: ALL OFF</button></div>
<div id="msg"></div></div>
</main>
<script>
let tok=null;try{tok=localStorage.getItem('aac_token')}catch(e){}
function saveTok(){tok=document.getElementById('tok').value;try{localStorage.setItem('aac_token',tok)}catch(e){}show()}
function show(){document.getElementById('login').style.display=tok?'none':'block';document.getElementById('ui').style.display=tok?'block':'none';if(tok)poll()}
async function call(path,method){const r=await fetch(path,{method:method||'POST',headers:{Authorization:'Bearer '+tok}});
if(r.status==401){tok=null;show();throw new Error('bad token')}return r.json()}
async function api(p,q){try{const j=await call('/api/'+p+(q?'?'+q:''));document.getElementById('msg').textContent=j.message||j.error;poll()}catch(e){}}
function chan(c){const b=document.createElement('button');b.textContent=c.name.replace('_',' ');if(c.on)b.className='on';
b.onclick=()=>c.kind=='momentary'?api('pulse','ch='+c.name+'&ms='+c.max_ms):api('set','ch='+c.name+'&on='+(c.on?0:1));return b}
async function poll(){try{const s=await call('/api/status','GET');
document.getElementById('bat').textContent=s.battery_v.toFixed(1)+' V';
document.getElementById('eng').textContent=s.engine_running?'running':'off';
document.getElementById('ph').textContent=s.start_phase+(s.inhibited?' (INHIBITED)':'');
document.getElementById('left').textContent=s.remote_run_seconds_left?Math.ceil(s.remote_run_seconds_left/60)+' min':'-';
document.getElementById('ev').textContent=s.last_event;
document.getElementById('spd').textContent=s.speed_mph==null?'unknown':s.speed_mph+' mph';
document.getElementById('can').textContent=s.can;
const box=document.getElementById('chans');box.innerHTML='';s.channels.filter(c=>c.name!='starter').forEach(c=>box.appendChild(chan(c)))}catch(e){}}
show();setInterval(()=>{if(tok)poll()},1500);
</script></body></html>)HTML";
