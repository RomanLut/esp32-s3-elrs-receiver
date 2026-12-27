// SPDX-License-Identifier: GPL-3.0-or-later
// The page of web.h. Everything is in it: there is no internet on the receiver's own network. ../firmware-classic uses it too, with other values for these three.
#pragma once
#ifndef PAGE_BOARD
#ifdef BOARD_D1MINI
#define PAGE_BOARD "D1 mini"
#else
#define PAGE_BOARD "ESP-01S"
#endif
#define PAGE_LOCAL ", at <code>http://elrs_rx.local</code>"
#define PAGE_SEND "d"                                    // what the browser sends as the update: a form (d) or only the file (x)
#endif
static const char PAGE[] PROGMEM = R"page(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ELRS receiver )page" PAGE_BOARD R"page(</title>
<style>
:root{--bg:#f2f4f7;--card:#fff;--text:#1c2430;--dim:#5d6878;--line:#cfd6df;--main:#1f5fa8;--bad:#b3261e;--good:#1b6e3c}
@media(prefers-color-scheme:dark){:root{--bg:#12161c;--card:#1b212a;--text:#e6eaf0;--dim:#9aa6b6;--line:#36404d;--main:#5b9be0;--bad:#ff8a80;--good:#7fd6a0}}
*{box-sizing:border-box}[hidden]{display:none!important}
body{margin:0;background:var(--bg);color:var(--text);font:16px/1.45 system-ui,sans-serif}
main{max-width:560px;margin:0 auto;padding:16px}
h1{font-size:22px;margin:4px 0 0}h2{font-size:17px;margin:0 0 12px}
p{margin:0 0 12px}.dim,small{color:var(--dim)}small{display:block;margin-top:4px}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:16px;margin:16px 0}
label{display:block;margin:0 0 14px;font-weight:600}label small{font-weight:400}
input,select{font:inherit;color:inherit;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:9px;width:100%;margin-top:4px}
input[type=checkbox]{width:20px;height:20px;margin:0 8px 0 0;vertical-align:-4px}
button{font:inherit;font-weight:600;border:1px solid var(--main);border-radius:6px;padding:10px 16px;background:var(--main);color:var(--card);margin:0 8px 0 0;cursor:pointer}
button.second{background:none;color:var(--main)}button:disabled{opacity:.5;cursor:default}
:focus-visible{outline:2px solid var(--main);outline-offset:2px}
progress{width:100%;height:14px;margin-top:12px}
output{display:block;margin-top:12px;min-height:1.45em;overflow-wrap:anywhere}.bad{color:var(--bad)}.good{color:var(--good)}
code{overflow-wrap:anywhere}
</style></head><body><main>
<h1>ELRS receiver )page" PAGE_BOARD R"page(</h1>
<p class="dim" id="state">Loading&hellip;</p>

<section><h2>Receiver</h2><form id="config">
<label>Binding phrase<input id="phrase" autocomplete="off" autocapitalize="none" spellcheck="false"><small>The phrase of your transmitter. Empty: the binding stays as it is.</small></label>
<label>Start Wi-Fi after (seconds)<input id="after" type="number" min="20" max="65535" inputmode="numeric"><small>When no transmitter was found since power-on. Empty: only from the radio, with &ldquo;Enable Rx WiFi&rdquo;. After a link Wi-Fi never starts by itself.</small></label>
<label>Receiver number<input id="model" type="number" min="0" max="63" inputmode="numeric"><small>For Model Match, the same as in the radio. Empty: off.</small></label>
<label><input id="tlm" type="checkbox">Telemetry<small>Off: the receiver never transmits.</small></label>
<label id="tx" hidden>Telemetry power<select id="power"></select><small>How far the telemetry reaches. The range of the channels does not depend on it.</small></label>
<button>Save</button><output></output></form></section>

<section><h2>Home network</h2><form id="home">
<p class="dim">Optional. The receiver then joins this network)page" PAGE_LOCAL R"page(. If that fails for 30 seconds it opens its own.</p>
<label>Name<input id="ssid" list="nets" maxlength="32" autocomplete="off" autocapitalize="none" spellcheck="false"><datalist id="nets"></datalist></label>
<label>Password<input id="pass" type="password" maxlength="64" autocomplete="off"></label>
<button>Save</button><button type="button" class="second" id="scan">Search</button><button type="button" class="second" id="forget">Forget</button><output></output></form></section>

<section><h2>Firmware update</h2><form id="update">
<label>File<input id="file" type="file" accept=".bin"><small><code>firmware.bin</code> for the )page" PAGE_BOARD R"page(. The settings stay.</small></label>
<button>Update</button><progress id="bar" max="1" value="0" hidden></progress><output></output></form></section>

<section><h2>Finish</h2><p class="dim">The receiver works again after a restart. Settings count from then on.</p>
<form id="reboot"><button>Restart as receiver</button><output></output></form></section>
</main><script>
const $=i=>document.getElementById(i),H={'X-Page':'1'};
function say(f,t,ok){const o=f.querySelector('output');o.textContent=t;o.className=ok===undefined?'':ok?'good':'bad'}
async function post(f,url,data){const b=[...f.querySelectorAll('button')];b.forEach(x=>x.disabled=true);say(f,'Saving\u2026');
 try{const r=await fetch(url,{method:'POST',headers:H,body:new URLSearchParams(data)});say(f,await r.text(),r.ok);return r.ok}
 catch(e){say(f,'No answer from the receiver. Is this device still on its network?',false)}finally{b.forEach(x=>x.disabled=false)}}
async function load(first){try{const c=await(await fetch('/config')).json();
 $('state').textContent=(c.bound?'Bound, UID '+c.uid:'Not bound yet')+' \u00b7 firmware '+c.version+' of '+c.build;
 if(first){$('after').value=c.after||'';$('model').value=c.model<0?'':c.model;$('tlm').checked=c.tlm;if(c.power){for(const m of[10,25,50,100,c.max])$('power').add(new Option(m+' mW'+(m==c.max?' (maximum)':''),m));$('power').value=c.power;$('tx').hidden=false}$('ssid').value=c.ssid}
 else $('after').value=c.after||''}catch(e){$('state').textContent='No answer from the receiver. Load the page again.'}}
$('config').onsubmit=async e=>{e.preventDefault();if(await post(e.target,'/config',{phrase:$('phrase').value,after:$('after').value,model:$('model').value,tlm:$('tlm').checked?1:0,power:$('tx').hidden?'':$('power').value})){$('phrase').value='';load()}};
$('home').onsubmit=e=>{e.preventDefault();if(!$('ssid').value)return say(e.target,'Type a name, or press Forget',false);post(e.target,'/home',{ssid:$('ssid').value,pass:$('pass').value})};
$('forget').onclick=async()=>{if(await post($('home'),'/home',{ssid:'',pass:''}))$('ssid').value=$('pass').value=''};
$('scan').onclick=async()=>{const f=$('home');$('scan').disabled=true;say(f,'Searching\u2026');try{for(let i=0;i<15;i++){const r=await fetch('/networks');
 if(r.status==200){const n=[...new Set((await r.json()).filter(x=>x))];$('nets').replaceChildren(...n.map(x=>{const o=document.createElement('option');o.value=x;return o}));say(f,n.length?'Found: '+n.join(', '):'No networks found');return}
 await new Promise(g=>setTimeout(g,1000))}say(f,'No result. Try again',false)}catch(e){say(f,'No answer from the receiver. Try again',false)}finally{$('scan').disabled=false}};
$('update').onsubmit=e=>{e.preventDefault();const f=e.target,x=$('file').files[0],b=f.querySelector('button'),bar=$('bar');if(!x)return say(f,'Choose a file first',false);
 const q=new XMLHttpRequest(),d=new FormData();d.append('firmware',x);b.disabled=true;bar.hidden=false;bar.value=0;say(f,'Sending. Keep the power on\u2026');
 q.upload.onprogress=p=>{bar.value=p.loaded/p.total};
 q.onload=()=>{b.disabled=false;bar.hidden=true;say(f,q.responseText,q.status==200)};
 q.onerror=()=>{b.disabled=false;bar.hidden=true;say(f,'The connection broke. The old firmware is still there; try again',false)};
 q.open('POST','/update');q.setRequestHeader('X-Page','1');q.setRequestHeader('X-Size',x.size);q.send()page" PAGE_SEND R"page()};
$('reboot').onsubmit=e=>{e.preventDefault();post(e.target,'/reboot',{now:1})};
load(true);
</script></body></html>
)page";
