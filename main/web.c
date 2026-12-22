#include "web.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "wifi_mgr.h"
#include "ota.h"
#include "spectrum.h"

static const char *TAG = "web";

// ---------------- Log ring buffer ----------------
#define LOG_N   40
#define LOG_LEN 1024  // one packet event: header line + hex dump + decode

typedef struct {
    uint32_t seq;
    char text[LOG_LEN];
} log_entry_t;

static log_entry_t *s_log;  // LOG_N entries, heap
static uint32_t s_seq = 0;
static SemaphoreHandle_t s_log_mx;

void web_log_init(void)
{
    if (s_log) return;
    s_log = calloc(LOG_N, sizeof(log_entry_t));
    s_log_mx = xSemaphoreCreateMutex();
}

void web_log(const char *line)
{
    if (!s_log || !s_log_mx) return;
    xSemaphoreTake(s_log_mx, portMAX_DELAY);
    log_entry_t *e = &s_log[s_seq % LOG_N];
    e->seq = ++s_seq;
    strncpy(e->text, line, LOG_LEN - 1);
    e->text[LOG_LEN - 1] = 0;
    size_t l = strlen(e->text);
    while (l && (e->text[l - 1] == '\n' || e->text[l - 1] == '\r')) e->text[--l] = 0;
    xSemaphoreGive(s_log_mx);
}

void json_escape(char *dst, size_t n, const char *src)
{
    size_t o = 0;
    for (; *src && o + 7 < n; src++) {
        unsigned char c = *src;
        if (c == '"' || c == '\\') {
            dst[o++] = '\\';
            dst[o++] = c;
        } else if (c == '\n') {
            dst[o++] = '\\';
            dst[o++] = 'n';
        } else if (c < 0x20) {
            o += snprintf(dst + o, n - o, "\\u%04x", c);
        } else {
            dst[o++] = c;
        }
    }
    dst[o] = 0;
}

// ---------------- Helpers ----------------
static void url_decode(char *s)
{
    char *o = s;
    for (; *s; s++) {
        if (*s == '+') *o++ = ' ';
        else if (*s == '%' && isxdigit((unsigned char)s[1]) && isxdigit((unsigned char)s[2])) {
            char hex[3] = {s[1], s[2], 0};
            *o++ = (char)strtol(hex, NULL, 16);
            s += 2;
        } else *o++ = *s;
    }
    *o = 0;
}

static int read_body(httpd_req_t *req, char *buf, size_t n)
{
    if (req->content_len >= n) return -1;
    int got = 0;
    while (got < (int)req->content_len) {
        int r = httpd_req_recv(req, buf + got, req->content_len - got);
        if (r <= 0) return -1;
        got += r;
    }
    buf[got] = 0;
    return got;
}

static bool form_value(const char *body, const char *key, char *out, size_t n)
{
    if (httpd_query_key_value(body, key, out, n) != ESP_OK) return false;
    url_decode(out);
    return true;
}

static void restart_cb(void *arg) { esp_restart(); }

void web_restart_soon(void)
{
    static esp_timer_handle_t t;
    if (!t) {
        esp_timer_create_args_t a = {.callback = restart_cb, .name = "restart"};
        esp_timer_create(&a, &t);
    }
    esp_timer_start_once(t, 1500 * 1000);
}

// ---------------- Page ----------------
static const char INDEX_HTML[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>ExploreLora</title><style>"
"body{font-family:system-ui,sans-serif;margin:0;background:#f4f5f7;color:#1d2330}"
"header{background:#1d2330;color:#fff;padding:12px 16px;display:flex;justify-content:space-between;align-items:center}"
"header h1{font-size:18px;margin:0}main{padding:12px;max-width:1000px;margin:auto}"
".cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:12px}"
".card{background:#fff;border-radius:8px;padding:10px;box-shadow:0 1px 2px #0002}"
".card b{display:block;font-size:20px}.card span{font-size:12px;color:#667}"
"section{background:#fff;border-radius:8px;padding:12px;margin-bottom:12px;box-shadow:0 1px 2px #0002}"
"h2{font-size:15px;margin:0 0 8px}table{border-collapse:collapse;width:100%;font-size:13px}"
"th,td{text-align:right;padding:4px 6px;border-bottom:1px solid #eee}th:first-child,td:first-child{text-align:left}"
"tr.locked{background:#fff4d6}tr.act td.p{font-weight:bold;color:#0a7}"
"button{border:0;border-radius:6px;padding:4px 10px;background:#2d6cdf;color:#fff;cursor:pointer}"
"button.sec{background:#889}button.warn{background:#c0392b}"
"pre{background:#111;color:#cfe;font-size:12px;padding:8px;border-radius:6px;height:320px;overflow:auto;white-space:pre-wrap;word-break:break-all;margin:0}"
"input,select{padding:6px;border:1px solid #ccd;border-radius:6px;margin:2px 0;width:100%;box-sizing:border-box}"
"form{display:grid;gap:6px;max-width:360px}.muted{color:#667;font-size:12px}"
"</style></head><body>"
"<header><h1>ExploreLora</h1><span id='wifi' class='muted' style='color:#cdd'></span></header><main>"
"<div class='cards'>"
"<div class='card'><b id='mode'>-</b><span>mode</span></div>"
"<div class='card'><b id='rate'>-</b><span>CAD checks/s</span></div>"
"<div class='card'><b id='pkts'>-</b><span>packets</span></div>"
"<div class='card'><b id='susp'>-</b><span>suspect noise</span></div>"
"<div class='card'><b id='hits'>-</b><span>CAD hits</span></div>"
"<div class='card'><b id='up'>-</b><span>uptime</span></div>"
"</div>"
"<section><h2>Radio mode</h2><button id='m_lora' onclick=\"setMode('lora')\">LoRa scan</button> "
"<button id='m_wmbus' onclick=\"setMode('wmbus')\">wM-Bus T1/C1 868.95</button> "
"<button id='m_wmbus_s' onclick=\"setMode('wmbus_s')\">wM-Bus S1 868.3</button> "
"<button id='m_wmbus_alt' onclick=\"setMode('wmbus_alt')\">wM-Bus both (alternate)</button> "
"<button id='m_spectrum' onclick=\"setMode('spectrum')\">Spectrum scan</button> "
"<button id='m_sensors' onclick=\"setMode('sensors')\">868.3 sensors</button> "
"<button id='m_zwave' onclick=\"setMode('zwave')\">Z-Wave</button></section>"
"<section id='sensec' hidden><h2>868.3 MHz sensors</h2><p id='senstat' class='muted'></p>"
"<table><thead><tr><th>Protocol</th><th>ID</th><th>Ch</th><th>Temp</th><th>Hum</th><th>Battery</th><th>Frames</th><th>RSSI</th><th>Last</th><th>Detail</th></tr></thead>"
"<tbody id='sens'></tbody></table><p class='muted'>The receiver cycles 17.24 / 9.58 / 8.06 kbit/s every 8 s. IDs of LaCrosse sensors change after a battery swap.</p></section>"
"<section id='zwsec' hidden><h2>Z-Wave</h2><p id='zwstat' class='muted'></p>"
"<table><thead><tr><th>Home ID</th><th>Node</th><th>Frames</th><th>RSSI</th><th>Last</th><th>Last command class</th><th>Rates</th><th>Secure</th></tr></thead>"
"<tbody id='zw'></tbody></table><p class='muted'>One Home ID = one Z-Wave network (controller). Node 1 is usually the controller. S0/S2 payloads are encrypted.</p></section>"
"<section id='specsec' hidden><h2>Spectrum</h2>"
"<div style='display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin-bottom:6px'>"
"<input id='sp_a' value='863.0' style='width:90px'> to <input id='sp_b' value='870.0' style='width:90px'> MHz, step "
"<select id='sp_s' style='width:90px'><option>10</option><option>25</option><option selected>50</option><option>100</option><option>200</option></select> kHz "
"<button onclick='spRange()'>Apply</button><button class='sec' onclick=\"spFull()\">Full band</button>"
"<button class='sec' onclick=\"post('/api/spectrum/reset','')\">Reset peaks</button><span id='sp_msg' class='muted'></span></div>"
"<canvas id='spc' height='230' style='width:100%;background:#111;border-radius:6px'></canvas>"
"<div id='sp_hover' class='muted' style='height:16px'></div>"
"<canvas id='spw' height='200' style='width:100%;background:#000;border-radius:6px;margin-top:4px'></canvas>"
"<p id='sp_info' class='muted'></p>"
"<table><thead><tr><th>Frequency</th><th>Bursts</th><th>Peak dBm</th><th>Avg dBm</th><th>Probably</th></tr></thead><tbody id='sp_top'></tbody></table>"
"<p class='muted'>Orange: peak hold. Grey: average (noise floor). Blue: latest. Bursts counts sweeps where a frequency was 10 dB above its average. Short transmissions are only caught when the sweep passes their frequency, so leave it running a while.</p></section>"
"<section id='wmsec'><h2>wM-Bus meters</h2><p id='wmstat' class='muted'></p>"
"<table><thead><tr><th>Manuf</th><th>ID</th><th>Type</th><th>Ver</th><th>Mode</th><th>Telegrams</th><th>RSSI</th><th>Last</th><th>Encryption</th></tr></thead>"
"<tbody id='meters'></tbody></table><p class='muted'>Match the ID with the serial number printed on your meter.</p></section>"
"<section id='lorasec'><h2>Settings <button id='resume' class='sec' onclick='lock(-1)'>Resume scan</button></h2>"
"<table><thead><tr><th>Setting</th><th>MHz</th><th>SF</th><th>checks/s</th><th>hits</th><th>pkts</th><th>miss</th><th>last RSSI</th><th></th></tr></thead>"
"<tbody id='rows'></tbody></table><p id='floors' class='muted'></p></section>"
"<section><h2>Live log</h2><pre id='log'></pre></section>"
"<section><h2>Firmware</h2><p id='fw' class='muted'>-</p>"
"<form onsubmit='return upload(event)'><input type='file' id='fwfile' accept='.bin' required>"
"<input id='otakey' type='password' placeholder='OTA key' required>"
"<div><button type='submit'>Upload and reboot</button></div>"
"<progress id='fwprog' max='100' value='0' hidden style='width:100%'></progress><span id='fwmsg' class='muted'></span></form></section>"
"<section><h2>Wi-Fi</h2><form onsubmit='return saveWifi(event)'>"
"<input id='ssid' name='ssid' list='nets' placeholder='SSID' required><datalist id='nets'></datalist>"
"<input id='pass' name='pass' type='password' placeholder='password (empty for open network)'>"
"<div><button type='submit'>Save and reboot</button> <button type='button' class='sec' onclick='scan()'>Scan</button> "
"<button type='button' class='warn' onclick='forget()'>Forget Wi-Fi</button></div>"
"<span id='wmsg' class='muted'></span></form></section>"
"</main><script>"
"let seq=0,prev=null,prevT=0;const $=id=>document.getElementById(id);"
"const esc=s=>String(s).replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));"
"function fmtUp(s){let h=Math.floor(s/3600),m=Math.floor(s%3600/60);return h?h+'h '+m+'m':m+'m '+(s%60)+'s'}"
"function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:b})}"
"function lock(i){post('/api/lock','combo='+i).then(status)}"
"function setMode(m){post('/api/mode','mode='+m).then(status)}"
"async function status(){try{const r=await fetch('/api/status');const d=await r.json();const t=Date.now();"
"const sp=d.mode=='spectrum',wm=d.mode.startsWith('wmbus');$('wmsec').hidden=!wm;$('lorasec').hidden=d.mode!='lora';$('specsec').hidden=!sp;spOn=sp;"
"$('sensec').hidden=d.mode!='sensors';$('zwsec').hidden=d.mode!='zwave';"
"['lora','wmbus','wmbus_s','wmbus_alt','spectrum','sensors','zwave'].forEach(m=>$('m_'+m).className=d.mode==m?'':'sec');"
"const S=d.sensors;$('senstat').textContent=`Now at ${S.rate}: ${S.syncs} syncs, ${S.frames} valid frames, ${S.unknown} strong unknown frames (see log)`;"
"$('sens').innerHTML=S.list.sort((a,b)=>a.ago_s-b.ago_s).map(s=>`<tr><td>${esc(s.proto)}</td><td><b>${s.id}</b></td><td>${s.ch>=0?s.ch:''}</td>`+"
"`<td>${s.temp===null?'':s.temp.toFixed(1)+' &deg;C'}</td><td>${s.hum>=0?s.hum+' %':''}</td><td>${s.batt_low<0?'':s.batt_low?'LOW':'ok'}</td>`+"
"`<td>${s.count}</td><td>${s.rssi}</td><td>${fmtUp(s.ago_s)} ago</td><td>${esc(s.detail)}</td></tr>`).join('')||'<tr><td colspan=10>none heard yet</td></tr>';"
"const Z=d.zwave;$('zwstat').textContent=`Now on ${Z.profile}: ${Z.syncs} syncs, ${Z.frames} valid frames, ${Z.bad_len} bad length, ${Z.bad_check} bad checksum`;"
"$('zw').innerHTML=Z.nodes.sort((a,b)=>a.home.localeCompare(b.home)||a.node-b.node).map(n=>`<tr><td><b>${n.home}</b></td><td>${n.node}</td><td>${n.count}</td>`+"
"`<td>${n.rssi}</td><td>${fmtUp(n.ago_s)} ago</td><td>${esc(n.last_cc)}</td><td>${n.rates}</td><td>${n.secure?'yes':''}</td></tr>`).join('')||'<tr><td colspan=8>none heard yet</td></tr>';"
"const W=d.wmbus;$('wmstat').textContent=`Listening ${W.band} MHz: ${W.syncs} syncs, ${W.ok} telegrams OK, ${W.bad_crc} bad CRC, ${W.bad_code} bad coding`;"
"$('meters').innerHTML=W.meters.sort((a,b)=>b.count-a.count).map(m=>`<tr><td>${esc(m.manuf)}</td><td><b>${esc(m.id)}</b></td>`+"
"`<td>${esc(m.type_name)} (0x${m.type.toString(16)})</td><td>0x${m.version.toString(16)}</td><td>${m.mode}</td><td>${m.count}</td>`+"
"`<td>${m.rssi}</td><td>${fmtUp(m.ago_s)} ago</td><td>${esc(m.enc_name)}</td></tr>`).join('')||'<tr><td colspan=9>none heard yet</td></tr>';"
"$('mode').textContent=sp?'SPECTRUM':wm?'wM-Bus':d.mode=='sensors'?'SENSORS':d.mode=='zwave'?'Z-WAVE':(d.lock>=0?'LOCK':'SCAN');$('rate').textContent=d.cad_rate.toFixed(0);"
"$('pkts').textContent=d.total_pkts;$('susp').textContent=d.suspect;$('up').textContent=fmtUp(d.uptime);"
"let hits=0,rows='';d.settings.forEach((s,i)=>{hits+=s.hits;"
"let rate=prev&&prev[i]?((s.checks-prev[i].checks)*1000/(t-prevT)).toFixed(1):'-';"
"rows+=`<tr class='${i==d.lock?'locked':''} ${s.pkts?'act':''}'><td>${s.name}</td><td>${s.freq.toFixed(3)}</td><td>${s.sf}</td>`+"
"`<td>${rate}</td><td>${s.hits}</td><td class='p'>${s.pkts}</td><td>${s.miss}</td><td>${s.pkts?s.last_rssi.toFixed(0):'-'}</td>`+"
"`<td>${i==d.lock?'':`<button onclick='lock(${i})'>Lock</button>`}</td></tr>`});"
"$('rows').innerHTML=rows;$('hits').textContent=hits;prev=d.settings;prevT=t;"
"$('floors').textContent='Noise floor: '+d.floors.map(f=>f.freq.toFixed(3)+' MHz '+f.dbm.toFixed(0)+' dBm').join(', ');"
"const f=d.fw;$('fw').textContent=`Version ${f.version} (built ${f.date} ${f.time}), running from ${f.partition}`+"
"(f.pending?' - new, verifying...':'')+(f.other_version?`. Other slot: ${f.other_version}`:'');"
"const w=d.wifi;$('wifi').textContent=w.connected?(w.ssid+' '+w.rssi+' dBm'):(w.ap_on?'setup AP '+w.ap_ssid:'Wi-Fi connecting');"
"}catch(e){$('wifi').textContent='offline'}}"
"async function logs(){try{const r=await fetch('/api/log?since='+seq);const d=await r.json();"
"if(d.seq<seq){seq=0;$('log').textContent+='--- device restarted ---\\n';return}"
"if(d.lines.length){const el=$('log');const atEnd=el.scrollTop+el.clientHeight>=el.scrollHeight-20;"
"el.textContent+=d.lines.join('\\n')+'\\n';const L=el.textContent.split('\\n');if(L.length>600)el.textContent=L.slice(-600).join('\\n');"
"if(atEnd)el.scrollTop=el.scrollHeight}seq=d.seq}catch(e){}}"
"async function scan(){$('wmsg').textContent='scanning...';try{const r=await fetch('/api/scan');const d=await r.json();"
"$('nets').innerHTML=d.map(n=>`<option value=\"${esc(n.ssid)}\">${n.rssi} dBm${n.open?' open':''}</option>`).join('');"
"$('wmsg').textContent=d.length+' networks found'}catch(e){$('wmsg').textContent='scan failed (busy connecting?)'}}"
"function saveWifi(e){e.preventDefault();post('/api/wifi','ssid='+encodeURIComponent($('ssid').value)+'&pass='+encodeURIComponent($('pass').value))"
".then(r=>r.text()).then(t=>$('wmsg').textContent=t);return false}"
"function forget(){if(confirm('Erase saved Wi-Fi and reboot into setup AP?'))post('/api/wifi/forget','').then(r=>r.text()).then(t=>$('wmsg').textContent=t)}"
"function upload(e){e.preventDefault();const fl=$('fwfile').files[0];if(!fl)return false;"
"const x=new XMLHttpRequest(),p=$('fwprog');p.hidden=false;p.value=0;$('fwmsg').textContent='uploading...';"
"x.open('POST','/api/ota');x.setRequestHeader('X-OTA-Key',$('otakey').value);"
"x.upload.onprogress=ev=>{if(ev.lengthComputable)p.value=ev.loaded*100/ev.total};"
"x.onload=()=>{$('fwmsg').textContent=(x.status==200?'':'Failed: ')+x.responseText};"
"x.onerror=()=>{$('fwmsg').textContent='upload failed (connection lost)'};x.send(fl);return false}"
"let spOn=false,spD=null;"
"const BANDS=[[863.0,865.0,'audio links'],[865.6,867.6,'UHF RFID readers'],[867.1,867.1,'LoRaWAN ch4'],[867.3,867.3,'LoRaWAN ch5'],"
"[867.5,867.5,'LoRaWAN ch6'],[867.7,867.7,'LoRaWAN ch7'],[867.9,867.9,'LoRaWAN ch8'],[868.03,868.23,'Sigfox'],[868.1,868.1,'LoRaWAN ch1'],"
"[868.3,868.35,'LoRaWAN ch2 / sensors / HomeMatic / wM-Bus S1 / KNX-RF'],[868.42,868.42,'Z-Wave'],[868.5,868.5,'LoRaWAN ch3'],"
"[868.95,868.95,'wM-Bus T1/C1'],[869.525,869.525,'Meshtastic / LoRaWAN RX2'],[869.85,869.85,'Z-Wave']];"
"function guess(f,w){const m=BANDS.filter(b=>f>=b[0]-w&&f<=b[1]+w).map(b=>b[2]);return m.join(', ')}"
"function spFull(){$('sp_a').value='863.0';$('sp_b').value='870.0';$('sp_s').value='50';spRange()}"
"function spRange(){post('/api/spectrum/range',`start=${$('sp_a').value}&stop=${$('sp_b').value}&step=${$('sp_s').value}`)"
".then(r=>r.text()).then(t=>{$('sp_msg').textContent=t=='ok'?'':t;$('spw').getContext('2d').clearRect(0,0,9999,9999)})}"
"function col(v){const t=Math.max(0,Math.min(1,v/40));const r=Math.round(255*Math.min(1,t*2)),g=Math.round(255*Math.max(0,t*2-1)),b=Math.round(160*(1-t));return `rgb(${r},${g},${b})`}"
"function spDraw(d){const c=$('spc'),W=c.width=c.clientWidth,H=c.height,x=c.getContext('2d');x.clearRect(0,0,W,H);"
"const lo=-130,hi=-40,Y=v=>H-18-(v-lo)/(hi-lo)*(H-26),X=i=>i*(W-1)/(d.n-1),F=i=>d.start+i*d.step/1000,stop=F(d.n-1);"
"x.font='11px sans-serif';x.fillStyle='#889';x.strokeStyle='#333';"
"for(let v=-120;v<=-50;v+=10){x.beginPath();x.moveTo(0,Y(v));x.lineTo(W,Y(v));x.stroke();x.fillText(v,2,Y(v)-2)}"
"const span=stop-d.start,tick=span>4?1:span>1.5?0.5:span>0.6?0.2:0.1;"
"for(let f=Math.ceil(d.start/tick)*tick;f<=stop+1e-6;f+=tick){const px=(f-d.start)/span*(W-1);x.fillText(f.toFixed(tick<0.5?2:1),px-14,H-4)}"
"x.setLineDash([3,3]);x.strokeStyle='#556';BANDS.forEach(b=>{const f=(b[0]+b[1])/2;if(f<d.start||f>stop||b[1]-b[0]>0.5)return;"
"const px=(f-d.start)/span*(W-1);x.beginPath();x.moveTo(px,8);x.lineTo(px,H-18);x.stroke()});x.setLineDash([]);"
"[['avg','#777'],['peak','#f90'],['recent','#4af']].forEach(([k,cl])=>{x.strokeStyle=cl;x.beginPath();"
"d[k].forEach((v,i)=>i?x.lineTo(X(i),Y(v)):x.moveTo(X(i),Y(v)));x.stroke()});"
"const w=$('spw'),WW=w.width=w.clientWidth||W,wx=w.getContext('2d');if(w._img)wx.putImageData(w._img,0,1);"
"for(let i=0;i<d.n;i++){wx.fillStyle=col(d.recent[i]-d.floor);wx.fillRect(Math.floor(i*WW/d.n),0,Math.ceil(WW/d.n),1)}"
"w._img=wx.getImageData(0,0,WW,w.height-1);"
"$('sp_info').textContent=`${d.start.toFixed(3)}-${stop.toFixed(3)} MHz, ${d.step} kHz steps, ${d.n} points, ${d.sweeps} sweeps, ${d.sweep_ms.toFixed(0)} ms per sweep, noise floor ${d.floor.toFixed(0)} dBm`;"
"const pk=[];for(let i=0;i<d.n;i++){const h=d.hits[i];if(h&&(i==0||d.hits[i-1]<h)&&(i==d.n-1||d.hits[i+1]<=h))pk.push(i)}"
"pk.sort((a,b)=>d.hits[b]-d.hits[a]);$('sp_top').innerHTML=pk.slice(0,12).map(i=>`<tr><td>${F(i).toFixed(3)} MHz</td><td>${d.hits[i]}</td>`+"
"`<td>${d.peak[i]}</td><td>${d.avg[i]}</td><td>${esc(guess(F(i),Math.max(0.03,d.step/1000)))}</td></tr>`).join('')||'<tr><td colspan=5>no bursts yet</td></tr>'}"
"$('spc').addEventListener('mousemove',e=>{if(!spD)return;const r=e.target.getBoundingClientRect(),i=Math.round((e.clientX-r.left)/r.width*(spD.n-1));"
"if(i<0||i>=spD.n)return;const f=spD.start+i*spD.step/1000;"
"$('sp_hover').textContent=`${f.toFixed(3)} MHz: latest ${spD.recent[i]}, peak ${spD.peak[i]}, avg ${spD.avg[i]} dBm, ${spD.hits[i]} bursts  ${guess(f,Math.max(0.03,spD.step/1000))}`});"
"async function spPoll(){if(!spOn)return;try{const r=await fetch('/api/spectrum');spD=await r.json();spDraw(spD)}catch(e){}}"
"setInterval(spPoll,500);"
"status();logs();setInterval(status,2000);setInterval(logs,2000);"
"</script></body></html>";

// ---------------- Handlers ----------------
static esp_err_t h_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

static esp_err_t h_status(httpd_req_t *req)
{
    const size_t n = 32768;  // meters + sensors + Z-Wave nodes when all tables are full
    char *buf = malloc(n);
    if (!buf) return httpd_resp_send_500(req);
    int len = app_status_json(buf, n);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_send(req, buf, len);
    free(buf);
    return r;
}

static esp_err_t h_log(httpd_req_t *req)
{
    uint32_t since = 0;
    char q[32], v[16];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK)
        since = strtoul(v, NULL, 10);

    char *esc = malloc(LOG_LEN * 2 + 8);
    char *line = malloc(LOG_LEN);
    if (!esc || !line) {
        free(esc);
        free(line);
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_sendstr_chunk(req, "{\"lines\":[");

    xSemaphoreTake(s_log_mx, portMAX_DELAY);
    uint32_t last = s_seq;
    xSemaphoreGive(s_log_mx);
    uint32_t first = last > LOG_N ? last - LOG_N + 1 : 1;
    if (since + 1 > first) first = since + 1;

    bool comma = false;
    for (uint32_t s = first; s <= last; s++) {
        xSemaphoreTake(s_log_mx, portMAX_DELAY);
        log_entry_t *e = &s_log[(s - 1) % LOG_N];
        bool valid = e->seq == s;
        if (valid) memcpy(line, e->text, LOG_LEN);
        xSemaphoreGive(s_log_mx);
        if (!valid) continue;
        json_escape(esc, LOG_LEN * 2 + 8, line);
        if (comma) httpd_resp_sendstr_chunk(req, ",");
        httpd_resp_sendstr_chunk(req, "\"");
        httpd_resp_sendstr_chunk(req, esc);
        httpd_resp_sendstr_chunk(req, "\"");
        comma = true;
    }
    char tail[32];
    snprintf(tail, sizeof(tail), "],\"seq\":%lu}", (unsigned long)last);
    httpd_resp_sendstr_chunk(req, tail);
    httpd_resp_sendstr_chunk(req, NULL);
    free(esc);
    free(line);
    return ESP_OK;
}

static esp_err_t h_lock(httpd_req_t *req)
{
    char body[64], v[16];
    if (read_body(req, body, sizeof(body)) < 0 || !form_value(body, "combo", v, sizeof(v)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "combo missing");
    app_set_lock(atoi(v), "web");
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t h_mode(httpd_req_t *req)
{
    char body[64], v[16];
    if (read_body(req, body, sizeof(body)) < 0 || !form_value(body, "mode", v, sizeof(v)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "mode missing");
    static const char *modes[] = {"lora", "wmbus", "wmbus_s", "wmbus_alt", "spectrum", "sensors", "zwave"};
    int m = -1;
    for (int i = 0; i < 7; i++)
        if (!strcmp(v, modes[i])) m = i;
    if (m < 0)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "mode must be lora, wmbus, wmbus_s, wmbus_alt, spectrum, sensors or zwave");
    app_set_mode(m, "web");
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t h_spectrum(httpd_req_t *req)
{
    const size_t n = 24576;
    char *buf = malloc(n);
    if (!buf) return httpd_resp_send_500(req);
    int len = spectrum_json(buf, n);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_send(req, buf, len);
    free(buf);
    return r;
}

static esp_err_t h_spectrum_range(httpd_req_t *req)
{
    char body[96], a[16], b[16], c[8];
    if (read_body(req, body, sizeof(body)) < 0 || !form_value(body, "start", a, sizeof(a)) ||
        !form_value(body, "stop", b, sizeof(b)) || !form_value(body, "step", c, sizeof(c)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "start, stop and step needed");
    if (!spectrum_set_range(strtof(a, NULL), strtof(b, NULL), atoi(c)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "range must lie in 862-871 MHz, step 10/25/50/100/200 kHz, at most 512 points");
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t h_spectrum_reset(httpd_req_t *req)
{
    spectrum_reset();
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t h_wifi(httpd_req_t *req)
{
    char body[256], ssid[64] = "", pass[128] = "";
    if (read_body(req, body, sizeof(body)) < 0 || !form_value(body, "ssid", ssid, sizeof(ssid)))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid missing");
    form_value(body, "pass", pass, sizeof(pass));
    if (!wifi_mgr_save(ssid, pass)) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid ssid/password");
    httpd_resp_sendstr(req, "Saved. Rebooting and connecting - the OLED shows the new IP for 1 minute after boot (press BOOT to show it again).");
    web_restart_soon();
    return ESP_OK;
}

static esp_err_t h_forget(httpd_req_t *req)
{
    wifi_mgr_forget();
    httpd_resp_sendstr(req, "Wi-Fi erased. Rebooting into setup AP.");
    web_restart_soon();
    return ESP_OK;
}

static esp_err_t h_scan(httpd_req_t *req)
{
    const size_t n = 3072;
    char *buf = malloc(n);
    if (!buf) return httpd_resp_send_500(req);
    int len = wifi_mgr_scan_json(buf, n);
    esp_err_t r;
    if (len < 0) r = httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "scan failed");
    else {
        httpd_resp_set_type(req, "application/json");
        r = httpd_resp_send(req, buf, len);
    }
    free(buf);
    return r;
}

void web_start(void)
{
    web_log_init();

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 16;
    cfg.recv_wait_timeout = 10;  // seconds, for slow firmware uploads
    cfg.lru_purge_enable = true;
    cfg.core_id = 0;  // keep core 1 free for the radio task
    httpd_handle_t srv;
    if (httpd_start(&srv, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "httpd start failed");
        return;
    }
    const httpd_uri_t uris[] = {
        {.uri = "/", .method = HTTP_GET, .handler = h_index},
        {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
        {.uri = "/api/log", .method = HTTP_GET, .handler = h_log},
        {.uri = "/api/lock", .method = HTTP_POST, .handler = h_lock},
        {.uri = "/api/mode", .method = HTTP_POST, .handler = h_mode},
        {.uri = "/api/wifi", .method = HTTP_POST, .handler = h_wifi},
        {.uri = "/api/wifi/forget", .method = HTTP_POST, .handler = h_forget},
        {.uri = "/api/scan", .method = HTTP_GET, .handler = h_scan},
        {.uri = "/api/ota", .method = HTTP_POST, .handler = ota_http_upload},
        {.uri = "/api/spectrum", .method = HTTP_GET, .handler = h_spectrum},
        {.uri = "/api/spectrum/range", .method = HTTP_POST, .handler = h_spectrum_range},
        {.uri = "/api/spectrum/reset", .method = HTTP_POST, .handler = h_spectrum_reset},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) httpd_register_uri_handler(srv, &uris[i]);
    ESP_LOGI(TAG, "web server started");
}
