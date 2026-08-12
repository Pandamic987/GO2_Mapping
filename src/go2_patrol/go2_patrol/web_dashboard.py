#!/usr/bin/env python3
"""
Go2 巡逻 Web 仪表盘 — 地图预览 + 轨迹 + 统计 + 路网编辑器
访问: http://<host>:8080  |  编辑器: http://<host>:8080/editor
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import BatteryState
import json, time, threading, os
from http.server import HTTPServer, BaseHTTPRequestHandler
from datetime import datetime
from urllib.parse import urlparse, parse_qs


# ── 全局状态 ──
class DashboardState:
    def __init__(self):
        self._lock = threading.Lock()
        self.state = "IDLE"; self.battery_pct = 0.0; self.battery_v = 0.0
        self.battery_charging = False; self.current_wp = 0; self.wp_total = 0
        self.loops = 0; self.visited = 0; self.trash = 0; self.retries = 0
        self.failures = 0; self.trajectory = []; self.last_update = 0.0
        self.start_time = time.time()

    def update(self, **kwargs):
        with self._lock:
            for k, v in kwargs.items():
                if hasattr(self, k): setattr(self, k, v)

    def to_dict(self):
        with self._lock:
            u = time.time() - self.start_time
            return {
                "state": self.state, "battery_pct": round(self.battery_pct, 1),
                "battery_v": round(self.battery_v, 1),
                "battery_charging": self.battery_charging,
                "waypoint": f"{self.current_wp}/{self.wp_total}",
                "loops": self.loops, "visited": self.visited,
                "trash": self.trash, "retries": self.retries, "failures": self.failures,
                "trajectory": list(self.trajectory[-50:]),
                "uptime": f"{int(u//3600)}h{int((u%3600)//60)}m{int(u%60)}s",
                "last_update": datetime.fromtimestamp(self.last_update).strftime("%H:%M:%S"),
            }

ds = DashboardState()

# ── 地图元数据 ──
MAP_YAML = os.path.expanduser("~/go2_map_l2.yaml")
MAP_PGM = os.path.expanduser("~/go2_map_l2.pgm")
IMAGE_DIR = os.path.expanduser("~/go2_patrol_images")   # qwen_detector 截图目录
MAP_META = {"resolution": 0.03, "origin": [-6.169, -6.728, 0],
            "width": 0, "height": 0, "pgm_path": MAP_PGM}

def _load_map():
    try:
        if os.path.exists(MAP_YAML):
            import yaml as _y
            with open(MAP_YAML) as f: d = _y.safe_load(f)
            MAP_META["resolution"] = float(d.get("resolution", 0.03))
            o = d.get("origin", [-6.169, -6.728, 0])
            MAP_META["origin"] = [float(o[0]), float(o[1]), float(o[2])]
            pgm = os.path.join(os.path.dirname(MAP_YAML), d.get("image", "go2_map_l2.pgm"))
            if os.path.exists(pgm): MAP_META["pgm_path"] = pgm
            with open(MAP_META["pgm_path"], "rb") as pf:
                hdr = pf.read(200).decode("latin-1", errors="replace")
                for ln in hdr.split("\n"):
                    ln = ln.strip()
                    if ln and not ln.startswith("#") and ln != "P5":
                        ps = ln.split()
                        if len(ps) >= 2 and ps[0].isdigit():
                            MAP_META["width"] = int(ps[0]); MAP_META["height"] = int(ps[1])
                            break
    except Exception as e: print(f"[web_dashboard] 地图加载失败: {e}")
_load_map()

# ═══════════════════════════════════════════════════════════════
# HTML 页面
# ═══════════════════════════════════════════════════════════════

INDEX = r"""<!DOCTYPE html><html lang="zh"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta http-equiv="refresh" content="10"><title>Go2 Patrol</title>
<style>:root{--bg:#0f172a;--card:#1e293b;--txt:#e2e8f0;--mu:#94a3b8;--gn:#22c55e;--rd:#ef4444;--am:#f59e0b;--bl:#3b82f6}
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--txt);min-height:100vh;padding:10px}
h1{font-size:1.2rem;text-align:center;margin-bottom:8px}
a{color:var(--bl)}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(120px,1fr));gap:6px;max-width:1000px;margin:0 auto}
.c{background:var(--card);border-radius:8px;padding:10px;text-align:center}
.c .l{color:var(--mu);font-size:.65rem;text-transform:uppercase}
.c .v{font-size:1.3rem;font-weight:700}
.s0{color:var(--mu)}.s1{color:var(--gn)}.s2{color:var(--am)}.s3{color:var(--bl)}.s4{color:var(--rd)}.s5{color:var(--am)}
.bh{color:var(--gn)}.bm{color:var(--am)}.bl{color:var(--rd)}
.sec{margin-top:12px;max-width:1000px;margin-left:auto;margin-right:auto}
.sec h2{font-size:.85rem;color:var(--mu);margin-bottom:4px;border-bottom:1px solid var(--card);padding-bottom:2px}
#mc{position:relative;background:var(--card);border-radius:8px;overflow:hidden}
#mi{width:100%;display:block}#tc{position:absolute;top:0;left:0;width:100%;height:100%;pointer-events:none}
.lb{background:var(--card);border-radius:8px;padding:8px;font-family:monospace;font-size:.7rem;max-height:160px;overflow-y:auto;line-height:1.3}
.ctrl{display:flex;gap:6px;flex-wrap:wrap;justify-content:center;margin-top:8px}
.ctrl button,.ctrl a{background:var(--card);color:var(--txt);border:1px solid var(--mu);padding:5px 12px;border-radius:6px;cursor:pointer;font-size:.75rem;text-decoration:none}
.ctrl button:hover,.ctrl a:hover{background:var(--bl);border-color:var(--bl)}
.ft{text-align:center;color:var(--mu);font-size:.6rem;margin-top:14px}
.ts{color:var(--mu)}.st{color:var(--gn)}.wn{color:var(--am)}.er{color:var(--rd)}
</style></head><body>
<h1>🛡 Go2 Patrol</h1>
<div class="grid">
<div class="c"><div class="l">状态</div><div class="v" id="st">--</div></div>
<div class="c"><div class="l">电量</div><div class="v" id="bt">--</div></div>
<div class="c"><div class="l">路点</div><div class="v" id="wp">--</div></div>
<div class="c"><div class="l">圈数</div><div class="v" id="lp">--</div></div>
<div class="c"><div class="l">垃圾</div><div class="v" id="tr">--</div></div>
<div class="c"><div class="l">重试/失败</div><div class="v" id="rf" style="font-size:1rem">--</div></div>
<div class="c"><div class="l">运行</div><div class="v" id="up" style="font-size:.9rem">--</div></div>
</div>
<div class="sec"><h2>🗺 巡逻轨迹</h2><div id="mc"><img id="mi" src="/api/map_pgm" onload="dr()"><canvas id="tc"></canvas></div></div>
<div class="sec"><div class="ctrl">
<button onclick="ca('/api/pause?val=1')">⏸ 暂停</button><button onclick="ca('/api/pause?val=0')">▶ 恢复</button>
<button onclick="ca('/api/skip')">⏭ 跳过</button><button onclick="ca('/api/reload')">🔄 重载路网</button>
<a href="/editor">✏ 路网编辑器</a><a href="/vision">📷 识图</a></div></div>
<div class="sec"><h2>📝 事件</h2><div class="lb" id="ev">--</div></div>
<div class="ft">Go2 Patrol · 10s刷新 · <span id="ck"></span></div>
<script>
var tj=[],ev=[],RES=.03,OX=-6.169,OY=-6.728,iW=1,iH=1,mW=1,mH=1;
function ca(u){fetch(u).then(refresh).catch(function(e){ae('❌ '+e.message,'er')})}
function wp2px(wx,wy){return{x:(wx-OX)/RES,y:mH-(wy-OY)/RES*(mH/iH)}}
function dr(){
 var c=document.getElementById('tc'),img=document.getElementById('mi');
 c.width=mW=img.offsetWidth;c.height=mH=img.offsetHeight;iW=img.naturalWidth;iH=img.naturalHeight;
 var ctx=c.getContext('2d');if(tj.length<2)return;ctx.clearRect(0,0,mW,mH);
 ctx.beginPath();ctx.strokeStyle='#22c55e';ctx.lineWidth=2.5;ctx.lineCap='round';
 var f=wp2px(tj[0].x,tj[0].y);ctx.moveTo(f.x,f.y);
 for(var i=1;i<tj.length;i++){var p=wp2px(tj[i].x,tj[i].y);ctx.lineTo(p.x,p.y)}ctx.stroke();
 for(var i=0;i<tj.length;i++){var p=wp2px(tj[i].x,tj[i].y);
  ctx.fillStyle=i===tj.length-1?'#ef4444':'#22c55e';ctx.beginPath();ctx.arc(p.x,p.y,3,0,6.28);ctx.fill()}
}
function ae(t,c){ev.unshift('<span class="'+c+'">'+t+'</span>');if(ev.length>40)ev.pop();document.getElementById('ev').innerHTML=ev.join('\n')}
function refresh(){
 fetch('/api/status').then(function(r){return r.json()}).then(function(d){
  var s=document.getElementById('st'),ss={IDLE:'s0',PATROLLING:'s1',RETURNING:'s2',CHARGING:'s3',PAUSED:'s4',RECOVERING:'s5'};
  s.textContent=d.state;s.className='v '+ (ss[d.state]||'');
  var b=document.getElementById('bt'),p=d.battery_pct;
  b.textContent=(d.battery_charging?'⚡':'')+p+'% ('+d.battery_v+'V)';
  b.className='v '+(p>50?'bh':p>25?'bm':'bl');
  document.getElementById('wp').textContent=d.waypoint;
  document.getElementById('lp').textContent=d.loops;
  document.getElementById('tr').textContent=d.trash;
  document.getElementById('rf').textContent=(d.retries||0)+'/'+(d.failures||0);
  document.getElementById('up').textContent=d.uptime;
  if(d.state!==document.body.dataset.ls){ae('['+d.last_update+'] '+d.state,'st');document.body.dataset.ls=d.state}
  if(d.map_meta){RES=d.map_meta.resolution;OX=d.map_meta.origin[0];OY=d.map_meta.origin[1]}
  if(d.trajectory&&d.trajectory.length>0){tj=d.trajectory;dr()}
  document.getElementById('ck').textContent=new Date().toLocaleTimeString('zh-CN')
 }).catch(function(e){ae('连接失败: '+e.message,'er')})
}
refresh();setInterval(refresh,10000);
</script></body></html>"""

EDITOR = r"""<!DOCTYPE html><html lang="zh"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>路网编辑器</title>
<style>:root{--bg:#0f172a;--card:#1e293b;--txt:#e2e8f0;--mu:#94a3b8;--gn:#22c55e;--rd:#ef4444;--bl:#3b82f6;--am:#f59e0b}
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--txt);min-height:100vh;padding:10px}
h1{font-size:1.1rem;text-align:center}a{color:var(--bl)}
.tb{display:flex;gap:6px;justify-content:center;margin:8px 0;flex-wrap:wrap}
.tb button,.tb select,.tb input{background:var(--card);color:var(--txt);border:1px solid var(--mu);padding:5px 10px;border-radius:6px;font-size:.75rem;cursor:pointer}
.tb button:hover{background:var(--bl)}
#ct{position:relative;max-width:100%;margin:0 auto;border-radius:8px;overflow:hidden;background:var(--card)}
#map{width:100%;display:block}#ov{position:absolute;top:0;left:0;width:100%;height:100%}
.wl{background:var(--card);border-radius:8px;padding:8px;margin-top:8px}
.wr{display:flex;gap:6px;align-items:center;padding:4px 0;border-bottom:1px solid #333;font-size:.75rem;flex-wrap:wrap}
.wr input,.wr select{background:var(--bg);color:var(--txt);border:1px solid var(--mu);padding:3px 6px;border-radius:4px;width:65px;font-size:.7rem}
.wr .nm{width:90px}.wr .wt{width:40px}
.wr .del{background:var(--rd);color:#fff;border:none;padding:3px 6px;border-radius:4px;cursor:pointer;font-size:.65rem}
.out{background:var(--card);border-radius:8px;padding:8px;margin-top:8px}
.out pre{white-space:pre-wrap;font-size:.7rem;max-height:250px;overflow-y:auto}
</style></head><body>
<h1>✏ 路网编辑器</h1>
<div style="text-align:center;font-size:.75rem;color:var(--mu)">点击地图添加路点 · 拖拽调整位置 · <a href="/">← 仪表盘</a></div>
<div class="tb"><span style="color:var(--mu)">类型:</span>
<select id="tp"><option value="patrol">巡逻点</option><option value="dock">充电桩</option><option value="inspect">检视点</option></select>
<input id="nm" placeholder="路点名" value="路点" style="width:100px">
<input id="wt" placeholder="停留s" value="0" type="number" style="width:50px">
<button onclick="ld()">📂 加载路网</button><button onclick="cp()">📋 复制</button><button onclick="dl()">💾 下载</button></div>
<div id="ct"><img id="map" src="/api/map_pgm"><canvas id="ov"></canvas></div>
<div class="wl" id="wl"><i style="color:var(--mu)">点击地图添加路点...</i></div>
<div class="out"><h3 style="font-size:.75rem;color:var(--mu)">YAML</h3><pre id="yo"># 点击地图添加路点</pre></div>
<script>
var w=[],RES=.03,OX=0,OY=0,MW=1,MH=1,iW=1,iH=1,di=-1;
fetch('/api/status').then(function(r){return r.json()}).then(function(d){if(d.map_meta){RES=d.map_meta.resolution;OX=d.map_meta.origin[0];OY=d.map_meta.origin[1]}});
document.getElementById('map').onload=function(){iW=this.naturalWidth;iH=this.naturalHeight;rs();dr()};var mi=document.getElementById('map');if(mi.complete&&mi.naturalWidth){iW=mi.naturalWidth;iH=mi.naturalHeight;rs();dr()}
function rs(){var c=document.getElementById('ov'),img=document.getElementById('map');c.width=MW=img.offsetWidth;c.height=MH=img.offsetHeight}
function w2p(x,y){return{x:(x-OX)/RES,y:MH-(y-OY)/RES*(MH/iH)}}
function p2w(x,y){return{x:+(OX+x*RES).toFixed(3),y:+(OY+(MH-y)*(iH/MH)*RES).toFixed(3)}}
document.getElementById('ov').addEventListener('click',function(e){if(di>=0){di=-1;return}
 var r=e.target.getBoundingClientRect(),px=e.clientX-r.left,py=e.clientY-r.top,wp=p2w(px,py);
 w.push({name:document.getElementById('nm').value||'wp'+w.length,pose:[wp.x,wp.y,0],
         type:document.getElementById('tp').value,wait_sec:+document.getElementById('wt').value||0});
 rl();dr();uy()});
var cv=document.getElementById('ov');
cv.addEventListener('mousedown',function(e){var r=e.target.getBoundingClientRect(),px=e.clientX-r.left,py=e.clientY-r.top;
 for(var i=w.length-1;i>=0;i--){var p=w2p(w[i].pose[0],w[i].pose[1]);if(Math.hypot(px-p.x,py-p.y)<10){di=i;cv.style.cursor='grabbing';return}}});
cv.addEventListener('mousemove',function(e){if(di<0)return;var r=e.target.getBoundingClientRect(),px=e.clientX-r.left,py=e.clientY-r.top,wp=p2w(px,py);
 w[di].pose[0]=wp.x;w[di].pose[1]=wp.y;dr();uy()});
cv.addEventListener('mouseup',function(){di=-1;cv.style.cursor='crosshair'});cv.style.cursor='crosshair';
function dr(){var c=document.getElementById('ov'),ctx=c.getContext('2d');ctx.clearRect(0,0,MW,MH);
 if(w.length>1){ctx.beginPath();ctx.strokeStyle='rgba(34,197,94,.4)';ctx.lineWidth=2;var p0=w2p(w[0].pose[0],w[0].pose[1]);ctx.moveTo(p0.x,p0.y);
  for(var i=1;i<w.length;i++){var pi=w2p(w[i].pose[0],w[i].pose[1]);ctx.lineTo(pi.x,pi.y)}ctx.stroke()}
 var cs={dock:'#3b82f6',patrol:'#22c55e',inspect:'#f59e0b'};
 for(var i=0;i<w.length;i++){var p=w2p(w[i].pose[0],w[i].pose[1]);ctx.fillStyle=cs[w[i].type]||'#22c55e';
  ctx.beginPath();ctx.arc(p.x,p.y,8,0,6.28);ctx.fill();ctx.fillStyle='#fff';ctx.font='10px monospace';ctx.textAlign='center';ctx.fillText(i,p.x,p.y+4);
  ctx.fillStyle='#fff';ctx.font='9px sans-serif';ctx.fillText(w[i].name,p.x,p.y-12)}}
function rl(){var e=document.getElementById('wl'),h='';w.forEach(function(wp,i){
 h+='<div class="wr">['+i+'] <input class="nm" value="'+wp.name+'" onchange="w['+i+'].name=this.value;uy()"> '+
 'X:<input value="'+wp.pose[0]+'" onchange="w['+i+'].pose[0]=+this.value;dr();uy()" style="width:60px"> '+
 'Y:<input value="'+wp.pose[1]+'" onchange="w['+i+'].pose[1]=+this.value;dr();uy()" style="width:60px"> '+
 'Yaw:<input value="'+(wp.pose[2]||0)+'" onchange="w['+i+'].pose[2]=+this.value;uy()" style="width:50px"> '+
 '<select onchange="w['+i+'].type=this.value;dr();uy()"><option value="patrol"'+(wp.type=='patrol'?' selected':'')+'>巡逻</option>'+
 '<option value="dock"'+(wp.type=='dock'?' selected':'')+'>充电桩</option>'+
 '<option value="inspect"'+(wp.type=='inspect'?' selected':'')+'>检视</option></select> '+
 '停留:<input class="wt" value="'+(wp.wait_sec||0)+'" onchange="w['+i+'].wait_sec=+this.value;uy()" type="number">s '+
 '<button class="del" onclick="w.splice('+i+',1);rl();dr();uy()">✕</button></div>'});
 e.innerHTML=h||'<i style="color:var(--mu)">点击地图添加路点...</i>'}
function uy(){var y='waypoints:\n';w.forEach(function(wp){y+='  - name: "'+wp.name+'"\n    pose: ['+wp.pose.join(', ')+']\n    type: "'+(wp.type||'patrol')+'"\n    wait_sec: '+(wp.wait_sec||0)+'\n'});
 document.getElementById('yo').textContent=y}
async function ld(){try{var r=await fetch('/api/route_yaml');var t=await r.text();var ls=t.split('\n');w=[];var c=null;
 for(var i=0;i<ls.length;i++){var ln=ls[i].trim();
  if(ln.startsWith('- name:')){if(c)w.push(c);c={name:ln.split('"')[1]||'',pose:[0,0,0],type:'patrol',wait_sec:0}}
  else if(c&&ln.includes('pose:')){var m=ln.match(/\[([^\]]+)\]/);if(m)c.pose=m[1].split(',').map(Number)}
  else if(c&&ln.includes('type:'))c.type=ln.split('"')[1]||'patrol'
  else if(c&&ln.includes('wait_sec:'))c.wait_sec=parseInt(ln.split(':')[1])||0}
 if(c)w.push(c);rl();dr();uy()}catch(e){alert('加载失败')}}
function cp(){navigator.clipboard.writeText(document.getElementById('yo').textContent);alert('已复制!')}
function dl(){var b=new Blob([document.getElementById('yo').textContent],{type:'text/yaml'});var a=document.createElement('a');a.href=URL.createObjectURL(b);a.download='go2_patrol_route.yaml';a.click()}
</script></body></html>"""

VISION = r"""<!DOCTYPE html><html lang="zh"><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>识图 - 垃圾检测</title>
<style>:root{--bg:#0f172a;--card:#1e293b;--txt:#e2e8f0;--mu:#94a3b8;--gn:#22c55e;--rd:#ef4444;--bl:#3b82f6;--am:#f59e0b}
*{margin:0;padding:0;box-sizing:border-box}
body{font-family:system-ui,sans-serif;background:var(--bg);color:var(--txt);min-height:100vh;padding:10px}
h1{font-size:1.1rem;text-align:center;margin-bottom:4px}
.top{text-align:center;font-size:.75rem;color:var(--mu);margin-bottom:10px}
a{color:var(--bl)}
#cnt{text-align:center;color:var(--mu);font-size:.75rem;margin-bottom:8px}
#grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(220px,1fr));gap:8px;max-width:1200px;margin:0 auto}
.card{background:var(--card);border-radius:8px;overflow:hidden;cursor:zoom-in;transition:transform .12s}
.card:hover{transform:scale(1.02)}
.card img{width:100%;height:165px;object-fit:cover;display:block;background:#0b1220}
.card .meta{display:flex;justify-content:space-between;align-items:center;padding:5px 8px;font-size:.65rem;color:var(--mu)}
.card .dt{font-family:monospace}
.card .badge{color:var(--rd);font-weight:700}
.empty{text-align:center;color:var(--mu);padding:40px 0;font-size:.85rem}
#lightbox{position:fixed;inset:0;background:rgba(0,0,0,.88);display:none;align-items:center;justify-content:center;cursor:zoom-out;z-index:99}
#lightbox img{max-width:92vw;max-height:88vh;border-radius:8px}
.ft{text-align:center;color:var(--mu);font-size:.6rem;margin-top:14px}
</style></head><body>
<h1>📷 识图 — 垃圾检测截图</h1>
<div class="top"><a href="/">← 仪表盘</a> · 来自 <span style="font-family:monospace">~/go2_patrol_images/</span> · 10s 刷新</div>
<div id="cnt">加载中...</div>
<div id="grid"></div>
<div id="lightbox" onclick="this.style.display='none'"><img id="lbimg" src=""></div>
<div class="ft">Go2 Vision · 点击缩略图放大 · 仅显示最近 50 张</div>
<script>
var SAVEDIR='';
function esc(s){return (s||'').replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;').replace(/"/g,'&quot;')}
function openImg(src){document.getElementById('lbimg').src=src;document.getElementById('lightbox').style.display='flex'}
function load(){
 fetch('/api/vision_list').then(function(r){return r.json()}).then(function(d){
  var imgs=d.images||[];
  document.getElementById('cnt').textContent='共 '+imgs.length+' 张检测截图';
  var g=document.getElementById('grid'),h='';
  if(imgs.length===0){h='<div class="empty">暂无检测截图 — 启动视觉模块 (go2-patrol.sh --with-vision) 后自动生成</div>'}
  imgs.forEach(function(n){
   var dt=n.replace(/_trash\.jpg$/,'').replace(/[_-]/g,':').slice(0,19);
   h+='<div class="card" onclick="openImg(\'/api/vision_img?name='+esc(n)+'\')">'+
      '<img src="/api/vision_img?name='+esc(n)+'" loading="lazy" alt="'+esc(n)+'">'+
      '<div class="meta"><span class="dt">'+esc(dt)+'</span><span class="badge">🚯</span></div></div>';
  });
  g.innerHTML=h;
 }).catch(function(e){document.getElementById('cnt').textContent='加载失败: '+e.message})
}
load();setInterval(load,10000);
</script></body></html>"""


# ── HTTP ──
_web_node = None  # 由 WebDashboardNode.__init__ 设置

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _s(self, c, ct="text/html; charset=utf-8", st=200):
        b = c if isinstance(c, bytes) else c.encode()
        self.send_response(st); self.send_header("Content-Type", ct)
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers(); self.wfile.write(b)

    def _call_svc(self, name, srv_type, req):
        node = _web_node
        if node and hasattr(node, "_svc_" + name):
            svc = getattr(node, "_svc_" + name)
            if svc.service_is_ready():
                svc.call_async(req)

    def do_GET(self):
        p = urlparse(self.path); q = parse_qs(p.query)
        if p.path in ("/", "/index.html"): self._s(INDEX)
        elif p.path == "/editor": self._s(EDITOR)
        elif p.path == "/vision": self._s(VISION)
        elif p.path == "/api/vision_list":
            imgs = []
            if os.path.isdir(IMAGE_DIR):
                imgs = sorted((f for f in os.listdir(IMAGE_DIR)
                               if f.lower().endswith((".jpg", ".jpeg", ".png"))),
                              reverse=True)[:50]
            self._s(json.dumps({"images": imgs}, ensure_ascii=False), "application/json")
        elif p.path == "/api/vision_img":
            name = os.path.basename(q.get("name", [""])[0])   # 防路径穿越
            fp = os.path.join(IMAGE_DIR, name)
            if name and os.path.isfile(fp):
                ct = "image/png" if name.lower().endswith(".png") else "image/jpeg"
                with open(fp, "rb") as f: self._s(f.read(), ct)
            else: self._s(b"", "image/png", 404)
        elif p.path == "/api/status":
            d = ds.to_dict(); d["map_meta"] = {"resolution": MAP_META["resolution"], "origin": MAP_META["origin"], "width": MAP_META["width"], "height": MAP_META["height"]}
            self._s(json.dumps(d, ensure_ascii=False), "application/json")
        elif p.path == "/api/map_pgm":
            # 浏览器不支持 NetPBM PGM, 用 cv2 转 PNG 输出 (尺寸不变, 坐标换算不受影响)
            pp = MAP_META.get("pgm_path", MAP_PGM)
            if os.path.exists(pp):
                import cv2 as _cv2
                img = _cv2.imread(pp, _cv2.IMREAD_GRAYSCALE)
                if img is not None:
                    ok, buf = _cv2.imencode(".png", img)
                    if ok:
                        self._s(buf.tobytes(), "image/png"); return
                with open(pp, "rb") as f: self._s(f.read(), "image/x-portable-graymap")
            else: self._s(b"", "image/png", 404)
        elif p.path == "/api/route_yaml":
            rf = os.path.expanduser("~/go2_patrol_route.yaml")
            if os.path.exists(rf):
                with open(rf) as f: self._s(f.read(), "text/yaml")
            else: self._s("# 无路网文件\nwaypoints: []\n", "text/yaml")
        elif p.path == "/api/pause":
            from std_srvs.srv import SetBool
            v = q.get("val", ["1"])[0]
            self._call_svc("pause", SetBool, SetBool.Request(data=(v == "1")))
            self._s('{"ok":true}', "application/json")
        elif p.path == "/api/skip":
            from std_srvs.srv import SetBool
            self._call_svc("skip", SetBool, SetBool.Request(data=True))
            self._s('{"ok":true}', "application/json")
        elif p.path == "/api/reload":
            from std_srvs.srv import Trigger
            self._call_svc("reload", Trigger, Trigger.Request())
            self._s('{"ok":true}', "application/json")
        elif p.path == "/health": self._s('{"ok":true}', "application/json")
        else: self._s("Not Found", st=404)

    def do_POST(self):
        if urlparse(self.path).path == "/api/save_route":
            n = int(self.headers.get("Content-Length", 0))
            data = self.rfile.read(n).decode()
            rf = os.path.expanduser("~/go2_patrol_route.yaml")
            with open(rf, "w") as f: f.write(data)
            self._s('{"ok":true}', "application/json")
        else: self._s("Not Found", st=404)


# ── ROS2 ──
class WebDashboardNode(Node):
    def __init__(self):
        global _web_node
        super().__init__("web_dashboard")
        self.declare_parameter("port", 8080); self.declare_parameter("host", "0.0.0.0")
        port = self.get_parameter("port").value; host = self.get_parameter("host").value

        self.create_subscription(String, "/patrol/state", self._s_cb, 10)
        self.create_subscription(String, "/patrol/stats", self._st_cb, 10)
        self.create_subscription(String, "/patrol/trajectory", self._t_cb, 10)
        self.create_subscription(BatteryState, "/battery_status", self._b_cb, 10)

        from std_srvs.srv import SetBool, Trigger
        self._svc_pause = self.create_client(SetBool, "/patrol/pause")
        self._svc_skip = self.create_client(SetBool, "/patrol/skip")
        self._svc_reload = self.create_client(Trigger, "/patrol/reload_route")

        _web_node = self

        self._httpd = HTTPServer((host, port), Handler)
        self._th = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._th.start()
        self.get_logger().info(f"🌐 http://{host}:{port} | 编辑器: http://{host}:{port}/editor | 识图: http://{host}:{port}/vision")

    def _s_cb(self, m): ds.update(state=m.data, last_update=time.time())
    def _st_cb(self, m):
        try: d = json.loads(m.data)
        except: return
        ds.update(current_wp=d.get("current_waypoint", 0), wp_total=d.get("waypoints_total", 0),
                  loops=d.get("loops_completed", 0), visited=d.get("waypoints_visited", 0),
                  trash=d.get("trash_detections", 0), retries=d.get("retries", 0),
                  failures=d.get("failures", 0), last_update=time.time())
    def _t_cb(self, m):
        try: ds.update(trajectory=json.loads(m.data))
        except: pass
    def _b_cb(self, m):
        ds.update(battery_pct=m.percentage * 100, battery_v=m.voltage,
                  battery_charging=m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)
    def destroy_node(self): self._httpd.shutdown(); super().destroy_node()

def main():
    rclpy.init(); n = WebDashboardNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()
