#!/usr/bin/env python3
"""
Go2 巡逻 Web 仪表盘 — 零依赖 HTTP 服务器，实时显示巡逻状态
访问: http://<host>:8080
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import BatteryState
import json
import time
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler
from datetime import datetime


# ── 全局状态 (ROS 线程 → HTTP 线程共享) ──
class PatrolDashboard:
    def __init__(self):
        self.state = "IDLE"
        self.battery_pct = 0.0
        self.battery_v = 0.0
        self.battery_charging = False
        self.current_waypoint = 0
        self.waypoints_total = 0
        self.loops_completed = 0
        self.waypoints_visited = 0
        self.trash_detections = 0
        self.stats_raw = {}
        self.last_update = 0.0
        self.start_time = time.time()

    def to_dict(self):
        uptime = time.time() - self.start_time
        return {
            "state": self.state,
            "battery_pct": round(self.battery_pct, 1),
            "battery_v": round(self.battery_v, 1),
            "battery_charging": self.battery_charging,
            "waypoint": f"{self.current_waypoint}/{self.waypoints_total}",
            "loops": self.loops_completed,
            "visited": self.waypoints_visited,
            "trash": self.trash_detections,
            "uptime": f"{int(uptime//3600)}h{int((uptime%3600)//60)}m{int(uptime%60)}s",
            "last_update": datetime.fromtimestamp(self.last_update).strftime("%H:%M:%S"),
        }

dashboard = PatrolDashboard()


# ── HTTP 请求处理 ──
DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta http-equiv="refresh" content="5">
<title>Go2 Patrol Dashboard</title>
<style>
  :root{--bg:#0f172a;--card:#1e293b;--text:#e2e8f0;--muted:#94a3b8;--green:#22c55e;--red:#ef4444;--amber:#f59e0b;--blue:#3b82f6;--purple:#a855f7}
  *{margin:0;padding:0;box-sizing:border-box}
  body{font-family:'Segoe UI',system-ui,sans-serif;background:var(--bg);color:var(--text);min-height:100vh;padding:16px}
  h1{font-size:1.5rem;text-align:center;margin-bottom:16px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:12px;max-width:900px;margin:0 auto}
  .card{background:var(--card);border-radius:12px;padding:16px;text-align:center}
  .card .label{color:var(--muted);font-size:0.75rem;text-transform:uppercase;letter-spacing:.05em;margin-bottom:4px}
  .card .value{font-size:1.75rem;font-weight:700}
  .state-IDLE{color:var(--muted)}.state-PATROLLING{color:var(--green)}.state-RETURNING{color:var(--amber)}.state-CHARGING{color:var(--blue)}.state-PAUSED{color:var(--red)}
  .battery-high{color:var(--green)}.battery-mid{color:var(--amber)}.battery-low{color:var(--red)}
  .section{margin-top:20px;max-width:900px;margin-left:auto;margin-right:auto}
  .section h2{font-size:1rem;color:var(--muted);margin-bottom:8px;border-bottom:1px solid var(--card);padding-bottom:4px}
  .log{background:var(--card);border-radius:8px;padding:12px;font-family:monospace;font-size:0.8rem;max-height:200px;overflow-y:auto;white-space:pre-wrap;line-height:1.5}
  .log .ts{color:var(--muted)}.log .st{color:var(--green)}.log .warn{color:var(--amber)}.log .err{color:var(--red)}
  .footer{text-align:center;color:var(--muted);font-size:0.7rem;margin-top:24px}
</style>
</head>
<body>
<h1>🛡️ Go2 巡逻仪表盘</h1>
<div class="grid">
  <div class="card"><div class="label">状态</div><div class="value" id="state">--</div></div>
  <div class="card"><div class="label">电量</div><div class="value" id="battery">--</div></div>
  <div class="card"><div class="label">路点</div><div class="value" id="waypoint">--</div></div>
  <div class="card"><div class="label">巡逻圈数</div><div class="value" id="loops">--</div></div>
  <div class="card"><div class="label">垃圾检测</div><div class="value" id="trash">--</div></div>
  <div class="card"><div class="label">运行时间</div><div class="value" id="uptime">--</div></div>
</div>
<div class="section"><h2>📊 系统信息</h2><div class="log" id="info">等待数据...</div></div>
<div class="section"><h2>📝 最近事件</h2><div class="log" id="events">等待事件...</div></div>
<div class="footer">Go2 Patrol Dashboard · 自动刷新 5s · <span id="clock"></span></div>
<script>
const EVENTS=[],MAX_EVENTS=50;
function addEvent(text,cls){
  EVENTS.unshift(`<span class="${cls||''}">${text}</span>`);
  if(EVENTS.length>MAX_EVENTS)EVENTS.pop();
  document.getElementById('events').innerHTML=EVENTS.join('\n');
}
async function refresh(){
  try{
    const r=await fetch('/api/status');
    const d=await r.json();
    const s=document.getElementById('state');s.textContent=d.state;s.className='value state-'+d.state;
    const b=document.getElementById('battery');
    b.textContent=(d.battery_charging?'⚡':'')+d.battery_pct+'% ('+d.battery_v+'V)';
    const pct=d.battery_pct;
    b.className='value '+(pct>50?'battery-high':pct>25?'battery-mid':'battery-low');
    document.getElementById('waypoint').textContent=d.waypoint;
    document.getElementById('loops').textContent=d.loops;
    document.getElementById('trash').textContent=d.trash;
    document.getElementById('uptime').textContent=d.uptime;
    document.getElementById('info').textContent=JSON.stringify(d,null,2);
    if(d.state!==document.body.dataset.lastState){
      addEvent(`[${d.last_update}] 状态: ${d.state}`,'st');
      document.body.dataset.lastState=d.state;
    }
    document.getElementById('clock').textContent=new Date().toLocaleTimeString('zh-CN');
  }catch(e){addEvent('❌ 连接失败: '+e.message,'err')}
}
refresh();setInterval(refresh,5000);
</script>
</body>
</html>"""


class DashboardHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass  # 禁用 HTTP 日志

    def _send(self, content, content_type="text/html; charset=utf-8", status=200):
        body = content.encode() if isinstance(content, str) else content
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/" or self.path == "/index.html":
            self._send(DASHBOARD_HTML)
        elif self.path == "/api/status":
            self._send(json.dumps(dashboard.to_dict(), ensure_ascii=False),
                       "application/json; charset=utf-8")
        elif self.path == "/health":
            self._send('{"ok":true}', "application/json; charset=utf-8")
        else:
            self._send("Not Found", status=404)


# ── ROS2 节点 ──
class WebDashboardNode(Node):
    def __init__(self):
        super().__init__("web_dashboard")

        self.declare_parameter("port", 8080)
        self.declare_parameter("host", "0.0.0.0")

        port = self.get_parameter("port").value
        host = self.get_parameter("host").value

        # 订阅
        self.create_subscription(String, "/patrol/state", self.state_cb, 10)
        self.create_subscription(String, "/patrol/stats", self.stats_cb, 10)
        self.create_subscription(BatteryState, "/battery_status", self.battery_cb, 10)

        # 启动 HTTP 服务器 (独立线程)
        self._httpd = HTTPServer((host, port), DashboardHandler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

        self.get_logger().info(f"🌐 仪表盘: http://{host}:{port}")

    def state_cb(self, msg: String):
        dashboard.state = msg.data
        dashboard.last_update = time.time()

    def stats_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        dashboard.stats_raw = data
        dashboard.current_waypoint = data.get("current_waypoint", 0)
        dashboard.waypoints_total = data.get("waypoints_total", 0)
        dashboard.loops_completed = data.get("loops_completed", 0)
        dashboard.waypoints_visited = data.get("waypoints_visited", 0)
        dashboard.trash_detections = data.get("trash_detections", 0)
        dashboard.last_update = time.time()

    def battery_cb(self, msg: BatteryState):
        dashboard.battery_pct = msg.percentage * 100
        dashboard.battery_v = msg.voltage
        dashboard.battery_charging = (
            msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING)

    def destroy_node(self):
        self._httpd.shutdown()
        super().destroy_node()


def main():
    rclpy.init()
    node = WebDashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
