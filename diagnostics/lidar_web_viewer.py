import json
import re
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

SDK = "/home/demobot/rplidar_sdk/output/Linux/Release/ultra_simple"
PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_c0778d14b9d5ef11b3e4694b49d2c684-if00-port0"
BAUD = "460800"
lock = threading.Lock()
latest = {"status": "Starting lidar...", "points": []}

PAGE = r"""<!doctype html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RPLIDAR C1 Live View</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0b1220;color:#e5edf8;font:16px Arial}
header{height:64px;padding:12px 22px;display:flex;align-items:center;gap:24px;background:#111c2e}
h1{font-size:20px;margin:0}#status{color:#63e6a1}#stats{margin-left:auto;color:#a9bdd6}
main{height:calc(100vh - 64px);padding:14px;display:grid;place-items:center}
canvas{width:min(94vw,calc(100vh - 95px));height:min(94vw,calc(100vh - 95px));max-width:100%;background:#0e1728;border-radius:50%}
</style>
</head>
<body>
<header><h1>RPLIDAR C1</h1><span id="status">Connecting…</span><span id="stats"></span></header>
<main><canvas id="view"></canvas></main>
<script>
const canvas=document.querySelector("#view"),ctx=canvas.getContext("2d");
const status=document.querySelector("#status"),stats=document.querySelector("#stats");
let points=[];
function draw(){
  const dpr=devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;
  if(canvas.width!==w*dpr||canvas.height!==h*dpr){canvas.width=w*dpr;canvas.height=h*dpr;}
  ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);
  const cx=w/2,cy=h/2,R=Math.min(w,h)*.44,max=2,scale=R/max;
  ctx.strokeStyle="#26364d";ctx.fillStyle="#91a6c2";ctx.lineWidth=1;
  ctx.font="12px Arial";ctx.textAlign="left";
  for(let r=1;r<=max;r++){
    ctx.beginPath();ctx.arc(cx,cy,r*scale,0,Math.PI*2);ctx.stroke();
    if(r%2===0)ctx.fillText(r+" m",cx+4,cy-r*scale+14);
  }
  for(let a=0;a<360;a+=30){
    const t=a*Math.PI/180,x=cx+Math.sin(t)*R,y=cy-Math.cos(t)*R;
    ctx.beginPath();ctx.moveTo(cx,cy);ctx.lineTo(x,y);ctx.stroke();
  }
  [["N",0],["E",90],["S",180],["W",270]].forEach(([label,a])=>{
    const t=a*Math.PI/180;
    ctx.textAlign="center";ctx.fillStyle="#d7e4f5";
    ctx.fillText(label,cx+Math.sin(t)*(R+18),cy-Math.cos(t)*(R+18)+4);
  });
  for(const [angle,distance,quality] of points){
    if(distance<=0||distance>max)continue;
    const t=angle*Math.PI/180,x=cx-Math.sin(t)*distance*scale,y=cy-Math.cos(t)*distance*scale;
    ctx.fillStyle=`hsl(${190-distance/max*130},95%,62%)`;
    ctx.globalAlpha=Math.min(1,.45+quality/100);
    ctx.beginPath();ctx.arc(x,y,2.6,0,Math.PI*2);ctx.fill();
  }
  ctx.globalAlpha=1;
}
async function refresh(){
  try{
    const d=await(await fetch("/scan")).json();
    status.textContent=d.status;
    points=d.points||[];
    const valid=points.filter(p=>p[1]>0);
    const near=valid.length?Math.min(...valid.map(p=>p[1])).toFixed(2)+" m nearest":"";
    stats.textContent=valid.length+" points  "+near;
    draw();
  }catch(e){status.textContent="Waiting for lidar data";}
  setTimeout(refresh,120);
}
addEventListener("resize",draw);refresh();
</script>
</body>
</html>"""

def read_lidar():
    global latest
    pattern = re.compile(r"theta:\s*([\d.]+)\s+Dist:\s*([\d.]+)\s+Q:\s*(\d+)")
    points = []
    previous_angle = None
    try:
        proc = subprocess.Popen(
            ["stdbuf", "-oL", SDK, "--channel", "--serial", PORT, BAUD],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1
        )
        for line in proc.stdout:
            match = pattern.search(line)
            if not match:
                if "health status" in line:
                    with lock:
                        latest["status"] = "Lidar connected; starting scan…"
                elif "Error" in line:
                    with lock:
                        latest["status"] = line.strip()
                continue
            angle, mm, quality = float(match[1]), float(match[2]), int(match[3])
            if previous_angle is not None and angle < previous_angle - 180:
                with lock:
                    latest = {"status": "Scanning", "points": points}
                points = []
            previous_angle = angle
            if mm > 0:
                points.append([angle, mm / 1000, quality])
    except Exception as error:
        with lock:
            latest["status"] = str(error)

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/scan":
            with lock:
                body = json.dumps(latest).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
        else:
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass

threading.Thread(target=read_lidar, daemon=True).start()
print("Open http://127.0.0.1:8765 in Chromium on the Pi monitor.")
print("Press Ctrl+C here to stop.")
HTTPServer(("0.0.0.0", 8765), Handler).serve_forever()
