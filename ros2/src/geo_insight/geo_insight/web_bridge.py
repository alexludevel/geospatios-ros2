#!/usr/bin/env python3
import json
import queue
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geo_interface.msg import GeoSimpleKeyboardInfo
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2

_node_ref = None

HTML_PAGE = """<!DOCTYPE html>
<html lang="zh">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0">
  <title>无人机控制</title>
  <style>
    *{box-sizing:border-box;margin:0;padding:0}
    body{background:#111;color:#fff;font-family:'Segoe UI',Arial,sans-serif;padding:12px;user-select:none;-webkit-user-select:none}
    h1{text-align:center;font-size:14px;color:#555;margin-bottom:10px;letter-spacing:3px}
    .videos{display:flex;gap:8px;margin-bottom:14px}
    .video-box{flex:1;min-width:0}
    .video-box span{display:block;text-align:center;font-size:11px;color:#555;margin-bottom:3px}
    .video-box img{width:100%;border-radius:5px;border:1px solid #2a2a2a;display:block;background:#1a1a1a}
    .controls{display:flex;justify-content:center;align-items:flex-start;gap:28px}
    .dpad{display:grid;grid-template-columns:repeat(3,60px);grid-template-rows:repeat(3,60px);gap:5px}
    .altpad{display:grid;grid-template-columns:60px;grid-template-rows:repeat(3,60px);gap:5px}
    .btn{background:#1a1a2a;border:1px solid #2a2a3a;border-radius:8px;color:#aaa;font-size:24px;cursor:pointer;display:flex;align-items:center;justify-content:center;touch-action:none;transition:background .05s,border-color .05s;width:100%;height:100%}
    .btn:active,.btn.pressed{background:#1a3060;border-color:#3a6fff;color:#fff}
    .btn.stop-btn{background:#2a1a1a;border-color:#5a2a2a;font-size:14px;color:#888}
    .btn.stop-btn:active,.btn.stop-btn.pressed{background:#602020;border-color:#ff4040}
    .empty{background:transparent;border:none;cursor:default}
    .pad-label{text-align:center;font-size:11px;color:#444;margin-top:6px}
    .vel-bar{display:flex;justify-content:center;gap:16px;margin-top:12px;font-size:12px;color:#555;font-family:monospace}
    .vel-bar span b{color:#888}
    .status{text-align:center;font-size:11px;color:#333;margin-top:8px}
  </style>
</head>
<body>
  <h1>DRONE CONTROL</h1>
  <div class="videos">
    <div class="video-box">
      <span>摄像头</span>
      <img src="/video/camera" alt="camera">
    </div>
    <div class="video-box">
      <span>激光雷达（俯视）</span>
      <img src="/video/lidar" alt="lidar">
    </div>
  </div>
  <div class="controls">
    <div>
      <div class="dpad">
        <div class="btn empty"></div>
        <div class="btn" data-cmd="forward">▲</div>
        <div class="btn empty"></div>
        <div class="btn" data-cmd="left">◀</div>
        <div class="btn stop-btn" data-cmd="stop">■</div>
        <div class="btn" data-cmd="right">▶</div>
        <div class="btn empty"></div>
        <div class="btn" data-cmd="backward">▼</div>
        <div class="btn empty"></div>
      </div>
      <div class="pad-label">前 / 后 / 左 / 右</div>
    </div>
    <div>
      <div class="altpad">
        <div class="btn" data-cmd="up">↑</div>
        <div class="btn stop-btn" data-cmd="stop">■</div>
        <div class="btn" data-cmd="down">↓</div>
      </div>
      <div class="pad-label">升 / 降</div>
    </div>
  </div>
  <div class="vel-bar">
    <span>前后 <b id="vx">0</b></span>
    <span>左右 <b id="vy">0</b></span>
    <span>升降 <b id="vz">0</b></span>
  </div>
  <div class="status" id="status">连接至 <span id="addr"></span></div>

  <script>
    document.getElementById('addr').textContent = window.location.host;

    const X_STEP=5, X_MAX=100, Z_STEP=2, Z_MAX=50;
    const vel={x:0,y:0,z:0};
    let interval=null, activeCmd=null;
    const vxEl=document.getElementById('vx');
    const vyEl=document.getElementById('vy');
    const vzEl=document.getElementById('vz');

    function updateUI(){vxEl.textContent=vel.x;vyEl.textContent=vel.y;vzEl.textContent=vel.z}

    function applyStep(cmd){
      if(cmd==='forward') vel.x=Math.min(vel.x+X_STEP,X_MAX);
      else if(cmd==='backward') vel.x=Math.max(vel.x-X_STEP,-X_MAX);
      else if(cmd==='left') vel.y=Math.max(vel.y-X_STEP,-X_MAX);
      else if(cmd==='right') vel.y=Math.min(vel.y+X_STEP,X_MAX);
      else if(cmd==='up') vel.z=Math.max(vel.z-Z_STEP,-Z_MAX);
      else if(cmd==='down') vel.z=Math.min(vel.z+Z_STEP,Z_MAX);
      else if(cmd==='stop'){vel.x=0;vel.y=0;vel.z=0;}
      updateUI();
    }

    function send(){
      fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify({x:vel.x,y:vel.y,z:vel.z,yaw:0})}).catch(()=>{});
    }

    function startCmd(cmd,el){
      if(activeCmd===cmd) return;
      stopAll();
      activeCmd=cmd;
      el.classList.add('pressed');
      applyStep(cmd); send();
      if(cmd!=='stop') interval=setInterval(()=>{applyStep(cmd);send();},100);
    }

    function stopAll(){
      if(interval){clearInterval(interval);interval=null;}
      document.querySelectorAll('.btn.pressed').forEach(b=>b.classList.remove('pressed'));
      activeCmd=null;
      vel.x=0;vel.y=0;vel.z=0;
      updateUI();
      send();
    }

    document.querySelectorAll('[data-cmd]').forEach(el=>{
      if(el.classList.contains('empty')) return;
      const cmd=el.dataset.cmd;
      el.addEventListener('mousedown',e=>{e.preventDefault();startCmd(cmd,el);});
      el.addEventListener('touchstart',e=>{e.preventDefault();startCmd(cmd,el);},{passive:false});
    });
    document.addEventListener('mouseup',stopAll);
    document.addEventListener('touchend',stopAll);
    document.addEventListener('touchcancel',stopAll);
  </script>
</body>
</html>"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # suppress per-request logs

    def do_GET(self):
        if self.path == '/':
            body = HTML_PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path in ('/video/camera', '/video/lidar'):
            self._mjpeg('camera' if 'camera' in self.path else 'lidar')
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == '/cmd':
            length = int(self.headers.get('Content-Length', 0))
            try:
                data = json.loads(self.rfile.read(length))
                x = data.get('x', 0.0)
                y = data.get('y', 0.0)
                z = data.get('z', 0.0)
                yaw = data.get('yaw', 0.0)
                if x != 0.0 or y != 0.0 or z != 0.0:
                    print(f"[web_bridge] HTTP cmd: x={x:.1f} y={y:.1f} z={z:.1f}", flush=True)
                if _node_ref:
                    _node_ref.queue_cmd(x, y, z, yaw)
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(b'{"ok":true}')
            except Exception:
                self.send_response(400)
                self.end_headers()
        else:
            self.send_response(404)
            self.end_headers()

    def _mjpeg(self, stream_type):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        try:
            while True:
                frame = None
                if _node_ref:
                    frame = (_node_ref.get_camera_frame()
                             if stream_type == 'camera'
                             else _node_ref.get_lidar_frame())
                if frame is None:
                    frame = _placeholder()
                _, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                data = jpg.tobytes()
                self.wfile.write(
                    b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                    + str(len(data)).encode()
                    + b'\r\n\r\n'
                    + data
                    + b'\r\n'
                )
                self.wfile.flush()
                time.sleep(1.0 / 15)  # 15 FPS cap
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass


def _placeholder(w=640, h=360):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    cv2.putText(img, 'Waiting for data...', (60, h // 2),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (60, 60, 60), 2)
    return img


class WebBridge(Node):
    def __init__(self):
        super().__init__('web_bridge')
        self._bridge = CvBridge()
        self._camera_frame = None
        self._lidar_frame = None
        self._lock = threading.Lock()

        self.declare_parameter('camera_topic', '/airsim_node/drone_1/front_center/Scene')
        self.declare_parameter('lidar_topic', '/airsim_node/drone_1/lidar/LidarSensor1')
        self.declare_parameter('web_port', 8888)

        cam = self.get_parameter('camera_topic').value
        lid = self.get_parameter('lidar_topic').value
        self.port = self.get_parameter('web_port').value

        self.create_subscription(Image, cam, self._camera_cb, 1)
        self.create_subscription(PointCloud2, lid, self._lidar_cb, 1)
        self._cmd_pub = self.create_publisher(GeoSimpleKeyboardInfo, '/geo_insight/web_cmd', 1)
        # 直接发布到 keyboard_velocity topic，无需 keyboard_velocity 节点 / Publish directly to keyboard_velocity topic, bypassing the keyboard_velocity node
        self._vel_pub = self.create_publisher(GeoSimpleKeyboardInfo, '/geo_insight/keyboard_velocity', 1)
        # 用 queue 从 HTTP 线程安全地传递指令给 ROS executor 线程 / Use a queue to safely pass commands from the HTTP thread to the ROS executor thread
        self._cmd_queue = queue.Queue(maxsize=20)
        self.create_timer(0.05, self._flush_cmd_queue)  # 20Hz
        self.get_logger().info(f'Web UI → http://0.0.0.0:{self.port}')

    # ── callbacks ──────────────────────────────────────────────────────────

    def _camera_cb(self, msg):
        try:
            img = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            img = self._bridge.imgmsg_to_cv2(msg, 'passthrough')
            if img.ndim == 3 and img.shape[2] == 3:
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        with self._lock:
            self._camera_frame = img

    def _lidar_cb(self, msg):
        img = self._pc2_to_bev(msg)
        with self._lock:
            self._lidar_frame = img

    def _pc2_to_bev(self, msg, size=400, range_m=50.0):
        img = np.zeros((size, size, 3), dtype=np.uint8)
        n = msg.width * msg.height
        if n == 0:
            return img
        cx = cy = size // 2
        scale = size / (2.0 * range_m)
        ps = msg.point_step
        raw = bytes(msg.data)
        off = {f.name: f.offset for f in msg.fields}
        xo, yo, zo = off.get('x', 0), off.get('y', 4), off.get('z', 8)
        step = max(1, n // 3000)
        for i in range(0, n, step):
            b = i * ps
            x = struct.unpack_from('f', raw, b + xo)[0]
            y = struct.unpack_from('f', raw, b + yo)[0]
            z = struct.unpack_from('f', raw, b + zo)[0]
            px, py = int(cx + y * scale), int(cy - x * scale)
            if 0 <= px < size and 0 <= py < size:
                h = max(0, min(255, int((z + 5) * 20)))
                img[py, px] = (0, h, 255 - h)
        return img

    # ── public ─────────────────────────────────────────────────────────────

    def get_camera_frame(self):
        with self._lock:
            return self._camera_frame.copy() if self._camera_frame is not None else None

    def get_lidar_frame(self):
        with self._lock:
            return self._lidar_frame.copy() if self._lidar_frame is not None else None

    def queue_cmd(self, x, y, z, yaw):
        msg = GeoSimpleKeyboardInfo()
        msg.x = float(x)
        msg.y = float(y)
        msg.z = float(z)
        msg.yaw = float(yaw)
        try:
            self._cmd_queue.put_nowait(msg)
        except queue.Full:
            pass

    def _flush_cmd_queue(self):
        # ROS executor 线程中消费队列并发布 / Drain the command queue and publish within the ROS executor thread
        while not self._cmd_queue.empty():
            try:
                msg = self._cmd_queue.get_nowait()
                if msg.x != 0.0 or msg.y != 0.0 or msg.z != 0.0:
                    print(f"[web_bridge] Publishing to ROS: z={msg.z:.1f}", flush=True)
                self._cmd_pub.publish(msg)
                self._vel_pub.publish(msg)
            except queue.Empty:
                break


def main(args=None):
    rclpy.init(args=args)
    global _node_ref
    node = WebBridge()
    _node_ref = node

    ThreadingHTTPServer.allow_reuse_address = True
    server = ThreadingHTTPServer(('0.0.0.0', node.port), _Handler)
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()

    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
