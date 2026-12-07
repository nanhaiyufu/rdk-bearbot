#!/usr/bin/env python3
"""Q1 上身关节实时监视网页（跑在 RDK X5 上，全程只读）。

只订阅 /upper_body_joint_states（sensor_msgs/JointState，BEST_EFFORT，持续上报），
不发布任何话题、不调用任何服务、不下发任何指令。

用法（经 start.sh 加载 ROS/SDK 环境）：
  ./start.sh                 # 监听 0.0.0.0:8082
  ./start.sh --port 9000

浏览器打开  http://<X5的IP>:8082/  ：
  - 火柴人正视图（肩 roll）+ 侧视图（肩 pitch + 肘弯曲）
  - 全部关节角度表，每秒刷新
  - 页面显示"最近一帧是几秒前"，数据延迟一目了然。

实测注意（2026-12-06）：
  - 文档写的 /aima/hal/joint/state 不存在，真实话题是 /upper_body_joint_states。
  - 发布者为 legged_odom_node；持续订阅时连续上报（实测帧龄 0.01s）；只填 position。
  - 一次性 ros2 topic echo 反而难收到，勿据此判断话题"慢速"。
"""
import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

TOPIC = '/upper_body_joint_states'


class JointStore:
    """线程安全地保存最近一帧关节状态。与 ROS 解耦，便于离线测试。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.joints = {}
        self.frames = 0
        self.last_mono = None
        self.last_wall = None

    def update(self, names, positions):
        with self.lock:
            self.joints = {str(n): float(p) for n, p in zip(names, positions)}
            self.frames += 1
            self.last_mono = time.monotonic()
            self.last_wall = time.time()

    def snapshot(self):
        with self.lock:
            age = (None if self.last_mono is None
                   else round(time.monotonic() - self.last_mono, 2))
            return {
                'ok': True,
                'topic': TOPIC,
                'frames': self.frames,
                'age_s': age,
                'stamp': self.last_wall,
                'joints': [
                    {'name': k, 'rad': round(v, 5),
                     'deg': round(v * 180.0 / math.pi, 2)}
                    for k, v in self.joints.items()
                ],
            }


PAGE = """<!DOCTYPE html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Q1 关节实时监视</title>
<style>
  :root { color-scheme: dark; }
  body { margin:0; background:#14161a; color:#e8eaed;
         font-family:system-ui,"Microsoft YaHei",sans-serif; }
  header { padding:14px 18px; display:flex; align-items:center; gap:12px;
           background:#1d2026; border-bottom:1px solid #2c3038; }
  h1 { font-size:17px; margin:0; }
  #badge { font-size:12px; padding:3px 10px; border-radius:10px;
           background:#5f2120; color:#ffb4ab; }
  #badge.live { background:#1e4620; color:#a8dab5; }
  #badge.slow { background:#5c4a12; color:#ffe08a; }
  #meta { font-size:12px; color:#9aa0a6; margin-left:auto; }
  main { display:flex; flex-wrap:wrap; gap:16px; padding:16px; }
  .card { background:#1d2026; border:1px solid #2c3038; border-radius:10px;
          padding:12px; }
  .card h2 { font-size:13px; margin:0 0 8px; color:#9aa0a6;
             font-weight:normal; }
  svg { display:block; }
  table { border-collapse:collapse; font-size:13px; min-width:430px; }
  td,th { padding:5px 8px; border-bottom:1px solid #2c3038; text-align:left; }
  th { color:#9aa0a6; font-weight:normal; font-size:12px; }
  td.deg { font-variant-numeric:tabular-nums; text-align:right; width:76px; }
  .bar { position:relative; width:150px; height:10px; background:#2c3038;
         border-radius:5px; overflow:hidden; }
  .bar i { position:absolute; top:0; height:100%; background:#7aa2f7; }
  .bar b { position:absolute; left:50%; top:0; width:1px; height:100%;
           background:#565f6b; }
  .hint { font-size:12px; color:#9aa0a6; padding:0 18px 16px; }
</style>
</head>
<body>
<header>
  <h1>Q1 上身关节实时监视</h1>
  <span id="badge">连接中…</span>
  <span id="meta"></span>
</header>
<main>
  <div class="card"><h2>正视图（肩 roll 侧张）</h2>
    <svg id="front" width="240" height="240" viewBox="0 0 240 240"></svg>
  </div>
  <div class="card"><h2>侧视图（肩 pitch + 肘弯曲，面向右）</h2>
    <svg id="side" width="240" height="240" viewBox="0 0 240 240"></svg>
  </div>
  <div class="card"><h2>关节角度（度）</h2>
    <table><thead><tr><th>关节</th><th style="text-align:right">角度</th>
      <th>±180°</th></tr></thead><tbody id="rows"></tbody></table>
  </div>
</main>
<p class="hint">角度随 /upper_body_joint_states 实时更新，
以右上角"几秒前"为准。用手轻掰手臂（放松状态），下一帧即可看到变化。
本页面只读，不会向机器人发送任何指令。</p>
<script>
const $ = id => document.getElementById(id);
const D2R = Math.PI / 180;
function seg(svg, x1, y1, x2, y2, color, w) {
  const l = document.createElementNS('http://www.w3.org/2000/svg', 'line');
  l.setAttribute('x1', x1); l.setAttribute('y1', y1);
  l.setAttribute('x2', x2); l.setAttribute('y2', y2);
  l.setAttribute('stroke', color); l.setAttribute('stroke-width', w);
  l.setAttribute('stroke-linecap', 'round'); svg.appendChild(l);
}
function dot(svg, x, y, r, color) {
  const c = document.createElementNS('http://www.w3.org/2000/svg', 'circle');
  c.setAttribute('cx', x); c.setAttribute('cy', y); c.setAttribute('r', r);
  c.setAttribute('fill', color); svg.appendChild(c);
}
function torso(svg, cx) {
  dot(svg, cx, 38, 16, '#565f6b');                    // 头
  seg(svg, cx, 54, cx, 140, '#565f6b', 10);           // 躯干
  seg(svg, cx-26, 70, cx+26, 70, '#565f6b', 8);       // 肩线
  seg(svg, cx, 140, cx-14, 210, '#3f444d', 8);        // 腿
  seg(svg, cx, 140, cx+14, 210, '#3f444d', 8);
}
function drawFront(j) {
  const svg = $('front'); svg.innerHTML = ''; torso(svg, 120);
  const L1 = 42, L2 = 38;
  for (const side of ['left', 'right']) {
    const sgn = side === 'left' ? -1 : 1;             // 屏幕方向
    const roll = (j[side + '_shoulder_roll_joint'] || 0);
    const out = side === 'left' ? roll : -roll;       // 向外为正
    const el = j[side + '_elbow_joint'] || 0;
    const sx = 120 + sgn * 26, sy = 70;
    const x1 = sx + sgn * L1 * Math.sin(out), y1 = sy + L1 * Math.cos(out);
    const l2 = L2 * Math.max(0.15, Math.cos(el));     // 肘弯曲在正视图投影变短
    const x2 = x1 + sgn * l2 * Math.sin(out), y2 = y1 + l2 * Math.cos(out);
    const col = side === 'left' ? '#7aa2f7' : '#9ece6a';
    seg(svg, sx, sy, x1, y1, col, 7); seg(svg, x1, y1, x2, y2, col, 6);
    dot(svg, x1, y1, 4, '#e8eaed');
  }
}
function drawSide(j) {
  const svg = $('side'); svg.innerHTML = '';
  dot(svg, 110, 38, 16, '#565f6b');
  seg(svg, 110, 54, 110, 140, '#565f6b', 10);
  seg(svg, 110, 140, 104, 210, '#3f444d', 8);
  seg(svg, 110, 140, 118, 210, '#3f444d', 8);
  const L1 = 42, L2 = 38;
  for (const side of ['left', 'right']) {
    const pitch = j[side + '_shoulder_pitch_joint'] || 0;
    const el = j[side + '_elbow_joint'] || 0;
    const sx = 110, sy = 70;
    const x1 = sx + L1 * Math.sin(pitch), y1 = sy + L1 * Math.cos(pitch);
    const a2 = pitch + el;
    const x2 = x1 + L2 * Math.sin(a2), y2 = y1 + L2 * Math.cos(a2);
    const col = side === 'left' ? '#7aa2f7' : '#9ece6a';
    seg(svg, sx, sy, x1, y1, col, side === 'left' ? 7 : 5);
    seg(svg, x1, y1, x2, y2, col, side === 'left' ? 6 : 4);
    dot(svg, x1, y1, 3.5, '#e8eaed');
  }
}
function render(d) {
  const badge = $('badge');
  if (!d.frames) {
    badge.textContent = '等待首帧…（可能需 10~20 秒）';
    badge.className = ''; $('meta').textContent = '';
    return;
  }
  const age = d.age_s;
  badge.textContent = age < 5 ? 'LIVE' : '数据延迟';
  badge.className = age < 5 ? 'live' : 'slow';
  $('meta').textContent = '第 ' + d.frames + ' 帧 · ' + age + ' 秒前';
  const j = {}; for (const it of d.joints) j[it.name] = it.rad;
  drawFront(j); drawSide(j);
  const rows = d.joints.map(it => {
    const pct = Math.min(Math.abs(it.deg) / 180, 1) * 50;
    const left = it.deg >= 0 ? 50 : 50 - pct;
    return '<tr><td>' + it.name + '</td>' +
      '<td class="deg">' + it.deg.toFixed(1) + '°</td>' +
      '<td><div class="bar"><b></b>' +
      '<i style="left:' + left + '%;width:' + pct + '%"></i></div></td></tr>';
  }).join('');
  $('rows').innerHTML = rows;
}
async function tick() {
  try {
    const r = await fetch('/api/joints', {cache: 'no-store'});
    render(await r.json());
  } catch (e) {
    $('badge').textContent = '服务不可达'; $('badge').className = '';
  }
}
tick(); setInterval(tick, 1000);
</script>
</body>
</html>
"""


def make_handler(store):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/' or self.path.startswith('/index'):
                body = PAGE.encode('utf-8')
                ctype = 'text/html; charset=utf-8'
            elif self.path == '/api/joints':
                body = json.dumps(store.snapshot()).encode('utf-8')
                ctype = 'application/json; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass
    return Handler


def run_ros(store, stop, ready):
    """只读订阅线程。ROS 导入放在函数内，便于无 ROS 环境离线测试。"""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    rclpy.init()
    node = rclpy.create_node('q1_joint_web')
    node.create_subscription(
        JointState, TOPIC,
        lambda m: store.update(m.name, m.position),
        qos_profile_sensor_data)
    print('SUBSCRIBED %s (read-only)' % TOPIC, flush=True)
    ready.set()  # rclpy.init 已装完它自己的信号处理器，主线程随后可接管
    try:
        while not stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
    except Exception:
        pass  # 收到 SIGTERM 后 context 失效属预期，安静退出
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


def main(argv=None):
    p = argparse.ArgumentParser(description='Q1 joint monitor web (read-only)')
    p.add_argument('--port', type=int, default=8082)
    p.add_argument('--bind', default='0.0.0.0')
    p.add_argument('--no-ros', action='store_true',
                   help='Offline UI debug: serve page without subscribing')
    a = p.parse_args(argv)
    import signal
    store = JointStore()
    stop = threading.Event()
    ready = threading.Event()
    if not a.no_ros:
        t = threading.Thread(target=run_ros, args=(store, stop, ready),
                             daemon=True)
        t.start()
        ready.wait(timeout=15)

    def _term(signum, frame):
        raise SystemExit(0)
    # 接管 rclpy 装的 SIGTERM：它只关 context 不退进程，会让 systemd 停止挂 90s
    signal.signal(signal.SIGTERM, _term)
    signal.signal(signal.SIGINT, _term)
    srv = ThreadingHTTPServer((a.bind, a.port), make_handler(store))
    print('LISTENING http://%s:%d/  (Ctrl+C to quit)' % (a.bind, a.port),
          flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        srv.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())