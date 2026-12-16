# 12/16 리드: 시연 전 배치 점검용 실시간 화면 (읽기 전용). LIMO 를 출발 자리에 두면 map.yaml 의 식기함·식탁(출발 자리 기준)을
# 라이다 위에 그린다. http://<LIMO>:8790  (1 초마다 새로고침). 아무것도 publish 안 함.
import sys, os, math, time, threading, io, yaml, http.server
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
sys.path[:0] = ['/home/wego/ts_demo/nav2']
src = open('/home/wego/ts_demo/nav2/ts_localizer.py').read(); ns = {}
exec('import math\nimport numpy as np\n' + src[src.index('def v_holder'):src.index('\n\nclass LocCore')], ns)
M = yaml.safe_load(open(os.path.expanduser('~/.config/ts_demo/map.yaml')))
LIDAR_X = 0.0
JPG = [b'']
def render(s):
    S = 720; im = np.full((S, S, 3), 255, np.uint8); c = (S // 2, S // 2 + 200); sc = 160
    P = lambda x, y: (int(c[0] - y * sc), int(c[1] - x * sc))
    for k in (0.5, 1, 1.5, 2, 2.5):
        cv2.circle(im, c, int(k * sc), (225, 225, 225), 1); cv2.putText(im, '%.1fm' % k, (c[0] + 4, c[1] - int(k * sc) + 14), 0, 0.4, (150, 150, 150), 1)
    def box(cx, cy, yaw, w, h, col, th=2):
        pts = [(cx + math.cos(yaw) * a * w / 2 - math.sin(yaw) * b * h / 2, cy + math.sin(yaw) * a * w / 2 + math.cos(yaw) * b * h / 2) for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        cv2.polylines(im, [np.array([P(*p) for p in pts])], True, col, th)
    for f in M.get('furniture') or []:
        box(float(f['x']), float(f['y']), float(f['yaw']), float(f['w']), float(f['h']), (255, 0, 255), 3)
        cv2.putText(im, f['id'], P(float(f['x']), float(f['y'])), 0, 0.6, (255, 0, 255), 2)
    R = np.asarray(s.ranges, float); a = s.angle_min + s.angle_increment * np.arange(len(R)); ok = np.isfinite(R) & (R > 0.05) & (R < 3)
    for x, y in zip(R[ok] * np.cos(a[ok]), R[ok] * np.sin(a[ok])):
        cv2.circle(im, P(x, y), 2, (0, 0, 0), -1)
    hv = ns['v_holder'](float(s.angle_min), float(s.angle_increment), s.ranges)
    if hv:
        box(hv['center'][0], hv['center'][1], hv['yaw'], 0.6, 0.4, (0, 160, 0), 2); cv2.circle(im, P(*hv['apex']), 6, (0, 0, 255), -1)
    cv2.rectangle(im, (c[0] - 16, c[1] - 12), (c[0] + 16, c[1] + 22), (0, 0, 255), 2); cv2.arrowedLine(im, c, (c[0], c[1] - 50), (0, 0, 255), 2)
    for i, (t, col) in enumerate([('LIMO = start pose (red)', (0, 0, 255)), ('magenta = saved map.yaml: move furniture here', (255, 0, 255)),
                                  ('black = lidar now', (0, 0, 0)), ('green = holder seen by V rule', (0, 160, 0)), (time.strftime('%H:%M:%S'), (100, 100, 100))]):
        cv2.putText(im, t, (10, 22 + 22 * i), 0, 0.6, col, 2)
    JPG[0] = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
class H(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith('/img'):
            self.send_response(200); self.send_header('Content-Type', 'image/jpeg'); self.send_header('Cache-Control', 'no-store'); self.end_headers(); self.wfile.write(JPG[0])
        else:
            b = b'<html><body style="margin:0;background:#fff"><img id=i src="/img" style="max-width:100%"><script>setInterval(()=>{document.getElementById("i").src="/img?"+Date.now()},700)</script></body></html>'
            self.send_response(200); self.send_header('Content-Type', 'text/html'); self.end_headers(); self.wfile.write(b)
rclpy.init(); n = Node('live_layout_view'); last = [0.0]
def cb(s):
    if time.time() - last[0] > 0.5:
        last[0] = time.time(); render(s)
n.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
threading.Thread(target=lambda: http.server.ThreadingHTTPServer(('0.0.0.0', 8790), H).serve_forever(), daemon=True).start()
print('live_layout http://0.0.0.0:8790', flush=True)
rclpy.spin(n)
