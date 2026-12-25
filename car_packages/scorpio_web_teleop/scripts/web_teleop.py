#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Scorpio Web Teleop
==================
一个零额外依赖（只用 Python 标准库 + rospy）的网页键盘遥控节点。

- 网页：http://127.0.0.1:8180
- 话题：/cmd_vel (geometry_msgs/Twist)
- 安全：
  * 默认未使能，必须点“使能”后才能发速度；
  * 页面失焦/切后台/关闭 -> 自动停车；
  * 0.5 s 没收到网页命令 -> 自动停车；
  * 服务端硬限速 + 加速度平滑；
  * 大号 STOP 按钮。
- 保存地图：POST /api/save_map -> rosrun map_server map_saver
"""

import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rospy
from geometry_msgs.msg import Twist

try:
    import rospkg
    PKG_DIR = rospkg.RosPack().get_path('scorpio_web_teleop')
except Exception:
    PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

WWW_DIR = os.path.join(PKG_DIR, 'www')
MAP_DIR = os.path.expanduser('~/xsysuise_racing/run/maps')


def clamp(value, low, high):
    return max(low, min(high, value))


class WebTeleopState:
    def __init__(self):
        self.lock = threading.Lock()
        self.max_linear = 0.25          # m/s，硬上限
        self.max_angular = 0.8          # rad/s，硬上限
        self.accel_linear = 0.5         # m/s^2
        self.accel_angular = 1.5        # rad/s^2
        self.timeout = 0.5              # s，网页命令超时
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.enabled = False
        self.stopping = False
        self.last_cmd = 0.0
        self.last_save = ''
        self.save_status = 'idle'
        self.saving = False
        self.pub = None

    def set_cmd(self, linear, angular, active):
        with self.lock:
            now = time.time()
            if not active:
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.enabled = False
            else:
                self.enabled = True
                self.stopping = False
                self.target_linear = clamp(float(linear), -self.max_linear, self.max_linear)
                self.target_angular = clamp(float(angular), -self.max_angular, self.max_angular)
            if not active:
                self.stopping = True
            self.last_cmd = now

    def stop(self):
        with self.lock:
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.enabled = False
            self.stopping = True
            self.last_cmd = time.time()

    def step(self, dt):
        with self.lock:
            now = time.time()
            if self.enabled and (now - self.last_cmd > self.timeout):
                self.target_linear = 0.0
                self.target_angular = 0.0
                self.enabled = False
                self.stopping = True

            # When disabled and already stopped, publish nothing. This is
            # important when move_base owns /cmd_vel: web_teleop must not
            # interleave zero commands during navigation.
            if not self.enabled and not self.stopping:
                return 0.0, 0.0

            tl = clamp(self.target_linear, -self.max_linear, self.max_linear)
            ta = clamp(self.target_angular, -self.max_angular, self.max_angular)

            dl = clamp(tl - self.current_linear, -self.accel_linear * dt, self.accel_linear * dt)
            da = clamp(ta - self.current_angular, -self.accel_angular * dt, self.accel_angular * dt)

            self.current_linear += dl
            self.current_angular += da

            if abs(self.current_linear) < 0.005 and abs(tl) < 0.005:
                self.current_linear = 0.0
            if abs(self.current_angular) < 0.01 and abs(ta) < 0.01:
                self.current_angular = 0.0

            if not self.enabled and abs(self.current_linear) < 0.005 and abs(self.current_angular) < 0.01:
                self.stopping = False

            return self.current_linear, self.current_angular

    def publishing(self):
        with self.lock:
            return self.enabled or self.stopping

    def snapshot(self):
        with self.lock:
            base_connected = bool(self.pub and self.pub.get_num_connections() > 0)
            return {
                'max_linear': self.max_linear,
                'max_angular': self.max_angular,
                'linear': round(self.current_linear, 4),
                'angular': round(self.current_angular, 4),
                'target_linear': round(self.target_linear, 4),
                'target_angular': round(self.target_angular, 4),
                'enabled': self.enabled,
                'base_connected': base_connected,
                'ros_ok': not rospy.is_shutdown(),
                'last_save': self.last_save,
                'save_status': self.save_status,
                'saving': self.saving,
                'recommend_linear': '0.10-0.15 m/s',
            }


def save_map_worker(state, fixed=False):
    with state.lock:
        if state.saving:
            return
        state.saving = True
        state.save_status = 'saving'

    try:
        os.makedirs(MAP_DIR, exist_ok=True)
        if fixed:
            base = os.path.join(MAP_DIR, 'auto_map')
        else:
            stamp = time.strftime('%Y%m%d_%H%M%S')
            base = os.path.join(MAP_DIR, 'web_map_' + stamp)
        proc = subprocess.run(
            ['rosrun', 'map_server', 'map_saver', '-f', base],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=30,
        )
        if proc.returncode == 0 and os.path.exists(base + '.yaml'):
            with state.lock:
                state.last_save = base
                state.save_status = 'saved'
        else:
            msg = (proc.stdout or '').strip()
            with state.lock:
                state.save_status = 'error: ' + (msg[-240:] if msg else 'map_saver failed')
    except Exception as exc:
        with state.lock:
            state.save_status = 'error: ' + str(exc)
    finally:
        with state.lock:
            state.saving = False


def auto_save_worker(state, interval):
    interval = max(5.0, float(interval))
    while not rospy.is_shutdown():
        rospy.sleep(interval)
        if rospy.is_shutdown():
            break
        if not state.saving:
            save_map_worker(state, fixed=True)


class Handler(BaseHTTPRequestHandler):
    state = None

    def _json(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _html(self):
        path = os.path.join(WWW_DIR, 'index.html')
        try:
            with open(path, 'rb') as fh:
                data = fh.read()
        except OSError:
            self.send_error(500, 'index.html missing')
            return
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlparse(self.path).path
        if path in ('/', '/index.html'):
            self._html()
        elif path == '/api/state':
            self._json(200, self.state.snapshot())
        elif path == '/favicon.ico':
            self.send_response(204)
            self.end_headers()
        else:
            self.send_error(404)

    def do_POST(self):
        path = urlparse(self.path).path
        length = int(self.headers.get('Content-Length', '0') or 0)
        raw = self.rfile.read(length) if length else b'{}'
        try:
            data = json.loads(raw.decode('utf-8') or '{}')
        except Exception:
            data = {}

        if path == '/api/cmd':
            self.state.set_cmd(
                data.get('linear', 0.0),
                data.get('angular', 0.0),
                bool(data.get('active', False)),
            )
            self._json(200, self.state.snapshot())
        elif path == '/api/stop':
            self.state.stop()
            self._json(200, self.state.snapshot())
        elif path == '/api/save_map':
            threading.Thread(target=save_map_worker, args=(self.state,), daemon=True).start()
            self._json(200, {'ok': True, 'status': 'saving'})
        else:
            self.send_error(404)

    def log_message(self, fmt, *args):
        # 保持终端安静；需要调试时改成 rospy.loginfo
        pass


def control_loop(state, pub, rate_hz):
    rate = rospy.Rate(rate_hz)
    last = time.time()
    while not rospy.is_shutdown():
        now = time.time()
        dt = max(0.001, min(0.1, now - last))
        last = now
        # Do not publish at all while disabled and stopped; otherwise the
        # 20 Hz zero stream would fight move_base during navigation.
        if state.publishing():
            linear, angular = state.step(dt)
            msg = Twist()
            msg.linear.x = linear
            msg.angular.z = angular
            pub.publish(msg)
        rate.sleep()
    pub.publish(Twist())


def main():
    if os.getenv("ROS_MASTER_URI", "").rstrip("/") != "http://127.0.0.1:11321":
        raise SystemExit("请先加载本组 team_env.bash")
    rospy.init_node('web_teleop')
    state = WebTeleopState()
    state.max_linear = float(rospy.get_param('~max_linear', 0.25))
    state.max_angular = float(rospy.get_param('~max_angular', 0.8))
    state.accel_linear = float(rospy.get_param('~accel_linear', 0.5))
    state.accel_angular = float(rospy.get_param('~accel_angular', 1.5))
    state.timeout = float(rospy.get_param('~command_timeout', 0.5))
    port = int(rospy.get_param('~port', 8180))
    # SSH-only architecture: bind loopback by default; console reaches this
    # API via SSH remote curl.
    bind_host = str(rospy.get_param('~bind_host', '127.0.0.1'))
    if bind_host != "127.0.0.1" or port != 8180:
        raise SystemExit("仅允许本组车端回环端口 8180")
    rate_hz = float(rospy.get_param('~rate', 20.0))
    auto_save_interval = float(rospy.get_param('~auto_save_interval', 0.0))

    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
    state.pub = pub
    Handler.state = state

    server = ThreadingHTTPServer((bind_host, port), Handler)
    server.daemon_threads = True

    def shutdown():
        state.stop()
        pub.publish(Twist())
        try:
            server.shutdown()
        except Exception:
            pass

    rospy.on_shutdown(shutdown)
    threading.Thread(target=control_loop, args=(state, pub, rate_hz), daemon=True).start()
    if auto_save_interval > 0:
        threading.Thread(target=auto_save_worker, args=(state, auto_save_interval), daemon=True).start()
    threading.Thread(target=server.serve_forever, daemon=True).start()

    rospy.loginfo('web_teleop: http://%s:%d  max_linear=%.2f m/s max_angular=%.2f rad/s',
                  bind_host, port, state.max_linear, state.max_angular)
    rospy.loginfo('web_teleop: map save dir = %s', MAP_DIR)
    rospy.spin()


if __name__ == '__main__':
    main()
