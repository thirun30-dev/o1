#!/usr/bin/env python3
"""
Optimus app server (runs on the Raspberry Pi).

One port serves:
  /            the built web app (../dist)
  /ws          rosbridge, behind the access code (rosbridge stays on 127.0.0.1)
  /api/*       ping, Pi power telemetry, usage log, manufacturer info, AI chat

Robot control is only offered to devices on the same local network.
"""

import argparse
import hmac
import ipaddress
import json
import logging
import math
import os
import re
import secrets
import shutil
import signal
import socket
import subprocess
import threading
import time
from pathlib import Path

import tornado.ioloop
import tornado.web
import tornado.websocket

HERE = Path(__file__).resolve().parent
DIST = HERE.parent / 'dist'
DATA = Path(os.environ.get('OPTIMUS_DATA', Path.home() / 'optimus_data'))
CHAT_MODEL = os.environ.get('OPTIMUS_CHAT_MODEL', 'claude-opus-5-5')
log = logging.getLogger('optimus_server')


# ---------------------------------------------------------------- access code
def load_token() -> str:
    path = DATA / 'app_token'
    if path.exists() and path.read_text().strip():
        return path.read_text().strip()
    alphabet = 'ABCDEFGHJKMNPQRSTUVWXYZ23456789'
    token = ''.join(secrets.choice(alphabet) for _ in range(8))
    DATA.mkdir(parents=True, exist_ok=True)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as handle:
        handle.write(token + '\n')
    return token


class Gate:
    """Access-code check with a lock-out after repeated failures."""

    def __init__(self, token):
        self.token = token
        self.failures = {}

    def check(self, ip, supplied) -> int:
        count, since = self.failures.get(ip, (0, 0.0))
        if count >= 8 and time.time() - since < 60:
            return 429
        if supplied and hmac.compare_digest(supplied.strip().upper().encode(), self.token.encode()):
            self.failures.pop(ip, None)
            return 200
        if supplied:
            self.failures[ip] = ((count + 1) if time.time() - since < 60 else 1, time.time())
        return 401


# ---------------------------------------------------------------- Pi telemetry
def _run(*cmd):
    if not shutil.which(cmd[0]):
        return None
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
        return out.stdout if out.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def _read(path):
    try:
        return Path(path).read_text()
    except OSError:
        return None


def pi_telemetry() -> dict:
    """Only measured values. Anything this host cannot measure is None."""
    model = (_read('/proc/device-tree/model') or '').strip('\x00 \n')
    data = {'hostname': socket.gethostname(), 'model': model or None,
            'is_pi': 'Raspberry Pi' in model, 'rails': [], 'input_5v': None,
            'throttled': None, 'cpu_temp': None, 'load': None,
            'mem_used_pct': None, 'wifi_dbm': None, 'uptime_s': None}

    adc = _run('vcgencmd', 'pmic_read_adc')  # Raspberry Pi 5 only
    if adc:
        volts, amps = {}, {}
        for name, kind, value in re.findall(r'(\S+)_([AV])\s+\w+\(\d+\)=([\d.]+)', adc):
            (volts if kind == 'V' else amps)[name] = float(value)
        data['rails'] = [{'name': n, 'volts': v, 'amps': amps.get(n)} for n, v in volts.items()]
        data['input_5v'] = volts.get('EXT5V')

    throttled = _run('vcgencmd', 'get_throttled')
    if throttled and '=' in throttled:
        bits = int(throttled.split('=')[1], 16)
        data['throttled'] = {'raw': hex(bits), 'undervoltage_now': bool(bits & 0x1),
                             'throttled_now': bool(bits & 0x4),
                             'undervoltage_since_boot': bool(bits & 0x10000)}

    temp = _read('/sys/class/thermal/thermal_zone0/temp')
    if temp:
        data['cpu_temp'] = int(temp) / 1000.0
    data['load'] = os.getloadavg()[0]
    mem = dict(re.findall(r'(\w+):\s+(\d+)', _read('/proc/meminfo') or ''))
    if 'MemTotal' in mem and 'MemAvailable' in mem:
        data['mem_used_pct'] = 100.0 * (1 - int(mem['MemAvailable']) / int(mem['MemTotal']))
    wifi = (_read('/proc/net/wireless') or '').strip().splitlines()
    if len(wifi) > 2:
        data['wifi_dbm'] = float(wifi[2].split()[3].rstrip('.'))
    uptime = _read('/proc/uptime')
    if uptime:
        data['uptime_s'] = float(uptime.split()[0])
    return data


# ---------------------------------------------------------------- same network
_networks = {'t': 0.0, 'list': [], 'ssid': None}


def local_networks():
    """(interfaces on real networks, Wi-Fi name), refreshed every 5 s."""
    if time.time() - _networks['t'] > 5:
        found = []
        try:
            for link in json.loads(_run('ip', '-j', 'addr', 'show') or '[]'):
                if link['ifname'] == 'lo' or link['ifname'].startswith(('docker', 'br-', 'veth', 'virbr')):
                    continue
                found += [ipaddress.ip_interface(f"{a['local']}/{a['prefixlen']}")
                          for a in link.get('addr_info', [])]
        except (ValueError, KeyError):
            pass
        _networks.update(t=time.time(), list=found,
                         ssid=(_run('iwgetid', '-r') or '').strip() or None)
    return _networks['list'], _networks['ssid']


def network_check(remote_ip: str) -> dict:
    """Is the caller on the same local network as the robot?"""
    interfaces, ssid = local_networks()
    client = ipaddress.ip_address(remote_ip.split('%')[0])
    client = getattr(client, 'ipv4_mapped', None) or client
    match = next((i for i in interfaces if client.version == i.version and client in i.network), None)
    robot = match or next((i for i in interfaces if i.version == 4), None)
    return {'client': str(client), 'robot': str(robot.ip) if robot else str(client),
            'ssid': ssid, 'same': bool(match or client.is_loopback)}


# ---------------------------------------------------------------- usage log
class UsageLog:
    """Persistent record of how the AMR has been used."""

    def __init__(self, path: Path):
        self.path = path
        self.lock = threading.Lock()
        self.data = {'since': time.time(), 'distance_m': 0.0, 'drive_s': 0.0,
                     'goals': [], 'events': []}
        try:
            self.data.update(json.loads(path.read_text()))
        except (OSError, ValueError):
            pass
        self.dirty = False

    def add(self, key, amount):
        with self.lock:
            self.data[key] += amount
            self.dirty = True

    def append(self, key, entry):
        with self.lock:
            self.data[key] = (self.data[key] + [{'t': time.time(), **entry}])[-200:]
            self.dirty = True

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.data))

    def save(self):
        with self.lock:
            if not self.dirty:
                return
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix('.tmp')
            tmp.write_text(json.dumps(self.data))
            tmp.replace(self.path)
            self.dirty = False


def start_ros_logger(usage: UsageLog, live: dict):
    """Watch ROS topics and record usage. The server still works without ROS."""
    try:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
    except ImportError:
        log.warning('rclpy not available: usage logging is off (source ROS first)')
        return False

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # main() handles signals
    node = rclpy.create_node('optimus_app_logger')
    st = {'odom': None, 'pose': None, 'goal': None, 'nav': None, 'mode': None, 'locations': []}

    def parsed(handler):
        def callback(msg):
            try:
                handler(json.loads(msg.data))
            except (ValueError, KeyError, TypeError) as exc:
                log.debug('bad message: %s', exc)
        return callback

    def on_odom(msg):
        p, now = msg.pose.pose.position, time.monotonic()
        speed = abs(msg.twist.twist.linear.x) + abs(msg.twist.twist.angular.z)
        if st['odom'] and speed > 0.01:
            x, y, t = st['odom']
            step, dt = math.hypot(p.x - x, p.y - y), now - t
            if step < 0.5 and dt < 1.0:  # ignore odometry resets
                usage.add('distance_m', step)
                usage.add('drive_s', dt)
        st['odom'] = (p.x, p.y, now)

    def on_pose(msg):
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['pose'] = (msg.pose.position.x, msg.pose.position.y, yaw, msg.header.frame_id)

    def on_command(cmd):
        if cmd.get('action') == 'navigate_to_pose':
            st['goal'] = {'name': 'Map point', 'x': cmd['x'], 'y': cmd['y'], 'yaw': cmd['yaw']}

    def on_location_command(cmd):
        if cmd.get('action') == 'navigate_to_location':
            for loc in st['locations']:
                if loc.get('name') == cmd.get('name'):
                    st['goal'] = {k: loc[k] for k in ('name', 'x', 'y', 'yaw')}

    def on_nav(data):
        status = data['status']
        previous, st['nav'] = st['nav'], status
        if status not in ('SUCCEEDED', 'FAILED', 'CANCELED') or previous in (None, status):
            return
        entry = {'result': status, **(st['goal'] or {'name': data.get('target') or 'Goal'})}
        pose, goal = st['pose'], st['goal']
        if status == 'SUCCEEDED' and goal and pose and pose[3] == 'map':
            entry['pos_error_m'] = math.hypot(pose[0] - goal['x'], pose[1] - goal['y'])
            d = pose[2] - goal['yaw']
            entry['yaw_error_deg'] = abs(math.degrees(math.atan2(math.sin(d), math.cos(d))))
        usage.append('goals', entry)

    def on_state(data):
        live['state'] = data
        if data['state'] != st['mode']:
            usage.append('events', {'type': 'mode', 'text': data['state']})
            st['mode'] = data['state']

    def on_health(data):
        live['health'] = data

    def on_map_result(data):
        usage.append('events', {'type': 'map', 'text': data['message']})

    def on_locations(data):
        st['locations'] = data

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    node.create_subscription(PoseStamped, '/amr/robot_pose', on_pose, 10)
    for topic, handler in (('/amr/command', on_command),
                           ('/amr/location_command', on_location_command),
                           ('/amr/navigation_status', on_nav),
                           ('/amr/system_state', on_state),
                           ('/amr/system_health', on_health),
                           ('/amr/map_operation_result', on_map_result),
                           ('/amr/locations', on_locations)):
        node.create_subscription(String, topic, parsed(handler), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    return True


# ---------------------------------------------------------------- chatbot
def manufacturer() -> dict:
    try:
        return json.loads((HERE / 'manufacturer.json').read_text())
    except (OSError, ValueError):
        return {}


def contact_text() -> str:
    info = manufacturer()
    fields = [('Company', 'company'), ('Email', 'email'), ('Phone', 'phone'),
              ('Address', 'address')]
    lines = [f'{label}: {info[key]}' for label, key in fields if info.get(key)]
    return '\n'.join(lines) or ('Manufacturer contact details have not been entered yet '
                                '(server/manufacturer.json).')


def offline_answer(question: str) -> str:
    """Keyword search over knowledge.md for when the AI service is unreachable."""
    q = question.lower()
    if re.search(r'contact|mail|address|company|manufactur|phone|warranty|repair|spare', q):
        return contact_text()
    words = {w for w in re.findall(r'[a-z0-9]+', q) if len(w) > 2}
    sections = (HERE / 'knowledge.md').read_text().split('\n## ')[1:]
    scored = sorted(((sum(w in s.lower() for w in words), s) for s in sections), reverse=True)
    if scored and scored[0][0] > 0:
        return scored[0][1].strip()
    return f'I have no offline answer for that. For hardware help:\n{contact_text()}'


_client = None


def ai_answer(history: list, live: dict) -> str:
    global _client
    import anthropic
    if _client is None:
        _client = anthropic.Anthropic(timeout=60.0, max_retries=1)
    system = (
        'You are the support assistant inside the control app of the Optimus autonomous '
        'mobile robot. Answer from the robot reference below and general robotics knowledge. '
        'Keep answers short and in plain text, since they are read in a small chat box. '
        'If the reference does not cover something, say so; do not invent specifications, '
        'wiring or contact details. For hardware faults, repairs, spares or warranty, give '
        'the manufacturer contact exactly as written below. You cannot control the robot. '
        'For anything involving wiring or the battery, tell the user to power off first.\n\n'
        f'<reference>\n{(HERE / "knowledge.md").read_text()}\n</reference>\n\n'
        f'<manufacturer_contact>\n{contact_text()}\n</manufacturer_contact>')
    # Live status goes in the newest question so the system prompt stays stable.
    status = {'state': (live.get('state') or {}).get('state'),
              'health': {k: v.get('message') for k, v in
                         (live.get('health') or {}).get('components', {}).items()}}
    messages = history[:-1] + [{
        'role': 'user',
        'content': f'<robot_status>{json.dumps(status)}</robot_status>\n{history[-1]["content"]}'}]
    response = _client.beta.messages.create(
        model=CHAT_MODEL, max_tokens=16000, system=system, messages=messages,
        output_config={'effort': 'low'},
        betas=['server-side-fallback-2026-07-01'], fallbacks='default')
    if response.stop_reason == 'refusal':
        return f'I cannot help with that request. For hardware help:\n{contact_text()}'
    return ''.join(b.text for b in response.content if b.type == 'text').strip()


# ---------------------------------------------------------------- HTTP / WS
class Api(tornado.web.RequestHandler):
    public = False

    def set_default_headers(self):
        self.set_header('Access-Control-Allow-Origin', '*')
        self.set_header('Access-Control-Allow-Headers', 'Authorization, Content-Type')
        self.set_header('Cache-Control', 'no-store')

    def options(self):
        self.set_status(204)

    def prepare(self):
        if self.public or self.request.method == 'OPTIONS':
            return
        token = self.request.headers.get('Authorization', '').removeprefix('Bearer ')
        code = self.settings['gate'].check(self.request.remote_ip, token)
        if code != 200:
            self.set_status(code)
            self.finish({'error': 'Too many attempts, wait a minute' if code == 429
                         else 'Wrong access code'})


class Ping(Api):
    public = True

    def get(self):
        self.write({'ok': True, 'robot': 'Optimus', 'time': time.time(),
                    'network': network_check(self.request.remote_ip)})


class Auth(Api):
    def get(self):
        self.write({'ok': True, 'ai': self.settings['ai'], 'manufacturer': manufacturer()})


class Pi(Api):
    async def get(self):
        self.write(await tornado.ioloop.IOLoop.current().run_in_executor(None, pi_telemetry))


class Usage(Api):
    def get(self):
        self.write(self.settings['usage'].snapshot())


class Chat(Api):
    async def post(self):
        try:
            raw = json.loads(self.request.body)['messages'][-10:]
            history = [{'role': m['role'], 'content': str(m['content'])[:2000]} for m in raw
                       if m['role'] in ('user', 'assistant') and str(m['content']).strip()]
            while history and history[0]['role'] != 'user':
                history.pop(0)
            question = history[-1]['content']
            if history[-1]['role'] != 'user':
                raise ValueError('last message must be from the user')
        except (ValueError, KeyError, TypeError, IndexError):
            self.set_status(400)
            return self.write({'error': 'Bad request'})
        if self.settings['ai']:
            try:
                reply = await tornado.ioloop.IOLoop.current().run_in_executor(
                    None, ai_answer, history, self.settings['live'])
                return self.write({'reply': reply, 'source': 'ai'})
            except Exception as exc:  # offline, bad key, rate limit: answer locally
                log.warning('AI request failed: %s', exc)
        self.write({'reply': offline_answer(question), 'source': 'offline'})


class RosProxy(tornado.websocket.WebSocketHandler):
    upstream = None

    def check_origin(self, origin):
        return True  # the Android app has its own origin; the access code is the gate

    def prepare(self):
        if not network_check(self.request.remote_ip)['same']:
            raise tornado.web.HTTPError(403, 'not on the same network as the robot')
        code = self.settings['gate'].check(self.request.remote_ip,
                                           self.get_query_argument('token', ''))
        if code != 200:
            raise tornado.web.HTTPError(code)

    async def open(self):
        self.set_nodelay(True)
        try:
            self.upstream = await tornado.websocket.websocket_connect(
                self.settings['rosbridge'], max_message_size=64 * 1024 * 1024,
                on_message_callback=self._from_ros)
        except Exception as exc:
            log.warning('rosbridge unreachable: %s', exc)
            self.close(1011, 'rosbridge is not running')

    def _from_ros(self, message):
        if message is None:
            self.close(1011, 'rosbridge closed')
            return
        try:
            self.write_message(message, binary=isinstance(message, bytes))
        except tornado.websocket.WebSocketClosedError:
            pass

    async def on_message(self, message):
        # Tornado delivers messages only after open() finishes, so upstream is set.
        if self.upstream:
            await self.upstream.write_message(message)

    def on_close(self):
        if self.upstream:
            self.upstream.close()


class Spa(tornado.web.StaticFileHandler):
    def validate_absolute_path(self, root, absolute_path):
        if not os.path.exists(absolute_path):
            absolute_path = os.path.join(root, 'index.html')
        return super().validate_absolute_path(root, absolute_path)

    def set_extra_headers(self, path):
        if not path.startswith('assets/'):
            self.set_header('Cache-Control', 'no-cache')


def lan_addresses():
    out = _run('hostname', '-I')
    return [a for a in (out or '').split() if ':' not in a]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--rosbridge', default='ws://127.0.0.1:9090')
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format='[%(levelname)s] %(message)s')
    logging.getLogger('tornado.access').disabled = True  # URLs carry the access code

    try:
        import anthropic  # noqa: F401
        ai = bool(os.environ.get('ANTHROPIC_API_KEY') or os.environ.get('ANTHROPIC_AUTH_TOKEN')
                  or (Path.home() / '.config' / 'anthropic').exists())
    except ImportError:
        ai = False

    token = load_token()
    usage = UsageLog(DATA / 'usage.json')
    live = {}
    start_ros_logger(usage, live)

    routes = [(r'/api/ping', Ping), (r'/api/auth', Auth), (r'/api/pi', Pi),
              (r'/api/usage', Usage), (r'/api/chat', Chat), (r'/ws', RosProxy)]
    if DIST.is_dir():
        routes.append((r'/(.*)', Spa, {'path': str(DIST), 'default_filename': 'index.html'}))
    else:
        log.warning('%s not found: run "npm run build" to serve the web app', DIST)
    app = tornado.web.Application(
        routes, gate=Gate(token), usage=usage, live=live, ai=ai, rosbridge=args.rosbridge,
        static_hash_cache=False,  # else a rebuilt app keeps answering "304 not modified"
        websocket_max_message_size=1024 * 1024,
        # Tornado 6.4 drops every client at the first ping unless timeout > interval.
        websocket_ping_interval=10, websocket_ping_timeout=30)
    app.listen(args.port, max_body_size=64 * 1024)
    tornado.ioloop.PeriodicCallback(usage.save, 10000).start()

    for address in lan_addresses() or ['<pi-ip>']:
        log.info('Open  http://%s:%d', address, args.port)
    log.info('Access code: %s', token)
    log.info('AI chat: %s', 'on' if ai else 'off (offline answers only)')
    loop = tornado.ioloop.IOLoop.current()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: loop.add_callback_from_signal(loop.stop))
    try:
        loop.start()
    finally:
        usage.save()


if __name__ == '__main__':
    main()
