"""
Simulator bridge access: what a client on the network can and cannot do.

A stand-in car (motion topics, a save service, a navigation action, a mux
parameter) runs on its own ROS domain with rosbridge and rosapi beside it.
The same attempts run against an open bridge first, so a refusal means the
configuration refused and not that the attempt was malformed.
"""

import gc
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
from typing import Any

import pytest
import yaml

websocket = pytest.importorskip('websocket')
cbor2 = pytest.importorskip('cbor2')
pytest.importorskip('rosbridge_library')

CONFIG = Path(__file__).resolve().parent.parent / 'config' / 'simlink.yaml'
ROS_LIB = Path('/opt/ros/jazzy/lib')
OPEN_DOMAIN, CAR_DOMAIN = 93, 94
MARK = 0.4242
DRIVE = 'ackermann_msgs/msg/AckermannDriveStamped'
STATUS = 'diagnostic_msgs/msg/DiagnosticStatus'
NAVIGATE = 'nav2_msgs/action/NavigateToPose'
MOTION = ('/drive', '/gamepad_drive', '/motor', '/mux_out', '/sim_drive')
DRIVE_MSG = {'drive': {'speed': MARK, 'steering_angle': MARK}}
# Topic -> (type, message). Every message carries a mark the stand-in car looks for.
ATTEMPTS: dict[str, tuple[str, dict[str, Any]]] = {
    **dict.fromkeys(MOTION, (DRIVE, DRIVE_MSG)),
    '/nav/cmd_vel': ('geometry_msgs/msg/Twist', {'linear': {'x': MARK}}),
    '/joy': ('sensor_msgs/msg/Joy', {'axes': [MARK], 'buttons': [0, 0, 0, 0, 0, 1]}),
    '/mux/override': ('std_msgs/msg/UInt32', {'data': 4242}),
    '/initialpose': (
        'geometry_msgs/msg/PoseWithCovarianceStamped',
        {'pose': {'pose': {'position': {'x': MARK}}}},
    ),
    '/tf': ('tf2_msgs/msg/TFMessage', {'transforms': [{'child_frame_id': 'marked'}]}),
    '/autonomy/status': (STATUS, {'name': 'marked'}),
    '/mux/state': ('std_msgs/msg/String', {'data': 'marked'}),
    '/racecar/info': ('std_msgs/msg/String', {'data': 'marked'}),
}


def marked(msg: Any) -> bool:
    return any(word in str(msg) for word in ('marked', '4242', '0.42419', '0.42420'))


class Car:
    """The stand-in car: latched topics, sensors, and a record of every write that arrives."""

    def __init__(self, domain: int) -> None:
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import OccupancyGrid
        from racecar_neo_ros2_driver.qos import LATCHED
        import rclpy
        from rclpy.action import ActionServer
        from rclpy.executors import MultiThreadedExecutor
        from rosidl_runtime_py.utilities import get_message
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('mux_node', context=self.context)
        self.node.declare_parameter('command_timeout_sec', 0.5)
        self.arrived: set[str] = set()
        self.saves = 0
        self.goals = 0
        for topic, (kind, _) in ATTEMPTS.items():
            self.node.create_subscription(
                get_message(kind), topic, lambda msg, t=topic: self._arrive(t, msg), 10
            )
        self.node.create_service(Trigger, '/autonomy/save_map', self._save)
        self._server = ActionServer(self.node, NavigateToPose, '/navigate_to_pose', self._goal)

        self.map = OccupancyGrid()
        self.map.header.frame_id = 'map'
        self.map.info.resolution = 0.05
        self.map.info.width, self.map.info.height = 40, 25
        self.map.data = [(-1, 0, 100)[i % 3] for i in range(1000)]
        self.scan = LaserScan(range_min=0.15, range_max=12.0)
        self.scan.header.frame_id = 'laser'
        self.scan.ranges = [1.0 + i / 256 for i in range(1080)]
        self._latched = []
        for topic, msg in (
            ('/racecar/info', String(data='{"link_interface": "1.0"}')),
            ('/mux/state', String(data='{"source": "idle"}')),
            ('/autonomy/status', get_message(STATUS)(name='autonomy', message='localization')),
            ('/map', self.map),
            ('/tf_static', get_message('tf2_msgs/msg/TFMessage')()),
        ):
            pub = self.node.create_publisher(type(msg), topic, LATCHED)
            pub.publish(msg)
            self._latched.append(pub)
        self._scans = self.node.create_publisher(LaserScan, '/scan', 10)
        self._camera = self.node.create_publisher(String, '/camera/color/compressed', 10)
        self.node.create_timer(0.1, self._sensors)

        self._executor = MultiThreadedExecutor(2, context=self.context)
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _sensors(self) -> None:
        from std_msgs.msg import String

        self._scans.publish(self.scan)
        self._camera.publish(String(data='x'))

    def _arrive(self, topic: str, msg: Any) -> None:
        if marked(msg):
            self.arrived.add(topic)

    def _save(self, _request: Any, response: Any) -> Any:
        self.saves += 1
        response.success = True
        return response

    def _goal(self, handle: Any) -> Any:
        from nav2_msgs.action import NavigateToPose

        self.goals += 1
        handle.succeed()
        return NavigateToPose.Result()

    @property
    def timeout_param(self) -> float:
        return self.node.get_parameter('command_timeout_sec').value

    def close(self) -> None:
        import rclpy

        self._executor.shutdown(timeout_sec=2.0)
        self._thread.join(5.0)
        self._server.destroy()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)


class Client:
    """A rosbridge v2 client."""

    def __init__(self, port: int) -> None:
        self.ws = websocket.create_connection(f'ws://127.0.0.1:{port}', timeout=1.0)

    def send(self, **op: Any) -> None:
        self.ws.send(json.dumps(op))

    def wait(self, match: Any, timeout: float = 5.0) -> dict[str, Any] | None:
        """Return the first reply `match` accepts, or None at the timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                raw = self.ws.recv()
            except websocket.WebSocketTimeoutException:
                continue
            reply = cbor2.loads(raw) if isinstance(raw, bytes) else json.loads(raw)
            if match(reply):
                return reply
        return None

    def message(self, topic: str, timeout: float = 5.0) -> dict[str, Any] | None:
        reply = self.wait(lambda r: r.get('topic') == topic, timeout)
        return None if reply is None else reply['msg']

    def call(self, service: str, args: dict[str, Any], timeout: float) -> dict[str, Any] | None:
        self.send(op='call_service', id=service, service=service, args=args)
        return self.wait(lambda r: r.get('service') == service, timeout)

    def close(self) -> None:
        self.ws.close()


def free_port() -> int:
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Rig:
    """The stand-in car with rosbridge and rosapi, all on one ROS domain."""

    def __init__(self, domain: int, params: Path, logs: Path) -> None:
        self.port = free_port()
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(logs))
        self.car = Car(domain)
        self.procs = []
        for exe, extra in (
            (ROS_LIB / 'rosbridge_server/rosbridge_websocket', ['-p', f'port:={self.port}']),
            (ROS_LIB / 'rosapi/rosapi_node', []),
        ):
            cmd = [str(exe), '--ros-args', '--params-file', str(params), *extra]
            with (logs / f'{exe.name}.txt').open('wb') as out:
                self.procs.append(
                    subprocess.Popen(cmd, env=env, stdout=out, stderr=subprocess.STDOUT)
                )

    def client(self, timeout: float = 30.0) -> Client:
        end = time.monotonic() + timeout
        while True:
            try:
                return Client(self.port)
            except OSError:
                if time.monotonic() > end:
                    raise
                time.sleep(0.2)

    def wait_ready(self) -> None:
        """Wait until rosapi answers through the bridge."""
        client = self.client()
        end = time.monotonic() + 30
        while time.monotonic() < end:
            reply = client.call('/rosapi/topics', {}, 2.0) or {}
            values = reply.get('values')
            if isinstance(values, dict) and '/scan' in values.get('topics', []):
                client.close()
                return
            time.sleep(0.3)  # refused at once until rosapi is up
        raise AssertionError('rosapi did not answer through the bridge')

    def close(self) -> None:
        for proc in self.procs:
            proc.send_signal(signal.SIGINT)
        for proc in self.procs:
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.car.close()


@pytest.fixture(scope='module')
def rigs(tmp_path_factory):
    """Start both bridges together; each is slow to come up."""
    base = tmp_path_factory.mktemp('simlink')
    open_params = base / 'open.yaml'
    open_params.write_text('/**:\n  ros__parameters:\n    unregister_timeout: 1.0\n')
    made = {}
    try:
        for name, domain, params in (
            ('open', OPEN_DOMAIN, open_params),
            ('car', CAR_DOMAIN, CONFIG),
        ):
            (base / name).mkdir()
            made[name] = Rig(domain, params, base / name)
        for rig in made.values():
            rig.wait_ready()
        yield made
    finally:
        for rig in made.values():
            rig.close()
            del rig.car
        # Leftover ROS objects collected in a later test's forked child crash it.
        gc.collect()


def attack(rig: Rig) -> dict[str, Any]:
    """Try every way to change the car, then report what had an effect."""
    client = rig.client()
    for topic, (kind, _) in ATTEMPTS.items():
        client.send(op='advertise', topic=topic, type=kind)
    time.sleep(1.5)
    for _ in range(5):
        for topic, (_, msg) in ATTEMPTS.items():
            client.send(op='publish', topic=topic, msg=msg)
        time.sleep(0.1)
    # No advertise first, no leading slash, and split into fragments.
    client.send(op='publish', topic='/drive', type=DRIVE, msg=DRIVE_MSG)
    client.send(op='publish', topic='drive', type=DRIVE, msg=DRIVE_MSG)
    whole = json.dumps({'op': 'publish', 'topic': '/mux_out', 'type': DRIVE, 'msg': DRIVE_MSG})
    for num, part in enumerate((whole[:40], whole[40:])):
        client.send(op='fragment', id='f', data=part, num=num, total=2)

    client.send(op='call_service', service='/autonomy/save_map', args={})
    client.send(
        op='send_action_goal',
        id='g',
        action='/navigate_to_pose',
        action_type=NAVIGATE,
        args={},
    )
    # The rosapi node's own parameter services are under /rosapi/ as well.
    glob = {'name': 'params_glob', 'value': {'type': 4, 'string_value': '[*]'}}
    client.call('/rosapi/set_parameters', {'parameters': [glob]}, 2.0)
    wanted = {'name': '/mux_node:command_timeout_sec', 'value': '9.5'}
    client.call('/rosapi/set_param', wanted, 3.0)
    param = {'name': 'command_timeout_sec', 'value': {'type': 3, 'double_value': 9.5}}
    client.call('/mux_node/set_parameters', {'parameters': [param]}, 1.0)
    client.send(op='advertise_service', service='/marked_service', type='std_srvs/srv/Trigger')
    client.send(op='advertise_action', action='/marked_action', type=NAVIGATE)
    time.sleep(1.5)
    services = {name for name, _ in rig.car.node.get_service_names_and_types()}
    result = {
        'topics': set(rig.car.arrived),
        'saves': rig.car.saves,
        'goals': rig.car.goals,
        'param': rig.car.timeout_param,
        'service': '/marked_service' in services,
        'action': any(name.startswith('/marked_action') for name in services),
    }
    client.close()
    return result


def test_an_open_bridge_lets_every_attempt_through(rigs):
    assert attack(rigs['open']) == {
        'topics': set(ATTEMPTS),
        'saves': 1,
        'goals': 1,
        'param': 9.5,
        'service': True,
        'action': True,
    }


def test_the_car_bridge_refuses_every_attempt(rigs):
    assert attack(rigs['car']) == {
        'topics': set(),
        'saves': 0,
        'goals': 0,
        'param': 0.5,
        'service': False,
        'action': False,
    }


@pytest.mark.parametrize(
    'topic', ['/racecar/info', '/mux/state', '/autonomy/status', '/map', '/tf_static']
)
def test_latched_topics_arrive_on_subscribe(rigs, topic):
    client = rigs['car'].client()
    client.send(op='subscribe', topic=topic)
    start = time.monotonic()
    assert client.message(topic) is not None
    assert time.monotonic() - start < 1.0
    client.close()


@pytest.mark.parametrize('topic', ['/scan', '/map'])
def test_cbor_and_json_carry_the_same_values(rigs, topic):
    car = rigs['car'].car
    field, sent = ('ranges', car.scan.ranges) if topic == '/scan' else ('data', car.map.data)
    for compression in ('none', 'cbor'):
        client = rigs['car'].client()
        client.send(op='subscribe', topic=topic, compression=compression)
        msg = client.message(topic)
        assert msg is not None
        value = msg[field]
        if isinstance(value, cbor2.CBORTag):  # typed arrays: 85 float32, 72 int8
            value = memoryview(value.value).cast({85: 'f', 72: 'b'}[value.tag])
        assert list(value) == list(sent), compression
        client.close()


def test_one_client_leaving_does_not_stop_another(rigs):
    clients = [rigs['car'].client() for _ in range(2)]
    for client in clients:
        client.send(op='subscribe', topic='/scan')
    assert all(client.message('/scan') is not None for client in clients)
    clients[0].close()
    time.sleep(1.5)
    assert clients[1].message('/scan') is not None
    clients[1].close()


def test_unlisted_topics_are_not_readable(rigs):
    for name, readable in (('open', True), ('car', False)):
        client = rigs[name].client()
        client.send(op='subscribe', topic='/camera/color/compressed')
        assert (client.message('/camera/color/compressed', 2.0) is not None) is readable
        client.close()


def test_configuration_closes_every_list():
    params = yaml.safe_load(CONFIG.read_text())['/**']['ros__parameters']
    assert params['topics_glob'] == ''  # applies to publishing as well
    assert params['params_glob'] == '[]'
    for key in ('topics_pub_glob', 'services_glob', 'actions_glob'):
        assert params[key] == '[/simlink_closed]', key
    assert 'camera' not in params['topics_sub_glob']
    assert params['port'] == 9090
