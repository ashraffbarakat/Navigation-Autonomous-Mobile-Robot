"""Live EDGES telemetry and map viewer."""

from collections import deque
import csv
from datetime import datetime
from importlib import import_module
import json
import math
import os
from pathlib import Path
import signal
import time

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as Route
import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QTransform
from PyQt5.QtWidgets import (
    QApplication,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    qos_profile_action_status_default,
    qos_profile_sensor_data,
    QoSProfile,
)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

os.environ['PYQTGRAPH_QT_LIB'] = 'PyQt5'
pg = import_module('pyqtgraph')

FIELDS = (
    'time_s cmd_m_s measured_m_s cmd_rad_s measured_rad_s'
    ' map_x_m map_y_m yaw_rad distance_m status goal_x goal_y'
).split()
STATES = 'Unknown Accepted Executing Canceling SUCCEEDED Canceled Aborted'.split()


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def grid_transform(info):
    origin = info.origin
    transform = QTransform()
    transform.translate(origin.position.x, origin.position.y)
    transform.rotateRadians(yaw(origin.orientation))
    return transform.scale(info.resolution, info.resolution)


class DashboardNode(Node):
    def __init__(self):
        super().__init__('navigation_dashboard')
        self.frame = self.declare_parameter('map_frame', 'map').value
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.folder = Path(
            self.declare_parameter('export_dir', str(Path.cwd() / 'exports')).value
        )
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self, qos=8)
        self.messages = {}
        self.times = {}
        self.topics = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, kind, qos in [
            ('odom', '/odom', Odometry, qos_profile_sensor_data),
            ('cmd_vel', '/cmd_vel', Twist, qos_profile_sensor_data),
            ('map', '/map', OccupancyGrid, latched),
            ('plan', '/plan', Route, qos_profile_sensor_data),
            ('goal', '/edges/accepted_goal', String, latched),
            (
                'status',
                '/navigate_to_pose/_action/status',
                GoalStatusArray,
                qos_profile_action_status_default,
            ),
        ]:
            name = self.declare_parameter(key + '_topic', topic).value
            sub = self.create_subscription(
                kind, name, lambda msg, k=key: self.receive(k, msg), qos
            )
            self.topics[key] = sub.topic_name

    def receive(self, key, msg):
        if key in ('map', 'plan') and msg.header.frame_id != self.frame:
            return
        if key == 'goal':
            try:
                msg = json.loads(msg.data)
                if msg['frame'] != self.frame or not all(
                    math.isfinite(msg[k]) for k in ['x', 'y']
                ):
                    return
                msg['uuid']
            except (ValueError, KeyError, TypeError):
                return
        self.messages[key] = msg
        self.times[key] = time.monotonic()

    def pose(self):
        try:
            tf = self.buffer.lookup_transform(self.frame, self.base, rclpy.time.Time())
            age = (
                self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)
            ).nanoseconds / 1e9
            if abs(age) < 1:
                p = tf.transform.translation
                return p.x, p.y, yaw(tf.transform.rotation)
        except TransformException:
            pass


class DashboardWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.setWindowTitle('EDGES  /  Navigation dashboard')
        self.resize(1240, 780)
        self.setStyleSheet(
            'QWidget {background:#101c2c;color:#e1ecfa;font-size:13px}'
            ' QPushButton,QSpinBox {padding:7px;background:#24415d;border-radius:4px}'
            ' QPushButton:checked {background:#a03a32}'
        )
        pg.setConfigOptions(background='#0b1422', foreground='#c8d7eb')
        body = QWidget()
        self.setCentralWidget(body)
        layout = QVBoxLayout(body)
        self.state = QLabel()
        self.state.setStyleSheet(
            'font-size:17px;font-weight:bold;color:#5eead4;padding:6px'
        )
        self.health = QLabel()
        self.health.setWordWrap(True)
        self.note = QLabel(
            'Dashboard capture off  •  Independent of the odometry recorder'
        )
        self.note.setWordWrap(True)
        layout.addWidget(self.state)
        layout.addWidget(self.health)
        tools = QHBoxLayout()
        layout.addLayout(tools)
        for title, slot in [
            ('Pause plots', self.pause),
            ('Clear history', self.clear),
            ('Start capture', self.capture),
            ('Export CSV', self.export),
            ('Save images', self.images),
            ('Fit map', self.fit),
        ]:
            button = QPushButton(title)
            button.clicked.connect(slot)
            tools.addWidget(button)
            if title == 'Start capture':
                self.record = button
                button.setCheckable(True)
        tools.addWidget(QLabel('Window (s)'))
        self.window = QSpinBox()
        self.window.setRange(5, 600)
        self.window.setValue(30)
        tools.addWidget(self.window)
        panels = QHBoxLayout()
        layout.addLayout(panels, 1)
        self.map = pg.PlotWidget(title='Map  /  metres')
        self.map.setAspectLocked()
        self.map.setLabel('left', 'Y', 'm')
        self.map.setLabel('bottom', 'X', 'm')
        self.raster = pg.ImageItem(axisOrder='row-major')
        self.raster.setZValue(-10)
        self.map.addItem(self.raster)
        self.route = self.map.plot(pen=pg.mkPen('#2362ff', width=4))
        self.track = self.map.plot(pen=pg.mkPen('#db2777', width=2))
        self.target = self.map.plot(symbol='star', symbolSize=20, symbolBrush='#ffad16')
        self.robot = self.map.plot(
            pen=pg.mkPen('#00826b', width=5),
            symbol=None,
            symbolBrush='#00826b',
        )
        self.center = self.map.plot(symbol='o', symbolSize=12, symbolBrush='#00826b')
        panels.addWidget(self.map, 6)
        charts = QVBoxLayout()
        panels.addLayout(charts, 5)
        self.linear_plot = pg.PlotWidget(title='Linear velocity')
        self.linear_plot.setLabel('left', 'Velocity', units='m/s')
        self.linear_plot.setLabel('bottom', 'Time', units='s')
        self.linear_plot.addLegend()
        self.linear_plot.showGrid(x=True, y=True, alpha=0.3)

        self.linear_cmd_curve = self.linear_plot.plot(
            pen=pg.mkPen('#38bdf8', width=2),
            name='Commanded',
        )
        self.linear_actual_curve = self.linear_plot.plot(
            pen=pg.mkPen('#22c55e', width=2),
            name='Measured',
        )

        self.angular_plot = pg.PlotWidget(
            title='Angular velocity'
        )
        self.angular_plot.setLabel('left', 'Velocity', units='rad/s')
        self.angular_plot.setLabel('bottom', 'Time', units='s')
        self.angular_plot.addLegend()
        self.angular_plot.showGrid(x=True, y=True, alpha=0.3)

        self.angular_cmd_curve = self.angular_plot.plot(
            pen=pg.mkPen('#38bdf8', width=2),
            name='Commanded',
        )
        self.angular_actual_curve = self.angular_plot.plot(
            pen=pg.mkPen('#22c55e', width=2),
            name='Measured',
        )

        self.quality = pg.PlotWidget(title='Robot position in map')
        self.quality.addLegend()
        self.quality.setLabel('bottom', 'Time', 's')
        self.quality.setLabel('left', 'Position', 'm')
        self.curves = [
            self.linear_cmd_curve,
            self.linear_actual_curve,
            self.angular_cmd_curve,
            self.angular_actual_curve,
            self.quality.plot(name='X', pen='#38bdf8'),
            self.quality.plot(name='Y', pen='#fbbf24'),
        ]
        self.plots = [self.linear_plot, self.angular_plot, self.quality]
        for chart in self.plots:
            chart.getAxis('left').enableAutoSIPrefix(False)
            charts.addWidget(chart)
        layout.addWidget(
            QLabel(
                'White  free    •    Black  occupied    •    Grey  unknown    |   '
                ' Green  robot → heading    •    Blue  plan    •    Pink  travelled    •   '
                ' Gold  goal    |    Wheel zoom / drag pan'
            )
        )
        layout.addWidget(self.note)
        self.paused = False
        self.file = None
        self.grid = None
        self.elapsed = 0
        self.action = None
        self.last_tf = None
        self.checked = -math.inf
        self.clear()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_dashboard)
        self.timer.start(100)
        self.spin = QTimer(self)
        self.spin.timeout.connect(self.process)
        self.spin.start(10)

    def process(self):
        try:
            for _ in range(8):
                self.executor.spin_once(timeout_sec=0.0)
        except ExternalShutdownException:
            self.close()

    def clear(self):
        self.rows = deque(maxlen=6100)
        self.trail = deque(maxlen=50000)
        self.distance = 0
        self.previous = None
        self.track.clear()
        for curve in self.curves:
            curve.clear()

    def pause(self):
        self.paused = not self.paused
        self.sender().setText('Resume plots' if self.paused else 'Pause plots')

    def fit(self):
        self.map.autoRange()

    def filename(self, suffix):
        self.node.folder.mkdir(parents=True, exist_ok=True)
        return self.node.folder / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + suffix)

    def stop(self):
        if self.file:
            self.file.close()
            self.file = None
        self.record.setChecked(False)
        self.record.setText('Start capture')

    def capture(self, on):
        try:
            if on:
                self.file = self.filename('-capture.csv').open('x', newline='')
                self.writer = csv.writer(self.file)
                self.writer.writerow(FIELDS)
                self.record.setText('Stop capture')
                self.note.setText('Capturing ' + self.file.name)
            else:
                self.stop()
                self.note.setText('Dashboard capture stopped')
        except OSError as exc:
            self.stop()
            self.note.setText(str(exc))

    def export(self):
        try:
            with self.filename('-window.csv').open('x', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(FIELDS)
                writer.writerows(self.rows)
                self.note.setText('Saved ' + f.name)
        except OSError as exc:
            self.note.setText(str(exc))

    def images(self):
        try:
            for widget, label in zip(
                [self.map] + self.plots, ['map', 'linear', 'angular', 'position']
            ):
                if not widget.grab().save(str(self.filename('-' + label + '.png'))):
                    raise OSError('PNG export failed')
            self.note.setText('Saved PNGs in ' + str(self.node.folder))
        except OSError as exc:
            self.note.setText(str(exc))

    def draw_map(self, grid):
        if grid is None or grid is self.grid:
            return
        i = grid.info
        if (
            not i.width
            or not i.height
            or len(grid.data) != i.height * i.width
            or i.resolution <= 0
        ):
            return
        cells = np.asarray(grid.data).reshape(i.height, i.width)
        colors = np.where(cells < 0, 115, np.where(cells >= 65, 0, 245)).astype('uint8')
        self.raster.setImage(colors, levels=(0, 255))
        self.raster.setTransform(grid_transform(i))
        if self.grid is None:
            self.fit()
            self.map.disableAutoRange()
        self.grid = grid

    def update_dashboard(self):
        n = self.node
        now = time.monotonic()
        t = n.get_clock().now().nanoseconds / 1e9
        if now - self.checked > 1:
            self.connected = {k: n.count_publishers(v) > 0 for k, v in n.topics.items()}
            self.checked = now

        def age(k):
            return now - n.times.get(k, -math.inf)

        def label(k):
            if not self.connected[k]:
                return 'offline'
            if k not in n.times:
                return 'waiting'
            stale = k in ['cmd_vel', 'odom', 'plan'] and age(k) > 2
            return ('stale ' if stale else '') + f'{age(k):.1f}s'

        m = n.messages
        self.draw_map(m.get('map'))
        pose = n.pose()
        if pose != self.last_tf:
            self.tf_time = now
            self.last_tf = pose
        if pose and now - self.tf_time > 2 and age('odom') > 2:
            pose = None
        self.health.setText(
            '   |   '.join(f'{k}  {label(k)}' for k in n.topics)
            + ('   |   TF live' if pose else '   |   TF unavailable')
        )
        x, y, a = pose or (math.nan,) * 3
        if pose:
            self.center.setData([x], [y])
            self.robot.setData([x, x + 0.42 * math.cos(a)], [y, y + 0.42 * math.sin(a)])
            if not self.trail or math.dist(self.trail[-1], (x, y)) > 0.01:
                self.trail.append((x, y))
                self.track.setData(*map(list, zip(*self.trail)))
        else:
            self.robot.clear()
            self.center.clear()
        odom = m.get('odom') if age('odom') < 2 else None
        cmd = m.get('cmd_vel') if age('cmd_vel') < 2 else None
        p = odom.pose.pose.position if odom else None
        if p and self.previous:
            self.distance += math.hypot(p.x - self.previous.x, p.y - self.previous.y)
        self.previous = p
        statuses = (
            m['status'].status_list
            if 'status' in m and self.connected['status']
            else []
        )
        state = 'Waiting'
        goal = None
        if statuses:
            s = max(
                statuses,
                key=lambda v: (v.goal_info.stamp.sec, v.goal_info.stamp.nanosec),
            )
            uid = bytes(s.goal_info.goal_id.uuid).hex()
            state = STATES[s.status]
            if uid != self.action:
                self.action = uid
                self.elapsed = 0
            if s.status in (1, 2, 3):
                self.elapsed = max(
                    0, t - s.goal_info.stamp.sec - s.goal_info.stamp.nanosec / 1e9
                )
                if m.get('goal', {}).get('uuid') == uid:
                    goal = m['goal']
        if goal:
            self.target.setData([goal['x']], [goal['y']])
        else:
            self.target.clear()
        if age('plan') < 3 and m['plan'].poses:
            points = [v.pose.position for v in m['plan'].poses]
            self.route.setData([p.x for p in points], [p.y for p in points])
        else:
            self.route.clear()
        gx, gy = (goal['x'], goal['y']) if goal else (math.nan, math.nan)
        target = f'{gx:.2f}, {gy:.2f} m' if goal else '—'
        location = f'{x:.2f}, {y:.2f} m   {math.degrees(a):.0f}°' if pose else '—'
        self.state.setText(
            f'EDGES    /    {state}     Goal  {target}     Nav  {self.elapsed:.1f} s'
            f'     Travel  {self.distance:.2f} m     Robot  {location}'
        )
        v = odom.twist.twist if odom else None
        row = [
            t,
            cmd.linear.x if cmd else math.nan,
            v.linear.x if v else math.nan,
            cmd.angular.z if cmd else math.nan,
            v.angular.z if v else math.nan,
            x,
            y,
            a,
            self.distance,
            state,
            gx,
            gy,
        ]
        if self.file:
            try:
                self.writer.writerow(row)
                self.file.flush()
            except OSError as exc:
                self.stop()
                self.note.setText(str(exc))
        if self.paused:
            return
        if self.rows and t < self.rows[-1][0]:
            self.clear()
        self.rows.append(row)
        while self.rows[0][0] < t - self.window.value():
            self.rows.popleft()
        data = np.array([r[:7] for r in self.rows])
        for index, curve in enumerate(self.curves, 1):
            curve.setData(data[:, 0], data[:, index], connect='finite')

    def closeEvent(self, event):
        self.timer.stop()
        self.spin.stop()
        self.stop()
        self.executor.shutdown()
        event.accept()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication([])
    node = DashboardNode()
    window = DashboardWindow(node)
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
