"""ROS 2 Jazzy HMI: camera, physical gamepad indicators, and virtual controls."""
import sys
import time
import math
from collections import OrderedDict

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Joy
from std_msgs.msg import String
from cv_bridge import CvBridge
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QMainWindow, QProgressBar, QPushButton, QSlider, QSpinBox, QVBoxLayout, QWidget, QSizePolicy,
)

from servo_commands import MIN_ANGLE, MAX_ANGLE, normalize_command


class HmiWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.bridge = CvBridge()
        self.publisher = node.create_publisher(String, '/servo_command', 10)
        self.pending = OrderedDict()
        self.image_count = 0
        self.joy_count = 0
        self.last_image = None
        self.last_joy = None
        self.joy_axes = []
        self.gamepad_armed = False
        self.targets = {'L': 90.0, 'U': 90.0}
        self.last_control_tick = time.monotonic()
        self.axis_widgets = []
        self.button_widgets = []
        self.setWindowTitle('Robotics HMI — Camera / Gamepad / Pan & Tilt')
        self.resize(1120, 740)
        central = QWidget()
        self.setCentralWidget(central)
        layout = QHBoxLayout(central)

        camera_box = QGroupBox('Live camera')
        camera_layout = QVBoxLayout(camera_box)
        self.camera = QLabel('Waiting for camera…')
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(480, 360)
        self.camera.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.camera.setStyleSheet('background: #18212b; color: white;')
        camera_layout.addWidget(self.camera, 1)
        self.camera_status = QLabel('Camera: waiting')
        camera_layout.addWidget(self.camera_status)
        layout.addWidget(camera_box, 3)

        side = QVBoxLayout()
        layout.addLayout(side, 2)
        controls = QGroupBox('Pan / tilt controls')
        controls_layout = QVBoxLayout(controls)
        self.enabled = QCheckBox('Enable controls')
        controls_layout.addWidget(self.enabled)
        self.control_source = QPushButton('Gamepad OFF — GUI controls')
        self.control_source.setCheckable(True)
        self.control_source.setStyleSheet(
            'QPushButton:checked { background-color: #23b58a; color: black; }')
        self.control_source.setToolTip('Center the stick before enabling. Release the stick to hold position.')
        controls_layout.addWidget(self.control_source)
        reverse_row = QHBoxLayout()
        self.reverse_pan = QCheckBox('Reverse pan')
        self.reverse_tilt = QCheckBox('Reverse tilt')
        reverse_row.addWidget(self.reverse_pan)
        reverse_row.addWidget(self.reverse_tilt)
        controls_layout.addLayout(reverse_row)
        self.speed_panel = QWidget()
        speed_row = QHBoxLayout(self.speed_panel)
        speed_row.setContentsMargins(0, 0, 0, 0)
        speed_label = QLabel('Speed: 60°/s')
        self.speed_slider = QSlider(Qt.Horizontal)
        self.speed_slider.setRange(10, 120)
        self.speed_slider.setValue(60)
        self.speed_slider.valueChanged.connect(
            lambda value: speed_label.setText(f'Speed: {value}°/s'))
        speed_row.addWidget(speed_label)
        speed_row.addWidget(self.speed_slider)
        controls_layout.addWidget(self.speed_panel)
        self.step_panel = QWidget()
        step_row = QHBoxLayout(self.step_panel)
        step_row.setContentsMargins(0, 0, 0, 0)
        step_row.addWidget(QLabel('Button step'))
        self.step_size = QSpinBox()
        self.step_size.setRange(1, 20)
        self.step_size.setValue(5)
        self.step_size.setSuffix('°')
        step_row.addWidget(self.step_size)
        controls_layout.addWidget(self.step_panel)
        self.step_buttons = []
        self.manual_buttons = []
        self.sliders = {}
        for axis, title in [('L', 'Pan'), ('U', 'Tilt')]:
            row = QHBoxLayout()
            label = QLabel(f'{title}: 90°')
            label.setMinimumWidth(85)
            slider = QSlider(Qt.Horizontal)
            slider.setRange(MIN_ANGLE, MAX_ANGLE)
            slider.setValue(90)
            slider.valueChanged.connect(
                lambda value, label=label, title=title: label.setText(f'{title}: {value}°'))
            slider.sliderReleased.connect(lambda axis=axis: self.request_axis(axis))
            row.addWidget(label)
            row.addWidget(slider)
            controls_layout.addLayout(row)
            self.sliders[axis] = slider
        arrows = QGridLayout()
        for title, axis, direction, row, col in [
            ('Tilt +2°', 'U', 1, 0, 1), ('Pan −2°', 'L', -1, 1, 0),
            ('Pan +2°', 'L', 1, 1, 2), ('Tilt −2°', 'U', -1, 2, 1),
        ]:
            button = QPushButton(title)
            self.step_buttons.append((button, axis, direction))
            button.clicked.connect(
                lambda checked=False, axis=axis, direction=direction: self.step(axis, direction))
            arrows.addWidget(button, row, col)
            self.manual_buttons.append(button)
        center = QPushButton('Center 90°')
        center.clicked.connect(self.center)
        arrows.addWidget(center, 1, 1)
        self.manual_buttons.append(center)
        self.step_size.valueChanged.connect(self.update_step_labels)
        self.update_step_labels(self.step_size.value())
        controls_layout.addLayout(arrows)
        release = QPushButton('Release servos')
        release.setToolTip('Stops control pulses to both servos. Power remains on; '
                           'the mount may move under load. A new angle command re-engages them.')
        release.clicked.connect(self.release)
        controls_layout.addWidget(release)
        self.command_status = QLabel('')
        self.command_status.setWordWrap(True)
        controls_layout.addWidget(self.command_status)
        self.link_status = QLabel('Servo bridge: checking')
        controls_layout.addWidget(self.link_status)
        side.addWidget(controls)

        gamepad = QGroupBox('Gamepad input')
        self.gamepad_layout = QVBoxLayout(gamepad)
        self.joy_status = QLabel('Waiting for gamepad…')
        self.gamepad_layout.addWidget(self.joy_status)
        self.axes_layout = QGridLayout()
        self.gamepad_layout.addLayout(self.axes_layout)
        self.buttons_layout = QGridLayout()
        self.gamepad_layout.addLayout(self.buttons_layout)
        side.addWidget(gamepad)
        side.addStretch()

        self.enabled.toggled.connect(self.on_enable)
        self.control_source.toggled.connect(self.change_source)
        self.reverse_pan.toggled.connect(lambda _: self.on_enable(self.enabled.isChecked()))
        self.reverse_tilt.toggled.connect(lambda _: self.on_enable(self.enabled.isChecked()))
        self.change_source(False)
        # Match the verified usb_cam publisher's reliable delivery for large images.
        node.create_subscription(Image, '/image_raw', self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        node.create_subscription(Joy, '/joy', self.on_joy, qos_profile_sensor_data)
        # All ROS callbacks and Qt updates run on the same thread.
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
        self.ros_timer.start(10)
        self.command_timer = QTimer(self)
        self.command_timer.timeout.connect(self.flush_command)
        self.command_timer.setTimerType(Qt.PreciseTimer)
        self.command_timer.start(20)
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.refresh_status)
        self.status_timer.start(500)

    def update_step_labels(self, step):
        for button, axis, direction in self.step_buttons:
            name = 'Pan' if axis == 'L' else 'Tilt'
            sign = '+' if direction > 0 else '−'
            button.setText(f'{name} {sign}{step}°')

    def on_enable(self, enabled):
        self.pending.clear()
        self.gamepad_armed = False
        self.targets = {axis: float(slider.value()) for axis, slider in self.sliders.items()}
        self.last_control_tick = time.monotonic()
        self.command_status.clear()

    def change_source(self, gamepad_on):
        self.control_source.setText('Gamepad ON — controller input' if gamepad_on
                                    else 'Gamepad OFF — GUI controls')
        for widget in [*self.sliders.values(), *self.manual_buttons]:
            widget.setEnabled(not gamepad_on)
        self.speed_panel.setVisible(gamepad_on)
        self.step_panel.setVisible(not gamepad_on)
        self.reverse_pan.setVisible(gamepad_on)
        self.reverse_tilt.setVisible(gamepad_on)
        self.on_enable(self.enabled.isChecked())

    def queue(self, key, command):
        if not self.enabled.isChecked():
            self.command_status.setText('Enable controls first.')
            return
        if not self.publisher.get_subscription_count():
            self.pending.clear()
            self.command_status.setText('Servo bridge unavailable.')
            return
        self.pending[key] = normalize_command(command)

    def request_axis(self, axis):
        if self.control_source.isChecked():
            return
        self.queue(axis, f'{axis} {self.sliders[axis].value()}')

    def step(self, axis, direction):
        slider = self.sliders[axis]
        slider.setValue(slider.value() + direction * self.step_size.value())
        self.request_axis(axis)

    def center(self):
        for axis in ('L', 'U'):
            self.sliders[axis].setValue(90)
            self.request_axis(axis)

    def release(self):
        # Leave gamepad mode so a held stick cannot immediately re-engage.
        self.control_source.setChecked(False)
        self.pending.clear()
        self.queue('X', 'X')

    def flush_command(self):
        now = time.monotonic()
        dt = min(max(now - self.last_control_tick, 0), 0.05)
        self.last_control_tick = now
        if not self.enabled.isChecked() or not self.publisher.get_subscription_count():
            self.pending.clear()
            self.gamepad_armed = False
            return
        if self.control_source.isChecked():
            self.update_gamepad(now, dt)
        if self.pending:
            _, command = self.pending.popitem(last=False)
            self.publisher.publish(String(data=command))
            self.command_status.clear()

    def update_gamepad(self, now, dt):
        if (self.last_joy is None or now - self.last_joy > 0.5
                or len(self.joy_axes) < 2
                or not all(math.isfinite(v) for v in self.joy_axes[:2])):
            self.pending.clear()
            self.gamepad_armed = False
            self.command_status.setText('Waiting for gamepad input.')
            return
        deadzone = 0.15
        x, y = self.joy_axes[:2]
        if not self.gamepad_armed:
            self.pending.clear()
            if abs(x) <= deadzone and abs(y) <= deadzone:
                self.gamepad_armed = True
                self.command_status.clear()
            else:
                self.command_status.setText('Center the left stick to start.')
            return
        for axis, value, reverse in [('L', -x, self.reverse_pan.isChecked()),
                                     ('U', y, self.reverse_tilt.isChecked())]:
            if abs(value) <= deadzone:
                self.pending.pop(axis, None)
                continue
            value = max(-1.0, min(1.0, value))
            speed = math.copysign((abs(value) - deadzone) / (1 - deadzone), value)
            if reverse:
                speed = -speed
            # Time-based speed; frequent small updates keep stick motion smooth.
            self.targets[axis] = max(MIN_ANGLE, min(MAX_ANGLE,
                                    self.targets[axis] + speed * self.speed_slider.value() * dt))
            angle = round(self.targets[axis])
            if angle != self.sliders[axis].value():
                self.sliders[axis].setValue(angle)
                self.queue(axis, f'{axis} {angle}')

    def on_image(self, message):
        try:
            rgb = self.bridge.imgmsg_to_cv2(message, desired_encoding='rgb8').copy()
            height, width, _ = rgb.shape
            image = QImage(rgb.data, width, height, rgb.strides[0], QImage.Format_RGB888).copy()
            self.camera.setPixmap(QPixmap.fromImage(image).scaled(
                self.camera.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            self.last_image = time.monotonic()
            self.image_count += 1
        except Exception as error:
            self.camera_status.setText(f'Image conversion error: {error}')

    def on_joy(self, message):
        self.last_joy = time.monotonic()
        self.joy_axes = list(message.axes)
        self.joy_count += 1
        while len(self.axis_widgets) < len(message.axes):
            index = len(self.axis_widgets)
            bar = QProgressBar()
            bar.setRange(-100, 100)
            self.axes_layout.addWidget(QLabel(f'Axis {index}'), index, 0)
            self.axes_layout.addWidget(bar, index, 1)
            self.axis_widgets.append(bar)
        for index, bar in enumerate(self.axis_widgets):
            active = index < len(message.axes)
            bar.setVisible(active)
            if active:
                value = message.axes[index]
                bar.setValue(round(value * 100))
                bar.setFormat(f'{value:+.2f}')
        while len(self.button_widgets) < len(message.buttons):
            index = len(self.button_widgets)
            label = QLabel(f'B{index}')
            label.setAlignment(Qt.AlignCenter)
            self.buttons_layout.addWidget(label, index // 6, index % 6)
            self.button_widgets.append(label)
        for index, label in enumerate(self.button_widgets):
            label.setVisible(index < len(message.buttons))
            pressed = index < len(message.buttons) and message.buttons[index]
            label.setStyleSheet('padding: 5px; border-radius: 3px; background: '
                               + ('#23b58a; color: black;' if pressed else '#dddddd; color: black;'))

    def refresh_status(self):
        now = time.monotonic()
        if self.last_image is not None:
            self.camera_status.setText('Camera: live' if now - self.last_image < 3
                                       else 'Camera: no recent frames')
        if self.last_joy is not None:
            self.joy_status.setText('Gamepad: receiving input' if now - self.last_joy < 3
                                    else 'Gamepad: no recent input')
        connected = self.publisher.get_subscription_count() > 0
        self.link_status.setText('Servo bridge: connected' if connected
                                 else 'Servo bridge: unavailable')

    def closeEvent(self, event):
        self.pending.clear()
        self.ros_timer.stop()
        self.command_timer.stop()
        self.status_timer.stop()
        event.accept()


def main():
    rclpy.init()
    app = QApplication(sys.argv)
    node = Node('hmi_gui')
    window = HmiWindow(node)
    window.show()
    try:
        app.exec_()
    finally:
        window.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
