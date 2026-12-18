"""Run in an unused ROS domain with the workspace sourced."""

import os
import signal
import subprocess
import time
from pathlib import Path

import rclpy
from PyQt5.QtWidgets import QApplication, QPushButton
from navigation_dashboard.dashboard import DashboardNode, DashboardWindow

app = QApplication([])
rclpy.init()
node = DashboardNode()
window = DashboardWindow(node)
window.show()
for _ in range(30):
    app.processEvents()
    time.sleep(0.05)
print(window.health.text(), flush=True)
assert window.health.text().count('offline') == 6 and window.grid is None
assert window.robot.xData is None and window.rows
buttons = {b.text(): b for b in window.findChildren(QPushButton)}
buttons['Pause plots'].click()
count = len(window.rows)
window.update_dashboard()
assert len(window.rows) == count
buttons['Clear history'].click()
assert not window.rows
buttons['Pause plots'].click()
window.update_dashboard()
assert len(window.rows) == 1
window.close()
app.processEvents()
assert not window.isVisible()
node.destroy_node()
rclpy.try_shutdown()
print('Pause, clear, resume and window close OK', flush=True)
exe = Path('install/navigation_dashboard/lib/navigation_dashboard/dashboard')
proc = subprocess.Popen([str(exe), '--ros-args', '-p', 'use_sim_time:=true'])
time.sleep(6)
assert proc.poll() is None
proc.send_signal(signal.SIGINT)
assert proc.wait(10) == 0
print('SIGINT exit 0', flush=True)
