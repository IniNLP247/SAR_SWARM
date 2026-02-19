#!/usr/bin/env python3
import time
import subprocess

def send_cmd(x=0, y=0, z=0, yaw=0):
    """Send twist command to drone"""
    cmd = f'gz topic -t "/X3/gazebo/command/twist" -m gz.msgs.Twist -p "linear: {{x:{x} y:{y} z:{z}}} angular {{z:{yaw}}}"'
    subprocess.run(cmd, shell=True)

print("Starting autonomous flight...")

# Take off
print("Going up...")
send_cmd(z=0.5)
time.sleep(5)

# Move forward
print("Moving forward...")
send_cmd(x=0.5, z=0)
time.sleep(3)

# Land
print("Landing...")
send_cmd(z=-0.5)
time.sleep(5)

# Stop
print("Hovering...")
send_cmd()

print("Flight complete!")
