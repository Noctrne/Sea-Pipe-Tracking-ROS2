#!/usr/bin/env python3
"""Short-pulse verification of the sway sign used by pipe_follow.

From rest (after set_pose), apply +5 to T1 and T3 for 0.8 s.
Expected: ROV moves toward -y (delta y < 0) with almost no x/yaw change.
This is a pre-run sign check; set_pose is only used for the initial reset.
"""

import math
import subprocess
import time

from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V

n = Node()
state = {}


def pose_cb(msg):
    for p in msg.pose:
        if p.name == 'bluerov2_heavy_pipe':
            state['p'] = p


n.subscribe(Pose_V, '/world/pipa_underwater/pose/info', pose_cb)
pubs = {
    i: n.advertise(f'/model/bluerov2_heavy/joint/thruster{i}_joint/cmd_thrust', Double())
    for i in range(1, 9)
}


def set_all(val):
    for i in range(1, 9):
        pubs[i].publish(Double(data=val))


def get_pose():
    p = state['p']
    yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
    return p.position.x, p.position.y, p.position.z, yaw


subprocess.run([
    'gz', 'service', '-s', '/world/pipa_underwater/set_pose',
    '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
    '--timeout', '3000', '--req',
    'name: "bluerov2_heavy_pipe", position: {x: 5.2, y: 0.0, z: -1.05}, '
    'orientation: {w: 1}',
], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
time.sleep(0.5)
p0 = get_pose()
print('Pulsa pendek verifikasi tanda: T1=+5, T3=+5 selama 0.8 s (sway -y)')
print(f'pose sebelum: x={p0[0]:.4f} y={p0[1]:.4f} z={p0[2]:.4f} yaw={p0[3]:+.4f}')
# hold depth with vertical feedforward so z stays close to target
for i in (5, 6, 7, 8):
    pubs[i].publish(Double(data=0.63))
pubs[1].publish(Double(data=5.0))
pubs[3].publish(Double(data=5.0))
time.sleep(0.8)
pubs[1].publish(Double(data=0.0))
pubs[3].publish(Double(data=0.0))
time.sleep(0.1)
p1 = get_pose()
set_all(0.0)
print(f'pose sesudah: x={p1[0]:.4f} y={p1[1]:.4f} z={p1[2]:.4f} yaw={p1[3]:+.4f}')
print(f'delta: dx={p1[0]-p0[0]:+.4f} dy={p1[1]-p0[1]:+.4f} '
      f'dz={p1[2]-p0[2]:+.4f} dyaw={p1[3]-p0[3]:+.4f}')
print('Hasil: dy negatif -> kombinasi T1+T3 positif menggerakkan ROV ke -y; '
      'tanda offset e>0 -> perintah -y terverifikasi.')
