#!/usr/bin/env python3
"""Lateral pipe-follow controller for the underwater pipeline simulation.

Subscribes (ROS 2):
    /pipe/offset   (std_msgs/Float32)  normalized offset, + = pipe right of frame
    /pipe/visible  (std_msgs/Bool)     detection valid flag
Reads pose directly from Gazebo transport:
    /world/pipa_underwater/pose/info   (gz.msgs.Pose_V, model bluerov2_heavy_pipe)
Publishes thruster commands directly to Gazebo transport:
    /model/bluerov2_heavy/joint/thruster{1..8}_joint/cmd_thrust

Method: direct Gazebo thruster command topics (no ArduSub SITL).
Sign convention verified with a short pulse (Day 2):
    offset > 0 -> pipe is to the right of the frame -> ROV is on the +y side
    -> lateral command moves ROV toward -y (sway -y: T1 and T3 positive).
Control:
    * lateral P/PD from /pipe/offset with deadband 0.03 and clamp
    * constant slow forward command (calibrated ~0.10 m/s)
    * depth hold PD on z = -1.05 m (T5-T8) and yaw hold PD (horizontal mix)
    * failsafe: pipe_visible=false for more than 0.5 s -> all thrusters 0
CSV log at 20 Hz:
    run_id,t,x,y,z,yaw,offset,visible,cmd_maju,cmd_lateral,cmd_vertikal,...
"""

import csv
import math
import os
import sys
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from gz.transport13 import Node as GzNode
from gz.msgs10.double_pb2 import Double
from gz.msgs10.pose_v_pb2 import Pose_V


def quat_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class PipeFollow(Node):
    def __init__(self):
        super().__init__('pipe_follow')

        self.declare_parameter('run_id', 'run')
        self.declare_parameter('csv_path', '/tmp/follow_run.csv')
        self.declare_parameter('offset_topic', '/pipe/offset')
        self.declare_parameter('visible_topic', '/pipe/visible')
        self.declare_parameter('pose_topic', '/world/pipa_underwater/pose/info')
        self.declare_parameter('model_name', 'bluerov2_heavy_pipe')
        self.declare_parameter(
            'thruster_prefix', '/model/bluerov2_heavy/joint/thruster{}_joint/cmd_thrust')

        # control loop
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('target_x', 7.8)
        self.declare_parameter('max_x', 8.0)
        self.declare_parameter('max_duration', 30.0)
        self.declare_parameter('start_timeout', 15.0)

        # forward / depth / yaw
        self.declare_parameter('forward_cmd', 4.0)
        self.declare_parameter('z_target', -1.05)
        self.declare_parameter('hover_cmd', 0.63)
        self.declare_parameter('depth_kp', 8.0)
        self.declare_parameter('depth_kd', 1.0)
        self.declare_parameter('depth_max', 5.0)
        self.declare_parameter('yaw_kp', 4.0)
        self.declare_parameter('yaw_kd', 0.8)
        self.declare_parameter('yaw_max', 4.0)

        # lateral P/PD from camera offset
        self.declare_parameter('kp_lateral', 12.0)
        self.declare_parameter('kd_lateral', 40.0)
        self.declare_parameter('lateral_deadband', 0.03)
        self.declare_parameter('lateral_max', 20.0)
        self.declare_parameter('offset_alpha', 0.4)
        self.declare_parameter('failsafe_timeout', 0.5)

        self.run_id = str(self.get_parameter('run_id').value)
        self.csv_path = str(self.get_parameter('csv_path').value)
        self.model_name = str(self.get_parameter('model_name').value)
        self.pose_topic = str(self.get_parameter('pose_topic').value)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.target_x = float(self.get_parameter('target_x').value)
        self.max_x = float(self.get_parameter('max_x').value)
        self.max_duration = float(self.get_parameter('max_duration').value)
        self.start_timeout = float(self.get_parameter('start_timeout').value)
        self.forward_cmd = float(self.get_parameter('forward_cmd').value)
        self.z_target = float(self.get_parameter('z_target').value)
        self.hover_cmd = float(self.get_parameter('hover_cmd').value)
        self.depth_kp = float(self.get_parameter('depth_kp').value)
        self.depth_kd = float(self.get_parameter('depth_kd').value)
        self.depth_max = float(self.get_parameter('depth_max').value)
        self.yaw_kp = float(self.get_parameter('yaw_kp').value)
        self.yaw_kd = float(self.get_parameter('yaw_kd').value)
        self.yaw_max = float(self.get_parameter('yaw_max').value)
        self.kp_lateral = float(self.get_parameter('kp_lateral').value)
        self.kd_lateral = float(self.get_parameter('kd_lateral').value)
        self.deadband = float(self.get_parameter('lateral_deadband').value)
        self.lateral_max = float(self.get_parameter('lateral_max').value)
        self.offset_alpha = float(self.get_parameter('offset_alpha').value)
        self.failsafe_timeout = float(self.get_parameter('failsafe_timeout').value)

        # ROS 2 subscriptions for the detector outputs
        self.offset_raw = 0.0
        self.offset_filt = None
        self.offset_rate = 0.0
        self.offset_stamp = 0.0
        self.visible = False
        self.visible_stamp = 0.0
        self.last_visible_mono = None
        self.invisible_since = None
        self.create_subscription(
            Float32, str(self.get_parameter('offset_topic').value),
            self.offset_cb, 10)
        self.create_subscription(
            Bool, str(self.get_parameter('visible_topic').value),
            self.visible_cb, 10)

        # Gazebo transport: pose subscription + thruster command publishers
        self.gz_node = GzNode()
        self.pose = None
        self.pose_mono = None
        self.gz_node.subscribe(Pose_V, self.pose_topic, self.pose_cb)
        prefix = str(self.get_parameter('thruster_prefix').value)
        self.thruster_pubs = {
            i: self.gz_node.advertise(prefix.format(i), Double())
            for i in range(1,9)
        }

        # State machine: WAIT (visible + stable) -> RUN -> STOPPING -> DONE
        self.state = 'WAIT'
        self.wait_start = time.monotonic()
        self.offset_hist = deque(maxlen=8)
        self.visible_hist = deque(maxlen=8)
        self.control_start = None
        self.stop_time = None
        self.stop_reason = ''
        self.failsafe_triggered = False
        self.failsafe_latched = False
        self.prev_time = None
        self.prev_z = None
        self.vz_filt = 0.0
        self.prev_yaw = None
        self.yaw_rate_filt = 0.0
        self.prev_offset_filt = None
        self.prev_cmd = [0.0] * 8
        self.rows = 0
        self.visible_rows = 0
        self.log_period = 0.5
        self.next_log_time = 0.0
        self.csv_file = None
        self.csv_writer = None

        self.timer = self.create_timer(1.0 / self.rate_hz, self.control_loop)
        self.get_logger().info(
            f'pipe_follow ready | run={self.run_id} csv={self.csv_path} | '
            f'fwd={self.forward_cmd} kp_lat={self.kp_lateral} kd_lat={self.kd_lateral} '
            f'deadband={self.deadband} failsafe={self.failsafe_timeout}s')

    def offset_cb(self, msg):
        now = time.monotonic()
        self.offset_raw = float(msg.data)
        prev_stamp = self.offset_stamp
        self.offset_stamp = now
        if self.offset_filt is None:
            new_filt = self.offset_raw
        else:
            a = self.offset_alpha
            new_filt = a * self.offset_raw + (1.0 - a) * self.offset_filt
            if prev_stamp > 0.0 and (now - prev_stamp) > 0.02:
                dt = now - prev_stamp
                raw_rate = (new_filt - self.offset_filt) / dt
                raw_rate = max(-1.5, min(1.5, raw_rate))
                self.offset_rate = 0.3 * raw_rate + 0.7 * self.offset_rate
        self.offset_filt = new_filt
        self.offset_hist.append(self.offset_raw)

    def visible_cb(self, msg):
        now = time.monotonic()
        self.visible = bool(msg.data)
        self.visible_stamp = now
        self.visible_hist.append(self.visible)
        if self.visible:
            self.last_visible_mono = now
            self.invisible_since = None
        elif self.invisible_since is None:
            self.invisible_since = now

    def pose_cb(self, msg):
        for p in msg.pose:
            if p.name == self.model_name:
                self.pose = p
                self.pose_mono = time.monotonic()
                return

    def publish_thrusters(self, vals):
        for i in range(1, 9):
            v = 0.0 if vals is None else float(vals[i - 1])
            self.thruster_pubs[i].publish(Double(data=v))
        self.prev_cmd = [0.0] * 8 if vals is None else list(vals)

    def mixer_horizontal(self, u_x, u_y, u_yaw):
        # Sign matrix from short-pulse identification:
        # T1: (-x,-y,-yaw), T2: (-x,+y,+yaw),
        # T3: (+x,-y,+yaw), T4: (+x,+y,-yaw)
        return [
            (-u_x - u_y - u_yaw) / 4.0,
            (-u_x + u_y + u_yaw) / 4.0,
            (+u_x - u_y + u_yaw) / 4.0,
            (+u_x + u_y - u_yaw) / 4.0,
        ]

    def open_csv(self):
        parent = os.path.dirname(os.path.abspath(self.csv_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'run_id', 't', 'x', 'y', 'z', 'yaw', 'offset', 'visible',
            'cmd_maju', 'cmd_lateral', 'cmd_vertikal', 'cmd_yaw',
            'thruster1', 'thruster2', 'thruster3', 'thruster4',
            'thruster5', 'thruster6', 'thruster7', 'thruster8', 'failsafe',
        ])
        self.csv_file.flush()

    def finish(self, reason):
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()
        duration = 0.0
        if self.control_start is not None:
            end = self.stop_time if self.stop_time is not None else time.monotonic()
            duration = end - self.control_start
        vis_pct = 100.0 * self.visible_rows / self.rows if self.rows else 0.0
        p = self.pose
        if p is not None:
            final = (p.position.x, p.position.y, p.position.z,
                     quat_to_yaw(p.orientation))
        else:
            final = (float('nan'),) * 4
        self.get_logger().info(
            f'[FOLLOW-DONE] run={self.run_id} reason={reason} duration={duration:.2f}s '
            f'rows={self.rows} visible_pct={vis_pct:.1f} '
            f'final_x={final[0]:.3f} final_y={final[1]:.3f} '
            f'final_z={final[2]:.3f} final_yaw={final[3]:.3f} '
            f'failsafe={self.failsafe_triggered}')
        self.state = 'DONE'
        self.publish_thrusters(None)
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)

    def control_loop(self):
        now = time.monotonic()
        p = self.pose
        if self.state == 'WAIT':
            # hold depth with vertical thrusters only, keep horizontal off
            self.publish_thrusters([0.0, 0.0, 0.0, 0.0,
                                    self.hover_cmd, self.hover_cmd,
                                    self.hover_cmd, self.hover_cmd])
            o_have = len(self.offset_hist) >= 5
            stable_offset = False
            if o_have:
                recent = list(self.offset_hist)[-5:]
                stable_offset = (max(recent) - min(recent)) < 0.04
            vis_ok = len(self.visible_hist) >= 5 and all(self.visible_hist)
            if p is not None and o_have and vis_ok and stable_offset:
                self.control_start = now
                self.open_csv()
                self.state = 'RUN'
                self.next_log_time = now
                self.prev_time = now
                self.prev_z = p.position.z
                self.prev_yaw = quat_to_yaw(p.orientation)
                self.prev_offset_filt = self.offset_filt
                self.get_logger().info(
                    f'[FOLLOW-START] run={self.run_id} waited={now - self.wait_start:.2f}s '
                    f'x={p.position.x:.3f} y={p.position.y:.3f} '
                    f'z={p.position.z:.3f} offset={self.offset_filt:+.4f} visible={self.visible}')
            elif now - self.wait_start > self.start_timeout:
                self.get_logger().error(
                    f'[FOLLOW-ERROR] run={self.run_id} start timeout: '
                    f'visible={self.visible} pose={p is not None} '
                    f'offset_samples={len(self.offset_hist)}')
                self.finish('start_timeout')
            return

        if self.state == 'STOPPING':
            self.publish_thrusters(None)
            if now - self.stop_time >= 0.4:
                self.finish(self.stop_reason)
            return

        if self.state != 'RUN':
            return

        # --- failsafe: pipe_visible=false continuously > 0.5 s -> all 0, stop ---
        if self.invisible_since is not None and (
                now - self.invisible_since > self.failsafe_timeout):
            self.failsafe_triggered = True
            self.failsafe_latched = True
            self.stop_reason = 'failsafe'
            self.stop_time = now
            self.state = 'STOPPING'
            self.publish_thrusters(None)
            self.get_logger().warn(
                f'[FOLLOW-FAILSAFE] run={self.run_id} pipe_visible=false '
                f'>{self.failsafe_timeout:.2f}s; all thrusters = 0')
            return
        if self.failsafe_latched:
            self.publish_thrusters(None)
            return
        else:
            if p is None:
                self.publish_thrusters(None)
                return

            dt = max(now - self.prev_time, 1e-3)
            z = p.position.z
            yaw = quat_to_yaw(p.orientation)
            vz = (z - self.prev_z) / dt if self.prev_z is not None else 0.0
            yaw_rate = (yaw - self.prev_yaw) / dt if self.prev_yaw is not None else 0.0
            self.vz_filt = 0.5 * self.vz_filt + 0.5 * vz
            self.yaw_rate_filt = 0.5 * self.yaw_rate_filt + 0.5 * yaw_rate
            self.prev_z = z
            self.prev_yaw = yaw
            self.prev_time = now

            # Lateral P/PD from normalized camera offset (e > 0 -> move -y)
            e = self.offset_filt if self.offset_filt is not None else self.offset_raw
            de = self.offset_rate
            if abs(e) < self.deadband:
                u_lat = 0.0
            else:
                u_lat = -(self.kp_lateral * e + self.kd_lateral * de)
            u_lat = max(-self.lateral_max, min(self.lateral_max, u_lat))

            # Depth hold (positive vertical thruster command pushes down)
            e_z = z - self.z_target
            u_vert = self.hover_cmd + self.depth_kp * e_z + self.depth_kd * self.vz_filt
            u_vert = max(-self.depth_max, min(self.depth_max, u_vert))

            # Yaw hold (positive yaw command turns +yaw)
            u_yaw = -(self.yaw_kp * yaw + self.yaw_kd * self.yaw_rate_filt)
            u_yaw = max(-self.yaw_max, min(self.yaw_max, u_yaw))

            horiz = self.mixer_horizontal(self.forward_cmd, u_lat, u_yaw)
            thrusters = horiz + [u_vert] * 4
            self.publish_thrusters(thrusters)

            self.rows += 1
            if self.visible:
                self.visible_rows += 1
            t = now - self.control_start
            self.csv_writer.writerow([
                self.run_id, f'{t:.4f}', f'{p.position.x:.5f}', f'{p.position.y:.5f}',
                f'{z:.5f}', f'{yaw:.5f}', f'{e:.6f}', str(self.visible),
                f'{self.forward_cmd:.4f}', f'{u_lat:.4f}', f'{u_vert:.4f}',
                f'{u_yaw:.4f}',
                *[f'{v:.4f}' for v in thrusters],
                str(self.failsafe_triggered),
            ])

            if now >= self.next_log_time:
                self.get_logger().info(
                    f'[FOLLOW] run={self.run_id} t={t:05.2f} '
                    f'x={p.position.x:.3f} y={p.position.y:.3f} z={z:.3f} '
                    f'offset={e:+.3f} visible={int(self.visible)} '
                    f'cmd_maju={self.forward_cmd:.2f} cmd_lat={u_lat:+.2f} '
                    f'cmd_vert={u_vert:+.2f}')
                self.next_log_time = now + self.log_period

            # --- stop conditions ---
            if p.position.x >= self.target_x:
                self.stop_reason = 'x_target'
            elif p.position.x >= self.max_x:
                self.stop_reason = 'x_max'
            elif t >= self.max_duration:
                self.stop_reason = 'duration'
            if self.stop_reason:
                self.stop_time = now
                self.state = 'STOPPING'
                self.publish_thrusters(None)
                self.get_logger().info(
                    f'[FOLLOW-STOP] run={self.run_id} reason={self.stop_reason} '
                    f't={now - self.control_start:.2f}s '
                    f'x={p.position.x:.3f} y={p.position.y:.3f}')
            return


def main(args=None):
    rclpy.init(args=args)
    node = PipeFollow()
    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_thrusters(None)
        if node.csv_file is not None and not node.csv_file.closed:
            node.csv_file.flush()
            node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
